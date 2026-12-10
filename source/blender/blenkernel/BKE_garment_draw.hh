/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Geometry for the garment draw tools, in millimetres. A stroke is a list of
 * clicked points: corners, and curve points between corners. A run from one
 * corner over curve points to the next corner becomes one control-point
 * spline that starts and ends on those corners (cubic, or lower when the run
 * has one curve point); two corners in a row become a line. The stroke is
 * written as sketch definition text, so a drawn piece is an ordinary sketch.
 */

#pragma once

#include <string>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

/* DNA_sketch_types.h keeps the sketch outside the blender namespace. */
struct Sketch;

namespace blender {

struct GarmentOutline;

/** Points of a stroke closer than this are one. */
constexpr double GARMENT_DRAW_MERGE_MM = 0.01;

struct GarmentDrawPoint {
  double2 co = double2(0.0);
  /** A curve point: the stroke bends toward it instead of turning a corner there. */
  bool curve = false;
};

/**
 * The sketch definition of a stroke, its points less \a origin. A closed stroke runs
 * counter-clockwise and starts at a corner; its first point is made a corner when it has none.
 * The first and last point of an open stroke are corners. Points closer than
 * #GARMENT_DRAW_MERGE_MM to the one before are dropped. False when fewer than two points
 * remain, or fewer than three for a closed stroke.
 */
bool BKE_garment_draw_definition(Span<GarmentDrawPoint> points,
                                 bool closed,
                                 const double2 &origin,
                                 std::string &r_text);

/** The corners of the rectangle with opposite corners \a a and \a b. */
Vector<GarmentDrawPoint> BKE_garment_draw_rectangle(const double2 &a, const double2 &b);

/**
 * An ellipse with semi-axes \a radii along X and Y as four cubic quarters: a corner at each
 * axis end and two curve points between, the usual Bezier circle (within 0.03% of the radius).
 */
Vector<GarmentDrawPoint> BKE_garment_draw_ellipse(const double2 &center, const double2 &radii);

/**
 * Where the next point of a stroke goes from \a prev toward \a cursor: with \a lock the
 * direction turns to the nearest multiple of 45 degrees, and a \a length above zero sets the
 * distance from \a prev.
 */
double2 BKE_garment_draw_next(const double2 &prev,
                              const double2 &cursor,
                              bool lock,
                              double length);

/** Whether \a point is inside the closed \a outline (even-odd over its samples). */
bool BKE_garment_outline_contains(const GarmentOutline &outline, const double2 &point);

/**
 * Append the points and entities of \a src to \a dst, giving each new entity the next uid of
 * \a dst. Returns the indices of the new entities in \a dst. Fails, leaving \a dst alone, when
 * \a src has constraints, which a drawn stroke does not.
 */
bool BKE_garment_sketch_append(::Sketch *dst, const ::Sketch *src, Vector<int> &r_entities);

}  // namespace blender
