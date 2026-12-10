/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * The planar sheet: closed regions of a sketch, each a flat face of an open sheet bounded by
 * the exact curves of the sketch, with planar continuity. Defined in sheet_planar.cc.
 */

#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

#include "GEO_sheet_op.hh"

namespace blender {

struct Object;

/** Extrude the exact boundaries of independent planar faces. Called inside a sheet operation. */
bool ed_sheet_thicken_planar(Object *ob, float thickness, int *r_made, const char **r_error);
/** Independent planar faces: 0 otherwise, 1 untrimmed, 2 with profile or trimmed boundaries. */
int ed_sheet_planar_kind(Object *ob);
void ed_sheet_planar_number(Object *ob, int number);
bool ed_sheet_planar_profiles(Object *ob,
                              float distance,
                              Vector<SketchFace> &r_faces,
                              const char **r_error);

/** What #sheet_op::planar made besides its body. */
struct PlanarMade {
  /** The picked regions the faces were built from, as a step keeps them. */
  Vector<CurveHistRegion> sources;
  /** How many faces the body has. */
  int faces = 0;
  /** How many closed regions the sketch has, 0 when it was not read. */
  int region_count = 0;
};

namespace sheet_op {

/** Closed coplanar curves, assembled into outer loops and holes without fitting their edges. */
Result planar_curves(Body &body, Span<Nurb *> profiles, const Context &ctx);


/**
 * The regions `use` names of the sketch on `sketch_ob` (the picked ones when it names none), each
 * a planar face of `body`, which they replace (#CU_HIST_SHEET_PLANAR). A face is the start cap of
 * the extrusion of its region along the sketch normal, alone: its edges are the curves of the
 * sketch, lines and circles of that kind, and it faces away from the sketch normal, as the bottom
 * of that extrusion does. On failure the body is as it was.
 */
Result planar(Body &body,
              Object *sketch_ob,
              Span<CurveHistRegion> use,
              const Context &ctx,
              PlanarMade *r_made = nullptr);

}  // namespace sheet_op

}  // namespace blender
