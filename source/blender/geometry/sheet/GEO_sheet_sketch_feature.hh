/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * What editcurve_skin.cc uses of sheet_sketch_feature.cc: its types, and its functions, which are
 * documented where they are defined.
 */

#include <string>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

#include "GEO_sheet.hh"

using blender::Vector;

namespace blender {

static constexpr int SKIN_RES = 8;

/* -------------------------------------------------------------------- */
/** \name Small helpers
 * \{ */

bool finite3(const float co[3]);

void bp_set(BPoint *bp, const float co[3], float w, float radius, float tilt);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Skin rows
 * \{ */

struct SkinRow {
  int pnts = 0;
  short order = 0;
  short flag = 0;
  bool custom_knots = false;
  Vector<float> knots;
  Vector<BPoint> bp;
};

bool is_rational_circle(const Nurb *nu);

bool install_knots(Nurb *nu, bool u_dir, bool custom, const float *src, int src_n);

Nurb *surface_from_rows(const Vector<SkinRow> &rows,
                        short vorder,
                        short vflag,
                        bool custom_v,
                        const float *vknots,
                        int vknot_n,
                        const char **r_err);

/** Bilinear quad. Row v0 is a→b, row v1 is d→c, so the sheet boundary is a→b→c→d. */
Nurb *quad_corners(
    const float a[3], const float b[3], const float c[3], const float d[3], const char **r_err);

void free_prism(Vector<Nurb *> &parts);

bool build_feature_parts(const Vector<Nurb *> &all_profiles,
                         const float dir[3],
                         Vector<Nurb *> &parts,
                         const char **r_err,
                         Span<int> loop_sizes = {},
                         const Vector<Nurb *> *top_profiles = nullptr);

void feature_note_region_count(Curve *cu, int count);

/**
 * The faces to extrude from the regions of the sketch on `ob`: the picked regions merged, so
 * curves between two picked regions make no wall. Without picks, the region an older file
 * stored by index, else the first. With `use_regions` (a replay), the regions a step recorded
 * instead of the picks; false with `r_lost` set when one of them is gone. Each face is its outer
 * loop and then its holes, as exact curves in `ob` space, or in world space with `to_world`, and
 * keeps the picked regions it was merged from in #SketchFace::sources. The largest face comes
 * first.
 */
bool sketch_region_faces(Object *ob,
                         bool to_world,
                         Vector<SketchFace> &r_faces,
                         int &r_count,
                         const Span<CurveHistRegion> use_regions = {},
                         bool *r_lost = nullptr,
                         bool note_count = true);

/**
 * How a sketch feature makes the bodies it extrudes, drops them, and builds their loops: in Main
 * for the bodies the operator keeps, outside of it for every other (#sketch_feature_build).
 */
struct SketchFeatureBodies {
  FunctionRef<Object *(Nurb *nu)> make;
  FunctionRef<void(Object *ob)> drop;
  FunctionRef<void(Object *ob, int walls, Span<int> loop_sizes)> loops;
  /** Write the sketch's region count to it, as the operator does. */
  bool note_count = true;
};

/** What #sketch_feature_build did besides change its target. */
struct SketchFeatureMade {
  struct Body {
    Object *ob;
    int region;
    Vector<CurveHistRegion> sources;
  };
  /** The new bodies it keeps (operation 0, nothing reused, not in a node). */
  Vector<Body> bodies;
  /** The regions of the faces it built, before any was consumed: what a step records. */
  Vector<CurveHistRegion> all_sources;
  /** A pillow section was raised, as `report` says. */
  bool raised = false;
  SheetReliefReport report;
  /** It went through every region (rather than stopping before the first). */
  bool ran = false;
  /** How many closed regions the sketch has, 0 when it was not read. */
  int region_count = 0;
};

/**
 * The extrude of the regions of the sketch on `sketch_ob` and, for an operation, its Boolean with
 * `target`: no context, nothing tagged or recorded. The bodies it extrudes come and go through
 * `bodies`. \return How many regions were built, or -1 with `msg`.
 */
int sketch_feature_build(Object *sketch_ob,
                         Object *target,
                         const SketchFeatureParams &params,
                         const SketchFeatureBodies &bodies,
                         SketchFeatureMade &r_made,
                         const char **msg);

/** The bodies a feature makes outside of Main, as a node and a replay make them. */
Object *sketch_feature_body_outside(Nurb *nu);

}  // namespace blender
