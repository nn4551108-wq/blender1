/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * What editcurve_sketch.cc uses of sheet_imprint.cc: its types, and its functions, which are
 * documented where they are defined.
 */

#include <string>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

#include "GEO_sheet.hh"
#include "GEO_sheet_op.hh"

namespace blender {

/** Sketch XY through the basis only, still in the sketch object's local space. */
void session_basis_point(const Sketch *sk, float x, float y, float z, float out[3]);

bool feature_is_sketch(const Object *ob);

/* -------------------------------------------------------------------- */
/** \name Press a sketch region into the face it was drawn on
 * \{ */

/** Regions one extrude may use: picked regions that share a plane, or, with nothing picked, the
 * first region that still lies on the current sketch plane. */
SketchRegions *feature_extrude_regions(const Sketch *sk, Vector<int> &r_ids);

/**
 * Press the regions of the sketch `sketch_ob` into the face `face_id` of `sheet`: the picked
 * ones, or with `use` the ones a step recorded. The regions used go into `r_keys`, the faces
 * inside the cuts into `r_pressed`. \return The loops pressed in, or 0 with `r_err` set.
 */
int sketch_imprint_run(Object *sketch_ob,
                       Object *sheet,
                       const int face_id,
                       const Span<CurveHistRegion> use,
                       Vector<CurveHistRegion> *r_keys,
                       int *r_regions,
                       Vector<int> *r_pressed,
                       const char **r_err,
                       const int step_id);

namespace sheet_op {

/**
 * Press the regions `use` names of the sketch on `sketch_ob` (the picked ones when it names none)
 * into the face `face` names of `body` (#CU_HIST_SHEET_IMPRINT). On failure the body is as it
 * was.
 */
Result imprint(Body &body,
               Object *sketch_ob,
               const CurveHistRef &face,
               const Span<CurveHistRegion> use,
               const Context &ctx);

}  // namespace sheet_op

/** Press the picked regions of `sketch_ob` into `face_id` of `sheet` and raise them. */
int sketch_relief_run(Object *sketch_ob,
                      Object *sheet,
                      const int face_id,
                      SheetReliefParams params,
                      const char **r_err,
                      SheetReliefReport *r_report,
                      const Span<CurveHistRegion> use = {},
                      Vector<CurveHistRegion> *r_keys = nullptr);

namespace sheet_op {

/**
 * Press the regions `use` names of the sketch on `sketch_ob` into the face `face` names of `body`
 * and raise them by `p` (#CU_HIST_SHEET_FADE). On failure the body is as it was.
 */
Result fade(Body &body,
            Object *sketch_ob,
            const CurveHistRef &face,
            const SheetReliefParams &p,
            const Span<CurveHistRegion> use,
            const Context &ctx);

}  // namespace sheet_op

}  // namespace blender
