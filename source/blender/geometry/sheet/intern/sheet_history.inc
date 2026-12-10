/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Sheet Boolean and sheet fillet as construction-history steps (H0 and H1 of
 * `memo/solid_feature_kernel_plan.md`).
 *
 * A step is recorded where the operator commits, with the sheet as its output and what it worked
 * on as its inputs: the tool bodies of a Boolean, the edges (by their tags, see
 * `sheet_ref.inc`) of a fillet. Replayed after the extrusion that made the sheet
 * has been run again, it does the same to the new sheet. A step that cannot run leaves the sheet
 * as the step before it left it, is marked failed, and the steps after it still run.
 * Part of sheet_kernel.cc.
 */

namespace sheet_op {

/**
 * The sketch feature `p` (#CU_HIST_SHEET_FEATURE) of the sketch on `sketch` with `body`: a new
 * body is built into it, an operation changes it. The face the sketch stands on, when it is one
 * of the body's, is the body's. On failure the body is as it was.
 */
Result feature(Body &body,
                      Object *sketch,
                      SketchFeatureParams p,
                      const Context &ctx,
                      SketchFeatureRunInfo *r_info)
{
  return run(body, ctx, [&](Object *wrap, Result &r) {
    if (p.operation == 0) {
      p.reuse = wrap;
    }
    if (p.face_ob != nullptr && p.face_ob == body.owner) {
      p.face_ob = wrap;
    }
    const char *msg = "Sketch feature failed";
    r.ok = ed_sketch_feature_run(sketch, p.operation == 0 ? nullptr : wrap, p, &msg, r_info) >= 0;
    if (!r.ok) {
      r.why = msg;
    }
  });
}
}  // namespace sheet_op
