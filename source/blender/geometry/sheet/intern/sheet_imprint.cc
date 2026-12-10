/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Pressing the regions of a sketch into a face of a body, and the fade that raises them.
 * Split out of editcurve_sketch_session.inc and editcurve_sketch_feature.inc (GN3 of
 * memo/geometry_nodes_port_plan.md); what editcurve_sketch.cc still uses of it is in
 * GEO_sheet_imprint.hh.
 */

#include <string>
#include <utility>
#include <cstdlib>
#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_sketch_types.h"
#include <algorithm>
#include <functional>
#include <cmath>
#include <vector>
#include "BLI_listbase.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_rotation.hh"
#include "BLI_math_rotation_c.hh"
#include "BKE_object.hh"
#include "BKE_curve.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"
#include "BKE_unit.hh"
#include "BKE_vfont.hh"
#include "BKE_mesh.h"
#include "BKE_mesh.hh"
#include "BKE_mesh_mapping.hh"
#include "BLI_math_vector.hh"
#include "BLI_polyfill_2d.hh"
#include "BLI_rect.hh"
#include "BLI_scanfill.hh"
#include "BLI_map.hh"
#include "BLI_set.hh"
#include "BLI_vector.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"
#include "BLI_math_matrix_c.hh"
#include "GEO_sheet_op.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

#include "GEO_sheet.hh"
#include "GEO_sheet_imprint.hh"

namespace blender {

/** Sketch XY through the basis only, still in the sketch object's local space. */
void session_basis_point(const Sketch *sk, float x, float y, float z, float out[3])
{
  float p[3] = {x, y, z};
  mul_m4_v3(sk->basis, p);
  copy_v3_v3(out, p);
}

bool feature_is_sketch(const Object *ob)
{
  return ob != nullptr && ob->type == OB_CURVES_LEGACY && ob->data != nullptr &&
         BKE_sketch_id_has(static_cast<const ID *>(ob->data));
}

/* -------------------------------------------------------------------- */
/** \name Press a sketch region into the face it was drawn on
 * \{ */

/** Regions one extrude may use: picked regions that share a plane, or, with nothing picked, the
 * first region that still lies on the current sketch plane. */
SketchRegions *feature_extrude_regions(const Sketch *sk, Vector<int> &r_ids)
{
  r_ids.clear();
  SketchRegions *regions = BKE_sketch_regions_planar(sk);
  if (regions == nullptr || regions->region_num < 1) {
    BKE_sketch_regions_free(regions);
    return nullptr;
  }
  Vector<int> picked(regions->region_num);
  const int picked_num = BKE_sketch_region_picked(sk, regions, picked.data(), regions->region_num);
  if (picked_num == 0) {
    for (int i = 0; i < regions->region_num; i++) {
      if (BKE_sketch_region_on_sketch_plane(regions, i)) {
        r_ids.append(i);
        return regions;
      }
    }
    BKE_sketch_regions_free(regions);
    return nullptr;
  }
  for (int i = 0; i < picked_num; i++) {
    if (BKE_sketch_region_same_plane(regions, picked[0], picked[i])) {
      r_ids.append(picked[i]);
    }
  }
  return regions;
}

/**
 * The regions of the sketch on `ob` that a press or a fade uses, each loop as world-space points.
 * The outer loop of a region comes first and its holes after it, as #sketch_region_faces has
 * them. With `use` (a replay), the regions a step recorded instead of the picks: 0 and "gone"
 * when one of them is. The regions used go into `r_keys`, as a step keeps them.
 */
static int sketch_region_world_loops(Object *ob,
                                     Sketch *sk,
                                     Vector<Vector<float>> &r_loops,
                                     Vector<Vector<int>> &r_breaks,
                                     int &r_regions,
                                     const char **r_err,
                                     Vector<bool> *r_outer = nullptr,
                                     const Span<CurveHistRegion> use = {},
                                     Vector<CurveHistRegion> *r_keys = nullptr)
{
  Vector<int> picked;
  SketchRegions *regions = nullptr;
  if (use.is_empty()) {
    regions = feature_extrude_regions(sk, picked);
  }
  else if ((regions = BKE_sketch_regions_planar(sk)) != nullptr) {
    for (const CurveHistRegion &key : use) {
      const int r = ed_sketch_region_find(sk, regions, key);
      if (r < 0) {
        BKE_sketch_regions_free(regions);
        if (r_err != nullptr) {
          *r_err = "A sketch region it was made from is gone";
        }
        return 0;
      }
      if (!picked.contains(r)) {
        picked.append(r);
      }
    }
  }
  if (regions == nullptr || picked.is_empty()) {
    BKE_sketch_regions_free(regions);
    if (r_err != nullptr) {
      *r_err = "The sketch has no closed region";
    }
    return 0;
  }
  if (r_keys != nullptr) {
    for (const int r : picked) {
      CurveHistRegion key;
      ed_sketch_region_key(sk, regions, r, key);
      r_keys->append(key);
    }
  }
  float object_mat[4][4];
  copy_m4_m4(object_mat, ob->object_to_world().ptr());
  r_regions = int(picked.size());
  for (const int r : picked) {
    float frame[4][4];
    BKE_sketch_region_basis(regions, r, frame);
    for (int loop = regions->region_loops[r]; loop < regions->region_loops[r + 1]; loop++) {
      Vector<float> xy;
      Vector<int> breaks;
      if (!BKE_sketch_region_loop_sample_spans(sk, regions, loop, xy, breaks)) {
        *r_err = "Could not sample every source span of the sketch region";
        BKE_sketch_regions_free(regions);
        return 0;
      }
      const int n = int(xy.size() / 2);
      Vector<float> pts;
      for (int i = 0; i < n; i++) {
        float world[3];
        /* Samples are in the region's plane. The frame, then the sketch basis, then the object. */
        float local[3] = {xy[i * 2], xy[i * 2 + 1], 0.0f};
        mul_m4_v3(frame, local);
        session_basis_point(sk, local[0], local[1], local[2], world);
        mul_m4_v3(object_mat, world);
        pts.append(world[0]);
        pts.append(world[1]);
        pts.append(world[2]);
      }
      r_loops.append(std::move(pts));
      r_breaks.append(std::move(breaks));
      if (r_outer != nullptr) {
        r_outer->append(loop == regions->region_loops[r]);
      }
    }
  }
  BKE_sketch_regions_free(regions);
  return int(r_loops.size());
}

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
                              const int step_id)
{
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(sketch_ob->data), nullptr);
  if (sk == nullptr) {
    *r_err = "Select a sketch";
    return 0;
  }
  Vector<Vector<float>> loops;
  Vector<Vector<int>> breaks;
  const int loop_num = sketch_region_world_loops(
      sketch_ob, sk, loops, breaks, *r_regions, r_err, nullptr, use, r_keys);
  BKE_sketch_free(sk);
  if (loop_num < 1) {
    return 0;
  }
  /* On a curved face the sketch is on its tangent plane: onto the face first (R4 of
   * memo/relief_plan.md). */
  ed_sheet_loops_onto_face(sheet, face_id, loops);
  Vector<const float *> ptrs;
  Vector<int> counts;
  for (const Vector<float> &loop : loops) {
    ptrs.append(loop.data());
    counts.append(int(loop.size() / 3));
  }
  *r_err = "The sketch loop could not be pressed into the face";
  return ed_sheet_imprint_loops_pressed(sheet,
                                        face_id,
                                        ptrs.data(),
                                        counts.data(),
                                        int(ptrs.size()),
                                        r_err,
                                        r_pressed,
                                        breaks.data(),
                                        step_id);
}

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
                      const Context &ctx)
{
  return run(body, ctx, [&](Object *host, Result &r) {
    const int face_id = ed_sheet_ref_face_resolve(host, face);
    if (face_id == 0) {
      r.lost_refs = 1;
      r.why = "the face the sketch was pressed into is gone";
      return;
    }
    int regions = 0;
    const char *err = "The sketch has no closed region";
    r.ok = sketch_imprint_run(
               sketch_ob, host, face_id, use, nullptr, &regions, nullptr, &err, ctx.step_id) >= 1;
    if (!r.ok) {
      r.why = err;
    }
  });
}

}  // namespace sheet_op

/** \} */

/* -------------------------------------------------------------------- */
/** \name Relief from a sketch region (the fade, R4 of memo/relief_plan.md)
 *
 * The region pressed into the face the sketch is on, as Press Sketch Region does, and then
 * raised: the faces around keep their surfaces and no Boolean runs. With the Fade profile the
 * relief meets the face around it tangent.
 * \{ */

bool ed_sketch_axis_x(Object *sketch_ob, float r_x[3])
{
  zero_v3(r_x);
  if (!feature_is_sketch(sketch_ob)) {
    return false;
  }
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(sketch_ob->data), nullptr);
  if (sk == nullptr) {
    return false;
  }
  float o[3], x[3];
  session_basis_point(sk, 0.0f, 0.0f, 0.0f, o);
  session_basis_point(sk, 1.0f, 0.0f, 0.0f, x);
  BKE_sketch_free(sk);
  mul_m4_v3(sketch_ob->object_to_world().ptr(), o);
  mul_m4_v3(sketch_ob->object_to_world().ptr(), x);
  sub_v3_v3v3(r_x, x, o);
  return normalize_v3(r_x) > 0.0f;
}

/** Press the picked regions of `sketch_ob` into `face_id` of `sheet` and raise them. */
int sketch_relief_run(Object *sketch_ob,
                             Object *sheet,
                             const int face_id,
                             SheetReliefParams params,
                             const char **r_err,
                             SheetReliefReport *r_report,
                             const Span<CurveHistRegion> use,
                             Vector<CurveHistRegion> *r_keys)
{
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(sketch_ob->data), nullptr);
  if (sk == nullptr) {
    *r_err = "Select a sketch";
    return -1;
  }
  Vector<Vector<float>> loops;
  Vector<Vector<int>> breaks;
  Vector<bool> outer;
  int regions = 0;
  const int loop_num = sketch_region_world_loops(
      sketch_ob, sk, loops, breaks, regions, r_err, &outer, use, r_keys);
  BKE_sketch_free(sk);
  if (loop_num < 1) {
    return -1;
  }
  Vector<const float *> ptrs;
  Vector<int> counts;
  for (const Vector<float> &loop : loops) {
    ptrs.append(loop.data());
    counts.append(int(loop.size() / 3));
  }
  if (params.source == CU_RELIEF_SOURCE_IMAGE) {
    ed_sketch_axis_x(sketch_ob, params.image_x);
  }
  return ed_sheet_relief_fade(sheet,
                              face_id,
                              ptrs.data(),
                              counts.data(),
                              int(ptrs.size()),
                              breaks.data(),
                              outer.data(),
                              params,
                              r_err,
                              r_report);
}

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
                   const Context &ctx)
{
  return run(body, ctx, [&](Object *host, Result &r) {
    const int face_id = ed_sheet_ref_face_resolve(host, face);
    if (face_id == 0) {
      r.lost_refs = 1;
      r.why = "the face the relief went into is gone";
      return;
    }
    const char *err = "The relief failed";
    r.ok = sketch_relief_run(sketch_ob, host, face_id, p, &err, nullptr, use) >= 0;
    if (!r.ok) {
      r.why = err;
    }
  });
}

}  // namespace sheet_op

}  // namespace blender
