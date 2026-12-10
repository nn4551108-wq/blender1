/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Read-only legacy surface transitions. The transition and both trimmed carriers are
 * explicit outputs; no source object, history, ID or shared control net is edited. */

#include <algorithm>
#include <cmath>

#include "BKE_curve.hh"
#include "BKE_lib_id.hh"
#include "BKE_nurbs_fit.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "DNA_object_types.h"
#include "GEO_sheet.hh"
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_surface_boolean.hh"
#include "GEO_sheet_surface_fillet.hh"
#include "GEO_sheet_transition.hh"
#include "MEM_guardedalloc.h"

namespace blender {

/** Take one already trimmed carrier, preserving the same rebuild used by raw Sheet Body. */
static Curve *transition_body(Nurb *surface,
                              const float4x4 &to_world,
                              const float4x4 &source_to_world = float4x4::identity())
{
  Curve *raw = BKE_id_new_nomain<Curve>(nullptr);
  BKE_curve_init(raw, OB_SURF);
  raw->flag |= CU_3D;
  const float4x4 to_local = math::invert(to_world);
  for (int i = 0; i < surface->pntsu * surface->pntsv; i++) {
    copy_v3_v3(surface->bp[i].vec,
               math::transform_point(
                   to_local, math::transform_point(source_to_world, float3(surface->bp[i].vec))));
  }
  BLI_addtail(&raw->nurb, surface);
  Curve *body = sheet_surface_body_copy(*raw, to_world);
  BKE_id_free(nullptr, raw);
  if (BLI_listbase_is_empty(&body->sheet_faces)) {
    BKE_id_free(nullptr, body);
    return nullptr;
  }
  return body;
}

/** Same selected-side, fixed 0.12 parameter strip as the legacy Trim Walls operation.
 * This preserves its historical meaning; it is not a new geometric wall-extension solver. */
static void blend_wall_loop(Nurb &wall, const float probe[3])
{
  int best_side = 0;
  float best = 1.0e30f;
  for (int side = 0; side < 4; side++) {
    float point[3], inward[3];
    side_point(&wall, side, 0.5f, point, inward);
    const float distance = len_v3v3(point, probe);
    if (distance < best) {
      best = distance;
      best_side = side;
    }
  }
  const float inset = 0.12f;
  Vector<float> uv;
  if (ELEM(best_side, CU_SHEET_SIDE_V0, CU_SHEET_SIDE_V1)) {
    const float v0 = best_side == CU_SHEET_SIDE_V0 ? 0.0f : 1.0f - inset;
    const float v1 = best_side == CU_SHEET_SIDE_V0 ? inset : 1.0f;
    uv.extend({0, v0, 1, v0, 1, v1, 0, v1});
  }
  else {
    const float u0 = best_side == CU_SHEET_SIDE_U0 ? 0.0f : 1.0f - inset;
    const float u1 = best_side == CU_SHEET_SIDE_U0 ? inset : 1.0f;
    uv.extend({u0, 0, u1, 0, u1, 1, u0, 1});
  }
  write_uv_trim(&wall, uv, CU_TRIM_INTERIOR);
}

static bool contact_trim(Nurb &wall, const Vector<float> &uv, const int type, const int owner)
{
  /* Replace only this transition's loops, adopting an unowned exterior as legacy SSI does.
   * Other operations' exterior and hole loops remain separate. */
  bool adopted_exterior = false;
  for (NurbTrim &trim : listbase_typed<NurbTrim>(wall.trims).items_mutable()) {
    if (trim.owner_id == owner || (type == CU_TRIM_EXTERIOR && trim.type == CU_TRIM_EXTERIOR &&
                                   trim.owner_id == 0 && !adopted_exterior))
    {
      adopted_exterior |= trim.type == CU_TRIM_EXTERIOR;
      BLI_remlink(&wall.trims, &trim);
      BKE_nurbTrim_free(&trim);
    }
  }
  if (!surface_boolean::attach_trim(&wall, uv.data(), uv.size() / 2, type)) {
    return false;
  }
  wall.trims.last()->owner_id = owner;
  return true;
}

bool sheet_node_transition(const float4x4 &to_world,
                           const Span<SurfaceSource> sources,
                           const CurveHistStep &parameters,
                           SurfaceTransitionResult &result,
                           std::string &r_error)
{
  const bool fillet = parameters.type == CU_HIST_FILLET;
  if ((!fillet && parameters.type != CU_HIST_BLEND) || sources.size() < 2 ||
      (fillet && sources.size() != 2))
  {
    r_error = "A surface transition needs two selected surfaces (and optional Blend guides)";
    return false;
  }
  const float determinant = math::determinant(to_world);
  if (!std::isfinite(determinant) || std::abs(determinant) < 1e-20f) {
    r_error = "The transition destination transform is singular or non-finite";
    return false;
  }
  /* SSI must evaluate the original local controls before transforming positions/derivatives.
   * Baking world coordinates first changes float cancellation and periodic tracing seeds. */
  Nurb *walls[2] = {sheet_surface_working_curve(sources[0], !fillet),
                    sheet_surface_working_curve(sources[1], !fillet)};
  for (Nurb *wall : walls) {
    if (!wall || wall->pntsv < 2 || !wall->bp) {
      for (Nurb *allocated : walls) {
        if (allocated) {
          BKE_nurb_free(allocated);
        }
      }
      r_error = "A transition input must select a valid NURBS carrier surface";
      return false;
    }
  }
  SurfaceTransitionResult made;
  const char *error = nullptr;
  if (fillet) {
    Surf a, b;
    surf_init(a, walls[0], sources[0].to_world);
    surf_init(b, walls[1], sources[1].to_world);
    surface_fillet::Result computed;
    const bool ok = surface_fillet::compute(a,
                                            b,
                                            parameters.param_radius,
                                            parameters.param_profile,
                                            parameters.param_reverse != 0,
                                            computed,
                                            &error);
    if (ok) {
      int owner = parameters.owner_id;
      if (owner <= 0) {
        owner = 1;
        for (Nurb *wall : walls) {
          for (const NurbTrim &trim : wall->trims) {
            owner = std::max(owner, trim.owner_id + 1);
          }
        }
      }
      const bool trimmed = contact_trim(*walls[0], computed.trim_a, computed.type_a, owner) &&
                           contact_trim(*walls[1], computed.trim_b, computed.type_b, owner);
      if (trimmed) {
        made.surface = transition_body(computed.surface, to_world);
        made.wall_a = transition_body(BKE_nurb_duplicate(walls[0]), to_world, sources[0].to_world);
        made.wall_b = transition_body(BKE_nurb_duplicate(walls[1]), to_world, sources[1].to_world);
      }
      else {
        BKE_nurb_free(computed.surface);
        error = "Could not build the surface transition's contact trims";
      }
    }
    BKE_nurb_free(walls[0]);
    BKE_nurb_free(walls[1]);
  }
  else {
    if (sheet_node_surface(to_world, sources, parameters, &made.surface, r_error)) {
      const Nurb *bridge = made.surface->nurb.first();
      if (bridge && bridge->pntsv >= 2) {
        for (int side = 0; side < 2; side++) {
          const int row = side == 0 ? 0 : bridge->pntsv - 1;
          const float3 probe = math::transform_point(
              to_world, float3(bridge->bp[row * bridge->pntsu + bridge->pntsu / 2].vec));
          blend_wall_loop(*walls[side], probe);
        }
        made.wall_a = transition_body(walls[0], to_world);
        made.wall_b = transition_body(walls[1], to_world);
        walls[0] = walls[1] = nullptr;
      }
    }
    for (Nurb *wall : walls) {
      if (wall) {
        BKE_nurb_free(wall);
      }
    }
  }
  if (!made.surface || !made.wall_a || !made.wall_b) {
    for (Curve *curve : {made.surface, made.wall_a, made.wall_b}) {
      if (curve) {
        BKE_id_free(nullptr, curve);
      }
    }
    if (error) {
      r_error = error;
    }
    if (r_error.empty()) {
      r_error = "The transition could not build all three output surfaces";
    }
    return false;
  }
  result = made;
  return true;
}

}  // namespace blender
