/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Face outlines for drawing, and the offset slab built from them.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

/**
 * The offset of the carrier of `face` by `distance` out of the body, over the normalized
 * parameters `lo` to `hi`, which may run past [0, 1] across the seam of a closed carrier.
 * Dense samples fitted to an open surface, in world space.
 */
static Nurb *carrier_offset_patch(Object *ob,
                                  const CurveSheetFace *face,
                                  const float2 &lo,
                                  const float2 &hi,
                                  const float distance)
{
  namespace fit = bke::nurbs_fit;
  Curve *cu = id_cast<Curve *>(ob->data);
  const Nurb *nu = nurb_at(cu, face->nu_index);
  if (nu == nullptr) {
    return nullptr;
  }
  const bool cyclic[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
  const float sense = (face->sense < 0) ? -1.0f : 1.0f;
  const float4x4 &to_world = ob->object_to_world();
  constexpr int n = 49;
  Nurb *samples = ed_nurb_new_surface(n, n, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (samples == nullptr) {
    return nullptr;
  }
  Vector<float> params(n);
  Vector<float3> pts;
  for (int k = 0; k < n; k++) {
    params[k] = float(k) / float(n - 1);
  }
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      float2 uv(lo.x + (hi.x - lo.x) * params[i], lo.y + (hi.y - lo.y) * params[j]);
      for (int axis = 0; axis < 2; axis++) {
        uv[axis] = cyclic[axis] ? uv[axis] - floorf(uv[axis]) : clamp_f(uv[axis], 0.0f, 1.0f);
      }
      float3 p, normal;
      sheet_face_point(nu, uv.x, uv.y, p);
      if (!carrier_normal_uv(nu, uv, normal)) {
        BKE_nurb_free(samples);
        return nullptr;
      }
      const float3 w = math::transform_point(to_world, p + normal * (sense * distance));
      BPoint *bp = &samples->bp[j * n + i];
      copy_v3_v3(bp->vec, w);
      bp->vec[3] = 1.0f;
      pts.append(w);
    }
  }
  /* The fit takes at most a row per two samples. A carrier whose curvature jumps at its knots,
   * as the NURBS sphere primitive, needs that many in both directions, and a direction that
   * misses stays faceted, which leaves the edges on it nothing to fillet. */
  const float tol = fit::tolerance_from_points(pts);
  fit::FitStats stats_u, stats_v;
  Nurb *patch = fit::fit_surface(*samples,
                                 params,
                                 params,
                                 fit::default_order,
                                 tol,
                                 fit::max_fit_rows,
                                 &stats_u,
                                 &stats_v);
  if (patch == nullptr) {
    /* The samples are a valid surface too, only a faceted one. */
    return samples;
  }
  BKE_nurb_free(samples);
  patch->resolu = short(fit::display_resolution(stats_u));
  patch->resolv = short(fit::display_resolution(stats_v));
  return patch;
}

Object *ed_sheet_face_slab(Object *sheet,
                           const int face_id,
                           const Span<float3> world_pts,
                           const float lo,
                           const float hi,
                           const char **r_msg)
{
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    *r_msg = "No sheet body to offset";
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  const CurveSheetFace *face = face_by_id(cu, face_id);
  const Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (nu == nullptr || world_pts.is_empty()) {
    *r_msg = "The sketch is not on a face of the body";
    return nullptr;
  }
  /* Where the points lie on the carrier, unwrapped across a seam. */
  const bool cyclic[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
  const float4x4 to_local = math::invert(sheet->object_to_world());
  const float stol = sheet_sample_tol(cu);
  float2 mn(1.0e30f), mx(-1.0e30f), prev(0.0f);
  for (int k = 0; k < world_pts.size(); k++) {
    float2 uv;
    project_point(nu, math::transform_point(to_local, world_pts[k]), (k > 0) ? &prev : nullptr, stol, uv);
    for (int axis = 0; axis < 2; axis++) {
      if (cyclic[axis] && k > 0) {
        uv[axis] -= floorf(uv[axis] - prev[axis] + 0.5f);
      }
    }
    prev = uv;
    mn = math::min(mn, uv);
    mx = math::max(mx, uv);
  }
  /* The walls of the extrude meet the face a little outside where the points project, on a
   * face that bends away from the sketch plane. The slab reaches well past them: a fillet
   * along the rim of a deboss later rolls on the floor, outside the sketch by its radius. */
  for (int axis = 0; axis < 2; axis++) {
    const float span = mx[axis] - mn[axis];
    float pad = std::max(0.35f * span, 0.04f);
    if (cyclic[axis] && span + 2.0f * pad > 0.95f) {
      *r_msg = "The sketch wraps too far around the face";
      return nullptr;
    }
    pad = std::max(pad, cyclic[axis] ? std::min(span, 0.5f * (0.9f - span)) : span);
    mn[axis] -= pad;
    mx[axis] += pad;
    if (!cyclic[axis]) {
      mn[axis] = std::max(mn[axis], 0.0f);
      mx[axis] = std::min(mx[axis], 1.0f);
    }
  }
  Nurb *bottom = carrier_offset_patch(sheet, face, mn, mx, lo);
  Nurb *top = carrier_offset_patch(sheet, face, mn, mx, hi);
  if (bottom == nullptr || top == nullptr) {
    if (bottom != nullptr) {
      BKE_nurb_free(bottom);
    }
    if (top != nullptr) {
      BKE_nurb_free(top);
    }
    *r_msg = "Could not offset the face";
    return nullptr;
  }
  Vector<Nurb *> walls;
  thicken_walls(bottom, top, walls);
  Object *slab = ed_sheet_node_surface_new(bottom, "Slab");
  Curve *slab_cu = id_cast<Curve *>(slab->data);
  slab_cu->sheet_tol = cu->sheet_tol;
  BLI_addtail(&slab_cu->nurb, top);
  for (Nurb *wall : walls) {
    BLI_addtail(&slab_cu->nurb, wall);
  }
  slab_cu->sheet_kind = CU_SHEET_KIND_SOLID;
  sheet_rebuild(slab);
  sheet_assign_kind(slab_cu);
  sheet_sync_trims(slab, slab_cu);
  return slab;
}
