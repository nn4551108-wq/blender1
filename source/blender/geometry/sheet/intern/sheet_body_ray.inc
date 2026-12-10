/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Ray tests against the faces of a sheet, for face picking.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

bool ed_sheet_ray_face(Object *sheet, const float orig[3], const float dir[3], SheetFaceHit *r_hit)
{
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    return false;
  }
  const float4x4 &to_world = sheet->object_to_world();
  const float4x4 to_local = math::invert(to_world);
  /* The direction is not normalized in local space, so `t` stays the world ray parameter. */
  const float3 lo = math::transform_point(to_local, float3(orig));
  const float3 ld = math::transform_direction(to_local, float3(dir));

  /* Nearest hit on the tessellated faces; each face tests only its own loops, since the inner
   * face of an imprint lies in the hole of the face around it. */
  const CurveSheetFace *best_face = nullptr;
  float best_t = 1.0e30f;
  float2 best_uv(0.0f);
  for (const CurveSheetFace &face : cu->sheet_faces) {
    Nurb *nu = nurb_at(cu, face.nu_index);
    if (nu == nullptr || nu->bp == nullptr || !is_face_nurb(nu)) {
      continue;
    }
    NurbRegion region;
    region_add_face(cu, region, face.face_id);
    const bool bilinear = nu->pntsu == 2 && nu->pntsv == 2;
    const int n = bilinear ? 1 : std::clamp(4 * std::max(nu->pntsu, nu->pntsv), 12, 32);
    Array<float3> grid((n + 1) * (n + 1));
    for (int j = 0; j <= n; j++) {
      for (int i = 0; i <= n; i++) {
        sheet_face_point(nu, float(i) / float(n), float(j) / float(n), grid[j * (n + 1) + i]);
      }
    }
    auto try_tri = [&](const int ia,
                       const int ib,
                       const int ic,
                       const float2 &ua,
                       const float2 &ub,
                       const float2 &uc) {
      float t = 0.0f, nd = 0.0f, wb = 0.0f, wc = 0.0f;
      if (!ray_triangle_uv(lo, ld, grid[ia], grid[ib], grid[ic], &t, &nd, &wb, &wc) || t >= best_t)
      {
        return;
      }
      const float2 uv = ua * (1.0f - wb - wc) + ub * wb + uc * wc;
      if (!region_contains(region, uv)) {
        return;
      }
      best_t = t;
      best_uv = uv;
      best_face = &face;
    };
    for (int j = 0; j < n; j++) {
      for (int i = 0; i < n; i++) {
        const int i00 = j * (n + 1) + i, i10 = i00 + 1, i01 = i00 + n + 1, i11 = i01 + 1;
        const float2 u00(float(i) / n, float(j) / n), u10(float(i + 1) / n, float(j) / n);
        const float2 u01(float(i) / n, float(j + 1) / n), u11(float(i + 1) / n, float(j + 1) / n);
        try_tri(i00, i10, i11, u00, u10, u11);
        try_tri(i00, i11, i01, u00, u11, u01);
      }
    }
  }
  if (best_face == nullptr) {
    return false;
  }

  Nurb *nu = nurb_at(cu, best_face->nu_index);
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  float3 p = lo + ld * best_t;
  float3 n(0.0f);
  float3 plane_n;
  const bool planar = face_plane(cu, best_face, tol, plane_n);
  float2 uv = best_uv;
  if (planar) {
    /* The exact plane, not the chord of the tessellation. */
    const CurveSheetCarrier *carrier = face_carrier(cu, best_face);
    const float3 o = d3f(carrier->origin);
    n = plane_n;
    p -= n * math::dot(p - o, n);
    project_point(nu, p, &uv, tol, uv);
  }
  else {
    project_point(nu, p, &best_uv, tol, uv);
    sheet_face_point(nu, uv.x, uv.y, p);
    if (!carrier_normal_uv(nu, uv, n)) {
      return false;
    }
  }
  /* The carrier normal is dU x dV; the sense of the face turns it out of the body. */
  if (best_face->sense != 0) {
    n *= float(best_face->sense);
  }
  else if (math::dot(n, ld) > 0.0f) {
    n = -n;
  }
  const float3 wp = math::transform_point(to_world, p);
  float3 wn = math::transform_direction(math::transpose(to_local), n);
  if (math::length_squared(wn) < 1.0e-24f) {
    return false;
  }
  wn = math::normalize(wn);
  r_hit->face_id = best_face->face_id;
  r_hit->t = best_t;
  copy_v3_v3(r_hit->co, wp);
  copy_v3_v3(r_hit->normal, wn);
  r_hit->planar = planar;
  r_hit->uv[0] = uv.x;
  r_hit->uv[1] = uv.y;
  r_hit->has_edge_dir = false;
  float edge_best = 1.0e30f;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (edge.face_id != best_face->face_id || curve == nullptr ||
        curve->curve_kind != CU_SHEET_CURVE_KIND_LINE)
    {
      continue;
    }
    const float dist = dist_to_line_segment_v3(p, edge.a, edge.b);
    float3 along = math::transform_direction(to_world, float3(edge.b) - float3(edge.a));
    along -= wn * math::dot(along, wn);
    if (dist < edge_best && math::length_squared(along) > 1.0e-20f) {
      edge_best = dist;
      copy_v3_v3(r_hit->edge_dir, math::normalize(along));
      r_hit->has_edge_dir = true;
    }
  }
  return true;
}

bool ed_sheet_face_frame(Object *sheet, const int face_id, float r_co[3], float r_normal[3])
{
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  const CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr) {
    return false;
  }
  /* Prefer the center, but keep the point on the retained face when it has a hole or
   * a concave boundary. A handle in a removed region cannot be reliably re-grabbed. */
  float inside[3];
  face_centroid(cu, face_id, inside);
  Nurb *nu = nurb_at(cu, face->nu_index);
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  float2 uv(0.5f);
  project_point(nu, inside, nullptr, tol, uv);
  NurbRegion region;
  region_add_face(cu, region, face_id);
  if (!region_contains(region, uv)) {
    face_inside_point(cu, face_id, inside);
    project_point(nu, inside, nullptr, tol, uv);
  }
  float3 n;
  float3 plane_n;
  if (face_plane(cu, face, tol, plane_n)) {
    n = plane_n;
  }
  else if (!carrier_normal_uv(nu, uv, n)) {
    return false;
  }
  if (face->sense != 0) {
    n *= float(face->sense);
  }
  const float4x4 &to_world = sheet->object_to_world();
  const float3 wp = math::transform_point(to_world, float3(inside));
  float3 wn = math::transform_direction(math::transpose(math::invert(to_world)), n);
  if (math::length_squared(wn) < 1.0e-24f) {
    return false;
  }
  wn = math::normalize(wn);
  /* A face without a sense yet, on an open sheet: the hit from outside decides. */
  if (face->sense == 0) {
    SheetFaceHit hit;
    const float3 from = wp + wn * 10.0f;
    if (ed_sheet_ray_face(sheet, from, -wn, &hit) && hit.face_id == face_id) {
      wn = float3(hit.normal);
    }
  }
  copy_v3_v3(r_co, wp);
  copy_v3_v3(r_normal, wn);
  return true;
}
