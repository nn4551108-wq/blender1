/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Surface laws of an offset face: a plane, a cylinder or a cone, read from its carrier, moved by
 * a distance, and written back into the control net. A planar patch bounded only by trim edges
 * grows until it covers its moved boundary. The carrier is the authority and the net follows it;
 * this is the first piece of the shared local-edit core (step 1 of the 2026-11-16 diagnosis in
 * `memo/solid_feature_kernel_plan.md`).
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

/** #k_read_plane, and a cone as a #KPlane whose radius changes along its axis. */
bool k_read_law(const CurveSheetCarrier *carrier, KPlane &r)
{
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_CONE) {
    return k_read_plane(carrier, r);
  }
  r = {};
  r.carrier_id = carrier->carrier_id;
  r.nu_index = carrier->nu_index;
  r.o = d3f(carrier->origin);
  r.axis = d3f(carrier->axis);
  /* Near a right angle the cone is almost a plane across the axis, and the slope blows up. */
  if (math::length_squared(r.axis) < 1.0e-12f || !(fabs(carrier->angle) < M_PI_2 * 0.95)) {
    return false;
  }
  r.cylinder = true;
  r.axis = math::normalize(r.axis);
  r.n = r.axis;
  r.radius = float(carrier->radius);
  r.slope = float(std::tan(carrier->angle));
  return r.radius >= 0.0f;
}

/**
 * Offset a cylinder or a cone by `distance`. A positive distance grows the radius, on a boss and
 * in a bore alike; the outward side of the face is not consulted. Every point of a cone moves by
 * `distance` along the normal away from the axis, so the radius at the origin grows by
 * `distance / cos(angle)` and the angle stays.
 */
static void k_law_offset_axial(KPlane &law, const float distance)
{
  law.radius += distance * sqrtf(1.0f + law.slope * law.slope);
}

/** The normal of a cylinder or a cone at `p`, pointing away from the axis. */
static float3 k_law_axial_normal(const KPlane &law, const float3 &p)
{
  const float3 axis = math::normalize(law.axis);
  const float3 rel = p - law.o;
  const float3 radial = rel - axis * math::dot(rel, axis);
  if (math::length_squared(radial) < 1.0e-16f) {
    return float3(0.0f);
  }
  return math::normalize(math::normalize(radial) - axis * law.slope);
}

/** The lowest and highest control point of `nu` along the axis of `law`. */
static void k_law_heights(const KPlane &law, const Nurb *nu, float &r_min, float &r_max)
{
  r_min = 1.0e30f;
  r_max = -1.0e30f;
  if (nu == nullptr || nu->bp == nullptr) {
    return;
  }
  const float3 axis = math::normalize(law.axis);
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    const float h = math::dot(float3(nu->bp[i].vec) - law.o, axis);
    r_min = std::min(r_min, h);
    r_max = std::max(r_max, h);
  }
}

/**
 * Move the control net of a cylinder or cone from `from` to `to`, which share the origin and the
 * axis. Each point is scaled about the axis by the ratio of the radii at its height. Pulling every
 * point onto the new surface would flatten a rational circle, whose off-curve points sit outside
 * it; scaling a cross-section keeps it a circle, and the lines of the surface stay straight.
 */
static void k_law_write_net(const KPlane &from, const KPlane &to, Nurb *nu)
{
  if (nu == nullptr || nu->bp == nullptr) {
    return;
  }
  const int n = nu->pntsu * nu->pntsv;
  for (int i = 0; i < n; i++) {
    const float3 p(nu->bp[i].vec);
    const float3 rel = p - to.o;
    const float height = math::dot(rel, to.axis);
    const float3 radial = rel - to.axis * height;
    const float old_radius = from.radius_at(height);
    const float scale = (old_radius > 1.0e-8f) ? to.radius_at(height) / old_radius : 1.0f;
    copy_v3_v3(nu->bp[i].vec, to.o + to.axis * height + radial * scale);
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
}

/**
 * Move the control net of a planar face with its plane. A control point on a moved corner is
 * left to #k_shift_nurbs, which puts it where the carriers now meet; every other one, the far
 * corner of a patch grown past its face, moves with the plane.
 */
static void k_law_translate_net(Nurb *nu, const float3 &move, const Span<KMoved> corners)
{
  if (nu == nullptr || nu->bp == nullptr) {
    return;
  }
  /* A 2x2 net has its corners pinned (#k_pin_quad), with the looser reach used there. */
  const float reach = (nu->pntsu == 2 && nu->pntsv == 2) ? 1.0e-4f : 1.0e-6f;
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    const float3 p(nu->bp[i].vec);
    bool on_corner = false;
    for (const KMoved &mv : corners) {
      on_corner |= math::distance_squared(p, mv.from) < reach;
    }
    if (!on_corner) {
      copy_v3_v3(nu->bp[i].vec, p + move);
    }
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
}

/**
 * The circle where a cylinder or cone `a` meets a coaxial one `b`, as the center on the axis of
 * `a`. False when they do not share their axis or do not cross.
 */
static bool k_law_coaxial_circle(const KPlane &a, const KPlane &b, float3 &r_center, float &r_radius)
{
  const float3 axis = math::normalize(a.axis);
  const float3 rel = b.o - a.o;
  if (fabsf(math::dot(axis, math::normalize(b.axis))) < 0.9999f ||
      math::length(rel - axis * math::dot(rel, axis)) > 1.0e-5f * (1.0f + math::length(rel)))
  {
    return false;
  }
  /* Heights along `axis` from `a.o`; `b` measures from its own origin, `shift` further on. */
  const float sense = (math::dot(axis, b.axis) > 0.0f) ? 1.0f : -1.0f;
  const float shift = math::dot(rel, axis);
  const float b_slope = b.slope * sense;
  const float den = a.slope - b_slope;
  if (fabsf(den) < 1.0e-7f) {
    return false;
  }
  /* a.radius + h a.slope = b.radius + (h - shift) b_slope. */
  const float h = (b.radius - b_slope * shift - a.radius) / den;
  r_radius = a.radius_at(h);
  r_center = a.o + axis * h;
  return r_radius > 0.0f;
}

/**
 * Grow the patch of a planar face so that `points` lie inside it, with the 2% margin the draft
 * leaves around a cap. The corners are scaled about the middle of the patch, read as a
 * parallelogram. A face with an edge on a side of the patch (a ledge on the cap of the prism that
 * cut it, its riser along that side) keeps its surface: what the patch stores goes through the
 * same scaling (#sheet_patch_remap), and the edges that are no longer on a side are measured as
 * trims (R1 and L2.1 of memo/local_edit_core_plan.md). Returns whether the patch changed; its
 * curves then need their UVs again.
 */
static bool k_cover_plane_patch(Curve *cu, const CurveSheetFace *face, const Span<float3> points)
{
  const CurveSheetCarrier *carrier = (face != nullptr) ? face_carrier(cu, face) : nullptr;
  /* A plane on a larger patch of the same parameters, a refined one, is read as its quad. */
  if (carrier != nullptr && carrier->kind == CU_SHEET_CARRIER_PLANE) {
    sheet_plane_patch_as_quad(cu, face->nu_index);
  }
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE || nu == nullptr ||
      nu->bp == nullptr || nu->pntsu != 2 || nu->pntsv != 2 || nu->orderu != 2 ||
      nu->orderv != 2 || points.is_empty())
  {
    return false;
  }
  bool on_side = false;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    on_side |= edge.nu_index == face->nu_index && edge.side >= 0;
  }
  const float3 c00(nu->bp[0].vec), c10(nu->bp[1].vec), c01(nu->bp[2].vec), c11(nu->bp[3].vec);
  const float3 mid = (c00 + c10 + c01 + c11) * 0.25f;
  const float3 eu = (c10 - c00 + c11 - c01) * 0.5f;
  const float3 ev = (c01 - c00 + c11 - c10) * 0.5f;
  const float guu = math::dot(eu, eu), guv = math::dot(eu, ev), gvv = math::dot(ev, ev);
  const float det = guu * gvv - guv * guv;
  if (!(det > 1.0e-20f)) {
    return false;
  }
  /* Inside the patch both coordinates about the middle are within a half. */
  float reach = 0.0f;
  for (const float3 &p : points) {
    const float3 d = p - mid;
    const float du = math::dot(d, eu), dv = math::dot(d, ev);
    const float a = (du * gvv - dv * guv) / det;
    const float b = (dv * guu - du * guv) / det;
    reach = std::max({reach, fabsf(a), fabsf(b)});
  }
  const float scale = reach * 1.02f / 0.5f;
  if (scale <= 1.0f) {
    return false;
  }
  /* With an edge on a side, a patch that already holds every point stays as it is: growing it
   * would only turn its sides into trims. The quad beside a moved face has its corners pinned or
   * moved to where the planes meet, and is no parallelogram, so whether it holds a point is read
   * on the patch itself, not from the parallelogram coordinates. */
  if (on_side) {
    const float tol = sheet_tol_of(cu);
    bool outside = false;
    for (const float3 &p : points) {
      float2 uv;
      project_point(nu, p, nullptr, sheet_sample_tol(cu), uv);
      float s[3];
      sheet_face_point(nu, std::clamp(uv.x, 0.0f, 1.0f), std::clamp(uv.y, 0.0f, 1.0f), s);
      if (math::distance(float3(s), p) > tol) {
        outside = true;
        break;
      }
    }
    if (!outside) {
      return false;
    }
  }
  for (int i = 0; i < 4; i++) {
    const float3 p(nu->bp[i].vec);
    copy_v3_v3(nu->bp[i].vec, mid + (p - mid) * scale);
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  if (on_side) {
    /* A point at `uv` on the old patch is at `0.5 + (uv - 0.5) / scale` on the grown one. */
    SheetPatchMap map;
    map.col_u = float2(1.0f / scale, 0.0f);
    map.col_v = float2(0.0f, 1.0f / scale);
    map.b = float2(0.5f * (1.0f - 1.0f / scale));
    sheet_patch_remap(cu, face->nu_index, map, SheetSideRule::Measure);
  }
  return true;
}

/** Distance from `p` to the surface of `law`: a plane, a cylinder or a cone. */
static float k_law_distance(const KPlane &law, const float3 &p)
{
  if (!law.cylinder) {
    return fabsf(math::dot(p - law.o, math::normalize(law.n)));
  }
  const float3 axis = math::normalize(law.axis);
  const float3 rel = p - law.o;
  const float h = math::dot(rel, axis);
  const float rd = math::length(rel - axis * h);
  return fabsf(rd - law.radius_at(h)) / sqrtf(1.0f + law.slope * law.slope);
}
