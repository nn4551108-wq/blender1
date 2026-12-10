/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The solid an offset adds, clipped where it runs out of the body (D5 of
 * memo/local_edit_core_plan.md). A face grown so far that it passes through a face it was not
 * next to and out into the air beyond stops at that face: the part of what it sweeps past the
 * face is cut off before the Union, so the face it ran into stays where it was. Running into a
 * face is not running out: the riser of a slot grown into the wall across the slot fills the
 * slot, and the wall's inner face goes. Only a face the grown solid crosses from inside the body
 * to outside clips it, the way the face it grows from points.
 * Part of sheet_kernel.inc; included there after the patch builders it uses.
 */

/**
 * A planar cap over the triangle `c`: a patch on its plane over the rectangle around it with a
 * margin, trimmed to the triangle, the way an extruded sketch region holds its caps. A patch with
 * a side drawn together to a corner has a pole whose parameter line the arrangement cannot walk
 * when the cap is cut. `along_outward` points the patch's normal along (c1 - c0) x (c2 - c0).
 */
static Nurb *k_triangle_cap_nurb(const Span<float3> c, const bool along_outward)
{
  const float3 e0 = c[1] - c[0];
  const float3 n = math::cross(e0, c[2] - c[0]);
  if (math::length_squared(n) < 1.0e-20f || math::length_squared(e0) < 1.0e-20f) {
    return nullptr;
  }
  const float3 x = math::normalize(e0);
  const float3 y = math::normalize(math::cross(math::normalize(n), x));
  float x0 = 1.0e30f, x1 = -1.0e30f, y0 = 1.0e30f, y1 = -1.0e30f;
  for (const float3 &p : c) {
    const float3 d = p - c[0];
    x0 = std::min(x0, math::dot(d, x));
    x1 = std::max(x1, math::dot(d, x));
    y0 = std::min(y0, math::dot(d, y));
    y1 = std::max(y1, math::dot(d, y));
  }
  const float pad = 0.02f * std::max(x1 - x0, y1 - y0);
  x0 -= pad;
  x1 += pad;
  y0 -= pad;
  y1 += pad;
  auto corner = [&](const float s, const float t) { return c[0] + x * s + y * t; };
  /* Along the normal the patch runs U along x, V along y; the other way U along y. */
  const float3 p00 = corner(x0, y0);
  const float3 pu = along_outward ? corner(x1, y0) : corner(x0, y1);
  const float3 pv = along_outward ? corner(x0, y1) : corner(x1, y0);
  Nurb *nu = k_quad_nurb(p00, pu, pv, pu + (pv - p00));
  if (nu == nullptr) {
    return nullptr;
  }
  Vector<float> uv;
  const float3 du = pu - p00, dv = pv - p00;
  for (const float3 &p : c) {
    const float3 d = p - p00;
    uv.append(math::dot(d, du) / math::length_squared(du));
    uv.append(math::dot(d, dv) / math::length_squared(dv));
  }
  write_sheet_trim(nu, uv, CU_TRIM_EXTERIOR);
  return nu;
}

/**
 * A prism over the three or four corners `base`, to as many corners `top`: a side for each edge
 * and two caps. A triangle's caps are trimmed planar patches (#k_triangle_cap_nurb). With `grow`
 * the solid lies on the side of the base its loop turns counter-clockwise around, else on the
 * other. Outside of Main (#sheet_tool_surface_new); the caller frees it.
 */
static Object *k_prism_tool(const char *name,
                            const Span<float3> base,
                            const Span<float3> top,
                            const bool grow)
{
  BLI_assert(base.size() == top.size() && ELEM(base.size(), 3, 4));
  const int n = int(base.size());
  Object *tool = sheet_tool_surface_new(name);
  Curve *tool_cu = id_cast<Curve *>(tool->data);
  for (int i = 0; i < n; i++) {
    const int a = i;
    const int b = (i + 1) % n;
    Nurb *nu = grow ? k_quad_nurb(base[a], base[b], top[a], top[b]) :
                      k_quad_nurb(base[a], top[a], base[b], top[b]);
    if (nu != nullptr) {
      BLI_addtail(&tool_cu->nurb, nu);
    }
  }
  auto add_cap = [&](const Span<float3> c, const bool along_outward) {
    Nurb *cap = nullptr;
    if (n == 4) {
      cap = along_outward ? k_quad_nurb(c[0], c[1], c[3], c[2]) :
                            k_quad_nurb(c[0], c[3], c[1], c[2]);
    }
    else {
      cap = k_triangle_cap_nurb(c, along_outward);
    }
    if (cap != nullptr) {
      BLI_addtail(&tool_cu->nurb, cap);
    }
  };
  /* The near cap points back along the move, the far cap points along it. */
  add_cap(base, !grow);
  add_cap(top, grow);
  sheet_rebuild(tool);
  sheet_sew(tool);
  return tool;
}

/** The direction a grown face moves at a point: one move for a plane, away from the axis for a
 * cylinder or a cone. */
struct KGrowDir {
  float3 move{0.0f};
  bool axial = false;
  float3 origin{0.0f};
  float3 axis{0.0f, 0.0f, 1.0f};

  float3 at(const float3 &p) const
  {
    if (!axial) {
      return math::normalize(move);
    }
    const float3 a = math::normalize(axis);
    const float3 rel = p - origin;
    const float3 radial = rel - a * math::dot(rel, a);
    return (math::length_squared(radial) > 1.0e-20f) ? math::normalize(radial) : float3(0.0f);
  }
};

/**
 * Whether the solid of `tool` crosses the planar `face` of `host` from inside the body to
 * outside: on some point of the face the tool lies on both sides of it, and the face points the
 * way the grown face moves there.
 */
static bool k_tool_exits_through(Curve *host,
                                 const CurveSheetFace &face,
                                 const float3 &outward,
                                 Curve *tool,
                                 const Span<int> tool_nus,
                                 const float3 &lo,
                                 const float3 &hi,
                                 const KGrowDir &dir)
{
  const Nurb *nu = nurb_at(host, face.nu_index);
  if (!is_face_nurb(nu)) {
    return false;
  }
  NurbRegion region;
  region_add_face(host, region, face.face_id);
  /* Small: what runs past the face can be thin, a few hundredths where a slanted face just gets
   * through. */
  const float step = std::max(0.1f * sheet_tol_of(host), 5.0e-4f);
  constexpr int N = 16;
  for (int j = 0; j < N; j++) {
    for (int i = 0; i < N; i++) {
      const float2 uv((float(i) + 0.5f) / N, (float(j) + 0.5f) / N);
      if (!region_contains(region, uv)) {
        continue;
      }
      float co[3];
      sheet_face_point(nu, uv.x, uv.y, co);
      const float3 p(co);
      bool inside_box = true;
      for (int k = 0; k < 3; k++) {
        inside_box &= p[k] >= lo[k] - step && p[k] <= hi[k] + step;
      }
      if (!inside_box || math::dot(outward, dir.at(p)) <= 0.05f) {
        continue;
      }
      const float3 behind = p - outward * step;
      const float3 ahead = p + outward * step;
      if (body_contains(tool, Vector<int>(tool_nus), behind) &&
          body_contains(tool, Vector<int>(tool_nus), ahead))
      {
        return true;
      }
    }
  }
  return false;
}

/**
 * Cut off the part of `tool` past every face of `host` it runs out through (D5). `moved_face_id`
 * and the faces next to it are left out: the tool's sides lie on those. `r_empty` is set when
 * nothing of the tool is left. False when a cut fails; the tool is then as it was cut so far.
 */
static bool k_clip_grow_tool(Object *host,
                             Object *tool,
                             const int moved_face_id,
                             const KGrowDir &dir,
                             bool &r_empty,
                             const char **r_err)
{
  r_empty = false;
  Curve *hcu = id_cast<Curve *>(host->data);
  Curve *tcu = id_cast<Curve *>(tool->data);
  const float tol = std::max(sheet_tol_of(hcu), sheet_sample_tol(hcu));
  if (BLI_listbase_is_empty(&tcu->sheet_faces)) {
    sheet_rebuild(tool);
    tcu = id_cast<Curve *>(tool->data);
  }
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (const Nurb &nu : tcu->nurb) {
    for (int i = 0; nu.bp != nullptr && i < nu.pntsu * nu.pntsv; i++) {
      lo = math::min(lo, float3(nu.bp[i].vec));
      hi = math::max(hi, float3(nu.bp[i].vec));
    }
  }
  if (lo.x > hi.x) {
    return true;
  }
  const Vector<int> tool_nus = sheet_carrier_nurbs(tcu);
  /* The planes to clip at, one for each face it runs out through; faces on one plane once. */
  Vector<KPlane> planes;
  for (const CurveSheetFace &face : hcu->sheet_faces) {
    if (face.face_id == moved_face_id || k_faces_adjacent(hcu, moved_face_id, face.face_id)) {
      continue;
    }
    KPlane plane;
    if (!k_read_plane(face_carrier(hcu, &face), plane) || plane.cylinder) {
      continue;
    }
    const float3 outward = k_outward(hcu, &face, plane.n);
    float reach = -1.0e30f;
    for (int k = 0; k < 8; k++) {
      const float3 c((k & 1) ? hi.x : lo.x, (k & 2) ? hi.y : lo.y, (k & 4) ? hi.z : lo.z);
      reach = std::max(reach, math::dot(outward, c - plane.o));
    }
    if (reach <= tol) {
      continue;
    }
    bool seen = false;
    for (const KPlane &q : planes) {
      seen |= math::dot(q.n, outward) > 1.0f - 1.0e-5f &&
              fabsf(math::dot(q.n, plane.o - q.o)) <= tol;
    }
    if (seen || !k_tool_exits_through(hcu, face, outward, tcu, tool_nus, lo, hi, dir)) {
      continue;
    }
    plane.n = outward;
    planes.append(plane);
  }
  for (const KPlane &plane : planes) {
    /* A box on the outer side of the plane, over all of the tool. */
    const float3 n = math::normalize(plane.n);
    const float3 ref = (fabsf(n.z) < 0.9f) ? float3(0.0f, 0.0f, 1.0f) : float3(1.0f, 0.0f, 0.0f);
    const float3 e1 = math::normalize(math::cross(n, ref));
    const float3 e2 = math::cross(n, e1);
    float s0 = 1.0e30f, s1 = -1.0e30f, t0 = 1.0e30f, t1 = -1.0e30f, h1 = 0.0f;
    for (int k = 0; k < 8; k++) {
      const float3 c((k & 1) ? hi.x : lo.x, (k & 2) ? hi.y : lo.y, (k & 4) ? hi.z : lo.z);
      const float3 d = c - plane.o;
      s0 = std::min(s0, math::dot(d, e1));
      s1 = std::max(s1, math::dot(d, e1));
      t0 = std::min(t0, math::dot(d, e2));
      t1 = std::max(t1, math::dot(d, e2));
      h1 = std::max(h1, math::dot(d, n));
    }
    const float margin = 0.1f * math::distance(lo, hi) + 10.0f * tol;
    s0 -= margin;
    s1 += margin;
    t0 -= margin;
    t1 += margin;
    h1 += margin;
    const float3 base[4] = {plane.o + e1 * s0 + e2 * t0,
                            plane.o + e1 * s1 + e2 * t0,
                            plane.o + e1 * s1 + e2 * t1,
                            plane.o + e1 * s0 + e2 * t1};
    const float3 top[4] = {base[0] + n * h1, base[1] + n * h1, base[2] + n * h1, base[3] + n * h1};
    Object *box = k_prism_tool("OffsetClip", Span<float3>(base, 4), Span<float3>(top, 4), true);
    const char *msg = "The part of the offset past a face could not be cut off";
    const int status = ed_sheet_boolean_tool(tool, box, 1, &msg);
    sheet_tool_surface_free(box);
    if (status < 0) {
      *r_err = msg;
      return false;
    }
    if (BLI_listbase_is_empty(&id_cast<Curve *>(tool->data)->sheet_faces)) {
      r_empty = true;
      return true;
    }
  }
  return true;
}
