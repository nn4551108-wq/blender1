/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Offset of a spherical face (L5.1 of memo/local_edit_core_plan.md): a dimple in a block or a
 * dome on it. The sphere keeps its center and its radius moves by the distance along the solid's
 * outward normal: a dimple gets shallower with a positive distance, a dome bigger. The control
 * net is scaled about the center, which keeps a rational sphere exact and its parameters where
 * they were. Each edge is a circle where the sphere meets a plane; every sample keeps its angle
 * around the plane's normal through the center and goes onto the new circle.
 *
 * A face on its own, with planes beside it, and no corner where two of those planes meet. A
 * circle that would leave its plane or run into another edge of it changes the topology and is
 * refused with the reason.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

static void k_offset_cover_planes(KOffset &ko);
static void k_offset_drop_trims(KOffset &ko);

/** +1 when the solid's outward normal on the spherical `face` points away from `center` (a dome),
 * -1 when it points to it (a dimple). */
static float k_sphere_outward(Curve *cu, const CurveSheetFace *face, const float3 &center)
{
  const Nurb *nu = nurb_at(cu, face->nu_index);
  float co[3];
  face_inside_point(cu, face->face_id, co);
  float2 uv;
  project_point(nu, co, nullptr, sheet_sample_tol(cu), uv);
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  constexpr float h = 1.0e-3f;
  auto at = [&](float u, float v) {
    u = cyc_u ? u - floorf(u) : std::clamp(u, 0.0f, 1.0f);
    v = cyc_v ? v - floorf(v) : std::clamp(v, 0.0f, 1.0f);
    float p[3];
    sheet_face_point(nu, u, v, p);
    return float3(p);
  };
  const float3 n = math::cross(at(uv.x + h, uv.y) - at(uv.x - h, uv.y),
                               at(uv.x, uv.y + h) - at(uv.x, uv.y - h));
  const float3 p = at(uv.x, uv.y);
  if (math::length_squared(n) < 1.0e-20f) {
    return 1.0f;
  }
  return (math::dot(k_outward(cu, face, n), p - center) < 0.0f) ? -1.0f : 1.0f;
}

/** Where the sphere of `center`, `radius` meets `plane`: the circle's center and radius. */
static bool k_sphere_plane_circle(const float3 &center,
                                  const float radius,
                                  const KPlane &plane,
                                  float3 &r_center,
                                  float &r_radius)
{
  const float3 n = math::normalize(plane.n);
  const float h = math::dot(n, plane.o - center);
  if (fabsf(h) >= radius) {
    return false;
  }
  r_center = center + n * h;
  r_radius = sqrtf(radius * radius - h * h);
  return true;
}

/**
 * Where a torus of `origin`, `axis`, `major`, `minor` meets the plane across its axis at height `h`
 * from its origin: two circles around the axis, the outer and the inner, or one at the top or
 * bottom of the tube. `r_radius` is the one nearest `near_radius`.
 */
static bool k_torus_plane_circle(const float major,
                                 const float minor,
                                 const float h,
                                 const float near_radius,
                                 float &r_radius)
{
  if (fabsf(h) > minor) {
    return false;
  }
  const float half = sqrtf(minor * minor - h * h);
  const float outer = major + half, inner = major - half;
  r_radius = (fabsf(outer - near_radius) <= fabsf(inner - near_radius)) ? outer : inner;
  return r_radius > 0.0f;
}

/** `p` taken to the circle around `axis` through `center` of `radius`, at the angle it has. */
static float3 k_onto_circle(const float3 &p,
                            const float3 &center,
                            const float3 &axis,
                            const float radius)
{
  const float3 a = math::normalize(axis);
  float3 radial = p - center;
  radial -= a * math::dot(radial, a);
  if (math::length_squared(radial) < 1.0e-20f) {
    return center;
  }
  return center + math::normalize(radial) * radius;
}

/**
 * +1 when the solid's outward normal on the toric `face` points away from the tube's center
 * circle (a bead), -1 when it points to it (a groove).
 */
static float k_torus_outward(Curve *cu,
                             const CurveSheetFace *face,
                             const float3 &origin,
                             const float3 &axis,
                             const float major)
{
  const Nurb *nu = nurb_at(cu, face->nu_index);
  float co[3];
  face_inside_point(cu, face->face_id, co);
  float2 uv;
  project_point(nu, co, nullptr, sheet_sample_tol(cu), uv);
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  constexpr float h = 1.0e-3f;
  auto at = [&](float u, float v) {
    u = cyc_u ? u - floorf(u) : std::clamp(u, 0.0f, 1.0f);
    v = cyc_v ? v - floorf(v) : std::clamp(v, 0.0f, 1.0f);
    float p[3];
    sheet_face_point(nu, u, v, p);
    return float3(p);
  };
  const float3 n = math::cross(at(uv.x + h, uv.y) - at(uv.x - h, uv.y),
                               at(uv.x, uv.y + h) - at(uv.x, uv.y - h));
  const float3 p = at(uv.x, uv.y);
  const float3 a = math::normalize(axis);
  const float3 r = p - origin;
  const float3 radial = r - a * math::dot(r, a);
  if (math::length_squared(n) < 1.0e-20f || math::length_squared(radial) < 1.0e-20f) {
    return 1.0f;
  }
  const float3 tube_center = origin + math::normalize(radial) * major;
  return (math::dot(k_outward(cu, face, n), p - tube_center) < 0.0f) ? -1.0f : 1.0f;
}

/**
 * Offset of a toric face: the tube radius moves by the distance along the solid's outward normal,
 * the ring around the axis stays. The net is scaled about the tube's center circle, row by row,
 * which keeps a rational torus exact. Each edge is a circle where the torus meets a plane across
 * its axis; it stays on its plane, on the side of the tube it was on.
 */
static KStage k_offset_torus_face(KOffset &ko, CurveSheetFace *face, const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  CurveSheetCarrier *carrier = face_carrier(cu, face);
  const float3 origin = d3f(carrier->origin);
  const float3 axis = math::normalize(d3f(carrier->axis));
  const float major = float(carrier->radius);
  const float minor = float(carrier->radius2);
  const float away = ko.radius_grows ? ko.distance :
                                       k_torus_outward(cu, face, origin, axis, major) *
                                           ko.distance;
  const float new_minor = minor + away;
  ko.away.add_overwrite(face->face_id, away);
  if (new_minor <= 4.0f * tol || new_minor >= major - 4.0f * tol) {
    *r_err = "The offset would make the tube vanish or reach the axis";
    return KStage::Failed;
  }
  struct Rim {
    CurveSheetCurve *curve;
    float h;
    float radius;
  };
  Vector<Rim> rims;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
    KPlane plane;
    Rim rim;
    rim.curve = curve_by_id(cu, edge.curve_id);
    if (other == nullptr || rim.curve == nullptr || rim.curve->co == nullptr ||
        rim.curve->vert_a_id != rim.curve->vert_b_id ||
        !k_read_plane(face_carrier(cu, other), plane) || plane.cylinder ||
        fabsf(math::dot(math::normalize(plane.n), axis)) < 1.0f - 1.0e-5f)
    {
      *r_err = "A torus can only be offset between planes across its axis so far";
      return KStage::Failed;
    }
    rim.h = math::dot(plane.o - origin, axis);
    const float3 r0 = curve_co(rim.curve, 0) - origin;
    const float old_radius = math::length(r0 - axis * math::dot(r0, axis));
    if (!k_torus_plane_circle(major, new_minor, rim.h, old_radius, rim.radius)) {
      *r_err = "The offset torus would no longer meet the plane beside it";
      return KStage::Failed;
    }
    /* The rim stays on the side of the tube it was on. */
    if ((old_radius - major) * (rim.radius - major) < 0.0f) {
      *r_err = "The offset torus would meet the plane beside it on the other side of the tube";
      return KStage::Failed;
    }
    rims.append(rim);
  }
  if (rims.is_empty() &&
      !(cu->sheet_kind == CU_SHEET_KIND_SOLID && BLI_listbase_count(&cu->sheet_faces) == 1))
  {
    *r_err = "The toric face has no edge to move";
    return KStage::Failed;
  }
  /* From here the sheet changes. */
  carrier->radius2 = double(new_minor);
  if (Nurb *nu = nurb_at(cu, face->nu_index)) {
    /* A rational torus is the tube circle's net turned around the axis by the ring circle's: a
     * control point lies at height y and at radius s * x, where (x, y) is a point of the tube's
     * net and s is 1 on the ring circle and more at the ring's off-curve points. Along the ring
     * direction the height stays, and the smallest radius of such a row is its x. The tube's
     * net scales about (major, 0); s stays. */
    const float scale = new_minor / minor;
    const int nu_u = nu->pntsu, nu_v = nu->pntsv;
    auto height = [&](const int i) { return math::dot(float3(nu->bp[i].vec) - origin, axis); };
    auto radius_of = [&](const int i) {
      const float3 r = float3(nu->bp[i].vec) - origin;
      return math::length(r - axis * math::dot(r, axis));
    };
    /* The ring runs along U when the height is the same along every row of U. */
    bool along_u = true;
    for (int j = 0; j < nu_v && along_u; j++) {
      for (int i = 1; i < nu_u && along_u; i++) {
        along_u = fabsf(height(j * nu_u + i) - height(j * nu_u)) <= 1.0e-4f;
      }
    }
    const int rows = along_u ? nu_v : nu_u;
    const int along = along_u ? nu_u : nu_v;
    auto index = [&](const int row, const int k) {
      return along_u ? row * nu_u + k : k * nu_u + row;
    };
    for (int row = 0; nu->bp != nullptr && row < rows; row++) {
      float x = 1.0e30f;
      for (int k = 0; k < along; k++) {
        x = std::min(x, radius_of(index(row, k)));
      }
      if (!(x > 1.0e-12f)) {
        continue;
      }
      const float new_x = major + (x - major) * scale;
      for (int k = 0; k < along; k++) {
        const int i = index(row, k);
        const float3 r = float3(nu->bp[i].vec) - origin;
        const float h = math::dot(r, axis);
        const float3 radial = r - axis * h;
        const float rho = math::length(radial);
        if (rho < 1.0e-12f) {
          continue;
        }
        const float s = rho / x;
        copy_v3_v3(nu->bp[i].vec, origin + axis * (h * scale) + radial * (s * new_x / rho));
      }
    }
    BKE_nurbs_cached_UV_mesh_clear(nu, true);
  }
  Map<int, float3> moved_verts;
  for (Rim &rim : rims) {
    const float3 center = origin + axis * rim.h;
    Vector<float3> co;
    for (int i = 0; i < rim.curve->co_num; i++) {
      co.append(k_onto_circle(curve_co(rim.curve, i), center, axis, rim.radius));
    }
    const short flag = rim.curve->curve_flag;
    curve_set_co(rim.curve, co);
    curve_set_circle(rim.curve, center, axis, rim.radius, tol, flag);
    k_reproject_curve(cu, rim.curve);
    moved_verts.add_overwrite(rim.curve->vert_a_id, co.first());
  }
  for (const auto item : moved_verts.items()) {
    if (CurveSheetVertex *vert = vert_by_id(cu, item.key)) {
      ko.moves.append({item.key, float3(vert->co), item.value});
      vert_set(vert, item.value);
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id)) {
      copy_v3_v3(edge.a, va->co);
    }
    if (const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id)) {
      copy_v3_v3(edge.b, vb->co);
    }
  }
  k_offset_cover_planes(ko);
  sheet_assign_kind(cu);
  sheet_sync_trims(ko.ob, cu);
  k_offset_drop_trims(ko);
  return KStage::Done;
}

static KStage k_offset_sphere_face(KOffset &ko, CurveSheetFace *face, const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  CurveSheetCarrier *carrier = face_carrier(cu, face);
  const float3 center = d3f(carrier->origin);
  const float radius = float(carrier->radius);
  const float away = ko.radius_grows ? ko.distance :
                                       k_sphere_outward(cu, face, center) * ko.distance;
  const float new_radius = radius + away;
  ko.away.add_overwrite(face->face_id, away);
  if (new_radius <= 4.0f * tol) {
    *r_err = "The offset would remove the spherical face";
    return KStage::Failed;
  }
  /* Each edge: the plane across it, and the new circle there. */
  struct Rim {
    CurveSheetCurve *curve;
    KPlane plane;
    float3 center;
    float radius;
  };
  Vector<Rim> rims;
  Set<int> verts;
  /* The pole of a NURBS sphere is a side of its patch drawn together to one point: an edge of no
   * length with no face across it. It goes with the net. */
  Vector<CurveSheetCurve *> poles;
  auto is_pole = [&](const CurveSheetCurve *c) {
    if (c == nullptr || c->co == nullptr || c->co_num < 1) {
      return false;
    }
    for (int i = 1; i < c->co_num; i++) {
      if (math::distance(curve_co(c, i), curve_co(c, 0)) > tol) {
        return false;
      }
    }
    return true;
  };
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    if (edge.partner_edge_id == 0 && is_pole(curve_by_id(cu, edge.curve_id))) {
      poles.append_non_duplicates(curve_by_id(cu, edge.curve_id));
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
    Rim rim;
    rim.curve = curve_by_id(cu, edge.curve_id);
    if (other == nullptr || rim.curve == nullptr || rim.curve->co == nullptr ||
        !k_read_plane(face_carrier(cu, other), rim.plane) || rim.plane.cylinder)
    {
      *r_err = "A sphere next to a face that is not a plane cannot be offset yet";
      return KStage::Failed;
    }
    if (!k_sphere_plane_circle(center, new_radius, rim.plane, rim.center, rim.radius) ||
        rim.radius <= 4.0f * tol)
    {
      *r_err = "The offset sphere would no longer meet the plane beside it";
      return KStage::Failed;
    }
    /* The new circle stays inside the plane's face: past another of its edges it runs into a
     * face it was not next to. */
    for (const CurveSheetEdge &own : cu->sheet_edges) {
      const CurveSheetCurve *c = (own.face_id == other->face_id && own.curve_id != edge.curve_id) ?
                                     curve_by_id(cu, own.curve_id) :
                                     nullptr;
      for (int i = 0; c != nullptr && c->co != nullptr && i < c->co_num; i++) {
        const float3 q = curve_co(c, i) - rim.center;
        const float in_plane = math::length(q - math::normalize(rim.plane.n) *
                                                    math::dot(q, math::normalize(rim.plane.n)));
        if (in_plane <= rim.radius + tol) {
          *r_err = "The offset sphere would run into another edge of the face beside it";
          return KStage::Failed;
        }
      }
    }
    for (const int v : {edge.vert_a_id, edge.vert_b_id}) {
      if (v != 0) {
        verts.add(v);
      }
    }
    rims.append(rim);
  }
  if (rims.is_empty() &&
      !(cu->sheet_kind == CU_SHEET_KIND_SOLID && BLI_listbase_count(&cu->sheet_faces) == 1))
  {
    *r_err = "The spherical face has no edge to move";
    return KStage::Failed;
  }
  /* A corner where two of the planes meet the sphere: a vertex on two of its edges. Not yet. */
  for (const int v : verts) {
    int count = 0;
    for (const Rim &rim : rims) {
      count += int(rim.curve->vert_a_id == v || rim.curve->vert_b_id == v);
    }
    if (count > 1) {
      *r_err = "A sphere with a corner between two planes cannot be offset yet";
      return KStage::Failed;
    }
  }
  /* From here the sheet changes. */
  carrier->radius = double(new_radius);
  if (Nurb *nu = nurb_at(cu, face->nu_index)) {
    const float scale = new_radius / radius;
    for (int i = 0; nu->bp != nullptr && i < nu->pntsu * nu->pntsv; i++) {
      const float3 p(nu->bp[i].vec);
      copy_v3_v3(nu->bp[i].vec, center + (p - center) * scale);
    }
    BKE_nurbs_cached_UV_mesh_clear(nu, true);
  }
  Map<int, float3> moved_verts;
  const float scale = new_radius / radius;
  for (CurveSheetCurve *pole : poles) {
    Vector<float3> co;
    for (int i = 0; i < pole->co_num; i++) {
      co.append(center + (curve_co(pole, i) - center) * scale);
    }
    curve_set_co(pole, co);
    k_reproject_curve(cu, pole);
    moved_verts.add_overwrite(pole->vert_a_id, co.first());
    moved_verts.add_overwrite(pole->vert_b_id, co.last());
  }
  for (Rim &rim : rims) {
    Vector<float3> co;
    for (int i = 0; i < rim.curve->co_num; i++) {
      co.append(k_onto_circle(curve_co(rim.curve, i), rim.center, rim.plane.n, rim.radius));
    }
    const short flag = rim.curve->curve_flag;
    curve_set_co(rim.curve, co);
    curve_set_circle(rim.curve, rim.center, rim.plane.n, rim.radius, tol, flag);
    k_reproject_curve(cu, rim.curve);
    moved_verts.add_overwrite(rim.curve->vert_a_id, co.first());
    moved_verts.add_overwrite(rim.curve->vert_b_id, co.last());
  }
  for (const auto item : moved_verts.items()) {
    if (CurveSheetVertex *vert = vert_by_id(cu, item.key)) {
      ko.moves.append({item.key, float3(vert->co), item.value});
      vert_set(vert, item.value);
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id)) {
      copy_v3_v3(edge.a, va->co);
    }
    if (const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id)) {
      copy_v3_v3(edge.b, vb->co);
    }
  }
  k_offset_cover_planes(ko);
  sheet_assign_kind(cu);
  sheet_sync_trims(ko.ob, cu);
  k_offset_drop_trims(ko);
  return KStage::Done;
}
