/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * #sheet_offset_faces and its stages: the pull fast path, the moved carriers, the topology checks,
 * then the nets, the edges, and the trims. Where the carriers meet at the corners is in
 * sheet_offset_corner.inc.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

/**
 * One planar face along an axis whose neighbors already run along the offset keeps the pull
 * that was written for that shape.
 */
static KStage k_offset_by_pull(KOffset &ko, const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  if (ko.faces.size() != 1) {
    return KStage::Next;
  }
  CurveSheetFace *face = face_by_id(cu, ko.faces[0]);
  float3 normal;
  if (!face_plane(cu, face, tol, normal)) {
    return KStage::Next;
  }
  const float3 outward = k_outward(cu, face, normal);
  const bool cardinal = fabsf(fabsf(outward.x) - 1.0f) < 1.0e-3f ||
                        fabsf(fabsf(outward.y) - 1.0f) < 1.0f - 0.999f ||
                        fabsf(fabsf(outward.z) - 1.0f) < 1.0e-3f;
  if (!cardinal || !k_neighbors_run_along(cu, face, outward, tol)) {
    return KStage::Next;
  }
  /* A pull that crosses another face overlaps it and the volume is counted twice.
   * That meeting is a cut, so the moved face goes in as a tool. */
  float3 center(0.0f);
  int counted = 0;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    if (const CurveSheetVertex *vert = vert_by_id(cu, edge.vert_a_id)) {
      center += float3(vert->co);
      counted++;
    }
  }
  if (counted > 0) {
    center /= float(counted);
  }
  const float3 dest = center + outward * ko.distance;
  bool hits = false;
  for (const CurveSheetFace &other : cu->sheet_faces) {
    if (other.face_id == face->face_id || k_faces_adjacent(cu, face->face_id, other.face_id)) {
      continue;
    }
    const CurveSheetCarrier *carrier = face_carrier(cu, &other);
    if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE) {
      continue;
    }
    const float3 cn = math::normalize(d3f(carrier->normal));
    const float side0 = math::dot(cn, center - d3f(carrier->origin));
    const float side1 = math::dot(cn, dest - d3f(carrier->origin));
    if (side0 * side1 < 0.0f || (fabsf(side1) <= tol && fabsf(side0) > tol)) {
      hits = true;
      break;
    }
  }
  if (hits) {
    return ko.as_tool(face->face_id, r_err);
  }
  if (sheet_pull_apply(ko.ob, face->face_id, ko.distance, r_err)) {
    return KStage::Done;
  }
  /* The pull stops when a corner edge would vanish. Cut with the moved face. */
  return ko.as_tool(face->face_id, r_err);
}

/** A face with no analytic carrier: fit its offset, then let its edges follow. */
static bool k_offset_freeform(KOffset &ko, CurveSheetFace *face, const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  const float distance = ko.distance;
  Nurb *nu = nurb_at(cu, face->nu_index);
  Nurb *off = (nu != nullptr) ? offset_face_fit(nu, distance) : nullptr;
  if (off == nullptr && nu != nullptr) {
    off = offset_face(nu, distance);
  }
  if (off == nullptr || off->bp == nullptr || nu == nullptr || nu->bp == nullptr) {
    if (off != nullptr) {
      BKE_nurb_free(off);
    }
    *r_err = "This face cannot be offset";
    return false;
  }
  /* The fitted control net is not the offset samples. Compare the surfaces. */
  float deviation = 0.0f;
  for (int j = 0; j <= 4; j++) {
    for (int i = 0; i <= 4; i++) {
      float a[3], b[3];
      const float u = float(i) / 4.0f;
      const float v = float(j) / 4.0f;
      sheet_face_point(nu, u, v, a);
      sheet_face_point(off, u, v, b);
      deviation = std::max(deviation, fabsf(len_v3v3(a, b) - fabsf(distance)));
    }
  }
  if (deviation > std::max(10.0f * tol, 0.05f)) {
    BKE_nurb_free(off);
    *r_err = "The fitted offset is too far from the requested distance";
    return false;
  }
  MEM_SAFE_FREE(nu->bp);
  MEM_SAFE_FREE(nu->knotsu);
  MEM_SAFE_FREE(nu->knotsv);
  nu->bp = off->bp;
  nu->knotsu = off->knotsu;
  nu->knotsv = off->knotsv;
  off->bp = nullptr;
  off->knotsu = nullptr;
  off->knotsv = nullptr;
  nu->pntsu = off->pntsu;
  nu->pntsv = off->pntsv;
  nu->orderu = off->orderu;
  nu->orderv = off->orderv;
  nu->flagu = off->flagu;
  nu->flagv = off->flagv;
  nu->resolu = off->resolu;
  nu->resolv = off->resolv;
  BKE_nurb_free(off);
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  Set<int> followed;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id || edge.curve_id == 0 || !followed.add(edge.curve_id)) {
      continue;
    }
    CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    const int slot = (curve != nullptr) ? curve_slot_of(curve, edge.edge_id) : -1;
    if (curve != nullptr && slot >= 0) {
      curve_follow_face(cu, curve, slot, tol);
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (curve == nullptr || curve->co == nullptr || curve->co_num < 2) {
      continue;
    }
    const float *first = &curve->co[0];
    const float *last = &curve->co[size_t(curve->co_num - 1) * 3];
    const float *pa = edge.reversed ? last : first;
    const float *pb = edge.reversed ? first : last;
    if (CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id)) {
      vert_set(va, float3(pa));
    }
    if (CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id)) {
      vert_set(vb, float3(pb));
    }
    copy_v3_v3(edge.a, pa);
    copy_v3_v3(edge.b, pb);
    k_reproject_curve(cu, curve);
  }
  sheet_assign_kind(cu);
  sheet_sync_trims(ko.ob, cu);
  ko.freeform = true;
  return true;
}

/**
 * The new radius of a cylinder or a cone (#k_law_offset_axial). A wall that would cross a side
 * plane goes through the Boolean; one that would pinch shut is refused.
 */
static KStage k_offset_axial_carrier(KOffset &ko,
                                     const CurveSheetFace *face,
                                     KPlane &plane,
                                     const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  const int face_id = face->face_id;
  /* A cone is widest at one end of the face. */
  float h_min, h_max;
  k_law_heights(plane, nurb_at(cu, face->nu_index), h_min, h_max);
  if (h_min > h_max) {
    h_min = h_max = 0.0f;
  }
  const KPlane before = plane;
  const float away = ko.away_from_axis(face, plane);
  ko.away.add_overwrite(face_id, away);
  k_law_offset_axial(plane, away);
  const float old_radius = std::max(before.radius_at(h_min), before.radius_at(h_max));
  const float new_radius = std::max(plane.radius_at(h_min), plane.radius_at(h_max));
  /* Crossing a side plane changes which faces the wall meets. Cut with a cylinder
   * instead of sliding the old corners. */
  const float3 wall_axis = math::normalize(plane.axis);
  bool crosses = false;
  for (const CurveSheetFace &other : cu->sheet_faces) {
    if (other.face_id == face_id || crosses || k_faces_adjacent(cu, face_id, other.face_id)) {
      continue;
    }
    KPlane other_plane;
    if (!k_read_plane(face_carrier(cu, &other), other_plane) || other_plane.cylinder ||
        fabsf(math::dot(other_plane.n, wall_axis)) > 0.2f)
    {
      continue;
    }
    const float dist = fabsf(math::dot(other_plane.n, plane.o - other_plane.o));
    crosses = (old_radius >= dist - tol) != (new_radius >= dist - tol);
  }
  if (crosses) {
    /* A whole wall is cut with the solid it bounds, a cylinder or a frustum (L4). An arc of a
     * cylinder keeps the new radius on its own carrier: a sector laid on the walls it already
     * meets will not arrange. */
    if (!k_face_is_full_wall(cu, face_id)) {
      if (plane.slope != 0.0f) {
        *r_err = "A part of a cone that would cross a side face cannot be offset yet";
        return KStage::Failed;
      }
      return KStage::Next;
    }
    return ko.as_tool(face_id, r_err);
  }
  if (std::min(plane.radius_at(h_min), plane.radius_at(h_max)) <= 4.0f * tol) {
    *r_err = "The offset would remove the cylindrical face";
    return KStage::Failed;
  }
  return KStage::Next;
}

/** Move the carrier of every offset face: a plane along its outward normal, a cylinder or a cone
 * by its radius. A single face with no analytic carrier is fitted instead, and that ends the
 * offset. */
static KStage k_offset_carriers(KOffset &ko, const char **r_err)
{
  Curve *cu = ko.cu;
  for (const int face_id : ko.faces) {
    CurveSheetFace *face = face_by_id(cu, face_id);
    CurveSheetCarrier *carrier = face_carrier(cu, face);
    /* A sewn NURBS sphere or torus carries no kind yet; read it from the surface (L5.1). */
    carrier_guess_sphere(cu, carrier);
    carrier_guess_torus(cu, carrier);
    if (carrier != nullptr &&
        ELEM(carrier->kind, CU_SHEET_CARRIER_SPHERE, CU_SHEET_CARRIER_TORUS))
    {
      if (ko.faces.size() != 1) {
        *r_err = "A spherical or toric face can only be offset on its own so far";
        return KStage::Failed;
      }
      return (carrier->kind == CU_SHEET_CARRIER_SPHERE) ? k_offset_sphere_face(ko, face, r_err) :
                                                           k_offset_torus_face(ko, face, r_err);
    }
    KPlane plane;
    if (!k_read_law(carrier, plane)) {
      if (ko.faces.size() != 1) {
        *r_err = "Offset works on planar faces, cylinders and cones so far";
        return KStage::Failed;
      }
      return k_offset_freeform(ko, face, r_err) ? KStage::Done : KStage::Failed;
    }
    if (plane.cylinder) {
      const KStage stage = k_offset_axial_carrier(ko, face, plane, r_err);
      if (stage != KStage::Next) {
        return stage;
      }
    }
    else {
      const float3 outward = k_outward(cu, face, plane.n);
      plane.o += outward * ko.distance_of(face_id);
    }
    ko.planes.add_overwrite(plane.carrier_id, plane);
  }
  return KStage::Next;
}

/**
 * An edge of a moved face that shrinks away, a face whose new corners collapse or turn over, or
 * a moved face that lands on another carrier. The ones the Boolean can do go through it (K1b).
 */
/**
 * A straight edge of a neighbor that ends at a moved corner slides along its line with it
 * (#k_offset_write_curves). When the moved end reaches the fixed one or passes it, the edge would
 * vanish or turn over: the moved face runs past the end of the face beside it, into a face it was
 * not next to (a riser sunk past the back of the step it bounds). That is a new contact, a change
 * of topology: the moved face goes in as a tool (L4 of memo/local_edit_core_plan.md).
 */
static KStage k_offset_check_legs(KOffset &ko, const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if (!ELEM(curve.curve_kind, CU_SHEET_CURVE_KIND_LINE, CU_SHEET_CURVE_KIND_INTERSECTION) ||
        curve.co == nullptr || curve.co_num < 2 || curve.vert_a_id == curve.vert_b_id)
    {
      continue;
    }
    bool on_moved = false;
    for (int slot = 0; slot < 2; slot++) {
      const CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
      on_moved |= edge != nullptr && ko.faces.contains(edge->face_id);
    }
    const KMoved *ma = ko.moved_of(curve.vert_a_id);
    const KMoved *mb = ko.moved_of(curve.vert_b_id);
    if (on_moved || (ma == nullptr) == (mb == nullptr)) {
      continue;
    }
    const KMoved *moved = (ma != nullptr) ? ma : mb;
    const float3 fixed = curve_co(&curve, (ma != nullptr) ? curve.co_num - 1 : 0);
    const float3 was = moved->from - fixed;
    const float3 now = moved->to - fixed;
    if (math::dot(was, now) > 0.0f && math::length(now) > 4.0f * tol) {
      continue;
    }
    const int edges[1] = {curve.coedge_a};
    *r_err = ko.event.raise(KTopologyEvent::Kind::EdgeVanishes,
                            moved->vert_id,
                            0,
                            Span<int>(edges, 1),
                            "The offset would run past the end of a face beside it",
                            ko.ob);
    if (ko.faces.size() != 1) {
      return KStage::Failed;
    }
    return k_offset_route_tool(ko, ko.faces[0], r_err);
  }
  return KStage::Next;
}

static KStage k_offset_check_faces(KOffset &ko, const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  for (const int face_id : ko.faces) {
    float3 origin(0.0f);
    float3 old_origin(0.0f);
    int count = 0;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      const KMoved *a = ko.moved_of(edge.vert_a_id);
      const KMoved *b = ko.moved_of(edge.vert_b_id);
      if (a == nullptr || b == nullptr) {
        continue;
      }
      /* A closed circle is one edge whose ends are the same vertex. */
      if (edge.vert_a_id != edge.vert_b_id && math::distance(a->to, b->to) <= 4.0f * tol) {
        const int edges[1] = {edge.edge_id};
        *r_err = ko.event.raise(KTopologyEvent::Kind::EdgeVanishes,
                                edge.vert_a_id,
                                0,
                                Span<int>(edges, int64_t(std::size(edges))),
                                "The offset would shrink an edge away",
                                ko.ob);
        /* L4: a round grown past its corner heals; a face that can be a tool cuts (K1b). */
        return k_offset_route_edge_vanishes(ko, face_id, r_err);
      }
      origin += a->to;
      old_origin += a->from;
      count++;
    }
    if (count == 0) {
      *r_err = "The offset would remove the face";
      return k_offset_route_tool(ko, face_id, r_err);
    }
    origin /= float(count);
    old_origin /= float(count);
    float3 wind(0.0f);
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      const KMoved *a = ko.moved_of(edge.vert_a_id);
      const KMoved *b = ko.moved_of(edge.vert_b_id);
      if (a == nullptr || b == nullptr) {
        continue;
      }
      wind += math::cross(a->to - origin, b->to - origin);
    }
    CurveSheetFace *face = face_by_id(cu, face_id);
    KPlane own;
    const bool cylindrical = face != nullptr && ko.plane_of_face(face, own) && own.cylinder;
    float3 normal;
    const float3 outward = (face != nullptr && face_plane(cu, face, tol, normal)) ?
                               k_outward(cu, face, normal) :
                               math::normalize(wind);
    /* A cylinder is bounded by circles, so the corner polygon has no area. Its radius
     * was already checked. */
    if (!cylindrical && (math::length(wind) <= tol || math::dot(wind, outward) <= 0.0f)) {
      *r_err = "The offset would remove the face";
      return KStage::Failed;
    }
    for (const CurveSheetFace &other : cu->sheet_faces) {
      if (ko.faces.contains(other.face_id)) {
        continue;
      }
      const bool adjacent = k_faces_adjacent(cu, face_id, other.face_id);
      const CurveSheetCarrier *carrier = face_carrier(cu, &other);
      if (adjacent && carrier != nullptr && carrier->kind == CU_SHEET_CARRIER_PLANE) {
        const float3 n = math::normalize(d3f(carrier->normal));
        const float3 o = d3f(carrier->origin);
        const float old_side = math::dot(n, old_origin - o);
        const float new_side = math::dot(n, origin - o);
        if (old_side * new_side < 0.0f && fabsf(new_side) > tol) {
          *r_err = "The offset would remove the face";
          return KStage::Failed;
        }
      }
      if (adjacent) {
        continue;
      }
      if (carrier != nullptr && carrier_distance(carrier, origin) >= 0.0f &&
          carrier_distance(carrier, origin) <= tol)
      {
        *r_err = "The offset face would meet another face";
        return k_offset_route_tool(ko, face_id, r_err);
      }
    }
  }
  return k_offset_check_legs(ko, r_err);
}

/**
 * A 2x2 face is its four corners. Pin those control points to the moved vertices even when the
 * old control point was not stored at exactly the same coordinate as the vertex.
 */
static void k_pin_quad(const KOffset &ko, const int face_id)
{
  Curve *cu = ko.cu;
  CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (nu == nullptr || nu->bp == nullptr || nu->pntsu != 2 || nu->pntsv != 2) {
    return;
  }
  Vector<const CurveSheetEdge *> edges;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face_id) {
      edges.append(&edge);
    }
  }
  if (edges.size() != 4) {
    return;
  }
  std::sort(edges.begin(), edges.end(), [](const CurveSheetEdge *a, const CurveSheetEdge *b) {
    return a->loop_order < b->loop_order;
  });
  Vector<int> loop;
  for (const CurveSheetEdge *edge : edges) {
    loop.append(edge->vert_a_id);
  }
  for (int i = 0; i < 4; i++) {
    const KMoved *mv = ko.moved_of(loop[i]);
    const CurveSheetVertex *vert = vert_by_id(cu, loop[i]);
    if (mv == nullptr || vert == nullptr) {
      continue;
    }
    float best = 1.0e30f;
    int best_i = 0;
    for (int k = 0; k < 4; k++) {
      const float d = math::distance_squared(float3(nu->bp[k].vec), mv->from);
      if (d < best) {
        best = d;
        best_i = k;
      }
    }
    if (best < 1.0e-4f) {
      copy_v3_v3(nu->bp[best_i].vec, mv->to);
    }
  }
}

/**
 * A 2x2 planar face whose corner is not a vertex, because a fillet cut it off: that corner is
 * where its plane meets the planes across its two sides there. When the face or one of those
 * planes moved, the corner goes to the new meeting, so the sides of the patch stay on the faces
 * across them. A corner on a vertex was pinned already (#k_pin_quad).
 */
static void k_recorner_plane_quad(const KOffset &ko, const int face_id)
{
  Curve *cu = ko.cu;
  const CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  KPlane own;
  if (nu == nullptr || nu->bp == nullptr || nu->pntsu != 2 || nu->pntsv != 2 ||
      !ko.plane_of_face(face, own) || own.cylinder)
  {
    return;
  }
  /* The plane across each side, when every edge on that side has the same one. */
  KPlane across[4];
  int state[4] = {0, 0, 0, 0};
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id || edge.side < 0 || edge.side > 3) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
    KPlane plane;
    if (other == nullptr || !ko.plane_of_face(other, plane) || plane.cylinder) {
      state[edge.side] = -1;
    }
    else if (state[edge.side] == 0) {
      across[edge.side] = plane;
      state[edge.side] = 1;
    }
    else if (state[edge.side] == 1 && across[edge.side].carrier_id != plane.carrier_id) {
      state[edge.side] = -1;
    }
  }
  const bool moved = ko.faces.contains(face_id);
  for (int corner = 0; corner < 4; corner++) {
    const int at_u = corner & 1;
    const int at_v = corner >> 1;
    const int su = at_u ? CU_SHEET_SIDE_U1 : CU_SHEET_SIDE_U0;
    const int sv = at_v ? CU_SHEET_SIDE_V1 : CU_SHEET_SIDE_V0;
    if (state[su] != 1 || state[sv] != 1 ||
        !(moved || ko.planes.contains(across[su].carrier_id) ||
          ko.planes.contains(across[sv].carrier_id)))
    {
      continue;
    }
    float at[3];
    sheet_face_point(nu, float(at_u), float(at_v), at);
    int index = 0;
    for (int k = 1; k < 4; k++) {
      if (math::distance_squared(float3(nu->bp[k].vec), float3(at)) <
          math::distance_squared(float3(nu->bp[index].vec), float3(at)))
      {
        index = k;
      }
    }
    bool on_vertex = false;
    for (const KMoved &mv : ko.moves) {
      on_vertex |= math::distance_squared(float3(nu->bp[index].vec), mv.to) < 1.0e-8f;
    }
    float3 meet;
    if (!on_vertex && k_planes_meet(own, across[su], across[sv], meet)) {
      copy_v3_v3(nu->bp[index].vec, meet);
      BKE_nurbs_cached_UV_mesh_clear(nu, true);
    }
  }
}

/** Write the moved carriers and their control nets, then the corners and the edge ends. */
static void k_offset_write_nets(KOffset &ko)
{
  Curve *cu = ko.cu;
  for (const int face_id : ko.faces) {
    CurveSheetFace *face = face_by_id(cu, face_id);
    CurveSheetCarrier *carrier = face_carrier(cu, face);
    const KPlane *plane = (carrier != nullptr) ? ko.planes.lookup_ptr(carrier->carrier_id) : nullptr;
    if (plane == nullptr) {
      continue;
    }
    KPlane before;
    if (!k_read_law(carrier, before)) {
      continue;
    }
    copy_v3db_v3fl(carrier->origin, plane->o);
    if (plane->cylinder) {
      /* The angle of a cone stays; only the radius at the origin changes. */
      carrier->radius = double(plane->radius);
      k_law_write_net(before, *plane, nurb_at(cu, carrier->nu_index));
    }
    else {
      k_law_translate_net(nurb_at(cu, carrier->nu_index), plane->o - before.o, ko.moves);
    }
  }
  k_shift_nurbs(cu, ko.moves);
  Set<int> quads;
  for (const int face_id : ko.faces) {
    k_pin_quad(ko, face_id);
    quads.add(face_id);
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      if (partner != nullptr) {
        k_pin_quad(ko, partner->face_id);
        quads.add(partner->face_id);
      }
    }
  }
  for (const int face_id : quads) {
    k_recorner_plane_quad(ko, face_id);
  }
  for (KMoved &mv : ko.moves) {
    if (CurveSheetVertex *vert = vert_by_id(cu, mv.vert_id)) {
      vert_set(vert, mv.to);
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
    if (va != nullptr) {
      copy_v3_v3(edge.a, va->co);
    }
    if (vb != nullptr) {
      copy_v3_v3(edge.b, vb->co);
    }
  }
}

/** Whether an edge of a moved face is a circle or bends away from the chord of its ends. */
static bool k_curve_is_curved(const CurveSheetCurve *curve, const float tol)
{
  bool curved = curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE ||
                (curve->curve_flag & CU_SHEET_CURVE_FLAG_CLOSED) != 0 ||
                curve->vert_a_id == curve->vert_b_id;
  if (!curved && curve->co_num > 2) {
    const float3 ca = curve_co(curve, 0);
    const float3 cb = curve_co(curve, curve->co_num - 1);
    const float3 ab = cb - ca;
    const float den = math::length_squared(ab);
    float off = 0.0f;
    for (int i = 1; i + 1 < curve->co_num; i++) {
      const float3 q = curve_co(curve, i) - ca;
      const float t = (den > 1.0e-20f) ? math::dot(q, ab) / den : 0.0f;
      off = std::max(off, math::distance(ca + ab * t, curve_co(curve, i)));
    }
    curved = off > 4.0f * tol;
  }
  return curved;
}

/** `angle` brought within half a turn of zero. */
static float k_wrap_angle(const float angle)
{
  return angle - 2.0f * float(M_PI) * roundf(angle / (2.0f * float(M_PI)));
}

/** The coedge of `curve` on `face`. */
static const CurveSheetEdge *k_curve_coedge_on(Curve *cu,
                                               const CurveSheetCurve *curve,
                                               const CurveSheetFace *face)
{
  for (int slot = 0; face != nullptr && slot < 2; slot++) {
    const CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
    if (edge != nullptr && edge->face_id == face->face_id) {
      return edge;
    }
  }
  return nullptr;
}

/** One `CURVESHEET_OFFSET_SLICE` line for a sample of an edge that found no meeting. */
static void k_slice_log(const KOffset &ko, const CurveSheetCurve *curve, const int i, const KSlice &s)
{
  fprintf(stderr,
          "CURVESHEET_OFFSET_SLICE curve=%d sample=%d state=%s rank=%d residual=%.3g "
          "uv=(%.4f,%.4f) object=\"%s\"\n",
          curve->curve_id,
          i,
          s.state == KSliceState::Ready ? "ready" :
          s.state == KSliceState::Tangent ? "tangent" :
                                            "no-meet",
          s.rank,
          s.residual,
          s.uv.x,
          s.uv.y,
          ko.ob->id.name + 2);
}

/**
 * A curved edge of a moved plane: the rim of a bore or of a fillet or chamfer around one. Each
 * sample goes onto the moved plane along the neighbor: at its azimuth on a cylinder or cone, on
 * the line of a ruled patch, in the plane across the edge on any other free patch. A circle
 * around an axis across the plane stays a circle when the new samples are one.
 */
static bool k_offset_plane_curved_edge(KOffset &ko,
                                       CurveSheetCurve *curve,
                                       const CurveSheetFace *fa,
                                       const CurveSheetFace *fb,
                                       const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  KPlane plane, nb;
  if (fa == nullptr || fb == nullptr || !ko.plane_of_face(fa, plane) || plane.cylinder) {
    *r_err = "This curved edge cannot be moved with the face";
    return false;
  }
  const bool nb_law = ko.plane_of_face(fb, nb);
  if (nb_law && !nb.cylinder) {
    *r_err = "This curved edge cannot be moved with the face";
    return false;
  }
  Nurb *nb_nu = nurb_at(cu, fb->nu_index);
  const CurveSheetEdge *nb_edge = k_curve_coedge_on(cu, curve, fb);
  const int n = curve->co_num;
  Vector<float3> co;
  co.reserve(n);
  for (int i = 0; i < n; i++) {
    const float3 from = curve_co(curve, i);
    const KMoved *at = nullptr;
    for (const KMoved &mv : ko.moves) {
      if (math::distance_squared(from, mv.from) < 1.0e-6f) {
        at = &mv;
        break;
      }
    }
    float3 next;
    if (at != nullptr) {
      next = at->to;
    }
    else if (nb_law) {
      if (!k_on_cylinder_plane(nb, plane, from, next)) {
        *r_err = "The moved face does not meet the round face beside it";
        return false;
      }
    }
    else {
      const KSlice s = k_meet_free(
          plane, nb_nu, from, k_curve_tangent(curve, i), k_curve_uv_on(curve, nb_edge, i), tol);
      if (s.state != KSliceState::Ready) {
        k_slice_log(ko, curve, i, s);
        *r_err = "The moved face does not meet the face beside it";
        return false;
      }
      next = s.point;
    }
    co.append(next);
  }
  const short kind = curve->curve_kind;
  const short flag = curve->curve_flag;
  const float3 center = d3f(curve->curve_origin);
  const float3 axis = math::normalize(d3f(curve->curve_dir));
  curve_set_co(curve, co);
  if (kind == CU_SHEET_CURVE_KIND_CIRCLE) {
    float h_lo = 1.0e30f, h_hi = -1.0e30f, r_lo = 1.0e30f, r_hi = -1.0e30f;
    for (const float3 &p : co) {
      const float h = math::dot(p - center, axis);
      const float r = math::length((p - center) - axis * h);
      h_lo = std::min(h_lo, h);
      h_hi = std::max(h_hi, h);
      r_lo = std::min(r_lo, r);
      r_hi = std::max(r_hi, r);
    }
    if (h_hi - h_lo <= tol && r_hi - r_lo <= tol) {
      curve_set_circle(curve, center + axis * (0.5f * (h_lo + h_hi)), axis, 0.5f * (r_lo + r_hi),
                       tol, flag);
    }
    else {
      curve_set_free(curve, tol, flag);
    }
  }
  k_reproject_curve(cu, curve);
  return true;
}

/**
 * A curved edge of a moved cylinder or cone: each sample goes to the new surface, on the
 * neighbor. A closed rim keeps the azimuth of every sample. An open arc runs between its moved
 * ends, which can be at other azimuths now (a fillet grown past the planes it was tangent to
 * meets them inside its old quarter turn), so each sample keeps its share of the turn between
 * the ends instead.
 */
static bool k_offset_curved_edge(KOffset &ko,
                                 CurveSheetCurve *curve,
                                 const CurveSheetFace *fa,
                                 const CurveSheetFace *fb,
                                 const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  KPlane cyl;
  KPlane nb;
  const bool have_cyl = fa != nullptr && ko.plane_of_face(fa, cyl) && cyl.cylinder;
  const bool nb_law = fb != nullptr && ko.plane_of_face(fb, nb);
  const bool nb_plane = nb_law && !nb.cylinder;
  Nurb *nb_nu = (fb != nullptr) ? nurb_at(cu, fb->nu_index) : nullptr;
  if (!have_cyl) {
    return k_offset_plane_curved_edge(ko, curve, fa, fb, r_err);
  }
  const CurveSheetEdge *nb_edge = k_curve_coedge_on(cu, curve, fb);
  const int n = curve->co_num;
  const float3 axis = math::normalize(cyl.axis);
  float3 ex, ey;
  circle_frame(axis, ex, ey);
  auto azimuth = [&](const float3 &p) {
    const float3 r = p - cyl.o;
    return atan2f(math::dot(r, ey), math::dot(r, ex));
  };
  /* The azimuths of the samples, unwrapped along the curve. */
  Vector<float> turn(n);
  for (int i = 0; i < n; i++) {
    const float a = azimuth(curve_co(curve, i));
    turn[i] = (i == 0) ? a : turn[i - 1] + k_wrap_angle(a - turn[i - 1]);
  }
  const KMoved *end_a = ko.moved_of(curve->vert_a_id);
  const KMoved *end_b = ko.moved_of(curve->vert_b_id);
  const bool remap = curve->vert_a_id != curve->vert_b_id && end_a != nullptr &&
                     end_b != nullptr && n > 2 && fabsf(turn[n - 1] - turn[0]) > 1.0e-6f;
  float new_first = 0.0f, new_last = 0.0f;
  if (remap) {
    new_first = turn[0] + k_wrap_angle(azimuth(end_a->to) - turn[0]);
    new_last = turn[n - 1] + k_wrap_angle(azimuth(end_b->to) - turn[n - 1]);
  }
  Vector<float3> co;
  co.reserve(n);
  for (int i = 0; i < n; i++) {
    float3 from = curve_co(curve, i);
    float3 along = k_curve_tangent(curve, i);
    if (remap && i > 0 && i < n - 1) {
      const float share = (turn[i] - turn[0]) / (turn[n - 1] - turn[0]);
      const float angle = new_first + (new_last - new_first) * share;
      const float3 rel = from - cyl.o;
      const float h = math::dot(rel, axis);
      const float rd = math::length(rel - axis * h);
      from = cyl.o + axis * h + (ex * cosf(angle) + ey * sinf(angle)) * rd;
      /* The direction of the edge turns with the sample. */
      const float turned = angle - turn[i];
      along = along * cosf(turned) + math::cross(axis, along) * sinf(turned) +
              axis * math::dot(axis, along) * (1.0f - cosf(turned));
    }
    const KMoved *at = nullptr;
    for (const KMoved &mv : ko.moves) {
      if (math::distance_squared(from, mv.from) < 1.0e-6f) {
        at = &mv;
        break;
      }
    }
    float3 next;
    if (at != nullptr) {
      next = at->to;
    }
    else if (nb_plane) {
      if (!k_on_cylinder_plane(cyl, nb, from, next)) {
        *r_err = "The offset circle does not meet the neighbor";
        return false;
      }
    }
    else if (!nb_law) {
      const KSlice s = k_meet_free(cyl, nb_nu, from, along, k_curve_uv_on(curve, nb_edge, i), tol);
      if (s.state != KSliceState::Ready) {
        k_slice_log(ko, curve, i, s);
        *r_err = "The offset circle does not meet the neighbor";
        return false;
      }
      next = s.point;
    }
    else if (!k_on_cylinder_nurb(cyl, nb_nu, from, tol, next)) {
      *r_err = "The offset circle does not meet the neighbor";
      return false;
    }
    co.append(next);
  }
  const short kind = curve->curve_kind;
  const short flag = curve->curve_flag;
  curve_set_co(curve, co);
  float3 center;
  float radius;
  if (kind == CU_SHEET_CURVE_KIND_CIRCLE && nb_plane &&
      fabsf(math::dot(math::normalize(nb.n), math::normalize(cyl.axis))) > 0.999f)
  {
    const float3 axis = math::normalize(cyl.axis);
    const float along = math::dot(nb.n, nb.o - cyl.o) / math::dot(nb.n, axis);
    curve_set_circle(curve, cyl.o + axis * along, nb.n, cyl.radius_at(along), tol, flag);
  }
  else if (kind == CU_SHEET_CURVE_KIND_CIRCLE && fb != nullptr && ko.plane_of_face(fb, nb) &&
           nb.cylinder && k_law_coaxial_circle(cyl, nb, center, radius))
  {
    /* A bore under its chamfer: the circle where the two round carriers meet. */
    curve_set_circle(curve, center, cyl.axis, radius, tol, flag);
  }
  else if (kind == CU_SHEET_CURVE_KIND_CIRCLE) {
    /* A circle on a free neighbor: the new samples are on the moved wall, and stay one circle
     * when they are at one height on it. (A free curve, #CU_SHEET_CURVE_KIND_NURBS, is its
     * samples, so it needs nothing here.) */
    const float3 axis = math::normalize(cyl.axis);
    float lo = 1.0e30f, hi = -1.0e30f;
    for (const float3 &p : co) {
      const float h = math::dot(p - cyl.o, axis);
      lo = std::min(lo, h);
      hi = std::max(hi, h);
    }
    if (hi - lo <= tol) {
      const float h = 0.5f * (lo + hi);
      curve_set_circle(curve, cyl.o + axis * h, cyl.axis, cyl.radius_at(h), tol, flag);
    }
  }
  k_reproject_curve(cu, curve);
  return true;
}

/**
 * Every edge of a moved face becomes the meeting of the carriers on its two sides. A leg that
 * only shares a moved corner slides along with it.
 */
static bool k_offset_write_curves(KOffset &ko, const char **r_err)
{
  Curve *cu = ko.cu;
  Set<int> written;
  for (const int face_id : ko.faces) {
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id || edge.curve_id == 0 || !written.add(edge.curve_id)) {
        continue;
      }
      CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      const KMoved *a = ko.moved_of(edge.vert_a_id);
      const KMoved *b = ko.moved_of(edge.vert_b_id);
      if (curve == nullptr || a == nullptr || b == nullptr) {
        continue;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      const CurveSheetFace *fa = face_by_id(cu, edge.face_id);
      const CurveSheetFace *fb = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
      if (k_curve_is_curved(curve, ko.tol)) {
        if (!k_offset_curved_edge(ko, curve, fa, fb, r_err)) {
          return false;
        }
        continue;
      }
      const float3 p0 = (edge.vert_a_id == curve->vert_a_id) ? a->to : b->to;
      const float3 p1 = (edge.vert_a_id == curve->vert_a_id) ? b->to : a->to;
      k_write_intersection(curve, fa ? face_carrier(cu, fa) : nullptr, fb ? face_carrier(cu, fb) : nullptr, p0, p1);
      k_reproject_curve(cu, curve);
    }
  }
  /* A leg that only shares a moved corner still ended at the old vertex. A line slides along
   * itself; an arc runs on its circle to the new end (a fillet that the moved plane now cuts
   * inside its quarter turn); a free NURBS keeps the shape it had. */
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (written.contains(curve.curve_id) || curve.co == nullptr || curve.co_num < 2 ||
        curve.curve_kind == CU_SHEET_CURVE_KIND_NURBS)
    {
      continue;
    }
    const KMoved *ma = ko.moved_of(curve.vert_a_id);
    const KMoved *mb = ko.moved_of(curve.vert_b_id);
    if (ma == nullptr && mb == nullptr) {
      continue;
    }
    if (curve.curve_kind == CU_SHEET_CURVE_KIND_CIRCLE) {
      if (curve.vert_a_id == curve.vert_b_id) {
        continue;
      }
      const float3 p0 = (ma != nullptr) ? ma->to : curve_co(&curve, 0);
      const float3 p1 = (mb != nullptr) ? mb->to : curve_co(&curve, curve.co_num - 1);
      const float3 center = d3f(curve.curve_origin);
      const float3 normal = math::normalize(d3f(curve.curve_dir));
      const float radius = float(curve.curve_radius);
      auto off = [&](const float3 &p) {
        const float3 r = p - center;
        return fabsf(math::length(r - normal * math::dot(r, normal)) - radius) +
               fabsf(math::dot(r, normal));
      };
      if (off(p0) > ko.tol || off(p1) > ko.tol) {
        /* The new end is not on the circle: what the arc becomes is not known here. */
        continue;
      }
      double t0 = double(circle_angle(&curve, p0));
      double t1 = double(circle_angle(&curve, p1));
      while (t1 <= t0) {
        t1 += 2.0 * M_PI;
      }
      const int n = curve.co_num;
      Vector<float3> co;
      for (int i = 0; i < n; i++) {
        co.append(curve_kind_point(&curve, t0 + (t1 - t0) * double(i) / double(n - 1)));
      }
      co.first() = p0;
      co.last() = p1;
      curve_set_co(&curve, co);
      curve_kind_range(&curve);
      k_reproject_curve(cu, &curve);
      continue;
    }
    const float3 p0 = (ma != nullptr) ? ma->to : curve_co(&curve, 0);
    const float3 p1 = (mb != nullptr) ? mb->to : curve_co(&curve, curve.co_num - 1);
    const int n = curve.co_num;
    Vector<float3> co;
    for (int i = 0; i < n; i++) {
      const float t = (n == 1) ? 0.0f : float(i) / float(n - 1);
      co.append(math::interpolate(p0, p1, t));
    }
    curve_set_co(&curve, co);
    if (ELEM(curve.curve_kind, CU_SHEET_CURVE_KIND_LINE, CU_SHEET_CURVE_KIND_INTERSECTION)) {
      curve_kind_range(&curve);
    }
    k_reproject_curve(cu, &curve);
  }
  return true;
}

/**
 * A trim rebuilt from the old parameter outline sits off the moved boundary. Drop it on the
 * offset faces and on the faces that share an edge with them. The sheet edges stay the
 * boundary.
 */
static void k_offset_drop_trims(KOffset &ko)
{
  Curve *cu = ko.cu;
  Set<int> drop_nurbs;
  for (const int face_id : ko.faces) {
    if (const CurveSheetFace *face = face_by_id(cu, face_id)) {
      drop_nurbs.add(face->nu_index);
    }
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
      if (other != nullptr) {
        drop_nurbs.add(other->nu_index);
      }
    }
  }
  for (const int nu_index : drop_nurbs) {
    Nurb *nu = nurb_at(cu, nu_index);
    if (nu == nullptr) {
      continue;
    }
    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims).items_mutable()) {
      NurbTrim *nt = &nt_ref;
      BLI_remlink(&nu->trims, nt);
      BKE_nurbList_free(&nt->nurb_list);
      MEM_freeN(nt);
    }
  }
}

/** Whether the offset written in place is the one asked for. Defined in
 * sheet_offset_intent.inc. */
static bool k_offset_intent(const KOffset &ko, Curve *before, const char **r_err);
/** The same for an offset that went through the Boolean (K1b). */
static bool k_offset_tool_intent(const KOffset &ko, Curve *before, const char **r_err);

/** The ruled neighbors narrow, grow, or refuse to vanish; every patch the offset changed has all
 * its curves put on it again. Defined in sheet_offset_cover.inc. */
static KStage k_offset_ruled_neighbors(KOffset &ko, Curve *before, const char **r_err);
static void k_offset_settle_pcurves(KOffset &ko, Curve *before);

/**
 * A planar neighbor bounded only by trim edges grows to cover its moved boundary: the cap of a
 * cylinder or cone whose radius grew. CURVESHEET_OFFSET_NO_COVER=1 skips this, so that a test can
 * see #k_offset_intent refuse the rim that then leaves its cap.
 */
static void k_offset_cover_planes(KOffset &ko)
{
  const char *skip = std::getenv("CURVESHEET_OFFSET_NO_COVER");
  if (skip != nullptr && skip[0] == '1') {
    return;
  }
  Curve *cu = ko.cu;
  Set<int> seen;
  for (const int face_id : ko.faces) {
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      const CurveSheetEdge *partner = (edge.face_id == face_id) ?
                                          edge_by_id(cu, edge.partner_edge_id) :
                                          nullptr;
      const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) :
                                                           nullptr;
      if (other == nullptr || ko.faces.contains(other->face_id) || !seen.add(other->face_id)) {
        continue;
      }
      Vector<float3> points;
      Vector<CurveSheetCurve *> curves;
      for (const CurveSheetEdge &own : cu->sheet_edges) {
        CurveSheetCurve *curve = (own.face_id == other->face_id) ? curve_by_id(cu, own.curve_id) :
                                                                   nullptr;
        if (curve == nullptr || curve->co == nullptr || curves.contains(curve)) {
          continue;
        }
        curves.append(curve);
        for (int i = 0; i < curve->co_num; i++) {
          points.append(curve_co(curve, i));
        }
      }
      if (k_cover_plane_patch(cu, other, points)) {
        for (CurveSheetCurve *curve : curves) {
          k_reproject_curve(cu, curve);
        }
      }
    }
  }
}

/**
 * Move `seeds` by `distance` along each face's outward normal, with the faces tangent to them
 * when `with_tangent` is set: a bore gets smaller, a boss thicker. `radius_grows` replays a step
 * from before #CU_HIST_OFFSET_OUTWARD, where a positive distance grew every radius. A result that
 * is not what was asked for (#k_offset_intent) is refused. The sheet is unchanged on failure.
 */
bool sheet_offset_faces(Object *ob,
                        const Span<int> seeds,
                        const float distance,
                        const bool with_tangent,
                        const char **r_err,
                        const bool radius_grows,
                        const Span<std::pair<int, float>> face_distances)
{
  KOffset ko;
  ko.ob = ob;
  ko.cu = id_cast<Curve *>(ob->data);
  ko.distance = distance;
  for (const auto &[face_id, value] : face_distances) {
    if (!std::isfinite(value) || face_by_id(ko.cu, face_id) == nullptr) {
      *r_err = "Per-face offset needs finite distances on input faces";
      return false;
    }
    const float *existing = ko.distances.lookup_ptr(face_id);
    if (existing && *existing != value) {
      *r_err = "Conflicting distances for the same face";
      return false;
    }
    ko.distances.add_overwrite(face_id, value);
  }
  ko.radius_grows = radius_grows;
  ko.tol = std::max(sheet_tol_of(ko.cu), sheet_sample_tol(ko.cu));
  if (face_distances.is_empty() && fabsf(distance) <= 1.0e-12f) {
    return true;
  }
  k_gather_offset_faces(ko.cu, seeds, with_tangent, ko.tol, ko.faces);
  if (ko.faces.is_empty()) {
    *r_err = "Offset needs a face of the sheet";
    return false;
  }
  if (!face_distances.is_empty()) {
    /* Expand each tangent island before writing anything. Shared carriers are solved once;
     * incompatible laws fail instead of depending on the seed traversal order. */
    Map<int, float> carriers;
    for (const auto &[seed, value] : face_distances) {
      Vector<int> island;
      k_gather_offset_faces(ko.cu, Span<int>(&seed, 1), with_tangent, ko.tol, island);
      for (const int id : island) {
        if (const float *previous = ko.distances.lookup_ptr(id)) {
          if (fabsf(*previous - value) > 1.0e-7f) {
            *r_err = "Different offset distances on one tangent island";
            return false;
          }
        }
        ko.distances.add_overwrite(id, value);
      }
    }
    for (const int id : ko.faces) {
      const auto *face = face_by_id(ko.cu, id);
      const float value = ko.distance_of(id);
      if (const float *previous = carriers.lookup_ptr(face->carrier_id)) {
        if (fabsf(*previous - value) > 1.0e-7f) {
          *r_err = "Faces sharing a carrier require the same offset distance";
          return false;
        }
      }
      carriers.add_overwrite(face->carrier_id, value);
    }
    if (ko.faces.size() == 1) {
      ko.distance = ko.distance_of(ko.faces[0]);
    }
    std::sort(ko.faces.begin(), ko.faces.end());
  }
  /* The frame's snapshot is what the intent check compares against, and what a failure goes back
   * to. Nothing has been written yet. The pull of an axis-aligned plane is checked like every
   * other offset. */
  const SheetLocalResult result = sheet_local_commit(ob, [&](Curve *before, SheetLocalCheck &check) {
    check.name = "offset";
    check.intent = [&](Curve *was, const char **why) {
      return ko.via_tool ? k_offset_tool_intent(ko, was, why) : k_offset_intent(ko, was, why);
    };
    auto finish = [&](const bool ok) {
      return ok ? SheetLocalResult::done() : SheetLocalResult::failed(*r_err);
    };
    KStage stage = k_offset_by_pull(ko, r_err);
    if (stage != KStage::Next) {
      return finish(stage == KStage::Done);
    }
    stage = k_offset_carriers(ko, r_err);
    if (stage != KStage::Next) {
      return finish(stage == KStage::Done);
    }
    if (!k_offset_corners(ko, r_err)) {
      if (ko.event.kind == KTopologyEvent::Kind::VertexSplits && ko.faces.size() == 1) {
        ko.moves.clear();
        return finish(k_offset_route_tool(ko, ko.faces[0], r_err) == KStage::Done);
      }
      return finish(false);
    }
    stage = k_offset_check_faces(ko, r_err);
    if (stage != KStage::Next) {
      return finish(stage == KStage::Done);
    }
    k_offset_write_nets(ko);
    if (!k_offset_write_curves(ko, r_err)) {
      return finish(false);
    }
    k_offset_cover_planes(ko);
    stage = k_offset_ruled_neighbors(ko, before, r_err);
    if (stage == KStage::Failed && ko.event.kind == KTopologyEvent::Kind::FaceVanishes) {
      /* L4: what was written goes back, and the moved face cuts instead. */
      stage = k_offset_route_neighbor_vanishes(ko, before, r_err);
    }
    if (stage != KStage::Next) {
      return finish(stage == KStage::Done);
    }
    k_offset_settle_pcurves(ko, before);
    sheet_assign_kind(ko.cu);
    sheet_sync_trims(ob, ko.cu);
    k_offset_drop_trims(ko);
    return finish(true);
  });
  if (!result.ok()) {
    *r_err = result.why;
  }
  return result.ok();
}
