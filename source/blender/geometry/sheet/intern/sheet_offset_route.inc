/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The topology events of an offset, handed to the routes that build regions anew (L4 of
 * memo/local_edit_core_plan.md). An offset written in place keeps the topology. When it cannot,
 * the event (#KTopologyEvent) says what would change, and one of these does it:
 * - A face beside the moved one would vanish: a chamfer eaten by its bore wall, the chamfer or
 *   fillet of a rim under a top that sinks past it. The moved face goes in as a tool
 *   (#KOffset::as_tool). The Boolean's arrangement cuts the faces the tool crosses, classifies
 *   the regions and sews them; what lay beside the face goes where the tool covers it.
 * - The moved face itself would vanish: a fillet grown past the corner it rounds. The planes it
 *   ran between meet where it was, the way deleting it heals (#sheet_heal_between_planes).
 * - A closed cylinder or cone that would cross a side face goes in as a cylinder or frustum.
 * Each route ends in the intent check of the Boolean path (#k_offset_tool_intent). Any other
 * event stays refused, and the report names it.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

/** Whether `face_id` is a whole wall around its axis: one of its edges is a closed circle. */
static bool k_face_is_full_wall(Curve *cu, const int face_id)
{
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face_id && edge.vert_a_id != 0 && edge.vert_a_id == edge.vert_b_id) {
      return true;
    }
  }
  return false;
}

/**
 * A face that can go in as a tool: a plane (#sheet_offset_as_tool sweeps its outline) or a whole
 * cylinder or cone (it becomes the solid it bounds). A part of a round would become a whole
 * cylinder, which is not the face.
 */
static bool k_face_can_be_tool(const KOffset &ko, const int face_id, const char **r_why)
{
  Curve *cu = ko.cu;
  const CurveSheetFace *face = face_by_id(cu, face_id);
  KPlane law;
  if (face == nullptr || !k_read_law(face_carrier(cu, face), law)) {
    *r_why = "A free face cannot go through a cut yet";
    return false;
  }
  if (law.cylinder && !k_face_is_full_wall(cu, face_id)) {
    *r_why = "A part of a round face cannot go through a cut yet";
    return false;
  }
  return true;
}

/**
 * Report `event` with what the route said when it failed, so that the reason the route was tried
 * stays in the message.
 */
static const char *k_route_failed(const char *event, const char *why)
{
  if (why == event || why == nullptr) {
    return event;
  }
  /* The message outlives the call, as the kernel's other messages do: one per thread. */
  static thread_local char text[384];
  BLI_snprintf(text, sizeof(text), "%s; cutting with the moved face failed: %s", event, why);
  return text;
}

/**
 * After the Boolean, every edge from a face on a planned cylinder or cone to a plane across its
 * axis is the circle where they meet, as the offset in place writes it. The Boolean keeps an edge
 * the body had where the cut runs along it within the tolerance: the rim of a chamfer the wall
 * grew exactly to, fitted and a little off that circle. It goes onto the circle.
 */
static void k_offset_exact_rims(const KOffset &ko)
{
  Curve *cu = id_cast<Curve *>(ko.ob->data);
  const float tol = ko.tol;
  bool changed = false;
  for (const KPlane &law : ko.planned) {
    if (!law.cylinder) {
      continue;
    }
    const float3 axis = math::normalize(law.axis);
    for (const CurveSheetFace &face : cu->sheet_faces) {
      const Nurb *nu = nurb_at(cu, face.nu_index);
      bool on = is_face_nurb(nu);
      for (int k = 0; on && k <= 8; k++) {
        float p[3];
        sheet_face_point(nu, float(k % 3) * 0.5f, float(k / 3) * 0.5f, p);
        on = k_law_distance(law, float3(p)) <= tol;
      }
      if (!on) {
        continue;
      }
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        const CurveSheetEdge *partner = (edge.face_id == face.face_id) ?
                                            edge_by_id(cu, edge.partner_edge_id) :
                                            nullptr;
        const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) :
                                                             nullptr;
        KPlane plane;
        CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
        if (other == nullptr || curve == nullptr || curve->co == nullptr ||
            curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE ||
            !k_read_plane(face_carrier(cu, other), plane) || plane.cylinder ||
            fabsf(math::dot(plane.n, axis)) < 0.9999f)
        {
          continue;
        }
        const float along = math::dot(plane.n, plane.o - law.o) / math::dot(plane.n, axis);
        const float3 center = law.o + axis * along;
        const float radius = law.radius_at(along);
        Vector<float3> co;
        bool near = radius > tol;
        for (int i = 0; near && i < curve->co_num; i++) {
          const float3 rel = curve_co(curve, i) - center;
          const float3 radial = rel - axis * math::dot(rel, axis);
          const float rd = math::length(radial);
          near = rd > 1.0e-9f && fabsf(rd - radius) <= tol && fabsf(math::dot(rel, axis)) <= tol;
          co.append(center + radial * (radius / std::max(rd, 1.0e-9f)));
        }
        if (!near) {
          continue;
        }
        curve_set_co(curve, co);
        curve_set_circle(curve, center, axis, radius, tol, curve->curve_flag);
        k_reproject_curve(cu, curve);
        for (const int vert_id : {curve->vert_a_id, curve->vert_b_id}) {
          CurveSheetVertex *vert = vert_by_id(cu, vert_id);
          const float3 end = curve_co(curve, vert_id == curve->vert_a_id ? 0 : curve->co_num - 1);
          if (vert != nullptr) {
            vert_set(vert, end);
          }
        }
        changed = true;
      }
    }
  }
  if (changed) {
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id)) {
        copy_v3_v3(edge.a, va->co);
      }
      if (const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id)) {
        copy_v3_v3(edge.b, vb->co);
      }
    }
    sheet_sync_trims(ko.ob, cu);
  }
}

/** Send `face_id` in as a tool after an event; the event stays in the report when that fails. */
static KStage k_offset_route_tool(KOffset &ko, const int face_id, const char **r_err)
{
  const char *event = *r_err;
  const char *why = nullptr;
  if (!k_face_can_be_tool(ko, face_id, &why)) {
    *r_err = k_route_failed(event, why);
    return KStage::Failed;
  }
  const KStage stage = ko.as_tool(face_id, r_err);
  if (stage == KStage::Failed) {
    *r_err = k_route_failed(event, *r_err);
    return stage;
  }
  k_offset_exact_rims(ko);
  return stage;
}

/**
 * The round `face_id` grown so far that it no longer meets the two planes it runs between inside
 * the corner they make: its new radius reaches the line where the planes meet. Then the face is
 * gone and the planes meet in the sharp edge.
 */
static bool k_round_grows_past_corner(const KOffset &ko, const int face_id)
{
  Curve *cu = ko.cu;
  const CurveSheetFace *face = face_by_id(cu, face_id);
  KPlane was, now;
  if (face == nullptr || !k_read_law(face_carrier(cu, face), was) || !was.cylinder ||
      was.slope != 0.0f || !ko.plane_of_face(face, now) || k_face_is_full_wall(cu, face_id))
  {
    return false;
  }
  const float3 axis = math::normalize(was.axis);
  Vector<KPlane> planes;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetEdge *partner = (edge.face_id == face_id) ?
                                        edge_by_id(cu, edge.partner_edge_id) :
                                        nullptr;
    const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
    KPlane p;
    if (other == nullptr || !ko.plane_of_face(other, p) || p.cylinder ||
        fabsf(math::dot(p.n, axis)) > 1.0e-3f)
    {
      continue;
    }
    bool seen = false;
    for (const KPlane &q : planes) {
      seen |= q.carrier_id == p.carrier_id;
    }
    if (!seen) {
      planes.append(p);
    }
  }
  if (planes.size() != 2) {
    return false;
  }
  /* The corner line, read in the plane across the axis through its origin. */
  KPlane across;
  across.n = axis;
  across.o = was.o;
  float3 corner;
  if (!k_planes_meet(planes[0], planes[1], across, corner)) {
    return false;
  }
  const float reach = math::distance(corner, was.o);
  return was.radius < reach - ko.tol && now.radius >= reach - ko.tol;
}

/** The moved round grows past its corner: its neighbors meet where it was. */
static KStage k_offset_route_round_gone(KOffset &ko, const int face_id, const char **r_err)
{
  const char *event = *r_err;
  const CurveSheetFace *face = face_by_id(ko.cu, face_id);
  KPlane now;
  if (face != nullptr && ko.plane_of_face(face, now)) {
    ko.planned.append(now);
  }
  ko.via_tool = true;
  const char *why = nullptr;
  if (!sheet_heal_between_planes(ko.ob, face_id, &why)) {
    *r_err = k_route_failed(event, why);
    return KStage::Failed;
  }
  sheet_validate(ko.ob, "offset.heal");
  return KStage::Done;
}

/**
 * An edge of the moved `face_id` would shrink away (#k_offset_check_faces). Nothing is written
 * yet. A round grown past its corner heals; a face that can be a tool cuts.
 */
static KStage k_offset_route_edge_vanishes(KOffset &ko, const int face_id, const char **r_err)
{
  if (ko.faces.size() == 1 && k_round_grows_past_corner(ko, face_id)) {
    return k_offset_route_round_gone(ko, face_id, r_err);
  }
  return k_offset_route_tool(ko, face_id, r_err);
}

/**
 * A face beside the moved one would vanish (#k_cover_ruled_face), found after the nets and edges
 * were written: the sheet goes back to `before` and the one moved face goes in as a tool.
 */
static KStage k_offset_route_neighbor_vanishes(KOffset &ko, Curve *before, const char **r_err)
{
  if (ko.event.kind != KTopologyEvent::Kind::FaceVanishes || ko.faces.size() != 1) {
    return KStage::Failed;
  }
  sheet_restore(ko.ob, before);
  ko.moves.clear();
  return k_offset_route_tool(ko, ko.faces[0], r_err);
}
