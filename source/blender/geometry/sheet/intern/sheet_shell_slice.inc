/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Slice two closed outputs from one arrangement of a solid and a finite sheet.
 * Each cap use binds the same intersection interval as its target use.
 */

static bool sheet_slice_regions(Object *shell,
                                Object *inside,
                                const Vector<int> &body_a,
                                const Vector<int> &body_b,
                                SheetIntersectionTable &segments,
                                const Map<int, short> &cutter_senses,
                                const char **r_error)
{
  Curve *cu = id_cast<Curve *>(shell->data);
  if (segments.segments.is_empty()) {
    *r_error = "The finite sheet has no separating intersection with the body";
    return false;
  }
  Set<int> cut_edges;
  for (const SheetIntersectionSegment &segment : segments.segments) {
    if (segment.emitted_coedges.size() != 4) {
      *r_error = "An intersection interval was not shared by both finite supports";
      return false;
    }
    for (const int id : segment.emitted_coedges) {
      cut_edges.add(id);
    }
  }
  Map<int, int> group;
  Vector<Vector<int>> components;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (!body_a.contains(face.nu_index) || group.contains(face.face_id)) {
      continue;
    }
    const int index = int(components.size());
    Vector<int> faces = {face.face_id};
    group.add(face.face_id, index);
    for (int i = 0; i < faces.size(); i++) {
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id != faces[i] || cut_edges.contains(edge.edge_id)) {
          continue;
        }
        const CurveSheetEdge *other = edge_by_id(cu, edge.partner_edge_id);
        if (other != nullptr && body_a.contains(other->nu_index) &&
            !group.contains(other->face_id))
        {
          group.add(other->face_id, index);
          faces.append(other->face_id);
        }
      }
    }
    components.append(std::move(faces));
  }
  Set<int> caps;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (!body_b.contains(face.nu_index)) {
      continue;
    }
    float3 witness;
    face_inside_point(cu, face.face_id, witness);
    if (body_contains(cu, body_a, witness)) {
      caps.add(face.face_id);
    }
  }
  if (caps.is_empty()) {
    *r_error = "The finite sheet has no cap region inside the solid";
    return false;
  }
  /* An original boundary of the finite cutter inside the cap is a real hole.
   * Report its position instead of extending the surface through it. */
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetEdge *other = edge_by_id(cu, edge.partner_edge_id);
    if (caps.contains(edge.face_id) && !cut_edges.contains(edge.edge_id) &&
        (other == nullptr || !caps.contains(other->face_id)))
    {
      static char message[192];
      BLI_snprintf(message,
                   sizeof(message),
                   "The finite cutter leaves an open cap near (%.6g, %.6g, %.6g)",
                   double(edge.a[0]),
                   double(edge.a[1]),
                   double(edge.a[2]));
      *r_error = message;
      return false;
    }
  }
  /* A cylindrical cap connects two previously disconnected disks of the target.
   * Classify each outer-shell component against the oriented retained cap; the
   * connected solid test below checks the grouping after those caps are sewn. */
  bool populated[2] = {false, false};
  for (const Vector<int> &component : components) {
    int classified = -1;
    for (const int face_id : component) {
      float3 witness;
      face_inside_point(cu, face_id, witness);
      sheet_query::ClosestPoint nearest;
      for (const int cap : caps) {
        const auto at = sheet_query::closest_point(
            *cu, float4x4::identity(), double3(witness), sheet_sample_tol(cu), cap);
        if (at.valid && (!nearest.valid || at.distance < nearest.distance)) {
          nearest = at;
          const CurveSheetFace *support = face_by_id(cu, cap);
          const short original = cutter_senses.lookup_default(support->nu_index, support->sense);
          if ((original < 0) != (support->sense < 0)) {
            nearest.surface.normal = -nearest.surface.normal;
          }
        }
      }
      if (!nearest.valid) {
        continue;
      }
      const double signed_distance = math::dot(double3(witness) - nearest.surface.position,
                                               nearest.surface.normal);
      if (fabs(signed_distance) <= sheet_tol_of(cu) * 0.01) {
        continue;
      }
      const int side = signed_distance > 0.0 ? 0 : 1;
      if (classified >= 0 && classified != side) {
        *r_error = "The finite cutter does not consistently separate the target shell";
        return false;
      }
      classified = side;
    }
    if (classified < 0) {
      *r_error = "The finite cutter has no consistent oriented side at the intersection";
      return false;
    }
    populated[classified] = true;
    for (const int face_id : component) {
      group.lookup(face_id) = classified;
    }
  }
  if (!populated[0] || !populated[1]) {
    *r_error = "The finite sheet does not divide the target into two sides";
    return false;
  }
  Curve *arranged = sheet_snapshot(shell);
  if (arranged == nullptr) {
    *r_error = "Could not save the shared slice arrangement";
    return false;
  }
  BLI_SCOPED_DEFER([&]() { BKE_id_free(nullptr, arranged); });
  Object *outputs[2] = {shell, inside};
  for (int side = 0; side < 2; side++) {
    Object *out = outputs[side];
    sheet_restore(out, arranged);
    Curve *result = id_cast<Curve *>(out->data);
    Vector<int> removed;
    for (const CurveSheetFace &face : result->sheet_faces) {
      const int index = group.lookup_default(face.face_id, -1);
      const int keep = side;
      if (index != keep && !caps.contains(face.face_id)) {
        removed.append(face.face_id);
      }
    }
    for (const int id : removed) {
      sheet_kef_face(result, id);
    }
    /* The cutter's retained patch seams are interior edges of the cap. Their
     * original parameter-side winding cannot anchor both opposite copies of it.
     * Keep their shared rational curve/UVs and let the cap loops follow the solid. */
    for (CurveSheetEdge &edge : result->sheet_edges) {
      if (caps.contains(edge.face_id) && !cut_edges.contains(edge.edge_id)) {
        edge.side = -1;
        edge.t0 = 0.0f;
        edge.t1 = 1.0f;
      }
    }
    SheetIntersectionTable bound = segments;
    if (!sheet_intersections_bind(result, bound)) {
      *r_error = "The finite cap does not close against the target intersection intervals";
      return false;
    }
    sheet_order_loops(result);
    if (!sheet_intersections_check_bound(result, bound, true)) {
      *r_error = "The finite cap uses cannot be oriented consistently";
      return false;
    }
    Vector<int> protected_edges;
    for (const SheetIntersectionSegment &segment : bound.segments) {
      protected_edges.extend({segment.result_coedges[0], segment.result_coedges[1]});
    }
    sheet_sew(out, protected_edges);
    if (!sheet_intersections_check_bound(result, bound)) {
      *r_error = "Sew changed a finite cap intersection interval";
      return false;
    }
    sheet_assign_kind(result);
    sheet_sync_trims(out, result);
    drop_faceless_nurbes(out);
    sheet_drop_loose_verts(result);
    sheet_assign_kind(result);
    if (sheet_query::bodies(*result).size() != 1) {
      *r_error = "A side of the finite Slice is not one connected solid";
      return false;
    }
  }
  return true;
}

bool sheet_slice_finite(Object *sheet, Object *tool, Object *inside, const char **r_error)
{
  if (sheet == nullptr || tool == nullptr || inside == nullptr || sheet == tool || sheet == inside)
  {
    *r_error = "Finite Slice needs a solid, a separate sheet and an output";
    return false;
  }
  Curve *before = sheet_snapshot(sheet);
  Curve *inner_before = sheet_snapshot(inside);
  if (before == nullptr || inner_before == nullptr) {
    if (before != nullptr) {
      BKE_id_free(nullptr, before);
    }
    if (inner_before != nullptr) {
      BKE_id_free(nullptr, inner_before);
    }
    *r_error = "Could not save both finite Slice outputs";
    return false;
  }
  BLI_SCOPED_DEFER([&]() {
    BKE_id_free(nullptr, before);
    BKE_id_free(nullptr, inner_before);
  });
  Curve *cu = id_cast<Curve *>(sheet->data);
  const Vector<int> target = sheet_face_nurbs(cu, true);
  Vector<int> cutter;
  const bool copied = copy_body(sheet, tool, cutter, false, true, true) > 0;
  if (!copied) {
    *r_error = "Could not preserve the finite cutter's retained topology";
  }
  const bool ok = copied &&
                  sheet_boolean_bodies(
                      sheet, target, cutter, 1, r_error, false, nullptr, nullptr, inside) >= 0 &&
                  sheet_split_verify(sheet, inside, before, r_error);
  if (!ok) {
    sheet_restore(sheet, before);
    sheet_restore(inside, inner_before);
  }
  return ok;
}
