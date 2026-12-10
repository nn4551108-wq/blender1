/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Closed cavities with exact analytic offsets. A whole sphere or ring torus uses the same
 * offset as a face edit. A capped cylinder or frustum has its wall offset normally and its
 * caps translated inwards. This deliberately does not fit a cavity to arbitrary trimmed or
 * freeform faces: their intersections and clearance still need a general shell solver.
 * Included by sheet_kernel.inc after the planar shell.
 */

int sheet_shell_analytic_faces(Object *ob,
                               const Span<int> openings,
                               const float thickness,
                               const Span<std::pair<int, float>> walls,
                               const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const int face_count = BLI_listbase_count(&cu->sheet_faces);
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID || !ELEM(face_count, 1, 3)) {
    return 0;
  }
  auto wall_thickness = [&](const int face_id) {
    for (const auto &[id, value] : walls) {
      if (id == face_id) {
        return value;
      }
    }
    return thickness;
  };
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (!openings.contains(face.face_id)) {
      const float value = wall_thickness(face.face_id);
      if (!std::isfinite(value) || value <= 0.0f) {
        *r_err = "Each retained analytic shell face needs a finite positive thickness";
        return -1;
      }
    }
  }
  Object *tool = sheet_tool_surface_new("AnalyticShellCavity");
  BKE_id_free(nullptr, tool->data);
  Curve *copy = sheet_snapshot(ob);
  tool->data = copy ? &copy->id : nullptr;
  if (tool->data == nullptr) {
    sheet_tool_surface_free(tool);
    *r_err = "Shell could not copy the body";
    return -1;
  }
  BLI_SCOPED_DEFER([&]() { sheet_tool_surface_free(tool); });
  float matrix[4][4];
  BKE_object_to_mat4(ob, matrix);
  BKE_object_apply_mat4(tool, matrix, false, false);
  Curve *inner = id_cast<Curve *>(tool->data);
  sheet_carriers_ensure(inner);
  const float tol = sheet_tol_of(inner);
  double expected_inner = 0.0;
  Vector<Nurb *> rims;
  Vector<int> inner_openings;
  BLI_SCOPED_DEFER([&]() {
    for (Nurb *rim : rims) {
      BKE_nurb_free(rim);
    }
  });
  if (face_count == 1) {
    if (!openings.is_empty()) {
      return 0;
    }
    CurveSheetFace *face = &*inner->sheet_faces.begin();
    CurveSheetCarrier *carrier = face_carrier(inner, face);
    carrier_guess_sphere(inner, carrier);
    carrier_guess_torus(inner, carrier);
    if (carrier == nullptr ||
        !ELEM(carrier->kind, CU_SHEET_CARRIER_SPHERE, CU_SHEET_CARRIER_TORUS))
    {
      return 0;
    }
    const double radius = carrier->kind == CU_SHEET_CARRIER_SPHERE ? carrier->radius :
                                                                     carrier->radius2;
    const float value = wall_thickness(face->face_id);
    const double inset = radius - value;
    expected_inner = carrier->kind == CU_SHEET_CARRIER_SPHERE ?
                         4.0 * M_PI * inset * inset * inset / 3.0 :
                         2.0 * M_PI * M_PI * carrier->radius * inset * inset;
    const int id = face->face_id;
    if (!sheet_offset_faces(tool, Span<int>(&id, 1), -value, false, r_err, false)) {
      return -1;
    }
  }
  else {
    KPlane wall;
    Vector<KPlane> caps;
    Vector<int> cap_ids;
    int wall_id = 0;
    for (CurveSheetFace &face : inner->sheet_faces) {
      KPlane law;
      if (!k_read_law(face_carrier(inner, &face), law)) {
        return 0;
      }
      if (law.cylinder) {
        if (wall_id != 0) {
          return 0;
        }
        wall_id = face.face_id;
        wall = law;
      }
      else {
        caps.append(law);
        cap_ids.append(face.face_id);
      }
    }
    if (wall_id == 0 || caps.size() != 2 || !k_face_is_full_wall(inner, wall_id)) {
      return 0;
    }
    for (const int id : openings) {
      if (!cap_ids.contains(id)) {
        *r_err = "An analytic shell opening must be one of the two complete plane caps";
        return -1;
      }
    }
    const float3 axis = math::normalize(wall.axis);
    if (fabsf(math::dot(caps[0].n, axis)) < SHEET_COS_PARALLEL ||
        fabsf(math::dot(caps[1].n, axis)) < SHEET_COS_PARALLEL)
    {
      return 0;
    }
    const float a = math::dot(caps[0].o - wall.o, axis);
    const float b = math::dot(caps[1].o - wall.o, axis);
    const float h0 = std::min(a, b), h1 = std::max(a, b);
    const int lower_id = cap_ids[a < b ? 0 : 1], upper_id = cap_ids[a < b ? 1 : 0];
    const bool open_lower = openings.contains(lower_id), open_upper = openings.contains(upper_id);
    const double r0 = wall.radius_at(h0), r1 = wall.radius_at(h1);
    const double reference = M_PI * double(h1 - h0) * (r0 * r0 + r0 * r1 + r1 * r1) / 3.0;
    double actual = 0.0;
    /* A full wall and two planes are not sufficient evidence of a whole frustum: trims can
     * cut away other regions. Check its volume before replacing its private copy. */
    if (reference <= 0.0 || !sheet_mass_volume(inner, actual) ||
        fabs(actual - reference) > 1.0e-5 * reference)
    {
      return 0;
    }
    KPlane inset = wall;
    inset.radius -= wall_thickness(wall_id) * sqrtf(1.0f + wall.slope * wall.slope);
    const float lo = h0 + (open_lower ? 0.0f : wall_thickness(lower_id));
    const float hi = h1 - (open_upper ? 0.0f : wall_thickness(upper_id));
    const float lower_radius = inset.radius_at(lo), upper_radius = inset.radius_at(hi);
    if (hi - lo <= 4.0f * tol || std::min(lower_radius, upper_radius) <= 4.0f * tol) {
      *r_err = "The shell is thicker than the cylinder or cone";
      return -1;
    }
    float3 side = math::cross(axis, float3(1.0f, 0.0f, 0.0f));
    if (math::length_squared(side) < 1.0e-8f) {
      side = math::cross(axis, float3(0.0f, 1.0f, 0.0f));
    }
    side = math::normalize(side);
    const float3 across = math::cross(axis, side);
    for (const int cap : IndexRange(2)) {
      if (!(cap == 0 ? open_lower : open_upper)) {
        continue;
      }
      const float h = cap == 0 ? h0 : h1;
      Nurb *rim = k_frustum_nurb(wall.o,
                                 axis,
                                 side,
                                 across,
                                 wall.radius_at(h),
                                 inset.radius_at(h),
                                 h,
                                 h,
                                 cap == 0 ? -axis : axis);
      if (!rim) {
        *r_err = "Could not build the analytic shell rim";
        return -1;
      }
      rims.append(rim);
      /* The private cavity is built wall/lower/upper, before any face is removed. */
      inner_openings.append(cap + 1);
    }
    expected_inner = M_PI * double(hi - lo) *
                     (double(lower_radius) * lower_radius + double(lower_radius) * upper_radius +
                      double(upper_radius) * upper_radius) /
                     3.0;
    Nurb *parts[3] = {
        k_frustum_nurb(wall.o,
                       axis,
                       side,
                       across,
                       lower_radius,
                       upper_radius,
                       lo,
                       hi,
                       -across - axis * wall.slope),
        k_cylinder_nurb(wall.o, axis, side, across, lower_radius, lo, lo, true, -axis),
        k_cylinder_nurb(wall.o, axis, side, across, upper_radius, hi, hi, true, axis)};
    if (parts[0] == nullptr || parts[1] == nullptr || parts[2] == nullptr) {
      for (Nurb *part : parts) {
        if (part != nullptr) {
          BKE_nurb_free(part);
        }
      }
      *r_err = "Shell could not build the analytic cavity";
      return -1;
    }
    BKE_nurbList_free(&inner->nurb);
    BKE_curve_sheet_clear(inner);
    for (Nurb *part : parts) {
      BLI_addtail(&inner->nurb, part);
    }
    sheet_rebuild(tool);
    k_tool_carriers(inner, inset);
    ed_sheet_note_extrusion(tool, 0, 1, 2, {});
    /* A conical wall is not an extrusion; restore its exact law after naming the faces. */
    k_tool_carriers(inner, inset);
  }
  inner = id_cast<Curve *>(tool->data);
  SheetMass outer_mass, inner_mass;
  if (inner->sheet_kind != CU_SHEET_KIND_SOLID || !sheet_mass_compute(cu, outer_mass) ||
      !sheet_mass_compute(inner, inner_mass) || outer_mass.failed_faces != 0 ||
      inner_mass.failed_faces != 0 || inner_mass.sampled_faces != 0 ||
      !(inner_mass.volume > 0.0 && inner_mass.volume < outer_mass.volume) ||
      fabs(inner_mass.volume - expected_inner) > 1.0e-5 * expected_inner)
  {
    *r_err = "Shell could not verify the analytic cavity";
    return -1;
  }
  /* The closed private cavity supplies its exact mass. Only then remove its opening caps;
   * no partial result has been installed on the input body. */
  std::sort(inner_openings.begin(), inner_openings.end(), [](const int a, const int b) {
    return a > b;
  });
  for (const int nu_index : inner_openings) {
    CurveSheetFace *face = nullptr;
    for (CurveSheetFace &candidate : inner->sheet_faces) {
      if (candidate.nu_index == nu_index) {
        face = &candidate;
        break;
      }
    }
    if (!face) {
      *r_err = "Could not resolve an analytic cavity opening";
      return -1;
    }
    sheet_kef_face(inner, face->face_id);
    ed_sheet_drop_nurb(tool, nu_index);
  }
  const SheetLocalResult result = sheet_local_commit(
      ob, [&](Curve * /*before*/, SheetLocalCheck &check) {
        check.name = "shell.analytic";
        check.solid = true;
        check.has_volume = true;
        check.volume = outer_mass.volume - expected_inner;
        check.validate_stage = "shell.analytic";
        check.why = "The analytic shell did not close";
        for (const int id : openings) {
          Curve *made = id_cast<Curve *>(ob->data);
          CurveSheetFace *face = face_by_id(made, id);
          if (!face) {
            return SheetLocalResult::failed("Could not resolve an analytic shell opening");
          }
          const int nu_index = face->nu_index;
          sheet_kef_face(made, id);
          if (!face_has_nu(made, nu_index)) {
            ed_sheet_drop_nurb(ob, nu_index);
          }
        }
        Vector<int> added;
        if (copy_body(ob, tool, added, true, false) != face_count - inner_openings.size()) {
          return SheetLocalResult::failed("Shell could not copy the analytic cavity");
        }
        if (!rims.is_empty()) {
          Curve *made = id_cast<Curve *>(ob->data);
          for (Nurb *rim : rims) {
            BLI_addtail(&made->nurb, rim);
          }
          rims.clear();
          sheet_rebuild(ob);
        }
        sheet_sew(ob);
        Curve *made = id_cast<Curve *>(ob->data);
        sheet_assign_kind(made);
        sheet_sync_trims(ob, made);
        return SheetLocalResult::done();
      });
  if (!result.ok()) {
    *r_err = result.why;
  }
  return result.ok() ? 1 : -1;
}

static int sheet_shell_closed_analytic(Object *ob, const float thickness, const char **r_err)
{
  return sheet_shell_analytic_faces(ob, {}, thickness, {}, r_err);
}
