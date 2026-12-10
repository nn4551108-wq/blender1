/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Complete component transforms. No topology reconstruction or ID allocation is needed. */
namespace sheet_op {

struct TransformSelection {
  Set<int> faces, nurbs, carriers, curves, vertices;
};

static bool transform_selection(const Body &body,
                                const Span<int> face_ids,
                                TransformSelection &sel,
                                std::string &error)
{
  if (!body.cu || face_ids.is_empty()) {
    error = "Select complete Sheet surfaces or bodies";
    return false;
  }
  for (const int id : face_ids) {
    sel.faces.add(id);
  }
  int found = 0;
  for (const CurveSheetFace &face : body.cu->sheet_faces) {
    if (sel.faces.contains(face.face_id)) {
      found++;
      const Nurb *nu = nurb_at(body.cu, face.nu_index);
      if (!nu || !nu->bp || nu->pntsv <= 1) {
        error = "The selected surface has no editable NURBS carrier";
        return false;
      }
      sel.nurbs.add(face.nu_index);
      if (face.carrier_id) {
        sel.carriers.add(face.carrier_id);
      }
    }
  }
  if (found != sel.faces.size()) {
    error = "A selected Sheet face no longer exists";
    return false;
  }
  for (const CurveSheetFace &face : body.cu->sheet_faces) {
    if (!sel.faces.contains(face.face_id) &&
        (sel.nurbs.contains(face.nu_index) || sel.carriers.contains(face.carrier_id)))
    {
      error = "Selected and unselected faces share a carrier; extract the surface first";
      return false;
    }
  }
  for (const CurveSheetEdge &edge : body.cu->sheet_edges) {
    if (sel.faces.contains(edge.face_id)) {
      if (edge.partner_edge_id) {
        const CurveSheetEdge *partner = edge_by_id(body.cu, edge.partner_edge_id);
        if (partner && !sel.faces.contains(partner->face_id)) {
          error = "Connected partial faces need adjacent-face repair; select the complete body";
          return false;
        }
      }
      if (edge.curve_id) {
        sel.curves.add(edge.curve_id);
      }
      if (edge.vert_a_id) {
        sel.vertices.add(edge.vert_a_id);
      }
      if (edge.vert_b_id) {
        sel.vertices.add(edge.vert_b_id);
      }
    }
  }
  for (const CurveSheetEdge &edge : body.cu->sheet_edges) {
    if (!sel.faces.contains(edge.face_id) &&
        (sel.curves.contains(edge.curve_id) || sel.vertices.contains(edge.vert_a_id) ||
         sel.vertices.contains(edge.vert_b_id)))
    {
      error = "Connected partial faces need adjacent-face repair; select the complete body";
      return false;
    }
  }
  for (const CurveSharedEdge &edge : body.cu->shared_edges) {
    const bool a = sel.faces.contains(edge.face_id_a) || sel.nurbs.contains(edge.nu_index_a);
    const bool b = sel.faces.contains(edge.face_id_b) || sel.nurbs.contains(edge.nu_index_b);
    if ((a || b) && edge.ob_a != edge.ob_b) {
      error = "The selection has a shared edge with another owner; detach it first";
      return false;
    }
  }
  return true;
}

bool transform_components(const Body &body,
                          const Span<int> face_ids,
                          Vector<Vector<int>> &r_components,
                          std::string &r_error)
{
  TransformSelection sel;
  r_components.clear();
  if (!transform_selection(body, face_ids, sel, r_error)) {
    return false;
  }
  int covered = 0;
  for (const Vector<int> &component : sheet_query::bodies(*body.cu)) {
    int selected = 0;
    for (const int id : component) {
      selected += sel.faces.contains(id);
    }
    if (selected && selected != component.size()) {
      r_error = "Connected partial faces need adjacent-face repair; select the complete body";
      r_components.clear();
      return false;
    }
    if (selected) {
      TransformSelection component_selection;
      if (!transform_selection(body, component, component_selection, r_error)) {
        r_components.clear();
        return false;
      }
      r_components.append(component);
      covered += selected;
    }
  }
  if (covered != sel.faces.size() || r_components.is_empty()) {
    r_error = "The selection does not contain complete Sheet components";
    r_components.clear();
    return false;
  }
  return true;
}

static void transform_double_point(const float4x4 &mat, double point[3])
{
  const double3 p(point);
  for (int row = 0; row < 3; row++) {
    point[row] = double(mat[3][row]);
    for (int col = 0; col < 3; col++) {
      point[row] += double(mat[col][row]) * p[col];
    }
  }
}

Result transform(Body &body, const Span<int> face_ids, const float4x4 &matrix, const Context &ctx)
{
  TransformSelection sel;
  std::string why;
  if (!transform_selection(body, face_ids, sel, why)) {
    return Result::failed(why.c_str());
  }
  for (int col = 0; col < 4; col++) {
    for (int row = 0; row < 4; row++) {
      if (!std::isfinite(matrix[col][row])) {
        return Result::failed("Sheet transform must be finite");
      }
    }
  }
  const float3x3 linear(matrix);
  const float largest_axis = std::max(
      {math::length(linear[0]), math::length(linear[1]), math::length(linear[2])});
  const float smallest_axis = std::min(
      {math::length(linear[0]), math::length(linear[1]), math::length(linear[2])});
  const float volume_scale = math::length(linear[0]) * math::length(linear[1]) *
                             math::length(linear[2]);
  if (volume_scale < 1e-20f || smallest_axis <= largest_axis * 1e-7f ||
      math::determinant(linear) <= volume_scale * 1e-6f)
  {
    return Result::failed("Sheet scale must be nonsingular and preserve orientation");
  }
  if (matrix[0][3] != 0 || matrix[1][3] != 0 || matrix[2][3] != 0 || matrix[3][3] != 1) {
    return Result::failed("Sheet transform must be affine");
  }
  for (const int index : sel.nurbs) {
    const Nurb *nu = nurb_at(body.cu, index);
    for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
      const float3 p = math::transform_point(matrix, float3(nu->bp[i].vec));
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        return Result::failed("Sheet transform exceeds the coordinate range");
      }
    }
  }
  return run(body, ctx, [&](Object *host, Result &r) {
    Curve *cu = id_cast<Curve *>(host->data);
    const float scale = std::max(
        {math::length(linear[0]), math::length(linear[1]), math::length(linear[2])});
    const float3x3 normal_matrix = math::transpose(math::invert(linear));
    for (const int index : sel.nurbs) {
      Nurb *nu = nurb_at(cu, index);
      for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
        mul_m4_v3(matrix.ptr(), nu->bp[i].vec);
      }
    }
    for (CurveSheetFace &face : cu->sheet_faces) {
      if (sel.faces.contains(face.face_id)) {
        face.tolerance *= scale;
      }
    }
    for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
      if (!sel.carriers.contains(carrier.carrier_id)) {
        continue;
      }
      /* Planes remain analytic under any invertible affine map. Other analytic kinds can
       * become general rational surfaces; their NURBS control net remains exact. */
      if (carrier.kind == CU_SHEET_CARRIER_PLANE) {
        transform_double_point(matrix, carrier.origin);
        f3d(carrier.normal, math::normalize(normal_matrix * d3f(carrier.normal)));
        carrier.tol *= double(scale);
      }
      else {
        carrier_transform(&carrier, matrix.ptr());
      }
    }
    for (CurveSheetVertex &vertex : cu->sheet_verts) {
      if (sel.vertices.contains(vertex.vert_id)) {
        transform_double_point(matrix, vertex.p);
        copy_v3_v3(vertex.co, float3(vertex.p));
        vertex.tol *= double(scale);
      }
    }
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (sel.faces.contains(edge.face_id)) {
        mul_m4_v3(matrix.ptr(), edge.a);
        mul_m4_v3(matrix.ptr(), edge.b);
        edge.tolerance *= scale;
      }
    }
    for (CurveSheetCurve &curve : cu->sheet_curves) {
      if (!sel.curves.contains(curve.curve_id)) {
        continue;
      }
      for (int i = 0; i < curve.co_num; i++) {
        mul_m4_v3(matrix.ptr(), curve.co + 3 * i);
      }
      for (Nurb &source : curve.geometry) {
        for (int i = 0; i < source.pntsu; i++) {
          mul_m4_v3(matrix.ptr(), source.bp[i].vec);
        }
      }
      curve.tolerance *= scale;
      if (curve.curve_kind == CU_SHEET_CURVE_KIND_LINE) {
        transform_double_point(matrix, curve.curve_origin);
        f3d(curve.curve_dir, math::normalize(linear * d3f(curve.curve_dir)));
      }
      else if (curve.curve_kind == CU_SHEET_CURVE_KIND_CIRCLE) {
        float3 x, y;
        circle_frame(d3f(curve.curve_dir), x, y);
        const float3 tx = linear * x, ty = linear * y;
        const float sx = math::length(tx), sy = math::length(ty);
        if (fabsf(sx - sy) <= 1e-5f * sx && fabsf(math::dot(tx, ty)) <= 1e-5f * sx * sy) {
          transform_double_point(matrix, curve.curve_origin);
          f3d(curve.curve_dir, math::normalize(math::cross(tx, ty)));
          curve.curve_radius *= double(sx);
        }
        else {
          curve_kind_clear(&curve);
        }
      }
      else if (curve.curve_kind == CU_SHEET_CURVE_KIND_INTERSECTION) {
        const CurveSheetCarrier *a = carrier_by_id(cu, curve.support_a);
        const CurveSheetCarrier *b = carrier_by_id(cu, curve.support_b);
        if (!a || !b || !carrier_is_analytic(a) || !carrier_is_analytic(b)) {
          curve_kind_clear(&curve);
        }
      }
      curve.curve_tol *= double(scale);
      curve_kind_range(&curve);
    }
    for (CurveOnSurf &cos : cu->curves_on_surf) {
      if (sel.nurbs.contains(cos.host_nu_index) && cos.disp_co) {
        for (int i = 0; i < cos.disp_count; i++) {
          mul_m4_v3(matrix.ptr(), cos.disp_co + 3 * i);
        }
      }
    }
    r.ok = true;
  });
}

}  // namespace sheet_op
