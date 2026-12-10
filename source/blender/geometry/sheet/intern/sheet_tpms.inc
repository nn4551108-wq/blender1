/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Import an audited, conforming Bezier atlas as a native CurveSheet. Topology is
 * given by chart corner identities, not inferred from spatial proximity. This
 * preserves distinct nearby channels and makes reconstruction history replayable.
 * Included last by sheet_kernel.cc.
 */

struct TpmsCoedge {
  CurveSheetEdge *edge;
  int a, b;
};

static float2 tpms_side_uv(const int side, const float t)
{
  switch (side) {
    case 1:
      return {1.0f, t};
    case 2:
      return {1.0f - t, 1.0f};
    case 3:
      return {0.0f, 1.0f - t};
    default:
      return {t, 0.0f};
  }
}

/** Bound a polynomial boundary's chord error using the Bezier convex hull.
 * UV and space use the same (possibly nonuniform) parameters. A fixed sample
 * count would only test the stored points, missing gaps between those points.
 */
static bool tpms_boundary_parameters(const Span<float3> patch,
                                     const int side,
                                     const double tolerance,
                                     Vector<float> &parameters)
{
  std::array<double3, 6> polygon;
  for (int i = 0; i < 6; i++) {
    const int index = side == 0 ? i : side == 1 ? i * 6 + 5 : side == 2 ? 35 - i : 30 - i * 6;
    polygon[i] = double3(patch[index]);
  }
  parameters.append(0.0f);
  const auto subdivide = [&](auto &&self,
                             const std::array<double3, 6> &controls,
                             const float t0,
                             const float t1,
                             const int depth) -> bool {
    double error = 0.0;
    for (int i = 1; i < 5; i++) {
      const double t = double(i) / 5.0;
      error = std::max(error,
                       math::distance(controls[i], controls[0] * (1.0 - t) + controls[5] * t));
    }
    if (depth >= 5 && error <= tolerance * 0.25) {
      parameters.append(t1);
      return true;
    }
    if (depth >= 12 || parameters.size() >= 4097) {
      return false;
    }
    std::array<double3, 6> work = controls, left, right;
    left[0] = work[0];
    right[5] = work[5];
    for (int level = 1; level < 6; level++) {
      for (int i = 0; i < 6 - level; i++) {
        work[i] = (work[i] + work[i + 1]) * 0.5;
      }
      left[level] = work[0];
      right[5 - level] = work[5 - level];
    }
    const float middle = (t0 + t1) * 0.5f;
    return self(self, left, t0, middle, depth + 1) && self(self, right, middle, t1, depth + 1);
  };
  return subdivide(subdivide, polygon, 0.0f, 1.0f, 0);
}

bool tpms_patch_network_build(Object *ob,
                                     Object *controls,
                                     const float tolerance,
                                     const bool require_solid,
                                     const int step_id,
                                     const char **r_error)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || controls == nullptr ||
      controls->type != OB_MESH || controls->data == nullptr)
  {
    *r_error = "A surface output and a control archive mesh are required";
    return false;
  }
  const Mesh *mesh = id_cast<const Mesh *>(controls->data);
  const Span<float3> positions = mesh->vert_positions();
  const bke::AttributeReader<int> corners = mesh->attributes().lookup<int>("tpms_corner",
                                                                           bke::AttrDomain::Point);
  constexpr int order = 6;
  constexpr int stride = order * order;
  if (positions.is_empty() || positions.size() % stride != 0 || positions.size() > 2359296 ||
      !corners)
  {
    *r_error = "Archive must contain complete 6 by 6 patches and corner identities";
    return false;
  }
  for (const float3 &p : positions) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      *r_error = "Nonfinite control point";
      return false;
    }
  }
  Map<int, float3> node_positions;
  Map<int2, Vector<TpmsCoedge>> adjacency;
  const int count = int(positions.size() / stride);
  const int corner_control[4] = {0, 5, 35, 30};
  for (int f = 0; f < count; f++) {
    Set<int> unique;
    for (int k = 0; k < 4; k++) {
      const int id = corners.varray[f * stride + k];
      if (id < 0 || !unique.add(id)) {
        *r_error = "Collapsed or invalid chart corner";
        return false;
      }
      const float3 p = positions[f * stride + corner_control[k]];
      if (const float3 *old = node_positions.lookup_ptr(id)) {
        if (math::distance(*old, p) > tolerance) {
          *r_error = "One topological vertex has inconsistent chart positions";
          return false;
        }
      }
      else {
        node_positions.add(id, p);
      }
    }
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    *r_error = "Cannot snapshot previous body";
    return false;
  }
  BKE_curve_sheet_clear(cu);
  BKE_nurbList_free(&cu->nurb);
  for (CurveOnSurf &cos : listbase_typed<CurveOnSurf>(cu->curves_on_surf).items_mutable()) {
    BLI_remlink(&cu->curves_on_surf, &cos);
    BKE_curve_on_surf_free(&cos);
  }
  BLI_freelistN(&cu->shared_edges);
  cu->sheet_next_id = 1;
  cu->sheet_kind = 0;
  cu->sheet_tol = tolerance;
  sheet_delta_begin(cu);
  Map<int, int> vertices;
  bool valid = true;
  for (int f = 0; f < count && valid; f++) {
    SheetDeltaOp source(cu, step_id, CU_SHEET_SRC_IMPORT, f + 1);
    Nurb *nu = ed_nurb_new_surface(order, order, order, order, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
    if (nu == nullptr) {
      *r_error = "Cannot allocate NURBS patch";
      valid = false;
      break;
    }
    for (int i = 0; i < stride; i++) {
      copy_v3_v3(nu->bp[i].vec, positions[f * stride + i]);
      nu->bp[i].vec[3] = 1.0f;
      nu->bp[i].weight = nu->bp[i].radius = 1.0f;
    }
    nu->resolu = nu->resolv = 4;
    BLI_addtail(&cu->nurb, nu);
    CurveSheetFace *face = MEM_callocN<CurveSheetFace>("TPMS Face");
    face->face_id = sheet_id(cu);
    sheet_delta_root(cu, face->face_id, SROLE_IMPORTED);
    face->nu_index = f;
    face->tolerance = tolerance;
    face->sense = 1;
    BLI_addtail(&cu->sheet_faces, face);
    SheetDeltaParent parent(cu, face->face_id, SREL_GENERATED, SROLE_IMPORTED);
    face->carrier_id = carrier_new(cu, f)->carrier_id;
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("TPMS Outer Loop");
    loop->loop_id = sheet_id(cu);
    loop->face_id = face->face_id;
    loop->kind = CU_SHEET_LOOP_OUTER;
    BLI_addtail(&cu->sheet_loops, loop);
    int ids[4];
    for (int k = 0; k < 4; k++) {
      const int node = corners.varray[f * stride + k];
      if (!vertices.contains(node)) {
        CurveSheetVertex *vertex = MEM_callocN<CurveSheetVertex>("TPMS Vertex");
        vertex->vert_id = sheet_id(cu);
        const float3 p = node_positions.lookup(node);
        copy_v3_v3(vertex->co, p);
        copy_v3db_v3fl(vertex->p, p);
        vertex->tol = tolerance;
        BLI_addtail(&cu->sheet_verts, vertex);
        vertices.add(node, vertex->vert_id);
      }
      ids[k] = vertices.lookup(node);
    }
    for (int side = 0; side < 4; side++) {
      const int a = corners.varray[f * stride + side];
      const int b = corners.varray[f * stride + (side + 1) % 4];
      CurveSheetEdge *edge = MEM_callocN<CurveSheetEdge>("TPMS Coedge");
      edge->edge_id = sheet_id(cu);
      edge->loop_id = loop->loop_id;
      edge->face_id = face->face_id;
      edge->nu_index = f;
      edge->side = short(side);
      edge->flag = CU_SHEET_EDGE_LAMINAR;
      edge->tolerance = tolerance;
      edge->t1 = 1.0f;
      edge->vert_a_id = ids[side];
      edge->vert_b_id = ids[(side + 1) % 4];
      edge->loop_order = side;
      copy_v3_v3(edge->a, node_positions.lookup(a));
      copy_v3_v3(edge->b, node_positions.lookup(b));
      BLI_addtail(&cu->sheet_edges, edge);
      adjacency.lookup_or_add_default(int2(std::min(a, b), std::max(a, b))).append({edge, a, b});
    }
  }
  for (auto item : adjacency.items()) {
    if (!valid) {
      break;
    }
    Vector<TpmsCoedge> &uses = item.value;
    if (uses.size() > 2 || (require_solid && uses.size() != 2) ||
        (uses.size() == 2 && (uses[0].a != uses[1].b || uses[0].b != uses[1].a)))
    {
      *r_error = "Nonmanifold, open solid, or misoriented chart adjacency";
      valid = false;
      break;
    }
    CurveSheetEdge *a = uses[0].edge;
    SheetDeltaParent parent(cu, a->edge_id, SREL_GENERATED);
    Vector<float> parameters;
    if (!tpms_boundary_parameters(
            positions.slice(a->nu_index * stride, stride), a->side, tolerance, parameters))
    {
      *r_error = "Shared edge chord-error budget exceeded; previous body retained";
      valid = false;
      break;
    }
    Vector<float3> points;
    Vector<float2> uv_a, uv_b;
    for (const float t : parameters) {
      const float2 uv = tpms_side_uv(a->side, t);
      float3 p;
      sheet_face_point(nurb_at(cu, a->nu_index), uv.x, uv.y, p);
      points.append(p);
      uv_a.append(uv);
      if (uses.size() == 2) {
        CurveSheetEdge *b = uses[1].edge;
        const float2 other_uv = tpms_side_uv(b->side, 1.0f - t);
        float3 q;
        sheet_face_point(nurb_at(cu, b->nu_index), other_uv.x, other_uv.y, q);
        if (math::distance(p, q) > tolerance) {
          *r_error = "Shared NURBS boundaries exceed the original sewing tolerance";
          valid = false;
          break;
        }
        uv_b.append(other_uv);
      }
    }
    if (!valid) {
      break;
    }
    CurveSheetCurve *curve = curve_new(cu, points);
    curve->vert_a_id = a->vert_a_id;
    curve->vert_b_id = a->vert_b_id;
    curve_set_slot(curve, 0, a, uv_a, false);
    if (uses.size() == 2) {
      CurveSheetEdge *b = uses[1].edge;
      curve_set_slot(curve, 1, b, uv_b, true);
      make_share(cu, ob, a, b);
      sheet_delta_link(cu, b->edge_id, curve->curve_id, SREL_GENERATED);
    }
    curve_measure(cu, curve);
  }
  if (valid) {
    sheet_assign_kind(cu);
    sheet_sync_trims(ob, cu);
    sheet_delta_stage(ob, "tpms.import");
    valid = (!require_solid || cu->sheet_kind == CU_SHEET_KIND_SOLID) &&
            (cu->sheet_flag & (CU_SHEET_OPEN_LOOP | CU_SHEET_MISORIENTED)) == 0 &&
            sheet_validate_forced(ob, "tpms.import");
    if (!valid) {
      *r_error = "Native CurveSheet topology/pcurve/trim validation failed";
    }
  }
  if (!valid) {
    sheet_restore(ob, snapshot);
  }
  BKE_id_free(nullptr, snapshot);
  return valid;
}

namespace sheet_op {

/**
 * `body` becomes the patch network of the control archive on the mesh object `controls`
 * (#tpms_patch_network_build), which is only read. On failure the body is as it was.
 */
Result tpms(Body &body,
                   Object *controls,
                   const float tolerance,
                   const bool require_solid,
                   const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  const char *error = "TPMS import failed";
  r.ok = tpms_patch_network_build(
      host, controls, tolerance, require_solid, ctx.step_id, &error);
  if (!r.ok) {
    r.why = error;
  }
  call.finish(r);
  return r;
}
}  // namespace sheet_op
