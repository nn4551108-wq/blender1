/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Shared surface tessellation. Face IDs are assigned only after all loops constrain the CDT. */
struct SheetTessLoop {
  int face_id;
  bool hole;
  Vector<double2> uv;
};

static bool sheet_tess_contains(const Span<double2> loop, const double2 p)
{
  bool inside = false;
  for (int i = 0, j = loop.size() - 1; i < loop.size(); j = i++) {
    const double2 a = loop[i], b = loop[j];
    if ((a.y > p.y) != (b.y > p.y) && p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x) {
      inside = !inside;
    }
  }
  return inside;
}

static double2 sheet_tess_side(const int side, const double t)
{
  switch (side) {
    case CU_SHEET_SIDE_U1:
      return {1.0, t};
    case CU_SHEET_SIDE_V1:
      return {1.0 - t, 1.0};
    case CU_SHEET_SIDE_U0:
      return {0.0, 1.0 - t};
    default:
      return {t, 0.0};
  }
}

/** Return false for charts whose boundary cannot yet be represented as closed UV polygons. */
static bool sheet_tessellate(const Curve &cu,
                             const Nurb &nu,
                             const int nu_index,
                             const int resolu,
                             const int resolv,
                             ListBaseT<DispList> *r_dispbase)
{
  const bool periodic = ((nu.flagu | nu.flagv) & CU_NURB_CYCLIC) != 0;
  const int grid_u = std::max(1,
                              (nu.flagu & CU_NURB_CYCLIC) ? nu.pntsu : nu.pntsu - nu.orderu + 1) *
                     std::max(1, resolu);
  const int grid_v = std::max(1,
                              (nu.flagv & CU_NURB_CYCLIC) ? nu.pntsv : nu.pntsv - nu.orderv + 1) *
                     std::max(1, resolv);
  Vector<const CurveSheetFace *> faces;
  for (const CurveSheetFace &face : cu.sheet_faces) {
    if (face.nu_index == nu_index) {
      faces.append(&face);
    }
  }
  if (faces.is_empty()) {
    return false;
  }
  Vector<SheetTessLoop> loops;
  Vector<double2> vertices;
  Vector<float3> boundary_positions;
  Vector<int2> constraints;
  if (periodic) {
    for (const CurveSheetFace *face : faces) {
      const auto chart = bke::sheet::face_chart(cu, face->face_id);
      if (chart.is_empty()) {
        return false;
      }
      for (const bke::sheet::FaceChartLoop &boundary : chart) {
        SheetTessLoop loop{face->face_id, boundary.hole, {}};
        const int first = vertices.size();
        for (const int i : boundary.uv.index_range()) {
          const double2 a(boundary.uv[i]);
          const double2 b(boundary.uv[(i + 1) % boundary.uv.size()]);
          /* A chart cut can span a complete circle in 3D. Its endpoints alone would
           * constrain a long chord, even with a dense grid inside the face. */
          const double2 span = math::abs(b - a) * double2(grid_u, grid_v);
          const int steps = std::max(1, int(std::ceil(std::max(span.x, span.y))));
          for (int j = 0; j < steps; j++) {
            loop.uv.append(math::interpolate(a, b, double(j) / steps));
          }
        }
        for (const int i : loop.uv.index_range()) {
          constraints.append({first + i, first + (i + 1) % int(loop.uv.size())});
        }
        vertices.extend(loop.uv);
        loops.append(std::move(loop));
      }
    }
  }
  else {
    for (const CurveSheetLoop &loop : cu.sheet_loops) {
      if (!std::any_of(faces.begin(),
                       faces.end(),
                       [&](const CurveSheetFace *f) { return f->face_id == loop.face_id; }))
      {
        continue;
      }
      Vector<const CurveSheetEdge *> edges;
      for (const CurveSheetEdge &edge : cu.sheet_edges) {
        if (edge.loop_id == loop.loop_id) {
          edges.append(&edge);
        }
      }
      std::stable_sort(edges.begin(), edges.end(), [](const auto *a, const auto *b) {
        return a->loop_order < b->loop_order;
      });
      SheetTessLoop polygon{loop.face_id, loop.kind == CU_SHEET_LOOP_HOLE, {}};
      Vector<float3> positions;
      for (const CurveSheetEdge *edge : edges) {
        const CurveSheetCurve *curve = nullptr;
        for (const CurveSheetCurve &item : cu.sheet_curves) {
          if (item.curve_id == edge->curve_id) {
            curve = &item;
            break;
          }
        }
        const float *uv = curve == nullptr                 ? nullptr :
                          curve->coedge_a == edge->edge_id ? curve->uv_a :
                          curve->coedge_b == edge->edge_id ? curve->uv_b :
                                                             nullptr;
        const int count = uv != nullptr && curve->co_num >= 2 ? curve->co_num : 2;
        if (uv == nullptr && edge->side < 0) {
          return false;
        }
        Vector<double2> part;
        Vector<float3> part_co;
        for (int k = 0; k < count; k++) {
          const int index = edge->reversed ? count - 1 - k : k;
          const double t0 = edge->t0 == edge->t1 ? 0.0 : edge->t0;
          const double t1 = edge->t0 == edge->t1 ? 1.0 : edge->t1;
          /* Parameter-side spans already run in the coedge direction. */
          part.append(uv ? double2(uv[index * 2], uv[index * 2 + 1]) :
                           sheet_tess_side(edge->side, t0 + (t1 - t0) * k / (count - 1)));
          part_co.append(uv && curve->co ? float3(&curve->co[index * 3]) : float3(0.0f));
        }
        if (!polygon.uv.is_empty() &&
            math::distance_squared(polygon.uv.last(), part.first()) > 1e-8)
        {
          return false;
        }
        for (const int k : part.index_range()) {
          if (polygon.uv.is_empty() || math::distance_squared(polygon.uv.last(), part[k]) > 1e-16)
          {
            polygon.uv.append(part[k]);
            positions.append(part_co[k]);
          }
        }
      }
      if (polygon.uv.size() < 4 ||
          math::distance_squared(polygon.uv.first(), polygon.uv.last()) > 1e-8)
      {
        return false;
      }
      polygon.uv.remove_last();
      positions.remove_last();
      double area = 0.0;
      const int first = vertices.size();
      for (const int i : polygon.uv.index_range()) {
        const int j = (i + 1) % polygon.uv.size();
        area += polygon.uv[i].x * polygon.uv[j].y - polygon.uv[j].x * polygon.uv[i].y;
        constraints.append({first + i, first + j});
      }
      if (std::abs(area) < 1e-12) {
        return false;
      }
      vertices.extend(polygon.uv);
      boundary_positions.extend(positions);
      loops.append(std::move(polygon));
    }
  }
  for (const CurveSheetFace *face : faces) {
    if (!std::any_of(loops.begin(),
                     loops.end(),
                     [&](const SheetTessLoop &loop) {
                       return loop.face_id == face->face_id && !loop.hole;
                     }))
    {
      return false;
    }
  }

  /* User trims intersect the topology domain. Generated trims describe its union and must
   * not subtract an inner face that is still present. Their topology loops are above. */
  Vector<double2> trim_vertices;
  Vector<int3> trim_triangles;
  bool has_user_trim = false;
  for (const NurbTrim &trim : nu.trims) {
    has_user_trim |= (trim.flag & CU_TRIM_FROM_SHEET) == 0;
  }
  if (has_user_trim) {
    Nurb *trimmed = BKE_nurb_duplicate(&nu);
    for (NurbTrim &trim : listbase_typed<NurbTrim>(trimmed->trims).items_mutable()) {
      if (trim.flag & CU_TRIM_FROM_SHEET) {
        BLI_remlink(&trimmed->trims, &trim);
        BKE_nurbTrim_free(&trim);
      }
      else {
        trim.parent_nurb = trimmed;
      }
    }
    BKE_nurb_compute_trimmed_UV_mesh(trimmed);
    Map<int2, int> edge_count;
    const int first = vertices.size();
    for (int i = 0; i < trimmed->UV_verts_count; i++) {
      trim_vertices.append({trimmed->UV_verts[i * 2], trimmed->UV_verts[i * 2 + 1]});
    }
    for (int i = 0; i < trimmed->UV_tri_count; i++) {
      const int3 tri(&trimmed->UV_idxs[i * 3]);
      trim_triangles.append(tri);
      for (int j = 0; j < 3; j++) {
        const int a = tri[j], b = tri[(j + 1) % 3];
        edge_count.lookup_or_add({std::min(a, b), std::max(a, b)}, 0)++;
      }
    }
    vertices.extend(trim_vertices);
    for (const auto &item : edge_count.items()) {
      if (item.value == 1) {
        constraints.append(item.key + int2(first));
      }
    }
    BKE_nurb_free(trimmed);
  }
  const int grid_first = vertices.size();
  for (int j = 0; j <= grid_v; j++) {
    for (int i = 0; i <= grid_u; i++) {
      const int index = grid_first + j * (grid_u + 1) + i;
      vertices.append({double(i) / grid_u, double(j) / grid_v});
      /* Preserve the carrier's sampling cells. A new trim must only retriangulate
       * intersected cells, otherwise a small feature changes the approximation
       * of the untouched curved surface and can outweigh its own volume. */
      if (i < grid_u) {
        constraints.append({index, index + 1});
      }
      if (j < grid_v) {
        constraints.append({index, index + grid_u + 1});
      }
    }
  }
  meshintersect::CDT_input<double> input;
  input.vert = vertices;
  input.edge = constraints;
  input.epsilon = 1e-9;
  input.needed_ids = CDT_ORIG_VERTS;
  const meshintersect::CDT_result<double> result = meshintersect::delaunay_2d_calc(input,
                                                                                   CDT_FULL);
  Vector<Vector<int3>> face_triangles(faces.size());
  for (const Vector<int> &tri : result.face) {
    if (tri.size() != 3) {
      continue;
    }
    const double2 center = (result.vert[tri[0]] + result.vert[tri[1]] + result.vert[tri[2]]) / 3.0;
    if (has_user_trim &&
        !std::any_of(trim_triangles.begin(),
                     trim_triangles.end(),
                     [&](int3 t) {
                       const double2 polygon[3] = {
                           trim_vertices[t.x], trim_vertices[t.y], trim_vertices[t.z]};
                       return sheet_tess_contains(Span<double2>(polygon, 3), center);
                     }))
    {
      continue;
    }
    for (const int f : faces.index_range()) {
      bool outer = false, hole = false;
      for (const SheetTessLoop &loop : loops) {
        if (loop.face_id == faces[f]->face_id && sheet_tess_contains(loop.uv, center)) {
          (loop.hole ? hole : outer) = true;
        }
      }
      if (outer && !hole) {
        face_triangles[f].append({tri[0], tri[1], tri[2]});
        break;
      }
    }
  }
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(const_cast<Nurb *>(&nu), &umin, &umax, &vmin, &vmax);
  Array<float3> coordinates(result.vert.size()), normals(result.vert.size());
  for (const int i : result.vert.index_range()) {
    double2 uv = result.vert[i];
    if ((nu.flagu & CU_NURB_CYCLIC) && uv.x >= 1.0 - 1e-6) {
      uv.x = 0.0;
    }
    if ((nu.flagv & CU_NURB_CYCLIC) && uv.y >= 1.0 - 1e-6) {
      uv.y = 0.0;
    }
    BPoint out[3];
    BKE_nurbs_surf_eval(umin + uv.x * (umax - umin),
                        vmin + uv.y * (vmax - vmin),
                        nu.pntsu,
                        nu.orderu,
                        nu.knotsu,
                        nu.pntsv,
                        nu.orderv,
                        nu.knotsv,
                        nu.bp,
                        1,
                        out,
                        nullptr,
                        (nu.flagu & CU_NURB_CYCLIC) != 0,
                        (nu.flagv & CU_NURB_CYCLIC) != 0);
    coordinates[i] = float3(out[0].vec);
    normals[i] = math::normalize(math::cross(float3(out[1].vec), float3(out[2].vec)));
    for (const uint32_t source : result.vert_orig[i]) {
      if (source < boundary_positions.size() &&
          math::distance_squared(boundary_positions[source], coordinates[i]) < 1e-10f)
      {
        coordinates[i] = boundary_positions[source];
        break;
      }
    }
  }
  for (const int f : faces.index_range()) {
    if (face_triangles[f].is_empty()) {
      continue;
    }
    DispList *dl = MEM_new_zeroed<DispList>(__func__);
    dl->type = DL_INDEX3;
    dl->col = nu.mat_nr;
    dl->charidx = nu.charidx;
    dl->rt = (nu.flag & ~CU_NURB_FACE_REVERSED) |
             (faces[f]->sense < 0 ? CU_NURB_FACE_REVERSED : 0);
    dl->flag = DL_SHEET_NU;
    dl->sheet_nu = nu_index;
    dl->sheet_face = faces[f]->face_id;
    /* Keep only referenced samples: splitting faces must not multiply the whole carrier grid. */
    Map<int, int> remap;
    Vector<int> sources;
    Vector<int3> triangles;
    for (const int3 tri : face_triangles[f]) {
      int3 mapped;
      for (int k = 0; k < 3; k++) {
        mapped[k] = remap.lookup_or_add_cb(tri[k], [&]() {
          sources.append(tri[k]);
          return int(sources.size() - 1);
        });
      }
      triangles.append(mapped);
    }
    dl->nr = sources.size();
    dl->parts = triangles.size();
    dl->totindex = dl->parts * 3;
    dl->verts = MEM_new_array_uninitialized<float>(dl->nr * 3, __func__);
    dl->nors = MEM_new_array_uninitialized<float>(dl->nr * 3, __func__);
    dl->uv_coords = MEM_new_array_uninitialized<float>(dl->nr * 2, __func__);
    dl->index = MEM_new_array_uninitialized<int>(dl->totindex, __func__);
    for (const int i : sources.index_range()) {
      const int source = sources[i];
      copy_v3_v3(&dl->verts[i * 3], coordinates[source]);
      copy_v3_v3(&dl->nors[i * 3], normals[source]);
      dl->uv_coords[i * 2] = result.vert[source].x;
      dl->uv_coords[i * 2 + 1] = result.vert[source].y;
    }
    memcpy(dl->index, triangles.data(), sizeof(int3) * triangles.size());
    BLI_addtail(r_dispbase, dl);
  }
  return true;
}
