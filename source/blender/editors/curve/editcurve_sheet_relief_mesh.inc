/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Relief as a mesh for export (R7 of memo/relief_plan.md). Detail finer than a surface holds
 * within the sheet tolerance, a photograph for one, stays out of the solid: a mesh is made from
 * the body as it is drawn, the triangles of one face are cut finer, and their corners are moved
 * onto the face and up its normal by the height, the same height #ed_sheet_relief_raise reads.
 * The height is zero on the outline and the outline's edges are never cut, so the mesh stays
 * closed where the body was; it goes out through the STL (or any mesh) exporter.
 *
 * Part of editcurve_sheet.cc; included after sheet_relief_ops.inc.
 */

/** The display mesh of `ob`, asking for it once more when it was drawn without face ids. */
static const Mesh *relief_mesh_source(bContext *C, Object *ob)
{
  const Mesh *mesh = sheet_display_mesh(C, ob, nullptr);
  if (mesh != nullptr) {
    return mesh;
  }
  DEG_id_tag_update(static_cast<ID *>(ob->data), ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY);
  CTX_data_ensure_evaluated_depsgraph(C);
  return sheet_display_mesh(C, ob, nullptr);
}

struct ReliefMeshTri {
  int v[3];
  bool region;
};

/** Merges the corners of `positions` closer than `tol`: one index per corner. */
static Vector<int> relief_mesh_weld(const Span<float3> positions, const float tol, Vector<float3> &r_verts)
{
  Map<int3, Vector<int>> cells;
  Vector<int> out(positions.size());
  const float inv = 1.0f / tol;
  for (const int i : positions.index_range()) {
    const float3 &p = positions[i];
    const int3 cell(int(floorf(p.x * inv)), int(floorf(p.y * inv)), int(floorf(p.z * inv)));
    int found = -1;
    for (int dz = -1; dz <= 1 && found < 0; dz++) {
      for (int dy = -1; dy <= 1 && found < 0; dy++) {
        for (int dx = -1; dx <= 1 && found < 0; dx++) {
          const Vector<int> *near = cells.lookup_ptr(cell + int3(dx, dy, dz));
          if (near == nullptr) {
            continue;
          }
          for (const int v : *near) {
            if (math::distance(r_verts[v], p) <= tol) {
              found = v;
              break;
            }
          }
        }
      }
    }
    if (found < 0) {
      found = int(r_verts.append_and_get_index(p));
      cells.lookup_or_add_default(cell).append(found);
    }
    out[i] = found;
  }
  return out;
}

static int2 relief_mesh_edge(const int a, const int b)
{
  return (a < b) ? int2(a, b) : int2(b, a);
}

/**
 * Cut the region triangles until no edge of them is longer than `target`, by halving the longest
 * edge. An edge another triangle was cut at is cut there in this one too, also in a triangle
 * outside the region, so no corner lands on the middle of an edge. A cut edge of the outline
 * gives two edges of it. False when that would make more than `cap` triangles.
 */
static bool relief_mesh_refine(Vector<ReliefMeshTri> &tris,
                               Vector<float3> &verts,
                               Vector<float2> &uvs,
                               Set<int2> &outline,
                               const float target,
                               const int64_t cap)
{
  Map<int2, int> mids;
  const float target_sq = target * target;
  for (bool changed = true; changed;) {
    changed = false;
    for (int64_t i = 0; i < tris.size(); i++) {
      ReliefMeshTri t = tris[i];
      int pick = -1;
      float pick_len = 0.0f;
      for (int k = 0; k < 3; k++) {
        const int2 e = relief_mesh_edge(t.v[k], t.v[(k + 1) % 3]);
        const float len = math::distance_squared(verts[e.x], verts[e.y]);
        if (mids.contains(e) && len >= pick_len) {
          pick = k;
          pick_len = len;
        }
      }
      if (pick < 0 && t.region) {
        for (int k = 0; k < 3; k++) {
          const int2 e = relief_mesh_edge(t.v[k], t.v[(k + 1) % 3]);
          const float len = math::distance_squared(verts[e.x], verts[e.y]);
          if (len > target_sq && len > pick_len) {
            pick = k;
            pick_len = len;
          }
        }
      }
      if (pick < 0) {
        continue;
      }
      const int a = t.v[pick], b = t.v[(pick + 1) % 3], c = t.v[(pick + 2) % 3];
      const int2 cut = relief_mesh_edge(a, b);
      const int m = mids.lookup_or_add_cb(cut, [&]() {
        const int index = int(verts.append_and_get_index((verts[a] + verts[b]) * 0.5f));
        uvs.append((uvs[a] + uvs[b]) * 0.5f);
        if (outline.contains(cut)) {
          outline.add(relief_mesh_edge(a, index));
          outline.add(relief_mesh_edge(index, b));
        }
        return index;
      });
      tris[i] = {{a, m, c}, t.region};
      tris.append({{m, b, c}, t.region});
      changed = true;
      if (tris.size() > cap) {
        return false;
      }
    }
  }
  return true;
}

static wmOperatorStatus sheet_relief_mesh_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr ||
      BLI_listbase_is_empty(&id_cast<Curve *>(ob->data)->sheet_faces))
  {
    BKE_report(op->reports, RPT_ERROR, "Select a sheet body");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  int face_id = RNA_int_get(op->ptr, "face_id");
  if (face_id == 0) {
    face_id = sheet_flow_selected_face(ob);
  }
  CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (nu == nullptr || !is_face_nurb(nu)) {
    BKE_report(op->reports, RPT_ERROR, "Pick one face to put the relief on");
    return OPERATOR_CANCELLED;
  }
  SheetReliefParams params;
  ed_sheet_relief_props_read(op, params);
  const char *why = "The relief mesh failed";
  if (!ed_sheet_relief_params_valid(params, &why)) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  ReliefImage image;
  if (params.source == CU_RELIEF_SOURCE_IMAGE && !image.load(params.image, params.image_base, params.blur, params.invert, &why)) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  /* The height, as the raise reads it. */
  ReliefRaise r;
  const float3 image_x = math::transform_direction(math::invert(ob->object_to_world()),
                                                   float3(params.image_x));
  if (!relief_raise_prepare(cu, face_id, nu, params, &image, image_x, r, &why)) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  const double inradius = r.inradius;

  const Mesh *src = relief_mesh_source(C, ob);
  if (src == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The body has no mesh drawn yet");
    return OPERATOR_CANCELLED;
  }
  const bke::AttributeAccessor attributes = src->attributes();
  const VArraySpan<int> nu_of(*attributes.lookup<int>(".sheet_nu", bke::AttrDomain::Face));
  const VArraySpan<float2> uv_of(*attributes.lookup<float2>(DATA_("UVMap"), bke::AttrDomain::Corner));
  const bool has_grid = attributes.contains(".sheet_grid_uv");
  const VArraySpan<bool> grid = has_grid ? VArraySpan<bool>(*attributes.lookup<bool>(
                                               ".sheet_grid_uv", bke::AttrDomain::Face)) :
                                           VArraySpan<bool>();
  if (nu_of.is_empty() || uv_of.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "The mesh of the body does not say which face is which");
    return OPERATOR_CANCELLED;
  }
  Vector<SheetDisplayRegion> regions;
  sheet_display_regions(cu, regions);
  const Span<float3> positions = src->vert_positions();
  float3 bb_lo(1.0e30f), bb_hi(-1.0e30f);
  for (const float3 &p : positions) {
    bb_lo = math::min(bb_lo, p);
    bb_hi = math::max(bb_hi, p);
  }
  const float size = math::distance(bb_lo, bb_hi);
  Vector<float3> verts;
  const Vector<int> weld = relief_mesh_weld(positions, std::max(1.0e-5f * size, 1.0e-7f), verts);
  Vector<float2> uvs(verts.size(), float2(0.0f));
  const Span<int> corner_verts = src->corner_verts();
  const Span<int3> corner_tris = src->corner_tris();
  const Span<int> tri_faces = src->corner_tri_faces();
  Vector<ReliefMeshTri> tris;
  for (const int i : corner_tris.index_range()) {
    const int3 &tri = corner_tris[i];
    const int f = tri_faces[i];
    ReliefMeshTri t;
    for (int k = 0; k < 3; k++) {
      t.v[k] = weld[corner_verts[tri[k]]];
    }
    if (t.v[0] == t.v[1] || t.v[1] == t.v[2] || t.v[2] == t.v[0]) {
      continue;
    }
    const bool g = !grid.is_empty() && f < grid.size() && grid[f];
    float2 corner_uv[3];
    for (int k = 0; k < 3; k++) {
      corner_uv[k] = sheet_display_uv(uv_of[tri[k]], g);
    }
    const float2 mid = (corner_uv[0] + corner_uv[1] + corner_uv[2]) / 3.0f;
    t.region = f < nu_of.size() && nu_of[f] == face->nu_index &&
               sheet_display_face_at(regions, nu_of[f], mid, false) == face_id;
    if (t.region) {
      for (int k = 0; k < 3; k++) {
        uvs[t.v[k]] = corner_uv[k];
      }
    }
    tris.append(t);
  }
  /* The outline: edges a region triangle shares with another kind of triangle, or with none. */
  Map<int2, int> users;
  Map<int2, int> region_users;
  for (const ReliefMeshTri &t : tris) {
    for (int k = 0; k < 3; k++) {
      const int2 e = relief_mesh_edge(t.v[k], t.v[(k + 1) % 3]);
      users.add_or_modify(e, [](int *n) { *n = 1; }, [](int *n) { (*n)++; });
      if (t.region) {
        region_users.add_or_modify(e, [](int *n) { *n = 1; }, [](int *n) { (*n)++; });
      }
    }
  }
  Set<int2> outline;
  int region_tris = 0;
  for (const ReliefMeshTri &t : tris) {
    if (!t.region) {
      continue;
    }
    region_tris++;
    for (int k = 0; k < 3; k++) {
      const int2 e = relief_mesh_edge(t.v[k], t.v[(k + 1) % 3]);
      if (users.lookup(e) != 2 || region_users.lookup(e) != 2) {
        outline.add(e);
      }
    }
  }
  if (region_tris == 0) {
    BKE_report(op->reports, RPT_ERROR, "The face has no triangles in the mesh of the body");
    return OPERATOR_CANCELLED;
  }
  float detail = RNA_float_get(op->ptr, "detail");
  if (!(detail > 0.0f)) {
    detail = float(std::max(r.frame_hi.x - r.frame_lo.x, r.frame_hi.y - r.frame_lo.y));
    if (!(detail > 0.0f)) {
      detail = float(2.0 * inradius);
    }
    detail /= 200.0f;
  }
  const int64_t cap = 4000000;
  if (std::getenv("SHEET_RELIEF_WHY") != nullptr) {
    fprintf(stderr,
            "SHEET_RELIEF_WHY mesh tris=%d region=%d outline=%d verts=%d detail=%.4g\n",
            int(tris.size()),
            region_tris,
            int(outline.size()),
            int(verts.size()),
            double(detail));
  }
  if (!relief_mesh_refine(tris, verts, uvs, outline, detail, cap)) {
    BKE_report(op->reports, RPT_ERROR, "That detail makes too many triangles: make Detail larger");
    return OPERATOR_CANCELLED;
  }
  /* Every corner of the region off its outline goes onto the face and up its normal. */
  Vector<bool> on_outline(verts.size(), false);
  Vector<bool> in_region(verts.size(), false);
  for (const int2 &e : outline) {
    on_outline[e.x] = on_outline[e.y] = true;
  }
  for (const ReliefMeshTri &t : tris) {
    for (int k = 0; k < 3; k++) {
      if (t.region) {
        in_region[t.v[k]] = true;
      }
      else {
        on_outline[t.v[k]] = true;
      }
    }
  }
  double peak = 0.0;
  int moved = 0;
  for (const int v : verts.index_range()) {
    if (!in_region[v] || on_outline[v]) {
      continue;
    }
    double h = 0.0;
    verts[v] = float3(r.raised(r.unwrap(double2(uvs[v])), &h));
    peak = std::max(peak, fabs(h));
    moved++;
  }
  Mesh *result = BKE_mesh_new_nomain(int(verts.size()), 0, int(tris.size()), int(tris.size()) * 3);
  result->vert_positions_for_write().copy_from(verts);
  MutableSpan<int> offsets = result->face_offsets_for_write();
  MutableSpan<int> corners = result->corner_verts_for_write();
  for (const int i : tris.index_range()) {
    offsets[i] = i * 3;
    for (int k = 0; k < 3; k++) {
      corners[i * 3 + k] = tris[i].v[k];
    }
  }
  offsets.last() = int(tris.size()) * 3;
  bke::mesh_calc_edges(*result, false, false);

  char name[MAX_ID_NAME];
  SNPRINTF(name, "%s Relief Mesh", ob->id.name + 2);
  Mesh *me = BKE_mesh_add(bmain, name);
  Object *mesh_ob = BKE_object_add_only_object(bmain, OB_MESH, name);
  mesh_ob->data = &me->id;
  BKE_mesh_nomain_to_mesh(result, me, mesh_ob);
  BKE_object_apply_mat4(mesh_ob, ob->object_to_world().ptr(), false, false);
  BKE_collection_object_add_from(bmain, scene, ob, mesh_ob);
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  BKE_view_layer_base_deselect_all(*bmain, scene, view_layer);
  if (Base *base = BKE_view_layer_base_find(view_layer, mesh_ob)) {
    BKE_view_layer_base_select_and_set_active(view_layer, base);
  }
  DEG_relations_tag_update(bmain);
  DEG_id_tag_update(&mesh_ob->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Relief mesh: %d triangles, %d corners raised up to %.4g",
              int(tris.size()),
              moved,
              peak);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_relief_mesh_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  Object *ob = CTX_data_active_object(C);
  ARegion *region = CTX_wm_region(C);
  if (ob != nullptr && ob->type == OB_SURF && region != nullptr && CTX_wm_view3d(C) != nullptr &&
      !RNA_struct_property_is_set(op->ptr, "face_id") && sheet_flow_selected_face(ob) == 0)
  {
    float orig[3], dir[3];
    const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
    ED_view3d_win_to_ray(region, mval, orig, dir);
    SheetFaceHit hit;
    if (ed_sheet_ray_face(ob, orig, dir, &hit)) {
      RNA_int_set(op->ptr, "face_id", hit.face_id);
    }
  }
  return sheet_relief_mesh_exec(C, op);
}

void SURFACE_OT_sheet_relief_mesh(wmOperatorType *ot)
{
  ot->name = "Relief Mesh for Export";
  ot->idname = "SURFACE_OT_sheet_relief_mesh";
  ot->description =
      "A mesh of the active body with one face cut fine and raised by a height that is zero on "
      "its outline, for detail no surface holds (a photograph); the body stays as it is. Export "
      "the mesh (STL)";
  ot->exec = sheet_relief_mesh_exec;
  ot->invoke = sheet_relief_mesh_invoke;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_int(ot->srna,
                                  "face_id",
                                  0,
                                  0,
                                  INT_MAX,
                                  "Face",
                                  "Face to raise; 0 takes the selected face, or the one under the "
                                  "mouse",
                                  0,
                                  INT_MAX);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  ed_sheet_relief_props_define(ot, CU_RELIEF_FADE, false);
  RNA_def_float_distance(ot->srna,
                         "detail",
                         0.0f,
                         0.0f,
                         1.0e4f,
                         "Detail",
                         "Longest edge of a triangle on the face; zero is a two-hundredth of its "
                         "size",
                         0.0f,
                         1.0f);
}
