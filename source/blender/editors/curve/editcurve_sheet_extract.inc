/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Copying vertices, edges and faces out of a sheet,
 * Project and Unjoin do: an edge becomes a curve that keeps the exact kind of its 3D curve (line,
 * circular arc, a piece of a face's NURBS side), a face becomes a new sheet, a vertex a point.
 * The copies are not linked to the sheet. Also the selection modes and the drawing of selected
 * faces and vertices, which these commands start from.
 *
 * Included at the end of editcurve_sheet.cc, so it sees every sheet helper.
 */

/* -------------------------------------------------------------------- */
/** \name Selection modes and drawing
 * \{ */

/** Keep the shared-edge and fallback coedge ID namespaces distinct. */
static uint64_t sheet_physical_edge_key(const CurveSheetEdge &edge)
{
  if (edge.shared_edge_id != 0) {
    return (uint64_t(edge.shared_edge_id) << 1) | 1;
  }
  const int edge_id = edge.partner_edge_id != 0 ? std::min(edge.edge_id, edge.partner_edge_id) :
                                                  edge.edge_id;
  return uint64_t(edge_id) << 1;
}

static int sheet_selected_count(const Curve *cu, const int mode)
{
  int n = 0;
  if (mode == CU_SHEET_SEL_VERT) {
    for (const CurveSheetVertex &vert : cu->sheet_verts) {
      n += (vert.flag & CU_SHEET_VERT_SELECT) != 0;
    }
  }
  else if (mode == CU_SHEET_SEL_EDGE) {
    n = ed_sheet_selected_physical_edge_count(cu, nullptr);
  }
  else if (ELEM(mode, CU_SHEET_SEL_FACE, CU_SHEET_SEL_BODY)) {
    for (const CurveSheetFace &face : cu->sheet_faces) {
      n += (face.flag & CU_SHEET_FACE_SELECT) != 0;
    }
  }
  return n;
}

int ed_sheet_selected_physical_edge_count(const Curve *cu, int *r_edge_id)
{
  if (r_edge_id != nullptr) {
    *r_edge_id = 0;
  }
  Set<uint64_t> selected_edge_ids;
  int count = 0;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if ((edge.flag & CU_SHEET_EDGE_SELECT) == 0) {
      continue;
    }
    if (selected_edge_ids.add(sheet_physical_edge_key(edge))) {
      if (count == 0 && r_edge_id != nullptr) {
        *r_edge_id = edge.edge_id;
      }
      count++;
    }
  }
  return count;
}

static bool sheet_any_selected(const Curve *cu, const int mode)
{
  return sheet_selected_count(cu, mode) > 0;
}

/**
 * Triangles covering `face` in the object's space: the carrier on a grid, the cells whose middle
 * lies in the face. The grid is fine enough that the stair-step on the boundary is under a
 * pixel at normal zoom, and the exact boundary is drawn over it.
 */
static void sheet_face_tris(Curve *cu, const CurveSheetFace &face, Vector<float3> &r_tris)
{
  Nurb *nu = nurb_at(cu, face.nu_index);
  if (!is_face_nurb(nu)) {
    return;
  }
  NurbRegion region;
  region_add_face(cu, region, face.face_id);
  const bool bilinear = nu->pntsu == 2 && nu->pntsv == 2 && region.whole;
  /* 64 across a whole face left visible steps on a trimmed boundary; four times that is a
   * quarter of a cell per step at a comfortable zoom, and still cheap to rebuild. */
  const int base = bilinear ? 1 : std::clamp(6 * std::max(nu->pntsu, nu->pntsv), 24, 64);
  const int n = bilinear ? 1 : base * 4;
  Array<float3> grid((n + 1) * (n + 1));
  for (int j = 0; j <= n; j++) {
    for (int i = 0; i <= n; i++) {
      sheet_face_point(nu, float(i) / float(n), float(j) / float(n), grid[j * (n + 1) + i]);
    }
  }
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const float2 mid((float(i) + 0.5f) / float(n), (float(j) + 0.5f) / float(n));
      if (!bilinear && !region_contains(region, mid)) {
        continue;
      }
      const int i00 = j * (n + 1) + i, i10 = i00 + 1, i01 = i00 + n + 1, i11 = i01 + 1;
      r_tris.extend({grid[i00], grid[i10], grid[i11], grid[i00], grid[i11], grid[i01]});
    }
  }
}

static void *sheet_selection_draw_handle = nullptr;

struct SheetDisplayRegion {
  int face_id = 0;
  int nu_index = -1;
  bool selected = false;
  NurbRegion region;
};

static void sheet_display_regions(Curve *cu, Vector<SheetDisplayRegion> &r_regions)
{
  r_regions.clear();
  for (const CurveSheetFace &face : cu->sheet_faces) {
    SheetDisplayRegion item;
    item.face_id = face.face_id;
    item.nu_index = face.nu_index;
    item.selected = (face.flag & CU_SHEET_FACE_SELECT) != 0;
    region_add_face(cu, item.region, face.face_id);
    r_regions.append(std::move(item));
  }
}

/** Grid displists store V in UV.x. Trim meshes already store parameter (u, v). */
static float2 sheet_display_uv(const float2 &stored, const bool grid)
{
  return grid ? float2(stored.y, stored.x) : stored;
}

static int sheet_display_face_at(const Vector<SheetDisplayRegion> &regions,
                                 const int nu_index,
                                 const float2 &uv,
                                 const bool selected_only)
{
  for (const SheetDisplayRegion &region : regions) {
    if (region.nu_index != nu_index || (selected_only && !region.selected)) {
      continue;
    }
    if (region_contains(region.region, uv)) {
      return region.face_id;
    }
  }
  return 0;
}

/** One geometry update so the evaluated mesh gains #.sheet_nu. Selection itself does not. */
static void sheet_display_request_ids(const bContext *C, Object *ob)
{
  Curve *cu = (ob != nullptr && ob->data != nullptr) ? id_cast<Curve *>(ob->data) : nullptr;
  if (cu == nullptr || BLI_listbase_is_empty(&cu->sheet_faces)) {
    return;
  }
  static Set<unsigned int> requested;
  const unsigned int uid = cu->id.session_uid;
  if (uid == 0 || requested.contains(uid)) {
    return;
  }
  requested.add(uid);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY);
  if (C != nullptr) {
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
  }
}

static const Mesh *sheet_display_mesh(const bContext *C, Object *ob, const Object **r_eval)
{
  if (r_eval != nullptr) {
    *r_eval = nullptr;
  }
  Depsgraph *depsgraph = CTX_data_depsgraph_pointer(C);
  if (depsgraph == nullptr || ob == nullptr) {
    return nullptr;
  }
  const Object *eval = DEG_get_evaluated(depsgraph, ob);
  if (eval == nullptr) {
    return nullptr;
  }
  const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf_unchecked(eval);
  if (mesh == nullptr || mesh->faces_num == 0 || !mesh->attributes().contains(".sheet_nu")) {
    sheet_display_request_ids(C, ob);
    return nullptr;
  }
  if (r_eval != nullptr) {
    *r_eval = eval;
  }
  return mesh;
}

static bool sheet_display_ray_face(
    const bContext *C, Object *ob, const float orig[3], const float dir[3], int *r_face_id)
{
  const Object *eval = nullptr;
  const Mesh *mesh = sheet_display_mesh(C, ob, &eval);
  if (mesh == nullptr || eval == nullptr || r_face_id == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const bke::AttributeAccessor attributes = mesh->attributes();
  const VArraySpan<int> source_faces(
      *attributes.lookup<int>(".sheet_face", bke::AttrDomain::Face));
  const VArraySpan<int> nu(*attributes.lookup<int>(".sheet_nu", bke::AttrDomain::Face));
  const VArraySpan<float2> uv(*attributes.lookup<float2>(DATA_("UVMap"), bke::AttrDomain::Corner));
  const bool has_grid = attributes.contains(".sheet_grid_uv");
  const VArraySpan<bool> grid = has_grid ? VArraySpan<bool>(*attributes.lookup<bool>(
                                               ".sheet_grid_uv", bke::AttrDomain::Face)) :
                                           VArraySpan<bool>();
  if (nu.is_empty() || uv.is_empty() || nu.size() != mesh->faces_num) {
    return false;
  }
  Vector<SheetDisplayRegion> regions;
  sheet_display_regions(cu, regions);
  const float4x4 to_local = math::invert(eval->object_to_world());
  const float3 lo = math::transform_point(to_local, float3(orig));
  const float3 ld = math::transform_direction(to_local, float3(dir));
  const Span<float3> positions = mesh->vert_positions();
  const Span<int> corner_verts = mesh->corner_verts();
  const Span<int3> tris = mesh->corner_tris();
  const Span<int> tri_faces = mesh->corner_tri_faces();
  bke::BVHTreeFromMesh tree = mesh->bvh_corner_tris();
  BVHTreeRayHit hit{};
  hit.index = -1;
  hit.dist = FLT_MAX;
  const float3 local_direction = math::normalize(ld);
  if (tree.tree == nullptr ||
      BLI_bvhtree_ray_cast(
          tree.tree, lo, local_direction, 0.0f, &hit, tree.raycast_callback, &tree) == -1)
  {
    return false;
  }
  const int face = tri_faces[hit.index];
  const int3 tri = tris[hit.index];
  int best_face = source_faces.is_empty() ? 0 : source_faces[face];
  if (best_face != 0 && face_by_id(cu, best_face) == nullptr) {
    return false;
  }
  if (best_face == 0 && face < nu.size() && nu[face] >= 0) {
    float t, nd, wb, wc;
    if (!ray_triangle_uv(lo,
                         local_direction,
                         positions[corner_verts[tri[0]]],
                         positions[corner_verts[tri[1]]],
                         positions[corner_verts[tri[2]]],
                         &t,
                         &nd,
                         &wb,
                         &wc))
    {
      return false;
    }
    const bool grid_uv = !grid.is_empty() && grid[face];
    const float2 hit_uv = sheet_display_uv(uv[tri[0]], grid_uv) * (1.0f - wb - wc) +
                          sheet_display_uv(uv[tri[1]], grid_uv) * wb +
                          sheet_display_uv(uv[tri[2]], grid_uv) * wc;
    best_face = sheet_display_face_at(regions, nu[face], hit_uv, false);
  }
  if (best_face == 0) {
    return false;
  }
  *r_face_id = best_face;
  return true;
}

static void sheet_display_selected_tris(Curve *cu, const Mesh *mesh, Vector<float3> &r_tris)
{
  const VArraySpan<int> source_faces(
      *mesh->attributes().lookup<int>(".sheet_face", bke::AttrDomain::Face));
  if (source_faces.is_empty()) {
    return;
  }
  Set<int> selected;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.flag & CU_SHEET_FACE_SELECT) {
      selected.add(face.face_id);
    }
  }
  const Span<float3> positions = mesh->vert_positions();
  const Span<int> corner_verts = mesh->corner_verts();
  const Span<int3> tris = mesh->corner_tris();
  const Span<int> tri_faces = mesh->corner_tri_faces();
  for (const int i : tris.index_range()) {
    if (selected.contains(source_faces[tri_faces[i]])) {
      const int3 tri = tris[i];
      r_tris.extend({positions[corner_verts[tri[0]]],
                     positions[corner_verts[tri[1]]],
                     positions[corner_verts[tri[2]]]});
    }
  }
}

/**
 * Selected faces of visible sheets as a light fill, their selected vertices as dots; in vertex
 * mode every vertex of the active sheet shows, so there is something to click.
 *
 * The fill is the viewport's own triangles, pushed a step toward the camera. A second grid on
 * the same surface crosses it. The boundary is the face outline, pushed a step further.
 */
static void sheet_selection_draw(const bContext *C, ARegion *region, void * /*arg*/)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  const View3D *v3d = CTX_wm_view3d(C);
  if (bmain == nullptr || scene == nullptr || view_layer == nullptr || v3d == nullptr ||
      (v3d->flag2 & V3D_HIDE_OVERLAYS) || CTX_data_edit_object(C))
  {
    return;
  }
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  const Object *active = BKE_view_layer_active_object_get(view_layer);
  float face_color[4], edge_color[4], vert_color[4], plain_color[4];
  ui::theme::get_color_4fv(TH_FACE_SELECT, face_color);
  ui::theme::get_color_4fv(TH_EDGE_SELECT, edge_color);
  ui::theme::get_color_4fv(TH_VERTEX_SELECT, vert_color);
  ui::theme::get_color_4fv(TH_VERTEX, plain_color);
  face_color[3] = 0.28f;
  edge_color[3] = 0.95f;
  const RegionView3D *rv3d = (region != nullptr) ?
                                 static_cast<RegionView3D *>(region->regiondata) :
                                 nullptr;
  const float viewdist = (rv3d != nullptr && rv3d->dist > 1.0e-4f) ? rv3d->dist : 1.0f;
  GPU_blend(GPU_BLEND_ALPHA);
  /* In front of the sheet, not through it. The offset is what keeps the fill off the surface. */
  GPU_depth_test(sheet_xray(C) ? GPU_DEPTH_NONE : GPU_DEPTH_LESS);
  GPU_depth_mask(false);
  sheet_readonly_draw(C, region);
  for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
    Object *ob = base.object;
    if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr ||
        !BKE_base_is_visible(v3d, &base))
    {
      continue;
    }
    if (!sheet_owner_writable(ob)) {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    const int mode = sheet_selection_mode(C);
    if (!ED_curve_sheet_selection_owner_matches(*scene, *view_layer, *ob)) {
      continue;
    }
    const bool show_verts = ob == active && mode == CU_SHEET_SEL_VERT;
    if (!show_verts && !sheet_any_selected(cu, mode)) {
      continue;
    }
    const Object *eval = nullptr;
    Vector<float3> tris;
    if (ELEM(mode, CU_SHEET_SEL_FACE, CU_SHEET_SEL_BODY)) {
      const Mesh *mesh = sheet_display_mesh(C, ob, &eval);
      if (mesh != nullptr) {
        sheet_display_selected_tris(cu, mesh, tris);
      }
    }
    if (!tris.is_empty() && eval != nullptr) {
      GPU_matrix_push();
      GPU_matrix_mul(eval->object_to_world().ptr());
      GPU_polygon_offset(viewdist, 1.0f);
      GPUVertFormat *format = immVertexFormat();
      const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
      immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
      immUniformColor4fv(face_color);
      immBegin(GPU_PRIM_TRIS, uint(tris.size()));
      for (const float3 &p : tris) {
        immVertex3fv(pos, p);
      }
      immEnd();
      immUnbindProgram();
      GPU_polygon_offset(viewdist, 0.0f);
      GPU_matrix_pop();
    }
    /* Each physical edge is drawn once in object space, using the shared coedge samples. */
    if (ELEM(mode, CU_SHEET_SEL_FACE, CU_SHEET_SEL_BODY)) {
      Vector<Vector<float3>> lines;
      Set<uint64_t> drawn;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        const CurveSheetFace *face = face_by_id(cu, edge.face_id);
        if (face && (face->flag & CU_SHEET_FACE_SELECT) &&
            drawn.add(sheet_physical_edge_key(edge)))
        {
          Vector<float3> points;
          if (coedge_points(cu, &edge, points) && points.size() >= 2) {
            lines.append(std::move(points));
          }
        }
      }
      if (!lines.is_empty()) {
        GPU_matrix_push();
        GPU_matrix_mul(ob->object_to_world().ptr());
        GPU_polygon_offset(viewdist, 2.0f);
        GPU_line_width(2.0f);
        GPUVertFormat *format = immVertexFormat();
        const uint pos = GPU_vertformat_attr_add(
            format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
        immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
        immUniform4fv("color", edge_color);
        for (const Vector<float3> &points : lines) {
          immBegin(GPU_PRIM_LINE_STRIP, uint(points.size()));
          for (const float3 &p : points) {
            immVertex3fv(pos, p);
          }
          immEnd();
        }
        immUnbindProgram();
        GPU_line_width(1.0f);
        GPU_polygon_offset(viewdist, 0.0f);
        GPU_matrix_pop();
      }
    }
    /* Selected edges have no face fill. Draw their samples in object space on top of
     * the view matrix, the same way the vertex dots are placed. */
    if (mode == CU_SHEET_SEL_EDGE) {
      Vector<Vector<float3>> edge_lines;
      Set<uint64_t> drawn_edge_ids;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if ((edge.flag & CU_SHEET_EDGE_SELECT) == 0) {
          continue;
        }
        if (!drawn_edge_ids.add(sheet_physical_edge_key(edge))) {
          continue;
        }
        Vector<float3> pts;
        if (!coedge_points(cu, &edge, pts) || pts.size() < 2) {
          pts = {float3(edge.a), float3(edge.b)};
        }
        edge_lines.append(std::move(pts));
      }
      if (!edge_lines.is_empty()) {
        GPU_polygon_offset(viewdist, 2.0f);
        GPU_line_width(2.5f);
        GPU_matrix_push();
        GPU_matrix_mul(ob->object_to_world().ptr());
        GPUVertFormat *format = immVertexFormat();
        const uint pos = GPU_vertformat_attr_add(
            format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
        immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
        immUniform4fv("color", edge_color);
        for (const Vector<float3> &pts : edge_lines) {
          immBegin(GPU_PRIM_LINE_STRIP, uint(pts.size()));
          for (const float3 &p : pts) {
            immVertex3fv(pos, p);
          }
          immEnd();
        }
        immUnbindProgram();
        GPU_matrix_pop();
        GPU_line_width(1.0f);
        GPU_polygon_offset(viewdist, 0.0f);
      }
    }
    GPU_polygon_offset(viewdist, 3.0f);
    GPU_matrix_push();
    GPU_matrix_mul(ob->object_to_world().ptr());
    for (const bool selected : {false, true}) {
      Vector<float3> pts;
      for (const CurveSheetVertex &vert : cu->sheet_verts) {
        const bool vertex_selected = mode == CU_SHEET_SEL_VERT &&
                                     (vert.flag & CU_SHEET_VERT_SELECT) != 0;
        if (vertex_selected == selected && (selected || show_verts)) {
          pts.append(float3(vert.co));
        }
      }
      if (pts.is_empty()) {
        continue;
      }
      GPUVertFormat *format = immVertexFormat();
      const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
      immBindBuiltinProgram(GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA);
      immUniform1f("size", selected ? 9.0f : 6.0f);
      immUniform4fv("color", selected ? vert_color : plain_color);
      immBegin(GPU_PRIM_POINTS, uint(pts.size()));
      for (const float3 &p : pts) {
        immVertex3fv(pos, p);
      }
      immEnd();
      immUnbindProgram();
    }
    GPU_matrix_pop();
    GPU_polygon_offset(viewdist, 0.0f);
  }
  GPU_depth_mask(true);
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
  GPU_blend(GPU_BLEND_NONE);
}

static void sheet_selection_draw_ensure(ARegion *region)
{
  if (sheet_selection_draw_handle == nullptr && region != nullptr &&
      region->runtime->type != nullptr)
  {
    sheet_selection_draw_handle = ED_region_draw_cb_activate(
        region->runtime->type, sheet_selection_draw, nullptr, REGION_DRAW_POST_VIEW);
  }
}

static bool sheet_object_poll(bContext *C)
{
  const Object *ob = CTX_data_active_object(C);
  return CTX_data_edit_object(C) == nullptr && ob != nullptr && ob->type == OB_SURF &&
         ob->data != nullptr && ed_sheet_is_body(ob);
}

static wmOperatorStatus sheet_select_mode_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  Curve *cu = ob && ob->type == OB_SURF ? id_cast<Curve *>(ob->data) : nullptr;
  const bool rebuilt = cu && BLI_listbase_is_empty(&cu->sheet_edges);
  if (rebuilt) {
    sheet_rebuild(ob);
  }
  const int mode = sheet_pick_mode(RNA_enum_get(op->ptr, "mode"));
  ED_curve_sheet_selection_mode_set(*CTX_data_scene(C), mode);
  if (sheet_selection_mode(C) != mode) {
    BKE_report(op->reports,
               RPT_WARNING,
               "Finish or cancel the current Sheet tool before changing selection mode");
    return OPERATOR_CANCELLED;
  }
  sheet_selection_draw_ensure(CTX_wm_region(C));
  if (rebuilt) {
    sheet_tag(C, ob);
  }
  else {
    sheet_select_redraw(C, ob);
  }
  static const char *names[4] = {"实体/曲面体", "拓扑点", "边", "面"};
  BKE_reportf(op->reports, RPT_INFO, "选择模式：%s", names[mode]);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_select_mode(wmOperatorType *ot)
{
  ot->name = "Sheet Select Mode";
  ot->idname = "SURFACE_OT_sheet_select_mode";
  ot->description = "Select Sheet topology vertices, physical edges, faces, or complete bodies";
  ot->exec = sheet_select_mode_exec;
  ot->poll = sheet_select_poll;
  ot->flag = OPTYPE_REGISTER;
  static const EnumPropertyItem items[] = {
      {CU_SHEET_SEL_VERT, "VERTEX", 0, "Vertex", ""},
      {CU_SHEET_SEL_EDGE, "EDGE", 0, "Edge", ""},
      {CU_SHEET_SEL_FACE, "FACE", 0, "Face", ""},
      {CU_SHEET_SEL_BODY, "BODY", 0, "Solid/Sheet", "Select a complete solid or sheet body"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "mode", items, CU_SHEET_SEL_EDGE, "Mode", "");
}

static wmOperatorStatus sheet_select_box_exec(bContext *C, wmOperator *op)
{
  return sheet_box_query_exec(C, op);
}

static bool sheet_select_box_poll(bContext *C)
{
  return CTX_wm_region_view3d(C) != nullptr && sheet_select_poll(C);
}

void SURFACE_OT_sheet_select_box(wmOperatorType *ot)
{
  ot->name = "Box Select Sheet Elements";
  ot->idname = "SURFACE_OT_sheet_select_box";
  ot->description = "Select the sheet vertices, edges or faces inside a box, by the select mode";
  ot->invoke = WM_gesture_box_invoke;
  ot->exec = sheet_select_box_exec;
  ot->modal = WM_gesture_box_modal;
  ot->cancel = WM_gesture_box_cancel;
  ot->poll = sheet_select_box_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  WM_operator_properties_gesture_box(ot);
  WM_operator_properties_select_operation_simple(ot);
  static const EnumPropertyItem rules[] = {
      {0, "AUTO", 0, "Drag Direction", "Left to right contains; right to left crosses"},
      {1, "CROSSING", 0, "Crossing", "Select every visible element touched by the box"},
      {2, "CONTAINED", 0, "Contained", "Select visible elements completely inside the box"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(
      ot->srna, "box_rule", rules, 0, "Box Rule", "How the box intersects Sheet elements");
}

/** Select every open edge: the boundary of a sheet. */
int ed_sheet_select_open_edges(bContext *C, Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_edges)) {
    sheet_rebuild(ob);
  }
  const bool has_open_edge = std::any_of(
      cu->sheet_edges.begin(), cu->sheet_edges.end(), [](const CurveSheetEdge &edge) {
        return edge.partner_edge_id == 0;
      });
  if (has_open_edge) {
    ED_curve_sheet_selection_mode_set(*CTX_data_scene(C), CU_SHEET_SEL_EDGE);
  }
  sheet_select_replace_begin(C, ob, cu);
  int n = 0;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id == 0) {
      edge.flag = short(edge.flag | CU_SHEET_EDGE_SELECT);
      n++;
    }
  }
  return n;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Edges as exact curves
 *
 * One edge as a curve (#sheet_edge_curve) is in the kernel, sheet_edge_curve.inc.
 * \{ */

/** One edge of a chain: the coedge, and whether the chain runs against it. */
struct ExtractLink {
  CurveSheetEdge *edge;
  bool flip;
};

/** The selected edges of `cu`, one coedge each. */
static Vector<CurveSheetEdge *> sheet_selected_edges(Curve *cu)
{
  Vector<CurveSheetEdge *> edges;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if ((edge.flag & CU_SHEET_EDGE_SELECT) == 0) {
      continue;
    }
    /* Both coedges of a shared edge are selected; take the one with the smaller id. */
    CurveSheetEdge *partner = (edge.partner_edge_id != 0) ? edge_by_id(cu, edge.partner_edge_id) :
                                                            nullptr;
    if (partner != nullptr && (partner->flag & CU_SHEET_EDGE_SELECT) &&
        partner->edge_id < edge.edge_id)
    {
      continue;
    }
    edges.append(&edge);
  }
  return edges;
}

/**
 * `edges` of `cu` in chains joined end to end where exactly two of them meet at a vertex. A chain
 * that comes back to its start is closed.
 */
static Vector<Vector<ExtractLink>> sheet_edge_chains(Curve *cu, const Span<CurveSheetEdge *> edges)
{
  const float tol = sheet_tol_of(cu);
  auto end_co = [&](const CurveSheetEdge *e, const bool at_b) {
    const int id = at_b ? e->vert_b_id : e->vert_a_id;
    if (const CurveSheetVertex *v = vert_by_id(cu, id)) {
      return float3(v->co);
    }
    return float3(at_b ? e->b : e->a);
  };
  auto same =
      [&](const CurveSheetEdge *e, const bool e_b, const CurveSheetEdge *f, const bool f_b) {
        const int ie = e_b ? e->vert_b_id : e->vert_a_id;
        const int jf = f_b ? f->vert_b_id : f->vert_a_id;
        if (ie != 0 && jf != 0) {
          return ie == jf;
        }
        return math::distance(end_co(e, e_b), end_co(f, f_b)) <= tol;
      };
  /* How many selected edges end at the end `at_b` of `e`, itself included. */
  auto degree = [&](const CurveSheetEdge *e, const bool at_b) {
    int n = 0;
    for (const CurveSheetEdge *f : edges) {
      n += same(e, at_b, f, false);
      n += same(e, at_b, f, true);
    }
    return n;
  };
  Vector<bool> used(edges.size(), false);
  Vector<Vector<ExtractLink>> chains;
  auto grow = [&](Vector<ExtractLink> &chain) {
    while (true) {
      const ExtractLink &tail = chain.last();
      const bool tail_b = !tail.flip;
      if (degree(tail.edge, tail_b) != 2) {
        return;
      }
      bool found = false;
      for (int j = 0; j < edges.size() && !found; j++) {
        if (used[j]) {
          continue;
        }
        for (const bool at_b : {false, true}) {
          if (same(tail.edge, tail_b, edges[j], at_b)) {
            used[j] = true;
            chain.append({edges[j], at_b});
            found = true;
            break;
          }
        }
      }
      if (!found) {
        return;
      }
    }
  };
  /* Open chains first, from an end where the chain stops, then the closed ones. */
  for (const bool open_pass : {true, false}) {
    for (int i = 0; i < edges.size(); i++) {
      if (used[i]) {
        continue;
      }
      bool start_flip = false;
      if (open_pass) {
        if (degree(edges[i], false) != 2) {
          start_flip = false;
        }
        else if (degree(edges[i], true) != 2) {
          start_flip = true;
        }
        else {
          continue;
        }
      }
      used[i] = true;
      Vector<ExtractLink> chain = {{edges[i], start_flip}};
      grow(chain);
      chains.append(std::move(chain));
    }
  }
  return chains;
}

/** Curves of the selected edges of `ob` in world space, one per chain where they join. */
static Vector<Nurb *> sheet_selected_edge_curves(Object *ob, int *r_edges, int *r_exact)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float4x4 &to_world = ob->object_to_world();
  Vector<Nurb *> out;
  *r_edges = 0;
  *r_exact = 0;
  for (const Vector<ExtractLink> &chain : sheet_edge_chains(cu, sheet_selected_edges(cu))) {
    ListBaseT<Nurb> pieces = {nullptr, nullptr};
    for (const ExtractLink &link : chain) {
      ExtractKind kind = EXTRACT_FIT;
      Nurb *nu = sheet_edge_curve(cu, link.edge, &kind);
      if (nu == nullptr) {
        continue;
      }
      if (link.flip) {
        extract_curve_reverse(nu);
      }
      (*r_edges)++;
      *r_exact += kind != EXTRACT_FIT;
      BLI_addtail(&pieces, nu);
    }
    if (BLI_listbase_is_empty(&pieces)) {
      continue;
    }
    if (BLI_listbase_is_single(&pieces)) {
      out.append(static_cast<Nurb *>(BLI_pophead(&pieces)));
    }
    else if (Nurb *joined = BKE_nurb_chain_cubic(pieces, 16)) {
      BKE_nurbList_free(&pieces);
      out.append(joined);
    }
    else {
      /* A piece above cubic: the pieces stay apart. */
      while (Nurb *nu = static_cast<Nurb *>(BLI_pophead(&pieces))) {
        out.append(nu);
      }
    }
  }
  for (Nurb *nu : out) {
    for (int i = 0; i < nu->pntsu; i++) {
      copy_v3_v3(nu->bp[i].vec, math::transform_point(to_world, float3(nu->bp[i].vec)));
    }
  }
  return out;
}

/** A new curve object holding `nu`, which is in world space. */
static Object *extract_publish_curve(bContext *C, Nurb *nu, const char *name)
{
  const float loc[3] = {0.0f, 0.0f, 0.0f};
  Object *ob = ed::object::add_type(C, OB_CURVES_LEGACY, name, loc, nullptr, false, 0);
  zero_v3(ob->loc);
  zero_v3(ob->rot);
  copy_v3_fl(ob->scale, 1.0f);
  Curve *cu = id_cast<Curve *>(ob->data);
  cu->flag |= CU_3D;
  cu->resolu = 16;
  BKE_nurbList_free(&cu->nurb);
  BLI_addtail(&cu->nurb, nu);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  return ob;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Faces into a new sheet
 *
 * What is left after the faces go is cleaned up by #sheet_after_face_removal, in the kernel
 * (sheet_planar.inc), which the planar sheet uses too.
 * \{ */

/**
 * A new sheet object with copies of the selected faces of `ob`, where `ob` is; faces copied
 * together stay sewn along the edges they share. Construction history and links stay with `ob`.
 */
static Object *sheet_copy_selected_faces(bContext *C, Object *ob, const char *name)
{
  Main *bmain = CTX_data_main(C);
  Curve *cu = id_cast<Curve *>(ob->data);
  Curve *copy = id_cast<Curve *>(BKE_id_copy(bmain, &cu->id));
  if (copy == nullptr) {
    return nullptr;
  }
  while (CurveHistStep *step = static_cast<CurveHistStep *>(BLI_pophead(&copy->hist_steps))) {
    BKE_curve_hist_step_free(step);
  }
  if (copy->id.properties != nullptr) {
    for (const char *key : {"surf_link", "sheet_patch_chips"}) {
      if (IDProperty *prop = IDP_GetPropertyFromGroup(copy->id.properties, key)) {
        IDP_FreeFromGroup(copy->id.properties, prop);
      }
    }
  }
  const float zero[3] = {0.0f, 0.0f, 0.0f};
  Object *nob = ed::object::add_type_with_obdata(
      C, OB_SURF, name, zero, nullptr, false, 0, &copy->id);
  id_us_min(&copy->id);
  BKE_object_apply_mat4(nob, ob->object_to_world().ptr(), false, false);
  Vector<int> drop;
  for (const CurveSheetFace &face : copy->sheet_faces) {
    if ((face.flag & CU_SHEET_FACE_SELECT) == 0) {
      drop.append(face.face_id);
    }
  }
  for (const int face_id : drop) {
    sheet_kef_face(copy, face_id);
  }
  sheet_select_clear(copy);
  clear_sheet_shares(copy);
  sheet_after_face_removal(nob);
  sheet_tag(C, nob);
  return nob;
}

int ed_sheet_unjoin_selected_faces(bContext *C, Object *ob, const char **r_msg)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const int picked = sheet_selected_count(cu, CU_SHEET_SEL_FACE);
  if (picked == 0) {
    return 0;
  }
  if (picked == BLI_listbase_count(&cu->sheet_faces)) {
    *r_msg = "Every face is selected: nothing would be left";
    return -1;
  }
  if (sheet_copy_selected_faces(C, ob, "Unjoined Faces") == nullptr) {
    *r_msg = "Could not copy the faces";
    return -1;
  }
  Vector<int> drop;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.flag & CU_SHEET_FACE_SELECT) {
      drop.append(face.face_id);
    }
  }
  for (const int face_id : drop) {
    sheet_kef_face(cu, face_id);
  }
  sheet_select_clear(cu);
  sheet_after_face_removal(ob);
  sheet_tag(C, ob);
  return picked;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Duplicate, Duplicate and Project
 * \{ */

static bool sheet_duplicate_poll(bContext *C)
{
  if (!sheet_object_poll(C)) {
    return false;
  }
  return sheet_any_selected(id_cast<const Curve *>(CTX_data_active_object(C)->data),
                            sheet_selection_mode(C));
}

/** Only `made` selected, the first of them active. */
static void extract_select_only(bContext *C, const Span<Object *> made)
{
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Main &bmain = *CTX_data_main(C);
  BKE_view_layer_synced_ensure(bmain, scene, view_layer);
  BKE_view_layer_base_deselect_all(bmain, scene, view_layer);
  for (Object *ob : made) {
    if (Base *base = BKE_view_layer_base_find(view_layer, ob)) {
      ed::object::base_select(base, ed::object::BA_SELECT);
    }
  }
  if (!made.is_empty()) {
    if (Base *base = BKE_view_layer_base_find(view_layer, made.first())) {
      ed::object::base_activate(C, base);
    }
  }
  DEG_relations_tag_update(CTX_data_main(C));
  WM_event_add_notifier(C, NC_SCENE | ND_OB_SELECT, scene);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
}

/** The plane the projecting copy lands on. */
struct ExtractPlane {
  float3 origin;
  float3 normal;
};

static void extract_project(Nurb *nu, const ExtractPlane &plane)
{
  /* A parallel projection is affine: moving the control points moves the curve exactly. */
  const int n = nu->pntsu * std::max<int>(nu->pntsv, 1);
  for (int i = 0; i < n; i++) {
    const float3 p(nu->bp[i].vec);
    copy_v3_v3(nu->bp[i].vec, p - plane.normal * math::dot(p - plane.origin, plane.normal));
  }
}

/**
 * Copies of what is selected on the active sheet: edges as curves, faces as a new sheet, vertices
 * as points. With `plane`, the edge curves (and any selected curve objects) projected onto it.
 */
static wmOperatorStatus sheet_extract(bContext *C, wmOperator *op, const ExtractPlane *plane)
{
  Object *ob = CTX_data_active_object(C);
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<Object *> made;
  /* Curve objects selected next to the sheet are projected too. */
  Vector<Nurb *> other_curves;
  if (plane != nullptr) {
    CTX_DATA_BEGIN (C, Object *, sel, selected_objects) {
      if (sel == ob || sel->type != OB_CURVES_LEGACY || sel->data == nullptr) {
        continue;
      }
      Curve *ccu = id_cast<Curve *>(sel->data);
      const float4x4 &to_world = sel->object_to_world();
      for (const Nurb &nu : ccu->nurb) {
        if (nu.type != CU_NURBS || nu.bp == nullptr) {
          continue;
        }
        Nurb *dup = BKE_nurb_duplicate(&nu);
        for (int i = 0; i < dup->pntsu; i++) {
          copy_v3_v3(dup->bp[i].vec, math::transform_point(to_world, float3(dup->bp[i].vec)));
        }
        other_curves.append(dup);
      }
    }
    CTX_DATA_END;
  }
  int edges = 0, exact = 0;
  const int selection_mode = sheet_selection_mode(C);
  Vector<Nurb *> curves;
  if (selection_mode == CU_SHEET_SEL_EDGE) {
    curves = sheet_selected_edge_curves(ob, &edges, &exact);
  }
  curves.extend(other_curves);
  for (Nurb *nu : curves) {
    if (plane != nullptr) {
      extract_project(nu, *plane);
    }
    made.append(extract_publish_curve(C, nu, plane != nullptr ? "Projected Edge" : "Sheet Edge"));
  }
  int faces = 0, verts = 0;
  if (plane == nullptr) {
    if (selection_mode == CU_SHEET_SEL_FACE) {
      faces = sheet_selected_count(cu, CU_SHEET_SEL_FACE);
      if (faces > 0) {
        if (Object *nob = sheet_copy_selected_faces(C, ob, "Sheet Faces")) {
          made.append(nob);
        }
      }
    }
    /* Points as plain axes, small against the sheet. */
    if (selection_mode == CU_SHEET_SEL_VERT) {
      float mn[3] = {FLT_MAX, FLT_MAX, FLT_MAX}, mx[3] = {-FLT_MAX, -FLT_MAX, -FLT_MAX};
      for (const CurveSheetVertex &vert : cu->sheet_verts) {
        minmax_v3v3_v3(mn, mx, vert.co);
      }
      const float size = std::max(len_v3v3(mn, mx) * 0.03f, 1.0e-3f);
      for (const CurveSheetVertex &vert : cu->sheet_verts) {
        if ((vert.flag & CU_SHEET_VERT_SELECT) == 0) {
          continue;
        }
        const float3 co = math::transform_point(ob->object_to_world(), float3(vert.co));
        Object *point = ed::object::add_type(C, OB_EMPTY, "Sheet Vertex", co, nullptr, false, 0);
        point->empty_drawtype = OB_PLAINAXES;
        point->empty_drawsize = size;
        made.append(point);
        verts++;
      }
    }
  }
  if (made.is_empty()) {
    BKE_report(op->reports,
               RPT_ERROR,
               plane != nullptr ? "Select sheet edges or curves to project" :
                                  "Nothing is selected on the sheet");
    return OPERATOR_CANCELLED;
  }
  extract_select_only(C, made);
  RNA_int_set(op->ptr, "made", int(made.size()));
  if (plane != nullptr) {
    BKE_reportf(op->reports,
                RPT_INFO,
                "投影了 %d 条曲线到平面上（%d 条边，%d 条精确）",
                int(curves.size()),
                edges,
                exact);
  }
  else {
    BKE_reportf(op->reports,
                RPT_INFO,
                "复制了 %d 条边成 %d 条曲线（%d 条精确，%d 条拟合）、%d 张面、%d 个点",
                edges,
                int(curves.size()),
                exact,
                edges - exact,
                faces,
                verts);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_duplicate_exec(bContext *C, wmOperator *op)
{
  return sheet_extract(C, op, nullptr);
}

void SURFACE_OT_sheet_duplicate(wmOperatorType *ot)
{
  ot->name = "Duplicate Sheet Elements";
  ot->idname = "SURFACE_OT_sheet_duplicate";
  ot->description =
      "Copy what is selected on the sheet: edges as curves of the same exact kind, joined where "
      "they meet; faces as a new sheet; vertices as points. The copies are not linked";
  ot->exec = sheet_duplicate_exec;
  ot->poll = sheet_duplicate_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_int(ot->srna, "made", 0, 0, INT_MAX, "Made", "", 0, 1000);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}

static wmOperatorStatus sheet_duplicate_project_exec(bContext *C, wmOperator *op)
{
  ExtractPlane plane;
  RNA_float_get_array(op->ptr, "origin", &plane.origin.x);
  RNA_float_get_array(op->ptr, "normal", &plane.normal.x);
  if (math::length_squared(plane.normal) < 1.0e-12f) {
    BKE_report(op->reports, RPT_ERROR, "The plane needs a normal");
    return OPERATOR_CANCELLED;
  }
  plane.normal = math::normalize(plane.normal);
  return sheet_extract(C, op, &plane);
}

static wmOperatorStatus sheet_duplicate_project_invoke(bContext *C,
                                                       wmOperator *op,
                                                       const wmEvent * /*event*/)
{
  if (!RNA_struct_property_is_set(op->ptr, "normal")) {
    float origin[3], normal[3];
    const RegionView3D *rv3d = CTX_wm_region_view3d(C);
    if (ed_sketch_context_plane(C, origin, normal)) {
      /* The sketch plane while a sketch is open. */
    }
    else if (rv3d != nullptr) {
      /* Facing the view, through the 3D cursor. */
      copy_v3_v3(origin, CTX_data_scene(C)->cursor.location);
      copy_v3_v3(normal, rv3d->viewinv[2]);
    }
    else {
      zero_v3(origin);
      copy_v3_fl3(normal, 0.0f, 0.0f, 1.0f);
    }
    RNA_float_set_array(op->ptr, "origin", origin);
    RNA_float_set_array(op->ptr, "normal", normal);
  }
  return sheet_duplicate_project_exec(C, op);
}

static bool sheet_duplicate_project_poll(bContext *C)
{
  if (!sheet_object_poll(C)) {
    return false;
  }
  const Curve *cu = id_cast<const Curve *>(CTX_data_active_object(C)->data);
  return sheet_selection_mode(C) == CU_SHEET_SEL_EDGE &&
         ed_sheet_selected_physical_edge_count(cu, nullptr) > 0;
}

void SURFACE_OT_sheet_duplicate_project(wmOperatorType *ot)
{
  ot->name = "Duplicate and Project";
  ot->idname = "SURFACE_OT_sheet_duplicate_project";
  ot->description =
      "Copy the selected sheet edges, and selected curves, as curves flattened onto a plane: the "
      "sketch plane while a sketch is open, otherwise the view plane through the 3D cursor";
  ot->exec = sheet_duplicate_project_exec;
  ot->invoke = sheet_duplicate_project_invoke;
  ot->poll = sheet_duplicate_project_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const float z[3] = {0.0f, 0.0f, 1.0f};
  RNA_def_float_vector_xyz(ot->srna,
                           "origin",
                           3,
                           nullptr,
                           -FLT_MAX,
                           FLT_MAX,
                           "Origin",
                           "A point on the plane",
                           -1000.0f,
                           1000.0f);
  RNA_def_float_vector_xyz(
      ot->srna, "normal", 3, z, -1.0f, 1.0f, "Normal", "Normal of the plane", -1.0f, 1.0f);
  PropertyRNA *prop = RNA_def_int(ot->srna, "made", 0, 0, INT_MAX, "Made", "", 0, 1000);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Sheet elements for sketches
 *
 * What a sketch takes from a sheet as references:
 * chains of edges, vertices, and the section of the sheet by the sketch plane.
 * \{ */

/** The piece of `link` running the way the chain does. */
static SheetOutlinePiece sheet_link_piece(Curve *cu,
                                          const ExtractLink &link,
                                          const float4x4 &to_world)
{
  SheetOutlinePiece piece = sheet_edge_outline_piece(cu, link.edge, to_world);
  if (link.flip) {
    std::reverse(piece.pts.begin(), piece.pts.end());
  }
  return piece;
}

bool ed_sheet_edges_outline(Object *sheet,
                            const Span<int> edge_ids,
                            Vector<SheetOutlineLoop> &r_loops)
{
  r_loops.clear();
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  Vector<CurveSheetEdge *> edges;
  for (const int id : edge_ids) {
    CurveSheetEdge *edge = edge_by_id(cu, id);
    if (edge != nullptr && !edges.contains(edge)) {
      edges.append(edge);
    }
  }
  const float4x4 &to_world = sheet->object_to_world();
  for (const Vector<ExtractLink> &chain : sheet_edge_chains(cu, edges)) {
    SheetOutlineLoop loop;
    for (const ExtractLink &link : chain) {
      loop.pieces.append(sheet_link_piece(cu, link, to_world));
    }
    const ExtractLink &first = chain.first();
    const ExtractLink &last = chain.last();
    const int start = first.flip ? first.edge->vert_b_id : first.edge->vert_a_id;
    const int end = last.flip ? last.edge->vert_a_id : last.edge->vert_b_id;
    if (chain.size() == 1) {
      /* One edge closes only as a whole circle. */
      loop.open = loop.pieces[0].kind != SheetOutlinePiece::CIRCLE;
    }
    else {
      loop.open = start == 0 || start != end;
    }
    r_loops.append(std::move(loop));
  }
  return !r_loops.is_empty();
}

bool ed_sheet_verts_world(Object *sheet, const Span<int> vert_ids, Vector<float3> &r_co)
{
  r_co.clear();
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  for (const int id : vert_ids) {
    const CurveSheetVertex *vert = vert_by_id(cu, id);
    if (vert == nullptr) {
      return false;
    }
    r_co.append(math::transform_point(sheet->object_to_world(), float3(vert->co)));
  }
  return true;
}

void ed_sheet_selection(Object *sheet,
                        Vector<int> &r_edges,
                        Vector<int> &r_verts,
                        Vector<int> &r_faces)
{
  r_edges.clear();
  r_verts.clear();
  r_faces.clear();
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  for (const CurveSheetEdge *edge : sheet_selected_edges(cu)) {
    r_edges.append(edge->edge_id);
  }
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    if (vert.flag & CU_SHEET_VERT_SELECT) {
      r_verts.append(vert.vert_id);
    }
  }
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.flag & CU_SHEET_FACE_SELECT) {
      r_faces.append(face.face_id);
    }
  }
}

int ed_sheet_edge_at_px(
    ARegion *region, Object *sheet, const float mval[2], const float max_px, float *r_px)
{
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return 0;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  const float4x4 &to_world = sheet->object_to_world();
  int best_id = 0;
  float best = max_px;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id != 0 && edge.partner_edge_id < edge.edge_id) {
      continue;
    }
    float pts[48][3];
    const int n = sheet_edge_polyline(cu, &edge, pts, 48);
    float2 prev(0.0f);
    bool have_prev = false;
    for (int i = 0; i < n; i++) {
      const float3 w = math::transform_point(to_world, float3(pts[i]));
      float2 s;
      if (ED_view3d_project_float_global(region, w, &s.x, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
        have_prev = false;
        continue;
      }
      if (have_prev) {
        const float d = dist_to_line_segment_v2(mval, prev, s);
        if (d < best) {
          best = d;
          best_id = edge.edge_id;
        }
      }
      prev = s;
      have_prev = true;
    }
  }
  if (r_px != nullptr) {
    *r_px = best;
  }
  return best_id;
}

/**
 * Where the plane `origin`, `normal` (object space) cuts face `face`, as chains of points on the
 * surface: the carrier on the grid that also draws a selected face, the crossings of the grid
 * edges found exactly along them on the surface. Chains end where the grid leaves the face.
 */
static void sheet_face_section(Curve *cu,
                               const CurveSheetFace &face,
                               const float3 &origin,
                               const float3 &normal,
                               Vector<Vector<float3>> &r_chains)
{
  Nurb *nu = nurb_at(cu, face.nu_index);
  if (!is_face_nurb(nu)) {
    return;
  }
  NurbRegion region;
  region_add_face(cu, region, face.face_id);
  const bool bilinear = nu->pntsu == 2 && nu->pntsv == 2 && region.whole;
  const int n = bilinear ? 1 : std::clamp(6 * std::max(nu->pntsu, nu->pntsv), 24, 64);
  const int row = n + 1;
  Array<float3> grid(row * row);
  Array<float> dist(row * row);
  auto uv_of = [&](const int k) {
    return float2(float(k % row) / float(n), float(k / row) / float(n));
  };
  for (int k = 0; k < row * row; k++) {
    const float2 uv = uv_of(k);
    sheet_face_point(nu, uv.x, uv.y, grid[k]);
    dist[k] = math::dot(grid[k] - origin, normal);
  }
  auto side = [&](const int k) { return dist[k] > 0.0f; };
  /* The crossing on the grid edge between `a` and `b`, by regula falsi along the edge in UV. */
  Map<int64_t, int> crossing_of;
  Vector<float3> crossings;
  auto crossing = [&](int a, int b) {
    if (a > b) {
      std::swap(a, b);
    }
    const int64_t key = int64_t(a) * int64_t(row * row) + b;
    if (const int *found = crossing_of.lookup_ptr(key)) {
      return *found;
    }
    const float2 ua = uv_of(a), ub = uv_of(b);
    float t0 = 0.0f, t1 = 1.0f, f0 = dist[a], f1 = dist[b];
    float3 p = grid[a];
    for (int iter = 0; iter < 32; iter++) {
      const float t = (std::fabs(f1 - f0) > 1.0e-20f) ? t0 - f0 * (t1 - t0) / (f1 - f0) :
                                                        0.5f * (t0 + t1);
      const float2 uv = math::interpolate(ua, ub, std::clamp(t, 0.0f, 1.0f));
      sheet_face_point(nu, uv.x, uv.y, p);
      const float f = math::dot(p - origin, normal);
      if (std::fabs(f) < 1.0e-7f) {
        break;
      }
      /* Keep the root between the two ends (Illinois). */
      if ((f > 0.0f) == (f1 > 0.0f)) {
        t1 = t;
        f1 = f;
        f0 *= 0.5f;
      }
      else {
        t0 = t1;
        f0 = f1;
        t1 = t;
        f1 = f;
      }
    }
    crossings.append(p);
    crossing_of.add(key, int(crossings.size()) - 1);
    return int(crossings.size()) - 1;
  };
  Vector<int2> segs;
  auto tri = [&](const int a, const int b, const int c) {
    Vector<int, 3> cut;
    for (const int2 e : {int2(a, b), int2(b, c), int2(c, a)}) {
      if (side(e[0]) != side(e[1])) {
        cut.append(crossing(e[0], e[1]));
      }
    }
    if (cut.size() == 2 && cut[0] != cut[1]) {
      segs.append(int2(cut[0], cut[1]));
    }
  };
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const float2 mid((float(i) + 0.5f) / float(n), (float(j) + 0.5f) / float(n));
      if (!bilinear && !region_contains(region, mid)) {
        continue;
      }
      const int i00 = j * row + i, i10 = i00 + 1, i01 = i00 + row, i11 = i01 + 1;
      tri(i00, i10, i11);
      tri(i00, i11, i01);
    }
  }
  /* Chains through the shared crossings. */
  Vector<Vector<int>> at(crossings.size());
  for (const int s : segs.index_range()) {
    at[segs[s][0]].append(s);
    at[segs[s][1]].append(s);
  }
  Vector<bool> used(segs.size(), false);
  auto walk = [&](const int start_seg, const int from) {
    Vector<float3> chain = {crossings[from]};
    int seg = start_seg, point = from;
    while (seg >= 0 && !used[seg]) {
      used[seg] = true;
      point = (segs[seg][0] == point) ? segs[seg][1] : segs[seg][0];
      chain.append(crossings[point]);
      int next = -1;
      for (const int s : at[point]) {
        if (!used[s]) {
          next = s;
          break;
        }
      }
      seg = next;
    }
    return chain;
  };
  /* Open chains from their ends first, then the closed ones. */
  for (const int c : at.index_range()) {
    if (at[c].size() == 1 && !used[at[c][0]]) {
      r_chains.append(walk(at[c][0], c));
    }
  }
  for (const int s : segs.index_range()) {
    if (!used[s]) {
      r_chains.append(walk(s, segs[s][0]));
    }
  }
}

bool ed_sheet_plane_section(Object *sheet,
                            const float3 &origin,
                            const float3 &normal,
                            Vector<SheetOutlineLoop> &r_loops)
{
  r_loops.clear();
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    sheet_rebuild(sheet);
  }
  const float4x4 &to_world = sheet->object_to_world();
  const float4x4 to_local = math::invert(to_world);
  const float3 o = math::transform_point(to_local, origin);
  /* A normal goes through the transpose of the inverse. */
  const float3 nl = math::normalize(math::transform_direction(math::transpose(to_world), normal));
  const float tol = sheet_tol_of(cu);
  Vector<SheetOutlinePiece> pieces;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    Vector<Vector<float3>> chains;
    sheet_face_section(cu, face, o, nl, chains);
    for (Vector<float3> &chain : chains) {
      if (chain.size() >= 2) {
        pieces.append(sheet_outline_piece(chain, nullptr, tol, to_world));
      }
    }
  }
  /* Join the pieces of neighbouring faces end to end into loops. */
  const float scale = math::length(math::transform_direction(to_world, float3(1.0f, 0.0f, 0.0f)));
  const float join = tol * scale;
  Vector<bool> used(pieces.size(), false);
  for (const int i : pieces.index_range()) {
    if (used[i]) {
      continue;
    }
    used[i] = true;
    SheetOutlineLoop loop;
    loop.pieces.append(pieces[i]);
    if (pieces[i].kind == SheetOutlinePiece::CIRCLE) {
      r_loops.append(std::move(loop));
      continue;
    }
    for (const bool at_tail : {true, false}) {
      bool grew = true;
      while (grew) {
        grew = false;
        if (loop.pieces.size() > 1 &&
            math::distance(loop.pieces.last().pts.last(), loop.pieces.first().pts.first()) <= join)
        {
          break;
        }
        const float3 end = at_tail ? loop.pieces.last().pts.last() :
                                     loop.pieces.first().pts.first();
        for (const int j : pieces.index_range()) {
          if (used[j] || pieces[j].kind == SheetOutlinePiece::CIRCLE) {
            continue;
          }
          SheetOutlinePiece p = pieces[j];
          const bool start_meets = math::distance(p.pts.first(), end) <= join;
          const bool end_meets = math::distance(p.pts.last(), end) <= join;
          if (!start_meets && !end_meets) {
            continue;
          }
          /* At the tail the piece runs on from `end`; at the head it runs into it. */
          if (at_tail != start_meets) {
            std::reverse(p.pts.begin(), p.pts.end());
          }
          if (at_tail) {
            loop.pieces.append(std::move(p));
          }
          else {
            loop.pieces.insert(0, std::move(p));
          }
          used[j] = true;
          grew = true;
          break;
        }
      }
    }
    const float gap = math::distance(loop.pieces.last().pts.last(),
                                     loop.pieces.first().pts.first());
    loop.open = !(loop.pieces.size() > 1 && gap <= join);
    r_loops.append(std::move(loop));
  }
  return !r_loops.is_empty();
}

/** \} */
