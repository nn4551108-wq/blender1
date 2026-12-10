/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Queries never change the active object, selection, topology, or dependency graph. */
static bool sheet_owner_writable(const Object *ob)
{
  return ob != nullptr && ob->type == OB_SURF && ob->data != nullptr && !ID_IS_LINKED(ob) &&
         !ID_IS_LINKED(ob->data) && BLI_listbase_is_empty(&ob->modifiers);
}

static bool sheet_mesh_ray(const Mesh &mesh,
                           const float4x4 &matrix,
                           const float3 &origin,
                           const float3 &direction,
                           float &depth,
                           int &triangle,
                           float3 &position)
{
  const float4x4 inverse = math::invert(matrix);
  const float3 lo = math::transform_point(inverse, origin);
  const float3 ld = math::normalize(math::transform_direction(inverse, direction));
  bke::BVHTreeFromMesh tree = mesh.bvh_corner_tris();
  BVHTreeRayHit hit{};
  hit.index = -1;
  hit.dist = FLT_MAX;
  if (tree.tree == nullptr ||
      BLI_bvhtree_ray_cast(tree.tree, lo, ld, 0.0f, &hit, tree.raycast_callback, &tree) == -1)
  {
    return false;
  }
  position = math::transform_point(matrix, float3(hit.co));
  depth = math::dot(position - origin, direction);
  triangle = hit.index;
  return depth >= 0.0f;
}

static const Mesh *sheet_owner_mesh(const bContext *C, Object *ob, const Object **r_eval)
{
  Depsgraph *depsgraph = CTX_data_depsgraph_pointer(C);
  const Object *eval = depsgraph ? DEG_get_evaluated(depsgraph, ob) : nullptr;
  if (r_eval) {
    *r_eval = eval;
  }
  return eval ? BKE_object_get_evaluated_mesh_no_subsurf_unchecked(eval) : nullptr;
}

static uint64_t sheet_identity_combine(const uint64_t a, const uint64_t b)
{
  uint64_t value = a ^ (b + 0x9e3779b97f4a7c15ULL + (a << 6) + (a >> 2));
  value = (value ^ (value >> 30)) * 0xbf58476d1ce4e5b9ULL;
  value = (value ^ (value >> 27)) * 0x94d049bb133111ebULL;
  value ^= value >> 31;
  return value == 0 ? 1 : value;
}

static Vector<SheetSceneMesh> sheet_scene_meshes(const bContext *C)
{
  Vector<SheetSceneMesh> result;
  Depsgraph *depsgraph = CTX_data_depsgraph_pointer(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (!depsgraph || !view_layer) {
    return result;
  }
  BKE_view_layer_synced_ensure(*CTX_data_main(C), CTX_data_scene(C), view_layer);
  DEGObjectIterSettings settings{};
  settings.depsgraph = depsgraph;
  settings.flags = DEG_OBJECT_ITER_FOR_RENDER_ENGINE_FLAGS;
  DEG_OBJECT_ITER_BEGIN (&settings, eval) {
    const bool instance = data_.dupli_object_current != nullptr;
    Object *owner = DEG_get_original(instance ? data_.dupli_parent : eval);
    Base *base = BKE_view_layer_base_find(view_layer, owner);
    if (!base || !BKE_base_is_visible(CTX_wm_view3d(C), base)) {
      continue;
    }
    const Mesh *mesh = BKE_object_get_evaluated_mesh_no_subsurf_unchecked(eval);
    if (!mesh) {
      continue;
    }
    SheetSceneMesh item{owner,
                        mesh,
                        eval->object_to_world(),
                        0,
                        !instance && sheet_owner_writable(owner),
                        (base->flag & BASE_SELECTABLE) != 0};
    if (instance) {
      const DupliObject &dupli = *data_.dupli_object_current;
      item.instance = sheet_identity_combine(owner->id.session_uid,
                                             DEG_get_original(dupli.ob)->id.session_uid);
      for (const int id : dupli.persistent_id) {
        item.instance = sheet_identity_combine(item.instance, uint32_t(id));
      }
    }
    result.append(item);
  }
  DEG_OBJECT_ITER_END;
  return result;
}

static uint64_t sheet_mesh_occurrence(const SheetSceneMesh &item, const int face)
{
  const auto attrs = item.mesh->attributes();
  const VArraySpan<int> low(*attrs.lookup<int>(".sheet_occurrence_low", bke::AttrDomain::Face));
  const VArraySpan<int> high(*attrs.lookup<int>(".sheet_occurrence_high", bke::AttrDomain::Face));
  const uint64_t source = low.is_empty() || high.is_empty() ?
                              0 :
                              uint64_t(uint32_t(low[face])) |
                                  (uint64_t(uint32_t(high[face])) << 32);
  return item.instance ? sheet_identity_combine(item.instance, source) : source;
}

/** Hidden, deleted and regenerated occurrences cannot block an unrelated element command. */
static bool sheet_readonly_selection_visible(const bContext *C)
{
  auto &selected = CTX_data_scene(C)->runtime->sheet_readonly_occurrences;
  if (selected.is_empty()) {
    return false;
  }
  Map<unsigned int, Set<std::pair<uint64_t, int>>> valid;
  for (const SheetSceneMesh &item : sheet_scene_meshes(C)) {
    const auto *keys = selected.lookup_ptr(item.owner->id.session_uid);
    if (!keys || item.writable || !item.selectable) {
      continue;
    }
    const auto attrs = item.mesh->attributes();
    const VArraySpan<int> ids(*attrs.lookup<int>(".sheet_face", bke::AttrDomain::Face));
    const VArraySpan<int> bodies(*attrs.lookup<int>(".sheet_body", bke::AttrDomain::Face));
    for (const int face : ids.index_range()) {
      const std::pair<uint64_t, int> key = {sheet_mesh_occurrence(item, face),
                                            bodies.is_empty() ? 0 : bodies[face]};
      if (ids[face] && keys->contains(key)) {
        valid.lookup_or_add_default(item.owner->id.session_uid).add(key);
      }
    }
  }
  selected = std::move(valid);
  return !selected.is_empty();
}

static bool sheet_xray(const bContext *C)
{
  const View3D *v3d = CTX_wm_view3d(C);
  return v3d != nullptr && XRAY_FLAG_ENABLED(v3d);
}

static void sheet_view_ray(
    const bContext *C, ARegion *region, const float2 &mval, float3 &origin, float3 &direction)
{
  /* Orthographic win_to_ray starts at the view's center plane, behind foreground objects. */
  ED_view3d_win_to_ray_clipped(
      CTX_data_depsgraph_pointer(C), region, CTX_wm_view3d(C), mval, origin, direction, false);
}

static bool sheet_point_visible(const bContext *C,
                                ARegion *region,
                                const float3 &position,
                                const Span<SheetSceneMesh> meshes)
{
  if (sheet_xray(C)) {
    return true;
  }
  float2 screen;
  if (ED_view3d_project_float_global(region, position, screen, V3D_PROJ_TEST_CLIP_DEFAULT) !=
      V3D_PROJ_RET_OK)
  {
    return false;
  }
  float3 origin, direction;
  sheet_view_ray(C, region, screen, origin, direction);
  const float target = math::dot(position - origin, direction);
  const float tolerance = std::max(
      1e-5f,
      ED_view3d_pixel_size(static_cast<RegionView3D *>(region->regiondata), position) * 1.5f);
  for (const SheetSceneMesh &item : meshes) {
    float depth;
    int triangle;
    float3 hit;
    if (sheet_mesh_ray(*item.mesh, item.matrix, origin, direction, depth, triangle, hit) &&
        depth < target - tolerance)
    {
      return false;
    }
  }
  return true;
}

/** Screen error bounds the subdivision; cached intersection polylines keep all their samples. */
static void sheet_edge_screen_points(ARegion *region,
                                     Object *ob,
                                     const int edge_id,
                                     Vector<float3> &points)
{
  const Curve &cu = *id_cast<Curve *>(ob->data);
  const float4x4 matrix = ob->object_to_world();
  int kind = 0;
  bool sampled = false;
  std::unique_ptr<Nurb, decltype(&BKE_nurb_free)> curve(
      sheet_query::edge_curve(cu, edge_id, kind, sampled), BKE_nurb_free);
  if (!curve || sampled) {
    Vector<float3> local;
    if (coedge_points(
            const_cast<Curve *>(&cu), edge_by_id(const_cast<Curve *>(&cu), edge_id), local))
    {
      for (const float3 p : local) {
        points.append(math::transform_point(matrix, p));
      }
    }
    return;
  }
  const auto first = sheet_query::evaluate_curve(*curve, matrix, 0.0);
  const auto last = sheet_query::evaluate_curve(*curve, matrix, 1.0);
  if (!first.valid || !last.valid) {
    return;
  }
  points.append(float3(first.position));
  std::function<void(double, float3, double, float3, int)> subdivide;
  subdivide = [&](double a, float3 pa, double b, float3 pb, int level) {
    const double mid = (a + b) * 0.5;
    const auto sample = sheet_query::evaluate_curve(*curve, matrix, mid);
    float2 sa, sb, sm;
    const bool projected =
        sample.valid &&
        ED_view3d_project_float_global(region, pa, sa, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK &&
        ED_view3d_project_float_global(region, pb, sb, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK &&
        ED_view3d_project_float_global(region, float3(sample.position), sm, V3D_PROJ_TEST_NOP) ==
            V3D_PROJ_RET_OK;
    if (sample.valid && level < 12 &&
        (level < 3 || !projected || dist_to_line_segment_v2(sm, sa, sb) > 0.5f * UI_SCALE_FAC))
    {
      subdivide(a, pa, mid, float3(sample.position), level + 1);
      subdivide(mid, float3(sample.position), b, pb, level + 1);
    }
    else {
      points.append(pb);
    }
  };
  subdivide(0.0, float3(first.position), 1.0, float3(last.position), 0);
}

static SheetPickResult sheet_scene_mesh_ray(const Span<SheetSceneMesh> meshes,
                                            const float3 &origin,
                                            const float3 &direction,
                                            const int mode)
{
  SheetPickResult best;
  for (const SheetSceneMesh &item : meshes) {
    Object *ob = item.owner;
    if (!item.selectable) {
      continue;
    }
    const Mesh *mesh = item.mesh;
    const bool writable = item.writable;
    {
      if (!mesh || !mesh->attributes().contains(".sheet_face")) {
        continue;
      }
      float depth;
      int triangle;
      float3 hit;
      if (!sheet_mesh_ray(*mesh, item.matrix, origin, direction, depth, triangle, hit) ||
          depth >= best.depth)
      {
        continue;
      }
      const int polygon = mesh->corner_tri_faces()[triangle];
      const VArraySpan<int> ids(
          *mesh->attributes().lookup<int>(".sheet_face", bke::AttrDomain::Face));
      if (ids[polygon] == 0 || (mode == CU_SHEET_SEL_FACE && !writable)) {
        continue;
      }
      const uint64_t occurrence = sheet_mesh_occurrence(item, polygon);
      best = {ob, ids[polygon], ids[polygon], occurrence, 0.0f, depth, hit, writable};
      const VArraySpan<int> body_ids(
          *mesh->attributes().lookup<int>(".sheet_body", bke::AttrDomain::Face));
      best.body = body_ids.is_empty() ? 0 : body_ids[polygon];
      best.mesh = mesh;
      best.matrix = item.matrix;
      best.instance = item.instance;
      continue;
    }
  }
  return best;
}

static SheetPickResult sheet_scene_ray(const bContext *C,
                                       const float3 &origin,
                                       const float3 &direction,
                                       const int mode)
{
  return sheet_scene_mesh_ray(sheet_scene_meshes(C), origin, direction, mode);
}

static SheetPickResult sheet_scene_pick(const bContext *C,
                                        ARegion *region,
                                        const float2 &mval,
                                        const int mode)
{
  SheetPickResult best;
  if (!region || !region->regiondata || !CTX_data_view_layer(C)) {
    return best;
  }
  float3 origin, direction;
  sheet_view_ray(C, region, mval, origin, direction);
  const Vector<SheetSceneMesh> meshes = sheet_scene_meshes(C);
  if (ELEM(mode, CU_SHEET_SEL_FACE, CU_SHEET_SEL_BODY)) {
    best = sheet_scene_mesh_ray(meshes, origin, direction, mode);
    return best.owner && sheet_point_visible(C, region, best.position, meshes) ? best :
                                                                                 SheetPickResult{};
  }
  for (Base &base : *BKE_view_layer_object_bases_get(CTX_data_view_layer(C))) {
    Object *ob = base.object;
    const bool writable = sheet_owner_writable(ob);
    if (!(base.flag & BASE_SELECTABLE) || !BKE_base_is_visible(CTX_wm_view3d(C), &base)) {
      continue;
    }
    if (!writable) {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    auto consider =
        [&](const int id, const float3 position, const float pixels, const float limit) {
          const float depth = math::dot(position - origin, direction);
          if (pixels > limit * UI_SCALE_FAC || depth < 0.0f || (pixels > best.pixels + 0.01f) ||
              (std::abs(pixels - best.pixels) <= 0.01f && depth >= best.depth) ||
              !sheet_point_visible(C, region, position, meshes))
          {
            return;
          }
          best = {ob, id, 0, 0, pixels, depth, position, true};
        };
    if (mode == CU_SHEET_SEL_VERT) {
      for (const CurveSheetVertex &vert : cu->sheet_verts) {
        const float3 point = math::transform_point(ob->object_to_world(), float3(vert.co));
        float2 screen;
        if (ED_view3d_project_float_global(region, point, screen, V3D_PROJ_TEST_CLIP_DEFAULT) ==
            V3D_PROJ_RET_OK)
        {
          consider(vert.vert_id, point, math::distance(screen, mval), 18.0f);
        }
      }
    }
    else if (mode == CU_SHEET_SEL_EDGE) {
      Set<uint64_t> seen;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (!seen.add(sheet_physical_edge_key(edge))) {
          continue;
        }
        Vector<float3> points;
        sheet_edge_screen_points(region, ob, edge.edge_id, points);
        for (int i = 0; i + 1 < points.size(); i++) {
          float2 a, b;
          const eV3DProjTest clip = V3D_PROJ_TEST_CLIP_BB | V3D_PROJ_TEST_CLIP_NEAR;
          if (ED_view3d_project_float_global(region, points[i], a, clip) != V3D_PROJ_RET_OK ||
              ED_view3d_project_float_global(region, points[i + 1], b, clip) != V3D_PROJ_RET_OK)
          {
            continue;
          }
          const float2 delta = b - a;
          const float t = std::clamp(math::dot(mval - a, delta) /
                                         std::max(math::length_squared(delta), 1e-20f),
                                     0.0f,
                                     1.0f);
          consider(edge.edge_id,
                   math::interpolate(points[i], points[i + 1], t),
                   math::distance(mval, a + delta * t),
                   24.0f);
        }
      }
    }
  }
  if (best.owner && mode == CU_SHEET_SEL_EDGE) {
    const SheetPickResult surface = sheet_scene_mesh_ray(
        meshes, origin, direction, CU_SHEET_SEL_FACE);
    if (surface.owner == best.owner) {
      best.face = surface.face;
    }
  }
  return best;
}

static void sheet_pick_activate(bContext *C, Object *ob)
{
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Base *base = BKE_view_layer_base_find(view_layer, ob);
  if (base) {
    ed::object::base_select(base, ed::object::BA_SELECT);
    ed::object::base_activate(C, base);
  }
  Scene *scene = CTX_data_scene(C);
  if (ob->type == OB_SURF && ob->data) {
    scene->runtime->sheet_selection_owner = ob->id.session_uid;
    scene->runtime->sheet_selection_data = ob->data->session_uid;
    scene->runtime->sheet_selection_owners.add_overwrite(ob->data->session_uid,
                                                         ob->id.session_uid);
  }
}

static Vector<int> sheet_body_faces(const bContext *C, Object *ob, const int face_id)
{
  const Mesh *mesh = sheet_owner_mesh(C, ob, nullptr);
  if (mesh) {
    const auto attrs = mesh->attributes();
    const VArraySpan<int> ids(*attrs.lookup<int>(".sheet_face", bke::AttrDomain::Face));
    const VArraySpan<int> bodies(*attrs.lookup<int>(".sheet_body", bke::AttrDomain::Face));
    int body = 0;
    for (const int i : ids.index_range()) {
      if (ids[i] == face_id && !bodies.is_empty()) {
        body = bodies[i];
        break;
      }
    }
    if (body) {
      Set<int> found;
      for (const int i : ids.index_range()) {
        if (bodies[i] == body) {
          found.add(ids[i]);
        }
      }
      return Vector<int>(found.begin(), found.end());
    }
  }
  for (Vector<int> &body : sheet_query::bodies(*id_cast<const Curve *>(ob->data))) {
    if (body.contains(face_id)) {
      return std::move(body);
    }
  }
  return {};
}

void ed_sheet_hover_draw(const bContext *C, const int mval[2])
{
  ARegion *region = CTX_wm_region(C);
  View3D *v3d = CTX_wm_view3d(C);
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (!region || !rv3d || !v3d || (v3d->flag2 & V3D_HIDE_OVERLAYS) ||
      (rv3d->runtime->tags & bke::RV3D_TAG_NAVIGATING) || CTX_data_edit_object(C))
  {
    return;
  }
  const int mode = sheet_selection_mode(C);
  const SheetPickResult pick = sheet_scene_pick(C, region, float2(mval[0], mval[1]), mode);
  if (!pick.owner || ED_curve_sheet_tool_session_active(pick.owner)) {
    return;
  }
  Vector<float3> points;
  bool triangles = false;
  if (mode == CU_SHEET_SEL_VERT) {
    points.append(pick.position);
  }
  else if (mode == CU_SHEET_SEL_EDGE) {
    sheet_edge_screen_points(region, pick.owner, pick.element, points);
  }
  else {
    const Mesh *mesh = pick.mesh;
    if (!mesh) {
      return;
    }
    const auto attributes = mesh->attributes();
    const VArraySpan<int> ids(*attributes.lookup<int>(".sheet_face", bke::AttrDomain::Face));
    if (ids.is_empty()) {
      return;
    }
    const VArraySpan<int> low(
        *attributes.lookup<int>(".sheet_occurrence_low", bke::AttrDomain::Face));
    const VArraySpan<int> high(
        *attributes.lookup<int>(".sheet_occurrence_high", bke::AttrDomain::Face));
    const VArraySpan<int> body_ids(*attributes.lookup<int>(".sheet_body", bke::AttrDomain::Face));
    const Vector<int> body = mode == CU_SHEET_SEL_BODY && pick.writable ?
                                 sheet_body_faces(C, pick.owner, pick.face) :
                                 Vector<int>{pick.face};
    const Span<float3> positions = mesh->vert_positions();
    const Span<int> corners = mesh->corner_verts();
    const Span<int3> tris = mesh->corner_tris();
    const Span<int> faces = mesh->corner_tri_faces();
    for (const int i : tris.index_range()) {
      const int f = faces[i];
      const uint64_t occurrence = low.is_empty() || high.is_empty() ?
                                      0 :
                                      uint64_t(uint32_t(low[f])) |
                                          (uint64_t(uint32_t(high[f])) << 32);
      const uint64_t identity = pick.instance ? sheet_identity_combine(pick.instance, occurrence) :
                                                occurrence;
      const bool match = pick.writable ? body.contains(ids[f]) :
                                         identity == pick.occurrence &&
                                             (body_ids.is_empty() || body_ids[f] == pick.body);
      if (match) {
        for (int k = 0; k < 3; k++) {
          points.append(math::transform_point(pick.matrix, positions[corners[tris[i][k]]]));
        }
      }
    }
    triangles = true;
  }
  if (points.is_empty()) {
    return;
  }
  const auto old_depth = GPU_depth_test_get();
  const auto old_blend = GPU_blend_get();
  GPU_depth_test(sheet_xray(C) ? GPU_DEPTH_NONE : GPU_DEPTH_LESS_EQUAL);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_polygon_offset(rv3d->dist, 2.0f);
  float color[4];
  ui::theme::get_color_4fv(TH_GIZMO_HI, color);
  color[3] = triangles ? 0.18f : 0.95f;
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  const bool vertex = mode == CU_SHEET_SEL_VERT;
  immBindBuiltinProgram(vertex ? GPU_SHADER_3D_POINT_UNIFORM_SIZE_UNIFORM_COLOR_AA :
                                 GPU_SHADER_3D_UNIFORM_COLOR);
  if (vertex) {
    immUniform1f("size", 10.0f * UI_SCALE_FAC);
  }
  GPU_line_width(3.0f * UI_SCALE_FAC);
  immUniform4fv("color", color);
  immBegin(triangles ? GPU_PRIM_TRIS :
           vertex    ? GPU_PRIM_POINTS :
                       GPU_PRIM_LINE_STRIP,
           points.size());
  for (const float3 p : points) {
    immVertex3fv(pos, p);
  }
  immEnd();
  immUnbindProgram();
  GPU_line_width(1.0f);
  GPU_polygon_offset(rv3d->dist, 0.0f);
  GPU_depth_test(old_depth);
  GPU_blend(old_blend);
}

static void sheet_readonly_draw(const bContext *C, ARegion * /*region*/)
{
  if (sheet_selection_mode(C) != CU_SHEET_SEL_BODY) {
    return;
  }
  const auto &selected = CTX_data_scene(C)->runtime->sheet_readonly_occurrences;
  for (const SheetSceneMesh &item : sheet_scene_meshes(C)) {
    const Set<std::pair<uint64_t, int>> *occurrences = selected.lookup_ptr(
        item.owner->id.session_uid);
    if (!occurrences || item.writable || !item.selectable) {
      continue;
    }
    const Mesh *mesh = item.mesh;
    if (!mesh || !mesh->attributes().contains(".sheet_face")) {
      continue;
    }
    const VArraySpan<int> body_ids(
        *mesh->attributes().lookup<int>(".sheet_body", bke::AttrDomain::Face));
    const VArraySpan<int> ids(
        *mesh->attributes().lookup<int>(".sheet_face", bke::AttrDomain::Face));
    Vector<float3> triangles;
    const Span<float3> positions = mesh->vert_positions();
    const Span<int> corners = mesh->corner_verts();
    const Span<int3> tris = mesh->corner_tris();
    const Span<int> faces = mesh->corner_tri_faces();
    for (const int i : tris.index_range()) {
      const int f = faces[i];
      const uint64_t occurrence = sheet_mesh_occurrence(item, f);
      if (ids[f] != 0 &&
          occurrences->contains({occurrence, body_ids.is_empty() ? 0 : body_ids[f]}))
      {
        for (int k = 0; k < 3; k++) {
          triangles.append(positions[corners[tris[i][k]]]);
        }
      }
    }
    if (!triangles.is_empty()) {
      GPU_matrix_push();
      GPU_matrix_mul(item.matrix.ptr());
      GPU_polygon_offset(1.0f, 1.0f);
      const uint pos = GPU_vertformat_attr_add(
          immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
      immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
      float color[4];
      ui::theme::get_color_4fv(TH_FACE_SELECT, color);
      color[3] = 0.28f;
      immUniformColor4fv(color);
      immBegin(GPU_PRIM_TRIS, triangles.size());
      for (const float3 p : triangles) {
        immVertex3fv(pos, p);
      }
      immEnd();
      immUnbindProgram();
      GPU_polygon_offset(1.0f, 0.0f);
      GPU_matrix_pop();
    }
  }
}
