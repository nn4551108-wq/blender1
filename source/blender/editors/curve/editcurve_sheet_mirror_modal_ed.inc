/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The viewport mirror-plane session for Sheet bodies. The plane is a world-space editing aid;
 * committed geometry and construction history keep it in the source Curve's data space.
 */

enum class SheetMirrorDrag : uint8_t {
  None,
  Plane,
  Normal,
  RotateHorizontal,
  RotateVertical,
};

struct SheetMirrorModal {
  Object *ob = nullptr;
  Curve *original = nullptr;
  ARegion *region = nullptr;
  wmTimer *timer = nullptr;
  void *draw_handle = nullptr;
  eObject_VisibilityFlag visibility = eObject_VisibilityFlag(0);
  float3 origin = float3(0.0f);
  float3 normal = float3(0.0f, 0.0f, 1.0f);
  bool left_mouse_captured = false;
  bool cut_down = false;
  bool unite = false;
  bool make_instances = false;
  bool keep_positive = false;
  bool face_from_target = false;
  bool dirty = true;
  bool valid = true;
  std::string why;
  std::string plane_source = "Free";
  Vector<float3> ghost;
  double last_change = 0.0;
  SheetMirrorDrag drag = SheetMirrorDrag::None;
  float2 drag_start_mouse = float2(0.0f);
  float2 drag_center_screen = float2(0.0f);
  float2 drag_screen_normal = float2(0.0f, -1.0f);
  float3 drag_start_origin = float3(0.0f);
  float3 drag_start_normal = float3(0.0f, 0.0f, 1.0f);
  float3 drag_start_world = float3(0.0f);
  float3 drag_view_right = float3(1.0f, 0.0f, 0.0f);
  float3 drag_view_up = float3(0.0f, 1.0f, 0.0f);
  float3 drag_view_direction = float3(0.0f, 0.0f, -1.0f);
  float3 rotate_axis = float3(0.0f, 0.0f, 1.0f);
  float3 drag_start_rot_vec = float3(1.0f, 0.0f, 0.0f);
  float drag_start_angle = 0.0f;
  float world_per_pixel = 1.0f;
  bool free_plane = false;
  int free_points = 0;
  float3 free_point = float3(0.0f);
  float3 free_view_direction = float3(0.0f, 0.0f, -1.0f);
};

static constexpr double sheet_mirror_preview_delay = 0.12;

/** A plane that passes through the body's center keeps its negative side. */
static bool sheet_mirror_keep_center_side(Object *ob, const float3 &origin, const float3 &normal)
{
  float3 mn, mx;
  if (!sheet_world_bounds(ob, mn, mx)) {
    return false;
  }
  const float3 n = math::normalize(normal);
  float3 center = (mn + mx) * 0.5f;
  EdSheetMass mass{};
  if (ED_curve_sheet_mass(id_cast<Curve *>(ob->data), &mass) && mass.closed && mass.volume > 0.0) {
    center = math::transform_point(
        ob->object_to_world(),
        float3(float(mass.centroid[0]), float(mass.centroid[1]), float(mass.centroid[2])));
  }
  const float signed_distance = math::dot(center - origin, n);
  const float tolerance = std::max(math::distance(mn, mx) * 1.0e-6f, 1.0e-5f);
  return signed_distance > tolerance;
}

static void sheet_mirror_keep_side_update(SheetMirrorModal &mm)
{
  mm.keep_positive = (mm.plane_source == "Face" && mm.face_from_target) ?
                         false :
                         sheet_mirror_keep_center_side(mm.ob, mm.origin, mm.normal);
}

static float3 sheet_mirror_view_direction(const ARegion *region)
{
  const float mval[2] = {float(region->winx) * 0.5f, float(region->winy) * 0.5f};
  float origin[3], direction[3];
  ED_view3d_win_to_ray(region, mval, origin, direction);
  const float3 result = math::normalize(float3(direction));
  return math::length_squared(result) > 1.0e-12f ? result : float3(0.0f, 0.0f, -1.0f);
}

static void sheet_mirror_view_axes(const RegionView3D *rv3d, float3 &r_right, float3 &r_up)
{
  r_right = math::normalize(float3(rv3d->viewinv[0][0], rv3d->viewinv[0][1], rv3d->viewinv[0][2]));
  r_up = math::normalize(float3(rv3d->viewinv[1][0], rv3d->viewinv[1][1], rv3d->viewinv[1][2]));
  if (math::length_squared(r_right) < 1.0e-12f) {
    r_right = float3(1.0f, 0.0f, 0.0f);
  }
  if (math::length_squared(r_up) < 1.0e-12f) {
    r_up = float3(0.0f, 1.0f, 0.0f);
  }
}

/** The matrix of a world-space reflection in Blender's column-vector convention. */
static float4x4 sheet_mirror_reflection_matrix(const float3 &origin, const float3 &normal)
{
  const float3 n = math::normalize(normal);
  float4x4 matrix = float4x4::identity();
  for (int row = 0; row < 3; row++) {
    for (int col = 0; col < 3; col++) {
      matrix[row][col] -= 2.0f * n[row] * n[col];
    }
    matrix[3][row] = 2.0f * n[row] * math::dot(origin, n);
  }
  return matrix;
}

static float4x4 sheet_mirror_local_reflection_matrix(const Object *ob,
                                                     const float3 &world_origin,
                                                     const float3 &world_normal)
{
  const float4x4 &to_world = ob->object_to_world();
  return math::invert(to_world) * sheet_mirror_reflection_matrix(world_origin, world_normal) *
         to_world;
}

static void sheet_mirror_world_plane_to_local(const Object *ob,
                                              const float3 &world_origin,
                                              const float3 &world_normal,
                                              float3 &r_origin,
                                              float3 &r_normal)
{
  const float4x4 &to_world = ob->object_to_world();
  r_origin = math::transform_point(math::invert(to_world), world_origin);
  r_normal = math::normalize(math::transpose(float3x3(to_world)) * world_normal);
}

static void sheet_mirror_local_plane_to_world(const Object *ob,
                                              const float3 &local_origin,
                                              const float3 &local_normal,
                                              float3 &r_origin,
                                              float3 &r_normal)
{
  const float4x4 &to_world = ob->object_to_world();
  r_origin = math::transform_point(to_world, local_origin);
  r_normal = math::normalize(math::transpose(math::invert(float3x3(to_world))) * local_normal);
}

/** Build a closed half-space block on the side pointed to by `remove_direction`. */
static Object *sheet_mirror_halfspace_tool_new(bContext *C,
                                               Object *host,
                                               const float3 &origin,
                                               const float3 &normal,
                                               const float3 &bounds_center)
{
  float3 mn, mx;
  if (!sheet_world_bounds(host, mn, mx)) {
    return nullptr;
  }
  const float3 axis = -math::normalize(normal);
  const float3 center = bounds_center - math::dot(bounds_center - origin, axis) * axis;
  const float3 ref = (fabsf(axis.z) < 0.9f) ? float3(0.0f, 0.0f, 1.0f) : float3(1.0f, 0.0f, 0.0f);
  const float3 x = math::normalize(math::cross(ref, axis));
  const float3 y = math::cross(axis, x);
  const float reach = std::max(
      math::distance(mn, mx) * 2.0f + fabsf(math::dot(bounds_center - origin, axis)), 1.0f);
  auto corner = [&](const float sx, const float sy, const float sz) {
    return center + x * (sx * reach) + y * (sy * reach) + axis * (sz * reach);
  };
  const float3 c000 = corner(-1, -1, -1);
  const float3 c100 = corner(1, -1, -1);
  const float3 c010 = corner(-1, 1, -1);
  const float3 c110 = corner(1, 1, -1);
  const float3 c001 = corner(-1, -1, 0);
  const float3 c101 = corner(1, -1, 0);
  const float3 c011 = corner(-1, 1, 0);
  const float3 c111 = corner(1, 1, 0);

  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  Object *tool = BKE_object_add_only_object(bmain, OB_SURF, "MirrorCutPlane");
  Curve *tool_cu = BKE_curve_add(bmain, "MirrorCutPlane", OB_SURF);
  tool->data = &tool_cu->id;
  BKE_collection_object_add_from(bmain, scene, host, tool);
  const float3 quads[6][4] = {
      {c010, c110, c000, c100},
      {c001, c101, c011, c111},
      {c000, c100, c001, c101},
      {c110, c010, c111, c011},
      {c001, c011, c000, c010},
      {c100, c110, c101, c111},
  };
  for (const auto &quad : quads) {
    if (Nurb *nu = k_quad_nurb(quad[0], quad[1], quad[2], quad[3])) {
      BLI_addtail(&tool_cu->nurb, nu);
    }
  }
  sheet_rebuild(tool);
  sheet_sew(tool);
  sheet_assign_kind(tool_cu);
  return tool;
}

static Object *sheet_mirror_temp_body_new(bContext *C,
                                          Object *source,
                                          const Curve *snapshot,
                                          const char *name)
{
  Main *bmain = CTX_data_main(C);
  Object *copy = BKE_object_add_only_object(bmain, OB_SURF, name);
  Curve *copy_cu = id_cast<Curve *>(BKE_id_copy(bmain, const_cast<ID *>(&snapshot->id)));
  copy->data = &copy_cu->id;
  BKE_collection_object_add_from(bmain, CTX_data_scene(C), source, copy);
  BKE_object_apply_mat4(copy, source->object_to_world().ptr(), false, false);
  BKE_object_where_is_calc(CTX_data_ensure_evaluated_depsgraph(C), CTX_data_scene(C), copy);
  return copy;
}

static bool sheet_mirror_cut_side(bContext *C,
                                  Object *body,
                                  const float3 &origin,
                                  const float3 &normal,
                                  const bool keep_positive,
                                  Object **r_tool,
                                  const char **r_error)
{
  float3 mn, mx;
  if (!sheet_world_bounds(body, mn, mx)) {
    *r_error = "Mirror needs a nonempty solid";
    return false;
  }
  const float3 remove_direction = keep_positive ? -normal : normal;
  Object *tool = sheet_mirror_halfspace_tool_new(
      C, body, origin, remove_direction, (mn + mx) * 0.5f);
  if (tool == nullptr) {
    *r_error = "Could not build the mirror half-space cutter";
    return false;
  }
  const char *message = "Cut down mirror plane failed";
  if (ed_sheet_boolean_tool(body, tool, 1, &message) < 0) {
    *r_error = message;
    sheet_split_temporary_delete(CTX_data_main(C), tool);
    return false;
  }
  sheet_assign_kind(id_cast<Curve *>(body->data));
  *r_tool = tool;
  return true;
}

static void sheet_mirror_append_tris(Object *ob, Vector<float3> &tris)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float4x4 &to_world = ob->object_to_world();
  Vector<float3> face_tris;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    face_tris.clear();
    sheet_face_tris(cu, face, face_tris);
    for (const float3 &p : face_tris) {
      tris.append(math::transform_point(to_world, p));
    }
  }
}

static void sheet_mirror_draw_line(const uint pos, const float3 &a, const float3 &b)
{
  immVertex3fv(pos, a);
  immVertex3fv(pos, b);
}

static void sheet_mirror_draw(const bContext * /*C*/, ARegion *region, void *arg)
{
  const SheetMirrorModal &mm = *static_cast<const SheetMirrorModal *>(arg);
  const auto old_blend = GPU_blend_get();
  const auto old_depth = GPU_depth_test_get();
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_blend(GPU_BLEND_ALPHA);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  if (!mm.ghost.is_empty()) {
    immUniformColor4f(mm.valid ? 0.18f : 1.0f, mm.valid ? 0.78f : 0.24f, 1.0f, 0.24f);
    immBegin(GPU_PRIM_TRIS, uint(mm.ghost.size()));
    for (const float3 &p : mm.ghost) {
      immVertex3fv(pos, p);
    }
    immEnd();
  }

  const RegionView3D *rv3d = static_cast<const RegionView3D *>(region->regiondata);
  float3 ref = fabsf(mm.normal.z) < 0.9f ? float3(0.0f, 0.0f, 1.0f) : float3(1.0f, 0.0f, 0.0f);
  const float3 u = math::normalize(math::cross(ref, mm.normal));
  const float3 v = math::cross(mm.normal, u);
  const float extent = std::max(sheet_cut_extent(mm.ob) * 0.22f, 0.5f);
  const float handle = std::max(extent * 0.28f, 0.25f);
  const float3 corners[4] = {mm.origin - u * extent - v * extent,
                             mm.origin + u * extent - v * extent,
                             mm.origin + u * extent + v * extent,
                             mm.origin - u * extent + v * extent};
  immUniformColor4f(0.18f, 0.56f, 0.92f, 0.12f);
  immBegin(GPU_PRIM_TRIS, 6);
  immVertex3fv(pos, corners[0]);
  immVertex3fv(pos, corners[1]);
  immVertex3fv(pos, corners[2]);
  immVertex3fv(pos, corners[0]);
  immVertex3fv(pos, corners[2]);
  immVertex3fv(pos, corners[3]);
  immEnd();
  immUniformColor4f(mm.valid ? 1.0f : 1.0f, mm.valid ? 0.68f : 0.18f, 0.08f, 0.9f);
  /* Plane outline, two in-plane handles, the normal arrow and its arrowhead. */
  const uint handle_vertices = 22;
  /* Two 48-segment circles show the two in-plane rotation axes. */
  const uint rotation_vertices = rv3d != nullptr ? 192 : 0;
  immBegin(GPU_PRIM_LINES, handle_vertices + rotation_vertices);
  for (int i = 0; i < 4; i++) {
    sheet_mirror_draw_line(pos, corners[i], corners[(i + 1) % 4]);
  }
  sheet_mirror_draw_line(pos, mm.origin - u * handle * 0.35f, mm.origin + u * handle * 0.35f);
  sheet_mirror_draw_line(pos, mm.origin - v * handle * 0.35f, mm.origin + v * handle * 0.35f);
  const float3 tip = mm.origin + mm.normal * handle;
  sheet_mirror_draw_line(pos, mm.origin, tip);
  const float3 arrow_u = math::normalize(math::cross(mm.normal, ref)) * handle * 0.1f;
  const float3 arrow_v = math::cross(mm.normal, arrow_u) * 0.1f;
  sheet_mirror_draw_line(pos, tip, tip - mm.normal * handle * 0.16f + arrow_u);
  sheet_mirror_draw_line(pos, tip, tip - mm.normal * handle * 0.16f - arrow_u);
  sheet_mirror_draw_line(
      pos, tip - mm.normal * handle * 0.16f + arrow_u, tip - mm.normal * handle * 0.16f + arrow_v);
  sheet_mirror_draw_line(
      pos, tip - mm.normal * handle * 0.16f - arrow_u, tip - mm.normal * handle * 0.16f - arrow_v);
  if (rv3d != nullptr) {
    const float radius = ED_view3d_pixel_size(rv3d, mm.origin) * 37.0f;
    float3 prev_u = mm.origin + mm.normal * radius;
    float3 prev_v = prev_u;
    for (int i = 1; i <= 48; i++) {
      const float angle = 2.0f * float(M_PI) * float(i) / 48.0f;
      const float3 next_u = mm.origin + (mm.normal * cosf(angle) + v * sinf(angle)) * radius;
      const float3 next_v = mm.origin + (mm.normal * cosf(angle) + u * sinf(angle)) * radius;
      sheet_mirror_draw_line(pos, prev_u, next_u);
      sheet_mirror_draw_line(pos, prev_v, next_v);
      prev_u = next_u;
      prev_v = next_v;
    }
  }
  immEnd();
  immUnbindProgram();
  GPU_blend(old_blend);
  GPU_depth_test(old_depth);
}

static float2 sheet_mirror_project(ARegion *region, const float3 &p, bool &r_ok)
{
  float2 screen;
  r_ok = ED_view3d_project_float_global(region, p, screen, V3D_PROJ_TEST_NOP) == V3D_PROJ_RET_OK;
  return screen;
}

static float sheet_mirror_segment_distance_squared(const float2 &point,
                                                   const float2 &a,
                                                   const float2 &b)
{
  const float2 segment = b - a;
  const float length_squared = math::length_squared(segment);
  const float factor = (length_squared > 1.0e-12f) ?
                           std::clamp(math::dot(point - a, segment) / length_squared, 0.0f, 1.0f) :
                           0.0f;
  return math::distance_squared(point, a + segment * factor);
}

static bool sheet_mirror_ray_plane(ARegion *region,
                                   const float2 &mval,
                                   const float3 &origin,
                                   const float3 &normal,
                                   float3 &r_point)
{
  const float m[2] = {mval.x, mval.y};
  float ray_origin[3], ray_direction[3];
  ED_view3d_win_to_ray(region, m, ray_origin, ray_direction);
  const float3 d = math::normalize(float3(ray_direction));
  const float denom = math::dot(d, normal);
  if (fabsf(denom) < 1.0e-6f) {
    return false;
  }
  const float t = math::dot(origin - float3(ray_origin), normal) / denom;
  r_point = float3(ray_origin) + d * t;
  return true;
}

static bool sheet_mirror_pick(bContext *C,
                              SheetMirrorModal &mm,
                              const float2 &mval,
                              float3 &r_point,
                              float3 &r_normal,
                              Object **r_picked_object)
{
  const float m[2] = {mval.x, mval.y};
  float origin[3], direction[3];
  ED_view3d_win_to_ray(mm.region, m, origin, direction);
  float best_t = 1.0e30f;
  bool found = false;
  float3 best_point(0.0f), best_normal(0.0f, 0.0f, 1.0f);
  Object *best_object = nullptr;
  auto test_object = [&](Object *candidate) {
    if (candidate == nullptr || candidate->type != OB_SURF || candidate->data == nullptr) {
      return;
    }
    SheetFaceHit hit;
    if (ed_sheet_ray_face(candidate, origin, direction, &hit) && hit.t >= 0.0f && hit.t < best_t) {
      best_t = hit.t;
      best_point = float3(hit.co);
      best_normal = float3(hit.normal);
      best_object = candidate;
      found = true;
    }
  };
  /* The source stays pickable while its committed object is hidden for a Boolean preview. */
  test_object(mm.ob);
  CTX_DATA_BEGIN (C, Object *, candidate, visible_objects) {
    if (candidate != mm.ob) {
      test_object(candidate);
    }
  }
  CTX_DATA_END;
  if (!found) {
    return false;
  }
  r_point = best_point;
  r_normal = best_normal;
  if (r_picked_object != nullptr) {
    *r_picked_object = best_object;
  }
  return true;
}

static bool sheet_mirror_cursor_point(bContext *C,
                                      SheetMirrorModal &mm,
                                      const float2 &mval,
                                      const float3 &view_direction,
                                      float3 &r_point)
{
  float3 hit_normal;
  if (sheet_mirror_pick(C, mm, mval, r_point, hit_normal, nullptr)) {
    return true;
  }
  return sheet_mirror_ray_plane(mm.region, mval, mm.origin, view_direction, r_point);
}

static void sheet_mirror_rna_sync(SheetMirrorModal &mm, wmOperator *op)
{
  RNA_float_set_array(op->ptr, "origin", mm.origin);
  RNA_float_set_array(op->ptr, "normal", mm.normal);
  RNA_boolean_set(op->ptr, "world_space", true);
  RNA_boolean_set(op->ptr, "cut_down", mm.cut_down);
  RNA_boolean_set(op->ptr, "union", mm.unite);
  RNA_boolean_set(op->ptr, "make_instances", mm.make_instances);
}

static void sheet_mirror_status(bContext *C, wmOperator *op)
{
  const SheetMirrorModal &mm = *static_cast<const SheetMirrorModal *>(op->customdata);
  std::string text = IFACE_("Mirror");
  text += fmt::format("   {}: {}   {}: {}   {}: {}",
                      IFACE_("Cut down"),
                      mm.cut_down ? IFACE_("On") : IFACE_("Off"),
                      IFACE_("Union"),
                      mm.unite ? IFACE_("On") : IFACE_("Off"),
                      IFACE_("Instances"),
                      mm.make_instances ? IFACE_("On") : IFACE_("Off"));
  if (mm.free_plane) {
    text += fmt::format(
        "   {}",
        IFACE_(mm.free_points == 0 ? "Free plane: first point" : "Free plane: second point"));
  }
  text += fmt::format("   {}: {}", IFACE_("Plane"), IFACE_(mm.plane_source.c_str()));
  if (!mm.valid && !mm.why.empty()) {
    text += fmt::format("   {}", IFACE_(mm.why.c_str()));
  }
  ED_area_status_text(CTX_wm_area(C), text.c_str());
  WorkspaceStatus status(C);
  status.item(IFACE_("Place or pick plane"), ICON_MOUSE_LMB);
  status.item(IFACE_("Navigate View"), ICON_MOUSE_MMB);
  status.item(IFACE_("Confirm"), ICON_EVENT_RETURN, ICON_MOUSE_RMB);
  status.item(IFACE_("Cancel"), ICON_EVENT_ESC);
  status.item(IFACE_("Free Plane"), ICON_EVENT_F);
  status.item(IFACE_("World X/Y/Z"), ICON_EVENT_X);
  status.item_bool(IFACE_("Cut down"), mm.cut_down, ICON_EVENT_C);
  status.item_bool(IFACE_("Union"), mm.unite, ICON_EVENT_Q);
  status.item_bool(IFACE_("Instances"), mm.make_instances, ICON_EVENT_I);
}

static void sheet_mirror_changed(bContext *C, wmOperator *op)
{
  SheetMirrorModal &mm = *static_cast<SheetMirrorModal *>(op->customdata);
  if (mm.unite) {
    mm.make_instances = false;
  }
  sheet_mirror_keep_side_update(mm);
  mm.dirty = true;
  mm.valid = true;
  mm.why.clear();
  mm.ghost.clear();
  mm.last_change = BLI_time_now_seconds();
  mm.ob->visibility_flag = mm.visibility;
  if (mm.cut_down || mm.unite) {
    mm.ob->visibility_flag |= OB_HIDE_VIEWPORT;
  }
  DEG_id_tag_update(&mm.ob->id, ID_RECALC_SYNC_TO_EVAL);
  sheet_mirror_rna_sync(mm, op);
  sheet_tag(C, mm.ob);
  ED_region_tag_redraw(mm.region);
  sheet_mirror_status(C, op);
}

/** Solve on temporary copies, keeping the selected body untouched until confirmation. */
static void sheet_mirror_preview(bContext *C, wmOperator *op)
{
  SheetMirrorModal &mm = *static_cast<SheetMirrorModal *>(op->customdata);
  mm.ghost.clear();
  mm.valid = true;
  mm.why.clear();
  float3 local_origin, local_normal;
  sheet_mirror_world_plane_to_local(mm.ob, mm.origin, mm.normal, local_origin, local_normal);
  Object *base = sheet_mirror_temp_body_new(C, mm.ob, mm.original, "MirrorPreview");
  Object *cut_tool = nullptr;
  Object *image = nullptr;
  bool ok = base != nullptr;
  const char *error = "Mirror preview failed";
  if (ok && mm.cut_down) {
    ok = sheet_mirror_cut_side(C, base, mm.origin, mm.normal, mm.keep_positive, &cut_tool, &error);
  }
  if (ok && mm.unite) {
    sheet_op::Body body = sheet_op::body_of(base);
    sheet_op::MirrorParams params;
    params.origin = local_origin;
    params.normal = local_normal;
    params.unite = true;
    params.cut_down = mm.cut_down;
    params.use_data_transform = true;
    params.data_transform = sheet_mirror_local_reflection_matrix(base, mm.origin, mm.normal);
    const sheet_op::Result result = sheet_op::mirror(
        body, sheet_op::tool_of(base), params, sheet_op::Context{});
    ok = result.ok;
    if (!ok) {
      mm.why = result.why;
    }
    else {
      sheet_mirror_append_tris(base, mm.ghost);
    }
  }
  else if (ok) {
    if (mm.cut_down) {
      sheet_mirror_append_tris(base, mm.ghost);
    }
    if (mm.make_instances) {
      const float4x4 reflected = sheet_mirror_reflection_matrix(mm.origin, mm.normal) *
                                 mm.ob->object_to_world();
      const float4x4 &to_world = reflected;
      Curve *cu = id_cast<Curve *>(base->data);
      Vector<float3> face_tris;
      for (const CurveSheetFace &face : cu->sheet_faces) {
        face_tris.clear();
        sheet_face_tris(cu, face, face_tris);
        for (const float3 &p : face_tris) {
          mm.ghost.append(math::transform_point(to_world, p));
        }
      }
    }
    else {
      image = sheet_mirror_temp_body_new(
          C, base, id_cast<Curve *>(base->data), "MirrorImagePreview");
      ok = image != nullptr;
      if (ok) {
        k_transform_curve(id_cast<Curve *>(image->data),
                          sheet_mirror_local_reflection_matrix(base, mm.origin, mm.normal));
        sheet_rebuild(image);
        sheet_assign_kind(id_cast<Curve *>(image->data));
        sheet_mirror_append_tris(image, mm.ghost);
      }
    }
  }
  if (!ok) {
    mm.ghost.clear();
    mm.valid = false;
    if (mm.why.empty()) {
      mm.why = error != nullptr ? error : "Mirror preview failed";
    }
  }
  if (image != nullptr) {
    sheet_split_temporary_delete(CTX_data_main(C), image);
  }
  if (cut_tool != nullptr) {
    sheet_split_temporary_delete(CTX_data_main(C), cut_tool);
  }
  if (base != nullptr) {
    sheet_split_temporary_delete(CTX_data_main(C), base);
  }
  mm.dirty = false;
  sheet_tag(C, mm.ob);
  ED_region_tag_redraw(mm.region);
  sheet_mirror_status(C, op);
}

static void sheet_mirror_end(bContext *C, wmOperator *op)
{
  SheetMirrorModal *mm = static_cast<SheetMirrorModal *>(op->customdata);
  if (mm == nullptr) {
    return;
  }
  if (mm->ob != nullptr) {
    mm->ob->visibility_flag = mm->visibility;
    DEG_id_tag_update(&mm->ob->id, ID_RECALC_SYNC_TO_EVAL);
    sheet_tag(C, mm->ob);
  }
  if (mm->draw_handle != nullptr && mm->region != nullptr) {
    ED_region_draw_cb_exit(mm->region->runtime->type, mm->draw_handle);
    ED_region_tag_redraw(mm->region);
  }
  if (mm->timer != nullptr) {
    WM_event_timer_remove(CTX_wm_manager(C), CTX_wm_window(C), mm->timer);
  }
  if (mm->original != nullptr) {
    BKE_id_free(nullptr, mm->original);
  }
  ED_area_status_text(CTX_wm_area(C), nullptr);
  ED_workspace_status_text(C, nullptr);
  MEM_delete(mm);
  op->customdata = nullptr;
}

static void sheet_mirror_instance_transform(bContext *C,
                                            Object *instance,
                                            Object *source,
                                            const float3 &world_origin,
                                            const float3 &world_normal)
{
  if (instance->parent != source) {
    if (instance->parent != nullptr) {
      id_us_min(&instance->parent->id);
    }
    instance->parent = source;
    id_us_plus(&source->id);
  }
  instance->partype = PAROBJECT;
  instance->parsubstr[0] = '\0';
  zero_v3(instance->loc);
  zero_v3(instance->rot);
  copy_v3_fl(instance->scale, 1.0f);
  const float4x4 source_world = source->object_to_world();
  const float4x4 reflection = sheet_mirror_reflection_matrix(world_origin, world_normal);
  const float4x4 local_reflection = math::invert(source_world) * reflection * source_world;
  copy_m4_m4(instance->parentinv, local_reflection.ptr());
  DEG_relations_tag_update(CTX_data_main(C));
  BKE_object_where_is_calc(CTX_data_ensure_evaluated_depsgraph(C), CTX_data_scene(C), instance);
  DEG_id_tag_update(&instance->id, ID_RECALC_TRANSFORM | ID_RECALC_SYNC_TO_EVAL);
}

static bool sheet_mirror_instance_create(bContext *C,
                                         Object *source,
                                         const float3 &world_origin,
                                         const float3 &world_normal,
                                         Object **r_instance)
{
  Main *bmain = CTX_data_main(C);
  Object *instance = BKE_object_add_only_object(bmain, OB_SURF, source->id.name + 2);
  if (instance == nullptr) {
    return false;
  }
  instance->data = source->data;
  id_us_plus(static_cast<ID *>(instance->data));
  BKE_collection_object_add_from(bmain, CTX_data_scene(C), source, instance);
  sheet_mirror_instance_transform(C, instance, source, world_origin, world_normal);
  instance->visibility_flag = source->visibility_flag & ~OB_HIDE_VIEWPORT;
  *r_instance = instance;
  return true;
}

static wmOperatorStatus sheet_mirror_commit(bContext *C,
                                            wmOperator *op,
                                            Object *ob,
                                            Curve *snapshot,
                                            const float3 &world_origin,
                                            const float3 &world_normal,
                                            const float3 &local_origin,
                                            const float3 &local_normal,
                                            const bool cut_down,
                                            const bool keep_positive,
                                            const bool unite,
                                            const bool make_instances,
                                            const bool world_space)
{
  const char *error = "Mirror failed";
  Object *cut_tool = nullptr;
  Object *result_ob = nullptr;
  if (unite && make_instances) {
    BKE_report(op->reports, RPT_ERROR, "Make Instances cannot be combined with Union halves");
    return OPERATOR_CANCELLED;
  }
  if (cut_down &&
      !sheet_mirror_cut_side(C, ob, world_origin, world_normal, keep_positive, &cut_tool, &error))
  {
    sheet_restore(ob, snapshot);
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }

  if (unite) {
    sheet_op::Body body = sheet_op::body_of(ob);
    sheet_op::MirrorParams params;
    params.origin = local_origin;
    params.normal = local_normal;
    params.unite = true;
    params.cut_down = cut_down;
    if (world_space) {
      params.use_data_transform = true;
      params.data_transform = sheet_mirror_local_reflection_matrix(ob, world_origin, world_normal);
    }
    const sheet_op::Result mirrored = sheet_op::mirror(
        body, sheet_op::tool_of(ob), params, sheet_op::Context{});
    if (!mirrored.ok) {
      sheet_restore(ob, snapshot);
      if (cut_tool != nullptr) {
        sheet_split_temporary_delete(CTX_data_main(C), cut_tool);
      }
      sheet_tag(C, ob);
      BKE_report(op->reports, RPT_ERROR, mirrored.why.c_str());
      return OPERATOR_CANCELLED;
    }
    result_ob = ob;
  }
  else if (make_instances) {
    if (!sheet_mirror_instance_create(C, ob, world_origin, world_normal, &result_ob)) {
      sheet_restore(ob, snapshot);
      if (cut_tool != nullptr) {
        sheet_split_temporary_delete(CTX_data_main(C), cut_tool);
      }
      sheet_tag(C, ob);
      BKE_report(op->reports, RPT_ERROR, "Could not create the mirror instance");
      return OPERATOR_CANCELLED;
    }
  }
  else {
    result_ob = sheet_mirror_temp_body_new(C, ob, id_cast<Curve *>(ob->data), ob->id.name + 2);
    if (result_ob == nullptr) {
      sheet_restore(ob, snapshot);
      if (cut_tool != nullptr) {
        sheet_split_temporary_delete(CTX_data_main(C), cut_tool);
      }
      BKE_report(op->reports, RPT_ERROR, "Could not create the reflected body");
      return OPERATOR_CANCELLED;
    }
    if (world_space) {
      k_transform_curve(id_cast<Curve *>(result_ob->data),
                        sheet_mirror_local_reflection_matrix(ob, world_origin, world_normal));
    }
    else {
      k_reflect_curve(
          id_cast<Curve *>(result_ob->data), local_origin, math::normalize(local_normal));
    }
    sheet_rebuild(result_ob);
    sheet_assign_kind(id_cast<Curve *>(result_ob->data));
  }

  if (!sheet_validate(ob, unite ? "mirror.commit" : "mirror.source") ||
      (!unite && !sheet_validate(result_ob, "mirror.copy")))
  {
    sheet_restore(ob, snapshot);
    if (result_ob != nullptr && result_ob != ob) {
      sheet_split_temporary_delete(CTX_data_main(C), result_ob);
    }
    if (cut_tool != nullptr) {
      sheet_split_temporary_delete(CTX_data_main(C), cut_tool);
    }
    sheet_tag(C, ob);
    BKE_report(op->reports, RPT_ERROR, "Mirror result did not pass the Sheet audit");
    return OPERATOR_CANCELLED;
  }

  if (cut_down || unite) {
    /* Destructive history starts from this exact pre-operation body. */
    ed_curve_history_base_capture(C, ob, snapshot);
  }
  if (cut_down && cut_tool != nullptr) {
    Vector<Object *> tools = {cut_tool};
    if (!ed_curve_history_append_sheet_boolean(
            C, ob, tools, 1, sheet_tol_of(id_cast<Curve *>(ob->data)), nullptr, false))
    {
      sheet_restore(ob, snapshot);
      if (result_ob != ob) {
        sheet_split_temporary_delete(CTX_data_main(C), result_ob);
      }
      sheet_split_temporary_delete(CTX_data_main(C), cut_tool);
      sheet_tag(C, ob);
      BKE_report(op->reports, RPT_ERROR, "Could not record the mirror plane cut in history");
      return OPERATOR_CANCELLED;
    }
    cut_tool->visibility_flag |= OB_HIDE_VIEWPORT;
    DEG_id_tag_update(&cut_tool->id, ID_RECALC_SYNC_TO_EVAL);
  }
  const float3 history_origin = world_space ? world_origin : local_origin;
  const float3 history_normal = world_space ? world_normal : local_normal;
  const float stored_origin[3] = {history_origin.x, history_origin.y, history_origin.z};
  const float stored_normal[3] = {history_normal.x, history_normal.y, history_normal.z};
  if (!ed_curve_history_append_sheet_mirror(C,
                                            result_ob,
                                            ob,
                                            stored_origin,
                                            stored_normal,
                                            unite,
                                            cut_down,
                                            make_instances,
                                            world_space))
  {
    /* All objects and inputs are local and have already passed the same checks as the history
     * append helper. Keep the committed geometry if a future history backend refuses this step. */
    BKE_report(op->reports, RPT_WARNING, "Mirror finished without a construction history step");
  }
  sheet_tag(C, ob);
  sheet_tag(C, result_ob);
  if (result_ob != ob) {
    ViewLayer *view_layer = CTX_data_view_layer(C);
    if (Base *base = BKE_view_layer_base_find(view_layer, result_ob)) {
      BKE_view_layer_base_select_and_set_active(view_layer, base);
    }
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_mirror_execute(bContext *C, wmOperator *op)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  KProfile profile("mirror");
  const char *error = "Mirror failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &error) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }
  float origin_v[3], normal_v[3];
  RNA_float_get_array(op->ptr, "origin", origin_v);
  RNA_float_get_array(op->ptr, "normal", normal_v);
  float3 origin(origin_v), normal(normal_v);
  if (math::length_squared(normal) < 1.0e-12f) {
    BKE_report(op->reports, RPT_ERROR, "Mirror needs a plane normal");
    return OPERATOR_CANCELLED;
  }
  float3 world_origin, world_normal;
  float3 local_origin, local_normal;
  const bool world_space = RNA_boolean_get(op->ptr, "world_space");
  if (world_space) {
    world_origin = origin;
    world_normal = math::normalize(normal);
    sheet_mirror_world_plane_to_local(ob, world_origin, world_normal, local_origin, local_normal);
  }
  else {
    local_origin = origin;
    local_normal = math::normalize(normal);
    sheet_mirror_local_plane_to_world(ob, local_origin, local_normal, world_origin, world_normal);
  }
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not save the body before mirroring");
    return OPERATOR_CANCELLED;
  }
  const wmOperatorStatus status = sheet_mirror_commit(
      C,
      op,
      ob,
      snapshot,
      world_origin,
      world_normal,
      local_origin,
      local_normal,
      RNA_boolean_get(op->ptr, "cut_down"),
      sheet_mirror_keep_center_side(ob, world_origin, world_normal),
      RNA_boolean_get(op->ptr, "union"),
      RNA_boolean_get(op->ptr, "make_instances"),
      world_space);
  BKE_id_free(nullptr, snapshot);
  profile.ok = status == OPERATOR_FINISHED;
  return status;
}

static void sheet_mirror_ui(bContext * /*C*/, wmOperator *op)
{
  ui::Layout *layout = op->layout;
  layout->use_property_split_set(true);
  layout->use_property_decorate_set(false);
  layout->prop(op->ptr, "cut_down", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  layout->prop(op->ptr, "union", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  layout->active_set(!RNA_boolean_get(op->ptr, "union"));
  layout->prop(op->ptr, "make_instances", UI_ITEM_NONE, std::nullopt, ICON_NONE);
}

static wmOperatorStatus sheet_mirror_confirm_invoke(bContext *C,
                                                    wmOperator *op,
                                                    const wmEvent * /*event*/)
{
  return WM_operator_props_dialog_popup(C, op, 360, IFACE_("Mirror Solid"), IFACE_("Apply"));
}

static wmOperatorStatus sheet_mirror_confirm(bContext *C, wmOperator *op)
{
  SheetMirrorModal &mm = *static_cast<SheetMirrorModal *>(op->customdata);
  if (mm.dirty) {
    sheet_mirror_preview(C, op);
  }
  if (!mm.valid) {
    const std::string error = mm.why;
    sheet_mirror_end(C, op);
    BKE_report(op->reports, RPT_ERROR, error.c_str());
    return OPERATOR_CANCELLED;
  }
  sheet_mirror_rna_sync(mm, op);
  wmOperatorType *confirm_type = WM_operatortype_find("SURFACE_OT_sheet_mirror_confirm", false);
  if (confirm_type == nullptr) {
    sheet_mirror_end(C, op);
    BKE_report(op->reports, RPT_ERROR, "Could not open the Mirror confirmation dialog");
    return OPERATOR_CANCELLED;
  }
  const wmOperatorStatus confirm_status = WM_operator_name_call_ptr(
      C, confirm_type, wm::OpCallContext::InvokeDefault, op->ptr, nullptr);
  sheet_mirror_end(C, op);
  if ((confirm_status & OPERATOR_RUNNING_MODAL) == 0) {
    BKE_report(op->reports, RPT_ERROR, "Could not open the Mirror confirmation dialog");
  }
  return OPERATOR_CANCELLED;
}

static wmOperatorStatus sheet_mirror_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (const auto status = sheet_node_command(C, op)) {
    return *status;
  }
  const char *error = "Mirror failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &error) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, error);
    return OPERATOR_CANCELLED;
  }
  ARegion *region = CTX_wm_region(C);
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (event == nullptr || region == nullptr || rv3d == nullptr) {
    return sheet_mirror_execute(C, op);
  }
  Curve *original = sheet_snapshot(ob);
  if (original == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not save the body before mirroring");
    return OPERATOR_CANCELLED;
  }
  SheetMirrorModal *mm = MEM_new<SheetMirrorModal>(__func__);
  op->customdata = mm;
  mm->ob = ob;
  mm->original = original;
  mm->region = region;
  mm->visibility = ob->visibility_flag;
  mm->cut_down = RNA_boolean_get(op->ptr, "cut_down");
  mm->unite = RNA_boolean_get(op->ptr, "union");
  mm->make_instances = RNA_boolean_get(op->ptr, "make_instances") && !mm->unite;
  float3 mn, mx;
  if (!sheet_world_bounds(ob, mn, mx)) {
    sheet_mirror_end(C, op);
    BKE_report(op->reports, RPT_ERROR, "Mirror needs a nonempty solid");
    return OPERATOR_CANCELLED;
  }
  const bool has_origin = RNA_struct_property_is_set(op->ptr, "origin");
  const bool has_normal = RNA_struct_property_is_set(op->ptr, "normal");
  const bool world_space = RNA_boolean_get(op->ptr, "world_space");
  float origin_v[3], normal_v[3];
  RNA_float_get_array(op->ptr, "origin", origin_v);
  RNA_float_get_array(op->ptr, "normal", normal_v);
  if (has_origin) {
    mm->origin = world_space ? float3(origin_v) :
                               math::transform_point(ob->object_to_world(), float3(origin_v));
  }
  else {
    mm->origin = (mn + mx) * 0.5f;
  }
  if (has_normal && math::length_squared(float3(normal_v)) > 1.0e-12f) {
    const float3 local_n = math::normalize(float3(normal_v));
    mm->normal = world_space ?
                     local_n :
                     math::normalize(
                         math::transpose(math::invert(float3x3(ob->object_to_world()))) * local_n);
  }
  else {
    mm->normal = sheet_mirror_view_direction(region);
  }
  mm->plane_source = has_origin && has_normal ? "Plane" : "View";
  sheet_mirror_keep_side_update(*mm);
  mm->timer = WM_event_timer_add(CTX_wm_manager(C), CTX_wm_window(C), TIMER, 0.05);
  mm->draw_handle = ED_region_draw_cb_activate(
      region->runtime->type, sheet_mirror_draw, mm, REGION_DRAW_POST_VIEW);
  mm->last_change = BLI_time_now_seconds();
  sheet_mirror_rna_sync(*mm, op);
  sheet_mirror_preview(C, op);
  sheet_mirror_status(C, op);
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static void sheet_mirror_drag_begin(bContext *C, wmOperator *op, const float2 &mval)
{
  SheetMirrorModal &mm = *static_cast<SheetMirrorModal *>(op->customdata);
  ARegion *region = mm.region;
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  float3 right, up;
  sheet_mirror_view_axes(rv3d, right, up);
  const float3 view_direction = sheet_mirror_view_direction(region);
  const float world_per_pixel = std::max(ED_view3d_pixel_size(rv3d, mm.origin), 1.0e-6f);
  const float handle = std::max(sheet_cut_extent(mm.ob) * 0.22f * 0.28f, 0.25f);
  bool projected = false;
  const float2 center = sheet_mirror_project(region, mm.origin, projected);
  bool tip_projected = false;
  const float2 tip = sheet_mirror_project(region, mm.origin + mm.normal * handle, tip_projected);
  mm.drag = SheetMirrorDrag::None;
  mm.drag_start_mouse = mval;
  mm.drag_center_screen = center;
  mm.drag_start_origin = mm.origin;
  mm.drag_start_normal = mm.normal;
  mm.drag_view_right = right;
  mm.drag_view_up = up;
  mm.drag_view_direction = view_direction;
  mm.world_per_pixel = world_per_pixel;
  if (!projected) {
    return;
  }
  if (tip_projected && math::distance_squared(mval, tip) <= 13.0f * 13.0f) {
    mm.drag = SheetMirrorDrag::Normal;
    const float2 projected_normal = tip - center;
    if (math::length_squared(projected_normal) > 1.0e-8f) {
      mm.drag_screen_normal = math::normalize(projected_normal);
    }
  }
  else if (math::distance_squared(mval, center) <= 14.0f * 14.0f) {
    mm.drag = SheetMirrorDrag::Plane;
    sheet_mirror_ray_plane(region, mval, mm.origin, view_direction, mm.drag_start_world);
  }
  else {
    const float3 ref = fabsf(mm.normal.z) < 0.9f ? float3(0.0f, 0.0f, 1.0f) :
                                                   float3(1.0f, 0.0f, 0.0f);
    const float3 u = math::normalize(math::cross(ref, mm.normal));
    const float3 v = math::cross(mm.normal, u);
    const float radius = ED_view3d_pixel_size(rv3d, mm.origin) * 37.0f;
    float best_distance = 9.0f * 9.0f;
    int best_axis = -1;
    for (int ring = 0; ring < 2; ring++) {
      const float3 axis = ring == 0 ? u : v;
      const float3 tangent = ring == 0 ? v : u;
      float3 previous = mm.origin + mm.normal * radius;
      bool previous_ok = false;
      float2 previous_screen = sheet_mirror_project(region, previous, previous_ok);
      if (!previous_ok) {
        continue;
      }
      for (int i = 1; i <= 48; i++) {
        const float angle = 2.0f * float(M_PI) * float(i) / 48.0f;
        const float3 next = mm.origin + (mm.normal * cosf(angle) + tangent * sinf(angle)) * radius;
        bool next_ok = false;
        const float2 next_screen = sheet_mirror_project(region, next, next_ok);
        if (next_ok) {
          const float distance = sheet_mirror_segment_distance_squared(
              mval, previous_screen, next_screen);
          if (distance < best_distance) {
            best_distance = distance;
            best_axis = ring;
          }
        }
        previous = next;
        previous_screen = next_screen;
        previous_ok = next_ok;
        if (!previous_ok) {
          break;
        }
      }
      (void)axis;
    }
    if (best_axis >= 0) {
      mm.drag = best_axis == 0 ? SheetMirrorDrag::RotateHorizontal :
                                 SheetMirrorDrag::RotateVertical;
      mm.rotate_axis = math::normalize(best_axis == 0 ? u : v);
      float3 start_point;
      if (sheet_mirror_ray_plane(region, mval, mm.origin, mm.rotate_axis, start_point)) {
        mm.drag_start_rot_vec = math::normalize(
            start_point - mm.origin -
            mm.rotate_axis * math::dot(start_point - mm.origin, mm.rotate_axis));
      }
      else {
        mm.drag_start_rot_vec = mm.drag_start_normal;
      }
      mm.drag_start_angle = atan2f(mval.y - center.y, mval.x - center.x);
    }
  }
}

static void sheet_mirror_drag_update(bContext *C, wmOperator *op, const float2 &mval)
{
  SheetMirrorModal &mm = *static_cast<SheetMirrorModal *>(op->customdata);
  if (mm.drag == SheetMirrorDrag::None) {
    return;
  }
  if (mm.drag == SheetMirrorDrag::Plane) {
    float3 point;
    if (sheet_mirror_ray_plane(
            mm.region, mval, mm.drag_start_origin, mm.drag_view_direction, point))
    {
      mm.origin = mm.drag_start_origin + point - mm.drag_start_world;
    }
    else {
      const float2 delta = mval - mm.drag_start_mouse;
      mm.origin = mm.drag_start_origin +
                  (mm.drag_view_right * delta.x - mm.drag_view_up * delta.y) * mm.world_per_pixel;
    }
    mm.plane_source = "Gizmo";
  }
  else if (mm.drag == SheetMirrorDrag::Normal) {
    const float distance = math::dot(mval - mm.drag_start_mouse, mm.drag_screen_normal) *
                           mm.world_per_pixel;
    mm.origin = mm.drag_start_origin + mm.drag_start_normal * distance;
    mm.plane_source = "Gizmo";
  }
  else {
    float rotation = 0.0f;
    float3 point;
    bool used_world_angle = false;
    if (sheet_mirror_ray_plane(mm.region, mval, mm.drag_start_origin, mm.rotate_axis, point)) {
      float3 current = point - mm.drag_start_origin;
      current -= mm.rotate_axis * math::dot(current, mm.rotate_axis);
      if (math::length_squared(current) > 1.0e-12f &&
          math::length_squared(mm.drag_start_rot_vec) > 1.0e-12f)
      {
        current = math::normalize(current);
        rotation = atan2f(math::dot(mm.rotate_axis, math::cross(mm.drag_start_rot_vec, current)),
                          math::dot(mm.drag_start_rot_vec, current));
        used_world_angle = true;
      }
    }
    if (!used_world_angle) {
      const float2 delta = mval - mm.drag_center_screen;
      rotation = atan2f(delta.y, delta.x) - mm.drag_start_angle;
      while (rotation > M_PI) {
        rotation -= 2.0f * M_PI;
      }
      while (rotation < -M_PI) {
        rotation += 2.0f * M_PI;
      }
    }
    const float3 axis = mm.rotate_axis;
    const float3 n = mm.drag_start_normal;
    mm.normal = math::normalize(n * cosf(rotation) + math::cross(axis, n) * sinf(rotation) +
                                axis * (math::dot(axis, n) * (1.0f - cosf(rotation))));
    mm.plane_source = "Gizmo";
  }
  sheet_mirror_changed(C, op);
}

static void sheet_mirror_set_axis(SheetMirrorModal &mm, const int axis, const bool negative)
{
  float3 mn, mx;
  if (!sheet_world_bounds(mm.ob, mn, mx)) {
    return;
  }
  mm.origin = (mn + mx) * 0.5f;
  mm.normal = float3(0.0f);
  mm.normal[axis] = negative ? -1.0f : 1.0f;
  mm.origin[axis] = negative ? mn[axis] : mx[axis];
  mm.face_from_target = false;
  mm.plane_source = negative ? "World -Axis" : "World +Axis";
  sheet_mirror_keep_side_update(mm);
}

static wmOperatorStatus sheet_mirror_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  SheetMirrorModal &mm = *static_cast<SheetMirrorModal *>(op->customdata);
  const float2 mval(float(event->mval[0]), float(event->mval[1]));
  const bool no_primary_modifiers = (event->modifier & (KM_CTRL | KM_ALT | KM_OSKEY)) == 0;
  if (event->type == TIMER && event->customdata == mm.timer) {
    if (mm.dirty && BLI_time_now_seconds() - mm.last_change >= sheet_mirror_preview_delay) {
      sheet_mirror_preview(C, op);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == MOUSEMOVE) {
    if (mm.drag != SheetMirrorDrag::None) {
      sheet_mirror_drag_update(C, op, mval);
      return OPERATOR_RUNNING_MODAL;
    }
    return mm.left_mouse_captured ? OPERATOR_RUNNING_MODAL : OPERATOR_PASS_THROUGH;
  }
  if (event->type == LEFTMOUSE) {
    if (event->val == KM_RELEASE) {
      if (mm.left_mouse_captured) {
        mm.left_mouse_captured = false;
        mm.drag = SheetMirrorDrag::None;
        return OPERATOR_RUNNING_MODAL;
      }
      return OPERATOR_PASS_THROUGH;
    }
    if (event->val == KM_PRESS) {
      if (!mm.free_plane) {
        sheet_mirror_drag_begin(C, op, mval);
        if (mm.drag != SheetMirrorDrag::None) {
          mm.left_mouse_captured = true;
          return OPERATOR_RUNNING_MODAL;
        }
      }
      float3 point, normal;
      if (mm.free_plane) {
        if (!sheet_mirror_cursor_point(C, mm, mval, mm.free_view_direction, point)) {
          return OPERATOR_PASS_THROUGH;
        }
        if (mm.free_points == 0) {
          mm.free_point = point;
          mm.free_points = 1;
        }
        else {
          float3 line = point - mm.free_point;
          float3 plane_normal = math::cross(line, mm.free_view_direction);
          if (math::length_squared(plane_normal) < 1.0e-10f) {
            float3 right, up;
            sheet_mirror_view_axes(CTX_wm_region_view3d(C), right, up);
            plane_normal = math::cross(line, right);
            if (math::length_squared(plane_normal) < 1.0e-10f) {
              plane_normal = math::cross(line, up);
            }
          }
          if (math::length_squared(plane_normal) > 1.0e-10f) {
            mm.origin = mm.free_point;
            mm.normal = math::normalize(plane_normal);
            mm.plane_source = "Free";
            mm.face_from_target = false;
          }
          mm.free_points = 0;
          mm.free_plane = false;
        }
        mm.left_mouse_captured = true;
        sheet_mirror_changed(C, op);
        return OPERATOR_RUNNING_MODAL;
      }
      Object *picked_object = nullptr;
      if (sheet_mirror_pick(C, mm, mval, point, normal, &picked_object)) {
        mm.origin = point;
        mm.normal = math::normalize(normal);
        mm.face_from_target = picked_object == mm.ob;
        mm.plane_source = "Face";
        mm.left_mouse_captured = true;
        sheet_mirror_changed(C, op);
        return OPERATOR_RUNNING_MODAL;
      }
      return OPERATOR_PASS_THROUGH;
    }
  }
  if (event->val == KM_PRESS && event->type == EVT_ESCKEY) {
    sheet_mirror_end(C, op);
    return OPERATOR_CANCELLED;
  }
  if (event->val == KM_PRESS && ELEM(event->type, EVT_RETKEY, EVT_PADENTER, RIGHTMOUSE)) {
    return sheet_mirror_confirm(C, op);
  }
  if (no_primary_modifiers && event->val == KM_PRESS && event->type == EVT_FKEY) {
    mm.free_plane = true;
    mm.free_points = 0;
    mm.free_view_direction = sheet_mirror_view_direction(mm.region);
    mm.plane_source = "Free";
    mm.face_from_target = false;
    sheet_mirror_status(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (no_primary_modifiers && event->val == KM_PRESS &&
      ELEM(event->type, EVT_XKEY, EVT_YKEY, EVT_ZKEY))
  {
    const int axis = event->type == EVT_XKEY ? 0 : (event->type == EVT_YKEY ? 1 : 2);
    sheet_mirror_set_axis(mm, axis, (event->modifier & KM_SHIFT) != 0);
    sheet_mirror_changed(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (no_primary_modifiers && event->val == KM_PRESS && event->type == EVT_CKEY) {
    mm.cut_down = !mm.cut_down;
    sheet_mirror_changed(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (no_primary_modifiers && event->val == KM_PRESS && event->type == EVT_QKEY) {
    mm.unite = !mm.unite;
    if (mm.unite) {
      mm.make_instances = false;
    }
    sheet_mirror_changed(C, op);
    return OPERATOR_RUNNING_MODAL;
  }
  if (no_primary_modifiers && event->val == KM_PRESS && event->type == EVT_IKEY) {
    if (!mm.unite) {
      mm.make_instances = !mm.make_instances;
      sheet_mirror_changed(C, op);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  return OPERATOR_PASS_THROUGH;
}
static void sheet_mirror_cancel(bContext *C, wmOperator *op)
{
  sheet_mirror_end(C, op);
}

static wmOperatorStatus sheet_mirror_instance_history(bContext *C,
                                                      wmOperator * /*op*/,
                                                      CurveHistStep * /*step*/,
                                                      Object *result,
                                                      Object *source,
                                                      const sheet_op::MirrorParams &params)
{
  if (result == source || result->data == nullptr || source->data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  float3 world_origin, world_normal;
  if (params.world_space) {
    world_origin = params.origin;
    world_normal = params.normal;
  }
  else {
    sheet_mirror_local_plane_to_world(
        source, params.origin, params.normal, world_origin, world_normal);
  }
  sheet_mirror_instance_transform(C, result, source, world_origin, world_normal);
  return OPERATOR_FINISHED;
}
