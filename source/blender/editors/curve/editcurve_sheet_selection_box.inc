/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Projected triangles are clipped against the rectangle, including a box wholly in a face. */
static Vector<float2> sheet_rect_clip(Vector<float2> polygon, const rcti &rect)
{
  for (int side = 0; side < 4 && !polygon.is_empty(); side++) {
    const int axis = side / 2;
    const float bound = side == 0 ? rect.xmin :
                        side == 1 ? rect.xmax :
                        side == 2 ? rect.ymin :
                                    rect.ymax;
    const bool lower = (side % 2) == 0;
    Vector<float2> result;
    for (const int i : polygon.index_range()) {
      const float2 a = polygon[i], b = polygon[(i + 1) % polygon.size()];
      const bool ain = lower ? a[axis] >= bound : a[axis] <= bound;
      const bool bin = lower ? b[axis] >= bound : b[axis] <= bound;
      if (ain) {
        result.append(a);
      }
      if (ain != bin) {
        result.append(math::interpolate(a, b, (bound - a[axis]) / (b[axis] - a[axis])));
      }
    }
    polygon = std::move(result);
  }
  return polygon;
}

static bool sheet_rect_contains(const rcti &rect, const float2 p)
{
  return p.x >= rect.xmin && p.x <= rect.xmax && p.y >= rect.ymin && p.y <= rect.ymax;
}

/** A segment, clipped in screen space with a perspective-correct world-space hit. */
static bool sheet_rect_edge_hit(const bContext *C,
                                ARegion *region,
                                const rcti &rect,
                                const float3 a,
                                const float3 b,
                                const Span<SheetSceneMesh> meshes)
{
  float2 sa, sb;
  /* A segment can cross the box with both endpoints outside the viewport. */
  const eV3DProjTest clip = V3D_PROJ_TEST_CLIP_BB | V3D_PROJ_TEST_CLIP_NEAR;
  if (ED_view3d_project_float_global(region, a, sa, clip) != V3D_PROJ_RET_OK ||
      ED_view3d_project_float_global(region, b, sb, clip) != V3D_PROJ_RET_OK)
  {
    return false;
  }
  float enter = 0.0f, leave = 1.0f;
  for (int axis = 0; axis < 2; axis++) {
    const float lo = axis == 0 ? rect.xmin : rect.ymin;
    const float hi = axis == 0 ? rect.xmax : rect.ymax;
    const float delta = sb[axis] - sa[axis];
    if (std::abs(delta) < 1e-12f) {
      if (sa[axis] < lo || sa[axis] > hi) {
        return false;
      }
      continue;
    }
    const float t0 = (lo - sa[axis]) / delta, t1 = (hi - sa[axis]) / delta;
    enter = std::max(enter, std::min(t0, t1));
    leave = std::min(leave, std::max(t0, t1));
    if (enter > leave) {
      return false;
    }
  }
  const RegionView3D *rv3d = static_cast<RegionView3D *>(region->regiondata);
  const float wa = (float4x4(rv3d->persmat) * float4(a, 1.0f)).w;
  const float wb = (float4x4(rv3d->persmat) * float4(b, 1.0f)).w;
  for (const float t : {enter, (enter + leave) * 0.5f, leave}) {
    const float world_t = t * wa / std::max((1.0f - t) * wb + t * wa, 1e-20f);
    if (sheet_point_visible(C, region, math::interpolate(a, b, world_t), meshes)) {
      return true;
    }
  }
  return false;
}

struct SheetBoxFace {
  bool contained = true;
  bool touches = false;
  bool visible = false;
};

static wmOperatorStatus sheet_box_query_exec(bContext *C, wmOperator *op)
{
  ARegion *region = CTX_wm_region(C);
  if (!region || !region->regiondata) {
    return OPERATOR_CANCELLED;
  }
  rcti rect;
  WM_operator_properties_border_to_rcti(op, &rect);
  const int rule = RNA_enum_get(op->ptr, "box_rule");
  bool contained = rule == 2;
  if (rule == 0 && op->customdata) {
    const wmGesture *gesture = static_cast<const wmGesture *>(op->customdata);
    const rcti *drag = static_cast<const rcti *>(gesture->customdata);
    contained = drag && drag->xmax >= drag->xmin;
  }
  const eSelectOp action = eSelectOp(RNA_enum_get(op->ptr, "mode"));
  const bool value = action != SEL_OP_SUB;
  const int mode = sheet_selection_mode(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  auto &runtime = *CTX_data_scene(C)->runtime;
  if (SEL_OP_USE_PRE_DESELECT(action)) {
    for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
      if (base.object->type == OB_SURF && base.object->data) {
        sheet_select_clear(id_cast<Curve *>(base.object->data));
      }
    }
    runtime.sheet_readonly_occurrences.clear();
    runtime.sheet_selection_owners.clear();
  }
  int hits = 0;
  Set<unsigned int> adapted_data;
  const Vector<SheetSceneMesh> meshes = sheet_scene_meshes(C);
  for (const SheetSceneMesh &item : meshes) {
    Object *ob = item.owner;
    if (!item.selectable) {
      continue;
    }
    const bool writable = item.writable;
    if (!writable && mode != CU_SHEET_SEL_BODY) {
      continue;
    }
    Curve *cu = writable ? id_cast<Curve *>(ob->data) : nullptr;
    bool owner_hit = false;
    /* Only one original flag adapter can represent objects sharing a Curve. */
    if (cu && cu->id.us > 1 &&
        (adapted_data.contains(cu->id.session_uid) ||
         (action != SEL_OP_SET &&
          !ED_curve_sheet_selection_owner_matches(*CTX_data_scene(C), *view_layer, *ob))))
    {
      continue;
    }
    auto point_inside = [&](const float3 p) {
      float2 px;
      return ED_view3d_project_float_global(region, p, px, V3D_PROJ_TEST_CLIP_DEFAULT) ==
                 V3D_PROJ_RET_OK &&
             sheet_rect_contains(rect, px);
    };
    if (mode == CU_SHEET_SEL_VERT) {
      for (CurveSheetVertex &vert : cu->sheet_verts) {
        const float3 p = math::transform_point(ob->object_to_world(), float3(vert.co));
        if (point_inside(p) && sheet_point_visible(C, region, p, meshes)) {
          SET_FLAG_FROM_TEST(vert.flag, value, CU_SHEET_VERT_SELECT);
          hits++;
          owner_hit = true;
        }
      }
    }
    else if (mode == CU_SHEET_SEL_EDGE) {
      Set<uint64_t> seen;
      for (CurveSheetEdge &edge : cu->sheet_edges) {
        if (!seen.add(sheet_physical_edge_key(edge))) {
          continue;
        }
        Vector<float3> points;
        sheet_edge_screen_points(region, ob, edge.edge_id, points);
        const bool all = !points.is_empty() &&
                         std::all_of(points.begin(), points.end(), point_inside);
        bool touch = false;
        if (!contained || all) {
          for (int i = 0; i + 1 < points.size() && !touch; i++) {
            touch = sheet_rect_edge_hit(C, region, rect, points[i], points[i + 1], meshes);
          }
        }
        if (touch) {
          SET_FLAG_FROM_TEST(edge.flag, value, CU_SHEET_EDGE_SELECT);
          if (CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id)) {
            SET_FLAG_FROM_TEST(partner->flag, value, CU_SHEET_EDGE_SELECT);
          }
          hits++;
          owner_hit = true;
        }
      }
    }
    else {
      const Mesh *mesh = item.mesh;
      if (!mesh || !mesh->attributes().contains(".sheet_face")) {
        continue;
      }
      const bke::AttributeAccessor attrs = mesh->attributes();
      const VArraySpan<int> ids(*attrs.lookup<int>(".sheet_face", bke::AttrDomain::Face));
      const VArraySpan<int> low(
          *attrs.lookup<int>(".sheet_occurrence_low", bke::AttrDomain::Face));
      const VArraySpan<int> high(
          *attrs.lookup<int>(".sheet_occurrence_high", bke::AttrDomain::Face));
      const VArraySpan<int> body_ids(*attrs.lookup<int>(".sheet_body", bke::AttrDomain::Face));
      Map<int, int> body_of;
      if (writable && mode == CU_SHEET_SEL_BODY) {
        for (const int face : ids.index_range()) {
          body_of.add_overwrite(ids[face], body_ids.is_empty() ? ids[face] : body_ids[face]);
        }
      }
      Map<std::pair<uint64_t, int>, SheetBoxFace> groups;
      const Span<float3> positions = mesh->vert_positions();
      const Span<int> corners = mesh->corner_verts();
      const Span<int3> tris = mesh->corner_tris();
      const Span<int> faces = mesh->corner_tri_faces();
      for (const int i : tris.index_range()) {
        const int f = faces[i];
        if (ids[f] == 0) {
          continue;
        }
        const uint64_t occurrence = sheet_mesh_occurrence(item, f);
        const int key = mode == CU_SHEET_SEL_FACE ? ids[f] :
                        writable                  ? body_of.lookup_default(ids[f], ids[f]) :
                        body_ids.is_empty()       ? 0 :
                                                    body_ids[f];
        SheetBoxFace &group = groups.lookup_or_add_default({occurrence, key});
        Vector<float2> polygon;
        for (int k = 0; k < 3; k++) {
          const float3 p = math::transform_point(item.matrix, positions[corners[tris[i][k]]]);
          float2 px;
          /* Screen bounds are applied to the polygon below, not to each vertex. */
          if (ED_view3d_project_float_global(
                  region, p, px, V3D_PROJ_TEST_CLIP_BB | V3D_PROJ_TEST_CLIP_NEAR) !=
              V3D_PROJ_RET_OK)
          {
            group.contained = false;
            break;
          }
          group.contained &= sheet_rect_contains(rect, px);
          polygon.append(px);
        }
        if (polygon.size() != 3) {
          continue;
        }
        polygon = sheet_rect_clip(std::move(polygon), rect);
        if (polygon.is_empty()) {
          continue;
        }
        group.touches = true;
        if (group.visible) {
          continue;
        }
        if (sheet_xray(C)) {
          group.visible = true;
          continue;
        }
        float2 center(0.0f);
        for (const float2 p : polygon) {
          center += p;
        }
        center /= polygon.size();
        polygon.append(center);
        for (const float2 px : polygon) {
          float3 origin, direction, hit;
          sheet_view_ray(C, region, px, origin, direction);
          int triangle;
          float depth;
          if (sheet_mesh_ray(*mesh, item.matrix, origin, direction, depth, triangle, hit) &&
              ids[faces[triangle]] == ids[f] &&
              (low.is_empty() || low[faces[triangle]] == low[f]) &&
              (high.is_empty() || high[faces[triangle]] == high[f]) &&
              (body_ids.is_empty() || body_ids[faces[triangle]] == body_ids[f]) &&
              sheet_point_visible(C, region, hit, meshes))
          {
            group.visible = true;
            break;
          }
        }
      }
      for (const auto &item : groups.items()) {
        if (!item.value.touches || !item.value.visible || (contained && !item.value.contained)) {
          continue;
        }
        if (writable) {
          for (CurveSheetFace &face : cu->sheet_faces) {
            const int key = mode == CU_SHEET_SEL_FACE ?
                                face.face_id :
                                body_of.lookup_default(face.face_id, face.face_id);
            if (key == item.key.second) {
              SET_FLAG_FROM_TEST(face.flag, value, CU_SHEET_FACE_SELECT);
            }
          }
        }
        else {
          auto &selected = runtime.sheet_readonly_occurrences.lookup_or_add_default(
              ob->id.session_uid);
          if (value) {
            selected.add(item.key);
          }
          else {
            selected.remove(item.key);
          }
        }
        hits++;
        owner_hit = true;
      }
    }
    if (owner_hit) {
      if (cu) {
        adapted_data.add(cu->id.session_uid);
      }
      sheet_pick_activate(C, ob);
    }
  }
  sheet_selection_draw_ensure(region);
  sheet_select_redraw(C, nullptr);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Box picked %d Sheet elements (%s)",
              hits,
              contained ? "contained" : "crossing");
  return OPERATOR_FINISHED;
}
