/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Part of the shell: select.
 * Included by editcurve_sheet.cc.
 */

/** \} */

static bool sheet_select_clear(Curve *cu)
{
  bool changed = false;
  for (CurveSheetVertex &vert : cu->sheet_verts) {
    changed |= (vert.flag & CU_SHEET_VERT_SELECT) != 0;
    vert.flag = short(vert.flag & ~CU_SHEET_VERT_SELECT);
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    changed |= (edge.flag & CU_SHEET_EDGE_SELECT) != 0;
    edge.flag = short(edge.flag & ~CU_SHEET_EDGE_SELECT);
  }
  for (CurveSheetFace &face : cu->sheet_faces) {
    changed |= (face.flag & CU_SHEET_FACE_SELECT) != 0;
    face.flag = short(face.flag & ~CU_SHEET_FACE_SELECT);
  }
  return changed;
}

static int sheet_pick_mode(const int mode)
{
  return ELEM(mode, CU_SHEET_SEL_BODY, CU_SHEET_SEL_VERT, CU_SHEET_SEL_EDGE, CU_SHEET_SEL_FACE) ?
             mode :
             CU_SHEET_SEL_FACE;
}

bool ED_curve_sheet_selection_owner_matches(const Scene &scene,
                                            const ViewLayer &view_layer,
                                            const Object &ob)
{
  if (!ob.data || ob.data->us <= 1) {
    return true;
  }
  const unsigned int *owner = scene.runtime->sheet_selection_owners.lookup_ptr(
      ob.data->session_uid);
  if (owner) {
    /* An owner in another view layer still owns the flags. Do not lend them to a copy. */
    FOREACH_SCENE_OBJECT_BEGIN (const_cast<Scene *>(&scene), candidate) {
      if (candidate->data == ob.data && candidate->id.session_uid == *owner) {
        return &ob == candidate;
      }
    }
    FOREACH_SCENE_OBJECT_END;
  }
  const Object *fallback = nullptr;
  for (const Base &base : *BKE_view_layer_object_bases_get(const_cast<ViewLayer *>(&view_layer))) {
    if (base.object->data != ob.data) {
      continue;
    }
    if (!fallback || base.object->id.session_uid < fallback->id.session_uid) {
      fallback = base.object;
    }
  }
  /* Runtime maps are rebuilt after undo/load. Choose exactly one adapter until the next pick. */
  if (view_layer.basact && view_layer.basact->object->data == ob.data) {
    fallback = view_layer.basact->object;
  }
  return fallback == &ob;
}

static int sheet_selection_mode(const bContext *C)
{
  const ToolSettings *tool_settings = CTX_data_tool_settings(C);
  return sheet_pick_mode(tool_settings != nullptr ? tool_settings->sheet_select_mode :
                                                    CU_SHEET_SEL_FACE);
}

/** A replace pick drops the selection on every other visible sheet and in every element domain. */
static void sheet_select_clear_others(bContext *C, Object *active)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (bmain == nullptr || scene == nullptr || view_layer == nullptr) {
    return;
  }
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
    Object *ob = base.object;
    if (ob == nullptr || ob == active || ob->type != OB_SURF || ob->data == nullptr ||
        (base.flag & BASE_ENABLED_AND_VISIBLE_IN_DEFAULT_VIEWPORT) == 0)
    {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    if (ob->data != active->data && sheet_select_clear(cu)) {
      WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
    }
  }
}

static void sheet_select_replace_begin(bContext *C, Object *ob, Curve *cu)
{
  CTX_data_scene(C)->runtime->sheet_readonly_occurrences.clear();
  sheet_select_clear(cu);
  sheet_select_clear_others(C, ob);
}

void ED_curve_sheet_selection_mode_set(Scene &scene, const int mode)
{
  ToolSettings *tool_settings = scene.toolsettings;
  if (tool_settings == nullptr) {
    return;
  }
  const int next_mode = sheet_pick_mode(mode);
  if (tool_settings->sheet_select_mode != next_mode) {
    /* A domain change must not discard a live geometry transaction. */
    bool tool_active = false;
    FOREACH_SCENE_OBJECT_BEGIN (&scene, ob) {
      tool_active |= ED_curve_sheet_tool_session_active(ob);
    }
    FOREACH_SCENE_OBJECT_END;
    if (tool_active) {
      return;
    }
    /* The domain belongs to the scene, including hidden owners and other view layers. */
    FOREACH_SCENE_OBJECT_BEGIN (&scene, ob) {
      if (ob->type == OB_SURF && ob->data != nullptr) {
        sheet_select_clear(id_cast<Curve *>(ob->data));
      }
    }
    FOREACH_SCENE_OBJECT_END;
    tool_settings->sheet_select_mode = char(next_mode);
    scene.runtime->sheet_active_edge = 0;
    scene.runtime->sheet_selection_owners.clear();
    scene.runtime->sheet_readonly_occurrences.clear();
    WM_main_add_notifier(NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  }
}

/** Redraw the overlay. Selection is a flag on the original curve, not a change of the surface. */
static void sheet_select_redraw(bContext *C, Object *ob)
{
  if (C == nullptr) {
    return;
  }
  if (ob != nullptr) {
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
  }
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

/** Select a coedge and its partner; with `loop`, every coedge of its loop and their partners. */
static void sheet_select_edge(Curve *cu, CurveSheetEdge *edge, const bool loop)
{
  auto select = [&](CurveSheetEdge *e) {
    e->flag = short(e->flag | CU_SHEET_EDGE_SELECT);
    if (e->partner_edge_id != 0) {
      if (CurveSheetEdge *partner = edge_by_id(cu, e->partner_edge_id)) {
        partner->flag = short(partner->flag | CU_SHEET_EDGE_SELECT);
      }
    }
  };
  if (!loop || edge->loop_id == 0) {
    select(edge);
    return;
  }
  for (CurveSheetEdge *e : edges_of_loop(cu, edge->loop_id)) {
    select(e);
  }
}

/**
 * The coedge of `edge` or of its partner whose loop a loop pick takes: the one on `face_id`,
 * the face under the cursor, or else the one with the shorter loop, the ring around a hole
 * or a boss rather than the outline of the face it is in.
 */
static CurveSheetEdge *sheet_loop_side(Curve *cu, CurveSheetEdge *edge, const int face_id)
{
  CurveSheetEdge *partner = (edge->partner_edge_id != 0) ? edge_by_id(cu, edge->partner_edge_id) :
                                                           nullptr;
  if (partner == nullptr || edge->face_id == face_id) {
    return edge;
  }
  if (partner->face_id == face_id) {
    return partner;
  }
  return (edges_of_loop(cu, partner->loop_id).size() < edges_of_loop(cu, edge->loop_id).size()) ?
             partner :
             edge;
}

/** Face of the sheet `ob` that the world-space ray meets first, or zero. */
static int sheet_ray_face_id(Object *ob, const float orig[3], const float dir[3])
{
  SheetFaceHit hit;
  return ed_sheet_ray_face(ob, orig, dir, &hit) ? hit.face_id : 0;
}

/**
 * The face the viewport mesh shows under the ray. The carrier grid is used until that mesh
 * carries sheet ids, and when the ray misses the mesh.
 */
static int sheet_ray_face_prefer_display(const bContext *C,
                                         Object *ob,
                                         const float orig[3],
                                         const float dir[3])
{
  int face_id = 0;
  if (sheet_display_ray_face(C, ob, orig, dir, &face_id)) {
    return face_id;
  }
  return sheet_ray_face_id(ob, orig, dir);
}

/**
 * The mode of a pick: an explicitly requested mode becomes the scene selection mode; a plain click
 * uses the shared scene mode.
 */
static int sheet_select_mode_of(bContext *C, wmOperator *op)
{
  if (RNA_struct_property_is_set(op->ptr, "mode")) {
    ED_curve_sheet_selection_mode_set(*CTX_data_scene(C), RNA_enum_get(op->ptr, "mode"));
  }
  return sheet_selection_mode(C);
}

static wmOperatorStatus sheet_select_exec(bContext *C, wmOperator *op)
{
  const int mode = sheet_select_mode_of(C, op);
  float3 origin, direction;
  RNA_float_get_array(op->ptr, "ray_origin", origin);
  RNA_float_get_array(op->ptr, "ray_direction", direction);
  const bool has_ray = math::length_squared(direction) > 1e-16f;
  if (has_ray && ELEM(mode, CU_SHEET_SEL_FACE, CU_SHEET_SEL_BODY)) {
    return sheet_pick_apply(
        C, op, sheet_scene_ray(C, origin, math::normalize(direction), mode), mode);
  }
  const char *err = "Select a surface";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_edges)) {
    sheet_rebuild(ob);
  }
  SheetPickResult pick;
  pick.owner = ob;
  pick.writable = sheet_owner_writable(ob);
  const int edge_id = RNA_int_get(op->ptr, "edge_id");
  if (mode == CU_SHEET_SEL_EDGE && edge_id != 0 && edge_by_id(cu, edge_id)) {
    pick.element = edge_id;
    if (has_ray) {
      pick.face = sheet_ray_face_prefer_display(C, ob, origin, math::normalize(direction));
    }
  }
  else if (has_ray) {
    direction = math::normalize(direction);
    SheetFaceHit hit;
    if (ed_sheet_ray_face(ob, origin, direction, &hit)) {
      pick.face = sheet_ray_face_prefer_display(C, ob, origin, direction);
      const float3 p(hit.co);
      float best = FLT_MAX;
      if (mode == CU_SHEET_SEL_VERT) {
        for (const CurveSheetVertex &vert : cu->sheet_verts) {
          const float d = math::distance(float3(vert.co), p);
          if (d < best) {
            best = d;
            pick.element = vert.vert_id;
          }
        }
      }
      else if (mode == CU_SHEET_SEL_EDGE) {
        for (const CurveSheetEdge &edge : cu->sheet_edges) {
          float pts[32][3];
          const int n = sheet_edge_polyline(cu, &edge, pts, 32);
          for (int i = 0; i + 1 < n; i++) {
            const float d = dist_to_line_segment_v3(p, pts[i], pts[i + 1]);
            if (d < best) {
              best = d;
              pick.element = edge.edge_id;
            }
          }
        }
      }
      const float tolerance = std::max(sheet_tol_of(cu), sheet_sample_tol(cu)) *
                              (mode == CU_SHEET_SEL_EDGE ? 32.0f : 1.0f);
      if (best > tolerance) {
        pick.element = 0;
      }
    }
  }
  if (pick.element == 0) {
    pick.owner = nullptr;
  }
  return sheet_pick_apply(C, op, pick, mode);
}

static wmOperatorStatus sheet_select_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  ARegion *region = CTX_wm_region(C);
  if (!region || !region->regiondata || !event) {
    return OPERATOR_CANCELLED;
  }
  const int mode = sheet_select_mode_of(C, op);
  const float2 mval(event->mval[0], event->mval[1]);
  const SheetPickResult pick = sheet_scene_pick(C, region, mval, mode);
  if (!pick.owner) {
    sheet_pick_apply(C, op, pick, mode);
    return OPERATOR_PASS_THROUGH;
  }
  const wmOperatorStatus status = sheet_pick_apply(C, op, pick, mode);
  if (pick.writable && mode == CU_SHEET_SEL_EDGE) {
    Curve *cu = id_cast<Curve *>(pick.owner->data);
    ED_view3d_init_mats_rv3d(pick.owner, static_cast<RegionView3D *>(region->regiondata));
    auto &active = *CTX_data_scene(C)->runtime;
    active.sheet_active_edge = pick.element;
    active.sheet_active_edge_parameter = sheet_pick_edge_parameter(region, cu, pick.element, mval);
  }
  return status;
}

/** All click and ray entry points write through the same owner-aware flag adapter. */
static wmOperatorStatus sheet_pick_apply(bContext *C,
                                         wmOperator *op,
                                         const SheetPickResult &pick,
                                         const int mode)
{
  Object *ob = pick.owner;
  const bool extend = RNA_boolean_get(op->ptr, "extend");
  const int action = RNA_enum_get(op->ptr, "action");
  const bool replace = action == 0 && !extend;
  auto next = [&](const bool selected) {
    return action == 2 ? false : action == 3 ? !selected : true;
  };
  auto clear_all = [&]() {
    for (Base &base : *BKE_view_layer_object_bases_get(CTX_data_view_layer(C))) {
      if (base.object->type == OB_SURF && base.object->data) {
        sheet_select_clear(id_cast<Curve *>(base.object->data));
      }
    }
    CTX_data_scene(C)->runtime->sheet_readonly_occurrences.clear();
    CTX_data_scene(C)->runtime->sheet_active_edge = 0;
    CTX_data_scene(C)->runtime->sheet_selection_owners.clear();
  };
  if (!ob) {
    if (replace) {
      clear_all();
      sheet_select_redraw(C, nullptr);
    }
    return OPERATOR_CANCELLED;
  }
  if (!pick.writable) {
    if (replace) {
      clear_all();
    }
    auto &occurrences =
        CTX_data_scene(C)->runtime->sheet_readonly_occurrences.lookup_or_add_default(
            ob->id.session_uid);
    if (next(occurrences.contains({pick.occurrence, pick.body}))) {
      occurrences.add({pick.occurrence, pick.body});
    }
    else {
      occurrences.remove({pick.occurrence, pick.body});
    }
    sheet_pick_activate(C, ob);
    sheet_selection_draw_ensure(CTX_wm_region(C));
    sheet_select_redraw(C, ob);
    BKE_report(op->reports, RPT_INFO, "Selected evaluated Sheet body (read-only)");
    return OPERATOR_FINISHED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (replace ||
      !ED_curve_sheet_selection_owner_matches(*CTX_data_scene(C), *CTX_data_view_layer(C), *ob))
  {
    sheet_select_replace_begin(C, ob, cu);
  }
  sheet_pick_activate(C, ob);
  if (mode == CU_SHEET_SEL_EDGE) {
    CurveSheetEdge *edge = edge_by_id(cu, pick.element);
    if (!edge) {
      return OPERATOR_CANCELLED;
    }
    edge = sheet_loop_side(cu, edge, pick.face);
    const bool value = next((edge->flag & CU_SHEET_EDGE_SELECT) != 0);
    const Vector<CurveSheetEdge *> edges = RNA_boolean_get(op->ptr, "loop") ?
                                               edges_of_loop(cu, edge->loop_id) :
                                               Vector<CurveSheetEdge *>{edge};
    for (CurveSheetEdge *item : edges) {
      SET_FLAG_FROM_TEST(item->flag, value, CU_SHEET_EDGE_SELECT);
      if (CurveSheetEdge *partner = edge_by_id(cu, item->partner_edge_id)) {
        SET_FLAG_FROM_TEST(partner->flag, value, CU_SHEET_EDGE_SELECT);
      }
    }
    auto &active = *CTX_data_scene(C)->runtime;
    active.sheet_active_edge = pick.element;
    active.sheet_active_edge_parameter = 0.5f;
    RNA_int_set(op->ptr, "edge_id", pick.element);
  }
  else if (mode == CU_SHEET_SEL_VERT) {
    if (CurveSheetVertex *vert = vert_by_id(cu, pick.element)) {
      SET_FLAG_FROM_TEST(
          vert->flag, next(vert->flag & CU_SHEET_VERT_SELECT), CU_SHEET_VERT_SELECT);
    }
  }
  else {
    CurveSheetFace *active = face_by_id(cu, pick.face);
    if (!active) {
      return OPERATOR_CANCELLED;
    }
    const bool value = next(active->flag & CU_SHEET_FACE_SELECT);
    const Vector<int> faces = mode == CU_SHEET_SEL_BODY ? sheet_body_faces(C, ob, pick.face) :
                                                          Vector<int>{pick.face};
    for (CurveSheetFace &face : cu->sheet_faces) {
      if (faces.contains(face.face_id)) {
        SET_FLAG_FROM_TEST(face.flag, value, CU_SHEET_FACE_SELECT);
      }
    }
  }
  sheet_selection_draw_ensure(CTX_wm_region(C));
  sheet_select_redraw(C, ob);
  return OPERATOR_FINISHED;
}

static bool sheet_select_poll(bContext *C)
{
  if (CTX_data_edit_object(C)) {
    return false;
  }
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (!view_layer) {
    return false;
  }
  BKE_view_layer_synced_ensure(*CTX_data_main(C), CTX_data_scene(C), view_layer);
  for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
    if (!(base.flag & BASE_ENABLED_AND_VISIBLE_IN_DEFAULT_VIEWPORT)) {
      continue;
    }
    if (base.object->type == OB_SURF && base.object->data && ed_sheet_is_body(base.object)) {
      return true;
    }
  }
  for (const SheetSceneMesh &item : sheet_scene_meshes(C)) {
    if (item.selectable && item.mesh->attributes().contains(".sheet_face")) {
      return true;
    }
  }
  return false;
}

void SURFACE_OT_sheet_select(wmOperatorType *ot)
{
  ot->name = "Select Sheet Element";
  ot->idname = "SURFACE_OT_sheet_select";
  ot->description =
      "Pick a sheet vertex, edge, edge loop, or face in the 3D view. The id stays on that element";
  ot->invoke = sheet_select_invoke;
  ot->exec = sheet_select_exec;
  ot->poll = sheet_select_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem items[] = {
      {CU_SHEET_SEL_BODY, "BODY", 0, "Solid/Sheet", "Pick one complete body"},
      {CU_SHEET_SEL_EDGE, "EDGE", 0, "Edge", "Pick the nearest sheet edge"},
      {CU_SHEET_SEL_FACE, "FACE", 0, "Face", "Pick the face under the cursor"},
      {CU_SHEET_SEL_VERT, "VERTEX", 0, "Vertex", "Pick the nearest sheet vertex"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  PropertyRNA *mode_prop = RNA_def_enum(ot->srna,
                                        "mode",
                                        items,
                                        CU_SHEET_SEL_EDGE,
                                        "Mode",
                                        "What the cursor picks. Unset: the mode of the sheet");
  RNA_def_property_flag(mode_prop, PROP_SKIP_SAVE);
  RNA_def_boolean(ot->srna, "extend", false, "Extend", "Keep the existing sheet selection");
  static const EnumPropertyItem actions[] = {
      {0, "REPLACE", 0, "Replace", "Replace the current selection (Extend changes this to Add)"},
      {1, "ADD", 0, "Add", "Add to the selection"},
      {2, "REMOVE", 0, "Remove", "Remove from the selection"},
      {3, "TOGGLE", 0, "Toggle", "Invert the picked element"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(
      ot->srna, "action", actions, 0, "Selection Action", "How the pick changes the selection");
  /* Not remembered: a plain click after an Alt+click picks one edge again. */
  PropertyRNA *prop = RNA_def_boolean(
      ot->srna,
      "loop",
      false,
      "Loop",
      "Select the whole loop of the picked edge, on the side of the face under the cursor");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_int(ot->srna,
                     "edge_id",
                     0,
                     0,
                     INT_MAX,
                     "Edge",
                     "Coedge to select without a click; with Loop, its own loop",
                     0,
                     1000000);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  prop = RNA_def_float_vector_xyz(ot->srna,
                                  "ray_origin",
                                  3,
                                  nullptr,
                                  -FLT_MAX,
                                  FLT_MAX,
                                  "Ray Origin",
                                  "World-space ray for a face pick without a click",
                                  -1000.0f,
                                  1000.0f);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  prop = RNA_def_float_vector_xyz(ot->srna,
                                  "ray_direction",
                                  3,
                                  nullptr,
                                  -FLT_MAX,
                                  FLT_MAX,
                                  "Ray Direction",
                                  "Zero for no ray",
                                  -1.0f,
                                  1.0f);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}
