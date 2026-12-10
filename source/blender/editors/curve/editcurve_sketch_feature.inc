/* Sketch regions outside the sketch session: picking them in object mode, drawing the picks,
 * and the interactive extrude that joins with or cuts a sheet body. Included after the session. */

/** Sketch XY to world: the sketch basis, then the object. */
static void feature_sketch_to_world(const Object *ob, const Sketch *sk, float r_mat[4][4])
{
  float ob_mat[4][4], basis[4][4];
  copy_m4_m4(ob_mat, ob->object_to_world().ptr());
  copy_m4_m4(basis, sk->basis);
  mul_m4_m4m4(r_mat, ob_mat, basis);
}

/** The sketch to work on: the one open in the sketch session, else the active object, else the
 * first selected sketch. */
static Object *feature_sketch_object(bContext *C)
{
  if (session_live != nullptr && session_object_alive(C, session_live->ob) &&
      feature_is_sketch(session_live->ob))
  {
    return session_live->ob;
  }
  Object *active = CTX_data_active_object(C);
  if (feature_is_sketch(active)) {
    return active;
  }
  Object *found = nullptr;
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (found == nullptr && feature_is_sketch(ob)) {
      found = ob;
    }
  }
  CTX_DATA_END;
  return found;
}

/** Where the mouse ray meets the sketch plane, in sketch XY. */
static bool feature_mouse_to_sketch(const ARegion *region,
                                    const Object *ob,
                                    const Sketch *sk,
                                    const int mval[2],
                                    float r_xy[2])
{
  float to_world[4][4], to_sketch[4][4];
  feature_sketch_to_world(ob, sk, to_world);
  if (!invert_m4_m4(to_sketch, to_world)) {
    return false;
  }
  const float mval_f[2] = {float(mval[0]), float(mval[1])};
  float plane[4], normal[3];
  copy_v3_v3(normal, to_world[2]);
  if (normalize_v3(normal) < 1.0e-8f) {
    return false;
  }
  plane_from_point_normal_v3(plane, to_world[3], normal);
  float hit[3];
  if (!ED_view3d_win_to_3d_on_plane(region, plane, mval_f, false, hit)) {
    return false;
  }
  mul_m4_v3(to_sketch, hit);
  r_xy[0] = hit[0];
  r_xy[1] = hit[1];
  return true;
}

/* -------------------------------------------------------------------- */
/** \name Drawing picked regions
 * \{ */

static void *feature_draw_handle = nullptr;

/** Fill `regions` of a sketch in world space. Picked ones are drawn stronger. */
static void feature_draw_sketch_regions(const Object *ob,
                                        const Sketch *sk,
                                        const SketchRegions *regions,
                                        const bool picked_only,
                                        const float shift[3],
                                        const float color[4],
                                        const int *only = nullptr,
                                        int only_num = 0)
{
  float ob_mat[4][4], basis[4][4];
  copy_m4_m4(ob_mat, ob->object_to_world().ptr());
  copy_m4_m4(basis, sk->basis);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor4fv(color);
  for (int i = 0; i < regions->region_num; i++) {
    if (only != nullptr) {
      bool listed = false;
      for (int k = 0; k < only_num; k++) {
        listed |= only[k] == i;
      }
      if (!listed) {
        continue;
      }
    }
    else if (picked_only && !BKE_sketch_region_is_picked(sk, regions, i)) {
      continue;
    }
    Vector<float2> tris;
    if (!ed_sketch_region_tris(sk, regions, i, tris)) {
      continue;
    }
    /* Triangles are in the region's own plane. The frame puts that plane back in the sketch. */
    float frame[4][4], local[4][4], to_world[4][4];
    BKE_sketch_region_basis(regions, i, frame);
    mul_m4_m4m4(local, basis, frame);
    mul_m4_m4m4(to_world, ob_mat, local);
    immBegin(GPU_PRIM_TRIS, uint(tris.size()));
    for (const float2 &xy : tris) {
      float co[3] = {xy.x, xy.y, 0.0f};
      mul_m4_v3(to_world, co);
      if (shift != nullptr) {
        add_v3_v3(co, shift);
      }
      immVertex3fv(pos, co);
    }
    immEnd();
  }
  immUnbindProgram();
}

static void feature_draw_picks(const bContext *C, ARegion * /*region*/, void * /*arg*/)
{
  if (session_live != nullptr) {
    return;
  }
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (bmain == nullptr || scene == nullptr || view_layer == nullptr) {
    return;
  }
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_NONE);
  const float color[4] = {1.0f, 0.55f, 0.12f, 0.32f};
  for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
    Object *ob = base.object;
    if (!feature_is_sketch(ob) || (base.flag & BASE_ENABLED_AND_VISIBLE_IN_DEFAULT_VIEWPORT) == 0) {
      continue;
    }
    Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr);
    if (sk == nullptr) {
      continue;
    }
    if (sk->region_picks_num > 0) {
      SketchRegions *regions = BKE_sketch_regions_planar(sk);
      if (regions != nullptr) {
        feature_draw_sketch_regions(ob, sk, regions, true, nullptr, color);
      }
      BKE_sketch_regions_free(regions);
    }
    BKE_sketch_free(sk);
  }
  GPU_blend(GPU_BLEND_NONE);
}

bool ed_sketch_context_plane(bContext *C, float r_origin[3], float r_normal[3])
{
  Object *ob = feature_sketch_object(C);
  Sketch *sk = (ob != nullptr) ? BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr) : nullptr;
  if (sk == nullptr) {
    return false;
  }
  float to_world[4][4];
  feature_sketch_to_world(ob, sk, to_world);
  BKE_sketch_free(sk);
  copy_v3_v3(r_origin, to_world[3]);
  copy_v3_v3(r_normal, to_world[2]);
  return normalize_v3(r_normal) > 1.0e-8f;
}

/** Unpick every region of the sketch on `ob`. */
static void feature_clear_picks(Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  Sketch *sk = BKE_sketch_read_id(&cu->id, nullptr);
  if (sk == nullptr) {
    return;
  }
  if (sk->region_picks_num > 0) {
    SketchRegions *regions = BKE_sketch_regions_planar(sk);
    BKE_sketch_region_pick(sk, regions, -1, SKETCH_PICK_SET);
    BKE_sketch_regions_free(regions);
    BKE_sketch_write_id(&cu->id, sk);
    DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  }
  BKE_sketch_free(sk);
}

static void feature_draw_ensure(ARegion *region)
{
  if (feature_draw_handle == nullptr && region != nullptr && region->runtime->type != nullptr) {
    feature_draw_handle = ED_region_draw_cb_activate(
        region->runtime->type, feature_draw_picks, nullptr, REGION_DRAW_POST_VIEW);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Pick regions
 * \{ */

static const EnumPropertyItem feature_pick_modes[] = {
    {SKETCH_PICK_SET, "SET", 0, "Set", "Pick only this region"},
    {SKETCH_PICK_ADD, "ADD", 0, "Add", "Add this region to the picks"},
    {SKETCH_PICK_TOGGLE, "TOGGLE", 0, "Toggle", "Pick or unpick this region"},
    {SKETCH_PICK_REMOVE, "REMOVE", 0, "Remove", "Unpick this region"},
    {0, nullptr, 0, nullptr, nullptr},
};

static bool feature_sketch_poll(bContext *C)
{
  return CTX_data_edit_object(C) == nullptr && feature_sketch_object(C) != nullptr;
}

static wmOperatorStatus sketch_region_pick_exec(bContext *C, wmOperator *op)
{
  Object *ob = feature_sketch_object(C);
  if (ob == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const char *err = nullptr;
  Sketch *sk = BKE_sketch_read_id(&cu->id, &err);
  if (sk == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Could not read the sketch");
    return OPERATOR_CANCELLED;
  }
  SketchRegions *regions = BKE_sketch_regions_planar(sk);
  const int mode = RNA_enum_get(op->ptr, "mode");
  int region = -1;
  if (RNA_boolean_get(op->ptr, "clear")) {
    BKE_sketch_region_pick(sk, regions, -1, SKETCH_PICK_SET);
  }
  else {
    float xy[2];
    RNA_float_get_array(op->ptr, "location", xy);
    const float z = RNA_float_get(op->ptr, "z");
    region = (regions != nullptr) ? BKE_sketch_region_at_3d(sk, regions, xy[0], xy[1], z) : -1;
    if (region < 0 && mode != SKETCH_PICK_SET) {
      BKE_sketch_regions_free(regions);
      BKE_sketch_free(sk);
      return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
    }
    BKE_sketch_region_pick(sk, regions, region, mode);
  }
  int picked[256];
  const int picked_num = (regions != nullptr) ? BKE_sketch_region_picked(sk, regions, picked, 256) : 0;
  const int region_num = (regions != nullptr) ? regions->region_num : 0;
  BKE_sketch_regions_free(regions);
  BKE_sketch_write_id(&cu->id, sk);
  BKE_sketch_free(sk);
  if (IDProperty *props = IDP_EnsureProperties(&cu->id)) {
    /* What a script can read back: how many regions there are and how many are picked. */
    for (const auto &[name, value] : {std::pair<const char *, int>{"sketch_regions", region_num},
                                      std::pair<const char *, int>{"sketch_picked", picked_num}})
    {
      IDProperty *have = IDP_GetPropertyTypeFromGroup(props, name, IDP_INT);
      if (have != nullptr) {
        IDP_int_set(have, value);
      }
      else {
        IDPropertyTemplate val{};
        val.i = value;
        IDP_AddToGroup(props, IDP_New(IDP_INT, &val, name));
      }
    }
  }
  /* Sketch Feature nodes extrude what is picked. */
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  feature_draw_ensure(CTX_wm_region(C));
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  ED_region_tag_redraw(CTX_wm_region(C));
  BKE_reportf(op->reports,
              RPT_INFO,
              "%d of %d sketch regions picked",
              picked_num,
              region_num);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sketch_region_pick_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  Object *ob = feature_sketch_object(C);
  ARegion *region = CTX_wm_region(C);
  if (ob == nullptr || region == nullptr || CTX_wm_view3d(C) == nullptr) {
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr);
  if (sk == nullptr) {
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  float xy[2];
  const bool hit = feature_mouse_to_sketch(region, ob, sk, event->mval, xy);
  BKE_sketch_free(sk);
  if (!hit) {
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  RNA_float_set_array(op->ptr, "location", xy);
  return sketch_region_pick_exec(C, op);
}

void CURVE_OT_sketch_region_pick(wmOperatorType *ot)
{
  ot->name = "Pick Sketch Region";
  ot->idname = "CURVE_OT_sketch_region_pick";
  ot->description =
      "Pick the closed region of the active sketch under the cursor. Picked regions are what "
      "Sketch Extrude extrudes; touching ones are merged into one face";
  ot->exec = sketch_region_pick_exec;
  ot->invoke = sketch_region_pick_invoke;
  ot->poll = feature_sketch_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "mode", feature_pick_modes, SKETCH_PICK_SET, "Mode", "How to change the picks");
  RNA_def_float_vector(ot->srna,
                       "location",
                       2,
                       nullptr,
                       -1.0e6f,
                       1.0e6f,
                       "Location",
                       "Point in the sketch plane, in sketch coordinates",
                       -100.0f,
                       100.0f);
  RNA_def_float(ot->srna,
                "z",
                0.0f,
                -1.0e6f,
                1.0e6f,
                "Height",
                "Height off the current sketch plane. Zero stays on that plane",
                -100.0f,
                100.0f);
  PropertyRNA *prop = RNA_def_boolean(ot->srna, "clear", false, "Clear", "Unpick all regions");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
}

static wmOperatorStatus sketch_plane_from_face_exec(bContext *C, wmOperator *op)
{
  Object *ob = feature_sketch_object(C);
  Sketch *sk = (ob != nullptr) ? BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr) :
                                 nullptr;
  if (sk == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  float orig[3], dir[3];
  RNA_float_get_array(op->ptr, "ray_origin", orig);
  RNA_float_get_array(op->ptr, "ray_direction", dir);
  SketchFacePick pick;
  if (normalize_v3(dir) < 1.0e-8f || !sketch_plane_from_ray(C, ob, sk, orig, dir, &pick)) {
    BKE_sketch_free(sk);
    BKE_report(op->reports, RPT_ERROR, "The ray meets no sheet or mesh face");
    return OPERATOR_CANCELLED;
  }
  /* The plane is the one face's, and says so. */
  sk->plane_kind = SKETCH_PLANE_KIND_FACE;
  sk->plane_axis = 0;
  sk->plane_face = pick.face_id;
  BKE_sketch_write_id(static_cast<ID *>(ob->data), sk);
  sketch_replace_splines(C, ob, sk, nullptr);
  BKE_sketch_free(sk);
  sketch_note_host(ob, pick);
  if (pick.face_id != 0 && session_live != nullptr && session_live->ob == ob) {
    session_live->host = pick.host;
  }
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, ob->data);
  if (pick.face_id == 0) {
    BKE_reportf(op->reports, RPT_INFO, "Sketch plane on a face of %s", pick.host->id.name + 2);
  }
  else {
    BKE_reportf(op->reports,
                RPT_INFO,
                "Sketch plane on %s face %d of %s",
                pick.planar ? "planar" : "the tangent plane of curved",
                pick.face_id,
                pick.host->id.name + 2);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sketch_plane_from_face_invoke(bContext *C,
                                                      wmOperator *op,
                                                      const wmEvent *event)
{
  ARegion *region = CTX_wm_region(C);
  if (region == nullptr || CTX_wm_view3d(C) == nullptr) {
    return OPERATOR_CANCELLED | OPERATOR_PASS_THROUGH;
  }
  float orig[3], dir[3];
  const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
  ED_view3d_win_to_ray(region, mval, orig, dir);
  RNA_float_set_array(op->ptr, "ray_origin", orig);
  RNA_float_set_array(op->ptr, "ray_direction", dir);
  return sketch_plane_from_face_exec(C, op);
}

void CURVE_OT_sketch_plane_from_face(wmOperatorType *ot)
{
  ot->name = "Sketch Plane from Face";
  ot->idname = "CURVE_OT_sketch_plane_from_face";
  ot->description =
      "Put the plane of the active sketch on the first sheet or mesh face along a ray. A planar "
      "sheet face gives its exact plane, a curved one the tangent plane at the hit";
  ot->exec = sketch_plane_from_face_exec;
  ot->invoke = sketch_plane_from_face_invoke;
  ot->poll = feature_sketch_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_vector_xyz(ot->srna,
                           "ray_origin",
                           3,
                           nullptr,
                           -1.0e6f,
                           1.0e6f,
                           "Ray Origin",
                           "World-space start of the ray",
                           -100.0f,
                           100.0f);
  static const float down[3] = {0.0f, 0.0f, -1.0f};
  RNA_def_float_vector(ot->srna,
                       "ray_direction",
                       3,
                       down,
                       -1.0f,
                       1.0f,
                       "Ray Direction",
                       "World-space direction of the ray",
                       -1.0f,
                       1.0f);
}

/**
 * Add the loops of a sheet face to the sketch as fixed curves: lines and arcs where the face
 * edges are lines and circles in the sketch plane, lines through samples of the others, or with
 * \a fit a through-point curve with fixed points (a tilted circle comes in as an ellipse-like
 * curve, not a polygon). The curves of a loop share their end points, so a closed loop is a
 * region of the sketch; an open one (#SheetOutlineLoop.open) ends on a point of its own.
 */
static int sketch_add_face_outline(Sketch *sk,
                                   const float to_sketch[4][4],
                                   const Span<SheetOutlineLoop> loops,
                                   const bool holes,
                                   const bool fit = false)
{
  int added = 0;
  auto xy = [&](const float3 &p) {
    float q[3];
    mul_v3_m4v3(q, to_sketch, p);
    return float2(q[0], q[1]);
  };
  /* The sketch normal in world space, to tell circles in the sketch plane from tilted ones. */
  float to_world[4][4];
  invert_m4_m4(to_world, to_sketch);
  float3 normal(to_world[2]);
  normal = math::normalize(normal);
  for (const SheetOutlineLoop &loop : loops) {
    if (loop.hole && !holes) {
      continue;
    }
    /* A whole circle is its own loop. */
    if (loop.pieces.size() == 1 && loop.pieces[0].kind == SheetOutlinePiece::CIRCLE &&
        std::fabs(math::dot(loop.pieces[0].axis, normal)) > 0.9999f)
    {
      const SheetOutlinePiece &c = loop.pieces[0];
      const float2 o = xy(c.center);
      const int center = session_add_point(sk, o.x, o.y, SKETCH_POINT_FIXED);
      const int ent = session_add_entity(sk, SKETCH_ENT_ARC, center, -1, -1, c.radius, 0.0f);
      sk->entities[ent].flag |= SKETCH_ENT_RADIUS_FIXED;
      added++;
      continue;
    }
    /* The start point of each piece; the end of a piece is the start of the next one. */
    Vector<int> starts;
    for (const SheetOutlinePiece &piece : loop.pieces) {
      const float2 p = xy(piece.pts.first());
      starts.append(session_add_point(sk, p.x, p.y, SKETCH_POINT_FIXED));
    }
    const int n = int(loop.pieces.size());
    int last_end = -1;
    if (loop.open && !loop.pieces.last().pts.is_empty()) {
      const float2 p = xy(loop.pieces.last().pts.last());
      last_end = session_add_point(sk, p.x, p.y, SKETCH_POINT_FIXED);
    }
    for (int i = 0; i < n; i++) {
      const SheetOutlinePiece &piece = loop.pieces[i];
      const int a = starts[i];
      const int b = (i + 1 < n || last_end < 0) ? starts[(i + 1) % n] : last_end;
      const bool flat_arc = piece.kind == SheetOutlinePiece::ARC && piece.pts.size() >= 3 &&
                            std::fabs(math::dot(piece.axis, normal)) > 0.9999f;
      if (piece.kind == SheetOutlinePiece::LINE || piece.pts.size() < 3) {
        session_add_entity(sk, SKETCH_ENT_LINE, a, b, -1, 0.0f, 0.0f);
        added++;
      }
      else if (flat_arc) {
        const float2 o = xy(piece.center);
        const float2 pa(sk->points[a].co);
        const float2 pb(sk->points[b].co);
        const float2 via = xy(piece.pts[piece.pts.size() / 2]);
        const float sweep = session_sweep_via(o, pa, pb, via);
        const int center = session_add_point(sk, o.x, o.y, SKETCH_POINT_FIXED);
        const int ent = session_add_entity(sk, SKETCH_ENT_ARC, center, a, b, piece.radius, sweep);
        sk->entities[ent].flag |= SKETCH_ENT_RADIUS_FIXED;
        added++;
      }
      else if (fit) {
        /* Through about a dozen of the samples, evenly along them; the end handles fixed along
         * the samples too, so the curve follows when a refresh moves the points. */
        const int samples = int(piece.pts.size());
        const bool closed = a == b;
        const int want = std::clamp(samples / 2, closed ? 4 : 3, 13);
        Vector<int> through = {a};
        for (int k = 1; k < want - (closed ? 0 : 1); k++) {
          /* A closed piece does not repeat its start: spread over all the samples. */
          const int at = closed ? (k * samples) / want : (k * (samples - 1)) / (want - 1);
          const float2 p = xy(piece.pts[at]);
          through.append(session_add_point(sk, p.x, p.y, SKETCH_POINT_FIXED));
        }
        if (!closed) {
          through.append(b);
        }
        int h0 = -1, h1 = -1;
        if (!closed) {
          const float2 p0(sk->points[through[0]].co), p1(sk->points[through[1]].co);
          const float2 q0(sk->points[through.last()].co), q1(sk->points[through.last(1)].co);
          const float2 s = xy(piece.pts[1]) - p0;
          const float2 e = xy(piece.pts[samples - 2]) - q0;
          /* Along the end tangent of the samples, a third of the way to the next point. */
          const float l0 = math::distance(p0, p1) / 3.0f, l1 = math::distance(q0, q1) / 3.0f;
          const float2 hp = p0 + ((math::length(s) > 1.0e-12f) ? math::normalize(s) * l0 : (p1 - p0) / 3.0f);
          const float2 hq = q0 + ((math::length(e) > 1.0e-12f) ? math::normalize(e) * l1 : (q1 - q0) / 3.0f);
          h0 = session_add_point(sk, hp.x, hp.y, SKETCH_POINT_FIXED);
          h1 = session_add_point(sk, hq.x, hq.y, SKETCH_POINT_FIXED);
        }
        if (session_build_fit(sk, through, closed, h0, h1, 0.0f, false) >= 0) {
          added++;
        }
      }
      else {
        /* Lines through every few samples, no more than 24 for one edge. */
        const int samples = int(piece.pts.size());
        const int step = std::max(1, (samples + 23) / 24);
        int prev = a;
        for (int k = step; k < samples; k += step) {
          const float2 p = xy(piece.pts[k]);
          const int q = session_add_point(sk, p.x, p.y, SKETCH_POINT_FIXED);
          session_add_entity(sk, SKETCH_ENT_LINE, prev, q, -1, 0.0f, 0.0f);
          prev = q;
          added++;
        }
        session_add_entity(sk, SKETCH_ENT_LINE, prev, b, -1, 0.0f, 0.0f);
        added++;
      }
    }
  }
  return added;
}

/* -------------------------------------------------------------------- */
/** \name Linked face outlines
 *
 * Shift+J keeps where each outline came from in `sketch_face_links` next to the sketch: the sheet
 * by name, the face, whether holes were taken, the places of the fixed points it made and the
 * radii of its circles and arcs by their centers. A refresh reads the outline again and moves
 * those points, so the curves follow edits of the sheet as projections do in. A point is
 * found by the place it was last put, which survives deletes renumbering the points.
 * \{ */

static constexpr const char *SKETCH_FACE_LINKS_GROUP = "sketch_face_links";

static IDProperty *sketch_face_links(Object *ob, bool ensure)
{
  ID *id = static_cast<ID *>(ob->data);
  IDProperty *sys = ensure ? IDP_ID_system_properties_ensure(id) : IDP_ID_system_properties_get(id);
  if (sys == nullptr) {
    return nullptr;
  }
  IDProperty *links = IDP_GetPropertyTypeFromGroup(sys, SKETCH_FACE_LINKS_GROUP, IDP_GROUP);
  if (links == nullptr && ensure) {
    links = bke::idprop::create_group(SKETCH_FACE_LINKS_GROUP).release();
    IDP_AddToGroup(sys, links);
  }
  return links;
}

/** The fixed points the outline made, from \a points_before, by index, and their coords and
 * circle and arc radii. The indices are what a refresh uses to find the points again: their
 * coordinates are not a name, and a sketch with geometry of its own can hold another point at
 * the same place. */
static void sketch_face_link_pieces(const Sketch *sk,
                                    int points_before,
                                    int ents_before,
                                    Vector<float> &r_xy,
                                    Vector<float> &r_radii,
                                    Vector<int> &r_pts)
{
  r_xy.clear();
  r_radii.clear();
  r_pts.clear();
  for (int i = points_before; i < sk->points_num; i++) {
    r_xy.append(sk->points[i].co[0]);
    r_xy.append(sk->points[i].co[1]);
    r_pts.append(i);
  }
  for (int i = ents_before; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_ARC && e.p0 >= points_before && e.p0 < sk->points_num) {
      r_radii.append(float(e.p0 - points_before));
      r_radii.append(e.radius);
    }
  }
}

/** What a link in `sketch_face_links` refers to. Links of older files are faces. */
enum SketchSheetRef {
  SHEET_REF_FACE = 0,
  /** Chains of edges, by coedge id (J on a sheet edge, or the selected edges). */
  SHEET_REF_EDGES = 1,
  /** Points at vertices, by vertex id. */
  SHEET_REF_VERTS = 2,
 /** Where the sketch plane cuts the sheet. */
  SHEET_REF_SECTION = 3,
  /** The face a pressed-in region became, by face id: the sketch made it, so the two are tied
   * together and a change of the plate under it keeps the region. */
  SHEET_REF_IMPRINT = 4,
};

/**
 * Add what \a sheet gives for a reference of \a kind to the sketch as fixed geometry: the
 * outline \a loops, or for vertices fixed points at \a verts (world space).
 */
static int sketch_add_sheet_ref(Sketch *sk,
                                const float to_sketch[4][4],
                                const int kind,
                                const Span<SheetOutlineLoop> loops,
                                const Span<float3> verts,
                                const bool holes)
{
  if (kind == SHEET_REF_VERTS) {
    for (const float3 &w : verts) {
      float q[3];
      mul_v3_m4v3(q, to_sketch, w);
      const int p = session_add_point(sk, q[0], q[1], SKETCH_POINT_FIXED);
      session_add_entity(sk, SKETCH_ENT_POINT, p, -1, -1, 0.0f, 0.0f);
    }
    return int(verts.size());
  }
  /* Edges and sections are not face outlines: what is not a line or an arc comes in as a curve. */
  return sketch_add_face_outline(sk, to_sketch, loops, holes, kind != SHEET_REF_FACE);
}

/**
 * The geometry of a reference as the sheet is now, in world space. False when the face, the
 * edges or the vertices are gone, or the section is empty.
 */
#include "editcurve_sketch_mesh_section.inc"

static bool sketch_sheet_ref_geometry(Object *sheet,
                                      const int kind,
                                      const int face_id,
                                      const Span<int> ids,
                                      const float sketch_to_world[4][4],
                                      Vector<SheetOutlineLoop> &r_loops,
                                      Vector<float3> &r_verts,
                                      const Depsgraph *depsgraph = nullptr,
                                      Vector<int> *r_identity = nullptr)
{
  r_loops.clear();
  r_verts.clear();
  if (sheet != nullptr && sheet->type == OB_MESH && kind == SHEET_REF_SECTION &&
      depsgraph != nullptr)
  {
    Vector<int> identity;
    if (!sketch_mesh_section(depsgraph, sheet, sketch_to_world, r_loops, identity) ||
        (!ids.is_empty() && ids != identity.as_span()))
    {
      return false;
    }
    if (r_identity != nullptr) {
      *r_identity = std::move(identity);
    }
    return true;
  }
  if (sheet == nullptr || sheet->type != OB_SURF) {
    return false;
  }
  switch (kind) {
    case SHEET_REF_EDGES: {
      if (!ed_sheet_edges_outline(sheet, ids, r_loops)) {
        return false;
      }
      /* Every edge must still be there, or the chain would come back shorter. */
      int pieces = 0;
      for (const SheetOutlineLoop &loop : r_loops) {
        pieces += int(loop.pieces.size());
      }
      return pieces == int(ids.size());
    }
    case SHEET_REF_VERTS:
      return ed_sheet_verts_world(sheet, ids, r_verts);
    case SHEET_REF_SECTION: {
      float3 normal(sketch_to_world[2]);
      if (math::length_squared(normal) < 1.0e-20f) {
        return false;
      }
      return ed_sheet_plane_section(sheet, float3(sketch_to_world[3]), math::normalize(normal), r_loops);
    }
    default:
      return ed_sheet_face_outline(sheet, face_id, r_loops);
  }
}

static void sketch_sheet_link_add(Object *ob,
                                  const Object *sheet,
                                  const int kind,
                                  const int face_id,
                                  const bool holes,
                                  const Span<int> ids,
                                  const Sketch *sk,
                                  const int points_before,
                                  const int ents_before)
{
  IDProperty *links = sketch_face_links(ob, true);
  Vector<float> xy, radii;
  Vector<int> pts;
  sketch_face_link_pieces(sk, points_before, ents_before, xy, radii, pts);
  if (xy.is_empty()) {
    return;
  }
  char name[32];
  for (int n = BLI_listbase_count(&links->data.group);; n++) {
    SNPRINTF(name, "face%d", n);
    if (IDP_GetPropertyFromGroup(links, name) == nullptr) {
      break;
    }
  }
  IDProperty *link = bke::idprop::create_group(name).release();
  IDP_AddToGroup(link, bke::idprop::create("ob", StringRefNull(sheet->id.name + 2)).release());
  IDP_AddToGroup(link, bke::idprop::create("face", face_id).release());
  IDP_AddToGroup(link, bke::idprop::create("holes", int(holes)).release());
  if (kind != SHEET_REF_FACE) {
    IDP_AddToGroup(link, bke::idprop::create("kind", kind).release());
  }
  if (!ids.is_empty()) {
    IDP_AddToGroup(link, bke::idprop::create("ids", ids).release());
  }
  IDP_AddToGroup(link, bke::idprop::create("xy", xy.as_span()).release());
  if (!pts.is_empty()) {
    IDP_AddToGroup(link, bke::idprop::create("pts", pts.as_span()).release());
  }
  if (!radii.is_empty()) {
    IDP_AddToGroup(link, bke::idprop::create("radii", radii.as_span()).release());
  }
  IDP_AddToGroup(links, link);
}

static void sketch_face_link_add(Object *ob,
                                 const Object *sheet,
                                 int face_id,
                                 bool holes,
                                 const Sketch *sk,
                                 int points_before,
                                 int ents_before)
{
  sketch_sheet_link_add(ob, sheet, SHEET_REF_FACE, face_id, holes, {}, sk, points_before, ents_before);
}

/** Remember that the region \a region of \a sheet, bounded by \a boundary, was pressed in from
 * \a ob. No points are stored: pressing does not move the sketch, it makes a face, and this is
 * the record that ties the two together for the refresh. */
static void sketch_imprint_link_add(Object *ob,
                                    const Object *sheet,
                                    const int region,
                                    const Span<int> boundary)
{
  IDProperty *links = sketch_face_links(ob, true);
  if (links == nullptr || region == 0) {
    return;
  }
  char name[32];
  for (int n = BLI_listbase_count(&links->data.group);; n++) {
    SNPRINTF(name, "face%d", n);
    if (IDP_GetPropertyFromGroup(links, name) == nullptr) {
      break;
    }
  }
  IDProperty *link = bke::idprop::create_group(name).release();
  IDP_AddToGroup(link, bke::idprop::create("ob", StringRefNull(sheet->id.name + 2)).release());
  IDP_AddToGroup(link, bke::idprop::create("face", region).release());
  IDP_AddToGroup(link, bke::idprop::create("kind", int(SHEET_REF_IMPRINT)).release());
  if (!boundary.is_empty()) {
    IDP_AddToGroup(link, bke::idprop::create("ids", boundary).release());
  }
  IDP_AddToGroup(links, link);
}

/**
 * Move the points of linked face outlines to where the faces are now. An outline whose face is
 * gone, or that now has another number of points, stays as it is and counts in \a r_lost.
 * \return The number of points that moved, or -1 when no outline is linked.
 */
static int sketch_face_links_refresh(bContext *C, Object *ob, Sketch *sk, int *r_lost)
{
  if (r_lost != nullptr) {
    *r_lost = 0;
  }
  IDProperty *links = sketch_face_links(ob, false);
  if (links == nullptr || BLI_listbase_is_empty(&links->data.group)) {
    return -1;
  }
  Main *bmain = CTX_data_main(C);
  float to_world[4][4], to_sketch[4][4];
  feature_sketch_to_world(ob, sk, to_world);
  invert_m4_m4(to_sketch, to_world);
  int moved = 0;
  Vector<IDProperty *> stale;
  for (IDProperty &link_ref : links->data.group) {
    IDProperty *link = &link_ref;
    const IDProperty *ob_name = IDP_GetPropertyTypeFromGroup(link, "ob", IDP_STRING);
    const IDProperty *face = IDP_GetPropertyTypeFromGroup(link, "face", IDP_INT);
    const IDProperty *holes = IDP_GetPropertyTypeFromGroup(link, "holes", IDP_INT);
    IDProperty *xy_prop = IDP_GetPropertyTypeFromGroup(link, "xy", IDP_ARRAY);
    if (ob_name == nullptr || face == nullptr) {
      stale.append(link);
      continue;
    }
    const IDProperty *kind_at = IDP_GetPropertyTypeFromGroup(link, "kind", IDP_INT);
    if (kind_at != nullptr && IDP_int_get(kind_at) == SHEET_REF_IMPRINT) {
      /* A pressed-in region has no points to move: the record is checked, and its boundary is
       * written down as the face has it now. A region that is gone from the face is lost, and
       * the sketch keeps its curve. */
      Object *imprinted = reinterpret_cast<Object *>(
          BKE_libblock_find_name(bmain, ID_OB, IDP_string_get(ob_name)));
      Vector<SheetOutlineLoop> now;
      if (imprinted == nullptr ||
          !ed_sheet_face_outline(imprinted, IDP_int_get(face), now))
      {
        if (r_lost != nullptr) {
          (*r_lost)++;
        }
        stale.append(link);
        continue;
      }
      IDProperty *ids_prop = IDP_GetPropertyTypeFromGroup(link, "ids", IDP_ARRAY);
      if (ids_prop != nullptr) {
        Curve *cu = id_cast<Curve *>(imprinted->data);
        Vector<int> boundary;
        for (CurveSheetEdge &edge : cu->sheet_edges) {
          bool ours = false;
          for (int i = 0; i < ids_prop->len && !ours; i++) {
            ours = static_cast<const int *>(IDP_array_voidp_get(ids_prop))[i] == edge.edge_id;
          }
          if (ours) {
            boundary.append(edge.edge_id);
          }
        }
        if (boundary.is_empty()) {
          /* The coedges the region was cut along are no longer its boundary: the region is not
           * the one this sketch pressed in. */
          if (r_lost != nullptr) {
            (*r_lost)++;
          }
          stale.append(link);
          moved++;
        }
      }
      continue;
    }
    if (xy_prop == nullptr || xy_prop->subtype != IDP_FLOAT) {
      stale.append(link);
      continue;
    }
    float *last = static_cast<float *>(IDP_array_voidp_get(xy_prop));
    const int count = xy_prop->len / 2;
    /* The points still in the sketch: by the indices the link was made with, which name them
     * exactly. A point deleted earlier shifts the indices after it, so an index counts only
     * while its point is still where the link last saw it; what that leaves unfound goes
     * through the coordinate search, which cannot tell two points at one place apart. */
    Vector<int> points(count, -1);
    int found = 0;
    const IDProperty *pts_prop = IDP_GetPropertyTypeFromGroup(link, "pts", IDP_ARRAY);
    if (pts_prop != nullptr && pts_prop->subtype == IDP_INT && pts_prop->len == count) {
      const int *at = static_cast<const int *>(IDP_array_voidp_get(pts_prop));
      for (int k = 0; k < count; k++) {
        if (at[k] >= 0 && at[k] < sk->points_num &&
            len_v2v2(sk->points[at[k]].co, last + 2 * k) < 1.0e-5f)
        {
          points[k] = at[k];
          found++;
        }
      }
    }
    if (found < count) {
      for (int k = 0; k < count; k++) {
        if (points[k] >= 0) {
          continue;
        }
        for (int i = 0; i < sk->points_num; i++) {
          if ((sk->points[i].flag & SKETCH_POINT_FIXED) == SKETCH_POINT_FIXED &&
              !(sk->points[i].flag & SKETCH_POINT_REF) &&
              len_v2v2(sk->points[i].co, last + 2 * k) < 1.0e-5f && !points.contains(i))
          {
            points[k] = i;
            found++;
            break;
          }
        }
      }
    }
    if (found == 0) {
      /* Deleted from the sketch. */
      stale.append(link);
      continue;
    }
    Object *sheet = reinterpret_cast<Object *>(BKE_libblock_find_name(bmain, ID_OB, IDP_string_get(ob_name)));
    const IDProperty *kind_prop = IDP_GetPropertyTypeFromGroup(link, "kind", IDP_INT);
    const IDProperty *ids_prop = IDP_GetPropertyTypeFromGroup(link, "ids", IDP_ARRAY);
    const int kind = (kind_prop != nullptr) ? IDP_int_get(kind_prop) : SHEET_REF_FACE;
    const Span<int> ids = (ids_prop != nullptr && ids_prop->subtype == IDP_INT) ?
                              Span<int>(static_cast<const int *>(IDP_array_voidp_get(ids_prop)), ids_prop->len) :
                              Span<int>();
    const bool with_holes = holes == nullptr || IDP_int_get(holes) != 0;
    Vector<SheetOutlineLoop> loops;
    Vector<float3> verts;
    if (!sketch_sheet_ref_geometry(sheet, kind, IDP_int_get(face), ids, to_world, loops, verts,
                                   CTX_data_ensure_evaluated_depsgraph(C))) {
      if (r_lost != nullptr) {
        (*r_lost)++;
      }
      continue;
    }
    /* The outline as it is now, built the same way into an empty sketch. */
    Sketch *now = MEM_callocN<Sketch>(__func__);
    copy_m4_m4(now->basis, sk->basis);
    sketch_add_sheet_ref(now, to_sketch, kind, loops, verts, with_holes);
    /* Fewer points means the outline lost a piece: the link cannot be the same one. More means
     * it gained one -- a hole pressed into the face adds the hole's loop after the outline's
     * own, the loops being built in that order -- and the link's points are the first ones, so
     * a longer outline still moves them. */
    if (now->points_num < count) {
      BKE_sketch_free(now);
      if (r_lost != nullptr) {
        (*r_lost)++;
      }
      continue;
    }
    for (int k = 0; k < count; k++) {
      if (points[k] >= 0 && len_v2v2(sk->points[points[k]].co, now->points[k].co) > 1.0e-6f) {
        copy_v2_v2(sk->points[points[k]].co, now->points[k].co);
        moved++;
      }
      copy_v2_v2(last + 2 * k, now->points[k].co);
    }
    /* Radii of circles and arcs, by the center point they were made with. */
    if (IDProperty *radii = IDP_GetPropertyTypeFromGroup(link, "radii", IDP_ARRAY)) {
      float *r = static_cast<float *>(IDP_array_voidp_get(radii));
      int at = 0;
      for (int i = 0; i < now->entities_num; i++) {
        const SketchEntity &e = now->entities[i];
        if (e.type != SKETCH_ENT_ARC || at + 1 >= radii->len) {
          continue;
        }
        const int slot = int(r[at]);
        /* A center that is no longer in the sketch names no point: there is no arc of this
         * outline to write the radius to, and the arc that happens to share the place is not
         * the same one. */
        if (slot < 0 || slot >= count || points[slot] < 0) {
          at += 2;
          continue;
        }
        const int center = points[slot];
        r[at + 1] = e.radius;
        at += 2;
        for (int j = 0; center >= 0 && j < sk->entities_num; j++) {
          SketchEntity &target = sk->entities[j];
          /* An offset of this arc shares its center but not its radius: its distance is the
           * offset's to say, and it follows the new radius through it. */
          bool offset_copy = false;
          for (int c = 0; c < sk->constraints_num && !offset_copy; c++) {
            const SketchConstraint &con = sk->constraints[c];
            offset_copy = con.type == SKETCH_CONS_OFFSET && con.entity_b == j;
          }
          if (!offset_copy && target.type == SKETCH_ENT_ARC && target.p0 == center &&
              target.radius != e.radius)
          {
            target.radius = e.radius;
            moved++;
          }
        }
      }
    }
    BKE_sketch_free(now);
  }
  for (IDProperty *link : stale) {
    IDP_FreeFromGroup(links, link);
  }
  return moved;
}

/** \} */

/** The sheet face of a ray from the view: the first one along it, of any visible sheet. */
static bool feature_ray_sheet_face(bContext *C,
                                   const Object *sketch_ob,
                                   const float orig[3],
                                   const float dir[3],
                                   Object **r_sheet,
                                   int *r_face)
{
  float best = 1.0e30f;
  *r_sheet = nullptr;
  *r_face = 0;
  CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
    SheetFaceHit hit;
    if (ob != sketch_ob && ob->type == OB_SURF && ed_sheet_ray_face(ob, orig, dir, &hit) &&
        hit.t < best)
    {
      best = hit.t;
      *r_sheet = ob;
      *r_face = hit.face_id;
    }
  }
  CTX_DATA_END;
  return *r_sheet != nullptr;
}

static int sketch_use_face_edges(bContext *C,
                                  Object *ob,
                                  Sketch *sk,
                                  const float *orig,
                                  const float *dir,
                                  const bool holes,
                                  int *r_face,
                                  int *r_loops,
                                  const bool fallback)
{
  Object *sheet = nullptr;
  int face_id = 0;
  if (orig != nullptr && dir != nullptr) {
    float d[3];
    copy_v3_v3(d, dir);
    if (normalize_v3(d) > 1.0e-8f) {
      feature_ray_sheet_face(C, ob, orig, d, &sheet, &face_id);
    }
  }
  if (sheet == nullptr && fallback) {
    /* The face the sketch was put on. */
    sheet = sketch_noted_host(ob);
    const ID *id = static_cast<const ID *>(ob->data);
    const IDProperty *prop = (id->properties != nullptr) ?
                                 IDP_GetPropertyTypeFromGroup(
                                     id->properties, "sketch_host_face", IDP_INT) :
                                 nullptr;
    face_id = (prop != nullptr) ? IDP_int_get(prop) : 0;
  }
  Vector<SheetOutlineLoop> loops;
  if (sheet == nullptr || face_id == 0 || !ed_sheet_face_outline(sheet, face_id, loops)) {
    return -1;
  }
  float to_world[4][4], to_sketch[4][4];
  feature_sketch_to_world(ob, sk, to_world);
  invert_m4_m4(to_sketch, to_world);
  *r_face = face_id;
  *r_loops = int(loops.size());
  const int points_before = sk->points_num;
  const int ents_before = sk->entities_num;
  const int added = sketch_add_face_outline(sk, to_sketch, loops, holes);
  if (added > 0) {
    sketch_face_link_add(ob, sheet, face_id, holes, sk, points_before, ents_before);
  }
  return added;
}

/**
 * Bring sheet geometry into the sketch on \a ob as linked fixed curves and points: with
 * \a section, where the sketch plane cuts each visible sheet (the selected sheets when any is
 * selected); otherwise the vertices, edges and faces selected on the visible sheets. \return False when there was nothing to take.
 */
static bool sketch_use_sheet_refs(bContext *C, Object *ob, Sketch *sk, const bool section, SheetRefCounts &r_counts)
{
  float to_world[4][4], to_sketch[4][4];
  feature_sketch_to_world(ob, sk, to_world);
  invert_m4_m4(to_sketch, to_world);
  Vector<Object *> sheets;
  bool any_selected = false;
  CTX_DATA_BEGIN (C, Object *, it, visible_objects) {
    if (it != ob && ((it->type == OB_SURF && ed_sheet_is_body(it)) ||
                     (section && it->type == OB_MESH))) {
      sheets.append(it);
      any_selected |= (it->base_flag & BASE_SELECTED) != 0;
    }
  }
  CTX_DATA_END;
  auto take = [&](Object *sheet, const int kind, const int face_id, const bool holes, const Span<int> ids) {
    Vector<SheetOutlineLoop> loops;
    Vector<float3> verts;
    Vector<int> identity;
    if (!sketch_sheet_ref_geometry(sheet, kind, face_id, ids, to_world, loops, verts,
                                   CTX_data_ensure_evaluated_depsgraph(C), &identity)) {
      return 0;
    }
    const int points_before = sk->points_num;
    const int ents_before = sk->entities_num;
    const int added = sketch_add_sheet_ref(sk, to_sketch, kind, loops, verts, holes);
    if (added > 0) {
      sketch_sheet_link_add(ob, sheet, kind, face_id, holes,
                           identity.is_empty() ? ids : identity.as_span(),
                           sk, points_before, ents_before);
    }
    return added;
  };
  for (Object *sheet : sheets) {
    if (section) {
      if (any_selected && (sheet->base_flag & BASE_SELECTED) == 0) {
        continue;
      }
      const int added = take(sheet, SHEET_REF_SECTION, 0, false, {});
      r_counts.sections += added > 0;
      r_counts.curves += added;
      continue;
    }
    Vector<int> edges, verts, faces;
    ed_sheet_selection(sheet, edges, verts, faces);
    if (!edges.is_empty()) {
      const int added = take(sheet, SHEET_REF_EDGES, 0, false, edges);
      r_counts.edges += (added > 0) ? int(edges.size()) : 0;
      r_counts.curves += added;
    }
    if (!verts.is_empty()) {
      r_counts.verts += take(sheet, SHEET_REF_VERTS, 0, false, verts);
    }
    for (const int face_id : faces) {
      const int added = take(sheet, SHEET_REF_FACE, face_id, true, {});
      r_counts.faces += added > 0;
      r_counts.curves += added;
    }
  }
  return r_counts.curves + r_counts.verts > 0;
}

/**
 * J on a sheet edge: the edge projected into the sketch, linked to the sheet so it follows edits.
 * \return The number of curves added.
 */
static int sketch_project_sheet_edge(Object *ob, Sketch *sk, Object *sheet, const int edge_id)
{
  float to_world[4][4], to_sketch[4][4];
  feature_sketch_to_world(ob, sk, to_world);
  invert_m4_m4(to_sketch, to_world);
  Vector<SheetOutlineLoop> loops;
  Vector<float3> verts;
  const Span<int> ids(&edge_id, 1);
  if (!sketch_sheet_ref_geometry(sheet, SHEET_REF_EDGES, 0, ids, to_world, loops, verts)) {
    return 0;
  }
  const int points_before = sk->points_num;
  const int ents_before = sk->entities_num;
  const int added = sketch_add_sheet_ref(sk, to_sketch, SHEET_REF_EDGES, loops, verts, false);
  if (added > 0) {
    sketch_sheet_link_add(ob, sheet, SHEET_REF_EDGES, 0, false, ids, sk, points_before, ents_before);
  }
  return added;
}

static void sketch_sheet_refs_note(const SheetRefCounts &n, const bool section, char *r_text, const size_t len)
{
  if (section) {
    BLI_snprintf(r_text, len, "已把草图平面和 %d 个模型的交线引用进草图（%d 条，关联：模型改了会跟着更新）", n.sections, n.curves);
  }
  else {
    BLI_snprintf(r_text, len, "已引用选中的 %d 条边、%d 个点、%d 张面（%d 条曲线，关联：sheet 改了会跟着更新）", n.edges, n.verts, n.faces, n.curves);
  }
}

static wmOperatorStatus sketch_use_sheet_refs_exec(bContext *C, wmOperator *op)
{
  Object *ob = feature_sketch_object(C);
  Sketch *sk = (ob != nullptr) ? BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr) : nullptr;
  if (sk == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  const bool section = RNA_enum_get(op->ptr, "source") == 1;
  SheetRefCounts counts;
  if (!sketch_use_sheet_refs(C, ob, sk, section, counts)) {
    BKE_sketch_free(sk);
    BKE_report(op->reports, RPT_ERROR,
               section ? "The sketch plane does not cut a visible sheet or mesh" :
                         "Nothing is selected on a visible sheet (Alt+1/2/3, then click)");
    return OPERATOR_CANCELLED;
  }
  const char *err = nullptr;
  SketchSolveResult info;
  /* Curves through fixed points need a solve to pass through them. */
  if (!BKE_sketch_solve(sk, &info, &err) || !sketch_replace_splines(C, ob, sk, &err)) {
    BKE_sketch_free(sk);
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Could not solve the sketch");
    return OPERATOR_CANCELLED;
  }
  BKE_sketch_write_id(static_cast<ID *>(ob->data), sk);
  BKE_sketch_free(sk);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, ob->data);
  char note[256];
  sketch_sheet_refs_note(counts, section, note, sizeof(note));
  BKE_report(op->reports, RPT_INFO, note);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_use_sheet_refs(wmOperatorType *ot)
{
  ot->name = "Reference Sheet Elements";
  ot->idname = "CURVE_OT_sketch_use_sheet_refs";
  ot->description =
      "Bring sheet geometry into the active sketch as fixed curves and points linked to the sheet: "
      "the vertices, edges and faces selected on visible sheets, or where the sketch plane cuts them";
  ot->exec = sketch_use_sheet_refs_exec;
  ot->poll = feature_sketch_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem items[] = {
      {0, "SELECTION", 0, "Selected Elements", "The vertices, edges and faces selected on visible sheets"},
      {1, "SECTION", 0, "Intersection", "Where the sketch plane cuts selected sheets or meshes, or all visible ones"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "source", items, 0, "Source", "");
}

namespace sheet_op {

}  // namespace sheet_op

/** The sketch regions a step recorded. */
static Vector<CurveHistRegion> feature_step_regions(const CurveHistStep &step)
{
  Vector<CurveHistRegion> use;
  for (const CurveHistRegion &key : listbase_typed<CurveHistRegion>(step.regions)) {
    use.append(key);
  }
  return use;
}

wmOperatorStatus ed_sheet_imprint_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  if (step->flag & CU_HIST_IMPRINT_CURVE) {
    return ed_sheet_imprint_curve_history_exec(C, op, step);
  }
  Object *sheet = step->out_surf;
  const CurveHistInput *in = step->inputs.first();
  Object *sketch_ob = (in != nullptr) ? in->ob : nullptr;
  const CurveHistRef *ref = step->refs.first();
  if (sheet == nullptr || sheet->data == nullptr || sketch_ob == nullptr ||
      !feature_is_sketch(sketch_ob) || ref == nullptr)
  {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the sketch or the body is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  sheet_op::Body body = sheet_op::body_of(sheet);
  const sheet_op::Result r = sheet_op::imprint(
      body, sketch_ob, *ref, feature_step_regions(*step), sheet_op::replay_context(*step));
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  DEG_id_tag_update(static_cast<ID *>(sheet->data), ID_RECALC_GEOMETRY);
  (void)C;
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sketch_imprint_exec(bContext *C, wmOperator *op)
{
  /* The sketch to press in: the active one, else a selected one -- the sheet it was drawn on
   * is then the active object, as after a pick on that sheet. */
  Object *ob = feature_sketch_object(C);
  if (ob == nullptr) {
    CTX_DATA_BEGIN (C, Object *, other, selected_objects) {
      if (feature_is_sketch(other)) {
        ob = other;
        break;
      }
    }
    CTX_DATA_END;
  }
  Sketch *sk = (ob != nullptr) ? BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr) : nullptr;
  if (sk == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  Object *sheet = sketch_noted_host(ob);
  const ID *sid = static_cast<const ID *>(ob->data);
  const IDProperty *fprop = (sid->properties != nullptr) ?
                                IDP_GetPropertyTypeFromGroup(sid->properties,
                                                             "sketch_host_face",
                                                             IDP_INT) :
                                nullptr;
  int face_id = (fprop != nullptr) ? IDP_int_get(fprop) : 0;
  BKE_sketch_free(sk);
  if (sheet == nullptr || face_id == 0) {
    BKE_report(op->reports, RPT_ERROR, "Put the sketch on a sheet face first");
    return OPERATOR_CANCELLED;
  }
  /* Named before the press, which splits it: a replay finds the face by what it came from. */
  CurveHistRef face_ref;
  ed_sheet_ref_face_make(sheet, face_id, face_ref);
  int regions = 0;
  const char *err = "The sketch has no closed region";
  Vector<int> regions_pressed;
  Vector<CurveHistRegion> keys;
  /* A body no step builds has nothing a replay starts it from: pressed in again, the loops would
   * go into a face they are already in. */
  const bool record = !ed_curve_history_replaying() &&
                      ed_curve_history_rebuilds(CTX_data_main(C), sheet);
  /* The faces it makes carry the step it is recorded as: a pull after it names them by that. */
  const int pressed = sketch_imprint_run(ob,
                                         sheet,
                                         face_id,
                                         {},
                                         &keys,
                                         &regions,
                                         &regions_pressed,
                                         &err,
                                         record ? ed_curve_history_step_id_now(C) : 0);
  if (pressed < 1) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (record) {
    ed_curve_history_append_sheet_imprint(C, sheet, ob, &face_ref, keys);
  }
  /* Each region remembers the sketch that pressed it in, so a later change of the plate keeps
   * the two together: that is the tie E7c wanted. */
  if (Sketch *writable = BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr)) {
    BKE_sketch_free(writable);
    Curve *cu = id_cast<Curve *>(sheet->data);
    for (const int region : regions_pressed) {
      Vector<int> boundary;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id == region) {
          boundary.append(edge.edge_id);
        }
      }
      sketch_imprint_link_add(ob, sheet, region, boundary);
    }
  }
  /* History/link updates can evaluate the sheet before the final topology is recorded.
   * Invalidate both the data copy and the object's shared display mesh after those updates. */
  DEG_id_tag_update(static_cast<ID *>(sheet->data), ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&sheet->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, sheet->data);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Pressed %d loop%s of %d region%s into the face: pull the inner region to raise "
              "it",
              pressed,
              pressed == 1 ? "" : "s",
              regions,
              regions == 1 ? "" : "s");
  return OPERATOR_FINISHED;
}

static bool sketch_imprint_poll(bContext *C)
{
  if (CTX_data_edit_object(C) != nullptr) {
    return false;
  }
  if (feature_sketch_object(C) != nullptr) {
    return true;
  }
  /* A sketch selected beside the sheet it was drawn on. */
  CTX_DATA_BEGIN (C, Object *, other, selected_objects) {
    if (feature_is_sketch(other)) {
      return true;
    }
  }
  CTX_DATA_END;
  return false;
}

void CURVE_OT_sketch_imprint_on_face(wmOperatorType *ot)
{
  ot->name = "Press Sketch Region into Face";
  ot->idname = "CURVE_OT_sketch_imprint_on_face";
  ot->description =
      "Cut the picked closed regions of the active sketch into the sheet face the sketch was put "
      "on, so the inner area becomes a face of its own that a pull raises";
  ot->exec = sketch_imprint_exec;
  ot->poll = sketch_imprint_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

/** The sketch, the body it is on and the face of it; false with `r_err`. */
static bool sketch_relief_inputs(Object *sketch_ob, Object **r_sheet, int *r_face_id, const char **r_err)
{
  *r_sheet = sketch_noted_host(sketch_ob);
  const ID *sid = static_cast<const ID *>(sketch_ob->data);
  const IDProperty *fprop = (sid->properties != nullptr) ?
                                IDP_GetPropertyTypeFromGroup(sid->properties,
                                                             "sketch_host_face",
                                                             IDP_INT) :
                                nullptr;
  *r_face_id = (fprop != nullptr) ? IDP_int_get(fprop) : 0;
  if (*r_sheet == nullptr || *r_face_id == 0) {
    *r_err = "Put the sketch on a sheet face first";
    return false;
  }
  return true;
}

static wmOperatorStatus sketch_relief_displace_exec(bContext *C, wmOperator *op)
{
  Object *sketch_ob = feature_sketch_object(C);
  if (sketch_ob == nullptr) {
    CTX_DATA_BEGIN (C, Object *, other, selected_objects) {
      if (feature_is_sketch(other)) {
        sketch_ob = other;
        break;
      }
    }
    CTX_DATA_END;
  }
  if (sketch_ob == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  Object *sheet = nullptr;
  int face_id = 0;
  const char *err = "The sketch has no closed region";
  if (!sketch_relief_inputs(sketch_ob, &sheet, &face_id, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  SheetReliefParams params;
  ed_sheet_relief_props_read(op, params);
  /* Named before the press: a replay finds the face it went into by what it came from. */
  CurveHistRef face_ref;
  ed_sheet_ref_face_make(sheet, face_id, face_ref);
  SheetReliefReport report;
  Vector<CurveHistRegion> keys;
  const int raised = sketch_relief_run(
      sketch_ob, sheet, face_id, params, &err, &report, {}, &keys);
  if (raised < 0) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  const bool recorded = !ed_curve_history_replaying() &&
                        !BLI_listbase_is_empty(&id_cast<Curve *>(sheet->data)->hist_steps) &&
                        ed_curve_history_append_sheet_fade(
                            C, sheet, sketch_ob, &face_ref, params, keys);
  DEG_id_tag_update(static_cast<ID *>(sheet->data), ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, sheet->data);
  ed_sheet_relief_report_store(C, report);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Raised %d region%s up to %.4g over a width of %.4g, %dx%d rows%s",
              raised,
              raised == 1 ? "" : "s",
              report.height,
              report.width,
              report.rows_u,
              report.rows_v,
              recorded ? "" : "; the body has no history, so the relief is not replayed");
  if (report.image_step > 1.0e-4f * std::max(report.height, 1.0e-30f)) {
    BKE_reportf(op->reports,
                RPT_INFO,
                "The image steps by %.3g (8 bit); a 16 bit image is smooth",
                report.image_step);
  }
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_relief_displace(wmOperatorType *ot)
{
  ot->name = "Relief from Sketch Region";
  ot->idname = "CURVE_OT_sketch_relief_displace";
  ot->description =
      "Press the picked regions of the sketch into the sheet face it was put on and raise them "
      "by a height that is zero on their outline. No Boolean: the faces around keep their "
      "surfaces. Fade meets the face around tangent";
  ot->exec = sketch_relief_displace_exec;
  ot->poll = sketch_imprint_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_sheet_relief_props_define(ot, CU_RELIEF_FADE, false);
}

namespace sheet_op {

}  // namespace sheet_op

wmOperatorStatus ed_sheet_fade_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *sheet = step->out_surf;
  const CurveHistInput *in = step->inputs.first();
  Object *sketch_ob = (in != nullptr) ? in->ob : nullptr;
  const CurveHistRef *ref = step->refs.first();
  if (sheet == nullptr || sheet->data == nullptr || sketch_ob == nullptr ||
      !feature_is_sketch(sketch_ob) || ref == nullptr)
  {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: the sketch or the body is gone", step->step_id);
    return OPERATOR_CANCELLED;
  }
  /* The regions it pressed in, by their curves; older steps go by the picks. */
  sheet_op::Body body = sheet_op::body_of(sheet);
  const sheet_op::Result r = sheet_op::fade(body,
                                            sketch_ob,
                                            *ref,
                                            ed_curve_history_relief_read(step),
                                            feature_step_regions(*step),
                                            sheet_op::replay_context(*step));
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  DEG_id_tag_update(static_cast<ID *>(sheet->data), ID_RECALC_GEOMETRY);
  (void)C;
  return OPERATOR_FINISHED;
}

/** \} */

/** Move \a ob's linked points to where the model is now, solve, and write the sketch back.
 * \return The number of points that moved, or -1 when nothing is linked. */
static int sketch_refresh_links_run(bContext *C, Object *ob, int *r_lost, const char **r_err)
{
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr);
  if (sk == nullptr) {
    if (r_err != nullptr) {
      *r_err = "Not a sketch";
    }
    return -1;
  }
  int lost = 0;
  const int moved = session_links_refresh(C, ob, sk, &lost);
  const char *err = nullptr;
  SketchSolveResult info;
  if (moved < 0) {
    BKE_sketch_free(sk);
    if (r_lost != nullptr) {
      *r_lost = 0;
    }
    return -1;
  }
  if (!BKE_sketch_solve(sk, &info, &err) || !sketch_replace_splines(C, ob, sk, &err)) {
    BKE_sketch_free(sk);
    if (r_err != nullptr) {
      *r_err = (err != nullptr) ? err : "Could not solve the sketch";
    }
    return -1;
  }
  sketch_offset_links_settle(ob, sk);
  BKE_sketch_write_id(static_cast<ID *>(ob->data), sk);
  BKE_sketch_free(sk);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, ob->data);
  if (r_lost != nullptr) {
    *r_lost = lost;
  }
  return moved;
}

/** The sketches that name \a sheet in `sketch_face_links` or `sketch_offset_links`. */
static bool sketch_refers_to_sheet(Object *sketch_ob, const Object *sheet)
{
  const char *name = sheet->id.name + 2;
  for (const char *group : {SKETCH_FACE_LINKS_GROUP, SKETCH_OFFSET_LINKS_GROUP}) {
    ID *id = static_cast<ID *>(sketch_ob->data);
    const IDProperty *sys = IDP_ID_system_properties_get(id);
    const IDProperty *links = (sys != nullptr) ?
                                  IDP_GetPropertyTypeFromGroup(sys, group, IDP_GROUP) :
                                  nullptr;
    if (links == nullptr) {
      continue;
    }
    for (const IDProperty &link : links->data.group) {
      const IDProperty *at = IDP_GetPropertyTypeFromGroup(&link, "ob", IDP_STRING);
      if (at != nullptr && STREQ(IDP_string_get(at), name)) {
        return true;
      }
      /* A single curve's offset names its source by entity only; a face or point link is what
       * ties a sketch to a sheet, so nothing else is followed here. */
    }
  }
  return false;
}

int ed_sketch_follow_sheet(bContext *C, Object *sheet)
{
  if (C == nullptr || sheet == nullptr || sheet->type != OB_SURF) {
    return 0;
  }
  Main *bmain = CTX_data_main(C);
  int moved = 0;
  for (Object *ob = static_cast<Object *>(bmain->objects.first_); ob != nullptr;
       ob = static_cast<Object *>(ob->id.next))
  {
    if (!feature_is_sketch(ob) || !sketch_refers_to_sheet(ob, sheet)) {
      continue;
    }
    int lost = 0;
    const char *err = nullptr;
    const int m = sketch_refresh_links_run(C, ob, &lost, &err);
    if (m > 0) {
      moved += m;
    }
    if (m < 0 && err != nullptr) {
      /* Old geometry stays, and the user hears about it: a sketch left behind quietly is worse
       * than one that says it could not follow. */
      BKE_reportf(CTX_wm_reports(C), RPT_WARNING, "%s: %s", ob->id.name + 2, err);
    }
  }
  return moved;
}

static wmOperatorStatus sketch_refresh_links_exec(bContext *C, wmOperator *op)
{
  Object *ob = feature_sketch_object(C);
  if (ob == nullptr || !feature_is_sketch(ob)) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  int lost = 0;
  const char *err = nullptr;
  const int moved = sketch_refresh_links_run(C, ob, &lost, &err);
  if (moved < 0) {
    BKE_report(op->reports,
               RPT_INFO,
               (err != nullptr) ? err : "The sketch has no projections linked to the model");
    return OPERATOR_CANCELLED;
  }
  RNA_int_set(op->ptr, "lost", lost);
  BKE_reportf(op->reports, RPT_INFO, "Moved %d linked points; %d references lost", moved, lost);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_refresh_links(wmOperatorType *ot)
{
  ot->name = "Update Sketch Projections";
  ot->idname = "CURVE_OT_sketch_refresh_links";
  ot->description =
      "Move the points the active sketch projected or referenced from meshes and sheets to where "
      "the model is now. A reference whose face, edges or vertices are gone keeps its geometry";
  ot->exec = sketch_refresh_links_exec;
  ot->poll = feature_sketch_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_int(ot->srna, "lost", 0, 0, INT_MAX, "Lost", "", 0, 1000);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}

static wmOperatorStatus sketch_use_face_edges_exec(bContext *C, wmOperator *op)
{
  Object *ob = feature_sketch_object(C);
  Sketch *sk = (ob != nullptr) ? BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr) :
                                 nullptr;
  if (sk == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  float orig[3], dir[3];
  const bool ray = RNA_struct_property_is_set(op->ptr, "ray_origin");
  RNA_float_get_array(op->ptr, "ray_origin", orig);
  RNA_float_get_array(op->ptr, "ray_direction", dir);
  int face_id = 0, loops_num = 0;
  const int added = sketch_use_face_edges(C,
                                          ob,
                                          sk,
                                          ray ? orig : nullptr,
                                          ray ? dir : nullptr,
                                          RNA_boolean_get(op->ptr, "holes"),
                                          &face_id,
                                          &loops_num);
  if (added < 0) {
    BKE_sketch_free(sk);
    BKE_report(op->reports,
               RPT_ERROR,
               "No sheet face: put the sketch on a face first, or click one");
    return OPERATOR_CANCELLED;
  }
  BKE_sketch_write_id(static_cast<ID *>(ob->data), sk);
  sketch_replace_splines(C, ob, sk, nullptr);
  BKE_sketch_free(sk);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, ob->data);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Added %d curves from %d loops of face %d",
              added,
              loops_num,
              face_id);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sketch_use_face_edges_invoke(bContext *C,
                                                     wmOperator *op,
                                                     const wmEvent *event)
{
  ARegion *region = CTX_wm_region(C);
  if (region != nullptr && CTX_wm_view3d(C) != nullptr && event != nullptr) {
    float orig[3], dir[3];
    const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
    /* From the near clip, so an ortho view does not start the ray behind the face. */
    ED_view3d_win_to_ray_clipped(
        CTX_data_ensure_evaluated_depsgraph(C), region, CTX_wm_view3d(C), mval, orig, dir, false);
    Object *sheet = nullptr;
    int face_id = 0;
    /* Over a face, that face; elsewhere the face the sketch is on. */
    if (feature_ray_sheet_face(C, feature_sketch_object(C), orig, dir, &sheet, &face_id)) {
      RNA_float_set_array(op->ptr, "ray_origin", orig);
      RNA_float_set_array(op->ptr, "ray_direction", dir);
    }
  }
  return sketch_use_face_edges_exec(C, op);
}

void CURVE_OT_sketch_use_face_edges(wmOperatorType *ot)
{
  ot->name = "Use Face Edges";
  ot->idname = "CURVE_OT_sketch_use_face_edges";
  ot->description =
      "Add the edges of a sheet face to the active sketch as fixed curves: the face under the "
      "cursor, or the face the sketch was put on. Lines and circles stay lines and arcs";
  ot->exec = sketch_use_face_edges_exec;
  ot->invoke = sketch_use_face_edges_invoke;
  ot->poll = feature_sketch_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_float_vector_xyz(ot->srna,
                                               "ray_origin",
                                               3,
                                               nullptr,
                                               -1.0e6f,
                                               1.0e6f,
                                               "Ray Origin",
                                               "World-space start of a ray to the face. Unset "
                                               "uses the face the sketch was put on",
                                               -100.0f,
                                               100.0f);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  static const float down[3] = {0.0f, 0.0f, -1.0f};
  prop = RNA_def_float_vector(ot->srna,
                              "ray_direction",
                              3,
                              down,
                              -1.0f,
                              1.0f,
                              "Ray Direction",
                              "World-space direction of the ray",
                              -1.0f,
                              1.0f);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  RNA_def_boolean(ot->srna, "holes", true, "Holes", "Also add the hole loops of the face");
}

enum {
  SKETCH_OFFSET_AUTO = 0,
  SKETCH_OFFSET_CURVE = 1,
  SKETCH_OFFSET_LOOP = 2,
  SKETCH_OFFSET_REGION = 3,
  SKETCH_OFFSET_PICKED = 4,
};

static wmOperatorStatus sketch_offset_exec(bContext *C, wmOperator *op)
{
  Object *ob = feature_sketch_object(C);
  Sketch *sk = (ob != nullptr) ? BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr) :
                                 nullptr;
  if (sk == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  float xy[2];
  RNA_float_get_array(op->ptr, "location", xy);
  const float distance = RNA_float_get(op->ptr, "distance");
  /* Unset target keeps the old switch: loop offsets a chain, or the face when the curves only
   * touch; otherwise only the nearest curve. */
  int target = SKETCH_OFFSET_AUTO;
  if (RNA_struct_property_is_set(op->ptr, "target")) {
    target = RNA_enum_get(op->ptr, "target");
  }
  else if (!RNA_boolean_get(op->ptr, "loop")) {
    target = SKETCH_OFFSET_CURVE;
  }
  const int ent = session_nearest_curve(sk, xy, 1.0e30f);
  const char *err = nullptr;
  const char *why = nullptr;
  bool done = false;
  if (target == SKETCH_OFFSET_PICKED) {
    done = session_offset_picked(sk, distance, ob) > 0;
    why = "No picked sketch region, or its outline is not lines and arcs";
  }
  else if (target == SKETCH_OFFSET_REGION) {
    done = session_offset_region(sk, xy, distance, ob);
    why = "No face there, or its outline is not lines and arcs, or an arc would shrink away";
  }
  else if (target == SKETCH_OFFSET_CURVE) {
    done = ent >= 0 && session_offset_entity(sk, ent, xy, distance, ob);
    why = "Only a line, a circle or a free curve can be offset";
  }
  else if (target == SKETCH_OFFSET_LOOP) {
    done = ent >= 0 && session_offset_loop(sk, ent, xy, distance, ob);
    why = "No closed chain of lines and arcs there, or an arc would shrink away";
  }
  else {
    if (ent >= 0) {
      done = session_offset_loop(sk, ent, xy, distance, ob);
    }
    if (!done) {
      done = session_offset_region(sk, xy, distance, ob);
    }
    why = "No closed chain of lines and arcs there, or an arc would shrink away";
  }
  SketchSolveResult info;
  if (!done || !BKE_sketch_solve(sk, &info, &err) || !sketch_replace_splines(C, ob, sk, &err)) {
    BKE_sketch_free(sk);
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : why);
    return OPERATOR_CANCELLED;
  }
  sketch_offset_links_settle(ob, sk);
  BKE_sketch_write_id(static_cast<ID *>(ob->data), sk);
  BKE_sketch_free(sk);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, ob->data);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_offset(wmOperatorType *ot)
{
  ot->name = "Offset Sketch Curves";
  ot->idname = "CURVE_OT_sketch_offset";
  ot->description =
      "Offset sketch geometry: a closed chain, one curve, the outer loop of the face under a "
      "point, or each picked face. A face offsets inward. A chain or a curve offsets toward the "
      "point";
  ot->exec = sketch_offset_exec;
  ot->poll = feature_sketch_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_vector(ot->srna,
                       "location",
                       2,
                       nullptr,
                       -1.0e6f,
                       1.0e6f,
                       "Location",
                       "Point in sketch coordinates: picks the curve, the side, or the face",
                       -100.0f,
                       100.0f);
  RNA_def_float_distance(
      ot->srna, "distance", 0.1f, 1.0e-5f, 1.0e6f, "Distance", "Offset distance", 1.0e-4f, 100.0f);
  RNA_def_boolean(ot->srna,
                  "loop",
                  true,
                  "Loop",
                  "With Target left unset: offset the closed chain, or the face when the curves "
                  "only touch. Off keeps only the nearest curve");
  static const EnumPropertyItem target_items[] = {
      {SKETCH_OFFSET_AUTO,
       "AUTO",
       0,
       "Auto",
       "Closed chain of the nearest curve, or the face under the point when the curves only touch"},
      {SKETCH_OFFSET_CURVE, "CURVE", 0, "Curve", "Only the curve nearest to the point"},
      {SKETCH_OFFSET_LOOP, "LOOP", 0, "Loop", "The closed chain of shared endpoints"},
      {SKETCH_OFFSET_REGION,
       "REGION",
       0,
       "Region",
       "Outer loop of the face that contains the point, inward"},
      {SKETCH_OFFSET_PICKED,
       "PICKED",
       0,
       "Picked",
       "Outer loop of each picked face, inward"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna,
               "target",
               target_items,
               SKETCH_OFFSET_AUTO,
               "Target",
               "What to offset. Unset keeps Loop as the switch between a chain and one curve");
}

static wmOperatorStatus sketch_selftest_exec(bContext * /*C*/, wmOperator *op)
{
  char err[2048] = {0};
  if (!BKE_sketch_selftest(err, sizeof(err))) {
    BKE_reportf(op->reports, RPT_ERROR, "Sketch self-test failed: %s", err);
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, "Sketch self-test passed");
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_selftest(wmOperatorType *ot)
{
  ot->name = "Sketch Self-Test";
  ot->idname = "CURVE_OT_sketch_selftest";
  ot->description = "Run the sketch solver and region checks";
  ot->exec = sketch_selftest_exec;
  ot->flag = OPTYPE_INTERNAL;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Interactive extrude
 * \{ */

enum {
  FEATURE_OP_AUTO = -1,
  FEATURE_OP_NEW = 0,
  FEATURE_OP_UNION = 1,
  FEATURE_OP_DIFFERENCE = 2,
  FEATURE_OP_INTERSECT = 3,
};

struct FeatureModal {
  Object *sketch_ob = nullptr;
  Object *target = nullptr;
  ARegion *region = nullptr;
  ScrArea *area = nullptr;
  void *draw = nullptr;
  /** World space. */
  float normal[3] = {0.0f, 0.0f, 1.0f};
  float origin[3] = {0.0f, 0.0f, 0.0f};
  /** Screen pixels per unit of depth along `normal`, and their direction on screen. */
  float axis_px[2] = {0.0f, 1.0f};
  float px_per_unit = 1.0f;
  int start_mval[2] = {0, 0};
  float depth = 0.0f;
  float start_depth = 0.0f;
  int operation = FEATURE_OP_AUTO;
  bool through_all = false;
  /** Emboss: the far end follows the face the sketch is on. */
  bool from_face = false;
  bool symmetric = false;
  /** Draft of the walls in radians; with `edit_draft` the mouse and typed numbers set it. */
  float draft = 0.0f;
  float start_draft = 0.0f;
  bool edit_draft = false;
  /** Selected open curves: a ruled sheet, not a solid from a region. */
  bool open_profile = false;
  NumInput num;
  char status[512] = "";
};

static bool feature_sketch_frame(const Object *ob, float r_origin[3], float r_normal[3]);
static bool feature_world_bounds(Object *ob, float r_min[3], float r_max[3]);
void sheet_note_ruled_carriers(Object *ob);
static bool feature_collect_open(bContext *C,
                                 Object *ob,
                                 bool assign_uids,
                                 bool selection_only,
                                 Vector<int> *r_uids,
                                 ListBaseT<Nurb> *r_world);

/**
 * True when any sample of the picked region, stepped just off the sketch plane, is inside
 * \a target. The single interior sample can sit in a hole the profile covers, which would
 * otherwise leave an extrude that still cuts the walls looking like a join.
 */
static bool feature_region_enters_body(Object *sketch_ob,
                                       Object *target,
                                       const float normal[3],
                                       const float depth)
{
  if (sketch_ob == nullptr || target == nullptr || !ed_sheet_is_body(target)) {
    return false;
  }
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(sketch_ob->data), nullptr);
  if (sk == nullptr) {
    return false;
  }
  float mn[3], mx[3];
  float size = 1.0f;
  if (feature_world_bounds(target, mn, mx)) {
    size = std::max(len_v3v3(mn, mx), 1.0e-3f);
  }
  const int sign = (depth >= 0.0f) ? 1 : -1;
  const Curve *body_cu = id_cast<Curve *>(target->data);
  uint32_t stamp = uint32_t(sk->points_num) * 131u + uint32_t(sk->entities_num) * 17u +
                   uint32_t(sk->region_picks_num) +
                   uint32_t(BLI_listbase_count(&body_cu->sheet_faces)) * 97u +
                   uint32_t(BLI_listbase_count(&body_cu->sheet_edges));
  for (const CurveSheetVertex &vert : body_cu->sheet_verts) {
    stamp ^= uint32_t(vert.co[0] * 1000.0f) * 13u;
    stamp ^= uint32_t(vert.co[1] * 1000.0f) * 29u;
    stamp ^= uint32_t(vert.co[2] * 1000.0f);
    break;
  }
  for (int a = 0; a < 3; a++) {
    stamp = stamp * 33u + uint32_t(normal[a] * 1000.0f);
  }
  const float(*world)[4] = sketch_ob->object_to_world().ptr();
  for (int a = 0; a < 4; a++) {
    for (int b = 0; b < 4; b++) {
      stamp = stamp * 33u + uint32_t(world[a][b] * 1000.0f);
    }
  }
  for (int i = 0; i < sk->points_num; i++) {
    stamp = stamp * 33u + uint32_t(sk->points[i].co[0] * 1000.0f);
    stamp = stamp * 33u + uint32_t(sk->points[i].co[1] * 1000.0f);
  }
  for (int i = 0; i < sk->region_picks_num * 3; i++) {
    stamp = stamp * 33u + uint32_t(sk->region_picks[i] * 1000.0f);
  }
  static Object *cached_sketch = nullptr;
  static Object *cached_target = nullptr;
  static int cached_sign = 0;
  static uint32_t cached_stamp = 0;
  static bool cached_enters = false;
  if (cached_sketch == sketch_ob && cached_target == target && cached_sign == sign &&
      cached_stamp == stamp)
  {
    BKE_sketch_free(sk);
    return cached_enters;
  }
  Vector<int> picked;
  SketchRegions *regions = feature_extrude_regions(sk, picked);
  if (regions == nullptr || picked.is_empty()) {
    BKE_sketch_regions_free(regions);
    BKE_sketch_free(sk);
    return false;
  }
  const int picked_num = int(picked.size());
  const float step = size * 2.0e-3f * float(sign);
  float to_world[4][4];
  feature_sketch_to_world(sketch_ob, sk, to_world);
  float frame[4][4], framed[4][4];
  BKE_sketch_region_basis(regions, picked[0], frame);
  mul_m4_m4m4(framed, to_world, frame);
  copy_m4_m4(to_world, framed);
  const float axis_x = std::max(len_v3(to_world[0]), 1.0e-6f);
  const float axis_y = std::max(len_v3(to_world[1]), 1.0e-6f);
  /* Finer than a wall this body can still be cut by. Straight edges otherwise contribute only
   * their corners, which can all sit in a hole or in the air. */
  const float pitch_x = std::max(size * 0.025f / axis_x, 1.0e-4f);
  const float pitch_y = std::max(size * 0.025f / axis_y, 1.0e-4f);
  bool enters = false;
  auto hit = [&](const float x, const float y) {
    const float local[3] = {x, y, 0.0f};
    float world[3], ahead[3];
    mul_v3_m4v3(world, to_world, local);
    madd_v3_v3v3fl(ahead, world, normal, step);
    return ed_sheet_contains_world(target, ahead);
  };
  for (int i = 0; i < picked_num && !enters; i++) {
    float minx = 1.0e30f, miny = 1.0e30f, maxx = -1.0e30f, maxy = -1.0e30f;
    bool any = false;
    for (int loop = regions->region_loops[picked[i]];
         loop < regions->region_loops[picked[i] + 1] && !enters;
         loop++)
    {
      float poly[64][2];
      const int n = BKE_sketch_region_loop_sample(sk, regions, loop, poly, 64);
      if (n < 2) {
        continue;
      }
      any = true;
      for (int k = 0; k < n; k++) {
        minx = std::min(minx, poly[k][0]);
        miny = std::min(miny, poly[k][1]);
        maxx = std::max(maxx, poly[k][0]);
        maxy = std::max(maxy, poly[k][1]);
      }
      for (int k = 0; k < n && !enters; k++) {
        const int k1 = (k + 1) % n;
        const float dx = poly[k1][0] - poly[k][0];
        const float dy = poly[k1][1] - poly[k][1];
        const int cuts = std::clamp(
            int(std::ceil(std::max(std::fabs(dx) / pitch_x, std::fabs(dy) / pitch_y))), 1, 24);
        for (int s = 0; s < cuts; s++) {
          const float u = (float(s) + 0.5f) / float(cuts);
          if (hit(poly[k][0] + dx * u, poly[k][1] + dy * u)) {
            enters = true;
            break;
          }
        }
      }
    }
    if (!any || enters) {
      continue;
    }
    const int nx = std::clamp(int(std::ceil((maxx - minx) / pitch_x)), 1, 12);
    const int ny = std::clamp(int(std::ceil((maxy - miny) / pitch_y)), 1, 8);
    for (int iy = 0; iy < ny && !enters; iy++) {
      for (int ix = 0; ix < nx && !enters; ix++) {
        const float x = minx + (maxx - minx) * ((float(ix) + 0.5f) / float(nx));
        const float y = miny + (maxy - miny) * ((float(iy) + 0.5f) / float(ny));
        if (BKE_sketch_region_contains(sk, regions, picked[i], x, y) && hit(x, y)) {
          enters = true;
        }
      }
    }
  }
  cached_sketch = sketch_ob;
  cached_target = target;
  cached_sign = sign;
  cached_stamp = stamp;
  cached_enters = enters;
  BKE_sketch_regions_free(regions);
  BKE_sketch_free(sk);
  return enters;
}

/** The operation an automatic extrude does: cut where it goes into the body, else join. */
static int feature_resolve_operation(Object *sketch_ob,
                                     Object *target,
                                     const float origin[3],
                                     const float normal[3],
                                     const float depth,
                                     const int operation)
{
  if (operation != FEATURE_OP_AUTO) {
    return operation;
  }
  if (target == nullptr) {
    return FEATURE_OP_NEW;
  }
  float lo = 0.0f, hi = 0.0f;
  float size = 1.0f;
  if (ed_sheet_is_body(target)) {
    Curve *cu = id_cast<Curve *>(target->data);
    float mn[3] = {1.0e30f, 1.0e30f, 1.0e30f}, mx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
    for (const Nurb &nu : cu->nurb) {
      for (int i = 0; nu.bp != nullptr && i < nu.pntsu * std::max<int>(nu.pntsv, 1); i++) {
        minmax_v3v3_v3(mn, mx, nu.bp[i].vec);
      }
    }
    size = std::max(len_v3v3(mn, mx), 1.0e-3f);
  }
  (void)lo;
  (void)hi;
  const float step = size * 2.0e-3f * ((depth >= 0.0f) ? 1.0f : -1.0f);
  float ahead[3];
  madd_v3_v3v3fl(ahead, origin, normal, step);
  if (ed_sheet_contains_world(target, ahead) ||
      feature_region_enters_body(sketch_ob, target, normal, depth))
  {
    return FEATURE_OP_DIFFERENCE;
  }
  return FEATURE_OP_UNION;
}

static bool feature_sketch_frame(const Object *ob, float r_origin[3], float r_normal[3]);

static bool feature_sheet_usable(const Object *ob, const Object *sketch_ob)
{
  return ob != nullptr && ob != sketch_ob && ed_sheet_is_body(ob) && ob->data != nullptr &&
         !ID_IS_LINKED(ob) && !ID_IS_LINKED(ob->data);
}

static bool feature_object_in_file(const bContext *C, const Object *ob)
{
  Main *bmain = CTX_data_main(C);
  if (bmain == nullptr || ob == nullptr) {
    return false;
  }
  return BLI_findindex(&bmain->objects, ob) != -1;
}

/** World bounds of the surface control points. */
static bool feature_world_bounds(Object *ob, float r_min[3], float r_max[3])
{
  Curve *cu = id_cast<Curve *>(ob->data);
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  bool any = false;
  r_min[0] = r_min[1] = r_min[2] = 1.0e30f;
  r_max[0] = r_max[1] = r_max[2] = -1.0e30f;
  for (Nurb &nu : cu->nurb) {
    const int count = nu.pntsu * std::max(nu.pntsv, 1);
    if (nu.bp == nullptr) {
      continue;
    }
    for (int i = 0; i < count; i++) {
      float world[3];
      mul_v3_m4v3(world, mat, nu.bp[i].vec);
      minmax_v3v3_v3(r_min, r_max, world);
      any = true;
    }
  }
  return any;
}

/** The sketch plane touches this body: a point just off the plane is inside, or the plane
 * meets the body bounds. */
static bool feature_sheet_touches(Object *sheet,
                                  const float origin[3],
                                  const float normal[3],
                                  float *r_dist)
{
  float mn[3], mx[3];
  if (!feature_world_bounds(sheet, mn, mx)) {
    return false;
  }
  const float diag = std::max(len_v3v3(mn, mx), 1.0e-3f);
  const float reach = std::max(diag * 1.0e-3f, 1.0e-4f);
  float probe[3];
  if (ed_sheet_contains_world(sheet, origin)) {
    *r_dist = 0.0f;
    return true;
  }
  madd_v3_v3v3fl(probe, origin, normal, reach);
  if (ed_sheet_contains_world(sheet, probe)) {
    *r_dist = 0.0f;
    return true;
  }
  madd_v3_v3v3fl(probe, origin, normal, -reach);
  if (ed_sheet_contains_world(sheet, probe)) {
    *r_dist = 0.0f;
    return true;
  }
  float closest[3];
  for (int i = 0; i < 3; i++) {
    closest[i] = std::clamp(origin[i], mn[i], mx[i]);
  }
  *r_dist = len_v3v3(closest, origin);
  return *r_dist <= diag * 0.02f;
}

/** A selected sheet, else the one open with the sketch, else the body the sketch is drawn on. */
static Object *feature_target(bContext *C, const Object *sketch_ob)
{
  Object *active = CTX_data_active_object(C);
  if (feature_sheet_usable(active, sketch_ob)) {
    return active;
  }
  Object *selected = nullptr;
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (selected == nullptr && feature_sheet_usable(ob, sketch_ob)) {
      selected = ob;
    }
  }
  CTX_DATA_END;
  if (selected != nullptr) {
    return selected;
  }
  if (session_live != nullptr && session_live->ob == sketch_ob &&
      feature_object_in_file(C, session_live->host) &&
      feature_sheet_usable(session_live->host, sketch_ob))
  {
    return session_live->host;
  }
  if (Object *noted = sketch_noted_host(sketch_ob)) {
    if (feature_object_in_file(C, noted) && feature_sheet_usable(noted, sketch_ob)) {
      return noted;
    }
  }

  float origin[3], normal[3];
  const bool framed = feature_sketch_frame(sketch_ob, origin, normal);
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (bmain == nullptr || scene == nullptr || view_layer == nullptr) {
    return nullptr;
  }
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Object *only = nullptr;
  int count = 0;
  Object *nearest = nullptr;
  float nearest_dist = 1.0e30f;
  for (Base &base : *BKE_view_layer_object_bases_get(view_layer)) {
    Object *ob = base.object;
    if (ob == nullptr || (base.flag & BASE_ENABLED_VIEWPORT) == 0 ||
        !feature_sheet_usable(ob, sketch_ob))
    {
      continue;
    }
    count++;
    only = ob;
    if (!framed) {
      continue;
    }
    float dist = 0.0f;
    if (feature_sheet_touches(ob, origin, normal, &dist) && dist < nearest_dist) {
      nearest = ob;
      nearest_dist = dist;
    }
  }
  if (nearest != nullptr) {
    return nearest;
  }
  /* One part in the view: that is the body being worked on. Tab still makes a new body. */
  return (count == 1) ? only : nullptr;
}

Object *ed_sketch_feature_target(bContext *C, const Object *sketch_ob)
{
  return feature_target(C, sketch_ob);
}

/** A point inside the first picked region, or the first region, and the plane normal. */
static bool feature_sketch_frame(const Object *ob, float r_origin[3], float r_normal[3])
{
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr);
  if (sk == nullptr) {
    return false;
  }
  Vector<int> picked;
  SketchRegions *regions = feature_extrude_regions(sk, picked);
  bool ok = false;
  if (regions != nullptr && !picked.is_empty()) {
    const int region = picked[0];
    float xy[2] = {0.0f, 0.0f};
    BKE_sketch_region_inside_point(sk, regions, region, xy);
    float frame[4][4];
    BKE_sketch_region_basis(regions, region, frame);
    float local[3] = {xy[0], xy[1], 0.0f};
    float ahead[3] = {xy[0], xy[1], 1.0f};
    mul_m4_v3(frame, local);
    mul_m4_v3(frame, ahead);
    float to_world[4][4];
    feature_sketch_to_world(ob, sk, to_world);
    mul_v3_m4v3(r_origin, to_world, local);
    float far[3];
    mul_v3_m4v3(far, to_world, ahead);
    sub_v3_v3v3(r_normal, far, r_origin);
    ok = normalize_v3(r_normal) > 1.0e-8f;
  }
  BKE_sketch_regions_free(regions);
  BKE_sketch_free(sk);
  return ok;
}

static const char *feature_operation_name(const int operation)
{
  switch (operation) {
    case FEATURE_OP_UNION:
      return "合并";
    case FEATURE_OP_DIFFERENCE:
      return "切除";
    case FEATURE_OP_INTERSECT:
      return "相交";
    default:
      return "新实体";
  }
}

/** Auto, then the booleans, then a new body. With no target the extrude can only make a new body. */
static int feature_next_operation(const int operation, const bool has_target)
{
  if (!has_target) {
    return FEATURE_OP_NEW;
  }
  switch (operation) {
    case FEATURE_OP_AUTO:
      return FEATURE_OP_UNION;
    case FEATURE_OP_UNION:
      return FEATURE_OP_DIFFERENCE;
    case FEATURE_OP_DIFFERENCE:
      return FEATURE_OP_INTERSECT;
    case FEATURE_OP_INTERSECT:
      return FEATURE_OP_NEW;
    default:
      return FEATURE_OP_AUTO;
  }
}

/**
 * +1 along `normal` leaves the body, -1 enters it. A sample on the sketch plane can sit on a
 * face, so a miss falls back to which side of the control-point bounds the plane can reach.
 */
static int feature_into_body_sign(Object *sketch_ob,
                                  Object *target,
                                  const float origin[3],
                                  const float normal[3])
{
  float mn[3], mx[3];
  float size = 1.0f;
  if (feature_world_bounds(target, mn, mx)) {
    size = std::max(len_v3v3(mn, mx), 1.0e-3f);
  }
  const float step = std::max(size * 2.0e-3f, 1.0e-4f);
  float ahead[3], behind[3];
  madd_v3_v3v3fl(ahead, origin, normal, step);
  madd_v3_v3v3fl(behind, origin, normal, -step);
  const bool pos = ed_sheet_contains_world(target, ahead) ||
                   feature_region_enters_body(sketch_ob, target, normal, step);
  const bool neg = ed_sheet_contains_world(target, behind) ||
                   feature_region_enters_body(sketch_ob, target, normal, -step);
  if (neg && !pos) {
    return -1;
  }
  if (pos && !neg) {
    return 1;
  }
  float unit_neg[3];
  mul_v3_v3fl(unit_neg, normal, -1.0f);
  const SketchFeatureSpan pos_span = ed_sketch_feature_through_span(
      target, origin, normal, 0.0f, false);
  const SketchFeatureSpan neg_span = ed_sketch_feature_through_span(
      target, origin, unit_neg, 0.0f, false);
  if (neg_span.ok && !pos_span.ok) {
    return -1;
  }
  return 1;
}

/**
 * Unit and span of a through-all extrude. Both sides use +`normal`. One side uses the sign of
 * `depth`, or the side that enters the body when `depth` is about 0.
 */
static bool feature_through_choice(Object *sketch_ob,
                                   Object *target,
                                   const float origin[3],
                                   const float normal[3],
                                   const float depth,
                                   const bool both,
                                   float r_unit[3],
                                   float *r_start,
                                   float *r_depth)
{
  if (target == nullptr) {
    return false;
  }
  auto accept = [&](const float sign) -> bool {
    float unit[3];
    mul_v3_v3fl(unit, normal, sign);
    const SketchFeatureSpan span = ed_sketch_feature_through_span(
        target, origin, unit, 0.0f, both);
    if (!span.ok) {
      return false;
    }
    copy_v3_v3(r_unit, unit);
    *r_start = span.start;
    *r_depth = span.depth;
    return true;
  };
  if (both) {
    return accept(1.0f);
  }
  if (std::fabs(depth) >= 1.0e-8f) {
    return accept((depth < 0.0f) ? -1.0f : 1.0f);
  }
  const float into = float(feature_into_body_sign(sketch_ob, target, origin, normal));
  return accept(into) || accept(-into);
}

/** Distances along the sketch normal. A side with no body still draws the body's thickness. */
struct FeatureThroughView {
  bool ok = false;
  float start = 0.0f;
  float depth = 0.0f;
};

static bool feature_through_view(const FeatureModal *fm, FeatureThroughView &r_view)
{
  float unit[3];
  float start_u = 0.0f;
  float depth_u = 0.0f;
  const bool ok = feature_through_choice(fm->sketch_ob,
                                         fm->target,
                                         fm->origin,
                                         fm->normal,
                                         fm->depth,
                                         fm->symmetric,
                                         unit,
                                         &start_u,
                                         &depth_u);
  if (ok) {
    const float axis = (dot_v3v3(unit, fm->normal) < 0.0f) ? -1.0f : 1.0f;
    r_view.ok = true;
    r_view.start = axis * start_u;
    r_view.depth = axis * depth_u;
    return true;
  }
  const float sign = (!fm->symmetric && fm->depth < 0.0f) ? -1.0f : 1.0f;
  mul_v3_v3fl(unit, fm->normal, sign);
  const SketchFeatureSpan span = ed_sketch_feature_through_span(
      fm->target, fm->origin, unit, 0.0f, false);
  const float reach = (span.reach > 1.0e-4f) ? span.reach : 1.0f;
  r_view.ok = false;
  r_view.start = 0.0f;
  r_view.depth = sign * reach;
  return false;
}

static void feature_status(bContext *C, FeatureModal *fm)
{
  if (fm->open_profile) {
    char depth_text[NUM_STR_REP_LEN];
    SNPRINTF(depth_text, "%.4f", fm->depth);
    if (hasNumInput(&fm->num)) {
      outputNumInput(&fm->num, depth_text, CTX_data_scene(C)->unit);
    }
    SNPRINTF(fm->status,
             "挤出开口线 · 深度 %s%s   S 对称   Enter 确认   Esc 取消",
             depth_text,
             fm->symmetric ? "（对称）" : "");
    if (fm->area != nullptr) {
      ED_area_status_text(fm->area, fm->status);
    }
    return;
  }
  const int resolved = feature_resolve_operation(
      fm->sketch_ob, fm->target, fm->origin, fm->normal, fm->depth, fm->operation);
  char depth_text[NUM_STR_REP_LEN];
  char draft_text[NUM_STR_REP_LEN];
  SNPRINTF(depth_text, "%.4f", fm->depth);
  SNPRINTF(draft_text, "%.1f°", RAD2DEGF(fm->draft));
  if (hasNumInput(&fm->num)) {
    outputNumInput(&fm->num, fm->edit_draft ? draft_text : depth_text, CTX_data_scene(C)->unit);
  }
  const char *extent_text = depth_text;
  if (fm->through_all && fm->symmetric) {
    extent_text = "贯穿两侧";
  }
  else if (fm->through_all) {
    FeatureThroughView view;
    extent_text = (fm->target != nullptr && !feature_through_view(fm, view)) ?
                      "贯穿（这一侧没有实体）" :
                      "贯穿";
  }
  const char *extent_note = "";
  if (fm->from_face) {
    extent_note = "（随面）";
  }
  else if (fm->symmetric && !fm->through_all) {
    extent_note = "（对称）";
  }
  const char *who = (fm->target != nullptr) ? (fm->target->id.name + 2) : "没有目标实体";
  SNPRINTF(fm->status,
           "挤出 %s · %s  %s深度 %s%s  %s拔模 %s   Tab 切换操作%s   T 贯穿   F 随面（浮雕）   S 对称   "
           "D 改深度/拔模   Enter 确认   Esc 取消",
           feature_operation_name(resolved),
           who,
           fm->edit_draft ? "" : "▶",
           extent_text,
           extent_note,
           fm->edit_draft ? "▶" : "",
           draft_text,
           fm->operation == FEATURE_OP_AUTO ? "（自动）" : "");
  ED_area_status_text(fm->area, fm->status);
}

/**
 * A loop of a region at the near and the far end of the extrude, in world space, as the result
 * will have it. With a draft the loop moves into the region by its height times the tangent:
 * loops run with the region on their left (outer counter-clockwise, holes clockwise), so that
 * is along the left normal. On a face (`host`) each end is where the line along the extrude
 * through the point meets the face, offset along its normal: the floor follows the face and
 * the top lies `depth` away from it.
 */
static void feature_preview_loop(const FeatureModal *fm,
                                 Object *host,
                                 const float to_world[4][4],
                                 const Span<float2> poly,
                                 const float near_at,
                                 const float far_at,
                                 Vector<float3> &r_near,
                                 Vector<float3> &r_far)
{
  const int n = int(poly.size());
  const float tan_draft = std::tan(fm->draft);
  /* The draft is measured along the extrude, which runs against the normal for a negative
   * depth. */
  const float along = (fm->depth < 0.0f) ? -1.0f : 1.0f;
  /* A length in sketch units for one in world units across the plane. */
  const float scale = std::max(len_v3(to_world[0]), 1.0e-8f);
  auto inward = [&](const int i) {
    const float2 a = poly[(i + n - 1) % n], b = poly[i], c = poly[(i + 1) % n];
    float2 t = math::normalize(c - b) + math::normalize(b - a);
    if (math::length_squared(t) < 1.0e-12f) {
      t = c - b;
    }
    t = math::normalize(t);
    return float2(-t.y, t.x);
  };
  auto on_plane = [&](const int i, const float height) {
    const float2 q = poly[i] + inward(i) * (height * tan_draft / scale);
    float3 p(q.x, q.y, 0.0f);
    mul_m4_v3(to_world, p);
    return p;
  };
  auto at_end = [&](const int i, const float height, const float off) {
    float3 p = on_plane(i, height * along);
    if (host == nullptr) {
      return p + float3(fm->normal) * height;
    }
    /* From well out over the face, back toward it. */
    float3 size(1.0f);
    BKE_object_dimensions_get(host, size);
    const float reach = 2.0f * math::length(size) + std::fabs(fm->depth);
    const float3 n_plane = math::normalize(float3(fm->normal));
    const float3 orig = p + n_plane * reach;
    const float3 dir = -n_plane;
    SheetFaceHit hit;
    if (!ed_sheet_ray_face(host, orig, dir, &hit)) {
      return p + float3(fm->normal) * height;
    }
    return float3(hit.co) + float3(hit.normal) * off;
  };
  for (int i = 0; i < n; i++) {
    if (host != nullptr) {
      r_near.append(at_end(i, 0.0f, 0.0f));
      r_far.append(at_end(i, fm->depth, fm->depth));
    }
    else {
      r_near.append(at_end(i, near_at, 0.0f));
      r_far.append(at_end(i, far_at, 0.0f));
    }
  }
}

static void feature_draw_open_preview(FeatureModal *fm)
{
  ListBaseT<Nurb> profiles = {nullptr, nullptr};
  if (!feature_collect_open(nullptr, fm->sketch_ob, false, false, nullptr, &profiles)) {
    return;
  }
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor4f(0.3f, 0.62f, 1.0f, 0.9f);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_NONE);
  const float depth = fm->symmetric ? fm->depth : fm->depth;
  const float start = fm->symmetric ? -0.5f * fm->depth : 0.0f;
  for (Nurb &nu : listbase_typed<Nurb>(profiles)) {
    Vector<float3> pts;
    if (nu.orderu <= 2) {
      for (int i = 0; i < nu.pntsu; i++) {
        pts.append(float3(nu.bp[i].vec));
      }
    }
    else {
      const int res = std::max(int(nu.resolu), 4);
      const int len = res * std::max(SEGMENTSU(&nu), 1);
      Vector<float> co(int64_t(len) * 3, 0.0f);
      BKE_nurb_makeCurve(
          &nu, co.data(), nullptr, nullptr, nullptr, res, int(sizeof(float[3])), 0);
      for (int i = 0; i < len; i++) {
        pts.append(float3(&co[int64_t(i) * 3]));
      }
    }
    if (pts.size() < 2) {
      continue;
    }
    auto at = [&](const float along, const float3 &p) {
      return p + float3(fm->normal) * along;
    };
    GPU_line_width(2.0f);
    immBegin(GPU_PRIM_LINE_STRIP, uint(pts.size()));
    for (const float3 &p : pts) {
      immVertex3fv(pos, at(start, p));
    }
    immEnd();
    immBegin(GPU_PRIM_LINE_STRIP, uint(pts.size()));
    for (const float3 &p : pts) {
      immVertex3fv(pos, at(start + depth, p));
    }
    immEnd();
    GPU_line_width(1.5f);
    const int every = std::max(int(pts.size()) / 16, 1);
    int rails = 0;
    for (int i = 0; i < pts.size(); i += every) {
      rails++;
    }
    immBegin(GPU_PRIM_LINES, uint(rails * 2));
    for (int i = 0; i < pts.size(); i += every) {
      immVertex3fv(pos, at(start, pts[i]));
      immVertex3fv(pos, at(start + depth, pts[i]));
    }
    immEnd();
  }
  immUnbindProgram();
  GPU_line_width(1.0f);
  GPU_blend(GPU_BLEND_NONE);
  BKE_nurbList_free(&profiles);
}

static void feature_draw_preview(const bContext * /*C*/, ARegion * /*region*/, void *arg)
{
  FeatureModal *fm = static_cast<FeatureModal *>(arg);
  if (fm == nullptr || fm->sketch_ob == nullptr) {
    return;
  }
  if (fm->open_profile) {
    feature_draw_open_preview(fm);
    return;
  }
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(fm->sketch_ob->data), nullptr);
  if (sk == nullptr) {
    return;
  }
  Vector<int> draw_ids;
  SketchRegions *regions = feature_extrude_regions(sk, draw_ids);
  if (regions == nullptr) {
    BKE_sketch_free(sk);
    return;
  }
  const int resolved = feature_resolve_operation(
      fm->sketch_ob, fm->target, fm->origin, fm->normal, fm->depth, fm->operation);
  float color[4] = {0.3f, 0.62f, 1.0f, 0.35f};
  if (resolved == FEATURE_OP_UNION) {
    copy_v4_fl4(color, 0.25f, 0.9f, 0.35f, 0.35f);
  }
  else if (resolved == FEATURE_OP_DIFFERENCE) {
    copy_v4_fl4(color, 1.0f, 0.3f, 0.25f, 0.35f);
  }
  else if (resolved == FEATURE_OP_INTERSECT) {
    copy_v4_fl4(color, 1.0f, 0.85f, 0.2f, 0.35f);
  }
  float start = fm->symmetric ? -0.5f * fm->depth : 0.0f;
  float depth = fm->depth;
  if (fm->through_all) {
    /* The same span the confirm builds, drawn along the sketch normal. */
    FeatureThroughView view;
    feature_through_view(fm, view);
    start = view.start;
    depth = view.depth;
  }
  float near_shift[3], far_shift[3];
  mul_v3_v3fl(near_shift, fm->normal, start);
  mul_v3_v3fl(far_shift, fm->normal, start + depth);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_NONE);
  /* A plain extrude is the region moved: filled at both ends. A draft or a top that follows a
   * face changes the loops, which are drawn as outlines. */
  Object *host = (fm->from_face && !fm->through_all) ? sketch_noted_host(fm->sketch_ob) : nullptr;
  const bool shaped = host != nullptr || (fm->draft != 0.0f && !fm->through_all);
  if (!shaped) {
    feature_draw_sketch_regions(fm->sketch_ob, sk, regions, false, near_shift, color, draw_ids.data(), int(draw_ids.size()));
    color[3] = 0.5f;
    feature_draw_sketch_regions(fm->sketch_ob, sk, regions, false, far_shift, color, draw_ids.data(), int(draw_ids.size()));
  }
  float to_world[4][4];
  feature_sketch_to_world(fm->sketch_ob, sk, to_world);
  if (!draw_ids.is_empty()) {
    float frame[4][4], framed[4][4];
    BKE_sketch_region_basis(regions, draw_ids[0], frame);
    mul_m4_m4m4(framed, to_world, frame);
    copy_m4_m4(to_world, framed);
  }
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor4f(color[0], color[1], color[2], 0.9f);
  for (const int r : draw_ids) {
    for (int loop = regions->region_loops[r]; loop < regions->region_loops[r + 1]; loop++) {
      float poly[256][2];
      /* Each sample of a face-following end is a ray on the sheet: fewer of them. */
      const int max_n = (host != nullptr) ? 64 : 256;
      const int n = BKE_sketch_region_loop_sample(sk, regions, loop, poly, max_n);
      if (n < 2) {
        continue;
      }
      Vector<float2> loop_2d;
      for (int i = 0; i < n; i++) {
        loop_2d.append(float2(poly[i][0], poly[i][1]));
      }
      Vector<float3> near_pts, far_pts;
      feature_preview_loop(fm, host, to_world, loop_2d, start, start + depth, near_pts, far_pts);
      if (shaped) {
        GPU_line_width(2.0f);
        for (const Vector<float3> *ring : {&near_pts, &far_pts}) {
          immBegin(GPU_PRIM_LINE_LOOP, uint(n));
          for (const float3 &p : *ring) {
            immVertex3fv(pos, p);
          }
          immEnd();
        }
      }
      /* Side lines at some of the samples. */
      GPU_line_width(1.5f);
      const int every = std::max(n / 16, 1);
      immBegin(GPU_PRIM_LINES, uint(2 * ((n + every - 1) / every)));
      for (int i = 0; i < n; i += every) {
        immVertex3fv(pos, near_pts[i]);
        immVertex3fv(pos, far_pts[i]);
      }
      immEnd();
    }
  }
  immUnbindProgram();
  GPU_line_width(1.0f);
  GPU_blend(GPU_BLEND_NONE);
  BKE_sketch_regions_free(regions);
  BKE_sketch_free(sk);
}

static void feature_modal_free(bContext *C, wmOperator *op)
{
  FeatureModal *fm = static_cast<FeatureModal *>(op->customdata);
  if (fm == nullptr) {
    return;
  }
  if (fm->region != nullptr && fm->draw != nullptr) {
    ED_region_draw_cb_exit(fm->region->runtime->type, fm->draw);
    ED_region_tag_redraw(fm->region);
  }
  if (fm->area != nullptr) {
    ED_area_status_text(fm->area, nullptr);
  }
  MEM_delete(fm);
  op->customdata = nullptr;
  (void)C;
}

static bool feature_curve_entity(const SketchEntity &entity)
{
  return ELEM(entity.type,
              SKETCH_ENT_LINE,
              SKETCH_ENT_ARC,
              SKETCH_ENT_SPLINE,
              SKETCH_ENT_ELLIPSE,
              SKETCH_ENT_CONIC) &&
         (entity.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_HIDDEN | SKETCH_ENT_DERIVED)) == 0;
}

static bool feature_sketch_axes(const Object *ob, float r_origin[3], float r_normal[3])
{
  Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(ob->data), nullptr);
  if (sk == nullptr) {
    return false;
  }
  float mat[4][4];
  feature_sketch_to_world(ob, sk, mat);
  copy_v3_v3(r_origin, mat[3]);
  copy_v3_v3(r_normal, mat[2]);
  const bool ok = normalize_v3(r_normal) > 1.0e-8f;
  BKE_sketch_free(sk);
  return ok;
}

/** Curve entities picked in the live sketch session. False when nothing of that kind is picked. */
static bool feature_selected_curves(Object *ob, const Sketch *sk, Vector<int> &r_index)
{
  r_index.clear();
  if (session_live == nullptr || session_live->ob != ob) {
    return false;
  }
  for (const int index : session_live->sel) {
    if (index >= 0 && index < sk->entities_num && feature_curve_entity(sk->entities[index])) {
      r_index.append(index);
    }
  }
  return !r_index.is_empty();
}

static void feature_assign_uids(bContext *C, Object *ob, Sketch *sk)
{
  bool missing = false;
  int next = std::max(sk->next_uid, 1);
  for (int i = 0; i < sk->entities_num; i++) {
    next = std::max(next, sk->entities[i].uid + 1);
  }
  const bool live = session_live != nullptr && session_live->ob == ob;
  for (int i = 0; i < sk->entities_num; i++) {
    if (!feature_curve_entity(sk->entities[i]) || sk->entities[i].uid > 0) {
      continue;
    }
    if (live) {
      session_uid(sk, i);
    }
    else {
      sk->entities[i].uid = next++;
      sk->next_uid = next;
      missing = true;
    }
  }
  if (live) {
    session_store(C, session_live, sk);
  }
  else if (missing) {
    BKE_sketch_write_id(static_cast<ID *>(ob->data), sk);
  }
}

/**
 * Open chains to extrude. With a live selection, only those curves, even when the sketch also has
 * a closed region. With none, every open chain, and only when the sketch has no region to extrude
 * as a solid. `r_world` receives one world-space profile per chain.
 */
static bool feature_collect_open(bContext *C,
                                 Object *ob,
                                 bool assign_uids,
                                 bool selection_only,
                                 Vector<int> *r_uids,
                                 ListBaseT<Nurb> *r_world)
{
  Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(ob->data), nullptr);
  if (sk == nullptr) {
    return false;
  }
  if (assign_uids && C != nullptr) {
    feature_assign_uids(C, ob, sk);
  }
  Vector<int> selected;
  const bool use_sel = feature_selected_curves(ob, sk, selected);
  if (selection_only && !use_sel) {
    BKE_sketch_free(sk);
    return false;
  }
  if (!use_sel) {
    Vector<int> picked;
    SketchRegions *regions = feature_extrude_regions(sk, picked);
    const bool has_region = regions != nullptr && !picked.is_empty();
    BKE_sketch_regions_free(regions);
    if (has_region) {
      BKE_sketch_free(sk);
      return false;
    }
  }
  else {
    for (int i = 0; i < sk->entities_num; i++) {
      if (feature_curve_entity(sk->entities[i]) && !selected.contains(i)) {
        sk->entities[i].flag |= SKETCH_ENT_HIDDEN;
      }
    }
  }
  Vector<SketchChain> chains;
  ListBaseT<Nurb> built = {nullptr, nullptr};
  const Curve *cu = id_cast<const Curve *>(ob->data);
  BKE_sketch_chains(sk, chains, &built, std::max<short>(cu->resolu, 1));
  float to_world[4][4];
  feature_sketch_to_world(ob, sk, to_world);
  bool any = false;
  for (int c = 0; c < chains.size(); c++) {
    if (chains[c].closed) {
      continue;
    }
    if (r_uids != nullptr) {
      for (const SketchChainItem &item : chains[c].items) {
        if (item.entity < 0 || item.entity >= sk->entities_num) {
          continue;
        }
        const int uid = sk->entities[item.entity].uid;
        if (uid > 0 && !r_uids->contains(uid)) {
          r_uids->append(uid);
        }
      }
    }
    Vector<Nurb *> take;
    for (Nurb &nu : listbase_typed<Nurb>(built)) {
      if (nu.charidx == c + 1 && (nu.flagu & CU_NURB_CYCLIC) == 0 && nu.bp != nullptr) {
        take.append(&nu);
      }
    }
    for (Nurb *nu : take) {
      BLI_remlink(&built, nu);
      if (r_world != nullptr) {
        const int n = nu->pntsu * std::max(int(nu->pntsv), 1);
        for (int i = 0; i < n; i++) {
          mul_m4_v3(to_world, nu->bp[i].vec);
        }
        BLI_addtail(r_world, nu);
      }
      else {
        BKE_nurb_free(nu);
      }
      any = true;
    }
  }
  BKE_nurbList_free(&built);
  BKE_sketch_free(sk);
  return any;
}

static bool feature_open_extrude_wanted(Object *ob)
{
  return ob != nullptr && feature_collect_open(nullptr, ob, false, false, nullptr, nullptr);
}

/** Profiles whose entity uids were recorded on an open extrude. */
static bool feature_open_from_uids(Object *ob, const Span<int> uids, ListBaseT<Nurb> *r_world)
{
  Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(ob->data), nullptr);
  if (sk == nullptr) {
    return false;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    if (!feature_curve_entity(sk->entities[i])) {
      continue;
    }
    if (!uids.contains(sk->entities[i].uid)) {
      sk->entities[i].flag |= SKETCH_ENT_HIDDEN;
    }
  }
  Vector<SketchChain> chains;
  ListBaseT<Nurb> built = {nullptr, nullptr};
  const Curve *cu = id_cast<const Curve *>(ob->data);
  BKE_sketch_chains(sk, chains, &built, std::max<short>(cu->resolu, 1));
  float to_world[4][4];
  feature_sketch_to_world(ob, sk, to_world);
  bool any = false;
  for (int c = 0; c < chains.size(); c++) {
    if (chains[c].closed) {
      continue;
    }
    Vector<Nurb *> take;
    for (Nurb &nu : listbase_typed<Nurb>(built)) {
      if (nu.charidx == c + 1 && (nu.flagu & CU_NURB_CYCLIC) == 0 && nu.bp != nullptr) {
        take.append(&nu);
      }
    }
    for (Nurb *nu : take) {
      BLI_remlink(&built, nu);
      const int n = nu->pntsu * std::max(int(nu->pntsv), 1);
      for (int i = 0; i < n; i++) {
        mul_m4_v3(to_world, nu->bp[i].vec);
      }
      BLI_addtail(r_world, nu);
      any = true;
    }
  }
  BKE_nurbList_free(&built);
  BKE_sketch_free(sk);
  return any;
}

static void feature_shift_profiles(ListBaseT<Nurb> &profiles, const float shift[3])
{
  for (Nurb &nu : listbase_typed<Nurb>(profiles)) {
    const int n = nu.pntsu * std::max(int(nu.pntsv), 1);
    for (int i = 0; i < n; i++) {
      add_v3_v3(nu.bp[i].vec, shift);
    }
  }
}

static wmOperatorStatus feature_extrude_profiles(bContext *C,
                                                 wmOperator *op,
                                                 Object *sketch_ob,
                                                 ListBaseT<Nurb> &profiles,
                                                 const float dir[3])
{
  Vector<Nurb *> surfs;
  const char *err = "Could not extrude the open curves";
  for (Nurb &nu : listbase_typed<Nurb>(profiles)) {
    Nurb *surf = surface_construct::build_extrude(&nu, dir, &err);
    if (surf == nullptr) {
      for (Nurb *made : surfs) {
        BKE_nurb_free(made);
      }
      BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Could not extrude the open curves");
      return OPERATOR_CANCELLED;
    }
    surfs.append(surf);
  }
  if (surfs.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "The open curves are gone");
    return OPERATOR_CANCELLED;
  }
  Object *made = ed_curve_history_finish_surface(C, sketch_ob, surfs[0], "Extrude");
  if (made == nullptr || made->data == nullptr) {
    for (int i = 1; i < surfs.size(); i++) {
      BKE_nurb_free(surfs[i]);
    }
    BKE_report(op->reports, RPT_ERROR, "Could not make the extruded sheet");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(made->data);
  for (int i = 1; i < surfs.size(); i++) {
    BLI_addtail(&cu->nurb, surfs[i]);
  }
  ed_sheet_note_new_object(C, made);
  sheet_note_ruled_carriers(made);
  ed_curve_history_note_output(made);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Extruded %d open profile%s",
              int(surfs.size()),
              surfs.size() == 1 ? "" : "s");
  return OPERATOR_FINISHED;
}

wmOperatorStatus ed_sketch_open_extrude_replay(bContext *C, wmOperator *op)
{
  CurveHistStep *step = ed_curve_history_replay_step();
  const CurveHistInput *in = (step != nullptr) ? step->inputs.first() : nullptr;
  Object *sketch_ob = (in != nullptr) ? in->ob : nullptr;
  if (step == nullptr || sketch_ob == nullptr || sketch_ob->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Open extrude is missing its sketch");
    return OPERATOR_CANCELLED;
  }
  Vector<int> uids;
  for (const CurveHistRegion &region : listbase_typed<CurveHistRegion>(step->regions)) {
    for (int i = 0; i < region.keys_num && i < 24; i++) {
      if (region.keys[i] > 0) {
        uids.append(region.keys[i]);
      }
    }
  }
  float unit[3];
  copy_v3_v3(unit, step->extrude_dir);
  if (normalize_v3(unit) < 1.0e-8f) {
    unit[0] = unit[1] = 0.0f;
    unit[2] = 1.0f;
  }
  const float depth = ed_curve_history_depth(step, CTX_data_scene(C)->r.cfra);
  float dir[3];
  mul_v3_v3fl(dir, unit, depth);
  ListBaseT<Nurb> profiles = {nullptr, nullptr};
  if (!feature_open_from_uids(sketch_ob, uids, &profiles)) {
    BKE_report(op->reports, RPT_ERROR, "The open curves of this extrude are gone");
    return OPERATOR_CANCELLED;
  }
  if (step->flag & CU_HIST_OPEN_SYMMETRIC) {
    float shift[3];
    mul_v3_v3fl(shift, dir, -0.5f);
    feature_shift_profiles(profiles, shift);
  }
  const wmOperatorStatus st = feature_extrude_profiles(C, op, sketch_ob, profiles, dir);
  BKE_nurbList_free(&profiles);
  return st;
}

/** True when this call was an open-curve extrude, whether or not it succeeded. */
static bool feature_try_open_extrude(bContext *C,
                                     wmOperator *op,
                                     Object *sketch_ob,
                                     const float depth,
                                     const bool symmetric,
                                     wmOperatorStatus *r_status)
{
  Vector<int> uids;
  if (!feature_collect_open(C, sketch_ob, true, false, &uids, nullptr)) {
    return false;
  }
  if (std::fabs(depth) < 1.0e-6f) {
    BKE_report(op->reports, RPT_ERROR, "Extrude depth is zero");
    *r_status = OPERATOR_CANCELLED;
    return true;
  }
  float origin[3], normal[3];
  if (!feature_sketch_axes(sketch_ob, origin, normal)) {
    BKE_report(op->reports, RPT_ERROR, "The sketch has no plane");
    *r_status = OPERATOR_CANCELLED;
    return true;
  }
  (void)origin;
  const Curve *cu = id_cast<const Curve *>(sketch_ob->data);
  Nurb *src_nu = static_cast<Nurb *>(BLI_findlink(&cu->nurb, 0));
  if (src_nu == nullptr && cu->editnurb != nullptr) {
    src_nu = static_cast<Nurb *>(BLI_findlink(&cu->editnurb->nurbs, 0));
  }
  if (src_nu == nullptr || uids.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "Could not record the open curves");
    *r_status = OPERATOR_CANCELLED;
    return true;
  }
  EdSurfPick pick;
  pick.ob = sketch_ob;
  pick.nu = src_nu;
  EdCurveHistParams params = {};
  copy_v3_v3(params.dir, normal);
  params.depth = depth;
  params.keep_original = 1;
  params.dim_flag = CU_HIST_DIM_DEPTH;
  Vector<EdSurfPick> inputs;
  inputs.append(pick);
  if (!ed_curve_history_append(C, CU_HIST_EXTRUDE, inputs, params)) {
    BKE_report(op->reports, RPT_ERROR, "Could not record the open extrude");
    *r_status = OPERATOR_CANCELLED;
    return true;
  }
  ed_curve_history_mark_open_extrude(uids, symmetric);
  *r_status = ed_curve_history_replay(C, op);
  if (*r_status != OPERATOR_FINISHED) {
    ed_curve_history_pop_appended();
  }
  return true;
}

static wmOperatorStatus sketch_extrude_exec(bContext *C, wmOperator *op)
{
  Object *sketch_ob = feature_sketch_object(C);
  if (sketch_ob == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch with a closed region or open curves");
    return OPERATOR_CANCELLED;
  }
  {
    const float depth = RNA_float_get(op->ptr, "depth");
    const bool symmetric = RNA_boolean_get(op->ptr, "symmetric");
    wmOperatorStatus open_st = OPERATOR_CANCELLED;
    if (feature_try_open_extrude(C, op, sketch_ob, depth, symmetric, &open_st)) {
      return open_st;
    }
  }
  float origin[3], normal[3];
  if (!feature_sketch_frame(sketch_ob, origin, normal)) {
    BKE_report(op->reports, RPT_ERROR, "The sketch has no closed region");
    return OPERATOR_CANCELLED;
  }
  Object *target = feature_target(C, sketch_ob);
  const float depth = RNA_float_get(op->ptr, "depth");
  int operation = feature_resolve_operation(
      sketch_ob, target, origin, normal, depth, RNA_enum_get(op->ptr, "operation"));
  SketchFeatureParams params;
  mul_v3_v3fl(params.dir, normal, depth);
  params.operation = operation;
  params.through_all = RNA_enum_get(op->ptr, "extent") == 1;
  params.symmetric = RNA_boolean_get(op->ptr, "symmetric");
  params.draft = RNA_float_get(op->ptr, "draft");
  params.section = RNA_enum_get(op->ptr, "section");
  if (params.section == 3) {
    ed_sheet_relief_props_read(op, params.pillow);
    const char *why = nullptr;
    if (!ed_sheet_relief_params_valid(params.pillow, &why)) {
      BKE_report(op->reports, RPT_ERROR, why);
      return OPERATOR_CANCELLED;
    }
  }
  if (RNA_enum_get(op->ptr, "extent") == 2) {
    Object *host = sketch_noted_host(sketch_ob);
    const ID *id = static_cast<const ID *>(sketch_ob->data);
    const IDProperty *prop = (id->properties != nullptr) ?
                                 IDP_GetPropertyTypeFromGroup(
                                     id->properties, "sketch_host_face", IDP_INT) :
                                 nullptr;
    if (host == nullptr || prop == nullptr || !feature_object_in_file(C, host)) {
      BKE_report(op->reports, RPT_ERROR, "Put the sketch on a sheet face first (Face Plane)");
      return OPERATOR_CANCELLED;
    }
    if (std::fabs(depth) < 1.0e-6f) {
      BKE_report(op->reports, RPT_ERROR, "Extrude depth is zero");
      return OPERATOR_CANCELLED;
    }
    target = host;
    params.face_ob = host;
    params.face_id = IDP_int_get(prop);
    /* The layer reaches a little into the body on the side away from the depth, so the tool
     * overlaps the body instead of touching it. */
    const Curve *cu = id_cast<const Curve *>(host->data);
    const float tol = (cu->sheet_tol > 0.0f) ? cu->sheet_tol : 1.0e-4f;
    const float overlap = std::max(5.0f * tol, 0.25f * std::fabs(depth));
    params.face_from = (depth > 0.0f) ? -overlap : depth;
    params.face_to = (depth > 0.0f) ? depth : overlap;
    params.symmetric = false;
    if (RNA_enum_get(op->ptr, "operation") == FEATURE_OP_AUTO) {
      /* Out of the face is an emboss, into it a deboss. */
      operation = (depth > 0.0f) ? FEATURE_OP_UNION : FEATURE_OP_DIFFERENCE;
    }
    params.operation = operation;
  }
  if (params.through_all && std::fabs(depth) < 1.0e-8f) {
    float unit[3];
    float span_start = 0.0f;
    float span_depth = 0.0f;
    /* A dragged depth keeps its side. With none, cut into the body instead of always +normal. */
    if (!params.symmetric && feature_through_choice(sketch_ob,
                                                    target,
                                                    origin,
                                                    normal,
                                                    0.0f,
                                                    false,
                                                    unit,
                                                    &span_start,
                                                    &span_depth))
    {
      copy_v3_v3(params.dir, unit);
    }
    else {
      copy_v3_v3(params.dir, normal);
    }
    (void)span_start;
    (void)span_depth;
  }
  if (params.through_all && target == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Through All needs a sheet body to go through");
    return OPERATOR_CANCELLED;
  }
  if (!params.through_all && std::fabs(depth) < 1.0e-6f) {
    BKE_report(op->reports, RPT_ERROR, "Extrude depth is zero");
    return OPERATOR_CANCELLED;
  }
  if (operation != FEATURE_OP_NEW && target == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sheet body to join with, cut, or intersect");
    return OPERATOR_CANCELLED;
  }
  const char *msg = nullptr;
  const int made = ed_sketch_feature(C, sketch_ob, target, params, &msg);
  if (made < 0) {
    BKE_reportf(op->reports,
                RPT_ERROR,
                "%s: %s",
                feature_operation_name(operation),
                msg != nullptr ? msg : "Sketch extrude failed");
    return OPERATOR_CANCELLED;
  }
  if (operation == FEATURE_OP_NEW) {
    BKE_reportf(op->reports, RPT_INFO, "Extruded %d sketch face%s", made, made == 1 ? "" : "s");
  }
  else {
    BKE_reportf(op->reports, RPT_INFO, "%s: %s", feature_operation_name(operation), msg);
  }
  /* The picked regions went into the body. Their overlay is drawn over everything, so left on
   * it hides the result behind the sketch. A redo undoes first and gets the picks back. */
  if (RNA_boolean_get(op->ptr, "keep_picks") == false) {
    feature_clear_picks(sketch_ob);
    if (ARegion *region = CTX_wm_region(C)) {
      ED_region_tag_redraw(region);
    }
  }
  return OPERATOR_FINISHED;
}

static void feature_update_axis(FeatureModal *fm)
{
  float tip[3];
  add_v3_v3v3(tip, fm->origin, fm->normal);
  float s0[2], s1[2];
  if (ED_view3d_project_float_global(fm->region, fm->origin, s0, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK ||
      ED_view3d_project_float_global(fm->region, tip, s1, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK)
  {
    fm->axis_px[0] = 0.0f;
    fm->axis_px[1] = 1.0f;
    fm->px_per_unit = 100.0f;
    return;
  }
  sub_v2_v2v2(fm->axis_px, s1, s0);
  fm->px_per_unit = normalize_v2(fm->axis_px);
  /* The normal points at the viewer: drag up to go out. */
  if (fm->px_per_unit < 8.0f) {
    fm->axis_px[0] = 0.0f;
    fm->axis_px[1] = 1.0f;
    RegionView3D *rv3d = static_cast<RegionView3D *>(fm->region->regiondata);
    fm->px_per_unit = 1.0f / std::max(ED_view3d_pixel_size(rv3d, fm->origin), 1.0e-6f);
    if (dot_v3v3(rv3d->viewinv[2], fm->normal) < 0.0f) {
      fm->axis_px[1] = -1.0f;
    }
  }
}

static wmOperatorStatus sketch_extrude_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  Object *sketch_ob = feature_sketch_object(C);
  ARegion *region = CTX_wm_region(C);
  if (sketch_ob == nullptr || region == nullptr || region->regiontype != RGN_TYPE_WINDOW) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch with a closed region or open curves");
    return OPERATOR_CANCELLED;
  }
  FeatureModal *fm = MEM_new<FeatureModal>(__func__);
  fm->sketch_ob = sketch_ob;
  fm->target = feature_target(C, sketch_ob);
  fm->region = region;
  fm->area = CTX_wm_area(C);
  fm->open_profile = feature_open_extrude_wanted(sketch_ob);
  if (fm->open_profile) {
    if (!feature_sketch_axes(sketch_ob, fm->origin, fm->normal)) {
      MEM_delete(fm);
      BKE_report(op->reports, RPT_ERROR, "The sketch has no plane");
      return OPERATOR_CANCELLED;
    }
  }
  else if (!feature_sketch_frame(sketch_ob, fm->origin, fm->normal)) {
    MEM_delete(fm);
    BKE_report(op->reports, RPT_ERROR, "Select a closed region, or open curves to extrude");
    return OPERATOR_CANCELLED;
  }
  fm->operation = RNA_enum_get(op->ptr, "operation");
  fm->through_all = RNA_enum_get(op->ptr, "extent") == 1;
  /* A sketch on a curved sheet face embosses by default: the top follows the face. */
  fm->from_face = RNA_enum_get(op->ptr, "extent") == 2;
  if (!RNA_struct_property_is_set(op->ptr, "extent")) {
    const ID *id = static_cast<const ID *>(sketch_ob->data);
    const IDProperty *prop = (id->properties != nullptr) ?
                                 IDP_GetPropertyTypeFromGroup(
                                     id->properties, "sketch_host_curved", IDP_INT) :
                                 nullptr;
    fm->from_face = prop != nullptr && IDP_int_get(prop) != 0 && sketch_noted_host(sketch_ob);
  }
  fm->symmetric = RNA_boolean_get(op->ptr, "symmetric");
  fm->start_depth = RNA_property_is_set(op->ptr, RNA_struct_find_property(op->ptr, "depth")) ?
                        RNA_float_get(op->ptr, "depth") :
                        0.0f;
  fm->depth = fm->start_depth;
  fm->draft = RNA_float_get(op->ptr, "draft");
  copy_v2_v2_int(fm->start_mval, event->mval);
  initNumInput(&fm->num);
  fm->num.idx_max = 0;
  fm->num.unit_sys = CTX_data_scene(C)->unit.system;
  fm->num.unit_type[0] = B_UNIT_LENGTH;
  feature_update_axis(fm);
  op->customdata = fm;
  fm->draw = ED_region_draw_cb_activate(
      region->runtime->type, feature_draw_preview, fm, REGION_DRAW_POST_VIEW);
  feature_status(C, fm);
  WM_event_add_modal_handler(C, op);
  ED_region_tag_redraw(region);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus sketch_extrude_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  FeatureModal *fm = static_cast<FeatureModal *>(op->customdata);
  if (fm == nullptr) {
    return OPERATOR_CANCELLED;
  }
  bool changed = false;
  if (event->val == KM_PRESS && event->type == EVT_DKEY) {
    /* The mouse and typed numbers go to the other value from here on, starting where it is. A
     * number being typed is already applied: depth, then D, then the draft. */
    fm->edit_draft = !fm->edit_draft;
    fm->start_depth = fm->depth;
    fm->start_draft = fm->draft;
    copy_v2_v2_int(fm->start_mval, event->mval);
    initNumInput(&fm->num);
    fm->num.idx_max = 0;
    fm->num.unit_sys = CTX_data_scene(C)->unit.system;
    fm->num.unit_type[0] = fm->edit_draft ? B_UNIT_ROTATION : B_UNIT_LENGTH;
    changed = true;
  }
  else if (event->val == KM_PRESS && event->type == EVT_TABKEY) {
    /* Before number input: Tab there only walks numeric fields, and this extrude has one. */
    fm->operation = feature_next_operation(fm->operation, fm->target != nullptr);
    changed = true;
  }
  else if (event->val == KM_PRESS && handleNumInput(C, &fm->num, event)) {
    float value = fm->edit_draft ? fm->draft : fm->depth;
    if (applyNumInput(&fm->num, &value)) {
      if (fm->edit_draft) {
        fm->draft = std::clamp(value, DEG2RADF(-60.0f), DEG2RADF(60.0f));
      }
      else {
        fm->depth = value;
      }
    }
    changed = true;
  }
  else if (event->type == MOUSEMOVE && !hasNumInput(&fm->num)) {
    const float delta[2] = {float(event->mval[0] - fm->start_mval[0]),
                            float(event->mval[1] - fm->start_mval[1])};
    if (fm->edit_draft) {
      /* A fifth of a degree per pixel to the right; Ctrl snaps to whole degrees. */
      float deg = RAD2DEGF(fm->start_draft) + 0.2f * delta[0];
      if (event->modifier & KM_CTRL) {
        deg = roundf(deg);
      }
      fm->draft = DEG2RADF(std::clamp(deg, -60.0f, 60.0f));
      changed = true;
    }
    else if (!(fm->through_all && fm->symmetric)) {
      /* Both-sides through-all does not use the drag; a one-sided cut still follows its sign. */
      fm->depth = fm->start_depth +
                  dot_v2v2(delta, fm->axis_px) / std::max(fm->px_per_unit, 1.0e-6f);
      if (event->modifier & KM_CTRL) {
        fm->depth = roundf(fm->depth * 10.0f) / 10.0f;
      }
      changed = true;
    }
  }
  else if (event->val == KM_PRESS && event->type == EVT_TKEY) {
    fm->through_all = !fm->through_all;
    fm->from_face = false;
    changed = true;
  }
  else if (event->val == KM_PRESS && event->type == EVT_FKEY) {
    fm->from_face = !fm->from_face;
    fm->through_all = false;
    changed = true;
  }
  else if (event->val == KM_PRESS && event->type == EVT_SKEY) {
    fm->symmetric = !fm->symmetric;
    changed = true;
  }
  else if (event->val == KM_PRESS &&
           ELEM(event->type, LEFTMOUSE, EVT_RETKEY, EVT_PADENTER))
  {
    RNA_float_set(op->ptr, "depth", fm->depth);
    RNA_float_set(op->ptr, "draft", fm->draft);
    RNA_enum_set(op->ptr, "operation", fm->operation);
    RNA_enum_set(op->ptr, "extent", fm->through_all ? 1 : fm->from_face ? 2 : 0);
    RNA_boolean_set(op->ptr, "symmetric", fm->symmetric);
    feature_modal_free(C, op);
    const wmOperatorStatus st = sketch_extrude_exec(C, op);
    return (st == OPERATOR_FINISHED) ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  else if (event->val == KM_PRESS && ELEM(event->type, EVT_ESCKEY, RIGHTMOUSE)) {
    feature_modal_free(C, op);
    return OPERATOR_CANCELLED;
  }
  if (changed) {
    feature_status(C, fm);
    ED_region_tag_redraw(fm->region);
  }
  return OPERATOR_RUNNING_MODAL;
}

static void sketch_extrude_cancel(bContext *C, wmOperator *op)
{
  feature_modal_free(C, op);
}

void CURVE_OT_sketch_extrude(wmOperatorType *ot)
{
  ot->name = "Sketch Extrude";
  ot->idname = "CURVE_OT_sketch_extrude";
  ot->description =
      "Extrude the picked regions of the sketch along its normal into a sheet body, or join "
      "with, cut, or intersect the active sheet body. Touching picked regions extrude as one "
      "face and holes stay holes. Selected open curves, one segment or a chain of them, extrude "
      "into a ruled sheet instead. Drag or type the depth. Tab cycles Auto, Join, Cut, "
      "Intersect, and New Body. T goes through all in the drag direction; Symmetric with "
      "Through All cuts both sides. S extrudes both ways";
  ot->exec = sketch_extrude_exec;
  ot->invoke = sketch_extrude_invoke;
  ot->modal = sketch_extrude_modal;
  ot->cancel = sketch_extrude_cancel;
  ot->poll = feature_sketch_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_BLOCKING;
  static const EnumPropertyItem operation_items[] = {
      {FEATURE_OP_AUTO,
       "AUTO",
       0,
       "Auto",
       "Cut where the extrude goes into the sheet body, else join; a new body without one"},
      {FEATURE_OP_NEW, "NEW", 0, "New Body", "Make a new sheet body"},
      {FEATURE_OP_UNION, "UNION", 0, "Join", "Join the extrude to the sheet body"},
      {FEATURE_OP_DIFFERENCE, "DIFFERENCE", 0, "Cut", "Cut the extrude out of the sheet body"},
      {FEATURE_OP_INTERSECT, "INTERSECT", 0, "Intersect", "Keep the overlap with the sheet body"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna,
               "operation",
               operation_items,
               FEATURE_OP_AUTO,
               "Operation",
               "What the extrude does with the active or selected sheet body");
  RNA_def_float_distance(ot->srna,
                         "depth",
                         1.0f,
                         -1.0e6f,
                         1.0e6f,
                         "Depth",
                         "Distance along the sketch normal; negative goes the other way",
                         -100.0f,
                         100.0f);
  static const EnumPropertyItem extent_items[] = {
      {0, "BLIND", 0, "Blind", "Extrude by Depth"},
      {1, "THROUGH_ALL", 0, "Through All", "Extrude past the whole sheet body"},
      {2,
       "FROM_FACE",
       0,
       "Offset from Face",
       "Emboss or deboss: the top or the floor follows the face the sketch is on, Depth away "
       "from it, also on a curved face"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "extent", extent_items, 0, "Extent", "How far the extrude goes");
  RNA_def_boolean(ot->srna,
                  "symmetric",
                  false,
                  "Symmetric",
                  "Blind extrude goes half the depth each way. Through All covers both sides of "
                  "the body");
  RNA_def_boolean(ot->srna,
                  "keep_picks",
                  false,
                  "Keep Picks",
                  "Keep the regions picked after the extrude; otherwise they are unpicked, so their "
                  "overlay does not cover the result");
  static const EnumPropertyItem section_items[] = {
      {0, "FLAT", 0, "Flat", "Constant height"},
      {1, "DOME", 0, "Dome", "Full height in the middle, meeting the outline"},
      {2, "RAMP", 0, "Ramp", "Rises from one side of the outline to the other"},
      {3,
       "PILLOW",
       0,
       "Pillow",
       "Walls Depth high, and the far face rises by Rise from the outline in, over Width, "
       "through the Profile; or from an image. Also on a face (Offset from Face)"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna,
               "section",
               section_items,
               0,
               "Section",
               "Height of the extrude across the outline");
  ed_sheet_relief_props_define(ot, CU_RELIEF_ROUND, true);
  RNA_def_float_rotation(ot->srna,
                         "draft",
                         0,
                         nullptr,
                         DEG2RADF(-60.0f),
                         DEG2RADF(60.0f),
                         "Draft",
                         "Angle of the walls: positive narrows the extrude away from the sketch",
                         DEG2RADF(-45.0f),
                         DEG2RADF(45.0f));
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Surfaces from the sketch
 *
 * Each chain of the sketch is one exact curve (see #BKE_sketch_append_nurbs), so the surface
 * tools take a profile as it is drawn. This runs one of them on the open sketch: the session
 * ends, the sketch stays selected and active next to the other picked curves, and the tool runs
 * with its own redo panel. Surfaces made from a sketch keep it in their construction history;
 * Update replays that history after the sketch changed.
 * \{ */

enum {
  SKETCH_SURF_LOFT = 0,
  SKETCH_SURF_SWEEP = 1,
  SKETCH_SURF_BIRAIL = 2,
  SKETCH_SURF_REVOLVE = 3,
  SKETCH_SURF_EXTRUDE = 4,
  SKETCH_SURF_PATCH = 5,
  SKETCH_SURF_UPDATE = 6,
};

/** Construction steps of other curves that read \a sketch_ob. */
static int sketch_surface_users(Main *bmain, const Object *sketch_ob)
{
  int users = 0;
  for (Curve &cu : listbase_typed<Curve>(bmain->curves)) {
    for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu.hist_steps)) {
      if (step.type == CU_HIST_SKETCH) {
        continue;
      }
      for (CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
        if (in.ob == sketch_ob) {
          users++;
          break;
        }
      }
    }
  }
  return users;
}

/**
 * D4 of memo/local_edit_core_plan.md: the surfaces made from a sketch follow it when its session
 * ends, as Update Surfaces would make them, the way a modifier stack follows what it is on. A
 * setting of the scene, on unless it is turned off.
 */
static constexpr const char *SKETCH_AUTO_UPDATE_PROP = "sketch_auto_update";

static bool sketch_auto_update_enabled(const Scene *scene)
{
  const IDProperty *props = (scene != nullptr) ?
                                IDP_ID_system_properties_get(const_cast<ID *>(&scene->id)) :
                                nullptr;
  const IDProperty *p = (props != nullptr) ?
                            IDP_GetPropertyTypeFromGroup(props, SKETCH_AUTO_UPDATE_PROP, IDP_INT) :
                            nullptr;
  return p == nullptr || IDP_int_get(p) != 0;
}

/** Set while a caller ends the session to run a surface tool of its own: it decides what follows. */
static bool g_sketch_auto_update_hold = false;

static void sketch_auto_update(bContext *C, wmOperator *op, Object *sketch)
{
  if (g_sketch_auto_update_hold || sketch == nullptr ||
      !sketch_auto_update_enabled(CTX_data_scene(C)) ||
      sketch_surface_users(CTX_data_main(C), sketch) == 0)
  {
    return;
  }
  ed_curve_history_clear_appended();
  ed_curve_history_replay(C, op);
  const int lost = ed_curve_history_lost_inputs();
  if (lost > 0) {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Updated the surfaces made from the sketch; %d steps kept their old result: a "
                "sketch profile they used is gone",
                lost);
  }
}

static wmOperatorStatus sketch_auto_update_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  IDProperty *props = IDP_ID_system_properties_ensure(&scene->id);
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, SKETCH_AUTO_UPDATE_PROP)) {
    IDP_FreeFromGroup(props, old);
  }
  const bool enable = RNA_boolean_get(op->ptr, "enable");
  IDP_AddToGroup(props, bke::idprop::create(SKETCH_AUTO_UPDATE_PROP, enable ? 1 : 0).release());
  WM_event_add_notifier(C, NC_SCENE, scene);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_auto_update(wmOperatorType *ot)
{
  ot->name = "Update Surfaces When the Sketch Ends";
  ot->idname = "CURVE_OT_sketch_auto_update";
  ot->description =
      "Whether the surfaces made from a sketch are rebuilt from it each time its session ends, "
      "as Update Surfaces does";
  ot->exec = sketch_auto_update_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_boolean(ot->srna, "enable", true, "Enable", "Rebuild the surfaces when the session ends");
}

static bool sketch_surface_poll(bContext *C)
{
  return feature_sketch_object(C) != nullptr;
}

static wmOperatorStatus sketch_surface_exec(bContext *C, wmOperator *op)
{
  Object *ob = feature_sketch_object(C);
  if (ob == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a sketch");
    return OPERATOR_CANCELLED;
  }
  const int type = RNA_enum_get(op->ptr, "type");
  if (session_live != nullptr && session_live->ob == ob && session_live->op != nullptr) {
    /* The tools run in object mode on objects: the sketch is finished first. What follows is
     * this tool's, not the update of D4. */
    SketchSession *live = session_live;
    session_cancel_stroke(C, live);
    g_sketch_auto_update_hold = true;
    session_exit(C, live->op, true);
    g_sketch_auto_update_hold = false;
  }
  ed_curve_history_clear_appended();
  if (type == SKETCH_SURF_UPDATE) {
    const int users = sketch_surface_users(CTX_data_main(C), ob);
    if (users == 0) {
      BKE_report(op->reports, RPT_WARNING, "No surface was made from this sketch");
      return OPERATOR_CANCELLED;
    }
    const wmOperatorStatus st = ed_curve_history_replay(C, op);
    const int lost = ed_curve_history_lost_inputs();
    if (lost > 0) {
      BKE_reportf(op->reports,
                  RPT_WARNING,
                  "Rebuilt the construction history; %d steps kept their old result: a sketch profile they used is gone",
                  lost);
    }
    else {
      BKE_reportf(op->reports, RPT_INFO, "Rebuilt the construction history: %d steps use this sketch", users);
    }
    return st;
  }
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*CTX_data_main(C), scene, view_layer);
  if (Base *base = BKE_view_layer_base_find(view_layer, ob)) {
    ed::object::base_select(base, ed::object::BA_SELECT);
    view_layer->basact = base;
  }
  DEG_id_tag_update(&scene->id, ID_RECALC_SELECT);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_SELECT, scene);
  static const char *idnames[] = {"SURFACE_OT_loft",
                                  "SURFACE_OT_sweep_rail",
                                  "SURFACE_OT_birail",
                                  "SURFACE_OT_revolve",
                                  "SURFACE_OT_extrude_curve",
                                  "SURFACE_OT_patch_fill"};
  wmOperatorType *ot = WM_operatortype_find(idnames[std::clamp(type, 0, 5)], false);
  if (ot == nullptr) {
    return OPERATOR_CANCELLED;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  const wmOperatorStatus st = WM_operator_name_call_ptr(C, ot, wm::OpCallContext::ExecDefault, &ptr, nullptr);
  WM_operator_properties_free(&ptr);
  if ((st & OPERATOR_FINISHED) == 0) {
    BKE_report(op->reports,
               RPT_WARNING,
               type == SKETCH_SURF_LOFT ? "Loft needs two or more profiles: select other sketches too" :
               type == SKETCH_SURF_SWEEP ? "Sweep needs a rail and a section: select the other curve too" :
               type == SKETCH_SURF_BIRAIL ? "Birail needs two rails and a section" :
               type == SKETCH_SURF_PATCH ? "Patch fill takes open curves that meet end to end" :
                                           "The surface tool did not run on this sketch");
  }
  /* The tool registered itself with its redo panel; this operator adds nothing of its own. */
  return st;
}

void CURVE_OT_sketch_surface(wmOperatorType *ot)
{
  ot->name = "Surface from Sketch";
  ot->idname = "CURVE_OT_sketch_surface";
  ot->description =
      "Finish the sketch and run a surface tool on it and the other selected curves. Each chain "
      "of the sketch is one exact profile curve";
  ot->exec = sketch_surface_exec;
  ot->poll = sketch_surface_poll;

  static const EnumPropertyItem items[] = {
      {SKETCH_SURF_LOFT, "LOFT", 0, "Loft", "Through this sketch and the other selected profiles"},
      {SKETCH_SURF_SWEEP, "SWEEP", 0, "Sweep Along Rail", "The first selected curve is the rail"},
      {SKETCH_SURF_BIRAIL, "BIRAIL", 0, "Birail", "Two rails, then sections"},
      {SKETCH_SURF_REVOLVE, "REVOLVE", 0, "Revolve", "Turn the profile about an axis"},
      {SKETCH_SURF_EXTRUDE, "EXTRUDE", 0, "Extrude Curve", "Extrude the profile along a direction or a path"},
      {SKETCH_SURF_PATCH, "PATCH", 0, "Patch Fill", "Fill between open curves that meet end to end"},
      {SKETCH_SURF_UPDATE, "UPDATE", 0, "Update Surfaces", "Rebuild the surfaces made from this sketch"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "type", items, SKETCH_SURF_LOFT, "Type", "");
}

/** \} */
