/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_ring.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static bool ring_id_int_get(ID *id, const char *name, int &r_value)
{
  IDProperty *props = IDP_GetProperties(id);
  if (props == nullptr) {
    return false;
  }
  IDProperty *prop = IDP_GetPropertyTypeFromGroup(props, name, IDP_INT);
  if (prop == nullptr) {
    return false;
  }
  r_value = IDP_int_get(prop);
  return true;
}

static Object *ring_find_gem(Main *bmain, Object *host, const int index)
{
  for (Object *ob = static_cast<Object *>(bmain->objects.first_); ob != nullptr;
       ob = static_cast<Object *>(ob->id.next))
  {
    if (ob == host || ob->type != OB_EMPTY) {
      continue;
    }
    int stored = -1;
    if (!ring_id_int_get(&ob->id, "stone_index", stored) || stored != index) {
      continue;
    }
    int host_session = 0;
    ring_id_int_get(&host->id, "stone_session", host_session);
    int gem_session = -1;
    if (!ring_id_int_get(&ob->id, "stone_session", gem_session) || gem_session != host_session) {
      continue;
    }
    return ob;
  }
  return nullptr;
}

/** The Gem empties of the stones `0..count` of `host` as they are now, for #jewel_stones. */
static Vector<StoneGemIn> ring_stone_gems(Main *bmain, Object *host, const int count)
{
  Vector<StoneGemIn> gems;
  for (int i = 0; i < count; i++) {
    gems.append({});
    StoneGemIn &in = gems.last();
    Object *gem = ring_find_gem(bmain, host, i);
    if (gem == nullptr) {
      continue;
    }
    in.exists = true;
    in.loc = float3(gem->loc);
    float sx = 0.0f, sy = 0.0f, sz = 0.0f;
    const bool has = ring_id_float_get(&gem->id, "seat_x", sx) &&
                     ring_id_float_get(&gem->id, "seat_y", sy) &&
                     ring_id_float_get(&gem->id, "seat_z", sz);
    in.manual = has && math::distance(in.loc, float3(sx, sy, sz)) > 1.0e-3f;
    float stored_d = 0.0f;
    float stored_nom = 0.0f;
    const bool has_d = ring_id_float_get(&gem->id, "stone_diameter", stored_d);
    const bool has_n = ring_id_float_get(&gem->id, "stone_nominal", stored_nom);
    in.own_diameter = has_d && has_n && std::fabs(stored_d - stored_nom) > 1.0e-4f;
    in.diameter = stored_d;
  }
  return gems;
}

/**
 * Set each stone's Gem empty to its seat, making the ones that are missing (in the collections
 * of `host`, with its stone session), as #jewel_stones said.
 */
static void ring_stone_gems_place(bContext *C,
                                  Object *host,
                                  const Span<StoneSeat> seats,
                                  const float diameter,
                                  const int session)
{
  Main *bmain = CTX_data_main(C);
  for (int i = 0; i < seats.size(); i++) {
    const StoneSeat &seat = seats[i];
    Object *gem = ring_find_gem(bmain, host, i);
    if (gem == nullptr) {
      gem = BKE_object_add(bmain, CTX_data_scene(C), CTX_data_view_layer(C), OB_EMPTY, "Gem");
      ring_id_int(&gem->id, "stone_index", i);
      ring_id_int(&gem->id, "stone_session", session);
    }
    if (!seat.manual) {
      copy_v3_v3(gem->loc, seat.loc);
      ring_id_float(&gem->id, "seat_x", seat.loc.x);
      ring_id_float(&gem->id, "seat_y", seat.loc.y);
      ring_id_float(&gem->id, "seat_z", seat.loc.z);
    }
    if (!seat.own_diameter) {
      ring_id_float(&gem->id, "stone_diameter", diameter);
      ring_id_float(&gem->id, "stone_nominal", diameter);
    }
    gem->empty_drawsize = seat.diameter * 0.5f;
    ring_id_float(&gem->id, "seat_dx", seat.drill.x);
    ring_id_float(&gem->id, "seat_dy", seat.drill.y);
    ring_id_float(&gem->id, "seat_dz", seat.drill.z);
    if (seat.turn) {
      gem->rotmode = ROT_MODE_QUAT;
      copy_v4_v4(gem->quat, seat.quat);
    }
  }
}

static int sheet_stones_apply(bContext *C,
                              Object *host,
                              Object *path,
                              const int count,
                              const float diameter,
                              const float gap,
                              const float depth,
                              const float density,
                              const float direction[3],
                              const float angle_start,
                              const float angle_span,
                              const bool record,
                              const char **r_msg)
{
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr || count < 1 ||
      diameter <= 1.0e-6f)
  {
    *r_msg = "Stones need a sheet body, a count and a diameter";
    return -1;
  }
  int session = 1;
  ring_id_int_get(&host->id, "stone_session", session);
  if (record) {
    session += 1;
    ring_id_int(&host->id, "stone_session", session);
  }
  StonesParams p;
  p.count = count;
  p.diameter = diameter;
  p.gap = gap;
  p.depth = depth;
  p.density = density;
  p.direction = float3(direction);
  p.angle_start = angle_start;
  p.angle_span = angle_span;
  Vector<StoneSeat> seats;
  const int seated = jewel_stones(
      host, path, p, ring_stone_gems(CTX_data_main(C), host, count), seats, r_msg);
  ring_stone_gems_place(C, host, seats, diameter, session);
  if (seated < 0) {
    return -1;
  }
  if (record && !ed_curve_history_replaying()) {
    ed_curve_history_append_sheet_stones(
        C, host, path, count, diameter, gap, depth, density, direction, angle_start, angle_span);
  }
  sheet_tag(C, host);
  return seated;
}

static wmOperatorStatus sheet_stones_exec(bContext *C, wmOperator *op)
{
  Object *host = CTX_data_active_object(C);
  Object *path = nullptr;
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (ob != host && (ob->type == OB_CURVES_LEGACY || ob->type == OB_SURF)) {
      path = ob;
    }
  }
  CTX_DATA_END;
  if (host == nullptr || host->type != OB_SURF) {
    BKE_report(op->reports, RPT_ERROR, "The active object must be the sheet body");
    return OPERATOR_CANCELLED;
  }
  float direction[3];
  RNA_float_get_array(op->ptr, "direction", direction);
  const char *msg = "Stones failed";
  const int seated = sheet_stones_apply(C,
                                        host,
                                        path,
                                        RNA_int_get(op->ptr, "count"),
                                        RNA_float_get(op->ptr, "diameter"),
                                        RNA_float_get(op->ptr, "gap"),
                                        RNA_float_get(op->ptr, "depth"),
                                        RNA_float_get(op->ptr, "density"),
                                        direction,
                                        RNA_float_get(op->ptr, "start"),
                                        RNA_float_get(op->ptr, "span"),
                                        true,
                                        &msg);
  if (seated < 0) {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, msg);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_stones(wmOperatorType *ot)
{
  ot->name = "Seat Stones";
  ot->idname = "SURFACE_OT_sheet_stones";
  ot->description =
      "Place gems along a circle and drill a seat for each. A cutter that misses the body is "
      "skipped. A gem moved by hand keeps its place when the row is built again";
  ot->exec = sheet_stones_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "count", 4, 1, 64, "Count", "How many stones", 1, 32);
  RNA_def_float_distance(ot->srna,
                         "diameter",
                         0.3f,
                         1.0e-4f,
                         1.0e4f,
                         "Diameter",
                         "Stone and seat diameter",
                         0.01f,
                         10.0f);
  RNA_def_float_distance(ot->srna,
                         "gap",
                         0.2f,
                         0.0f,
                         1.0e4f,
                         "Gap",
                         "Arc length between stones, added to the diameter",
                         0.0f,
                         10.0f);
  RNA_def_float_distance(ot->srna,
                         "depth",
                         0.3f,
                         1.0e-4f,
                         1.0e4f,
                         "Depth",
                         "How far each seat is drilled along Direction",
                         0.01f,
                         10.0f);
  RNA_def_float(ot->srna,
                "density",
                15.0f,
                0.0f,
                1.0e4f,
                "Density",
                "Multiplies the sheet volume to give the metal mass",
                0.0f,
                30.0f);
  RNA_def_float_vector(ot->srna,
                       "direction",
                       3,
                       nullptr,
                       -1.0f,
                       1.0f,
                       "Direction",
                       "Drill direction in world space",
                       -1.0f,
                       1.0f);
  RNA_def_float(ot->srna,
                "start",
                0.0f,
                -1.0e4f,
                1.0e4f,
                "Start",
                "On a circle, the start angle in radians. On any other curve, the arc length where the row begins",
                0.0f,
                6.2832f);
  RNA_def_float(ot->srna,
                "span",
                0.0f,
                0.0f,
                1.0e4f,
                "Span",
                "On a circle, the arc in radians. On any other curve, the arc length. Zero keeps stepping by diameter plus gap",
                0.0f,
                6.2832f);
}

wmOperatorStatus ed_sheet_stones_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  const CurveHistInput *in = nullptr;
  for (const CurveHistInput &item : listbase_typed<CurveHistInput>(step->inputs)) {
    in = &item;
    break;
  }
  Object *path = (in != nullptr) ? in->ob : nullptr;
  const float frame = float(CTX_data_scene(C)->r.cfra);
  StonesParams p;
  p.count = step->param_count;
  p.diameter = ed_curve_history_radius(CTX_data_main(C), step, frame);
  p.gap = step->param_angle;
  p.depth = ed_curve_history_depth(step, frame);
  p.density = step->patch_tension > 0.0f ? step->patch_tension : 15.0f;
  p.direction = float3(step->extrude_dir);
  p.angle_start = step->revolve_center[0];
  p.angle_span = step->revolve_center[1];
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr || p.count < 1 ||
      p.diameter <= 1.0e-6f)
  {
    BKE_reportf(op->reports,
                RPT_WARNING,
                "Step %d: Stones need a sheet body, a count and a diameter",
                step->step_id);
    return OPERATOR_CANCELLED;
  }
  int session = 1;
  ring_id_int_get(&host->id, "stone_session", session);
  Vector<StoneSeat> seats;
  sheet_op::Body body = sheet_op::body_of(host);
  const sheet_op::Result r = sheet_op::stones(body,
                                              path,
                                              p,
                                              ring_stone_gems(CTX_data_main(C), host, p.count),
                                              seats,
                                              sheet_op::replay_context(*step));
  /* The stones go to their Gem empties: the second output of the step. */
  ring_stone_gems_place(C, host, seats, p.diameter, session);
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  sheet_tag(C, host);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_ring_exec(bContext *C, wmOperator *op)
{
  const float inner = RNA_float_get(op->ptr, "radius");
  const float thickness = RNA_float_get(op->ptr, "thickness");
  const float width = RNA_float_get(op->ptr, "width");
  const float shank = RNA_float_get(op->ptr, "shank");
  const float cavity = RNA_float_get(op->ptr, "cavity");
  Main *bmain = CTX_data_main(C);
  Object *ob = BKE_object_add(bmain, CTX_data_scene(C), CTX_data_view_layer(C), OB_SURF, "Ring");
  const char *msg = "Ring failed";
  if (sheet_ring_apply(ob, inner, thickness, width, &msg, shank, cavity) < 0) {
    BKE_id_delete(bmain, ob);
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  if (!ed_curve_history_append_sheet_ring(C, ob, inner, thickness, width, shank, cavity)) {
    BKE_report(op->reports, RPT_WARNING, "The ring was built but not recorded");
  }
  sheet_tag(C, ob);
  BKE_report(op->reports, RPT_INFO, msg);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_ring(wmOperatorType *ot)
{
  ot->name = "Ring Band";
  ot->idname = "SURFACE_OT_sheet_ring";
  ot->description = "Build a closed annular band. The inner radius is the ring size";
  ot->exec = sheet_ring_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_distance(
      ot->srna, "radius", 1.0f, 1.0e-4f, 1.0e4f, "Inner Radius", "Hole radius", 0.1f, 20.0f);
  RNA_def_float_distance(ot->srna,
                         "thickness",
                         0.2f,
                         1.0e-4f,
                         1.0e4f,
                         "Thickness",
                         "Wall thickness, kept when the size changes",
                         0.05f,
                         5.0f);
  RNA_def_float_distance(
      ot->srna, "width", 0.5f, 1.0e-4f, 1.0e4f, "Width", "Band width along the axis, at the face", 0.05f, 5.0f);
  RNA_def_float_distance(
      ot->srna, "shank", 0.0f, 0.0f, 1.0e4f, "Shank", "Width opposite the face. Zero keeps Width", 0.0f, 5.0f);
  RNA_def_float_distance(ot->srna,
                         "cavity",
                         0.0f,
                         0.0f,
                         1.0e4f,
                         "Hollow Wall",
                         "Metal left on each side of a hollow band. Zero is solid",
                         0.0f,
                         2.0f);
}

wmOperatorStatus ed_sheet_ring_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  const float frame = float(CTX_data_scene(C)->r.cfra);
  const sheet_op::RingParams p = sheet_op::ring_params_from_step(
      *step,
      ed_curve_history_radius(CTX_data_main(C), step, frame),
      ed_curve_history_depth(step, frame));
  sheet_op::Result r;
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr) {
    r.why = "A ring needs an inner radius, a wall thickness and a width";
  }
  else {
    sheet_op::Body body = sheet_op::body_of(host);
    r = sheet_op::ring(body, p, sheet_op::replay_context(*step));
  }
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_ring_size_exec(bContext *C, wmOperator *op)
{
  Object *host = CTX_data_active_object(C);
  if (host == nullptr || host->type != OB_SURF || host->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The active object must be the ring");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(host->data);
  CurveHistStep *ring = nullptr;
  for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu->hist_steps)) {
    if (step.type == CU_HIST_SHEET_RING) {
      ring = &step;
    }
  }
  if (ring == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "This body has no ring size to change");
    return OPERATOR_CANCELLED;
  }
  const float radius = RNA_float_get(op->ptr, "radius");
  if (radius < 1.0e-4f) {
    BKE_report(op->reports, RPT_ERROR, "The ring radius must be positive");
    return OPERATOR_CANCELLED;
  }
  const float thickness = (ring->flag & CU_HIST_DIM_DEPTH) ? ring->dim_depth : ring->param_depth;
  const float outer = radius + thickness;
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (ob == host || ob->type != OB_SURF || ob->data == nullptr) {
      continue;
    }
    Curve *pattern = id_cast<Curve *>(ob->data);
    for (CurveHistStep &step : listbase_typed<CurveHistStep>(pattern->hist_steps)) {
      if (step.type != CU_HIST_SHEET_WRAP) {
        continue;
      }
      step.param_radius = outer;
      step.dim_radius = outer;
      step.flag |= CU_HIST_DIM_RADIUS;
      step.dim_flag |= CU_HIST_DIM_RADIUS;
    }
  }
  CTX_DATA_END;
  ring->param_radius = radius;
  ring->dim_radius = radius;
  ring->flag |= CU_HIST_DIM_RADIUS;
  ring->dim_flag |= CU_HIST_DIM_RADIUS;
  const wmOperatorStatus st = ed_curve_history_replay(C, op);
  if (st != OPERATOR_FINISHED) {
    return st;
  }
  BKE_report(op->reports, RPT_INFO, "Resized the ring");
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_ring_size(wmOperatorType *ot)
{
  ot->name = "Ring Size";
  ot->idname = "SURFACE_OT_sheet_ring_size";
  ot->description =
      "Change the inner radius. Wall thickness stays, stones keep their size and reseat along "
      "the arc, and a selected wrapped pattern follows the new outer radius";
  ot->exec = sheet_ring_size_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float_distance(ot->srna,
                         "radius",
                         1.0f,
                         1.0e-4f,
                         1.0e4f,
                         "Inner Radius",
                         "New hole radius. Gems and the wall thickness are unchanged",
                         0.1f,
                         20.0f);
}

/** The seat of the stone `index` of `host`; false when it has no Gem empty. */
static bool ring_seat_of(Main *bmain, Object *host, const int index, JewelSeat &r_seat)
{
  Object *gem = ring_find_gem(bmain, host, index);
  if (gem == nullptr) {
    return false;
  }
  r_seat.diameter = gem->empty_drawsize * 2.0f;
  ring_id_float_get(&gem->id, "stone_diameter", r_seat.diameter);
  r_seat.at = float3(gem->loc);
  ring_id_float_get(&gem->id, "seat_dx", r_seat.drill.x);
  ring_id_float_get(&gem->id, "seat_dy", r_seat.drill.y);
  ring_id_float_get(&gem->id, "seat_dz", r_seat.drill.z);
  return true;
}

static Object *ring_host_input(const CurveHistStep *step)
{
  for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step->inputs)) {
    if (in.ob != nullptr) {
      return in.ob;
    }
  }
  return nullptr;
}

static int sheet_prongs_apply(bContext *C,
                              Object *host,
                              const int index,
                              const int count,
                              const float height,
                              const float thick,
                              const float lean,
                              const bool record,
                              const char **r_msg)
{
  if (host == nullptr || host->type != OB_SURF) {
    *r_msg = "Prongs need the ring";
    return -1;
  }
  JewelSeat seat;
  if (!ring_seat_of(CTX_data_main(C), host, index, seat)) {
    *r_msg = "No seated stone to set";
    return -1;
  }
  const int added = jewel_prongs(host, seat, count, height, thick, lean, r_msg);
  if (added < 0) {
    return -1;
  }
  if (record && !ed_curve_history_replaying()) {
    ed_curve_history_append_sheet_jewel(C,
                                        host,
                                        CU_HIST_SHEET_PRONG,
                                        ELEM(count, 4, 6) ? count : 4,
                                        height,
                                        thick,
                                        lean,
                                        index,
                                        nullptr,
                                        nullptr);
  }
  sheet_tag(C, host);
  return added;
}

static int sheet_bezel_apply(bContext *C,
                             Object *host,
                             const int index,
                             const float height,
                             const float wall,
                             const bool record,
                             const char **r_msg)
{
  if (host == nullptr || host->type != OB_SURF) {
    *r_msg = "A bezel needs the ring";
    return -1;
  }
  JewelSeat seat;
  if (!ring_seat_of(CTX_data_main(C), host, index, seat)) {
    *r_msg = "No seated stone to set";
    return -1;
  }
  if (jewel_bezel(host, seat, height, wall, r_msg) < 0) {
    return -1;
  }
  if (record && !ed_curve_history_replaying()) {
    ed_curve_history_append_sheet_jewel(
        C, host, CU_HIST_SHEET_BEZEL, 1, height, wall, 0.0f, index, nullptr, nullptr);
  }
  sheet_tag(C, host);
  return 1;
}

/**
 * The text curve to engrave in: `source` when it is one, else a new text object in the scene.
 * Its text becomes `text` and it gets the built-in font when it has none.
 */
static Object *jewel_engrave_font(bContext *C, Object *source, const char *text)
{
  Object *font = source;
  if (font == nullptr || font->type != OB_FONT) {
    font = BKE_object_add(
        CTX_data_main(C), CTX_data_scene(C), CTX_data_view_layer(C), OB_FONT, "Engraving");
  }
  Curve *font_cu = id_cast<Curve *>(font->data);
  if (font_cu->str != nullptr) {
    MEM_freeN(font_cu->str);
  }
  font_cu->str = BLI_strdup(text);
  font_cu->len = int(strlen(font_cu->str));
  font_cu->len_char32 = BLI_strlen_utf8(font_cu->str);
  if (font_cu->vfont == nullptr) {
    font_cu->vfont = BKE_vfont_builtin_ensure();
    id_us_plus(&font_cu->vfont->id);
  }
  return font;
}

static int jewel_engrave_apply(bContext *C,
                               Object *host,
                               const char *text,
                               Object *source,
                               const float depth,
                               const bool record,
                               const char **r_msg)
{
  if (host == nullptr || host->type != OB_SURF || text == nullptr || text[0] == '\0') {
    *r_msg = "Engraving needs the ring and a short line of text";
    return -1;
  }
  Object *font = jewel_engrave_font(C, source, text);
  const int cut = jewel_engrave(host, *id_cast<const Curve *>(font->data), text, depth, r_msg);
  if (cut < 0) {
    return -1;
  }
  if (record && !ed_curve_history_replaying()) {
    ed_curve_history_append_sheet_jewel(
        C, host, CU_HIST_SHEET_ENGRAVE, cut, depth, 0.0f, 0.0f, 0, font, text);
  }
  sheet_tag(C, host);
  return cut;
}

static Object *jewel_engrave_host(bContext *C);

static wmOperatorStatus sheet_prongs_exec(bContext *C, wmOperator *op)
{
  Object *host = jewel_engrave_host(C);
  const char *msg = "Prongs failed";
  const int added = sheet_prongs_apply(C,
                                       host,
                                       RNA_int_get(op->ptr, "index"),
                                       RNA_int_get(op->ptr, "count"),
                                       RNA_float_get(op->ptr, "height"),
                                       RNA_float_get(op->ptr, "thickness"),
                                       RNA_float_get(op->ptr, "lean"),
                                       true,
                                       &msg);
  if (added < 0) {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, msg);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_bezel_exec(bContext *C, wmOperator *op)
{
  Object *host = jewel_engrave_host(C);
  const char *msg = "Bezel failed";
  if (sheet_bezel_apply(C,
                        host,
                        RNA_int_get(op->ptr, "index"),
                        RNA_float_get(op->ptr, "height"),
                        RNA_float_get(op->ptr, "wall"),
                        true,
                        &msg) < 0)
  {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, msg);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus sheet_gem_exec(bContext *C, wmOperator *op)
{
  Object *host = jewel_engrave_host(C);
  const int index = RNA_int_get(op->ptr, "index");
  Main *bmain = CTX_data_main(C);
  Object *empty = ring_find_gem(bmain, host, index);
  if (empty == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "No seated stone to cut a gem for");
    return OPERATOR_CANCELLED;
  }
  float diameter = empty->empty_drawsize * 2.0f;
  ring_id_float_get(&empty->id, "stone_diameter", diameter);
  Object *gem = BKE_object_add(bmain, CTX_data_scene(C), CTX_data_view_layer(C), OB_SURF, "Brilliant");
  if (sheet_gem_build(gem, float3(0.0f), diameter) < 0) {
    BKE_id_delete(bmain, gem);
    BKE_report(op->reports, RPT_ERROR, "The brilliant did not close");
    return OPERATOR_CANCELLED;
  }
  gem->parent = empty;
  zero_v3(gem->loc);
  if (!ed_curve_history_replaying()) {
    ed_curve_history_append_sheet_jewel(
        C, gem, CU_HIST_SHEET_GEM, 1, diameter, 0.0f, 0.0f, index, host, nullptr);
  }
  BKE_report(op->reports, RPT_INFO, "Cut a round brilliant");
  return OPERATOR_FINISHED;
}

static bool jewel_object_is_ring(Object *ob)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  for (const CurveHistStep &step : listbase_typed<CurveHistStep>(cu->hist_steps)) {
    if (step.type == CU_HIST_SHEET_RING) {
      return true;
    }
  }
  return false;
}

/** Engraving has to cut the band. A gem left active by the stone step is not that band. */
static Object *jewel_engrave_host(bContext *C)
{
  Object *active = CTX_data_active_object(C);
  if (jewel_object_is_ring(active)) {
    return active;
  }
  Object *only = nullptr;
  for (Object &ob : CTX_data_main(C)->objects) {
    if (!jewel_object_is_ring(&ob)) {
      continue;
    }
    if (only != nullptr) {
      return active;
    }
    only = &ob;
  }
  return only != nullptr ? only : active;
}

static wmOperatorStatus sheet_engrave_exec(bContext *C, wmOperator *op)
{
  Object *host = jewel_engrave_host(C);
  char text[64];
  RNA_string_get(op->ptr, "text", text);
  const char *msg = "Engraving failed";
  if (jewel_engrave_apply(C, host, text, nullptr, RNA_float_get(op->ptr, "depth"), true, &msg) < 0) {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, msg);
  return OPERATOR_FINISHED;
}

wmOperatorStatus ed_sheet_jewel_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *host = step->out_surf;
  sheet_op::Result r;
  r.why = "Jewel step failed";
  const sheet_op::Context ctx = sheet_op::replay_context(*step);
  sheet_op::JewelParams p;
  p.count = step->param_count;
  p.height = step->param_radius;
  p.thickness = step->param_depth;
  p.lean = step->param_angle;
  const bool body_ok = host != nullptr && host->type == OB_SURF && host->data != nullptr;
  Object *empty = nullptr;
  if (ELEM(step->type, CU_HIST_SHEET_PRONG, CU_HIST_SHEET_BEZEL)) {
    JewelSeat seat;
    if (!body_ok) {
      r.why = (step->type == CU_HIST_SHEET_PRONG) ? "Prongs need the ring" :
                                                    "A bezel needs the ring";
    }
    else if (!ring_seat_of(CTX_data_main(C), host, step->param_profile, seat)) {
      r.why = "No seated stone to set";
    }
    else {
      sheet_op::Body body = sheet_op::body_of(host);
      r = (step->type == CU_HIST_SHEET_PRONG) ? sheet_op::prongs(body, seat, p, ctx) :
                                                sheet_op::bezel(body, seat, p, ctx);
    }
  }
  else if (step->type == CU_HIST_SHEET_GEM) {
    /* The ring is the input; the brilliant sits on the Gem empty of its stone. */
    Object *ring = ring_host_input(step);
    empty = (ring != nullptr) ? ring_find_gem(CTX_data_main(C), ring, step->param_profile) :
                                nullptr;
    if (empty != nullptr && body_ok) {
      sheet_op::Body body = sheet_op::body_of(host);
      r = sheet_op::gem(body, step->param_radius, ctx);
    }
    else {
      r.why = "The brilliant did not close";
    }
  }
  else if (step->type == CU_HIST_SHEET_ENGRAVE) {
    const char *text = step->name_count;
    if (!body_ok || text[0] == '\0') {
      r.why = "Engraving needs the ring and a short line of text";
    }
    else {
      /* The text curve the engraving was made with, only read; without one, the built-in font. */
      Object *source = ring_host_input(step);
      Curve *scratch = nullptr;
      const Curve *font_cu = nullptr;
      if (source != nullptr && source->type == OB_FONT && source->data != nullptr &&
          id_cast<const Curve *>(source->data)->vfont != nullptr)
      {
        font_cu = id_cast<const Curve *>(source->data);
      }
      else {
        scratch = static_cast<Curve *>(BKE_libblock_alloc(
            nullptr, ID_CU_LEGACY, "Engraving", LIB_ID_CREATE_NO_MAIN | LIB_ID_CREATE_NO_USER_REFCOUNT));
        BKE_curve_init(scratch, OB_FONT);
        scratch->vfont = BKE_vfont_builtin_ensure();
        font_cu = scratch;
      }
      sheet_op::Body body = sheet_op::body_of(host);
      r = sheet_op::engrave(body, *font_cu, text, step->param_radius, ctx);
      if (scratch != nullptr) {
        BKE_id_free(nullptr, scratch);
      }
    }
  }
  if (!r.ok) {
    BKE_reportf(op->reports, RPT_WARNING, "Step %d: %s", step->step_id, r.why.c_str());
    return OPERATOR_CANCELLED;
  }
  if (step->type == CU_HIST_SHEET_GEM) {
    host->parent = empty;
    zero_v3(host->loc);
  }
  else {
    sheet_tag(C, host);
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_prongs(wmOperatorType *ot)
{
  ot->name = "Prongs";
  ot->idname = "SURFACE_OT_sheet_prongs";
  ot->description =
      "Add four or six claws around one seated stone. The tip bends in over the crown and the "
      "base bites the girdle. A height taller than the stone uses the crown height";
  ot->exec = sheet_prongs_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "index", 0, 0, 64, "Stone", "stone_index of the gem", 0, 16);
  RNA_def_int(ot->srna, "count", 4, 4, 6, "Count", "Four or six prongs", 4, 6);
  RNA_def_float_distance(ot->srna, "height", 0.7f, 1.0e-4f, 100.0f, "Height", "Prong height", 0.05f, 5.0f);
  RNA_def_float_distance(
      ot->srna, "thickness", 0.18f, 1.0e-4f, 10.0f, "Thickness", "Prong diameter", 0.02f, 1.0f);
  RNA_def_float_distance(
      ot->srna, "lean", 0.12f, 0.0f, 10.0f, "Lean", "How far the tip moves outward", 0.0f, 1.0f);
}

void SURFACE_OT_sheet_bezel(wmOperatorType *ot)
{
  ot->name = "Bezel";
  ot->idname = "SURFACE_OT_sheet_bezel";
  ot->description = "Add a thin wall around one seated stone";
  ot->exec = sheet_bezel_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "index", 0, 0, 64, "Stone", "stone_index of the gem", 0, 16);
  RNA_def_float_distance(ot->srna, "height", 0.35f, 1.0e-4f, 100.0f, "Height", "Bezel height", 0.05f, 2.0f);
  RNA_def_float_distance(ot->srna, "wall", 0.12f, 1.0e-4f, 10.0f, "Wall", "Bezel thickness", 0.02f, 1.0f);
}

void SURFACE_OT_sheet_gem(wmOperatorType *ot)
{
  ot->name = "Round Brilliant";
  ot->idname = "SURFACE_OT_sheet_gem";
  ot->description = "Cut a round brilliant for one seated stone. It is not joined to the ring";
  ot->exec = sheet_gem_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "index", 0, 0, 64, "Stone", "stone_index of the gem", 0, 16);
}

void SURFACE_OT_sheet_engrave(wmOperatorType *ot)
{
  ot->name = "Engrave";
  ot->idname = "SURFACE_OT_sheet_engrave";
  ot->description = "Cut a short line of text into the inner wall";
  ot->exec = sheet_engrave_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_string(ot->srna, "text", "LOVE", 64, "Text", "Up to 63 characters");
  RNA_def_float_distance(ot->srna, "depth", 0.15f, 1.0e-4f, 5.0f, "Depth", "How deep the letters cut", 0.02f, 1.0f);
}
