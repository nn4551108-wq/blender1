/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Fillets in two steps: a fillet is first set on edges, as a radius and a
 * profile held by both coedges of each (#CurveSheetEdge.blend_kind), and then every fillet set on
 * the body is made at once. Edges set alike are made in one go, so their chains and the corners
 * between them are planned together; edges set differently are made one set after another, in the
 * order each was first set. Making them takes the declarations off, made or not: what could not be
 * made is reported, as one fillet operator reports it. The fillet operator makes its own edges as
 * one such set (#sheet_blend_make) and leaves fillets set on other edges as they are.
 * Part of sheet_body_fillet.inc; included before the fillet operator.
 */

/** #CurveSheetEdge.blend_kind: one plus the profile, and the flags of how it is made. */
enum {
  SHEET_BLEND_FILLET = 1,
  SHEET_BLEND_CHAMFER = 2,
  SHEET_BLEND_PROFILE_MASK = 0x0f,
  SHEET_BLEND_TANGENT_CHAIN = 0x10,
  SHEET_BLEND_NUMERIC = 0x20,
};

static char sheet_blend_kind_of(const FilletOpts &o)
{
  return char((o.chamfer ? SHEET_BLEND_CHAMFER : SHEET_BLEND_FILLET) |
              (o.tangent_chain ? SHEET_BLEND_TANGENT_CHAIN : 0) |
              (o.numeric ? SHEET_BLEND_NUMERIC : 0));
}

static FilletOpts sheet_blend_opts_of(const CurveSheetEdge &edge)
{
  FilletOpts o;
  o.chamfer = (edge.blend_kind & SHEET_BLEND_PROFILE_MASK) == SHEET_BLEND_CHAMFER;
  o.tangent_chain = (edge.blend_kind & SHEET_BLEND_TANGENT_CHAIN) != 0;
  o.numeric = (edge.blend_kind & SHEET_BLEND_NUMERIC) != 0;
  o.radius = edge.blend_radius;
  o.distance_b = edge.blend_distance_b;
  o.setback = edge.blend_setback;
  return o;
}

static bool sheet_blend_same(const CurveSheetEdge &a, const CurveSheetEdge &b)
{
  return a.blend_kind == b.blend_kind && a.blend_radius == b.blend_radius &&
         a.blend_distance_b == b.blend_distance_b && a.blend_setback == b.blend_setback;
}

/** Set the fillet `o` on the edges `edge_ids` (either coedge names one), or take it off them. */
static void sheet_blend_set(Curve *cu, const Span<int> edge_ids, const FilletOpts *o)
{
  for (const int id : edge_ids) {
    CurveSheetEdge *edge = edge_by_id(cu, id);
    if (edge == nullptr) {
      continue;
    }
    for (CurveSheetEdge *e : {edge, edge_by_id(cu, edge->partner_edge_id)}) {
      if (e == nullptr) {
        continue;
      }
      e->blend_kind = (o != nullptr) ? sheet_blend_kind_of(*o) : char(0);
      e->blend_radius = (o != nullptr) ? o->radius : 0.0f;
      e->blend_distance_b = (o != nullptr) ? o->distance_b : 0.0f;
      e->blend_setback = (o != nullptr) ? o->setback : 0.0f;
    }
  }
}

/** The fillets set on the body: the edges set alike together, each set in the order it was first
 * met, its edges as #fillet_todo names them (the coedge with the lower id). */
struct SheetBlendSet {
  FilletOpts opts;
  Vector<int> todo;
};

static Vector<SheetBlendSet> sheet_blends_set_on(Curve *cu)
{
  Vector<SheetBlendSet> sets;
  Vector<const CurveSheetEdge *> firsts;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.blend_kind == 0 || edge.partner_edge_id == 0 || edge.edge_id > edge.partner_edge_id) {
      continue;
    }
    int at = -1;
    for (int i = 0; i < firsts.size(); i++) {
      if (sheet_blend_same(*firsts[i], edge)) {
        at = i;
        break;
      }
    }
    if (at < 0) {
      firsts.append(&edge);
      sets.append({sheet_blend_opts_of(edge), {}});
      at = int(sets.size()) - 1;
    }
    sets[at].todo.append(edge.edge_id);
  }
  return sets;
}

/**
 * What a fillet step just recorded on `ob` keeps on top of its radius: the setback, and the other
 * distance of a chamfer (a replay without it cuts both faces at the radius).
 */
static void sheet_history_note_fillet_opts(Object *ob, const FilletOpts &opts)
{
  CurveHistStep *step = id_cast<Curve *>(ob->data)->hist_steps.last();
  if (step == nullptr || step->type != CU_HIST_SHEET_FILLET || ed_curve_history_replaying()) {
    return;
  }
  if (opts.setback > 0.0f) {
    step->sheet_setback = opts.setback;
  }
  if (opts.chamfer && opts.distance_b > 0.0f) {
    step->sheet_distance_b = opts.distance_b;
  }
}

/**
 * Make the fillet `opts` on the edges `todo`, recorded as one fillet step of the history when it
 * made any, and add what it did to `total`. One set of #sheet_blends_fix, and the fillet operator.
 */
static void sheet_blend_make(bContext *C,
                             Object *ob,
                             const Span<int> todo,
                             const FilletOpts &opts,
                             FilletResult &total)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<CurveHistRef> refs;
  sheet_refs_of_edges(cu, todo, refs);
  const FilletResult res = sheet_fillet_apply(ob, todo, opts);
  if (res.made > 0) {
    sheet_history_record_fillet(
        C, ob, refs, opts.radius, opts.chamfer, opts.tangent_chain, opts.numeric);
    if (!refs.is_empty()) {
      sheet_history_note_fillet_opts(ob, opts);
    }
  }
  total.made += res.made;
  total.skipped += res.skipped;
  if (res.made == 0 || res.skipped > 0 || !res.degraded_verts.is_empty()) {
    total.why = res.why;
  }
  total.degraded_verts.extend(res.degraded_verts);
  total.skipped_edges.extend(res.skipped_edges);
  total.corners.extend(res.corners);
}

/**
 * Make every fillet set on `ob`, one set after another, and take each set's declaration off once
 * it had its turn, made or not. The results of the sets, added up.
 */
static FilletResult sheet_blends_fix(bContext *C, Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const int count = int(sheet_blends_set_on(cu).size());
  FilletResult total;
  total.why = "No fillet is set on the body";
  for (int turn = 0; turn < count; turn++) {
    /* The edges of the set whose turn it is, found again by their declaration: an earlier set
     * can have cut them back into pieces with new ids, which hold the declaration still, or
     * taken them. The first set still on the body is next. */
    cu = id_cast<Curve *>(ob->data);
    const Vector<SheetBlendSet> sets = sheet_blends_set_on(cu);
    if (sets.is_empty()) {
      break;
    }
    const SheetBlendSet &set = sets[0];
    sheet_blend_make(C, ob, set.todo, set.opts, total);
    /* This set had its turn: what of it is left, it could not make. */
    cu = id_cast<Curve *>(ob->data);
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.blend_kind == sheet_blend_kind_of(set.opts) &&
          edge.blend_radius == set.opts.radius && edge.blend_distance_b == set.opts.distance_b &&
          edge.blend_setback == set.opts.setback)
      {
        edge.blend_kind = 0;
        edge.blend_radius = edge.blend_distance_b = edge.blend_setback = 0.0f;
      }
    }
  }
  return total;
}

/** The setback is how far the fillets stop short; below the radius it is a mistake. */
static const char *sheet_blend_check(const FilletOpts &o)
{
  if (o.setback > 0.0f && o.setback < o.radius) {
    return "The setback is shorter than the radius";
  }
  return nullptr;
}

static wmOperatorStatus sheet_blend_set_exec(bContext *C, wmOperator *op)
{
  const char *err = "Set fillet failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  sheet_sew(ob);
  const Vector<int> todo = fillet_todo(cu, RNA_int_get(op->ptr, "edge_id"));
  if (todo.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "The sheet has no shared edge to set a fillet on");
    return OPERATOR_CANCELLED;
  }
  if (RNA_boolean_get(op->ptr, "clear")) {
    sheet_blend_set(cu, todo, nullptr);
    BKE_reportf(op->reports, RPT_INFO, "Took the fillet off %d edges", int(todo.size()));
    sheet_tag(C, ob);
    return OPERATOR_FINISHED;
  }
  const FilletOpts opts = fillet_opts_get(op->ptr);
  if (const char *why = sheet_blend_check(opts)) {
    BKE_report(op->reports, RPT_ERROR, why);
    return OPERATOR_CANCELLED;
  }
  sheet_blend_set(cu, todo, &opts);
  sheet_tag(C, ob);
  BKE_reportf(op->reports, RPT_INFO, "Set a fillet on %d edges", int(todo.size()));
  return OPERATOR_FINISHED;
}

static void fillet_report(wmOperator *op, const FilletResult &res);

static wmOperatorStatus sheet_blends_fix_exec(bContext *C, wmOperator *op)
{
  const char *err = "Making the fillets failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  sheet_sew(ob);
  if (sheet_blends_set_on(id_cast<Curve *>(ob->data)).is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "No fillet is set on the body");
    return OPERATOR_CANCELLED;
  }
  const FilletResult res = sheet_blends_fix(C, ob);
  sheet_tag(C, ob);
  fillet_report(op, res);
  return (res.made == 0) ? OPERATOR_CANCELLED : OPERATOR_FINISHED;
}

/** The properties a fillet is set with, the fillet operator's. */
static void sheet_blend_props(wmOperatorType *ot)
{
  RNA_def_int(ot->srna, "edge_id", 0, 0, 1000000, "Edge", "Shared edge id. Zero uses the selected edges, or the first", 0, 1000);
  PropertyRNA *radius_prop = RNA_def_float_distance(
      ot->srna, "radius", 0.1f, 1.0e-5f, 1000.0f, "Radius", "Fillet radius", 1.0e-4f, 10.0f);
  RNA_def_property_ui_range(radius_prop, 1.0e-4f, 10.0f, 1.0, 4);
  static const EnumPropertyItem items[] = {
      {0, "FILLET", 0, "Fillet", "Rounded section"},
      {1, "CHAMFER", 0, "Chamfer", "Straight section"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "profile", items, 0, "Profile", "Section between the two faces");
  RNA_def_float(ot->srna, "distance_b", 0.0f, 0.0f, 1000.0f, "Second Distance", "Chamfer distance on the other face. Zero uses Radius for both", 0.0f, 10.0f);
  RNA_def_float(ot->srna, "angle", 0.0f, 0.0f, 1.57f, "Angle", "Chamfer angle from the first face, in radians. Sets the second distance when that is zero", 0.0f, 1.2f);
  RNA_def_boolean(ot->srna, "tangent_chain", true, "Tangent Chain", "Also round the edges that carry on from each edge tangentially");
  RNA_def_float_distance(ot->srna, "setback", 0.0f, 0.0f, 1000.0f, "Setback", "How far the fillets stop short of a corner where three or more meet. Zero stops them as close as the corner allows", 0.0f, 10.0f);
  static const EnumPropertyItem solver_items[] = {
      {0, "AUTO", 0, "Auto", "Analytic sections where they fit, the rolling ball elsewhere"},
      {1, "NUMERIC", 0, "Numeric", "The rolling ball on every edge, also where a section fits"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  PropertyRNA *prop = RNA_def_enum(ot->srna, "solver", solver_items, 0, "Solver", "How the fillet section is found");
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}

void SURFACE_OT_sheet_blend_set(wmOperatorType *ot)
{
  ot->name = "Set Sheet Fillet";
  ot->idname = "SURFACE_OT_sheet_blend_set";
  ot->description =
      "Set a fillet or chamfer on edges without making it yet. Make Fillets makes every fillet "
      "set on the body at once";
  ot->exec = sheet_blend_set_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  sheet_blend_props(ot);
  RNA_def_boolean(ot->srna, "clear", false, "Clear", "Take the fillet set on the edges off them");
}

void SURFACE_OT_sheet_blends_fix(wmOperatorType *ot)
{
  ot->name = "Make Sheet Fillets";
  ot->idname = "SURFACE_OT_sheet_blends_fix";
  ot->description =
      "Make every fillet set on the body: edges set alike together, so the corners between "
      "them are planned at once. What cannot be made is skipped and reported";
  ot->exec = sheet_blends_fix_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}
