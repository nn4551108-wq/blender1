/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 * Numerical surface-surface intersection shared by trim-by-surface and fillet.
 * This is not an analytic OpenNURBS SSI. One open or one closed transversal
 * branches are returned as separate chains. Tangencies still fail without output.
 * Seeds are boundary Newton hits plus sign changes of the gap between the
 * surfaces, so a crossing that falls between samples is still found.
 */

#include <cmath>
#include <cstdio>
#include <cstring>
#include <utility>

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"
#include "BLI_time.hh"
#include "BLI_math_base.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_rotation.hh"
#include "BLI_math_vector.hh"
#include "BLI_utildefines.hh"
#include "BLI_array.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_global.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "ED_curve.hh"
#include "ED_object.hh"
#include "ED_screen.hh"

#include "GEO_sheet_surface_boolean.hh"
#include "GEO_sheet_surface_fillet.hh"
#include "curve_intern.hh"

using blender::Vector;

#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"
#include "GEO_sheet_ssi.hh"

namespace blender {
using namespace surface_boolean;

static bool is_surface_nurb(const Nurb *nu)
{
  return nu != nullptr && nu->type == CU_NURBS && nu->pntsv > 1 && nu->bp != nullptr &&
         nu->knotsu != nullptr && nu->knotsv != nullptr;
}

bool ed_surf_pair_find(bContext *C,
                       Object **r_ob_a,
                       Nurb **r_nu_a,
                       Object **r_ob_b,
                       Nurb **r_nu_b,
                       const char **r_err)
{
  if (ed_curve_history_replaying()) {
    if (!ed_curve_history_replay_pair(r_ob_a, r_nu_a, r_ob_b, r_nu_b)) {
      *r_err = "History step is missing its two surfaces";
      return false;
    }
    return true;
  }
  if (ed_surface_object_mode(C)) {
    Vector<EdSurfPick> curves, surfs;
    ed_surface_collect(C, curves, surfs);
    if (surfs.size() < 2) {
      *r_err = "Select two NURBS surfaces, in selected_objects order";
      return false;
    }
    *r_ob_a = surfs[0].ob;
    *r_nu_a = surfs[0].nu;
    *r_ob_b = surfs[1].ob;
    *r_nu_b = surfs[1].nu;
    return true;
  }
  Object *ob = CTX_data_edit_object(C);
  if (ob == nullptr || ob->type != OB_SURF) {
    *r_err = "Edit a NURBS surface";
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Nurb *a = nullptr;
  Nurb *b = nullptr;
  Nurb *act = BKE_curve_nurb_active_get(cu);
  if (is_surface_nurb(act)) {
    a = act;
  }
  ListBase *nurbs = object_editcurve_get(ob);
  if (nurbs != nullptr) {
        for (Nurb &nu_ref : listbase_typed<Nurb>((*(nurbs)))) {
      Nurb * nu = &nu_ref;
      if (!is_surface_nurb(nu)) {
        continue;
      }
      if (a == nullptr) {
        a = nu;
      }
      else if (nu != a) {
        b = nu;
        break;
      }
    }
  }
  if (a != nullptr && b != nullptr) {
    *r_ob_a = ob;
    *r_ob_b = ob;
    *r_nu_a = a;
    *r_nu_b = b;
    return true;
  }
  if (a == nullptr) {
    *r_err = "The active object has no NURBS surface";
    return false;
  }
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*CTX_data_main(C), scene, view_layer);
  Object *other = nullptr;
  Nurb *other_nu = nullptr;
    for (Base &base_ref : listbase_typed<Base>((*(BKE_view_layer_object_bases_get(view_layer))))) {
    Base * base = &base_ref;
    Object *cand = base->object;
    if (cand == ob || cand->type != OB_SURF) {
      continue;
    }
    Curve *ocu = id_cast<Curve *>(cand->data);
    ListBase *onurbs = (ocu->editnurb != nullptr) ? &ocu->editnurb->nurbs : &ocu->nurb;
        for (Nurb &nu_ref : listbase_typed<Nurb>((*(onurbs)))) {
      Nurb * nu = &nu_ref;
      if (!is_surface_nurb(nu)) {
        continue;
      }
      const bool selected = (base->flag & BASE_SELECTED) != 0;
      if (other == nullptr || selected) {
        other = cand;
        other_nu = nu;
      }
      if (selected) {
        break;
      }
    }
  }
  if (other == nullptr || other_nu == nullptr) {
    *r_err = "Need a second NURBS surface";
    return false;
  }
  *r_ob_a = ob;
  *r_nu_a = a;
  *r_ob_b = other;
  *r_nu_b = other_nu;
  return true;
}

static int fillet_owner_alloc(Main *bmain)
{
  int max_id = 0;
  auto note = [&](int id) {
    if (id > max_id) {
      max_id = id;
    }
  };
  auto scan = [&](ListBase *lb) {
        for (Nurb &nu_ref : listbase_typed<Nurb>((*(lb)))) {
      Nurb * nu = &nu_ref;
            for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims)) {
        NurbTrim * nt = &nt_ref;
        note(nt->owner_id);
      }
    }
  };
    for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve * cu = &cu_ref;
    note(cu->fillet_owner);
    scan(&cu->nurb);
    if (cu->editnurb != nullptr) {
      scan(&cu->editnurb->nurbs);
    }
  }
  if (max_id >= 0x7fffffff) {
    return 1;
  }
  return max_id + 1;
}

static bool fillet_same_pair(const Curve *cu, const Object *ob_a, const Object *ob_b)
{
  if (cu == nullptr || cu->fillet_owner == 0 || cu->fillet_ob_a == nullptr ||
      cu->fillet_ob_b == nullptr)
  {
    return false;
  }
  return (cu->fillet_ob_a == ob_a && cu->fillet_ob_b == ob_b) ||
         (cu->fillet_ob_a == ob_b && cu->fillet_ob_b == ob_a);
}

static Object *fillet_find_for_pair(Main *bmain,
                                    Scene *scene,
                                    ViewLayer *view_layer,
                                    Object *ob_a,
                                    Object *ob_b)
{
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Object *fallback = nullptr;
    for (Object &ob_ref : listbase_typed<Object>(bmain->objects)) {
    Object * ob = &ob_ref;
    if (ob == ob_a || ob == ob_b || ob->type != OB_SURF || ob->data == nullptr ||
        ID_IS_LINKED(ob))
    {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    if (ID_IS_LINKED(&cu->id) || !fillet_same_pair(cu, ob_a, ob_b)) {
      continue;
    }
    if (BKE_view_layer_base_find(view_layer, ob) != nullptr) {
      return ob;
    }
    if (fallback == nullptr) {
      fallback = ob;
    }
  }
  return fallback;
}

static void fillet_curve_take_surface(Curve *cu, Nurb *nu)
{
  nu->resolu = 8;
  /* An order 2 strip has one row per contact sample, so resolv 1 already shows
   * them all. A fitted spine has fewer rows and keeps its own subdivision. */
  if (nu->orderv <= 2) {
    nu->resolv = 1;
  }
  if (cu->editnurb != nullptr) {
    Nurb *edit_nu = BKE_nurb_duplicate(nu);
    BKE_nurbList_free(&cu->editnurb->nurbs);
    BKE_curve_editNurb_keyIndex_free(&cu->editnurb->keyindex);
    if (edit_nu != nullptr) {
      BLI_addtail(&cu->editnurb->nurbs, edit_nu);
    }
  }
  BKE_nurbList_free(&cu->nurb);
  BLI_addtail(&cu->nurb, nu);
  cu->resolu = 8;
  cu->resolv = nu->resolv;
  cu->flag |= CU_3D;
}

static Object *fillet_find_by_owner(Main *bmain, int owner_id)
{
  if (bmain == nullptr || owner_id == 0) {
    return nullptr;
  }
    for (Object &ob_ref : listbase_typed<Object>(bmain->objects)) {
    Object * ob = &ob_ref;
    if (ob->type != OB_SURF || ob->data == nullptr) {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    if (cu->fillet_owner == owner_id) {
      return ob;
    }
  }
  return nullptr;
}

static int shared_edge_next_id(Main *bmain)
{
  int max_id = 0;
    for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve * cu = &cu_ref;
        for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>(cu->shared_edges)) {
      CurveSharedEdge * edge = &edge_ref;
      if (edge->edge_id > max_id) {
        max_id = edge->edge_id;
      }
    }
  }
  return (max_id >= 0x7fffffff) ? 1 : max_id + 1;
}

static void shared_edge_clear_select(Main *bmain)
{
    for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve * cu = &cu_ref;
        for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>(cu->shared_edges)) {
      CurveSharedEdge * edge = &edge_ref;
      edge->flag = short(edge->flag & ~CU_SHARED_EDGE_SELECT);
    }
  }
}

static bool shared_edge_on_object(Object *ob, CurveSharedEdge **r_edge)
{
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
    for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>(cu->shared_edges)) {
    CurveSharedEdge * edge = &edge_ref;
    if (edge->flag & CU_SHARED_EDGE_SELECT) {
      *r_edge = edge;
      return true;
    }
  }
  return false;
}

static bool shared_edge_resolve(const CurveSharedEdge *edge,
                                Object **ob_a,
                                Nurb **nu_a,
                                Object **ob_b,
                                Nurb **nu_b)
{
  if (edge == nullptr || edge->ob_a == nullptr || edge->ob_b == nullptr) {
    return false;
  }
  Nurb *a = ed_curve_nurb_at(edge->ob_a, edge->nu_index_a, edge->from_edit_a != 0);
  Nurb *b = ed_curve_nurb_at(edge->ob_b, edge->nu_index_b, edge->from_edit_b != 0);
  if (a == nullptr || b == nullptr) {
    return false;
  }
  *ob_a = edge->ob_a;
  *nu_a = a;
  *ob_b = edge->ob_b;
  *nu_b = b;
  return true;
}

static bool ed_shared_edge_find_selected(bContext *C,
                                         Object **ob_a,
                                         Nurb **nu_a,
                                         Object **ob_b,
                                         Nurb **nu_b,
                                         CurveSharedEdge **r_edge)
{
  Vector<Object *> candidates;
  Object *edit = CTX_data_edit_object(C);
  Object *active = CTX_data_active_object(C);
  if (edit != nullptr) {
    candidates.append(edit);
  }
  if (active != nullptr && active != edit) {
    candidates.append(active);
  }
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob != nullptr) {
      candidates.append(ob);
    }
  }
  for (Object *ob : candidates) {
    CurveSharedEdge *edge = nullptr;
    if (!shared_edge_on_object(ob, &edge)) {
      continue;
    }
    if (shared_edge_resolve(edge, ob_a, nu_a, ob_b, nu_b)) {
      *r_edge = edge;
      return true;
    }
  }
  return false;
}

static void shared_edge_trim_ref(Nurb *nu, int *r_index, int *r_owner)
{
  *r_index = -1;
  *r_owner = 0;
  int index = 0;
    for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims)) {
    NurbTrim * nt = &nt_ref;
    *r_index = index;
    *r_owner = nt->owner_id;
    return;
  }
}

static bool commit_trim_from_curve(Main *bmain,
                                   Object *host,
                                   Curve *cu,
                                   Nurb *nu,
                                   const float *uv,
                                   int count,
                                   int trim_type,
                                   bool replace_exterior,
                                   int owner_id,
                                   const char *name,
                                   const char **r_err)
{
  float *cache = nullptr;
  int cache_n = 0;
  int curve_id = 0;
  const float *use_uv = uv;
  int use_n = count;
  if (ed_curve_on_surf_cache_trim(host,
                                  cu,
                                  nu,
                                  uv,
                                  count,
                                  true,
                                  trim_type,
                                  owner_id,
                                  name,
                                  &cache,
                                  &cache_n,
                                  &curve_id) &&
      cache != nullptr && cache_n >= 3)
  {
    use_uv = cache;
    use_n = cache_n;
  }
  const bool ok = ed_nurb_trim_commit_loop(bmain,
                                           cu,
                                           nu,
                                           use_uv,
                                           use_n,
                                           trim_type,
                                           replace_exterior,
                                           false,
                                           owner_id,
                                           r_err);
  if (ok && curve_id != 0) {
    ed_trim_stamp_surf_curve(nu, owner_id, trim_type, curve_id);
  }
  if (cache != nullptr) {
    MEM_freeN(cache);
  }
  return ok;
}

wmOperatorStatus ed_surface_fillet_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  CurveSharedEdge *shared_edge = nullptr;
  const char *err = "Fillet failed";
  const bool replaying = ed_curve_history_replaying();
  if (replaying) {
    if (!ed_curve_history_replay_pair(&ob_a, &nu_a, &ob_b, &nu_b)) {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its fillet inputs");
      return OPERATOR_CANCELLED;
    }
  }
  else if (!ed_shared_edge_find_selected(C, &ob_a, &nu_a, &ob_b, &nu_b, &shared_edge)) {
    if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
      BKE_report(op->reports, RPT_ERROR, err);
      return OPERATOR_CANCELLED;
    }
  }
  const CurveHistStep *replay_step = replaying ? ed_curve_history_replay_step() : nullptr;
  float radius = 0.0f;
  int profile = 0;
  bool reverse = false;
  if (replay_step != nullptr) {
    radius = ed_curve_history_radius(CTX_data_main(C), replay_step, CTX_data_scene(C)->r.cfra);
    profile = replay_step->param_profile;
    reverse = replay_step->param_reverse != 0;
  }
  else {
    radius = RNA_float_get(op->ptr, "radius");
    profile = RNA_enum_get(op->ptr, "profile");
    reverse = RNA_boolean_get(op->ptr, "reverse");
    if (shared_edge != nullptr && (shared_edge->flag & CU_SHARED_EDGE_HAS_RADIUS)) {
      radius = shared_edge->radius;
    }
    Vector<EdSurfPick> inputs;
    inputs.append({ob_a, nu_a});
    inputs.append({ob_b, nu_b});
    EdCurveHistParams params = {};
    params.radius = radius;
    params.profile = profile;
    params.reverse = reverse ? 1 : 0;
    params.keep_original = 1;
    params.edge_id = (shared_edge != nullptr) ? shared_edge->edge_id : 0;
    params.dim_flag = (shared_edge != nullptr && (shared_edge->flag & CU_SHARED_EDGE_HAS_RADIUS)) ?
                          0 :
                          CU_HIST_DIM_RADIUS;
    if (ed_curve_history_append(C, CU_HIST_FILLET, inputs, params)) {
      const wmOperatorStatus st = ed_curve_history_replay(C, op);
      if (st == OPERATOR_FINISHED) {
        return st;
      }
      ed_curve_history_pop_appended();
    }
  }
  surface_fillet::Result built;
  if (!surface_fillet::compute(ob_a, nu_a, ob_b, nu_b, radius, profile, reverse, built, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Nurb *fillet = built.surface;
  const float *loop_a = built.trim_a.data();
  const float *loop_b = built.trim_b.data();
  const int na = built.trim_a.size() / 2;
  const int nb = built.trim_b.size() / 2;
  const int type_a = built.type_a;
  const int type_b = built.type_b;
  const int traced = built.traced;
  const bool chamfer = profile == 1;
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Object *fillet_ob = nullptr;
  int owner_id = 0;
  if (replay_step != nullptr && replay_step->owner_id != 0) {
    owner_id = replay_step->owner_id;
    fillet_ob = fillet_find_by_owner(bmain, owner_id);
  }
  if (fillet_ob == nullptr) {
    fillet_ob = fillet_find_for_pair(bmain, scene, view_layer, ob_a, ob_b);
  }
  if (owner_id == 0) {
    owner_id = (fillet_ob != nullptr) ? id_cast<Curve *>(fillet_ob->data)->fillet_owner :
                                        fillet_owner_alloc(bmain);
  }
  Curve *cu_a = id_cast<Curve *>(ob_a->data);
  Curve *cu_b = id_cast<Curve *>(ob_b->data);
  if (!commit_trim_from_curve(bmain,
                              ob_a,
                              cu_a,
                              nu_a,
                              loop_a,
                              na,
                              type_a,
                              type_a == CU_TRIM_EXTERIOR,
                              owner_id,
                              chamfer ? "Chamfer" : "Fillet",
                              &err) ||
      !commit_trim_from_curve(bmain,
                              ob_b,
                              cu_b,
                              nu_b,
                              loop_b,
                              nb,
                              type_b,
                              type_b == CU_TRIM_EXTERIOR,
                              owner_id,
                              chamfer ? "Chamfer" : "Fillet",
                              &err))
  {
    BKE_nurb_free(fillet);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  BKE_curve_batch_cache_dirty_tag(cu_a, BKE_CURVE_BATCH_DIRTY_ALL);
  if (cu_b != cu_a) {
    BKE_curve_batch_cache_dirty_tag(cu_b, BKE_CURVE_BATCH_DIRTY_ALL);
  }
  DEG_id_tag_update(&ob_a->id, ID_RECALC_GEOMETRY);
  if (ob_b != ob_a) {
    DEG_id_tag_update(&ob_b->id, ID_RECALC_GEOMETRY);
  }
  if (fillet_ob == nullptr) {
    fillet_ob = BKE_object_add_from(
        bmain, scene, view_layer, OB_SURF, chamfer ? "Chamfer" : "Fillet", ob_a);
  }
  /* Contact rows are in world space, so the transition object stays at identity. */
  zero_v3(fillet_ob->loc);
  zero_v3(fillet_ob->rot);
  fillet_ob->scale[0] = fillet_ob->scale[1] = fillet_ob->scale[2] = 1.0f;
  Curve *fillet_cu = id_cast<Curve *>(fillet_ob->data);
  /* U tessellates the rational arc (one span). V is either the fitted cubic
   * spine with its own resolv, or the order 2 fallback with one row per sample. */
  fillet_curve_take_surface(fillet_cu, fillet);
  fillet_cu->fillet_owner = owner_id;
  fillet_cu->fillet_ob_a = ob_a;
  fillet_cu->fillet_ob_b = ob_b;
  DEG_id_tag_update(&fillet_ob->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&fillet_cu->id, ID_RECALC_GEOMETRY);
  DEG_relations_tag_update(bmain);
  BKE_curve_batch_cache_dirty_tag(fillet_cu, BKE_CURVE_BATCH_DIRTY_ALL);
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Base *src_base = BKE_view_layer_base_find(view_layer, ob_a);
  Base *new_base = BKE_view_layer_base_find(view_layer, fillet_ob);
  if (src_base != nullptr) {
    BKE_view_layer_base_select_and_set_active(view_layer, src_base);
  }
  if (new_base != nullptr) {
    new_base->flag |= BASE_SELECTED;
  }
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, fillet_ob);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob_a);
  if (ob_b != ob_a) {
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob_b);
  }
  ed_curve_history_note_output(fillet_ob);
  BKE_reportf(op->reports, RPT_INFO, "Intersection curve has %d points", traced);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_fillet(wmOperatorType *ot)
{
  ot->name = "Fillet";
  ot->idname = "SURFACE_OT_fillet";
  ot->description =
      "Build a fillet or chamfer between two NURBS surfaces along one transversal intersection. "
      "Edit mode uses the active surface and another surface. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects): the first surface, then the second. "
      "Running it again on the same two surfaces replaces that transition and the trims it owns. "
      "Keep Original does not delete the two surfaces that receive the trim";
  ot->exec = ed_surface_fillet_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(
      ot, "Kept for consistency with the other surface tools. The two surfaces that receive the trim are never deleted");
  RNA_def_float(ot->srna, "radius", 0.2f, 1.0e-5f, 1000.0f, "Radius", "Fillet radius", 1.0e-4f, 10.0f);
  static const EnumPropertyItem profile_items[] = {
      {0, "FILLET", 0, "Fillet", "Rational arc section"},
      {1, "CHAMFER", 0, "Chamfer", "Straight section"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "profile", profile_items, 0, "Profile", "Section between the two surfaces");
  RNA_def_boolean(ot->srna, "reverse", false, "Reverse", "Keep the other side of each surface");
}

static const EnumPropertyItem nurbs_boolean_items[] = {
    {CU_TRIM_EXTERIOR, "AND", 0, "Intersect", "Keep the intersection as an exterior trim"},
    {CU_TRIM_INTERIOR, "SUB", 0, "Difference", "Cut the second surface out of the first"},
    {0, nullptr, 0, nullptr, nullptr},
};

/**
 * A closed sheet body, as built by the box, thicken and extrude tools. The sheet
 * boolean keeps faces by testing whether they lie inside the other body, which
 * only means something for a closed one. Open sheets are trimmed like surfaces.
 */
static bool is_sheet_body(const Object *ob)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return false;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  return cu->sheet_kind == CU_SHEET_KIND_SOLID && !BLI_listbase_is_empty(&cu->sheet_edges);
}

wmOperatorStatus ed_surface_boolean_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  CurveSharedEdge *shared_edge = nullptr;
  const char *err = "Surface boolean failed";
  const bool replaying = ed_curve_history_replaying();
  if (replaying) {
    if (!ed_curve_history_replay_pair(&ob_a, &nu_a, &ob_b, &nu_b)) {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its boolean inputs");
      return OPERATOR_CANCELLED;
    }
  }
  else if (!ed_shared_edge_find_selected(C, &ob_a, &nu_a, &ob_b, &nu_b, &shared_edge)) {
    if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
      BKE_report(op->reports, RPT_ERROR, err);
      return OPERATOR_CANCELLED;
    }
  }
  const CurveHistStep *replay_step = replaying ? ed_curve_history_replay_step() : nullptr;
  int trim_type = CU_TRIM_EXTERIOR;
  if (replay_step != nullptr) {
    trim_type = replay_step->param_operation;
  }
  else {
    trim_type = RNA_enum_get(op->ptr, "operation");
    if (is_sheet_body(ob_a) && is_sheet_body(ob_b)) {
      const int op_type = (trim_type == CU_TRIM_INTERIOR) ? 1 : 2;
      const char *msg = "Sheet boolean failed";
      const int status = ed_sheet_boolean_objects(C, ob_a, op_type, &msg);
      Curve *cu_sheet = id_cast<Curve *>(ob_a->data);
      DEG_id_tag_update(&cu_sheet->id, ID_RECALC_GEOMETRY);
      BKE_curve_batch_cache_dirty_tag(cu_sheet, BKE_CURVE_BATCH_DIRTY_ALL);
      WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu_sheet);
      if (status < 0) {
        BKE_report(op->reports, RPT_ERROR, msg);
        return OPERATOR_CANCELLED;
      }
      BKE_report(op->reports, RPT_INFO, msg);
      return OPERATOR_FINISHED;
    }
    if (ed_surface_keep_original(op)) {
      Vector<EdSurfPick> inputs;
      inputs.append({ob_a, nu_a});
      inputs.append({ob_b, nu_b});
      EdCurveHistParams params = {};
      params.operation = trim_type;
      params.keep_original = 1;
      params.edge_id = (shared_edge != nullptr) ? shared_edge->edge_id : 0;
      if (ed_curve_history_append(C, CU_HIST_BOOLEAN, inputs, params)) {
        const wmOperatorStatus st = ed_curve_history_replay(C, op);
        if (st == OPERATOR_FINISHED) {
          return st;
        }
        ed_curve_history_pop_appended();
      }
    }
  }
  EdSSIResult ssi = {nullptr, 0, false};
  if (!ed_surf_ssi_trace(ob_a, nu_a, ob_b, nu_b, &ssi, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  /* Only a sheet takes the imprint. Plain surfaces get trims below: imprinting
   * them would turn them into an open sheet and the inside test then drops faces
   * at random. */
  if (is_sheet_body(ob_a) && ed_sheet_boolean_apply(ob_a, ob_b, nu_a, nu_b, &ssi, trim_type)) {
    ed_ssi_result_free(&ssi);
    Curve *cu_sheet = id_cast<Curve *>(ob_a->data);
    DEG_id_tag_update(&cu_sheet->id, ID_RECALC_GEOMETRY);
    BKE_curve_batch_cache_dirty_tag(cu_sheet, BKE_CURVE_BATCH_DIRTY_ALL);
    ed_curve_history_note_output(ob_a);
    if (!replaying && !ed_surface_keep_original(op) && ed_surface_object_mode(C) && ob_b != ob_a) {
      Vector<Object *> objects;
      objects.append(ob_b);
      ed_surface_drop_sources(C, objects, {});
    }
    WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu_sheet);
    BKE_report(op->reports, RPT_INFO, "Boolean imprinted the intersection onto the sheet");
    return OPERATOR_FINISHED;
  }
  Vector<float> uv_a;
  Vector<float> uv_b;
  for (int i = 0; i < ssi.count; i++) {
    uv_a.append(ssi.points[i].uv_a[0]);
    uv_a.append(ssi.points[i].uv_a[1]);
    uv_b.append(ssi.points[i].uv_b[0]);
    uv_b.append(ssi.points[i].uv_b[1]);
  }
  const bool closed = ssi.closed;
  ed_ssi_result_free(&ssi);
  /* A closed crossing on a periodic surface can run over the seam, and its UV
   * polygon then jumps across the domain. Move the seam of the copy that gets
   * the trim into the widest gap of the loop. */
  int seam_a[2] = {0, 0};
  int seam_b[2] = {0, 0};
  if (closed) {
    for (int dir = 0; dir < 2; dir++) {
      seam_a[dir] = seam_shift(nu_a, uv_a, dir);
      shift_uv(uv_a, dir, seam_a[dir], dir == 0 ? nu_a->pntsu : nu_a->pntsv);
      seam_b[dir] = seam_shift(nu_b, uv_b, dir);
      shift_uv(uv_b, dir, seam_b[dir], dir == 0 ? nu_b->pntsu : nu_b->pntsv);
    }
  }

  const bool both = trim_type == CU_TRIM_EXTERIOR;
  float *loop_a = nullptr;
  float *loop_b = nullptr;
  int na = 0;
  int nb = 0;
  if (!boolean_uv_loop(nu_a, uv_a, closed, &loop_a, &na, &err) ||
      (both && !boolean_uv_loop(nu_b, uv_b, closed, &loop_b, &nb, &err)))
  {
    if (loop_a != nullptr) {
      MEM_freeN(loop_a);
    }
    if (loop_b != nullptr) {
      MEM_freeN(loop_b);
    }
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }

  /* A closed intersection on a cylinder is one parameter-line. It has no
   * area, and using it as an exterior trim fills the tube up to the cut. */
  const float area_eps = 1.0e-3f;
  const bool keep_loop_a = loop_a != nullptr && (!closed || uv_polygon_area(loop_a, na) >= area_eps);
  const bool keep_loop_b = loop_b != nullptr && (!closed || uv_polygon_area(loop_b, nb) >= area_eps);
  if (!keep_loop_a && !keep_loop_b) {
    if (loop_a != nullptr) {
      MEM_freeN(loop_a);
    }
    if (loop_b != nullptr) {
      MEM_freeN(loop_b);
    }
    BKE_report(op->reports, RPT_ERROR, "The intersection does not bound a region of either surface");
    return OPERATOR_CANCELLED;
  }

  Nurb *copy_a = nullptr;
  if (keep_loop_a) {
    copy_a = BKE_nurb_duplicate(nu_a);
    rotate_cyclic_rows(copy_a, 0, seam_a[0]);
    rotate_cyclic_rows(copy_a, 1, seam_a[1]);
    boolean_clear_trims(copy_a);
    ed_surface_nurb_to_world(copy_a, ob_a);
  }
  Nurb *copy_b = nullptr;
  if (keep_loop_b) {
    copy_b = BKE_nurb_duplicate(nu_b);
    rotate_cyclic_rows(copy_b, 0, seam_b[0]);
    rotate_cyclic_rows(copy_b, 1, seam_b[1]);
    boolean_clear_trims(copy_b);
    ed_surface_nurb_to_world(copy_b, ob_b);
  }
  Nurb *primary = (copy_a != nullptr) ? copy_a : copy_b;
  Nurb *extra = (copy_a != nullptr) ? copy_b : nullptr;
  float *loop_primary = (copy_a != nullptr) ? loop_a : loop_b;
  const int n_primary = (copy_a != nullptr) ? na : nb;
  const int type_primary = (copy_a != nullptr) ? trim_type : CU_TRIM_EXTERIOR;
  Object *result = nullptr;
  bool created_result = false;
  bool replaced_result = false;
  ListBaseT<Nurb> saved_nurbs = {nullptr, nullptr};
  if (replaying && replay_step != nullptr && replay_step->out_surf != nullptr &&
      replay_step->out_surf->type == OB_SURF && replay_step->out_surf->data != nullptr &&
      !ID_IS_LINKED(replay_step->out_surf) && !ID_IS_LINKED(replay_step->out_surf->data))
  {
    result = replay_step->out_surf;
    replaced_result = true;
    zero_v3(result->loc);
    zero_v3(result->rot);
    result->scale[0] = result->scale[1] = result->scale[2] = 1.0f;
    Curve *old_cu = id_cast<Curve *>(result->data);
    saved_nurbs = old_cu->nurb;
    BLI_listbase_clear(&old_cu->nurb);
    BLI_addtail(&old_cu->nurb, primary);
  }
  else {
    result = ed_nurb_new_surface_object_world(C, primary, "Boolean");
    created_result = true;
  }
  Curve *cu = id_cast<Curve *>(result->data);
  if (extra != nullptr) {
    extra->resolu = cu->resolu;
    extra->resolv = cu->resolv;
    BLI_addtail(&cu->nurb, extra);
  }
  const bool committed_a = commit_trim_from_curve(CTX_data_main(C),
                                                  result,
                                                  cu,
                                                  primary,
                                                  loop_primary,
                                                  n_primary,
                                                  type_primary,
                                                  type_primary == CU_TRIM_EXTERIOR,
                                                  0,
                                                  "Boolean",
                                                  &err);
  bool committed_b = true;
  if (committed_a && extra != nullptr) {
    committed_b = commit_trim_from_curve(CTX_data_main(C),
                                        result,
                                        cu,
                                        extra,
                                        loop_b,
                                        nb,
                                        CU_TRIM_EXTERIOR,
                                        true,
                                        0,
                                        "Boolean",
                                        &err);
  }
  MEM_freeN(loop_a);
  if (loop_b != nullptr) {
    MEM_freeN(loop_b);
  }
  if (!committed_a || !committed_b) {
    if (created_result) {
      BKE_id_delete(CTX_data_main(C), result);
      DEG_relations_tag_update(CTX_data_main(C));
    }
    else if (replaced_result) {
      BKE_nurbList_free(&cu->nurb);
      cu->nurb = saved_nurbs;
    }
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (replaced_result) {
    BKE_nurbList_free(&saved_nurbs);
    if (cu->editnurb != nullptr) {
      BKE_nurbList_free(&cu->editnurb->nurbs);
      BKE_curve_editNurb_keyIndex_free(&cu->editnurb->keyindex);
            for (Nurb &nu_ref : listbase_typed<Nurb>(cu->nurb)) {
        Nurb * nu = &nu_ref;
        Nurb *edit_nu = BKE_nurb_duplicate(nu);
        if (edit_nu != nullptr) {
          BLI_addtail(&cu->editnurb->nurbs, edit_nu);
        }
      }
    }
  }
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  ed_curve_history_note_output(result);
  if (!replaying && !ed_surface_keep_original(op)) {
    if (ed_surface_object_mode(C)) {
      Vector<Object *> objects;
      objects.append(ob_a);
      if (ob_b != ob_a) {
        objects.append(ob_b);
      }
      ed_surface_drop_sources(C, objects, {});
    }
    else {
      Vector<Nurb *> splines;
      splines.append(nu_a);
      if (nu_b != nu_a) {
        splines.append(nu_b);
      }
      ed_surface_drop_sources(C, {}, splines);
    }
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_boolean(wmOperatorType *ot)
{
  ot->name = "Boolean";
  ot->idname = "SURFACE_OT_boolean";
  ot->description =
      "Boolean two NURBS surfaces by intersecting them and writing an AND or SUB trim. "
      "The result stays a surface object. "
      "Edit mode uses the active surface and another surface. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects): the first surface, then the second";
  ot->exec = ed_surface_boolean_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna,
               "operation",
               nurbs_boolean_items,
               CU_TRIM_EXTERIOR,
               "Operation",
               "Intersect keeps both surfaces inside the crossing; Difference cuts the second from the first");
  ed_surface_define_keep_original(ot, nullptr);
}

static void shared_edge_store(Curve *cu,
                              int edge_id,
                              Object *ob_a,
                              Object *ob_b,
                              int nu_a,
                              int nu_b,
                              short from_a,
                              short from_b,
                              int trim_a,
                              int trim_b,
                              int owner_a,
                              int owner_b,
                              float radius,
                              bool has_radius)
{
  CurveSharedEdge *edge = MEM_callocN<CurveSharedEdge>("CurveSharedEdge");
  edge->edge_id = edge_id;
  edge->flag = CU_SHARED_EDGE_SELECT;
  if (has_radius) {
    edge->flag = short(edge->flag | CU_SHARED_EDGE_HAS_RADIUS);
  }
  edge->ob_a = ob_a;
  edge->ob_b = ob_b;
  edge->nu_index_a = nu_a;
  edge->nu_index_b = nu_b;
  edge->from_edit_a = from_a;
  edge->from_edit_b = from_b;
  edge->trim_index_a = trim_a;
  edge->trim_index_b = trim_b;
  edge->trim_owner_a = owner_a;
  edge->trim_owner_b = owner_b;
  edge->radius = radius;
  BLI_strncpy(edge->name, "Edge", sizeof(edge->name));
  BLI_addtail(&cu->shared_edges, edge);
}

static wmOperatorStatus shared_edge_add_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Shared edge failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (ob_a->data == nullptr || ob_b->data == nullptr || ID_IS_LINKED(ob_a) || ID_IS_LINKED(ob_b) ||
      ID_IS_LINKED(ob_a->data) || ID_IS_LINKED(ob_b->data))
  {
    BKE_report(op->reports, RPT_ERROR, "Shared edge needs local surface objects");
    return OPERATOR_CANCELLED;
  }
  bool from_a = false;
  bool from_b = false;
  const int idx_a = ed_curve_nurb_index(ob_a, nu_a, &from_a);
  const int idx_b = ed_curve_nurb_index(ob_b, nu_b, &from_b);
  if (idx_a < 0 || idx_b < 0) {
    BKE_report(op->reports, RPT_ERROR, "Could not record the surface splines");
    return OPERATOR_CANCELLED;
  }
  int trim_a = -1, trim_b = -1, owner_a = 0, owner_b = 0;
  shared_edge_trim_ref(nu_a, &trim_a, &owner_a);
  shared_edge_trim_ref(nu_b, &trim_b, &owner_b);
  const float radius = RNA_float_get(op->ptr, "radius");
  const bool has_radius = radius > 0.0f;
  Main *bmain = CTX_data_main(C);
  shared_edge_clear_select(bmain);
  const int edge_id = shared_edge_next_id(bmain);
  Curve *cu_a = id_cast<Curve *>(ob_a->data);
  Curve *cu_b = id_cast<Curve *>(ob_b->data);
  shared_edge_store(cu_a,
                    edge_id,
                    ob_a,
                    ob_b,
                    idx_a,
                    idx_b,
                    from_a ? 1 : 0,
                    from_b ? 1 : 0,
                    trim_a,
                    trim_b,
                    owner_a,
                    owner_b,
                    radius,
                    has_radius);
  if (cu_b != cu_a) {
    shared_edge_store(cu_b,
                      edge_id,
                      ob_a,
                      ob_b,
                      idx_a,
                      idx_b,
                      from_a ? 1 : 0,
                      from_b ? 1 : 0,
                      trim_a,
                      trim_b,
                      owner_a,
                      owner_b,
                      radius,
                      has_radius);
  }
  DEG_id_tag_update(&cu_a->id, ID_RECALC_GEOMETRY);
  if (cu_b != cu_a) {
    DEG_id_tag_update(&cu_b->id, ID_RECALC_GEOMETRY);
  }
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu_a);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_shared_edge_add(wmOperatorType *ot)
{
  ot->name = "Add Shared Edge";
  ot->idname = "SURFACE_OT_shared_edge_add";
  ot->description =
      "Record a light shared edge between two surfaces. "
      "Fillet and boolean use it when it is selected, and the radius stays on the edge. "
      "This is not a boundary representation";
  ot->exec = shared_edge_add_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna,
                "radius",
                0.0f,
                0.0f,
                1000.0f,
                "Radius",
                "Zero leaves the radius unset. A positive value stays on the edge",
                0.0f,
                10.0f);
}

static int surf_spans(const Nurb *nu)
{
  const int su = (nu->flagu & CU_NURB_CYCLIC) ? nu->pntsu : nu->pntsu - nu->orderu + 1;
  const int sv = (nu->flagv & CU_NURB_CYCLIC) ? nu->pntsv : nu->pntsv - nu->orderv + 1;
  return max_ii(max_ii(su, sv), 1);
}

/* Exact samples of one marched chain for the fit. The march steps about 1/40 of
 * the model, so the steps are split evenly up to #dense_sample_count samples and
 * every sample is refined onto both surfaces. A marched point that does not
 * refine is kept as it is; an inserted one that does not refine is dropped. */
static void ssi_chain_samples(const Surf &a,
                              const Surf &b,
                              const EdSSIResult &chain,
                              float tol,
                              int target,
                              Vector<float3> &r_points)
{
  r_points.clear();
  const int count = chain.count;
  const bool closed = chain.closed && count >= 3;
  auto hit_of = [](const EdSSIPoint &p) {
    Hit h;
    copy_v3_v3(h.co, p.co);
    h.ua = p.uv_a[0];
    h.va = p.uv_a[1];
    h.ub = p.uv_b[0];
    h.vb = p.uv_b[1];
    copy_v3_v3(h.na, p.n_a);
    copy_v3_v3(h.nb, p.n_b);
    return h;
  };
  auto append = [&](const float co[3]) {
    const float3 p(co[0], co[1], co[2]);
    if (!r_points.is_empty() && math::distance(r_points.last(), p) <= tol * 0.5f) {
      return;
    }
    r_points.append(p);
  };
  const int segs = closed ? count : count - 1;
  float length = 0.0f;
  for (int i = 0; i < segs; i++) {
    length += len_v3v3(chain.points[i].co, chain.points[(i + 1) % count].co);
  }
  const float piece = length / float(max_ii(target - 1, 1));
  for (int i = 0; i < count; i++) {
    const EdSSIPoint &p0 = chain.points[i];
    const Hit h0 = hit_of(p0);
    Hit r = h0;
    append(ssi_refine(a, b, p0.co, tol, r) ? r.co : p0.co);
    if (i >= segs) {
      break;
    }
    const EdSSIPoint &p1 = chain.points[(i + 1) % count];
    const Hit h1 = hit_of(p1);
    const float seg = len_v3v3(p0.co, p1.co);
    const int pieces = (piece > 0.0f) ? max_ii(int(seg / piece + 0.5f), 1) : 1;
    for (int j = 1; j < pieces; j++) {
      const float t = float(j) / float(pieces);
      float guess[3];
      interp_v3_v3v3(guess, p0.co, p1.co, t);
      /* Start from the nearer end: a blend of the parameters breaks across a
       * periodic seam. */
      Hit h = (t < 0.5f) ? h0 : h1;
      if (ssi_refine(a, b, guess, tol, h)) {
        append(h.co);
      }
    }
  }
  /* A loop closed on a seam can end on its own start. */
  if (closed) {
    while (r_points.size() > 3 && math::distance(r_points.first(), r_points.last()) <= tol * 0.5f) {
      r_points.remove_last();
    }
  }
}

static wmOperatorStatus intersection_curve_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Intersection curve failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  EdSSIResult ssi = {nullptr, 0, false};
  if (!ed_surf_ssi_trace(ob_a, nu_a, ob_b, nu_b, &ssi, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (ssi.count < 2 || ssi.points == nullptr) {
    ed_ssi_result_free(&ssi);
    BKE_report(op->reports, RPT_ERROR, "Intersection curve needs at least two points");
    return OPERATOR_CANCELLED;
  }
  /* One cubic per traced chain, fitted to exact dense samples. A crease between
   * the surfaces stays a C0 corner of the fit. A chain that does not fit keeps
   * its exact samples as a polyline. */
  Surf A, B;
  surf_init(A, ob_a, nu_a);
  surf_init(B, ob_b, nu_b);
  const float tol = scene_tol(ob_a, nu_a, ob_b, nu_b);
  const int target = bke::nurbs_fit::dense_sample_count(surf_spans(nu_a) + surf_spans(nu_b));
  Vector<Nurb *> chains;
  for (const EdSSIResult *chain = &ssi; chain != nullptr; chain = chain->next) {
    if (chain->points == nullptr || chain->count < 2) {
      continue;
    }
    Vector<float3> points;
    ssi_chain_samples(A, B, *chain, tol, target, points);
    const bool cyclic = chain->closed && points.size() >= 3;
    bke::nurbs_fit::FitStats stats;
    Nurb *nu = bke::nurbs_fit::fit_curve(points,
                                         cyclic,
                                         {},
                                         bke::nurbs_fit::default_order,
                                         tol,
                                         bke::nurbs_fit::max_fit_rows,
                                         &stats);
    if (nu == nullptr) {
      nu = bke::nurbs_fit::polyline_curve(points, cyclic);
    }
    if (nu != nullptr) {
      chains.append(nu);
    }
  }
  ed_ssi_result_free(&ssi);
  if (chains.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "Could not build the intersection curve");
    return OPERATOR_CANCELLED;
  }

  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Object *curve_ob = BKE_object_add(bmain, scene, view_layer, OB_CURVES_LEGACY, "Intersection");
  zero_v3(curve_ob->loc);
  zero_v3(curve_ob->rot);
  curve_ob->scale[0] = curve_ob->scale[1] = curve_ob->scale[2] = 1.0f;
  Curve *cu = id_cast<Curve *>(curve_ob->data);
  cu->resolu = 12;
  cu->resolv = 1;
  cu->flag |= CU_3D;
  for (Nurb *nu : chains) {
    BLI_addtail(&cu->nurb, nu);
  }

  DEG_id_tag_update(&curve_ob->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_relations_tag_update(bmain);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);

  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Base *base_a = BKE_view_layer_base_find(view_layer, ob_a);
  Base *base_b = (ob_b != ob_a) ? BKE_view_layer_base_find(view_layer, ob_b) : nullptr;
  Base *base_curve = BKE_view_layer_base_find(view_layer, curve_ob);
  if (base_a != nullptr) {
    base_a->flag |= BASE_SELECTED;
  }
  if (base_b != nullptr) {
    base_b->flag |= BASE_SELECTED;
  }
  if (base_curve != nullptr) {
    BKE_view_layer_base_select_and_set_active(view_layer, base_curve);
  }
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, curve_ob);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_intersection_curve(wmOperatorType *ot)
{
  ot->name = "Intersection Curve";
  ot->idname = "SURFACE_OT_intersection_curve";
  ot->description =
      "Build the intersection of two NURBS surfaces as a 3D curve. "
      "The curve is the first result: trim each surface afterwards. "
      "Edit mode uses the active surface and another surface in the same object, or a second surface object. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects): the first surface, then the second";
  ot->exec = intersection_curve_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

/** \} */
}  // namespace blender
