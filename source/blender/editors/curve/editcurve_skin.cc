/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 * Skin a set of aligned NURBS curves into a tensor-product surface, and the
 * operators that build or edit those surfaces (loft, rails, revolve, extrude,
 * offset, rebuild, degree elevation, knot insertion, interior smoothing).
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <utility>

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_layer_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

#include "BLI_array.hh"
#include "BLI_expr_pylike_eval.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_rotation.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_time.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_curve_geometry_io.hh"
#include "BKE_geometry_set_instances.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_report.hh"
#include "BKE_sheet_kernel.hh"
#include "BKE_sketch.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"
#include "DEG_depsgraph_query.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "ED_curve.hh"
#include "ED_object.hh"
#include "ED_screen.hh"

#include "curve_intern.hh"

using blender::Vector;

#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector_c.hh"
#include "GEO_sheet_construct.hh"
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_sketch_feature.hh"
#include "GEO_sheet_surface.hh"

namespace blender {
using namespace surface_construct;
static constexpr int SKIN_MAX_PTS = 64;

static void direction_to_local(Object *ob, const float dir_world[3], float dir_local[3])
{
  float mat[4][4], imat[4][4];
  BKE_object_to_mat4(ob, mat);
  copy_v3_v3(dir_local, dir_world);
  if (invert_m4_m4(imat, mat)) {
    mul_mat3_m4_v3(imat, dir_local);
  }
}

static void point_to_local(Object *ob, const float world[3], float local[3])
{
  float mat[4][4], imat[4][4];
  BKE_object_to_mat4(ob, mat);
  copy_v3_v3(local, world);
  if (invert_m4_m4(imat, mat)) {
    mul_m4_v3(imat, local);
  }
}

struct NurbOwner {
  Vector<Nurb *> items;
  ~NurbOwner()
  {
    for (Nurb *nu : items) {
      if (nu != nullptr) {
        BKE_nurb_free(nu);
      }
    }
  }
  Nurb *add(Nurb *nu)
  {
    if (nu != nullptr) {
      items.append(nu);
    }
    return nu;
  }
};

/** \} */

/* -------------------------------------------------------------------- */
/** \name Evaluation
 * \{ */

Object *ed_nurb_new_surface_object(bContext *C, Object *src_ob, Nurb *nu, const char *name)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Object *ob = BKE_object_add_from(bmain, scene, view_layer, OB_SURF, name, src_ob);
  Curve *cu = id_cast<Curve *>(ob->data);
  cu->resolu = SKIN_RES;
  cu->resolv = SKIN_RES;
  cu->flag |= CU_3D;

  float src_mat[4][4], dst_mat[4][4], dst_inv[4][4];
  BKE_object_to_mat4(src_ob, src_mat);
  BKE_object_to_mat4(ob, dst_mat);
  if (!invert_m4_m4(dst_inv, dst_mat)) {
    unit_m4(dst_inv);
  }
  const int npts = nu->pntsu * max_ii(nu->pntsv, 1);
  for (int i = 0; i < npts; i++) {
    float co[3];
    copy_v3_v3(co, nu->bp[i].vec);
    mul_m4_v3(src_mat, co);
    mul_m4_v3(dst_inv, co);
    copy_v3_v3(nu->bp[i].vec, co);
  }
  nu->resolu = std::max<short>(nu->resolu, 1);
  nu->resolv = (nu->pntsv > 1) ? std::max<short>(nu->resolv, 1) : 1;
  BLI_addtail(&cu->nurb, nu);

  DEG_id_tag_update(&ob->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_relations_tag_update(bmain);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);

  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Base *src_base = BKE_view_layer_base_find(view_layer, src_ob);
  Base *new_base = BKE_view_layer_base_find(view_layer, ob);
  if (src_base != nullptr) {
    BKE_view_layer_base_select_and_set_active(view_layer, src_base);
  }
  if (new_base != nullptr) {
    new_base->flag |= BASE_SELECTED;
  }
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return ob;
}

Object *ed_nurb_new_surface_object_world(bContext *C, Nurb *nu, const char *name)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  Object *ob = BKE_object_add(bmain, scene, view_layer, OB_SURF, name);
  zero_v3(ob->loc);
  zero_v3(ob->rot);
  ob->scale[0] = ob->scale[1] = ob->scale[2] = 1.0f;
  Curve *cu = id_cast<Curve *>(ob->data);
  cu->resolu = SKIN_RES;
  cu->resolv = SKIN_RES;
  cu->flag |= CU_3D;
  nu->resolu = std::max<short>(nu->resolu, 1);
  nu->resolv = (nu->pntsv > 1) ? std::max<short>(nu->resolv, 1) : 1;
  BLI_addtail(&cu->nurb, nu);

  DEG_id_tag_update(&ob->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_relations_tag_update(bmain);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);

  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  Base *new_base = BKE_view_layer_base_find(view_layer, ob);
  if (new_base != nullptr) {
    BKE_view_layer_base_select_and_set_active(view_layer, new_base);
  }
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, ob);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return ob;
}

static void tag_edited(bContext *C, Object *ob, bool anim)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  if (anim && ED_curve_updateAnimPaths(CTX_data_main(C), cu)) {
    WM_event_add_notifier(C, NC_OBJECT | ND_KEYS, ob);
  }
}

static bool nurb_is_selected(const Nurb *nu)
{
  if (nu->hide != 0) {
    return false;
  }
  if (nu->type == CU_BEZIER && nu->bezt != nullptr) {
    for (int i = 0; i < nu->pntsu; i++) {
      if (BEZT_ISSEL_ANY(&nu->bezt[i])) {
        return true;
      }
    }
    return false;
  }
  if (nu->bp == nullptr) {
    return false;
  }
  const int n = nu->pntsu * max_ii(nu->pntsv, 1);
  for (int i = 0; i < n; i++) {
    if (nu->bp[i].f1 & SELECT) {
      return true;
    }
  }
  return false;
}

static Nurb *active_surface(Object *ob, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  auto ok = [](const Nurb *nu) -> bool {
    return nu != nullptr && nu->type == CU_NURBS && nu->pntsv > 1 && nu->bp != nullptr &&
           nu->knotsu != nullptr && nu->knotsv != nullptr;
  };
  Nurb *nu = BKE_curve_nurb_active_get(cu);
  if (ok(nu)) {
    return nu;
  }
  ListBase *nurbs = object_editcurve_get(ob);
  if (nurbs != nullptr) {
    for (Nurb &it_ref : listbase_typed<Nurb>((*(nurbs)))) {
      Nurb *it = &it_ref;
      if (ok(it) && nurb_is_selected(it)) {
        return it;
      }
    }
    for (Nurb &it_ref : listbase_typed<Nurb>((*(nurbs)))) {
      Nurb *it = &it_ref;
      if (ok(it)) {
        return it;
      }
    }
  }
  *r_err = "Active spline must be a NURBS surface";
  return nullptr;
}

bool ed_surface_object_mode(const bContext *C)
{
  return CTX_data_edit_object(C) == nullptr;
}

bool ED_surface_tool_poll(bContext *C)
{
  if (ED_operator_editsurf(C)) {
    return true;
  }
  if (CTX_data_mode_enum(C) != CTX_MODE_OBJECT) {
    return false;
  }
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    const Object *ob = static_cast<const Object *>(ptr.data);
    if (ob != nullptr && ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF)) {
      return true;
    }
  }
  CTX_wm_operator_poll_msg_set(C, "Select a curve or a surface");
  return false;
}

static bool pick_is_surface(const Nurb *nu)
{
  return nu != nullptr && nu->type == CU_NURBS && nu->pntsv > 1 && nu->bp != nullptr &&
         nu->knotsu != nullptr && nu->knotsv != nullptr;
}

static bool pick_is_curve(const Nurb *nu)
{
  if (nu == nullptr || nu->pntsv > 1 || nu->pntsu < 2) {
    return false;
  }
  if (nu->type == CU_BEZIER) {
    return nu->bezt != nullptr;
  }
  return nu->bp != nullptr;
}

static void collect_from_list(Object *ob,
                              ListBase *nurbs,
                              bool selected_only,
                              Vector<EdSurfPick> &curves,
                              Vector<EdSurfPick> &surfs)
{
  if (nurbs == nullptr) {
    return;
  }
  for (Nurb &nu_ref : listbase_typed<Nurb>((*(nurbs)))) {
    Nurb *nu = &nu_ref;
    if (nu->hide != 0) {
      continue;
    }
    if (selected_only && !nurb_is_selected(nu)) {
      continue;
    }
    if (pick_is_surface(nu)) {
      surfs.append({ob, nu});
    }
    else if (nu->pntsv <= 1 && (selected_only || pick_is_curve(nu))) {
      curves.append({ob, nu});
    }
  }
}

void ed_surface_collect(bContext *C, Vector<EdSurfPick> &curves, Vector<EdSurfPick> &surfs)
{
  curves.clear();
  surfs.clear();
  if (!ed_surface_object_mode(C)) {
    Object *ob = CTX_data_edit_object(C);
    if (ob == nullptr || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF)) {
      return;
    }
    collect_from_list(ob, object_editcurve_get(ob), true, curves, surfs);
    return;
  }
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob == nullptr || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF)) {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    collect_from_list(ob, &cu->nurb, false, curves, surfs);
  }
}

bool ed_surface_active(bContext *C, Object **r_ob, Nurb **r_nu, const char **r_err)
{
  if (!ed_surface_object_mode(C)) {
    Object *ob = CTX_data_edit_object(C);
    Nurb *nu = active_surface(ob, r_err);
    if (nu == nullptr) {
      return false;
    }
    *r_ob = ob;
    *r_nu = nu;
    return true;
  }
  Vector<EdSurfPick> curves, surfs;
  ed_surface_collect(C, curves, surfs);
  (void)curves;
  if (surfs.is_empty()) {
    *r_err = "Select a NURBS surface";
    return false;
  }
  Object *active = CTX_data_active_object(C);
  const EdSurfPick *pick = &surfs[0];
  if (active != nullptr && active->type == OB_SURF) {
    for (const EdSurfPick &surf : surfs) {
      if (surf.ob == active) {
        pick = &surf;
        break;
      }
    }
  }
  *r_ob = pick->ob;
  *r_nu = pick->nu;
  return true;
}

bool ed_surface_curve_and_surface(bContext *C,
                                  EdSurfPick *r_surf,
                                  EdSurfPick *r_curve,
                                  const char **r_err)
{
  Vector<EdSurfPick> curves, surfs;
  ed_surface_collect(C, curves, surfs);
  if (surfs.is_empty() || curves.is_empty()) {
    *r_err = "Select a NURBS surface and a curve";
    return false;
  }
  const EdSurfPick *curve = nullptr;
  for (const EdSurfPick &item : curves) {
    if (item.ob != surfs[0].ob && item.nu != surfs[0].nu) {
      curve = &item;
      break;
    }
  }
  if (curve == nullptr) {
    for (const EdSurfPick &item : curves) {
      if (item.nu != surfs[0].nu) {
        curve = &item;
        break;
      }
    }
  }
  if (curve == nullptr) {
    *r_err = "Select a NURBS surface and a curve";
    return false;
  }
  *r_surf = surfs[0];
  *r_curve = *curve;
  return true;
}

Nurb *ed_surface_working_curve(const EdSurfPick &src, bool to_world)
{
  /* A sketch owns the curve definition.  The NURBS stored on its Curve datablock
   * is only the display/export cache and may have been touched by an older curve
   * editing path.  Rebuild the selected chain from the sketch before a surface
   * operator consumes it, so rails and sections use the same constrained geometry
   * that the user drew. */
  if (src.ob != nullptr && src.ob->type == OB_CURVES_LEGACY && src.ob->data != nullptr &&
      src.nu != nullptr && BKE_sketch_id_has(static_cast<const ID *>(src.ob->data)))
  {
    Curve *cu = id_cast<Curve *>(src.ob->data);
    const int wanted_charidx = src.nu->charidx;
    const ListBase *source_nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
    int wanted_index = -1;
    int wanted_piece = -1;
    int piece = 0;
    for (const Nurb &nu : listbase_typed<Nurb>(*source_nurbs)) {
      if (&nu == src.nu) {
        wanted_index = BLI_findindex(source_nurbs, src.nu);
        wanted_piece = piece;
        break;
      }
      if (wanted_charidx > 0 && nu.charidx == wanted_charidx) {
        piece++;
      }
    }
    if (wanted_index < 0) {
      return nullptr;
    }
    Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(src.ob->data), nullptr);
    if (sk == nullptr) {
      return nullptr;
    }
    const char *err = nullptr;
    ListBaseT<Nurb> built = {nullptr, nullptr};
    Nurb *result = nullptr;
    if (BKE_sketch_solve(sk, nullptr, &err) &&
        BKE_sketch_append_nurbs(sk, &built, std::max<short>(cu->resolu, 1), &err) > 0)
    {
      int index = 0;
      int current_piece = 0;
      for (Nurb &nu : listbase_typed<Nurb>(built)) {
        bool matches = false;
        if (wanted_charidx > 0) {
          matches = nu.charidx == wanted_charidx && current_piece == wanted_piece;
          if (nu.charidx == wanted_charidx) {
            current_piece++;
          }
        }
        else {
          matches = index == wanted_index;
        }
        if (matches) {
          result = duplicate_as_nurbs(&nu);
          break;
        }
        index++;
      }
    }
    BKE_nurbList_free(&built);
    BKE_sketch_free(sk);
    if (result == nullptr) {
      return nullptr;
    }
    if (to_world) {
      ed_surface_nurb_to_world(result, src.ob);
    }
    return result;
  }
  Nurb *nu = duplicate_as_nurbs(src.nu);
  if (nu != nullptr && to_world) {
    ed_surface_nurb_to_world(nu, src.ob);
  }
  return nu;
}

/**
 * A sweep normally consumes two or more chains from one sketch. Solving that sketch once per
 * chain is needlessly expensive for large A-class profiles, and used to make a simple sweep
 * appear to hang. Keep the solved/exported chains for the duration of one operator call. The
 * sketch remains the source of truth; this is only a per-call cache of its authoritative curves.
 */
struct SketchWorkingCache {
  Object *ob = nullptr;
  ListBaseT<Nurb> built = {nullptr, nullptr};
  bool ready = false;

  ~SketchWorkingCache()
  {
    BKE_nurbList_free(&built);
  }

  bool ensure(Object *source)
  {
    if (ready) {
      return ob == source;
    }
    ob = source;
    if (ob == nullptr || ob->type != OB_CURVES_LEGACY || ob->data == nullptr) {
      return false;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    if (!BKE_sketch_id_has(static_cast<const ID *>(ob->data))) {
      return false;
    }
    Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(ob->data), nullptr);
    if (sk == nullptr) {
      return false;
    }
    const char *err = nullptr;
    ready = BKE_sketch_solve(sk, nullptr, &err) &&
            BKE_sketch_append_nurbs(sk, &built, std::max<short>(cu->resolu, 1), &err) > 0;
    BKE_sketch_free(sk);
    return ready;
  }

  Nurb *curve(const EdSurfPick &src, const bool to_world)
  {
    if (!ready || src.ob != ob || src.nu == nullptr) {
      return nullptr;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    const int wanted_charidx = src.nu->charidx;
    const ListBase *source_nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
    int wanted_index = -1;
    int wanted_piece = -1;
    int piece = 0;
    for (const Nurb &nu : listbase_typed<Nurb>(*source_nurbs)) {
      if (&nu == src.nu) {
        wanted_index = BLI_findindex(source_nurbs, src.nu);
        wanted_piece = piece;
        break;
      }
      if (wanted_charidx > 0 && nu.charidx == wanted_charidx) {
        piece++;
      }
    }
    if (wanted_index < 0) {
      return nullptr;
    }
    int index = 0;
    int current_piece = 0;
    for (Nurb &nu : listbase_typed<Nurb>(built)) {
      bool matches = false;
      if (wanted_charidx > 0) {
        matches = nu.charidx == wanted_charidx && current_piece == wanted_piece;
        if (nu.charidx == wanted_charidx) {
          current_piece++;
        }
      }
      else {
        matches = index == wanted_index;
      }
      if (matches) {
        Nurb *result = duplicate_as_nurbs(&nu);
        if (result != nullptr && to_world) {
          ed_surface_nurb_to_world(result, ob);
        }
        return result;
      }
      index++;
    }
    return nullptr;
  }
};

void ed_surface_define_keep_original(wmOperatorType *ot, const char *description)
{
  if (description == nullptr) {
    description =
        "Keep the curves and surfaces used by this tool. When off, they are deleted after success";
  }
  RNA_def_boolean(ot->srna, "keep_original", true, "Keep Original", description);
}

bool ed_surface_keep_original(const wmOperator *op)
{
  if (op == nullptr || op->ptr == nullptr) {
    return true;
  }
  PropertyRNA *prop = RNA_struct_find_property(op->ptr, "keep_original");
  if (prop == nullptr) {
    return true;
  }
  return RNA_boolean_get(op->ptr, "keep_original");
}

void ed_surface_drop_sources(bContext *C,
                             const Vector<Object *> &objects,
                             const Vector<Nurb *> &edit_splines)
{
  if (!edit_splines.is_empty()) {
    Object *edit = CTX_data_edit_object(C);
    ListBase *nurbs = (edit != nullptr) ? object_editcurve_get(edit) : nullptr;
    if (nurbs != nullptr) {
      for (Nurb *nu : edit_splines) {
        if (nu != nullptr && BLI_findindex(nurbs, nu) != -1) {
          BLI_remlink(nurbs, nu);
          BKE_nurb_free(nu);
        }
      }
      tag_edited(C, edit, false);
    }
  }
  if (objects.is_empty() || !ed_surface_object_mode(C)) {
    return;
  }
  Main *bmain = CTX_data_main(C);
  Vector<Object *> unique;
  for (Object *ob : objects) {
    if (ob == nullptr) {
      continue;
    }
    bool seen = false;
    for (Object *have : unique) {
      if (have == ob) {
        seen = true;
        break;
      }
    }
    if (!seen) {
      unique.append(ob);
    }
  }
  for (Object *ob : unique) {
    BKE_id_delete(bmain, ob);
  }
  DEG_relations_tag_update(bmain);
  WM_event_add_notifier(C, NC_SCENE | ND_LAYER_CONTENT, CTX_data_scene(C));
}

static void drop_used_picks(bContext *C, const wmOperator *op, const Vector<EdSurfPick> &used)
{
  if (ed_surface_keep_original(op) || used.is_empty()) {
    return;
  }
  if (ed_surface_object_mode(C)) {
    Vector<Object *> objects;
    for (const EdSurfPick &pick : used) {
      objects.append(pick.ob);
    }
    ed_surface_drop_sources(C, objects, {});
  }
  else {
    Vector<Nurb *> splines;
    for (const EdSurfPick &pick : used) {
      splines.append(pick.nu);
    }
    ed_surface_drop_sources(C, {}, splines);
  }
}

/* Scoped replay is used when replacing one reconstruction base. Other bodies,
 * including its modeling tools, keep their current committed geometry. */
static Object *g_history_replay_owner = nullptr;
static Vector<Object *> g_history_deferred_delete;

static bool hist_is_sheet_step(const int type)
{
  return ELEM(type,
              CU_HIST_SHEET_BOOLEAN,
              CU_HIST_SHEET_FILLET,
              CU_HIST_SHEET_OFFSET_FACE,
              CU_HIST_SHEET_PULL,
              CU_HIST_SHEET_THICKEN,
              CU_HIST_SHEET_DELETE_FACE,
              CU_HIST_SHEET_DRAFT,
              CU_HIST_SHEET_EXTEND,
              CU_HIST_SHEET_FEATURE,
              CU_HIST_SHEET_MIRROR,
              CU_HIST_SHEET_RING,
              CU_HIST_SHEET_PRONG,
              CU_HIST_SHEET_BEZEL,
              CU_HIST_SHEET_GEM,
              CU_HIST_SHEET_ENGRAVE,
              CU_HIST_SHEET_FLOW) ||
         ELEM(type,
              CU_HIST_SHEET_PILLOW,
              CU_HIST_SHEET_FADE,
              CU_HIST_TPMS_RECONSTRUCT,
              CU_HIST_SHEET_IMPRINT,
              CU_HIST_SHEET_PLANAR,
              CU_HIST_SHEET_TRANSFORM,
              CU_HIST_SHEET_DEFORM,
              CU_HIST_SHEET_ARRAY);
}

void ed_curve_history_defer_delete(Object *object)
{
  if (object != nullptr && !g_history_deferred_delete.contains(object)) {
    g_history_deferred_delete.append(object);
  }
}

bool ed_curve_history_array_output_suppressed(Main *bmain, Object *object)
{
  if (bmain == nullptr || object == nullptr) {
    return false;
  }
  if (g_history_deferred_delete.contains(object)) {
    return true;
  }
  for (Curve &curve : listbase_typed<Curve>(bmain->curves)) {
    if (ID_REAL_USERS(&curve.id) <= 0) {
      continue;
    }
    for (CurveHistStep &step : curve.hist_steps) {
      if (step.type != CU_HIST_SHEET_ARRAY) {
        continue;
      }
      for (const CurveHistArrayInstance &instance : step.sheet_array_instances) {
        if (instance.object == object) {
          return (step.flag & CU_HIST_SUPPRESSED) != 0 || (step.flag & CU_HIST_FAILED) != 0 ||
                 (instance.flag & CU_SHEET_ARRAY_INSTANCE_SUPPRESSED) != 0;
        }
      }
    }
  }
  return false;
}

static CurveHistStep *g_replay_step = nullptr;
static CurveHistStep *g_appended = nullptr;
static Curve *g_appended_cu = nullptr;
static Object *g_last_output = nullptr;

bool ed_curve_history_replaying()
{
  return g_replay_step != nullptr;
}

CurveHistStep *ed_curve_history_replay_step()
{
  return g_replay_step;
}

void ed_curve_history_note_output(Object *ob)
{
  g_last_output = ob;
}

Nurb *ed_curve_nurb_at(Object *ob, int nu_index, bool from_edit)
{
  if (ob == nullptr || ob->data == nullptr || nu_index < 0) {
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (from_edit && cu->editnurb != nullptr) {
    Nurb *nu = static_cast<Nurb *>(BLI_findlink(&cu->editnurb->nurbs, nu_index));
    if (nu != nullptr) {
      return nu;
    }
  }
  Nurb *nu = static_cast<Nurb *>(BLI_findlink(&cu->nurb, nu_index));
  if (nu == nullptr && cu->editnurb != nullptr) {
    nu = static_cast<Nurb *>(BLI_findlink(&cu->editnurb->nurbs, nu_index));
  }
  return nu;
}

int ed_curve_nurb_index(Object *ob, const Nurb *nu, bool *r_from_edit)
{
  if (r_from_edit != nullptr) {
    *r_from_edit = false;
  }
  if (ob == nullptr || nu == nullptr || ob->data == nullptr) {
    return -1;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (cu->editnurb != nullptr) {
    const int idx = BLI_findindex(&cu->editnurb->nurbs, nu);
    if (idx != -1) {
      if (r_from_edit != nullptr) {
        *r_from_edit = true;
      }
      return idx;
    }
  }
  return BLI_findindex(&cu->nurb, nu);
}

/** Sketch inputs of the step being replayed that no chain of their sketch holds any more. */
static int g_replay_lost = 0;

/**
 * The curve of the sketch chain  in recorded, found by the uids of its curves: entities added
 * or removed since renumber the chains. False when no chain holds any of them;  r_lost is then
 * set. Inputs recorded without uids, and inputs that are not sketches, keep their #nu_index.
 */
static bool hist_sketch_nurb_index(const CurveHistInput *in, int *r_index, bool *r_lost)
{
  *r_lost = false;
  if (in->sketch_uids[0] <= 0 || !BKE_sketch_id_has(static_cast<const ID *>(in->ob->data))) {
    return false;
  }
  Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(in->ob->data), nullptr);
  if (sk == nullptr) {
    return false;
  }
  const int chain = BKE_sketch_find_chain(sk, in->sketch_uids, 4);
  BKE_sketch_free(sk);
  if (chain < 0) {
    *r_lost = true;
    return false;
  }
  Curve *cu = id_cast<Curve *>(in->ob->data);
  const ListBase *nurbs = (in->from_edit && cu->editnurb != nullptr) ? &cu->editnurb->nurbs :
                                                                       &cu->nurb;
  int index = 0;
  bool numbered = false;
  for (const Nurb &nu : listbase_typed<Nurb>(*nurbs)) {
    if (nu.charidx == chain + 1) {
      *r_index = index;
      return true;
    }
    numbered |= nu.charidx > 0;
    index++;
  }
  /* Curves of a file that lost their chain numbers on reading: one curve per chain, in order. */
  if (!numbered && chain < index) {
    *r_index = chain;
    return true;
  }
  *r_lost = true;
  return false;
}

static bool hist_resolve_input(const CurveHistInput *in, EdSurfPick &pick)
{
  if (in == nullptr || in->ob == nullptr || in->ob->data == nullptr) {
    return false;
  }
  if (!ELEM(in->ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return false;
  }
  int nu_index = in->nu_index;
  bool lost = false;
  if (!hist_sketch_nurb_index(in, &nu_index, &lost) && lost) {
    return false;
  }
  Nurb *nu = ed_curve_nurb_at(in->ob, nu_index, in->from_edit != 0);
  if (nu == nullptr) {
    return false;
  }
  pick.ob = in->ob;
  pick.nu = nu;
  return true;
}

bool ed_curve_history_input_pick(const CurveHistInput *in, EdSurfPick &r_pick)
{
  return hist_resolve_input(in, r_pick);
}

bool ed_curve_history_replay_picks(Vector<EdSurfPick> &picks)
{
  picks.clear();
  if (g_replay_step == nullptr) {
    return false;
  }
  for (CurveHistInput &in_ref : listbase_typed<CurveHistInput>(g_replay_step->inputs)) {
    CurveHistInput *in = &in_ref;
    EdSurfPick pick{nullptr, nullptr};
    if (hist_resolve_input(in, pick)) {
      picks.append(pick);
    }
  }
  return !picks.is_empty();
}

bool ed_curve_history_replay_pair(Object **ob_a, Nurb **nu_a, Object **ob_b, Nurb **nu_b)
{
  Vector<EdSurfPick> picks;
  if (!ed_curve_history_replay_picks(picks) || picks.size() < 2) {
    return false;
  }
  *ob_a = picks[0].ob;
  *nu_a = picks[0].nu;
  *ob_b = picks[1].ob;
  *nu_b = picks[1].nu;
  return true;
}

float ed_curve_history_eval_expr(const char *expr,
                                 float fallback,
                                 float frame,
                                 float radius,
                                 float depth,
                                 float angle,
                                 float count)
{
  if (expr == nullptr || expr[0] == '\0') {
    return fallback;
  }
  const char *names[] = {"frame", "radius", "depth", "angle", "count"};
  ExprPyLike_Parsed *parsed = BLI_expr_pylike_parse(expr, names, 5);
  float out = fallback;
  if (parsed != nullptr && BLI_expr_pylike_is_valid(parsed)) {
    const double vars[5] = {
        double(frame), double(radius), double(depth), double(angle), double(count)};
    double result = 0.0;
    if (BLI_expr_pylike_eval(parsed, vars, 5, &result) == EXPR_PYLIKE_SUCCESS &&
        std::isfinite(result))
    {
      out = float(result);
    }
  }
  BLI_expr_pylike_free(parsed);
  return out;
}

struct HistStored {
  float radius;
  float depth;
  float angle;
  float count;
};

static HistStored hist_stored(const CurveHistStep *step)
{
  HistStored n;
  n.radius = (step->flag & CU_HIST_DIM_RADIUS) ? step->dim_radius : step->param_radius;
  n.depth = (step->flag & CU_HIST_DIM_DEPTH) ? step->dim_depth : step->param_depth;
  n.angle = (step->flag & CU_HIST_DIM_ANGLE) ? step->dim_angle : step->param_angle;
  n.count = float((step->flag & CU_HIST_DIM_COUNT) ? step->dim_count : step->param_count);
  return n;
}

static float hist_eval_named(const char *expr, float stored, float frame, const HistStored &nums)
{
  return ed_curve_history_eval_expr(
      expr, stored, frame, nums.radius, nums.depth, nums.angle, nums.count);
}

static CurveSharedEdge *hist_find_edge(Main *bmain, int edge_id)
{
  if (bmain == nullptr || edge_id == 0) {
    return nullptr;
  }
  for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve *cu = &cu_ref;
    for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>(cu->shared_edges)) {
      CurveSharedEdge *edge = &edge_ref;
      if (edge->edge_id == edge_id && (edge->flag & CU_SHARED_EDGE_HAS_RADIUS)) {
        return edge;
      }
    }
  }
  for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve *cu = &cu_ref;
    for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>(cu->shared_edges)) {
      CurveSharedEdge *edge = &edge_ref;
      if (edge->edge_id == edge_id) {
        return edge;
      }
    }
  }
  return nullptr;
}

float ed_curve_history_radius(Main *bmain, const CurveHistStep *step, float frame)
{
  if (step == nullptr) {
    return 0.0f;
  }
  const HistStored nums = hist_stored(step);
  if (step->expr_radius[0] != '\0') {
    return hist_eval_named(step->expr_radius, nums.radius, frame, nums);
  }
  if (step->flag & CU_HIST_DIM_RADIUS) {
    return step->dim_radius;
  }
  CurveSharedEdge *edge = hist_find_edge(bmain, step->edge_id);
  if (edge != nullptr && (edge->flag & CU_SHARED_EDGE_HAS_RADIUS)) {
    return edge->radius;
  }
  return step->param_radius;
}

float ed_curve_history_depth(const CurveHistStep *step, float frame)
{
  if (step == nullptr) {
    return 0.0f;
  }
  const HistStored nums = hist_stored(step);
  if (step->expr_depth[0] != '\0') {
    return hist_eval_named(step->expr_depth, nums.depth, frame, nums);
  }
  return nums.depth;
}

float ed_curve_history_angle(const CurveHistStep *step, float frame)
{
  if (step == nullptr) {
    return 0.0f;
  }
  const HistStored nums = hist_stored(step);
  if (step->expr_angle[0] != '\0') {
    return hist_eval_named(step->expr_angle, nums.angle, frame, nums);
  }
  return nums.angle;
}

int ed_curve_history_count(const CurveHistStep *step, float frame)
{
  if (step == nullptr) {
    return 0;
  }
  const HistStored nums = hist_stored(step);
  if (step->expr_count[0] != '\0') {
    return int(std::lround(hist_eval_named(step->expr_count, nums.count, frame, nums)));
  }
  if (step->flag & CU_HIST_DIM_COUNT) {
    return step->dim_count;
  }
  return step->param_count;
}

static Object *hist_install_surface(
    bContext *C, Object *dst, Object *src_ob, Nurb *surf, bool world)
{
  Curve *cu = id_cast<Curve *>(dst->data);
  if (world) {
    /* Object-mode replay builds the generated surface in world space. Keep the owner's current
     * transform and express the rebuilt surface in that object's data space, so a replay does
     * not reset or double-apply a transform changed after the feature was made. */
    float dst_inv[4][4];
    const bool has_local_space = surf->bp != nullptr &&
                                 invert_m4_m4(dst_inv, dst->object_to_world().ptr());
    if (has_local_space) {
      const int npts = surf->pntsu * max_ii(surf->pntsv, 1);
      for (int i = 0; i < npts; i++) {
        mul_m4_v3(dst_inv, surf->bp[i].vec);
      }
    }
    else {
      zero_v3(dst->loc);
      zero_v3(dst->rot);
      dst->scale[0] = dst->scale[1] = dst->scale[2] = 1.0f;
    }
  }
  else if (src_ob != nullptr && surf->bp != nullptr) {
    float src_mat[4][4], dst_mat[4][4], dst_inv[4][4];
    BKE_object_to_mat4(src_ob, src_mat);
    BKE_object_to_mat4(dst, dst_mat);
    if (!invert_m4_m4(dst_inv, dst_mat)) {
      unit_m4(dst_inv);
    }
    const int npts = surf->pntsu * max_ii(surf->pntsv, 1);
    for (int i = 0; i < npts; i++) {
      float co[3];
      copy_v3_v3(co, surf->bp[i].vec);
      mul_m4_v3(src_mat, co);
      mul_m4_v3(dst_inv, co);
      copy_v3_v3(surf->bp[i].vec, co);
    }
  }
  surf->resolu = std::max<short>(surf->resolu, 1);
  surf->resolv = (surf->pntsv > 1) ? std::max<short>(surf->resolv, 1) : 1;
  if (cu->editnurb != nullptr) {
    Nurb *edit_nu = BKE_nurb_duplicate(surf);
    BKE_nurbList_free(&cu->editnurb->nurbs);
    BKE_curve_editNurb_keyIndex_free(&cu->editnurb->keyindex);
    if (edit_nu != nullptr) {
      BLI_addtail(&cu->editnurb->nurbs, edit_nu);
    }
  }
  BKE_nurbList_free(&cu->nurb);
  /* The faces go with the shell and the new surface gets a face again, so let it start with the
   * role the surface had. */
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == 0 && face.role != CU_SURF_ROLE_UNSET) {
      cu->surf_role = face.role;
      break;
    }
  }
  /* The old shell described the surfaces just freed. Leaving it would keep
   * faces whose carriers no longer exist, and a later replay would delete them
   * as if they were part of this extrude. */
  BKE_curve_sheet_clear(cu);
  ed_sheet_delta_reset(cu);
  BLI_addtail(&cu->nurb, surf);
  cu->resolu = SKIN_RES;
  cu->resolv = SKIN_RES;
  cu->flag |= CU_3D;
  DEG_id_tag_update(&dst->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, dst);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return dst;
}

static Object *finish_generated(bContext *C, Object *src_ob, Nurb *surf, const char *name)
{
  if (ed_curve_history_replaying()) {
    CurveHistStep *step = ed_curve_history_replay_step();
    if (step != nullptr && step->out_surf != nullptr && step->out_surf->type == OB_SURF &&
        step->out_surf->data != nullptr && !ID_IS_LINKED(step->out_surf) &&
        !ID_IS_LINKED(step->out_surf->data))
    {
      Object *dst = hist_install_surface(
          C, step->out_surf, src_ob, surf, ed_surface_object_mode(C));
      /* The step remembers the role of what it makes: a replay gives it back. */
      if (step->out_role != CU_SURF_ROLE_UNSET) {
        id_cast<Curve *>(dst->data)->surf_role = step->out_role;
      }
      ed_sheet_note_new_object(C, dst);
      ed_curve_history_note_output(dst);
      return dst;
    }
  }
  if (ed_surface_object_mode(C)) {
    Object *active = CTX_data_active_object(C);
    if (ed_sheet_is_body(active) && !ID_IS_LINKED(active) && active->data != nullptr &&
        !ID_IS_LINKED(active->data))
    {
      if (ed_sheet_adopt_world(C, active, surf)) {
        ed_curve_history_note_output(active);
        return active;
      }
    }
  }
  Object *ob = nullptr;
  if (ed_surface_object_mode(C)) {
    ob = ed_nurb_new_surface_object_world(C, surf, name);
  }
  else {
    ob = ed_nurb_new_surface_object(C, src_ob, surf, name);
  }
  ed_sheet_note_new_object(C, ob);
  ed_curve_history_note_output(ob);
  return ob;
}

Object *ed_curve_history_finish_surface(bContext *C, Object *src_ob, Nurb *surf, const char *name)
{
  return finish_generated(C, src_ob, surf, name);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Sweep frames and rail tools
 * \{ */

static wmOperatorStatus loft_exec(bContext *C, wmOperator *op)
{
  const bool object_mode = ed_surface_object_mode(C);
  const bool replaying = ed_curve_history_replaying();
  Vector<EdSurfPick> curves, surfs;
  if (replaying) {
    Vector<EdSurfPick> inputs;
    if (!ed_curve_history_replay_picks(inputs)) {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its loft inputs");
      return OPERATOR_CANCELLED;
    }
    for (const EdSurfPick &pick : inputs) {
      if (pick_is_curve(pick.nu)) {
        curves.append(pick);
      }
    }
    const CurveHistStep *step = ed_curve_history_replay_step();
    if (step != nullptr) {
      const int keep = ed_curve_history_count(step, CTX_data_scene(C)->r.cfra);
      if (keep >= 2 && keep < int(curves.size())) {
        curves.resize(keep);
      }
    }
  }
  else {
    ed_surface_collect(C, curves, surfs);
  }
  (void)surfs;
  if (curves.size() < 2) {
    BKE_report(op->reports,
               RPT_ERROR,
               object_mode ? "Select at least two curves, in selected_objects order" :
                             "Select at least two curves, in spline list order");
    return OPERATOR_CANCELLED;
  }
  int guide_count = 0;
  int clamp = 0;
  int clamp_end = 0;
  float tangent_scale = 1.0f;
  if (replaying) {
    const CurveHistStep *step = ed_curve_history_replay_step();
    if (step != nullptr) {
      guide_count = std::max(step->param_operation, 0);
      clamp = step->param_profile;
      clamp_end = (step->param_clamp_end > 0) ? step->param_clamp_end - 1 : clamp;
      if (step->param_angle > 0.0f) {
        tangent_scale = step->param_angle;
      }
    }
  }
  else {
    guide_count = RNA_int_get(op->ptr, "guide_count");
    clamp = RNA_enum_get(op->ptr, "clamp");
    clamp_end = RNA_enum_get(op->ptr, "clamp_end");
    clamp_end = (clamp_end < 0) ? clamp : clamp_end;
    tangent_scale = RNA_float_get(op->ptr, "tangent_scale");
  }
  guide_count = clamp_i(guide_count, 0, std::max(0, int(curves.size()) - 2));
  if (!replaying && ed_surface_keep_original(op)) {
    EdCurveHistParams params = {};
    params.count = int(curves.size());
    params.keep_original = 1;
    params.dim_flag = CU_HIST_DIM_COUNT;
    params.operation = guide_count;
    params.profile = clamp;
    params.clamp_end = clamp_end;
    params.angle = tangent_scale;
    if (ed_curve_history_append(C, CU_HIST_LOFT, curves, params)) {
      const wmOperatorStatus st = ed_curve_history_replay(C, op);
      if (st == OPERATOR_FINISHED) {
        return st;
      }
      ed_curve_history_pop_appended();
    }
  }
  NurbOwner owned;
  Vector<Nurb *> nurbs;
  Vector<Nurb *> guides;
  const int profile_count = int(curves.size()) - guide_count;
  for (int i = 0; i < int(curves.size()); i++) {
    Nurb *dup = owned.add(ed_surface_working_curve(curves[i], object_mode));
    if (dup == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Could not convert a selected curve to NURBS");
      return OPERATOR_CANCELLED;
    }
    if (i < profile_count) {
      nurbs.append(dup);
    }
    else {
      guides.append(dup);
    }
  }
  const char *err = "Loft failed";
  Nurb *surf = build_loft(nurbs, guides, clamp, clamp_end, tangent_scale, &err);
  if (surf == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  finish_generated(C, curves[0].ob, surf, "Loft");
  if (!replaying) {
    drop_used_picks(C, op, curves);
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_loft(wmOperatorType *ot)
{
  ot->name = "Loft";
  ot->idname = "SURFACE_OT_loft";
  ot->description =
      "Skin selected curves into a new NURBS surface. "
      "Edit mode uses spline list order. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects). "
      "Guide Count takes that many curves off the end. "
      "A guide must meet the first and last profiles. "
      "Clamp scales the end tangent, and curvature fairing when set to G2";
  ot->exec = loft_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
  RNA_def_int(ot->srna,
              "guide_count",
              0,
              0,
              16,
              "Guides",
              "Curves at the end of the selection used as guides",
              0,
              8);
  static const EnumPropertyItem loft_clamp_items[] = {
      {0, "NONE", 0, "None", "Leave the loft ends as skinned"},
      {1, "TANGENT", 0, "Tangent", "Scale the cross-boundary tangent"},
      {2, "CURVATURE", 0, "Curvature", "Tangent plus a fair second row"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "clamp", loft_clamp_items, 0, "Clamp", "End derivative condition");
  {
    static const EnumPropertyItem end_items[] = {
        {-1, "SAME", 0, "Same", "As at the first profile"},
        {0, "NONE", 0, "None", "Leave the end as skinned"},
        {1, "TANGENT", 0, "Tangent", "Scale the cross-boundary tangent"},
        {2, "CURVATURE", 0, "Curvature", "Tangent plus a fair second row"},
        {0, nullptr, 0, nullptr, nullptr},
    };
    RNA_def_enum(ot->srna,
                 "clamp_end",
                 end_items,
                 -1,
                 "Clamp End",
                 "End derivative condition at the last profile");
  }
  RNA_def_float(ot->srna,
                "tangent_scale",
                1.0f,
                0.05f,
                4.0f,
                "Tangent Scale",
                "Scales the end tangent step",
                0.1f,
                2.0f);
}

static wmOperatorStatus sweep_rail_exec(bContext *C, wmOperator *op)
{
  const bool object_mode = ed_surface_object_mode(C);
  const bool replaying = ed_curve_history_replaying();
  Vector<EdSurfPick> curves, surfs;
  if (replaying) {
    Vector<EdSurfPick> inputs;
    if (!ed_curve_history_replay_picks(inputs)) {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its sweep inputs");
      return OPERATOR_CANCELLED;
    }
    for (const EdSurfPick &pick : inputs) {
      if (pick_is_surface(pick.nu)) {
        surfs.append(pick);
      }
      else if (pick_is_curve(pick.nu)) {
        curves.append(pick);
      }
    }
  }
  else {
    ed_surface_collect(C, curves, surfs);
  }
  NurbOwner owned;
  SketchWorkingCache sketch_cache;
  auto working_curve = [&](const EdSurfPick &pick) {
    if (pick.ob != nullptr && pick.ob->type == OB_CURVES_LEGACY && pick.ob->data != nullptr &&
        BKE_sketch_id_has(static_cast<const ID *>(pick.ob->data)))
    {
      if (sketch_cache.ensure(pick.ob)) {
        if (Nurb *cached = sketch_cache.curve(pick, object_mode)) {
          return cached;
        }
      }
    }
    return ed_surface_working_curve(pick, object_mode);
  };
  Nurb *rail = nullptr;
  Nurb *section = nullptr;
  Vector<EdSurfPick> used;
  if (curves.size() >= 2) {
    rail = owned.add(working_curve(curves[0]));
    section = owned.add(working_curve(curves[1]));
    used.append(curves[0]);
    used.append(curves[1]);
  }
  else if (curves.size() == 1 && !surfs.is_empty()) {
    Nurb *boundary = boundary_curve_from_surface(surfs[0].nu);
    if (boundary != nullptr && object_mode) {
      ed_surface_nurb_to_world(boundary, surfs[0].ob);
    }
    rail = owned.add(boundary);
    section = owned.add(working_curve(curves[0]));
    used.append(surfs[0]);
    used.append(curves[0]);
  }
  if (rail == nullptr || section == nullptr) {
    BKE_report(
        op->reports, RPT_ERROR, "Select a rail and a section, or one surface and a section curve");
    return OPERATOR_CANCELLED;
  }
  int clamp = 0;
  int clamp_end = 0;
  float tangent_scale = 1.0f;
  bool use_guides = false;
  if (replaying) {
    const CurveHistStep *step = ed_curve_history_replay_step();
    if (step != nullptr) {
      clamp = step->param_profile;
      clamp_end = (step->param_clamp_end > 0) ? step->param_clamp_end - 1 : clamp;
      use_guides = step->param_operation > 0;
      if (step->param_angle > 0.0f) {
        tangent_scale = step->param_angle;
      }
    }
  }
  else {
    clamp = RNA_enum_get(op->ptr, "clamp");
    clamp_end = RNA_enum_get(op->ptr, "clamp_end");
    clamp_end = (clamp_end < 0) ? clamp : clamp_end;
    use_guides = RNA_boolean_get(op->ptr, "use_guides");
    tangent_scale = RNA_float_get(op->ptr, "tangent_scale");
  }
  Vector<Nurb *> guides;
  if (use_guides && curves.size() > 2) {
    for (int i = 2; i < int(curves.size()); i++) {
      Nurb *guide = owned.add(working_curve(curves[i]));
      if (guide == nullptr) {
        BKE_report(op->reports, RPT_ERROR, "Could not convert a guide curve");
        return OPERATOR_CANCELLED;
      }
      guides.append(guide);
      used.append(curves[i]);
    }
  }
  if (!replaying && ed_surface_keep_original(op)) {
    EdCurveHistParams params = {};
    params.count = int(used.size());
    params.keep_original = 1;
    params.dim_flag = CU_HIST_DIM_COUNT;
    params.profile = clamp;
    params.clamp_end = clamp_end;
    params.operation = use_guides ? 1 : 0;
    params.angle = tangent_scale;
    if (ed_curve_history_append(C, CU_HIST_SWEEP, used, params)) {
      const wmOperatorStatus st = ed_curve_history_replay(C, op);
      if (st == OPERATOR_FINISHED) {
        return st;
      }
      ed_curve_history_pop_appended();
    }
  }
  const char *err = "Sweep failed";
  Nurb *surf = build_sweep(rail, section, true, &err);
  if (surf == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  ed_surf_apply_end_clamps(surf, clamp, clamp_end, tangent_scale);
  if (!ed_surf_apply_guides(surf, guides, 0.0f, &err)) {
    BKE_nurb_free(surf);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  finish_generated(C, used[0].ob, surf, "Sweep");
  if (!replaying) {
    drop_used_picks(C, op, used);
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sweep_rail(wmOperatorType *ot)
{
  ot->name = "Sweep Along Rail";
  ot->idname = "SURFACE_OT_sweep_rail";
  ot->description =
      "Sweep the second curve along the first using a rotation-minimizing frame. "
      "Edit mode uses spline list order. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects): "
      "the first curve is the rail and the second is the section. "
      "A selected surface contributes its trim, or its outer boundary, as the rail. "
      "Extra curves are guides when Use Guides is on, and must meet both rail ends. "
      "Clamp scales the tangent at the rail ends";
  ot->exec = sweep_rail_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
  RNA_def_boolean(ot->srna,
                  "use_guides",
                  false,
                  "Use Guides",
                  "Curves after the rail and section pull the sweep");
  static const EnumPropertyItem sweep_clamp_items[] = {
      {0, "NONE", 0, "None", "Leave the swept ends"},
      {1, "TANGENT", 0, "Tangent", "Scale the end tangent"},
      {2, "CURVATURE", 0, "Curvature", "Tangent plus a fair second row"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "clamp", sweep_clamp_items, 0, "Clamp", "End derivative condition");
  {
    static const EnumPropertyItem end_items[] = {
        {-1, "SAME", 0, "Same", "As at the first profile"},
        {0, "NONE", 0, "None", "Leave the end as skinned"},
        {1, "TANGENT", 0, "Tangent", "Scale the cross-boundary tangent"},
        {2, "CURVATURE", 0, "Curvature", "Tangent plus a fair second row"},
        {0, nullptr, 0, nullptr, nullptr},
    };
    RNA_def_enum(ot->srna,
                 "clamp_end",
                 end_items,
                 -1,
                 "Clamp End",
                 "End derivative condition at the last profile");
  }
  RNA_def_float(ot->srna,
                "tangent_scale",
                1.0f,
                0.05f,
                4.0f,
                "Tangent Scale",
                "Scales the end tangent step",
                0.1f,
                2.0f);
}

static int hist_next_id(Main *bmain)
{
  int max_id = 0;
  for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve *cu = &cu_ref;
    for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(cu->hist_steps)) {
      CurveHistStep *step = &step_ref;
      if (step->step_id > max_id) {
        max_id = step->step_id;
      }
    }
  }
  return (max_id >= 0x7fffffff) ? 1 : max_id + 1;
}

static constexpr StringRefNull history_base_property = ".sheet_history_base_v1";

#include "editcurve_history_ids.inc"

void ed_curve_history_base_capture(bContext *C, Object *object, const Curve *before)
{
  if (!object || !object->data || object->type != OB_SURF || ed_curve_history_replaying()) {
    return;
  }
  Main *bmain = CTX_data_main(C);
  for (const Curve &owner : bmain->curves) {
    for (const CurveHistStep &step : owner.hist_steps) {
      if (step.out_surf == object) {
        return;
      }
    }
  }
  Curve &curve = *id_cast<Curve *>(object->data);
  const Curve &source = before != nullptr ? *before : curve;
  if (BLI_listbase_is_empty(&source.nurb)) {
    return;
  }
  auto references = bke::idprop::create_group(history_base_ids_property);
  const std::string data = bke::curve_io::serialize(source, [&](ID &id) {
    if (&id != &object->id) {
      history_base_id_add(*references, id);
    }
  });
  if (!data.empty()) {
    IDProperty *properties = IDP_ID_system_properties_ensure(&curve.id);
    IDP_ReplaceInGroup(properties, bke::idprop::create(history_base_property, data).release());
    IDP_ReplaceInGroup(properties, references.release());
    /* Keep self links valid when the object is subsequently renamed or duplicated. */
    IDP_ReplaceInGroup(
        properties,
        bke::idprop::create(".sheet_history_base_owner", object->id.name + 2).release());
  }
}

Curve *ed_curve_history_base_read(Main *bmain, const Object *object)
{
  const Curve *curve = object && object->data ? id_cast<const Curve *>(object->data) : nullptr;
  const IDProperty *properties = curve ? curve->id.system_properties : nullptr;
  const IDProperty *data = properties ? IDP_GetPropertyTypeFromGroup(
                                            properties, history_base_property, IDP_STRING) :
                                        nullptr;
  if (!data) {
    return nullptr;
  }
  const IDProperty *owner = IDP_GetPropertyTypeFromGroup(
      properties, ".sheet_history_base_owner", IDP_STRING);
  const IDProperty *references = IDP_GetPropertyTypeFromGroup(
      properties, history_base_ids_property, IDP_GROUP);
  bool missing_reference = false;
  auto resolve = [&](const bke::bake::BakeDataBlockID &key) -> ID * {
    if (key.type == ID_OB && owner && key.id_name == IDP_string_get(owner) && key.lib_name.empty())
    {
      return const_cast<ID *>(&object->id);
    }
    if (references) {
      ID *id = history_base_id_resolve(*references, key);
      missing_reference |= id == nullptr;
      return id;
    }
    ListBase *list = which_libbase(bmain, key.type);
    if (list) {
      for (ID &id : listbase_typed<ID>(*list)) {
        if (bke::bake::BakeDataBlockID(id) == key) {
          return &id;
        }
      }
    }
    return nullptr;
  };
  Curve *base = bke::curve_io::deserialize(IDP_string_get(data), resolve);
  if (base && missing_reference) {
    BKE_id_free(nullptr, base);
    return nullptr;
  }
  return base;
}

static void hist_clear_rollback(Main *bmain)
{
  for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve *cu = &cu_ref;
    for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(cu->hist_steps)) {
      CurveHistStep *step = &step_ref;
      step->flag &= ~CU_HIST_ROLLBACK_STOP;
    }
  }
}

bool ed_curve_history_append(bContext *C,
                             int type,
                             const Vector<EdSurfPick> &inputs,
                             const EdCurveHistParams &params)
{
  if (ed_curve_history_replaying() || inputs.is_empty()) {
    return false;
  }
  Object *owner_ob = inputs[0].ob;
  if (owner_ob == nullptr || owner_ob->data == nullptr ||
      !ELEM(owner_ob->type, OB_SURF, OB_CURVES_LEGACY))
  {
    return false;
  }
  if (ID_IS_LINKED(owner_ob) || ID_IS_LINKED(owner_ob->data)) {
    return false;
  }
  for (const EdSurfPick &pick : inputs) {
    if (pick.ob == nullptr || (pick.nu == nullptr && !ELEM(pick.ob->type, OB_EMPTY, OB_MESH)) ||
        (pick.ob->data == nullptr && pick.ob->type != OB_EMPTY))
    {
      return false;
    }
    if (ID_IS_LINKED(pick.ob) || (pick.ob->data && ID_IS_LINKED(pick.ob->data))) {
      return false;
    }
    if (pick.nu && ed_curve_nurb_index(pick.ob, pick.nu, nullptr) < 0) {
      return false;
    }
  }
  Main *bmain = CTX_data_main(C);
  Curve *cu = id_cast<Curve *>(owner_ob->data);
  CurveHistStep *step = MEM_callocN<CurveHistStep>("CurveHistStep");
  step->type = type;
  step->step_id = hist_next_id(bmain);
  step->flag = params.dim_flag;
  step->edge_id = params.edge_id;
  step->param_count = params.count;
  step->param_radius = params.radius;
  step->param_depth = params.depth;
  step->param_angle = params.angle;
  step->param_profile = params.profile;
  step->param_clamp_end = (params.clamp_end >= 0) ? params.clamp_end + 1 : 0;
  step->param_operation = params.operation;
  step->param_reverse = params.reverse;
  step->param_keep_original = params.keep_original;
  copy_v3_v3(step->extrude_dir, params.dir);
  copy_v3_v3(step->revolve_axis, params.axis);
  copy_v3_v3(step->revolve_center, params.center);
  step->patch_tension = params.tension;
  step->patch_tol_g0 = params.tol_g0;
  step->patch_tol_g1 = params.tol_g1;
  step->patch_uv_flow = params.uv_flow;
  step->patch_degree = params.degree;
  step->patch_points_u = short(params.points_u);
  step->patch_points_v = short(params.points_v);
  step->patch_energy = params.energy;
  step->patch_quad_corners = params.quad_corners;
  step->patch_planar = params.planar;
  step->dim_radius = params.radius;
  step->dim_depth = params.depth;
  step->dim_angle = params.angle;
  step->dim_count = params.count;
  step->dim_flag = params.dim_flag;
  step->out_nu_index = 0;
  BLI_strncpy(step->name_radius, "Radius", sizeof(step->name_radius));
  BLI_strncpy(step->name_depth, "Depth", sizeof(step->name_depth));
  BLI_strncpy(step->name_angle, "Angle", sizeof(step->name_angle));
  BLI_strncpy(step->name_count, "Count", sizeof(step->name_count));
  int input_index = 0;
  for (const EdSurfPick &pick : inputs) {
    bool from_edit = false;
    CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
    in->ob = pick.ob;
    in->nu_index = pick.nu ? ed_curve_nurb_index(pick.ob, pick.nu, &from_edit) : 0;
    in->role = pick.ob->type == OB_EMPTY ? CU_HIST_INPUT_POINT :
               pick.ob->type == OB_MESH  ? CU_HIST_INPUT_MESH :
                                           0;
    in->from_edit = from_edit ? 1 : 0;
    if (params.continuity != nullptr && input_index < 16) {
      in->continuity = char(clamp_i(params.continuity[input_index], 0, 2));
    }
    /* A sketch chain: also by the uids of its curves, which stay when the chains renumber. */
    if (pick.nu && pick.nu->charidx > 0 &&
        BKE_sketch_id_has(static_cast<const ID *>(pick.ob->data)))
    {
      if (Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(pick.ob->data), nullptr)) {
        BKE_sketch_chain_uids(sk, pick.nu->charidx - 1, in->sketch_uids, 4);
        BKE_sketch_free(sk);
      }
    }
    input_index++;
    BLI_addtail(&step->inputs, in);
  }
  hist_clear_rollback(bmain);
  BLI_addtail(&cu->hist_steps, step);
  g_appended = step;
  g_appended_cu = cu;
  return true;
}

static Object *hist_construct_surface(bContext *C,
                                      wmOperator *op,
                                      const CurveHistStep &step,
                                      const char *name)
{
  Vector<SurfaceSource> sources;
  for (const CurveHistInput &input : step.inputs) {
    Object *ob = input.ob;
    if (!ob || (!ob->data && ob->type != OB_EMPTY)) {
      BKE_report(op->reports, RPT_ERROR, "A surface construction input is gone");
      return nullptr;
    }
    SurfaceSource source;
    BKE_object_to_mat4(ob, source.to_world.ptr());
    source.continuity = input.continuity;
    if (input.role == CU_HIST_INPUT_POINT) {
      source.point = true;
    }
    else if (input.role == CU_HIST_INPUT_MESH) {
      source.mesh = id_cast<const Mesh *>(ob->data);
    }
    else {
      source.curve = id_cast<const Curve *>(ob->data);
      source.spline = sheet_surface_input_spline(*source.curve, input);
    }
    sources.append(source);
  }
  CurveHistStep p = step;
  const float frame = CTX_data_scene(C)->r.cfra;
  p.param_radius = ed_curve_history_radius(CTX_data_main(C), &step, frame);
  p.param_depth = ed_curve_history_depth(&step, frame);
  p.param_angle = ed_curve_history_angle(&step, frame);
  p.param_count = ed_curve_history_count(&step, frame);
  Curve *made = nullptr;
  std::string why;
  if (!sheet_node_surface(float4x4::identity(), sources, p, &made, why)) {
    BKE_report(op->reports, RPT_ERROR, why.c_str());
    return nullptr;
  }
  Object *out = step.out_surf;
  if (out == nullptr) {
    out = ed_nurb_new_surface_object_world(C, BKE_nurb_duplicate(made->nurb.first()), name);
  }
  if (out == nullptr || out->type != OB_SURF || out->data == nullptr) {
    BKE_id_free(nullptr, made);
    return nullptr;
  }
  zero_v3(out->loc);
  zero_v3(out->rot);
  copy_v3_fl(out->scale, 1.0f);
  Curve *cu = id_cast<Curve *>(out->data);
  BKE_curve_sheet_swap(cu, made);
  if (made->id.properties) {
    IDP_MergeGroup(IDP_EnsureProperties(&cu->id), made->id.properties, true);
  }
  cu->surf_role = made->surf_role;
  ed_sheet_delta_reset(cu);
  BKE_id_free(nullptr, made);
  bke::sheet::remap_objects(*cu, [&](Object *other) { return other ? other : out; });
  DEG_id_tag_update(&out->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  ed_curve_history_note_output(out);
  return out;
}

Object *ed_surface_construct(bContext *C,
                             wmOperator *op,
                             const int type,
                             const Vector<EdSurfPick> &inputs,
                             const EdCurveHistParams &params,
                             const char *name)
{
  if (!ed_curve_history_append(C, type, inputs, params)) {
    BKE_report(op->reports, RPT_ERROR, "Could not record the surface construction inputs");
    return nullptr;
  }
  Object *out = hist_construct_surface(C, op, *g_appended, name);
  if (!out) {
    ed_curve_history_pop_appended();
    return nullptr;
  }
  g_appended->out_surf = out;
  g_appended->out_role = id_cast<Curve *>(out->data)->surf_role;
  ed_curve_history_clear_appended();
  return out;
}

bool ed_curve_history_append_sheet_patch(bContext *C,
                                         Object *sheet,
                                         Span<int> hole_edges,
                                         Span<int> levels,
                                         Span<int> made_faces,
                                         const EdCurveHistParams &params)
{
  if (ed_curve_history_replaying() || sheet == nullptr || sheet->data == nullptr ||
      ID_IS_LINKED(sheet) || ID_IS_LINKED(sheet->data) || hole_edges.is_empty())
  {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  Curve *cu = id_cast<Curve *>(sheet->data);
  CurveHistStep *step = MEM_callocN<CurveHistStep>("CurveHistStep");
  step->type = CU_HIST_SHEET_PATCH;
  step->step_id = hist_next_id(bmain);
  step->out_surf = sheet;
  step->param_profile = params.profile;
  step->param_operation = params.operation;
  step->param_reverse = params.reverse;
  step->param_count = params.count;
  step->patch_degree = params.degree;
  step->patch_tol_g0 = params.tol_g0;
  BLI_strncpy(step->name_radius, "Radius", sizeof(step->name_radius));
  BLI_strncpy(step->name_depth, "Depth", sizeof(step->name_depth));
  BLI_strncpy(step->name_angle, "Angle", sizeof(step->name_angle));
  BLI_strncpy(step->name_count, "Count", sizeof(step->name_count));
  for (int i = 0; i < hole_edges.size(); i++) {
    CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
    in->ob = sheet;
    in->nu_index = hole_edges[i];
    in->continuity = char(i < levels.size() ? levels[i] : 1);
    in->role = ED_HIST_ROLE_SHEET_EDGE;
    BLI_addtail(&step->inputs, in);
  }
  for (const int face : made_faces) {
    CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
    in->ob = sheet;
    in->nu_index = face;
    in->role = ED_HIST_ROLE_SHEET_FACE;
    BLI_addtail(&step->inputs, in);
  }
  hist_clear_rollback(bmain);
  BLI_addtail(&cu->hist_steps, step);
  return true;
}

int ed_curve_history_step_id_now(bContext *C)
{
  if (const CurveHistStep *step = ed_curve_history_replay_step()) {
    return step->step_id;
  }
  return hist_next_id(CTX_data_main(C));
}

static CurveHistStep *hist_sheet_step_new(bContext *C, Object *sheet, const int type)
{
  CurveHistStep *step = MEM_callocN<CurveHistStep>("CurveHistStep");
  step->type = type;
  step->step_id = hist_next_id(CTX_data_main(C));
  step->out_surf = sheet;
  BLI_strncpy(step->name_radius, "Radius", sizeof(step->name_radius));
  BLI_strncpy(step->name_depth, "Depth", sizeof(step->name_depth));
  BLI_strncpy(step->name_angle, "Angle", sizeof(step->name_angle));
  BLI_strncpy(step->name_count, "Count", sizeof(step->name_count));
  return step;
}

static bool hist_sheet_ok(Object *sheet)
{
  return !ed_curve_history_replaying() && sheet != nullptr && sheet->data != nullptr &&
         sheet->type == OB_SURF && !ID_IS_LINKED(sheet) && !ID_IS_LINKED(sheet->data);
}

bool ed_curve_history_append_sheet_boolean(bContext *C,
                                           Object *sheet,
                                           const Span<Object *> tools,
                                           const int op_type,
                                           const float tolerance,
                                           Object *inside,
                                           const bool keep)
{
  if (!hist_sheet_ok(sheet) || tools.is_empty()) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_BOOLEAN);
  step->param_operation = op_type;
  step->param_keep_original = keep ? 1 : 0;
  step->sheet_tol = tolerance;
  for (Object *tool : tools) {
    CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
    in->ob = tool;
    BLI_addtail(&step->inputs, in);
  }
  if (inside != nullptr) {
    CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
    in->ob = inside;
    in->role = ED_HIST_ROLE_SHEET_INSIDE;
    BLI_addtail(&step->inputs, in);
  }
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_fillet(bContext *C,
                                          Object *sheet,
                                          const Span<CurveHistRef> refs,
                                          const float radius,
                                          const bool chamfer,
                                          const bool tangent_chain,
                                          const bool numeric)
{
  if (!hist_sheet_ok(sheet) || refs.is_empty()) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_FILLET);
  step->param_radius = radius;
  step->dim_radius = radius;
  step->flag |= CU_HIST_DIM_RADIUS;
  step->dim_flag |= CU_HIST_DIM_RADIUS;
  step->param_profile = chamfer ? 1 : 0;
  step->param_operation = tangent_chain ? 1 : 0;
  step->param_count = numeric ? 1 : 0;
  for (const CurveHistRef &src : refs) {
    CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
    *ref = src;
    ref->next = ref->prev = nullptr;
    BLI_addtail(&step->refs, ref);
  }
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_faces(bContext *C,
                                         Object *sheet,
                                         const int type,
                                         const Span<CurveHistRef> refs,
                                         const float distance,
                                         const float angle,
                                         const int operation)
{
  if (!hist_sheet_ok(sheet)) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, type);
  step->param_radius = distance;
  step->dim_radius = distance;
  step->param_depth = distance;
  step->dim_depth = distance;
  step->param_angle = angle;
  step->dim_angle = angle;
  step->param_operation = operation;
  step->param_count = operation;
  if (type == CU_HIST_SHEET_OFFSET_FACE || type == CU_HIST_SHEET_PULL ||
      type == CU_HIST_SHEET_EXTEND)
  {
    step->flag |= CU_HIST_DIM_RADIUS;
    step->dim_flag |= CU_HIST_DIM_RADIUS;
  }
  if (type == CU_HIST_SHEET_OFFSET_FACE) {
    /* The distance goes along the outward normal of the solid; older steps replay as they were. */
    step->flag |= CU_HIST_OFFSET_OUTWARD;
  }
  if (type == CU_HIST_SHEET_DRAFT) {
    step->flag |= CU_HIST_DIM_ANGLE;
    step->dim_flag |= CU_HIST_DIM_ANGLE;
  }
  if (type == CU_HIST_SHEET_THICKEN) {
    step->flag |= CU_HIST_DIM_DEPTH;
    step->dim_flag |= CU_HIST_DIM_DEPTH;
  }
  if (type == CU_HIST_SHEET_DELETE_FACE) {
    step->param_count = operation;
  }
  for (const CurveHistRef &src : refs) {
    CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
    *ref = src;
    ref->next = ref->prev = nullptr;
    BLI_addtail(&step->refs, ref);
  }
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_topology(bContext *C,
                                            Object *sheet,
                                            const int operation,
                                            const Span<CurveHistRef> refs,
                                            const float distance,
                                            const float fraction)
{
  if (!hist_sheet_ok(sheet) || refs.is_empty()) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_TOPOLOGY);
  step->param_operation = operation;
  step->param_radius = distance;
  step->dim_radius = distance;
  step->param_angle = fraction;
  BLI_strncpy(step->name_radius, "Distance", sizeof(step->name_radius));
  BLI_strncpy(step->name_angle, "Fraction", sizeof(step->name_angle));
  if (ELEM(operation, CU_SHEET_TOPOLOGY_INSET_REGION, CU_SHEET_TOPOLOGY_OFFSET_LOOP)) {
    step->flag |= CU_HIST_DIM_RADIUS;
    step->dim_flag |= CU_HIST_DIM_RADIUS;
  }
  for (const CurveHistRef &src : refs) {
    CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
    *ref = src;
    ref->next = ref->prev = nullptr;
    BLI_addtail(&step->refs, ref);
  }
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

/** The sketch regions a step was built from, as its own copies. */
static void hist_add_regions(CurveHistStep *step, const Span<CurveHistRegion> regions)
{
  for (const CurveHistRegion &src : regions) {
    CurveHistRegion *region = MEM_callocN<CurveHistRegion>("CurveHistRegion");
    *region = src;
    region->next = region->prev = nullptr;
    BLI_addtail(&step->regions, region);
  }
}

void ed_curve_history_mark_open_extrude(const Span<int> uids, const bool symmetric)
{
  if (g_appended == nullptr) {
    return;
  }
  g_appended->flag |= CU_HIST_OPEN_EXTRUDE;
  if (symmetric) {
    g_appended->flag |= CU_HIST_OPEN_SYMMETRIC;
  }
  for (int at = 0; at < uids.size(); at += 24) {
    CurveHistRegion region{};
    const int n = std::min(24, int(uids.size()) - at);
    region.keys_num = n;
    for (int i = 0; i < n; i++) {
      region.keys[i] = uids[at + i];
    }
    hist_add_regions(g_appended, Span<CurveHistRegion>(&region, 1));
  }
}

bool ed_curve_history_append_sheet_feature(bContext *C,
                                           Object *sheet,
                                           Object *sketch,
                                           Object *face_ob,
                                           const float dir[3],
                                           const float start,
                                           const int operation,
                                           const bool through_all,
                                           const bool symmetric,
                                           const float draft,
                                           const int face_id,
                                           const float face_from,
                                           const float face_to,
                                           const int region,
                                           const int section,
                                           const SheetReliefParams *pillow,
                                           const Span<CurveHistRegion> regions,
                                           const CurveHistRef *face_ref)
{
  if (!hist_sheet_ok(sheet) || sketch == nullptr || sketch->data == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_FEATURE);
  float unit[3];
  copy_v3_v3(unit, dir);
  float depth = normalize_v3(unit);
  if (depth < 1.0e-8f) {
    unit[0] = unit[1] = 0.0f;
    unit[2] = 1.0f;
    depth = 0.0f;
  }
  copy_v3_v3(step->extrude_dir, unit);
  step->param_depth = depth;
  step->dim_depth = depth;
  step->flag |= CU_HIST_DIM_DEPTH;
  step->dim_flag |= CU_HIST_DIM_DEPTH;
  step->param_radius = start;
  step->param_operation = operation;
  step->param_profile = through_all ? 1 : 0;
  step->param_reverse = symmetric ? 1 : 0;
  step->param_angle = draft;
  step->dim_angle = draft;
  if (draft != 0.0f) {
    step->flag |= CU_HIST_DIM_ANGLE;
    step->dim_flag |= CU_HIST_DIM_ANGLE;
  }
  step->edge_id = face_id;
  step->patch_tol_g0 = face_from;
  step->patch_tol_g1 = face_to;
  step->param_count = region;
  step->param_clamp_end = section;
  if (pillow != nullptr) {
    ed_curve_history_relief_write(step, *pillow);
  }
  CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
  in->ob = sketch;
  BLI_addtail(&step->inputs, in);
  if (face_ob != nullptr && face_ob != sketch && face_ob->data != nullptr) {
    CurveHistInput *face_in = MEM_callocN<CurveHistInput>("CurveHistInput");
    face_in->ob = face_ob;
    BLI_addtail(&step->inputs, face_in);
  }
  hist_add_regions(step, regions);
  /* The face it stands on by its tags: its id changes when the body is built again. */
  if (face_ref != nullptr) {
    CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
    *ref = *face_ref;
    ref->next = ref->prev = nullptr;
    BLI_addtail(&step->refs, ref);
  }
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_stones(bContext *C,
                                          Object *sheet,
                                          Object *path,
                                          const int count,
                                          const float diameter,
                                          const float gap,
                                          const float depth,
                                          const float density,
                                          const float direction[3],
                                          const float angle_start,
                                          const float angle_span)
{
  if (!hist_sheet_ok(sheet) || path == nullptr || path->data == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_STONES);
  step->param_count = count;
  step->param_radius = diameter;
  step->dim_radius = diameter;
  step->flag |= CU_HIST_DIM_RADIUS;
  step->dim_flag |= CU_HIST_DIM_RADIUS;
  step->param_angle = gap;
  step->param_depth = depth;
  step->dim_depth = depth;
  step->flag |= CU_HIST_DIM_DEPTH;
  step->dim_flag |= CU_HIST_DIM_DEPTH;
  step->patch_tension = density;
  if (direction != nullptr) {
    copy_v3_v3(step->extrude_dir, direction);
  }
  step->revolve_center[0] = angle_start;
  step->revolve_center[1] = angle_span;
  CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
  in->ob = path;
  BLI_addtail(&step->inputs, in);
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_ring(bContext *C,
                                        Object *sheet,
                                        const float inner_radius,
                                        const float thickness,
                                        const float width,
                                        const float shank,
                                        const float cavity)
{
  if (!hist_sheet_ok(sheet)) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_RING);
  step->param_radius = inner_radius;
  step->dim_radius = inner_radius;
  step->flag |= CU_HIST_DIM_RADIUS;
  step->dim_flag |= CU_HIST_DIM_RADIUS;
  step->param_depth = thickness;
  step->dim_depth = thickness;
  step->flag |= CU_HIST_DIM_DEPTH;
  step->dim_flag |= CU_HIST_DIM_DEPTH;
  step->param_angle = width;
  /* Shank width and hollow-wall thickness. Zero keeps a constant solid band. */
  step->patch_tension = shank;
  step->patch_tol_g0 = cavity;
  BLI_strncpy(step->name_radius, "Inner Radius", sizeof(step->name_radius));
  BLI_strncpy(step->name_depth, "Thickness", sizeof(step->name_depth));
  BLI_strncpy(step->name_angle, "Width", sizeof(step->name_angle));
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_jewel(bContext *C,
                                         Object *owner,
                                         const int type,
                                         const int count,
                                         const float radius,
                                         const float depth,
                                         const float angle,
                                         const int index,
                                         Object *input,
                                         const char *text)
{
  if (!hist_sheet_ok(owner)) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, owner, type);
  step->param_count = count;
  step->param_radius = radius;
  step->dim_radius = radius;
  step->param_depth = depth;
  step->param_angle = angle;
  step->param_profile = index;
  if (text != nullptr) {
    BLI_strncpy(step->name_count, text, sizeof(step->name_count));
  }
  if (input != nullptr) {
    CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
    in->ob = input;
    BLI_addtail(&step->inputs, in);
  }
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(owner->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_wrap(bContext *C, Object *sheet, const float radius)
{
  if (!hist_sheet_ok(sheet)) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_WRAP);
  step->param_radius = radius;
  step->dim_radius = radius;
  step->flag |= CU_HIST_DIM_RADIUS;
  step->dim_flag |= CU_HIST_DIM_RADIUS;
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_flow(bContext *C,
                                        Object *pattern,
                                        Object *target,
                                        const CurveHistRef *face,
                                        const float anchor[2],
                                        const float angle,
                                        const float scale,
                                        const float height,
                                        const int center,
                                        const float overlap)
{
  if (!hist_sheet_ok(pattern) || target == nullptr || face == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, pattern, CU_HIST_SHEET_FLOW);
  step->param_angle = angle;
  step->dim_angle = angle;
  step->flag |= CU_HIST_DIM_ANGLE;
  step->dim_flag |= CU_HIST_DIM_ANGLE;
  BLI_strncpy(step->name_angle, "Angle", sizeof(step->name_angle));
  step->param_depth = overlap;
  copy_v2_v2(step->sheet_anchor, anchor);
  step->sheet_scale = scale;
  step->sheet_height = height;
  step->sheet_center = center;
  CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
  in->ob = target;
  BLI_addtail(&step->inputs, in);
  CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
  *ref = *face;
  ref->next = ref->prev = nullptr;
  BLI_addtail(&step->refs, ref);
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(pattern->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_deform(bContext *C,
                                          Object *body,
                                          Object *reference,
                                          const int reference_nu_index,
                                          const CurveHistRef *reference_face,
                                          Object *target,
                                          const int target_nu_index,
                                          const CurveHistRef *target_face,
                                          const float scale[3],
                                          const float offset[3],
                                          const bool mirror_u,
                                          const bool swap_uv,
                                          const bool flip_n,
                                          const bool reblend,
                                          const bool keep_tool)
{
  if (!hist_sheet_ok(body) || reference == nullptr || target == nullptr || reference == body ||
      target == body || reference_nu_index < 0 || target_nu_index < 0)
  {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, body, CU_HIST_SHEET_DEFORM);
  copy_v3_v3(step->sheet_deform_scale, scale);
  copy_v3_v3(step->sheet_deform_offset, offset);
  SET_FLAG_FROM_TEST(step->sheet_deform_flag, mirror_u, CU_HIST_DEFORM_MIRROR_U);
  SET_FLAG_FROM_TEST(step->sheet_deform_flag, swap_uv, CU_HIST_DEFORM_SWAP_UV);
  SET_FLAG_FROM_TEST(step->sheet_deform_flag, flip_n, CU_HIST_DEFORM_FLIP_N);
  SET_FLAG_FROM_TEST(step->sheet_deform_flag, reblend, CU_HIST_DEFORM_REBLEND);
  step->param_keep_original = keep_tool ? 1 : 0;
  auto add_input = [&](Object *ob, const int nu_index, const CurveHistRef *face, const char role) {
    CurveHistInput *input = MEM_callocN<CurveHistInput>("CurveHistInput");
    input->ob = ob;
    input->nu_index = nu_index;
    input->role = role;
    /* Deform's continuity byte says that the matching face is kept in `refs`. */
    input->continuity = (face != nullptr) ? 1 : 0;
    BLI_addtail(&step->inputs, input);
    if (face != nullptr) {
      CurveHistRef *copy = MEM_callocN<CurveHistRef>("CurveHistRef");
      *copy = *face;
      copy->next = copy->prev = nullptr;
      BLI_addtail(&step->refs, copy);
    }
  };
  add_input(reference, reference_nu_index, reference_face, ED_HIST_ROLE_DEFORM_REFERENCE);
  add_input(target, target_nu_index, target_face, ED_HIST_ROLE_DEFORM_TARGET);
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(body->data)->hist_steps, step);
  return true;
}

void ed_curve_history_relief_write(CurveHistStep *step, const SheetReliefParams &params)
{
  step->sheet_rise = params.rise;
  step->sheet_width = params.width;
  step->sheet_profile = params.profile;
  step->sheet_source = params.source;
  step->sheet_blur = params.blur;
  step->sheet_base = params.base;
  SET_FLAG_FROM_TEST(step->sheet_relief_flag, params.invert, CU_RELIEF_INVERT);
  STRNCPY(step->sheet_image, params.image);
}

SheetReliefParams ed_curve_history_relief_read(const CurveHistStep *step)
{
  SheetReliefParams params;
  params.rise = step->sheet_rise;
  params.width = step->sheet_width;
  params.profile = step->sheet_profile;
  params.source = step->sheet_source;
  params.blur = step->sheet_blur;
  params.base = step->sheet_base;
  params.invert = (step->sheet_relief_flag & CU_RELIEF_INVERT) != 0;
  STRNCPY(params.image, step->sheet_image);
  STRNCPY(params.image_base, BKE_main_blendfile_path_from_global());
  return params;
}

/** A face reference as a step keeps it: its own copy, unlinked. */
static void hist_add_ref(CurveHistStep *step, const CurveHistRef *face)
{
  CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
  *ref = *face;
  ref->next = ref->prev = nullptr;
  BLI_addtail(&step->refs, ref);
}

bool ed_curve_history_append_sheet_pillow(bContext *C,
                                          Object *sheet,
                                          const CurveHistRef *face,
                                          const SheetReliefParams &params)
{
  if (!hist_sheet_ok(sheet) || face == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_PILLOW);
  ed_curve_history_relief_write(step, params);
  hist_add_ref(step, face);
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_fade(bContext *C,
                                        Object *sheet,
                                        Object *sketch,
                                        const CurveHistRef *face,
                                        const SheetReliefParams &params,
                                        const Span<CurveHistRegion> regions)
{
  if (!hist_sheet_ok(sheet) || sketch == nullptr || face == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_FADE);
  ed_curve_history_relief_write(step, params);
  CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
  in->ob = sketch;
  BLI_addtail(&step->inputs, in);
  hist_add_ref(step, face);
  hist_add_regions(step, regions);
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_rebuilds(Main *bmain, const Object *ob)
{
  for (Curve &cu : listbase_typed<Curve>(bmain->curves)) {
    if (ID_REAL_USERS(&cu.id) <= 0) {
      continue;
    }
    for (const CurveHistStep &step : cu.hist_steps) {
      if (step.out_surf == ob && (step.flag & CU_HIST_SUPPRESSED) == 0) {
        return true;
      }
    }
  }
  return false;
}

bool ed_curve_history_append_sheet_imprint(bContext *C,
                                           Object *sheet,
                                           Object *sketch,
                                           const CurveHistRef *face,
                                           const Span<CurveHistRegion> regions)
{
  if (!hist_sheet_ok(sheet) || sketch == nullptr || face == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_IMPRINT);
  CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
  in->ob = sketch;
  BLI_addtail(&step->inputs, in);
  hist_add_ref(step, face);
  hist_add_regions(step, regions);
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_imprint_curve(bContext *C,
                                                 Object *sheet,
                                                 Object *curve,
                                                 const float direction[3])
{
  if (!hist_sheet_ok(sheet) || curve == nullptr) {
    return false;
  }
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_IMPRINT);
  step->flag |= CU_HIST_IMPRINT_CURVE;
  copy_v3_v3(step->extrude_dir, direction);
  CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
  in->ob = curve;
  /* This input is the entire wire, not a spline index or a sketch region. */
  in->nu_index = -1;
  BLI_addtail(&step->inputs, in);
  hist_clear_rollback(CTX_data_main(C));
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_planar(bContext *C,
                                          Object *sheet,
                                          Object *sketch,
                                          const Span<CurveHistRegion> regions)
{
  if (!hist_sheet_ok(sheet) || sketch == nullptr || sketch->data == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, sheet, CU_HIST_SHEET_PLANAR);
  CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
  in->ob = sketch;
  BLI_addtail(&step->inputs, in);
  hist_add_regions(step, regions);
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(sheet->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_mirror(bContext *C,
                                          Object *result,
                                          Object *source,
                                          const float origin[3],
                                          const float normal[3],
                                          const bool unite,
                                          const bool cut_down,
                                          const bool make_instances,
                                          const bool world_space)
{
  if (!hist_sheet_ok(result) || source == nullptr || source->data == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  CurveHistStep *step = hist_sheet_step_new(C, result, CU_HIST_SHEET_MIRROR);
  copy_v3_v3(step->extrude_dir, normal);
  copy_v3_v3(step->revolve_center, origin);
  step->param_operation = unite ? 1 : 0;
  SET_FLAG_FROM_TEST(step->param_reverse, cut_down, CU_HIST_MIRROR_CUT_DOWN);
  SET_FLAG_FROM_TEST(step->param_reverse, world_space, CU_HIST_MIRROR_WORLD_SPACE);
  SET_FLAG_FROM_TEST(step->param_keep_original, make_instances, CU_HIST_MIRROR_INSTANCE);
  CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
  in->ob = source;
  BLI_addtail(&step->inputs, in);
  hist_clear_rollback(bmain);
  BLI_addtail(&id_cast<Curve *>(result->data)->hist_steps, step);
  return true;
}

bool ed_curve_history_append_sheet_array(bContext *C,
                                         Object *seed,
                                         const SheetArrayParams &params,
                                         const Span<SheetArrayOutput> outputs)
{
  if (!hist_sheet_ok(seed) || params.count < 1 || params.count > 512 || params.count_b < 1 ||
      params.count_b > 512 || outputs.size() > 511)
  {
    return false;
  }
  CurveHistStep *step = hist_sheet_step_new(C, seed, CU_HIST_SHEET_ARRAY);
  step->sheet_array_mode = params.mode;
  step->sheet_array_count = params.count;
  step->sheet_array_count_b = params.count_b;
  step->sheet_array_flag = params.flag;
  step->sheet_array_index_version = 1;
  step->sheet_array_path_edge_id = params.path_edge_id;
  copy_v2_v2(step->sheet_array_spacing, params.spacing);
  step->sheet_array_angle = params.angle;
  copy_v3_v3(step->sheet_array_direction, params.direction);
  copy_v3_v3(step->sheet_array_direction_b, params.direction_b);
  copy_v3_v3(step->sheet_array_axis_point, params.axis_point);
  copy_v3_v3(step->sheet_array_axis, params.axis);
  copy_v3_v3(step->sheet_array_up, params.up);
  copy_v2_v2(step->sheet_array_margin, params.margin);
  if (params.path != nullptr) {
    CurveHistInput *input = MEM_callocN<CurveHistInput>("CurveHistInput");
    input->ob = params.path;
    input->nu_index = params.path_nu_index;
    input->role = CU_HIST_INPUT_ROLE_ARRAY_PATH;
    BLI_addtail(&step->inputs, input);
  }
  const auto add_source_input = [&](Object *object, const int spline_index, const char role) {
    if (object == nullptr) {
      return;
    }
    CurveHistInput *input = MEM_callocN<CurveHistInput>("CurveHistInput");
    input->ob = object;
    input->nu_index = std::max(spline_index, 0);
    input->role = role;
    BLI_addtail(&step->inputs, input);
  };
  add_source_input(
      params.direction_source, params.direction_spline_index, CU_HIST_INPUT_ROLE_ARRAY_DIRECTION);
  add_source_input(params.direction_b_source,
                   params.direction_b_spline_index,
                   CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B);
  add_source_input(params.axis_source, params.axis_spline_index, CU_HIST_INPUT_ROLE_ARRAY_AXIS);
  if (params.path_edge_id != 0) {
    if (params.path == nullptr || params.path->data == nullptr || params.path->type != OB_SURF) {
      BKE_curve_hist_step_free(step);
      return false;
    }
    CurveHistRef ref;
    sheet_ref_make(
        id_cast<Curve *>(params.path->data), params.path_edge_id, CU_SHEET_TAG_EDGE, ref);
    if (ref.fallback_id != params.path_edge_id) {
      BKE_curve_hist_step_free(step);
      return false;
    }
    CurveHistRef *copy = MEM_callocN<CurveHistRef>("CurveHistRef");
    *copy = ref;
    copy->next = nullptr;
    copy->prev = nullptr;
    BLI_addtail(&step->refs, copy);
  }
  for (const SheetArrayOutput &output : outputs) {
    if (output.index == 0 || output.index <= -(512 * 512) || output.index >= 512 * 512) {
      BKE_curve_hist_step_free(step);
      return false;
    }
    for (const CurveHistArrayInstance &existing : step->sheet_array_instances) {
      if (existing.index == output.index) {
        BKE_curve_hist_step_free(step);
        return false;
      }
    }
    CurveHistArrayInstance *instance = MEM_callocN<CurveHistArrayInstance>(
        "CurveHistArrayInstance");
    instance->index = output.index;
    instance->object = output.object;
    if (output.suppressed) {
      instance->flag |= CU_SHEET_ARRAY_INSTANCE_SUPPRESSED;
    }
    BLI_addtail(&step->sheet_array_instances, instance);
  }
  hist_clear_rollback(CTX_data_main(C));
  BLI_addtail(&id_cast<Curve *>(seed->data)->hist_steps, step);
  return true;
}

void ed_curve_history_pop_appended()
{
  if (g_appended == nullptr || g_appended_cu == nullptr) {
    g_appended = nullptr;
    g_appended_cu = nullptr;
    return;
  }
  BLI_remlink(&g_appended_cu->hist_steps, g_appended);
  BKE_curve_hist_step_free(g_appended);
  g_appended = nullptr;
  g_appended_cu = nullptr;
}

int ed_curve_history_lost_inputs()
{
  return g_replay_lost;
}

void ed_curve_history_clear_appended()
{
  g_appended = nullptr;
  g_appended_cu = nullptr;
}

static Nurb *sketch_profile_wire(Object *ob, bool to_world)
{
  if (ob == nullptr || ob->data == nullptr ||
      !BKE_sketch_id_has(static_cast<const ID *>(ob->data)))
  {
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  ListBase *nurbs = (cu->editnurb != nullptr) ? &cu->editnurb->nurbs : &cu->nurb;
  int charidx = 0;
  int run = 0;
  for (Nurb &nu : listbase_typed<Nurb>(*nurbs)) {
    if (nu.charidx <= 0) {
      continue;
    }
    if (charidx == 0) {
      charidx = nu.charidx;
    }
    if (nu.charidx == charidx) {
      run++;
    }
  }
  if (run < 2) {
    return nullptr;
  }
  Vector<float> xyz;
  auto push = [&](const float co[3]) {
    if (xyz.size() >= 3 && len_v3v3(&xyz[xyz.size() - 3], co) <= 1.0e-5f) {
      return;
    }
    xyz.append(co[0]);
    xyz.append(co[1]);
    xyz.append(co[2]);
  };
  for (Nurb &nu : listbase_typed<Nurb>(*nurbs)) {
    if (nu.charidx != charidx || nu.bp == nullptr) {
      continue;
    }
    if (nu.orderu <= 2) {
      for (int i = 0; i < nu.pntsu; i++) {
        push(nu.bp[i].vec);
      }
    }
    else {
      const int res = std::max(int(nu.resolu), 2);
      const int len = res * std::max(SEGMENTSU(&nu), 1);
      Vector<float> co(int64_t(len) * 3, 0.0f);
      BKE_nurb_makeCurve(
          &nu, co.data(), nullptr, nullptr, nullptr, res, int(sizeof(float[3])), cu->tess_mode);
      for (int i = 0; i < len; i++) {
        push(&co[int64_t(i) * 3]);
      }
    }
  }
  int count = int(xyz.size() / 3);
  if (count < 2) {
    return nullptr;
  }
  const bool closed = len_v3v3(xyz.data(), &xyz[int64_t(count - 1) * 3]) <= 1.0e-4f;
  if (closed) {
    count--;
  }
  if (count < 2) {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = count;
  nu->pntsv = 1;
  nu->orderu = 2;
  nu->orderv = 1;
  nu->resolu = 1;
  nu->resolv = 1;
  nu->flagu = closed ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(count), __func__);
  for (int i = 0; i < count; i++) {
    copy_v3_v3(nu->bp[i].vec, &xyz[int64_t(i) * 3]);
    nu->bp[i].vec[3] = 1.0f;
    nu->bp[i].radius = 1.0f;
    nu->bp[i].weight = 1.0f;
  }
  BKE_nurb_knot_calc_u(nu);
  if (to_world) {
    ed_surface_nurb_to_world(nu, ob);
  }
  return nu;
}

static wmOperatorStatus sketch_history_exec(bContext *C, wmOperator * /*op*/)
{
  CurveHistStep *step = ed_curve_history_replay_step();
  if (step == nullptr || step->inputs.first() == nullptr) {
    return OPERATOR_CANCELLED;
  }
  Object *ob = step->inputs.first()->ob;
  if (ob == nullptr || ob->data == nullptr) {
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const char *err = nullptr;
  Sketch *sk = BKE_sketch_read_id(&cu->id, &err);
  if (sk == nullptr) {
    return OPERATOR_CANCELLED;
  }
  if (!BKE_sketch_solve(sk, nullptr, &err)) {
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  ListBaseT<Nurb> built = {nullptr, nullptr};
  if (BKE_sketch_append_nurbs(sk, &built, std::max<short>(cu->resolu, 1), &err) < 1) {
    BKE_nurbList_free(&built);
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  if (cu->editnurb != nullptr) {
    BKE_nurbList_free(&cu->editnurb->nurbs);
    BLI_movelisttolist(&cu->editnurb->nurbs, &built);
  }
  else {
    BKE_nurbList_free(&cu->nurb);
    BLI_movelisttolist(&cu->nurb, &built);
  }
  BKE_sketch_write_id(&cu->id, sk);
  BKE_sketch_free(sk);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus revolve_exec(bContext *C, wmOperator *op);
static wmOperatorStatus extrude_curve_exec(bContext *C, wmOperator *op);

struct HistRef {
  Curve *cu;
  CurveHistStep *step;
};

/** One stored result of a step, so a later replay can start at the first step that changed. */
struct HistMark {
  int step_id = 0;
  uint64_t sig = 0;
  uint64_t body = 0;
  Curve *snap = nullptr;
};

struct HistObjCache {
  Object *ob = nullptr;
  unsigned int uid = 0;
  Vector<HistMark> marks;
};

static uint64_t hist_hash_u64(uint64_t h, uint64_t v)
{
  h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
  return h;
}

static uint64_t hist_hash_f(uint64_t h, const float v)
{
  return hist_hash_u64(h, uint64_t(std::llround(double(v) * 1.0e5)));
}

/** Sketch points and the object's place, so moving a tool dirties the step that reads it. */
static uint64_t hist_hash_object(uint64_t h, const Object *ob)
{
  if (ob == nullptr) {
    return hist_hash_u64(h, 0);
  }
  h = hist_hash_f(h, ob->loc[0]);
  h = hist_hash_f(h, ob->loc[1]);
  h = hist_hash_f(h, ob->loc[2]);
  h = hist_hash_f(h, ob->rot[0]);
  h = hist_hash_f(h, ob->rot[1]);
  h = hist_hash_f(h, ob->rot[2]);
  h = hist_hash_f(h, ob->scale[0]);
  h = hist_hash_f(h, ob->scale[1]);
  h = hist_hash_f(h, ob->scale[2]);
  if (!ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY) || ob->data == nullptr) {
    return h;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  int points = 0;
  for (const Nurb &nu : cu->nurb) {
    if (nu.bp == nullptr) {
      continue;
    }
    const int n = nu.pntsu * std::max(nu.pntsv, 1);
    for (int i = 0; i < n && points < 24; i++, points++) {
      h = hist_hash_f(h, nu.bp[i].vec[0]);
      h = hist_hash_f(h, nu.bp[i].vec[1]);
      h = hist_hash_f(h, nu.bp[i].vec[2]);
    }
  }
  h = hist_hash_u64(h, uint64_t(points));
  if (cu->id.properties != nullptr) {
    IDProperty *group = IDP_GetPropertyFromGroup(cu->id.properties, "sketch_solver");
    IDProperty *co = (group != nullptr) ? IDP_GetPropertyFromGroup(group, "points_co") : nullptr;
    if (co != nullptr && co->type == IDP_ARRAY && co->subtype == IDP_FLOAT) {
      const float *v = IDP_array_float_get(co);
      const int n = std::min(co->len, 16);
      for (int i = 0; i < n; i++) {
        h = hist_hash_f(h, v[i]);
      }
      h = hist_hash_u64(h, uint64_t(co->len));
    }
  }
  return h;
}

/** Full control-net fingerprint for a path or seed whose edits must invalidate an array step. */
static uint64_t hist_hash_curve_geometry(uint64_t h, const Object *ob)
{
  if (ob == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY) || ob->data == nullptr) {
    return hist_hash_u64(h, 0);
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  for (const Nurb &nu : cu->nurb) {
    h = hist_hash_u64(h, uint64_t(nu.type));
    h = hist_hash_u64(h, uint64_t(nu.pntsu));
    h = hist_hash_u64(h, uint64_t(nu.pntsv));
    h = hist_hash_u64(h, uint64_t(nu.orderu));
    h = hist_hash_u64(h, uint64_t(nu.orderv));
    h = hist_hash_u64(h, uint64_t(nu.flagu));
    const int points = std::max(nu.pntsu, 0) * std::max(nu.pntsv, 1);
    if (nu.bp != nullptr) {
      for (int i = 0; i < points; i++) {
        for (int axis = 0; axis < 4; axis++) {
          h = hist_hash_f(h, nu.bp[i].vec[axis]);
        }
      }
    }
    const int knots_u = KNOTSU(&nu);
    if (nu.knotsu != nullptr) {
      for (int i = 0; i < knots_u; i++) {
        h = hist_hash_f(h, nu.knotsu[i]);
      }
    }
    const int knots_v = KNOTSV(&nu);
    if (nu.knotsv != nullptr) {
      for (int i = 0; i < knots_v; i++) {
        h = hist_hash_f(h, nu.knotsv[i]);
      }
    }
  }
  const float4x4 &object_to_world = ob->object_to_world();
  for (int col = 0; col < 4; col++) {
    for (int row = 0; row < 4; row++) {
      h = hist_hash_f(h, object_to_world[col][row]);
    }
  }
  return h;
}

static uint64_t hist_step_sig(CurveHistStep *step)
{
  uint64_t h = uint64_t(step->type);
  h = hist_hash_u64(h, uint64_t(step->flag & CU_HIST_SUPPRESSED));
  h = hist_hash_f(h, step->param_radius);
  h = hist_hash_f(h, step->param_depth);
  h = hist_hash_f(h, step->param_angle);
  h = hist_hash_u64(h, uint64_t(step->param_operation));
  h = hist_hash_u64(h, uint64_t(step->param_profile));
  h = hist_hash_u64(h, uint64_t(step->param_count));
  h = hist_hash_u64(h, uint64_t(step->param_reverse));
  h = hist_hash_u64(h, uint64_t(step->param_clamp_end));
  h = hist_hash_f(h, step->patch_tension);
  h = hist_hash_f(h, step->patch_tol_g0);
  h = hist_hash_f(h, step->patch_tol_g1);
  h = hist_hash_u64(h, uint64_t(step->patch_uv_flow));
  h = hist_hash_u64(h, uint64_t(step->patch_degree));
  h = hist_hash_u64(h, uint64_t(step->patch_points_u));
  h = hist_hash_u64(h, uint64_t(step->patch_points_v));
  h = hist_hash_u64(h, uint64_t(step->patch_energy));
  h = hist_hash_u64(h, uint64_t(step->patch_quad_corners));
  h = hist_hash_u64(h, uint64_t(step->patch_planar));
  h = hist_hash_f(h, step->dim_radius);
  h = hist_hash_f(h, step->dim_depth);
  h = hist_hash_f(h, step->dim_angle);
  h = hist_hash_u64(h, uint64_t(step->dim_count));
  h = hist_hash_f(h, step->extrude_dir[0]);
  h = hist_hash_f(h, step->extrude_dir[1]);
  h = hist_hash_f(h, step->extrude_dir[2]);
  /* The relief steps (memo/relief_plan.md) keep what is edited in fields of their own. */
  h = hist_hash_f(h, step->sheet_anchor[0]);
  h = hist_hash_f(h, step->sheet_anchor[1]);
  h = hist_hash_f(h, step->sheet_scale);
  h = hist_hash_f(h, step->sheet_height);
  h = hist_hash_f(h, step->sheet_rise);
  h = hist_hash_f(h, step->sheet_width);
  h = hist_hash_f(h, step->sheet_base);
  h = hist_hash_f(h, step->sheet_blur);
  h = hist_hash_u64(h, uint64_t(step->sheet_profile));
  h = hist_hash_u64(h, uint64_t(step->sheet_relief_flag));
  h = hist_hash_f(h, step->sheet_distance_b);
  if (step->type == CU_HIST_SHEET_DEFORM) {
    for (int i = 0; i < 3; i++) {
      h = hist_hash_f(h, step->sheet_deform_scale[i]);
      h = hist_hash_f(h, step->sheet_deform_offset[i]);
    }
    h = hist_hash_u64(h, uint64_t(step->sheet_deform_flag));
    h = hist_hash_u64(h, uint64_t(step->param_keep_original));
  }
  if (step->type == CU_HIST_SHEET_TRANSFORM) {
    for (const auto &column : step->sheet_transform) {
      for (const float value : column) {
        h = hist_hash_f(h, value);
      }
    }
  }
  if (step->type == CU_HIST_SHEET_ARRAY) {
    h = hist_hash_u64(h, uint64_t(step->sheet_array_mode));
    h = hist_hash_u64(h, uint64_t(step->sheet_array_count));
    h = hist_hash_u64(h, uint64_t(step->sheet_array_count_b));
    h = hist_hash_u64(h, uint64_t(step->sheet_array_flag));
    h = hist_hash_f(h, step->sheet_array_spacing[0]);
    h = hist_hash_f(h, step->sheet_array_spacing[1]);
    h = hist_hash_f(h, step->sheet_array_angle);
    for (int i = 0; i < 3; i++) {
      h = hist_hash_f(h, step->sheet_array_direction[i]);
      h = hist_hash_f(h, step->sheet_array_direction_b[i]);
      h = hist_hash_f(h, step->sheet_array_axis_point[i]);
      h = hist_hash_f(h, step->sheet_array_axis[i]);
      h = hist_hash_f(h, step->sheet_array_up[i]);
    }
    h = hist_hash_f(h, step->sheet_array_margin[0]);
    h = hist_hash_f(h, step->sheet_array_margin[1]);
    h = hist_hash_u64(h, uint64_t(step->sheet_array_path_edge_id));
    h = hist_hash_curve_geometry(h, step->out_surf);
    for (const CurveHistArrayInstance &instance : step->sheet_array_instances) {
      h = hist_hash_u64(h, uint64_t(instance.index));
      h = hist_hash_u64(h, uint64_t(instance.flag));
      h = hist_hash_u64(
          h, instance.object != nullptr ? uint64_t(instance.object->id.session_uid) : 0);
    }
  }
  for (CurveHistInput &in : listbase_typed<CurveHistInput>(step->inputs)) {
    h = hist_hash_object(h, in.ob);
    h = hist_hash_u64(h, uint64_t(in.nu_index));
    h = hist_hash_u64(h, uint64_t(in.from_edit));
    h = hist_hash_u64(h, uint64_t(in.continuity));
    h = hist_hash_u64(h, uint64_t(in.role));
    for (const int uid : in.sketch_uids) {
      h = hist_hash_u64(h, uint64_t(uid));
    }
    if (step->type == CU_HIST_SHEET_ARRAY &&
        ELEM(in.role,
             CU_HIST_INPUT_ROLE_ARRAY_PATH,
             CU_HIST_INPUT_ROLE_ARRAY_DIRECTION,
             CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B,
             CU_HIST_INPUT_ROLE_ARRAY_AXIS))
    {
      h = hist_hash_curve_geometry(h, in.ob);
    }
  }
  return h;
}

static uint64_t hist_body_fp(const Object *ob)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return 0;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  uint64_t h = uint64_t(BLI_listbase_count(&cu->sheet_faces));
  h = hist_hash_u64(h, uint64_t(BLI_listbase_count(&cu->sheet_edges)));
  int n = 0;
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    if (n++ >= 8) {
      break;
    }
    h = hist_hash_f(h, vert.co[0]);
    h = hist_hash_f(h, vert.co[1]);
    h = hist_hash_f(h, vert.co[2]);
  }
  return h;
}

static void hist_mark_free(HistMark &mark)
{
  if (mark.snap != nullptr) {
    ed_sheet_delta_snapshot_drop(mark.snap);
    BKE_id_free(nullptr, mark.snap);
    mark.snap = nullptr;
  }
}

/** Replay snapshots. Constructed on first use so destruction precedes the leak detector. */
static Vector<HistObjCache> &hist_cache()
{
  static Vector<HistObjCache> cache;
  return cache;
}

static void ed_curve_history_cache_exit()
{
  for (HistObjCache &cache : hist_cache()) {
    for (HistMark &mark : cache.marks) {
      hist_mark_free(mark);
    }
  }
  hist_cache().clear_and_shrink();
}

void ED_curve_caches_exit()
{
  ed_curve_history_cache_exit();
  ed_sheet_patch_cache_exit();
}

static void hist_cache_purge(Main *bmain)
{
  Vector<HistObjCache> keep;
  for (HistObjCache &cache : hist_cache()) {
    bool live = false;
    if (cache.ob != nullptr) {
      for (Object &ob : bmain->objects) {
        if (&ob == cache.ob && ob.id.session_uid == cache.uid) {
          live = true;
          break;
        }
      }
    }
    if (!live) {
      for (HistMark &mark : cache.marks) {
        hist_mark_free(mark);
      }
      continue;
    }
    keep.append(std::move(cache));
  }
  hist_cache() = std::move(keep);
}

static HistObjCache *hist_cache_for(Object *ob, const bool create)
{
  if (ob == nullptr) {
    return nullptr;
  }
  for (HistObjCache &cache : hist_cache()) {
    if (cache.ob == ob && cache.uid == ob->id.session_uid) {
      return &cache;
    }
  }
  if (!create) {
    return nullptr;
  }
  hist_cache().append({});
  HistObjCache &cache = hist_cache().last();
  cache.ob = ob;
  cache.uid = ob->id.session_uid;
  return &cache;
}

static const HistMark *hist_mark_at(const HistObjCache *cache, const int step_id)
{
  if (cache == nullptr) {
    return nullptr;
  }
  for (const HistMark &mark : cache->marks) {
    if (mark.step_id == step_id && mark.snap != nullptr) {
      return &mark;
    }
  }
  return nullptr;
}

static void hist_cache_drop_from(HistObjCache *cache, const int step_id)
{
  if (cache == nullptr) {
    return;
  }
  for (HistMark &mark : cache->marks) {
    if (mark.step_id >= step_id) {
      hist_mark_free(mark);
    }
  }
  cache->marks.remove_if([](const HistMark &mark) { return mark.snap == nullptr; });
}

static void hist_cache_store(Object *ob, CurveHistStep *step)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return;
  }
  Curve *snap = ed_sheet_snapshot_copy(ob);
  if (snap == nullptr) {
    return;
  }
  HistObjCache *cache = hist_cache_for(ob, true);
  for (HistMark &mark : cache->marks) {
    if (mark.step_id == step->step_id) {
      hist_mark_free(mark);
      mark.sig = hist_step_sig(step);
      mark.body = hist_body_fp(ob);
      mark.snap = snap;
      return;
    }
  }
  cache->marks.append({step->step_id, hist_step_sig(step), hist_body_fp(ob), snap});
}

struct HistResume {
  Object *ob = nullptr;
  int after_step = 0;
};

/**
 * The last clean step of each body whose inputs still match. Replay restores that sheet and
 * runs only the steps after it. A rollback replays up to its stop without using the cache.
 */
static int hist_replay_resume(Main *bmain,
                              const Span<HistRef> steps,
                              const bool limited,
                              const int stop,
                              Vector<HistResume> &r)
{
  hist_cache_purge(bmain);
  if (limited) {
    for (HistObjCache &cache : hist_cache()) {
      hist_cache_drop_from(&cache, stop + 1);
    }
    return 0;
  }
  int cut = 0x7fffffff;
  for (const HistRef &ref : steps) {
    Object *ob = ref.step->out_surf;
    /* Curve and sketch steps are not cached. They still run, and they do not throw away a
     * later sheet result whose own steps are unchanged. */
    if (ob == nullptr || ob->type != OB_SURF) {
      continue;
    }
    const HistMark *mark = hist_mark_at(hist_cache_for(ob, false), ref.step->step_id);
    bool evaluated_input = false;
    for (const CurveHistInput &input : ref.step->inputs) {
      evaluated_input |= input.ob && input.ob != ob && input.ob->type == OB_SURF &&
                         !BLI_listbase_is_empty(&input.ob->modifiers);
    }
    if (evaluated_input || mark == nullptr || mark->sig != hist_step_sig(ref.step) ||
        (ref.step->flag & CU_HIST_RERUN))
    {
      cut = ref.step->step_id;
      break;
    }
  }
  /* A dirty instance Deform depends on the array's pristine current output. Move the replay cut
   * back to the owning array so it rebuilds the body before the instance-local Deform runs. */
  for (Curve &owner_curve : listbase_typed<Curve>(bmain->curves)) {
    if (ID_REAL_USERS(&owner_curve.id) <= 0) {
      continue;
    }
    for (CurveHistStep &array_step : owner_curve.hist_steps) {
      if (array_step.type != CU_HIST_SHEET_ARRAY || (array_step.flag & CU_HIST_SUPPRESSED) != 0) {
        continue;
      }
      for (const CurveHistArrayInstance &instance : array_step.sheet_array_instances) {
        if (instance.object == nullptr ||
            (instance.flag & CU_SHEET_ARRAY_INSTANCE_SUPPRESSED) != 0)
        {
          continue;
        }
        const HistObjCache *cache = hist_cache_for(instance.object, false);
        const HistMark *last = nullptr;
        bool has_steps = false;
        bool dirty = false;
        for (const HistRef &candidate : steps) {
          if (candidate.step->out_surf != instance.object ||
              candidate.step->step_id <= array_step.step_id)
          {
            continue;
          }
          has_steps = true;
          const HistMark *mark = hist_mark_at(cache, candidate.step->step_id);
          if (mark == nullptr || mark->sig != hist_step_sig(candidate.step) ||
              (candidate.step->flag & CU_HIST_RERUN) != 0)
          {
            dirty = true;
            break;
          }
          last = mark;
        }
        dirty |= has_steps && last != nullptr && last->body != hist_body_fp(instance.object);
        if (dirty) {
          cut = std::min(cut, array_step.step_id);
        }
      }
    }
  }
  for (const HistRef &ref : steps) {
    Object *ob = ref.step->out_surf;
    if (ob == nullptr || ob->type != OB_SURF) {
      continue;
    }
    const HistObjCache *cache = hist_cache_for(ob, false);
    const HistMark *last = nullptr;
    bool all = true;
    for (const HistRef &mine : steps) {
      if (mine.step->out_surf != ob) {
        continue;
      }
      const HistMark *mark = hist_mark_at(cache, mine.step->step_id);
      if (mark == nullptr || mark->sig != hist_step_sig(mine.step) ||
          (mine.step->flag & CU_HIST_RERUN))
      {
        all = false;
        break;
      }
      last = mark;
    }
    if (all && last != nullptr && last->body != hist_body_fp(ob)) {
      cut = std::min(cut, ref.step->step_id);
    }
  }
  for (HistObjCache &cache : hist_cache()) {
    if (g_history_replay_owner != nullptr && cache.ob != g_history_replay_owner) {
      continue;
    }
    const HistMark *best = nullptr;
    for (const HistMark &mark : cache.marks) {
      if (mark.step_id < cut && mark.snap != nullptr &&
          (best == nullptr || mark.step_id > best->step_id))
      {
        best = &mark;
      }
    }
    Curve *snap = (best != nullptr) ? best->snap : nullptr;
    const int after = (best != nullptr) ? best->step_id : 0;
    hist_cache_drop_from(&cache, cut);
    if (snap != nullptr) {
      ed_sheet_snapshot_restore(cache.ob, snap);
      r.append({cache.ob, after});
    }
  }
  return cut;
}

/** Legacy steps read a converted input's evaluated sheet, just as an Object socket does.
 * The wrappers live for one step; no evaluated data or temporary object escapes into history. */
class HistEvaluatedInputs {
  struct Input {
    Object *original;
    Object *wrapper;
  };
  Vector<Input> objects_;
  CurveHistStep &step_;

 public:
  bool ok = true;

  HistEvaluatedInputs(bContext *C, CurveHistStep &step) : step_(step)
  {
    Depsgraph *depsgraph = nullptr;
    for (CurveHistInput &input : step.inputs) {
      Object *original = input.ob;
      if (!original || original == step.out_surf || original->type != OB_SURF ||
          BLI_listbase_is_empty(&original->modifiers))
      {
        continue;
      }
      Object *wrapper = nullptr;
      for (const Input &have : objects_) {
        if (have.original == original) {
          wrapper = have.wrapper;
          break;
        }
      }
      if (!wrapper) {
        if (!depsgraph) {
          depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
        }
        const Object *evaluated = DEG_get_evaluated(depsgraph, original);
        const bke::GeometrySet geometry = bke::object_get_evaluated_geometry_set(*evaluated);
        const bke::SheetComponent *sheet = geometry.get_component<bke::SheetComponent>();
        if (!sheet) {
          continue;
        }
        if (sheet->bodies_num() != 1 || sheet->is_empty()) {
          ok = false;
          break;
        }
        Curve *copy = id_cast<Curve *>(BKE_id_copy_ex(
            nullptr, &sheet->get()->id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
        wrapper = BKE_object_add_only_object(nullptr, OB_SURF, original->id.name + 2);
        wrapper->data = &copy->id;
        const float4x4 world = evaluated->object_to_world() * sheet->transform();
        BKE_object_apply_mat4(wrapper, world.ptr(), false, false);
        wrapper->runtime->object_to_world = world;
        wrapper->runtime->world_to_object = math::invert(world);
        objects_.append({original, wrapper});
      }
      input.ob = wrapper;
    }
  }

  ~HistEvaluatedInputs()
  {
    for (CurveHistInput &input : step_.inputs) {
      for (const Input &object : objects_) {
        if (input.ob == object.wrapper) {
          input.ob = object.original;
          break;
        }
      }
    }
    if (step_.out_surf && step_.out_surf->data && step_.out_surf->type == OB_SURF) {
      bke::sheet::remap_objects(*id_cast<Curve *>(step_.out_surf->data), [&](Object *object) {
        for (const Input &input : objects_) {
          if (object == input.wrapper) {
            return input.original;
          }
        }
        return object;
      });
    }
    for (const Input &input : objects_) {
      Curve *copy = id_cast<Curve *>(input.wrapper->data);
      input.wrapper->data = nullptr;
      BKE_id_free(nullptr, input.wrapper);
      BKE_id_free(nullptr, copy);
    }
  }
};

wmOperatorStatus ed_curve_history_replay(bContext *C, wmOperator *op)
{
  if (g_replay_step != nullptr) {
    return OPERATOR_CANCELLED;
  }
  Main *bmain = CTX_data_main(C);
  Vector<HistRef> steps;
  int stop = 0;
  bool limited = false;
  for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve *cu = &cu_ref;
    /* The curve of a deleted object stays in the file until it is saved and read again. Its steps
     * have lost their inputs: replayed, they fail and stop every later step from running. */
    if (ID_REAL_USERS(&cu->id) <= 0) {
      continue;
    }
    for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(cu->hist_steps)) {
      CurveHistStep *step = &step_ref;
      /* A copied Curve can carry weak history references to its source object. Array records are
       * replayable only on the Curve datablock owned by their output object. */
      if (step->type == CU_HIST_SHEET_ARRAY &&
          (step->out_surf == nullptr || step->out_surf->data != &cu->id))
      {
        continue;
      }
      if (g_history_replay_owner != nullptr && step->out_surf != g_history_replay_owner) {
        continue;
      }
      steps.append({cu, step});
      if (step->flag & CU_HIST_ROLLBACK_STOP) {
        if (!limited || step->step_id < stop) {
          stop = step->step_id;
        }
        limited = true;
      }
    }
  }
  std::sort(steps.begin(), steps.end(), [](const HistRef &a, const HistRef &b) {
    return a.step->step_id < b.step->step_id;
  });
  const bool append_mode = (g_appended != nullptr);
  g_replay_lost = 0;
  Vector<double> replay_ms;
  Vector<HistResume> resume;
  int skipped = 0;
  if (!append_mode) {
    hist_replay_resume(bmain, steps, limited, stop, resume);
  }
  struct StepClock {
    Vector<double> *dst;
    double t0;
    StepClock(Vector<double> *dst_in) : dst(dst_in), t0(BLI_time_now_seconds()) {}
    ~StepClock()
    {
      dst->append((BLI_time_now_seconds() - t0) * 1000.0);
    }
  };
  struct ReplaySnap {
    Object *ob;
    Curve *snap;
  };
  Vector<ReplaySnap> replay_snaps;
  if (!append_mode) {
    for (const HistRef &ref : steps) {
      Object *ob = ref.step->out_surf;
      if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr ||
          !hist_is_sheet_step(ref.step->type))
      {
        continue;
      }
      bool seen = false;
      for (const ReplaySnap &have : replay_snaps) {
        seen |= have.ob == ob;
      }
      if (!seen) {
        if (Curve *snap = ed_sheet_snapshot_copy(ob)) {
          replay_snaps.append({ob, snap});
        }
      }
    }
  }
  /* A cold replay of a destructive first step must start from its saved input, never from the
   * last result. Cached prefixes already contain the correct base and must remain untouched. */
  for (const ReplaySnap &saved : replay_snaps) {
    bool resumed = false;
    for (const HistResume &held : resume) {
      resumed |= held.ob == saved.ob;
    }
    if (!resumed) {
      if (Curve *base = ed_curve_history_base_read(bmain, saved.ob)) {
        ed_sheet_snapshot_restore(saved.ob, base);
        /* A serialized base has no runtime delta mark. The restored elements, rather than
         * the last result's cavity IDs, are the baseline for this cold replay's tags. */
        ed_sheet_delta_reset(id_cast<Curve *>(saved.ob->data));
        BKE_id_free(nullptr, base);
      }
    }
  }
  for (HistRef &ref : steps) {
    CurveHistStep *step = ref.step;
    /* Appending one new step must not rebuild earlier outputs. Those outputs
     * may already have been boolean-edited; reinstalling the original extrude
     * deletes that shell and the linkage falls back to a plain bar. */
    if (append_mode && step != g_appended) {
      continue;
    }
    bool cached = false;
    for (const HistResume &held : resume) {
      cached |= held.ob == step->out_surf && step->step_id <= held.after_step;
    }
    if (cached) {
      skipped++;
      continue;
    }
    StepClock clock(&replay_ms);
    if (step->flag & CU_HIST_SUPPRESSED) {
      if (step->type == CU_HIST_SHEET_ARRAY) {
        ed_sheet_array_set_step_suppressed(C, step, true);
      }
      continue;
    }
    if (ed_curve_history_array_output_suppressed(bmain, step->out_surf)) {
      continue;
    }
    if (limited && step->step_id > stop) {
      continue;
    }
    /* A sketch chain the step read is gone: keep its last result and say so, rather than build
     * it from whichever chain now has the old place. */
    bool lost = false;
    for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step->inputs)) {
      int index = 0;
      bool in_lost = false;
      if (in.ob != nullptr && in.ob->data != nullptr &&
          ELEM(in.ob->type, OB_SURF, OB_CURVES_LEGACY))
      {
        hist_sketch_nurb_index(&in, &index, &in_lost);
      }
      lost |= in_lost;
    }
    if (lost) {
      g_replay_lost++;
      if (op != nullptr) {
        BKE_reportf(
            op->reports,
            RPT_WARNING,
            "History step %d: a sketch profile it used is gone; its result is kept as it was",
            step->step_id);
      }
      continue;
    }
    g_last_output = nullptr;
    g_replay_step = step;
    ed_sheet_replay_step_set(step->step_id);
    wmOperatorStatus st = OPERATOR_CANCELLED;
    {
    HistEvaluatedInputs evaluated_inputs(C, *step);
    if (!evaluated_inputs.ok) {
        BKE_reportf(op->reports,
                    RPT_WARNING,
                    "Step %d: an evaluated input needs one sheet body",
                    step->step_id);
    }
    else {
    switch (step->type) {
      case CU_HIST_BIRAIL:
      case CU_HIST_TRIRAIL:
      case CU_HIST_PIPE:
      case CU_HIST_SQUARE:
      case CU_HIST_XNURBS:
      case CU_HIST_CONSTRAINED:
      case CU_HIST_CORNER_PATCH:
      case CU_HIST_CENTER_FILL:
      case CU_HIST_OFFSET_SURFACE:
      case CU_HIST_FIT_MESH:
      case CU_HIST_PLANAR_CURVES:
        st = hist_construct_surface(C, op, *step, "Surface") ? OPERATOR_FINISHED :
                                                             OPERATOR_CANCELLED;
        break;
      case CU_HIST_LOFT:
        st = loft_exec(C, op);
        break;
      case CU_HIST_SWEEP:
        st = sweep_rail_exec(C, op);
        break;
      case CU_HIST_FILLET:
        st = ed_surface_fillet_exec(C, op);
        break;
      case CU_HIST_BOOLEAN:
        st = ed_surface_boolean_exec(C, op);
        break;
      case CU_HIST_EXTRUDE:
        st = (step->flag & CU_HIST_OPEN_EXTRUDE) ? ed_sketch_open_extrude_replay(C, op) :
                                                   extrude_curve_exec(C, op);
        break;
      case CU_HIST_REVOLVE:
        st = revolve_exec(C, op);
        break;
      case CU_HIST_PATCH:
        st = ED_surface_patch_fill_exec(C, op);
        break;
      case CU_HIST_MATCH:
        st = ED_surface_match_exec(C, op);
        break;
      case CU_HIST_BLEND:
        st = ED_surface_blend_exec(C, op);
        break;
      case CU_HIST_SKETCH:
        st = sketch_history_exec(C, op);
        break;
      case CU_HIST_CURVE_FILLET:
        st = OPERATOR_FINISHED;
        break;
      case CU_HIST_SHEET_PATCH:
        st = ed_sheet_patch_history_exec(C, op);
        break;
      case CU_HIST_SHEET_BOOLEAN:
        st = ed_sheet_boolean_history_exec(C, op, step);
        break;
      case CU_HIST_TPMS_RECONSTRUCT:
        st = ed_sheet_tpms_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_FILLET:
        st = ed_sheet_fillet_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_OFFSET_FACE:
        st = ed_sheet_offset_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_PULL:
        st = ed_sheet_pull_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_TRANSFORM:
        st = ed_sheet_transform_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_EXTEND:
        st = ed_sheet_extend_history_exec(C, op, step);
        break;
          case CU_HIST_SHEET_TOPOLOGY:
            st = ed_sheet_topology_history_exec(C, op, step);
            break;
      case CU_HIST_SHEET_DRAFT:
        st = ed_sheet_draft_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_DELETE_FACE:
        st = ed_sheet_delete_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_THICKEN:
        st = ed_sheet_thicken_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_FEATURE:
        st = ed_sheet_feature_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_MIRROR:
        st = ed_sheet_mirror_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_STONES:
        st = ed_sheet_stones_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_WRAP:
        st = ed_sheet_wrap_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_FLOW:
        st = ed_sheet_flow_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_DEFORM:
        st = ed_sheet_deform_history_exec(C, op, step);
        break;
          case CU_HIST_SHEET_ARRAY:
            st = ed_sheet_array_history_exec(C, op, step);
            break;
      case CU_HIST_SHEET_PILLOW:
        st = ed_sheet_pillow_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_FADE:
        st = ed_sheet_fade_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_IMPRINT:
        st = ed_sheet_imprint_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_PLANAR:
        st = ed_sheet_planar_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_RING:
        st = ed_sheet_ring_history_exec(C, op, step);
        break;
      case CU_HIST_SHEET_PRONG:
      case CU_HIST_SHEET_BEZEL:
      case CU_HIST_SHEET_GEM:
      case CU_HIST_SHEET_ENGRAVE:
        st = ed_sheet_jewel_history_exec(C, op, step);
        break;
      case CU_HIST_CURVE_OFFSET:
        st = OPERATOR_FINISHED;
        break;
      case CU_HIST_FLANGE:
        st = ED_surface_flange_exec(C, op);
        break;
      case CU_HIST_HEM:
        st = ED_surface_hem_exec(C, op);
        break;
      case CU_HIST_GAP:
        st = ED_surface_gap_exec(C, op);
        break;
      default:
        st = OPERATOR_FINISHED;
        break;
    }
    }
    }
    g_replay_step = nullptr;
    ed_sheet_replay_step_set(0);
    if (getenv("HIST_TRACE") != nullptr) {
      const Curve *out_cu = (step->out_surf != nullptr && step->out_surf->data != nullptr) ?
                                id_cast<const Curve *>(step->out_surf->data) :
                                nullptr;
      fprintf(stderr,
              "HIST_TRACE step=%d type=%d st=%d out=%s faces=%d kind=%d\n",
              step->step_id,
              step->type,
              int(st),
              step->out_surf != nullptr ? step->out_surf->id.name + 2 : "-",
              out_cu != nullptr ? BLI_listbase_count(&out_cu->sheet_faces) : -1,
              out_cu != nullptr ? int(out_cu->sheet_kind) : -1);
    }
    /* A sheet step that cannot run leaves the sheet as the step before left it: it is marked and
     * the steps after it still run. The other steps stop the replay, as they always did. */
    const bool sheet_step = hist_is_sheet_step(step->type);
    if (sheet_step) {
      if (st == OPERATOR_FINISHED) {
        step->flag &= ~(CU_HIST_FAILED | CU_HIST_RERUN);
      }
      else {
        if (step->type == CU_HIST_SHEET_ARRAY) {
          for (const CurveHistArrayInstance &instance : step->sheet_array_instances) {
            for (const ReplaySnap &saved : replay_snaps) {
              if (saved.ob == instance.object && saved.snap != nullptr) {
                ed_sheet_snapshot_restore(saved.ob, saved.snap);
              }
            }
          }
        }
        step->flag |= CU_HIST_FAILED;
        hist_cache_drop_from(hist_cache_for(step->out_surf, false), step->step_id);
      }
      if (st != OPERATOR_FINISHED) {
        g_replay_lost++;
        continue;
      }
    }
    else if (st == OPERATOR_FINISHED) {
      step->flag &= ~CU_HIST_RERUN;
    }
    else {
      hist_cache_drop_from(hist_cache_for(step->out_surf, false), step->step_id);
    }
    if (st != OPERATOR_FINISHED) {
      if (op != nullptr) {
        BKE_reportf(op->reports,
                    append_mode ? RPT_WARNING : RPT_ERROR,
                    "History step %d failed",
                    step->step_id);
      }
      if (!append_mode || step == g_appended) {
        return OPERATOR_CANCELLED;
      }
      continue;
    }
    if (g_last_output != nullptr) {
      step->out_surf = g_last_output;
    }
    hist_cache_store(step->out_surf, step);
    if (step->type == CU_HIST_SHEET_ARRAY) {
      for (const CurveHistArrayInstance &instance : step->sheet_array_instances) {
        if (instance.object != nullptr &&
            (instance.flag & CU_SHEET_ARRAY_INSTANCE_SUPPRESSED) == 0)
        {
          hist_cache_store(instance.object, step);
        }
      }
    }
    if (step->type == CU_HIST_FILLET && step->out_surf != nullptr &&
        step->out_surf->data != nullptr)
    {
      Curve *fillet_cu = id_cast<Curve *>(step->out_surf->data);
      if (fillet_cu->fillet_owner != 0) {
        step->owner_id = fillet_cu->fillet_owner;
        step->out_trim_owner = fillet_cu->fillet_owner;
      }
    }
  }
  bool scoped_validation_failed = false;
  for (ReplaySnap &snap : replay_snaps) {
    if (snap.ob != nullptr && snap.ob->data != nullptr && !ed_sheet_replay_valid(snap.ob)) {
      ed_sheet_snapshot_restore(snap.ob, snap.snap);
      scoped_validation_failed |= g_history_replay_owner == snap.ob;
      if (op != nullptr) {
        BKE_reportf(op->reports,
                    RPT_ERROR,
                    "History replay left \"%s\" invalid; the body was restored",
                    snap.ob->id.name + 2);
      }
    }
    if (snap.snap != nullptr) {
      BKE_id_free(nullptr, snap.snap);
    }
  }
  if (!g_history_deferred_delete.is_empty()) {
    for (Object *object : g_history_deferred_delete) {
      if (object != nullptr) {
        ID *data = object->data;
        BKE_id_delete(bmain, object);
        if (data != nullptr && ID_REAL_USERS(data) <= 0) {
          BKE_id_delete(bmain, data);
        }
      }
    }
    g_history_deferred_delete.clear();
    DEG_relations_tag_update(bmain);
  }
  if (!replay_ms.is_empty() || skipped > 0) {
    std::sort(replay_ms.begin(), replay_ms.end());
    const auto at = [&](const double q) {
      if (replay_ms.is_empty()) {
        return 0.0;
      }
      const int index = std::min(int(replay_ms.size()) - 1, int(q * double(replay_ms.size() - 1)));
      return replay_ms[index];
    };
    fprintf(stderr,
            "CURVESHEET_REPLAY steps=%d skipped=%d p50_ms=%.3f p95_ms=%.3f\n",
            int(replay_ms.size()),
            skipped,
            at(0.50),
            at(0.95));
  }
  if (Scene *scene = CTX_data_scene(C)) {
    IDProperty *props = IDP_EnsureProperties(&scene->id);
    IDProperty *have = IDP_GetPropertyFromGroup(props, "curvesheet_replay_skipped");
    if (have != nullptr && have->type == IDP_INT) {
      IDP_int_set(have, skipped);
    }
    else {
      IDPropertyTemplate val{};
      val.i = skipped;
      IDP_AddToGroup(props, IDP_New(IDP_INT, &val, "curvesheet_replay_skipped"));
    }
  }
  g_appended = nullptr;
  g_appended_cu = nullptr;
  /* The replay is a commit: a shown seam table measures the result. */
  ED_seam_table_tag_dirty();
  return scoped_validation_failed ? OPERATOR_CANCELLED : OPERATOR_FINISHED;
}

void ed_curve_history_cache_invalidate(Object *owner)
{
  hist_cache_drop_from(hist_cache_for(owner, false), 0);
}

wmOperatorStatus ed_curve_history_replay_owner(bContext *C, wmOperator *op, Object *owner)
{
  if (owner == nullptr || g_history_replay_owner != nullptr) {
    return OPERATOR_CANCELLED;
  }
  g_history_replay_owner = owner;
  const wmOperatorStatus result = ed_curve_history_replay(C, op);
  g_history_replay_owner = nullptr;
  const Curve *cu = id_cast<const Curve *>(owner->data);
  for (const CurveHistStep &step : cu->hist_steps) {
    if (step.flag & CU_HIST_FAILED) {
      return OPERATOR_CANCELLED;
    }
  }
  return result;
}

static bool hist_find_step(bContext *C, int step_id, Curve **r_cu, CurveHistStep **r_step)
{
  Main *bmain = CTX_data_main(C);
  if (step_id == 0) {
    CurveHistStep *best = nullptr;
    Curve *best_cu = nullptr;
    auto consider = [&](Curve *cu) {
      if (cu == nullptr) {
        return;
      }
      for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(cu->hist_steps)) {
        CurveHistStep *step = &step_ref;
        if (best == nullptr || step->step_id >= best->step_id) {
          best = step;
          best_cu = cu;
        }
      }
    };
    Object *active = CTX_data_active_object(C);
    if (active != nullptr && active->data != nullptr &&
        ELEM(active->type, OB_SURF, OB_CURVES_LEGACY))
    {
      consider(id_cast<Curve *>(active->data));
    }
    if (best == nullptr) {
      for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
        Curve *cu = &cu_ref;
        consider(cu);
      }
    }
    if (best == nullptr) {
      return false;
    }
    *r_cu = best_cu;
    *r_step = best;
    return true;
  }
  for (Curve &cu_ref : listbase_typed<Curve>(bmain->curves)) {
    Curve *cu = &cu_ref;
    for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(cu->hist_steps)) {
      CurveHistStep *step = &step_ref;
      if (step->step_id == step_id) {
        *r_cu = cu;
        *r_step = step;
        return true;
      }
    }
  }
  return false;
}

static wmOperatorStatus history_replay_exec(bContext *C, wmOperator *op)
{
  return ed_curve_history_replay(C, op);
}

static wmOperatorStatus history_suppress_exec(bContext *C, wmOperator *op)
{
  Curve *cu = nullptr;
  CurveHistStep *step = nullptr;
  if (!hist_find_step(C, RNA_int_get(op->ptr, "step_id"), &cu, &step)) {
    BKE_report(op->reports, RPT_ERROR, "No construction step to suppress");
    return OPERATOR_CANCELLED;
  }
  if (RNA_boolean_get(op->ptr, "suppress")) {
    step->flag |= CU_HIST_SUPPRESSED;
  }
  else {
    step->flag &= ~CU_HIST_SUPPRESSED;
  }
  if (step->type == CU_HIST_SHEET_ARRAY) {
    /* Suppression skips execution and therefore cannot refresh its cache mark. Keep the step
     * dirty so restoring it actually regenerates and unhides the owned outputs. */
    step->flag |= CU_HIST_RERUN;
  }
  return ed_curve_history_replay(C, op);
}

static wmOperatorStatus history_rollback_exec(bContext *C, wmOperator *op)
{
  Curve *cu = nullptr;
  CurveHistStep *step = nullptr;
  if (!hist_find_step(C, RNA_int_get(op->ptr, "step_id"), &cu, &step)) {
    BKE_report(op->reports, RPT_ERROR, "No construction step to roll back to");
    return OPERATOR_CANCELLED;
  }
  hist_clear_rollback(CTX_data_main(C));
  step->flag |= CU_HIST_ROLLBACK_STOP;
  return ed_curve_history_replay(C, op);
}

static wmOperatorStatus history_dimension_exec(bContext *C, wmOperator *op)
{
  Curve *cu = nullptr;
  CurveHistStep *step = nullptr;
  if (!hist_find_step(C, RNA_int_get(op->ptr, "step_id"), &cu, &step)) {
    BKE_report(op->reports, RPT_ERROR, "No construction step for this dimension");
    return OPERATOR_CANCELLED;
  }
  const int kind = RNA_enum_get(op->ptr, "kind");
  const float value = RNA_float_get(op->ptr, "value");
  char expr[128];
  RNA_string_get(op->ptr, "expression", expr);
  switch (kind) {
    case 0:
      step->dim_radius = value;
      step->param_radius = value;
      step->flag |= CU_HIST_DIM_RADIUS;
      BLI_strncpy(step->expr_radius, expr, sizeof(step->expr_radius));
      break;
    case 1:
      step->dim_depth = value;
      step->param_depth = value;
      step->flag |= CU_HIST_DIM_DEPTH;
      BLI_strncpy(step->expr_depth, expr, sizeof(step->expr_depth));
      break;
    case 2:
      step->dim_angle = value;
      step->param_angle = value;
      step->flag |= CU_HIST_DIM_ANGLE;
      BLI_strncpy(step->expr_angle, expr, sizeof(step->expr_angle));
      break;
    case 4: {
      if (step->inputs.first() == nullptr) {
        BKE_report(op->reports, RPT_ERROR, "Sketch step has no curve");
        return OPERATOR_CANCELLED;
      }
      Object *ob = step->inputs.first()->ob;
      if (ob == nullptr || ob->data == nullptr) {
        return OPERATOR_CANCELLED;
      }
      const char *err = nullptr;
      Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(ob->data), &err);
      if (sk == nullptr) {
        BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Curve has no stored sketch");
        return OPERATOR_CANCELLED;
      }
      bool found = false;
      if (sk->names != nullptr) {
        for (int i = 0; i < sk->constraints_num; i++) {
          if (STREQ(sk->names + i * 64, expr)) {
            sk->constraints[i].value = value;
            found = true;
            break;
          }
        }
      }
      if (!found && sk->constraints_num > 0) {
        sk->constraints[0].value = value;
        found = true;
      }
      if (!found || !BKE_sketch_write_id(static_cast<ID *>(ob->data), sk)) {
        BKE_sketch_free(sk);
        BKE_report(op->reports, RPT_ERROR, "Could not update the sketch dimension");
        return OPERATOR_CANCELLED;
      }
      BKE_sketch_free(sk);
      break;
    }
    default:
      step->dim_count = int(std::lround(value));
      step->param_count = step->dim_count;
      step->flag |= CU_HIST_DIM_COUNT;
      BLI_strncpy(step->expr_count, expr, sizeof(step->expr_count));
      break;
  }
  step->dim_flag = step->flag;
  /* A size typed on the chip asks for this step to run again. A successful replay clears it. */
  step->flag |= CU_HIST_RERUN;
  return ed_curve_history_replay(C, op);
}

void SURFACE_OT_history_replay(wmOperatorType *ot)
{
  ot->name = "Replay Construction History";
  ot->idname = "SURFACE_OT_history_replay";
  ot->description =
      "Replay construction steps on the main thread by calling the loft, sweep, fillet, "
      "boolean, extrude, and revolve builders and writing the results back onto the original "
      "objects";
  ot->exec = history_replay_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void SURFACE_OT_history_suppress(wmOperatorType *ot)
{
  ot->name = "Suppress Construction Step";
  ot->idname = "SURFACE_OT_history_suppress";
  ot->description = "Skip a construction step during replay, then replay the history";
  ot->exec = history_suppress_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "step_id",
              0,
              0,
              0x7fffffff,
              "Step",
              "Zero uses the latest step on the active object",
              0,
              1000);
  RNA_def_boolean(ot->srna, "suppress", true, "Suppress", "Skip this step. Off includes it again");
}

void SURFACE_OT_history_rollback(wmOperatorType *ot)
{
  ot->name = "Roll Back Construction History";
  ot->idname = "SURFACE_OT_history_rollback";
  ot->description = "Replay construction history only through the chosen step";
  ot->exec = history_rollback_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "step_id",
              0,
              0,
              0x7fffffff,
              "Step",
              "Zero uses the latest step on the active object",
              0,
              1000);
}

/** From a view chip: ask for the number first. */
static wmOperatorStatus history_dimension_invoke(bContext *C,
                                                 wmOperator *op,
                                                 const wmEvent * /*event*/)
{
  return WM_operator_props_dialog_popup(C, op, 260);
}

void SURFACE_OT_history_dimension(wmOperatorType *ot)
{
  ot->name = "Set Construction Dimension";
  ot->idname = "SURFACE_OT_history_dimension";
  ot->description =
      "Set a named radius, depth, angle, or count on a construction step. "
      "An expression overrides the stored value. Variables are frame, radius, depth, angle, and "
      "count";
  ot->invoke = history_dimension_invoke;
  ot->exec = history_dimension_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "step_id",
              0,
              0,
              0x7fffffff,
              "Step",
              "Zero uses the latest step on the active object",
              0,
              1000);
  static const EnumPropertyItem kind_items[] = {
      {0, "RADIUS", 0, "Radius", "Fillet radius"},
      {1, "DEPTH", 0, "Depth", "Depth"},
      {2, "ANGLE", 0, "Angle", "Angle"},
      {3, "COUNT", 0, "Count", "Section count"},
      {4, "SKETCH", 0, "Sketch", "Named sketch constraint. Expression is the constraint name"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "kind", kind_items, 0, "Dimension", "Named feature dimension");
  RNA_def_float(ot->srna,
                "value",
                0.0f,
                -1.0e6f,
                1.0e6f,
                "Value",
                "Stored value used when the expression is empty",
                -1000.0f,
                1000.0f);
  RNA_def_string(ot->srna,
                 "expression",
                 nullptr,
                 128,
                 "Expression",
                 "Optional expression. Empty uses the stored value. Variables: frame, radius, "
                 "depth, angle, count");
}

static wmOperatorStatus birail_exec(bContext *C, wmOperator *op)
{
  const bool object_mode = ed_surface_object_mode(C);
  Vector<EdSurfPick> curves, surfs;
  ed_surface_collect(C, curves, surfs);
  (void)surfs;
  if (curves.size() < 3) {
    BKE_report(op->reports, RPT_ERROR, "Select two rails and at least one section curve");
    return OPERATOR_CANCELLED;
  }
  if (object_mode) {
    EdCurveHistParams p = {};
    p.keep_original = 1;
    Object *out = ed_surface_construct(C, op, CU_HIST_BIRAIL, curves, p, "Birail");
    if (out) {
      drop_used_picks(C, op, curves);
    }
    return out ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  NurbOwner owned;
  Vector<Nurb *> nurbs;
  for (const EdSurfPick &src : curves) {
    Nurb *dup = owned.add(ed_surface_working_curve(src, object_mode));
    if (dup == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Could not convert a selected curve to NURBS");
      return OPERATOR_CANCELLED;
    }
    nurbs.append(dup);
  }
  Vector<Nurb *> rails;
  rails.append(nurbs[0]);
  rails.append(nurbs[1]);
  Vector<Nurb *> sections;
  for (int i = 2; i < nurbs.size(); i++) {
    sections.append(nurbs[i]);
  }
  const char *err = "Birail failed";
  Nurb *surf = build_birail(rails, sections, &err);
  if (surf == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  finish_generated(C, curves[0].ob, surf, "Birail");
  drop_used_picks(C, op, curves);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_birail(wmOperatorType *ot)
{
  ot->name = "Birail";
  ot->idname = "SURFACE_OT_birail";
  ot->description =
      "Sweep section curves between two rails. The first two curves are the rails. "
      "Edit mode uses spline list order. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects)";
  ot->exec = birail_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
}

static wmOperatorStatus trirail_exec(bContext *C, wmOperator *op)
{
  const bool object_mode = ed_surface_object_mode(C);
  Vector<EdSurfPick> curves, surfs;
  ed_surface_collect(C, curves, surfs);
  (void)surfs;
  if (curves.size() < 3) {
    BKE_report(op->reports, RPT_ERROR, "Select two boundary rails and one profile curve");
    return OPERATOR_CANCELLED;
  }
  if (object_mode) {
    EdCurveHistParams p = {};
    p.keep_original = 1;
    Object *out = ed_surface_construct(C, op, CU_HIST_TRIRAIL, curves, p, "Trirail");
    if (out) {
      drop_used_picks(C, op, curves);
    }
    return out ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  NurbOwner owned;
  Vector<Nurb *> nurbs;
  Vector<EdSurfPick> used;
  for (int i = 0; i < 3; i++) {
    Nurb *dup = owned.add(ed_surface_working_curve(curves[i], object_mode));
    if (dup == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Could not convert a selected curve to NURBS");
      return OPERATOR_CANCELLED;
    }
    nurbs.append(dup);
    used.append(curves[i]);
  }
  const char *err = "Trirail failed";
  Nurb *surf = try_trirail_coons(nurbs, &err);
  if (surf == nullptr) {
    err = "Trirail failed";
    surf = build_trirail_columns(nurbs, &err);
    /* The three columns are one quadratic span across. Its cubic is exact and
     * leaves two inner columns to edit. */
    const char *elev_err = nullptr;
    if (surf != nullptr && !elevate_u(surf, &elev_err) && surf->knotsu == nullptr) {
      BKE_nurb_free(surf);
      surf = nullptr;
    }
  }
  if (surf == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  finish_generated(C, curves[0].ob, surf, "Trirail");
  drop_used_picks(C, op, used);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_trirail(wmOperatorType *ot)
{
  ot->name = "Trirail";
  ot->idname = "SURFACE_OT_trirail";
  ot->description =
      "Build a surface from three curves in order. "
      "Edit mode uses spline list order. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects). "
      "If the three curves meet end to end, fill the region with a four-sided Coons patch";
  ot->exec = trirail_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
}

static wmOperatorStatus revolve_exec(bContext *C, wmOperator *op)
{
  const bool object_mode = ed_surface_object_mode(C);
  const bool replaying = ed_curve_history_replaying();
  Vector<EdSurfPick> curves, surfs;
  if (replaying) {
    if (!ed_curve_history_replay_picks(curves)) {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its revolve input");
      return OPERATOR_CANCELLED;
    }
  }
  else {
    ed_surface_collect(C, curves, surfs);
  }
  (void)surfs;
  if (curves.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "Select a section curve to revolve");
    return OPERATOR_CANCELLED;
  }
  const EdSurfPick &src = replaying ? curves[0] : (object_mode ? curves.last() : curves[0]);
  float center_l[3], axis_l[3];
  float angle = 0.0f;
  if (replaying) {
    const CurveHistStep *step = ed_curve_history_replay_step();
    copy_v3_v3(center_l, step->revolve_center);
    copy_v3_v3(axis_l, step->revolve_axis);
    angle = ed_curve_history_angle(step, CTX_data_scene(C)->r.cfra);
    if (normalize_v3(axis_l) < 1.0e-8f) {
      axis_l[0] = axis_l[1] = 0.0f;
      axis_l[2] = 1.0f;
    }
  }
  else {
    float center[3], axis[3];
    RNA_float_get_array(op->ptr, "center", center);
    RNA_float_get_array(op->ptr, "axis", axis);
    if (object_mode) {
      copy_v3_v3(center_l, center);
      copy_v3_v3(axis_l, axis);
    }
    else {
      point_to_local(src.ob, center, center_l);
      direction_to_local(src.ob, axis, axis_l);
    }
    angle = RNA_float_get(op->ptr, "angle");
    if (ed_surface_keep_original(op)) {
      EdCurveHistParams params = {};
      params.angle = angle;
      params.keep_original = 1;
      params.dim_flag = CU_HIST_DIM_ANGLE;
      copy_v3_v3(params.center, center_l);
      copy_v3_v3(params.axis, axis_l);
      Vector<EdSurfPick> inputs;
      inputs.append(src);
      if (ed_curve_history_append(C, CU_HIST_REVOLVE, inputs, params)) {
        const wmOperatorStatus st = ed_curve_history_replay(C, op);
        if (st == OPERATOR_FINISHED) {
          return st;
        }
        ed_curve_history_pop_appended();
      }
    }
  }
  NurbOwner owned;
  Nurb *wire = sketch_profile_wire(src.ob, object_mode);
  Nurb *sec = owned.add(wire != nullptr ? wire : ed_surface_working_curve(src, object_mode));
  if (sec == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not convert the section to NURBS");
    return OPERATOR_CANCELLED;
  }
  const char *err = "Revolve failed";
  Nurb *surf = build_revolve(sec, center_l, axis_l, angle, &err);
  if (surf == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  finish_generated(C, src.ob, surf, "Revolve");
  if (!replaying) {
    Vector<EdSurfPick> used;
    used.append(src);
    drop_used_picks(C, op, used);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus revolve_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  if (!RNA_struct_property_is_set(op->ptr, "center")) {
    RNA_float_set_array(op->ptr, "center", CTX_data_scene(C)->cursor.location);
  }
  return revolve_exec(C, op);
}

void SURFACE_OT_revolve(wmOperatorType *ot)
{
  ot->name = "Revolve";
  ot->idname = "SURFACE_OT_revolve";
  ot->description =
      "Revolve a curve around an axis. "
      "Edit mode uses the first selected curve in the spline list. "
      "Object mode uses the last curve in selected_objects order "
      "(view layer base order, the same order as bpy.context.selected_objects). "
      "A full turn uses a rational quadratic circle";
  ot->exec = revolve_exec;
  ot->invoke = revolve_invoke;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
  RNA_def_float_vector(ot->srna,
                       "center",
                       3,
                       nullptr,
                       -OBJECT_ADD_SIZE_MAXF,
                       OBJECT_ADD_SIZE_MAXF,
                       "Center",
                       "Axis point in global space",
                       -1000.0f,
                       1000.0f);
  static const float axis_default[3] = {0.0f, 0.0f, 1.0f};
  RNA_def_float_vector(ot->srna,
                       "axis",
                       3,
                       axis_default,
                       -1.0f,
                       1.0f,
                       "Axis",
                       "Axis direction in global space",
                       -1.0f,
                       1.0f);
  PropertyRNA *prop = RNA_def_float(ot->srna,
                                    "angle",
                                    float(M_PI) * 2.0f,
                                    -float(M_PI) * 2.0f,
                                    float(M_PI) * 2.0f,
                                    "Angle",
                                    "Revolution angle",
                                    -float(M_PI) * 2.0f,
                                    float(M_PI) * 2.0f);
  RNA_def_property_subtype(prop, PROP_ANGLE);
}

static bool profile_is_closed(const Nurb *nu)
{
  return nu != nullptr && nu->bp != nullptr && nu->pntsv <= 1 && nu->pntsu >= 3 &&
         (nu->flagu & CU_NURB_CYCLIC) != 0;
}

/** Degree-1 polyline with unit weights. A rational circle is not one of these. */
static bool profile_is_polyline(const Nurb *nu)
{
  if (nu == nullptr || nu->bp == nullptr || nu->orderu > 2 || (nu->flagu & CU_NURB_BEZIER) != 0) {
    return false;
  }
  const int n = nu->pntsu * std::max(nu->pntsv, 1);
  for (int i = 0; i < n; i++) {
    if (fabsf(nu->bp[i].vec[3] - 1.0f) > 1.0e-3f) {
      return false;
    }
  }
  return true;
}

void ed_sketch_note_region_count(Object *sketch_ob, const int count)
{
  if (sketch_ob != nullptr && sketch_ob->data != nullptr && count > 0) {
    feature_note_region_count(id_cast<Curve *>(sketch_ob->data), count);
  }
}

void ed_sketch_feature_target_tag(bContext *C, Object *target)
{
  Main *bmain = CTX_data_main(C);
  Curve *cu = id_cast<Curve *>(target->data);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  if (Base *base = BKE_view_layer_base_find(view_layer, target)) {
    BKE_view_layer_base_select_and_set_active(view_layer, base);
  }
  DEG_relations_tag_update(bmain);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
}

int ed_sketch_feature(bContext *C,
                      Object *sketch_ob,
                      Object *target,
                      const SketchFeatureParams &params,
                      const char **r_msg)
{
  const char *dummy = nullptr;
  const char **msg = (r_msg != nullptr) ? r_msg : &dummy;
  const int operation = params.operation;
  const bool in_node = ed_sheet_in_node();
  if (!in_node && target && operation != 0) {
    ed_curve_history_base_capture(C, target);
  }
  /* The face the sketch stands on, by its tags, while it is still there: the feature cuts it. */
  CurveHistRef face_ref;
  memset(&face_ref, 0, sizeof(face_ref));
  const bool has_face_ref = !in_node && params.face_id != 0 && params.face_ob != nullptr &&
                            !ed_curve_history_replaying();
  if (has_face_ref) {
    ed_sheet_ref_face_make(params.face_ob, params.face_id, face_ref);
  }
  Main *bmain = in_node ? nullptr : CTX_data_main(C);
  /* Only the new bodies the operator keeps go in Main; the others are made and freed outside. */
  const bool keep = !in_node && operation == 0 && params.reuse == nullptr;
  SketchFeatureBodies bodies;
  auto make_kept = [&](Nurb *nu) { return ed_nurb_new_surface_object_world(C, nu, "Extrude"); };
  auto drop_kept = [&](Object *ob) {
    Curve *ob_cu = id_cast<Curve *>(ob->data);
    BKE_id_delete(bmain, ob);
    BKE_id_delete(bmain, ob_cu);
  };
  auto loops_kept = [&](Object *ob, const int walls, const Span<int> loop_sizes) {
    ed_sheet_build_feature_loops(C, ob, walls, loop_sizes);
  };
  if (keep) {
    bodies.make = make_kept;
    bodies.drop = drop_kept;
    bodies.loops = loops_kept;
  }
  else {
    bodies.make = sketch_feature_body_outside;
    bodies.drop = ed_sheet_node_surface_free;
    bodies.loops = ed_sheet_feature_loops;
  }
  SketchFeatureMade made;
  const int done = sketch_feature_build(sketch_ob, target, params, bodies, made, msg);
  if (in_node || !made.ran) {
    return done;
  }
  if (made.raised) {
    ed_sheet_relief_report_store(C, made.report);
  }
  if (operation == 0 && params.reuse != nullptr && done > 0) {
    DEG_id_tag_update(static_cast<ID *>(params.reuse->data), ID_RECALC_GEOMETRY);
    DEG_id_tag_update(&params.reuse->id, ID_RECALC_GEOMETRY);
  }
  if (target != nullptr && operation != 0) {
    ed_sketch_feature_target_tag(C, target);
  }
  if (done > 0 && !ed_curve_history_replaying()) {
    if (operation == 0) {
      for (const SketchFeatureMade::Body &body : made.bodies) {
        ed_curve_history_append_sheet_feature(C,
                                              body.ob,
                                              sketch_ob,
                                              params.face_ob,
                                              params.dir,
                                              params.start,
                                              operation,
                                              params.through_all,
                                              params.symmetric,
                                              params.draft,
                                              params.face_id,
                                              params.face_from,
                                              params.face_to,
                                              body.region,
                                              params.section,
                                              params.section == 3 ? &params.pillow : nullptr,
                                              body.sources,
                                              has_face_ref ? &face_ref : nullptr);
      }
    }
    else if (target != nullptr) {
      ed_curve_history_append_sheet_feature(C,
                                            target,
                                            sketch_ob,
                                            params.face_ob,
                                            params.dir,
                                            params.start,
                                            operation,
                                            params.through_all,
                                            params.symmetric,
                                            params.draft,
                                            params.face_id,
                                            params.face_from,
                                            params.face_to,
                                            -1,
                                            params.section,
                                            params.section == 3 ? &params.pillow : nullptr,
                                            made.all_sources,
                                            has_face_ref ? &face_ref : nullptr);
    }
  }
  return done;
}

/**
 * Closed profile becomes a prism: one quad per side, plus a fan of quads for each cap.
 * An odd count duplicates the last point so the zero-length cap edges can all pair.
 */
static void prism_place_extra(Nurb *extra, Object *src_ob, Object *dst, bool object_mode)
{
  if (extra == nullptr || extra->bp == nullptr || dst == nullptr) {
    return;
  }
  const int npts = extra->pntsu * max_ii(extra->pntsv, 1);
  if (!object_mode && src_ob != nullptr) {
    float src_mat[4][4], dst_mat[4][4], dst_inv[4][4];
    BKE_object_to_mat4(src_ob, src_mat);
    BKE_object_to_mat4(dst, dst_mat);
    if (!invert_m4_m4(dst_inv, dst_mat)) {
      unit_m4(dst_inv);
    }
    for (int i = 0; i < npts; i++) {
      float co[3];
      copy_v3_v3(co, extra->bp[i].vec);
      mul_m4_v3(src_mat, co);
      mul_m4_v3(dst_inv, co);
      copy_v3_v3(extra->bp[i].vec, co);
    }
    return;
  }
  float mat[4][4], inv[4][4];
  BKE_object_to_mat4(dst, mat);
  if (!invert_m4_m4(inv, mat)) {
    return;
  }
  for (int i = 0; i < npts; i++) {
    mul_m4_v3(inv, extra->bp[i].vec);
  }
}

/** The sheet body a sketch extrude joins with or cuts. */
static Object *sketch_feature_target(bContext *C, const Object *sketch_ob)
{
  return ed_sketch_feature_target(C, sketch_ob);
}

/** A sketch extrude with an operation or another extent. Passes through for any other curve. */
static wmOperatorStatus extrude_sketch_feature(bContext *C,
                                               wmOperator *op,
                                               const Vector<EdSurfPick> &curves,
                                               const int operation,
                                               const bool through_all,
                                               const bool symmetric,
                                               const float dir_in[3])
{
  Object *sketch_ob = nullptr;
  for (const EdSurfPick &pick : curves) {
    if (pick.ob != nullptr && pick.ob->data != nullptr &&
        BKE_sketch_id_has(static_cast<const ID *>(pick.ob->data)))
    {
      sketch_ob = pick.ob;
    }
  }
  if (sketch_ob == nullptr) {
    if (operation != 0 || through_all) {
      BKE_report(
          op->reports, RPT_ERROR, "Operations and Through All need a sketch with a closed region");
      return OPERATOR_CANCELLED;
    }
    return OPERATOR_PASS_THROUGH;
  }
  SketchFeatureParams params;
  copy_v3_v3(params.dir, dir_in);
  if (!ed_surface_object_mode(C)) {
    /* Edit mode gives the direction in the space of the object. */
    float mat[3][3];
    copy_m3_m4(mat, sketch_ob->object_to_world().ptr());
    mul_m3_v3(mat, params.dir);
  }
  params.operation = operation;
  params.through_all = through_all;
  params.symmetric = symmetric;
  Object *target = (operation != 0 || through_all) ? sketch_feature_target(C, sketch_ob) : nullptr;
  if (through_all && target == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Through All needs a sheet body to go through");
    return OPERATOR_CANCELLED;
  }
  const char *msg = nullptr;
  const int made = ed_sketch_feature(C, sketch_ob, target, params, &msg);
  if (made < 0) {
    BKE_report(op->reports, RPT_ERROR, msg != nullptr ? msg : "Sketch extrude failed");
    return OPERATOR_CANCELLED;
  }
  BKE_reportf(op->reports, RPT_INFO, "%s (%d)", msg != nullptr ? msg : "Extruded", made);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus extrude_curve_exec(bContext *C, wmOperator *op)
{
  const bool object_mode = ed_surface_object_mode(C);
  const bool replaying = ed_curve_history_replaying();
  Vector<EdSurfPick> curves, surfs;
  int mode = 0;
  float dir_in[3] = {0.0f, 0.0f, 1.0f};
  if (replaying) {
    if (!ed_curve_history_replay_picks(curves)) {
      BKE_report(op->reports, RPT_ERROR, "History step is missing its extrude input");
      return OPERATOR_CANCELLED;
    }
    const CurveHistStep *step = ed_curve_history_replay_step();
    copy_v3_v3(dir_in, step->extrude_dir);
    if (normalize_v3(dir_in) < 1.0e-8f) {
      dir_in[0] = dir_in[1] = 0.0f;
      dir_in[2] = 1.0f;
    }
    mul_v3_fl(dir_in, ed_curve_history_depth(step, CTX_data_scene(C)->r.cfra));
  }
  else {
    ed_surface_collect(C, curves, surfs);
    mode = RNA_enum_get(op->ptr, "mode");
    RNA_float_get_array(op->ptr, "direction", dir_in);
    const int operation = RNA_enum_get(op->ptr, "operation");
    const bool through_all = RNA_enum_get(op->ptr, "extent") == 1;
    const bool symmetric = RNA_boolean_get(op->ptr, "symmetric");
    if (mode == 0 && (operation != 0 || through_all || symmetric)) {
      const wmOperatorStatus st = extrude_sketch_feature(
          C, op, curves, operation, through_all, symmetric, dir_in);
      if (st != OPERATOR_PASS_THROUGH) {
        return st;
      }
    }
    if (mode == 0 && ed_surface_keep_original(op) && !curves.is_empty()) {
      const EdSurfPick &src = object_mode ? curves.last() : curves[0];
      EdCurveHistParams params = {};
      float unit[3];
      copy_v3_v3(unit, dir_in);
      float depth = normalize_v3(unit);
      if (depth < 1.0e-8f) {
        unit[0] = unit[1] = 0.0f;
        unit[2] = 1.0f;
        depth = 0.0f;
      }
      copy_v3_v3(params.dir, unit);
      params.depth = depth;
      params.keep_original = 1;
      params.dim_flag = CU_HIST_DIM_DEPTH;
      Vector<EdSurfPick> inputs;
      inputs.append(src);
      if (ed_curve_history_append(C, CU_HIST_EXTRUDE, inputs, params)) {
        /* The region it extrudes, kept by its curves: the picks do not last. */
        Vector<SketchFace> faces;
        int region_count = 0;
        if (g_appended != nullptr && sketch_region_faces(src.ob, object_mode, faces, region_count))
        {
          hist_add_regions(g_appended, faces[0].sources);
        }
        for (SketchFace &face : faces) {
          face.free();
        }
        const wmOperatorStatus st = ed_curve_history_replay(C, op);
        if (st == OPERATOR_FINISHED) {
          return st;
        }
        ed_curve_history_pop_appended();
      }
    }
  }
  (void)surfs;
  NurbOwner owned;
  const char *err = "Extrude failed";
  Nurb *surf = nullptr;
  Vector<EdSurfPick> used;
  Object *src_ob = nullptr;
  if (mode == 1) {
    if (curves.size() < 2) {
      BKE_report(op->reports, RPT_ERROR, "Path extrude needs a section and a path curve");
      return OPERATOR_CANCELLED;
    }
    const EdSurfPick &section_src = object_mode ? curves.last() : curves[0];
    const EdSurfPick &path_src = object_mode ? curves[curves.size() - 2] : curves[1];
    Nurb *section = owned.add(ed_surface_working_curve(section_src, object_mode));
    Nurb *path = owned.add(ed_surface_working_curve(path_src, object_mode));
    if (section == nullptr || path == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Could not convert the curves to NURBS");
      return OPERATOR_CANCELLED;
    }
    surf = build_sweep(path, section, false, &err);
    used.append(section_src);
    used.append(path_src);
    src_ob = section_src.ob;
  }
  else {
    if (curves.is_empty()) {
      BKE_report(op->reports, RPT_ERROR, "Select a curve to extrude");
      return OPERATOR_CANCELLED;
    }
    const EdSurfPick &src = (!replaying && object_mode) ? curves.last() : curves[0];
    Vector<Nurb *> region_profiles;
    Vector<int> region_loops;
    Vector<int> region_uids;
    int region_count = 0;
    bool from_region = false;
    {
      Vector<SketchFace> faces;
      Vector<CurveHistRegion> step_regions;
      if (const CurveHistStep *step = replaying ? ed_curve_history_replay_step() : nullptr) {
        for (const CurveHistRegion &key : step->regions) {
          step_regions.append(key);
        }
      }
      bool lost = false;
      from_region = sketch_region_faces(
          src.ob, object_mode, faces, region_count, step_regions, &lost);
      if (lost) {
        /* Not the outline of another region instead: the result stays as it was. */
        BKE_reportf(op->reports,
                    RPT_WARNING,
                    "History step %d: a sketch region it extruded is gone; its result is kept "
                    "as it was",
                    ed_curve_history_replay_step()->step_id);
        return OPERATOR_FINISHED;
      }
      if (from_region) {
        region_profiles = std::move(faces[0].profiles);
        region_loops = std::move(faces[0].loop_sizes);
        region_uids = std::move(faces[0].wall_uids);
        if (faces.size() > 1) {
          BKE_report(op->reports,
                     RPT_WARNING,
                     "The picked regions do not touch; extruded the largest. Pick an operation "
                     "to extrude them all");
        }
        for (int i = 1; i < faces.size(); i++) {
          faces[i].free();
        }
      }
    }
    Nurb *wire = from_region ? nullptr : sketch_profile_wire(src.ob, object_mode);
    Nurb *sec = owned.add(wire != nullptr ? wire : ed_surface_working_curve(src, object_mode));
    if (sec == nullptr && !from_region) {
      for (Nurb *nu : region_profiles) {
        BKE_nurb_free(nu);
      }
      BKE_report(op->reports, RPT_ERROR, "Could not convert the curve to NURBS");
      return OPERATOR_CANCELLED;
    }
    const float *dir = dir_in;
    float dir_l[3];
    if (object_mode) {
      copy_v3_v3(dir_l, dir);
    }
    else {
      direction_to_local(src.ob, dir, dir_l);
    }
    if (len_v3(dir_l) < 1.0e-8f) {
      for (Nurb *nu : region_profiles) {
        BKE_nurb_free(nu);
      }
      BKE_report(op->reports, RPT_ERROR, "Extrude direction has zero length");
      return OPERATOR_CANCELLED;
    }
    Vector<Nurb *> prism;
    bool feature = false;
    /* Walls first, then the planar caps: the kinds of what the extrude makes. */
    int walls = 1;
    if (from_region) {
      feature = build_feature_parts(region_profiles, dir_l, prism, &err, region_loops);
      for (Nurb *nu : region_profiles) {
        BKE_nurb_free(nu);
      }
      region_profiles.clear();
      if (!feature || prism.is_empty()) {
        free_prism(prism);
        BKE_report(
            op->reports, RPT_ERROR, err != nullptr ? err : "Could not extrude the sketch region");
        return OPERATOR_CANCELLED;
      }
      surf = prism[0];
    }
    else if (sec != nullptr && profile_is_closed(sec) && !profile_is_polyline(sec)) {
      Vector<Nurb *> one;
      one.append(sec);
      feature = build_feature_parts(one, dir_l, prism, &err);
      if (!feature || prism.is_empty()) {
        free_prism(prism);
        BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Could not extrude the circle");
        return OPERATOR_CANCELLED;
      }
      surf = prism[0];
    }
    else if (sec != nullptr && profile_is_closed(sec)) {
      if (!build_prism(sec, dir_l, prism, walls, &err) || prism.is_empty()) {
        free_prism(prism);
        BKE_report(op->reports, RPT_ERROR, err);
        return OPERATOR_CANCELLED;
      }
      surf = prism[0];
    }
    else {
      surf = build_extrude(sec, dir_l, &err);
    }
    used.append(src);
    src_ob = src.ob;
    if (surf == nullptr) {
      free_prism(prism);
      BKE_report(op->reports, RPT_ERROR, err);
      return OPERATOR_CANCELLED;
    }
    bool replacing = false;
    if (replaying) {
      const CurveHistStep *step = ed_curve_history_replay_step();
      replacing = step != nullptr && step->out_surf != nullptr &&
                  step->out_surf->type == OB_SURF && step->out_surf->data != nullptr &&
                  !ID_IS_LINKED(step->out_surf) && !ID_IS_LINKED(step->out_surf->data);
    }
    Object *made = finish_generated(C, src_ob, surf, "Extrude");
    if (made != nullptr && prism.size() > 1) {
      Curve *cu_out = id_cast<Curve *>(made->data);
      if (replacing) {
        int max_nu = 0;
        for (const CurveSheetFace &face : cu_out->sheet_faces) {
          max_nu = std::max(max_nu, face.nu_index);
        }
        for (int i = max_nu; i >= 1; i--) {
          ed_sheet_drop_nurb(made, i);
        }
      }
      for (int i = 1; i < prism.size(); i++) {
        prism_place_extra(prism[i], src_ob, made, object_mode);
        BLI_addtail(&cu_out->nurb, prism[i]);
        prism[i] = nullptr;
      }
      if (feature) {
        ed_sheet_build_feature_loops(C, made, int(prism.size()) - 2, region_loops);
      }
      else {
        ed_sheet_note_new_object(C, made);
      }
    }
    if (made != nullptr && made->type == OB_SURF) {
      const int parts = std::max(int(prism.size()), 1);
      if (feature) {
        walls = parts - 2;
      }
      const int nurbs = BLI_listbase_count(&id_cast<Curve *>(made->data)->nurb);
      ed_sheet_note_extrusion(made, nurbs - parts, walls, parts - walls, region_uids);
    }
    if (!replaying) {
      drop_used_picks(C, op, used);
    }
    return OPERATOR_FINISHED;
  }
  if (surf == nullptr) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  finish_generated(C, src_ob, surf, "Extrude");
  if (!replaying) {
    drop_used_picks(C, op, used);
  }
  return OPERATOR_FINISHED;
}

void SURFACE_OT_extrude_curve(wmOperatorType *ot)
{
  ot->name = "Extrude Curve";
  ot->idname = "SURFACE_OT_extrude_curve";
  ot->description =
      "Extrude a curve along a direction into a ruled surface, or translate it along a path. "
      "Edit mode uses spline list order. "
      "Object mode uses selected_objects order (view layer base order, "
      "the same order as bpy.context.selected_objects); the last curve is the section";
  ot->exec = extrude_curve_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
  static const EnumPropertyItem mode_items[] = {
      {0, "DIRECTION", 0, "Direction", "Extrude along a straight direction"},
      {1, "PATH", 0, "Path", "Translate the section along a second curve without rotating it"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "mode", mode_items, 0, "Mode", "How to extrude the curve");
  static const EnumPropertyItem operation_items[] = {
      {0, "NEW", 0, "New Body", "Make a new sheet body"},
      {1, "UNION", 0, "Join", "Join the extrude to the selected sheet body"},
      {2, "DIFFERENCE", 0, "Cut", "Cut the extrude out of the selected sheet body"},
      {3,
       "INTERSECT",
       0,
       "Intersect",
       "Keep where the extrude and the selected sheet body overlap"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna,
               "operation",
               operation_items,
               0,
               "Operation",
               "What a sketch extrude does with the active or selected sheet body");
  static const EnumPropertyItem extent_items[] = {
      {0, "BLIND", 0, "Blind", "Extrude by the length of Direction"},
      {1, "THROUGH_ALL", 0, "Through All", "Extrude past the whole sheet body along Direction"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "extent", extent_items, 0, "Extent", "How far a sketch extrude goes");
  RNA_def_boolean(ot->srna,
                  "symmetric",
                  false,
                  "Symmetric",
                  "Extrude half the depth each way from the sketch");
  static const float dir_default[3] = {0.0f, 0.0f, 1.0f};
  RNA_def_float_vector(ot->srna,
                       "direction",
                       3,
                       dir_default,
                       -1.0e6f,
                       1.0e6f,
                       "Direction",
                       "Extrude vector in global space",
                       -100.0f,
                       100.0f);
}

static wmOperatorStatus offset_exec(bContext *C, wmOperator *op)
{
  const char *err = "Offset failed";
  Object *ob = nullptr;
  Nurb *src = nullptr;
  if (!ed_surface_active(C, &ob, &src, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (ed_surface_object_mode(C)) {
    EdCurveHistParams p = {};
    p.radius = RNA_float_get(op->ptr, "distance");
    p.keep_original = 1;
    Vector<EdSurfPick> inputs;
    inputs.append({ob, src});
    Object *out = ed_surface_construct(C, op, CU_HIST_OFFSET_SURFACE, inputs, p, "Offset");
    if (out) {
      drop_used_picks(C, op, inputs);
    }
    return out ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  Nurb *nu = BKE_nurb_duplicate(src);
  nu->resolu = SKIN_RES;
  nu->resolv = SKIN_RES;
  if (!offset_surface(nu, RNA_float_get(op->ptr, "distance"), &err)) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  /* finish_generated places an object-mode result at the origin and expects
   * control points already in world space. */
  if (ed_surface_object_mode(C)) {
    ed_surface_nurb_to_world(nu, ob);
  }
  finish_generated(C, ob, nu, "Offset");
  Vector<EdSurfPick> used;
  used.append({ob, src});
  drop_used_picks(C, op, used);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_offset(wmOperatorType *ot)
{
  ot->name = "Offset Surface";
  ot->idname = "SURFACE_OT_offset";
  ot->description =
      "Move a copy of a surface along its normals. Existing trims are copied. "
      "Edit mode uses the active surface. "
      "Object mode uses the active surface object, or the first selected surface in "
      "selected_objects order (view layer base order)";
  ot->exec = offset_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  ed_surface_define_keep_original(ot, nullptr);
  RNA_def_float(ot->srna,
                "distance",
                0.1f,
                -1000.0f,
                1000.0f,
                "Distance",
                "Offset along the surface normal, in object space",
                -10.0f,
                10.0f);
}

static bool shape_key_blocks(Object *ob, wmOperator *op)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  if (cu->key != nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Cannot edit the point count of a surface with shape keys");
    return true;
  }
  return false;
}

static wmOperatorStatus rebuild_exec(bContext *C, wmOperator *op)
{
  const char *err = "Rebuild failed";
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (shape_key_blocks(ob, op)) {
    return OPERATOR_CANCELLED;
  }
  int pntsu = RNA_int_get(op->ptr, "points_u");
  int pntsv = RNA_int_get(op->ptr, "points_v");
  const short orderu = short(RNA_int_get(op->ptr, "order_u"));
  const short orderv = short(RNA_int_get(op->ptr, "order_v"));
  const float tol = RNA_float_get(op->ptr, "tolerance");
  const bool single = RNA_boolean_get(op->ptr, "single_segment");
  if (single) {
    /* One segment in each direction: as many points as the order, so no interior knot. */
    pntsu = orderu;
    pntsv = orderv;
  }
  Vector<float> refs;
  Nurb *backup = nullptr;
  if (tol > 0.0f || single) {
    const int grid = single ? 16 : 8;
    for (int j = 0; j < grid; j++) {
      for (int i = 0; i < grid; i++) {
        const float u = float(i) / float(grid - 1);
        const float v = float(j) / float(grid - 1);
        float co[3];
        if (!surf_eval_01(nu, u, v, co, nullptr, nullptr)) {
          continue;
        }
        refs.append(u);
        refs.append(v);
        refs.append(co[0]);
        refs.append(co[1]);
        refs.append(co[2]);
      }
    }
    /* A single segment is built once and never retried with more points. */
    if (!single) {
      backup = BKE_nurb_duplicate(nu);
      if (backup == nullptr) {
        BKE_report(op->reports, RPT_ERROR, "Could not copy the surface being rebuilt");
        return OPERATOR_CANCELLED;
      }
    }
  }
  auto deviation = [&]() {
    float d = 0.0f;
    for (int s = 0; s + 4 < int(refs.size()); s += 5) {
      float co[3];
      if (!surf_eval_01(nu, refs[s], refs[s + 1], co, nullptr, nullptr)) {
        continue;
      }
      const float xyz[3] = {refs[s + 2], refs[s + 3], refs[s + 4]};
      d = std::max(d, len_v3v3(co, xyz));
    }
    return d;
  };
  const int cap_u = std::min(SKIN_MAX_PTS, std::max(pntsu, 20));
  const int cap_v = std::min(SKIN_MAX_PTS, std::max(pntsv, 20));
  float dev = 0.0f;
  /* With a tolerance the surface is refitted from dense samples of itself, and
   * the tolerance sets the point counts. The point count search below is the
   * fallback when no fit meets it. */
  const bool fitted = tol > 0.0f && !single && refit_surface(nu, orderu, orderv, tol);
  if (fitted) {
    dev = deviation();
  }
  for (int attempt = 0; attempt < 8 && !fitted; attempt++) {
    if (attempt > 0) {
      Nurb *again = BKE_nurb_duplicate(backup);
      if (again == nullptr) {
        break;
      }
      replace_geometry(nu, again);
    }
    if (!rebuild_surface(nu, pntsu, pntsv, orderu, orderv, &err, single)) {
      if (backup != nullptr) {
        BKE_nurb_free(backup);
      }
      BKE_report(op->reports, RPT_ERROR, err);
      return OPERATOR_CANCELLED;
    }
    if (single) {
      dev = refs.is_empty() ? 0.0f : deviation();
      break;
    }
    if (tol <= 0.0f || refs.is_empty()) {
      break;
    }
    dev = deviation();
    if (dev <= tol || (pntsu >= cap_u && pntsv >= cap_v)) {
      break;
    }
    pntsu = std::min(cap_u, std::max(pntsu + 2, int(orderu)));
    pntsv = std::min(cap_v, std::max(pntsv + 2, int(orderv)));
  }
  if (backup != nullptr) {
    BKE_nurb_free(backup);
  }
  tag_edited(C, ob, true);
  if (single) {
    BKE_reportf(op->reports,
                RPT_INFO,
                "Rebuild %dx%d single segment, deviation %.5f",
                nu->pntsu,
                nu->pntsv,
                dev);
    if (tol > 0.0f && dev > tol) {
      /* The tolerance only judges: a segment that cannot follow the surface is reported, and
       * never split into more. */
      BKE_reportf(op->reports,
                  RPT_WARNING,
                  "A single segment of order %dx%d deviates %.5f from the surface, over the "
                  "tolerance %.5f. It was not split",
                  int(orderu),
                  int(orderv),
                  dev,
                  tol);
    }
  }
  else if (tol > 0.0f) {
    BKE_reportf(op->reports, RPT_INFO, "Rebuild %dx%d, deviation %.4f", nu->pntsu, nu->pntsv, dev);
  }
  ed_surface_quality_note(C, op, ob, nu, single);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_rebuild(wmOperatorType *ot)
{
  ot->name = "Rebuild";
  ot->idname = "SURFACE_OT_rebuild";
  ot->description =
      "Resample a NURBS surface to new point counts and orders. "
      "Edit mode uses the active surface. "
      "Object mode uses the active surface object, or the first selected surface in "
      "selected_objects order (view layer base order)";
  ot->exec = rebuild_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "points_u", 4, 2, SKIN_MAX_PTS, "Points U", "Control points in U", 2, 32);
  RNA_def_int(ot->srna, "points_v", 4, 2, SKIN_MAX_PTS, "Points V", "Control points in V", 2, 32);
  RNA_def_int(
      ot->srna, "order_u", 4, 2, NURBS_MAX_ORDER, "Order U", "Order in U", 2, NURBS_MAX_ORDER);
  RNA_def_int(
      ot->srna, "order_v", 4, 2, NURBS_MAX_ORDER, "Order V", "Order in V", 2, NURBS_MAX_ORDER);
  RNA_def_boolean(ot->srna,
                  "single_segment",
                  false,
                  "Single Segment",
                  "One Bezier segment in each direction: as many points as the order and no "
                  "interior knot, so the control rows are the cross-boundary derivatives. The "
                  "point counts are ignored, order 7 is a degree 6 segment of 7x7 points. The "
                  "tolerance only reports how far the result is from the original surface, a "
                  "segment that cannot follow it is never split");
  RNA_def_float(ot->srna,
                "tolerance",
                0.0f,
                0.0f,
                100.0f,
                "Tolerance",
                "Maximum distance to the original. Zero keeps the given point counts. "
                "Otherwise the surface is refitted from dense samples with as many points as "
                "the distance needs",
                0.0f,
                1.0f);
}

enum {
  SKIN_DIR_U = 0,
  SKIN_DIR_V = 1,
  SKIN_DIR_BOTH = 2,
};

static const EnumPropertyItem skin_dir_items[] = {
    {SKIN_DIR_U, "U", 0, "U", "Edit the U direction"},
    {SKIN_DIR_V, "V", 0, "V", "Edit the V direction"},
    {SKIN_DIR_BOTH, "BOTH", 0, "Both", "Edit both directions"},
    {0, nullptr, 0, nullptr, nullptr},
};

static wmOperatorStatus elevate_order_exec(bContext *C, wmOperator *op)
{
  const char *err = "Elevate failed";
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (shape_key_blocks(ob, op)) {
    return OPERATOR_CANCELLED;
  }
  Nurb *tmp = BKE_nurb_duplicate(nu);
  const int dir = RNA_enum_get(op->ptr, "direction");
  bool ok = true;
  if (dir == SKIN_DIR_U || dir == SKIN_DIR_BOTH) {
    ok = elevate_u(tmp, &err);
  }
  if (ok && (dir == SKIN_DIR_V || dir == SKIN_DIR_BOTH)) {
    ok = elevate_v(tmp, &err);
  }
  if (!ok || !BKE_nurb_check_valid_uv(tmp)) {
    BKE_nurb_free(tmp);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  replace_geometry(nu, tmp);
  tag_edited(C, ob, true);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_elevate_order(wmOperatorType *ot)
{
  ot->name = "Elevate Order";
  ot->idname = "SURFACE_OT_elevate_order";
  ot->description =
      "Raise the NURBS order by one without changing the shape. "
      "Edit mode uses the active surface. "
      "Object mode uses the active surface object, or the first selected surface in "
      "selected_objects order (view layer base order)";
  ot->exec = elevate_order_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna,
               "direction",
               skin_dir_items,
               SKIN_DIR_BOTH,
               "Direction",
               "Which direction to elevate");
}

static wmOperatorStatus insert_knot_exec(bContext *C, wmOperator *op)
{
  const char *err = "Knot insertion failed";
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (shape_key_blocks(ob, op)) {
    return OPERATOR_CANCELLED;
  }
  Nurb *tmp = BKE_nurb_duplicate(nu);
  const bool u_dir = RNA_enum_get(op->ptr, "direction") != SKIN_DIR_V;
  if (!insert_direction(tmp, u_dir, RNA_float_get(op->ptr, "parameter"), &err) ||
      !BKE_nurb_check_valid_uv(tmp))
  {
    BKE_nurb_free(tmp);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  replace_geometry(nu, tmp);
  tag_edited(C, ob, true);
  /* The surface now has an interior knot: say what that costs it. */
  ed_surface_quality_note(C, op, ob, nu, false);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_insert_knot(wmOperatorType *ot)
{
  ot->name = "Insert Knot";
  ot->idname = "SURFACE_OT_insert_knot";
  ot->description =
      "Insert one knot into a surface without moving the shape. "
      "Edit mode uses the active surface. "
      "Object mode uses the active surface object, or the first selected surface in "
      "selected_objects order (view layer base order)";
  ot->exec = insert_knot_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem dir_items[] = {
      {SKIN_DIR_U, "U", 0, "U", "Insert in U"},
      {SKIN_DIR_V, "V", 0, "V", "Insert in V"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(
      ot->srna, "direction", dir_items, SKIN_DIR_U, "Direction", "Which knot vector to edit");
  RNA_def_float(ot->srna,
                "parameter",
                0.5f,
                0.0f,
                1.0f,
                "Parameter",
                "Normalized parameter in the knot domain",
                0.0f,
                1.0f);
}

static wmOperatorStatus smooth_interior_exec(bContext *C, wmOperator *op)
{
  const char *err = "Smooth failed";
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (!smooth_interior(nu, RNA_float_get(op->ptr, "factor"), RNA_int_get(op->ptr, "repeat"))) {
    BKE_report(op->reports, RPT_WARNING, "No interior control points to smooth");
    return OPERATOR_CANCELLED;
  }
  tag_edited(C, ob, false);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_smooth_interior(wmOperatorType *ot)
{
  ot->name = "Smooth Interior";
  ot->idname = "SURFACE_OT_smooth_interior";
  ot->description =
      "Laplacian-smooth interior control points, leaving the boundary rows fixed. "
      "Edit mode uses the active surface. "
      "Object mode uses the active surface object, or the first selected surface in "
      "selected_objects order (view layer base order)";
  ot->exec = smooth_interior_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna, "factor", 0.5f, 0.0f, 1.0f, "Factor", "Smoothing amount", 0.0f, 1.0f);
  RNA_def_int(ot->srna, "repeat", 1, 1, 50, "Repeat", "Number of smoothing steps", 1, 10);
}

/** \} */
}  // namespace blender
