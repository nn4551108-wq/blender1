/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include "nurbs_debug_log.hh"
#include <algorithm>
#include <cmath> /* floor */
#include <cstdlib>
#include <cstring>
#include <limits>
#include <optional>
#include <set>

#include "MEM_guardedalloc.h"

#ifdef _WIN32
#  ifndef WIN32_LEAN_AND_MEAN
#    define WIN32_LEAN_AND_MEAN
#  endif
#  include <windows.h>
#endif

#include "BLI_array.hh"
#include "BLI_ghash.hh"
#include "BLI_index_range.hh"
#include "BLI_listbase.hh"
#include "BLI_math_base_safe.hh"
#include "BLI_math_geom_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_solvers.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"
#include "BLI_heap.hh"
#include "BLI_memarena.hh"
#include "BLI_polyfill_2d.hh"
#include "BLI_polyfill_2d_beautify.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"
#include "BLI_utildefines.hh"

#include "BKE_sketch.hh"

#include <vector>
#include "BLT_translation.hh"

/* Allow using deprecated functionality for .blend file I/O. */
#define DNA_DEPRECATED_ALLOW

#include "DNA_anim_types.h"
#include "DNA_curve_types.h"
#include "DNA_material_types.h"

/* For dereferencing pointers. */
#include "DNA_key_types.h"
#include "DNA_object_types.h"
#include "DNA_vfont_types.h"
#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"

#include "BKE_curve.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_curveprofile.h"
#include "BKE_displist.h"
#include "BKE_mesh.hh"
#include "BKE_customdata.hh"
#include "BKE_idtype.hh"
#include "BKE_key.hh"
#include "BKE_lib_id.hh"
#include "BKE_lib_query.hh"
#include "BKE_object_types.hh"
#include "BKE_vfont.hh"
#include "BKE_attribute.hh"
#include "BKE_global.hh"
#include "BKE_main.hh"

#include "MEM_guardedalloc.h"

#include "BLI_threads.hh"

#include "surf_gridmesh.h"
#include "clipper2/clipper.h"
#include <map>
#include <vector>

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"

#include "BLO_read_write.hh"

namespace blender {

/* globals */

/* local */
// static CLG_LogRef LOG = {"geom.curve"};

enum class NURBSValidationStatus {
  Valid,
  AtLeastTwoPointsRequired,
  MorePointsThanOrderRequired,
  MoreRowsForBezierRequired,
  MorePointsForBezierRequired
};

static_assert(sizeof(CurveOnSurf) % 8 == 0, "CurveOnSurf must be 8-byte aligned");
static_assert(sizeof(CurveSheetVertex) % 8 == 0, "CurveSheetVertex must be 8-byte aligned");
static_assert(sizeof(CurveSheetEdge) % 8 == 0, "CurveSheetEdge must be 8-byte aligned");
static_assert(sizeof(CurveSheetCurve) % 8 == 0, "CurveSheetCurve must be 8-byte aligned");
static_assert(sizeof(CurveSheetCarrier) % 8 == 0, "CurveSheetCarrier must be 8-byte aligned");
static_assert(sizeof(CurveSheetFace) % 8 == 0, "CurveSheetFace must be 8-byte aligned");
static_assert(sizeof(CurveSharedEdge) % 8 == 0, "CurveSharedEdge must be 8-byte aligned");
static_assert(sizeof(CurveHistInput) % 8 == 0, "CurveHistInput must be 8-byte aligned");
static_assert(sizeof(CurveHistStep) % 8 == 0, "CurveHistStep must be 8-byte aligned");
static_assert(sizeof(CurveHistRegion) % 8 == 0, "CurveHistRegion must be 8-byte aligned");

static void curve_on_surf_free_one(CurveOnSurf *cos)
{
  if (cos == nullptr) {
    return;
  }
  if (cos->disp_co != nullptr) {
    MEM_freeN(cos->disp_co);
    cos->disp_co = nullptr;
  }
  cos->disp_count = 0;
  BKE_nurbList_free(&cos->nurb_list);
  MEM_freeN(cos);
}

static void curve_on_surf_list_free(ListBase *lb)
{
  if (lb == nullptr) {
    return;
  }
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>((*(lb))).items_mutable()) {
    CurveOnSurf * cos = &cos_ref;
    BLI_remlink(lb, cos);
    curve_on_surf_free_one(cos);
  }
  BLI_listbase_clear(lb);
}

static void curve_shared_edge_list_free(ListBase *lb)
{
  if (lb == nullptr) {
    return;
  }
    for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>((*(lb))).items_mutable()) {
    CurveSharedEdge * edge = &edge_ref;
    BLI_remlink(lb, edge);
    MEM_freeN(edge);
  }
  BLI_listbase_clear(lb);
}

static void curve_hist_step_free_one(CurveHistStep *step)
{
  if (step == nullptr) {
    return;
  }
    for (CurveHistInput &in_ref : listbase_typed<CurveHistInput>(step->inputs).items_mutable()) {
    CurveHistInput * in = &in_ref;
    BLI_remlink(&step->inputs, in);
    MEM_freeN(in);
  }
  BLI_freelistN(&step->refs);
  BLI_freelistN(&step->regions);
  BLI_freelistN(&step->sheet_array_instances);
  MEM_freeN(step);
}

static void curve_hist_list_free(ListBase *lb)
{
  if (lb == nullptr) {
    return;
  }
    for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>((*(lb))).items_mutable()) {
    CurveHistStep * step = &step_ref;
    BLI_remlink(lb, step);
    curve_hist_step_free_one(step);
  }
  BLI_listbase_clear(lb);
}

static void curve_on_surf_list_duplicate(ListBase *dst, const ListBase *src)
{
  BLI_listbase_clear(dst);
  if (src == nullptr) {
    return;
  }
    for (const CurveOnSurf &src_cos_ref : listbase_typed<const CurveOnSurf>((*(src)))) {
    const CurveOnSurf * src_cos = &src_cos_ref;
    CurveOnSurf *cos = MEM_callocN<CurveOnSurf>("CurveOnSurf");
    *cos = *src_cos;
    cos->next = nullptr;
    cos->prev = nullptr;
    cos->disp_co = nullptr;
    cos->disp_count = 0;
    BLI_listbase_clear(&cos->nurb_list);
    BKE_nurbList_duplicate(&cos->nurb_list, &src_cos->nurb_list);
    BLI_addtail(dst, cos);
  }
}

static void curve_shared_edge_list_duplicate(ListBase *dst, const ListBase *src)
{
  BLI_listbase_clear(dst);
  if (src == nullptr) {
    return;
  }
    for (const CurveSharedEdge &src_edge_ref : listbase_typed<const CurveSharedEdge>((*(src)))) {
    const CurveSharedEdge * src_edge = &src_edge_ref;
    CurveSharedEdge *edge = MEM_callocN<CurveSharedEdge>("CurveSharedEdge");
    *edge = *src_edge;
    edge->next = nullptr;
    edge->prev = nullptr;
    BLI_addtail(dst, edge);
  }
}

void BKE_curve_sheet_curve_free(CurveSheetCurve *curve)
{
  BKE_nurbList_free(&curve->geometry);
  MEM_SAFE_FREE(curve->co);
  MEM_SAFE_FREE(curve->uv_a);
  MEM_SAFE_FREE(curve->uv_b);
  MEM_freeN(curve);
}

void BKE_curve_sheet_swap(Curve *a, Curve *b)
{
  std::swap(a->nurb, b->nurb);
  std::swap(a->curves_on_surf, b->curves_on_surf);
  std::swap(a->shared_edges, b->shared_edges);
  std::swap(a->sheet_faces, b->sheet_faces);
  std::swap(a->sheet_loops, b->sheet_loops);
  std::swap(a->sheet_edges, b->sheet_edges);
  std::swap(a->sheet_verts, b->sheet_verts);
  std::swap(a->sheet_curves, b->sheet_curves);
  std::swap(a->sheet_carriers, b->sheet_carriers);
  std::swap(a->sheet_tags, b->sheet_tags);
  std::swap(a->sheet_tol, b->sheet_tol);
  std::swap(a->sheet_kind, b->sheet_kind);
  std::swap(a->sheet_next_id, b->sheet_next_id);
  std::swap(a->sheet_flag, b->sheet_flag);
  std::swap(a->actnu, b->actnu);
  std::swap(a->actvert, b->actvert);
}

static void curve_sheet_curves_free(ListBase *curves)
{
  for (CurveSheetCurve &curve_ref : listbase_typed<CurveSheetCurve>(*curves).items_mutable()) {
    CurveSheetCurve *curve = &curve_ref;
    BLI_remlink(curves, curve);
    BKE_curve_sheet_curve_free(curve);
  }
  BLI_listbase_clear(curves);
}

static void curve_sheet_list_free(ListBase *faces, ListBase *loops, ListBase *edges, ListBase *verts)
{
  if (verts != nullptr) {
    for (CurveSheetVertex &vert_ref : listbase_typed<CurveSheetVertex>(*verts).items_mutable()) {
      CurveSheetVertex *vert = &vert_ref;
      BLI_remlink(verts, vert);
      MEM_freeN(vert);
    }
    BLI_listbase_clear(verts);
  }
  if (edges != nullptr) {
    for (CurveSheetEdge &edge_ref : listbase_typed<CurveSheetEdge>(*edges).items_mutable()) {
      CurveSheetEdge *edge = &edge_ref;
      BLI_remlink(edges, edge);
      MEM_freeN(edge);
    }
    BLI_listbase_clear(edges);
  }
  if (loops != nullptr) {
    for (CurveSheetLoop &loop_ref : listbase_typed<CurveSheetLoop>(*loops).items_mutable()) {
      CurveSheetLoop *loop = &loop_ref;
      BLI_remlink(loops, loop);
      MEM_freeN(loop);
    }
    BLI_listbase_clear(loops);
  }
  if (faces != nullptr) {
    for (CurveSheetFace &face_ref : listbase_typed<CurveSheetFace>(*faces).items_mutable()) {
      CurveSheetFace *face = &face_ref;
      BLI_remlink(faces, face);
      MEM_freeN(face);
    }
    BLI_listbase_clear(faces);
  }
}

void BKE_curve_sheet_clear(Curve *cu)
{
  curve_sheet_list_free(&cu->sheet_faces, &cu->sheet_loops, &cu->sheet_edges, &cu->sheet_verts);
  curve_sheet_curves_free(&cu->sheet_curves);
  BLI_freelistN(&cu->sheet_carriers);
  BLI_freelistN(&cu->sheet_tags);
  cu->sheet_flag = 0;
}

void BKE_curve_sheet_fill_types(Curve *cu)
{
  for (CurveSheetVertex &vert : cu->sheet_verts) {
    if (vert.p[0] == 0.0 && vert.p[1] == 0.0 && vert.p[2] == 0.0) {
      copy_v3db_v3fl(vert.p, vert.co);
    }
  }
  if (cu->sheet_next_id <= 0) {
    cu->sheet_next_id = 1;
  }
  auto carrier_by_id = [&](const int id) -> CurveSheetCarrier * {
    for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
      if (id != 0 && carrier.carrier_id == id) {
        return &carrier;
      }
    }
    return nullptr;
  };
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (carrier_by_id(face.carrier_id) == nullptr) {
      CurveSheetCarrier *found = nullptr;
      for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
        if (carrier.nu_index == face.nu_index) {
          found = &carrier;
          break;
        }
      }
      if (found == nullptr) {
        found = MEM_callocN<CurveSheetCarrier>("CurveSheetCarrier");
        found->carrier_id = cu->sheet_next_id++;
        found->nu_index = face.nu_index;
        found->kind = CU_SHEET_CARRIER_UNKNOWN;
        BLI_addtail(&cu->sheet_carriers, found);
      }
      face.carrier_id = found->carrier_id;
    }
    if (face.sense == 0) {
      const Nurb *nu = static_cast<const Nurb *>(BLI_findlink(&cu->nurb, face.nu_index));
      face.sense = (nu != nullptr && (nu->flag & CU_NURB_FACE_REVERSED)) ? -1 : 1;
    }
  }
}

/** A depsgraph worker reads these lists while a file is opening. A saved next
 * pointer that did not survive readfile must stop the walk instead of faulting. */
static bool curve_block_readable(const void *ptr, const size_t bytes)
{
  if (ptr == nullptr || bytes == 0) {
    return false;
  }
#ifdef _WIN32
  MEMORY_BASIC_INFORMATION info{};
  if (VirtualQuery(ptr, &info, sizeof(info)) == 0) {
    return false;
  }
  if (info.State != MEM_COMMIT || (info.Protect & PAGE_GUARD) != 0) {
    return false;
  }
  const DWORD prot = info.Protect & 0xff;
  const bool readable = prot == PAGE_READONLY || prot == PAGE_READWRITE || prot == PAGE_WRITECOPY ||
                         prot == PAGE_EXECUTE_READ || prot == PAGE_EXECUTE_READWRITE ||
                         prot == PAGE_EXECUTE_WRITECOPY;
  if (!readable) {
    return false;
  }
  const uintptr_t begin = reinterpret_cast<uintptr_t>(ptr);
  const uintptr_t region_end = reinterpret_cast<uintptr_t>(info.BaseAddress) + info.RegionSize;
  return begin + bytes <= region_end;
#else
  UNUSED_VARS(bytes);
  return true;
#endif
}

template<typename T> static void curve_sheet_nodes_duplicate(ListBase &dst, const ListBase &src)
{
  BLI_listbase_clear(&dst);
  const T *node = static_cast<const T *>(src.first_);
  int guard = 0;
  while (node != nullptr && guard++ < 1000000) {
    if (!curve_block_readable(node, sizeof(T))) {
      break;
    }
    const T *next = node->next;
    T *copy = MEM_callocN<T>("CurveSheetCopy");
    *copy = *node;
    copy->next = nullptr;
    copy->prev = nullptr;
    BLI_addtail(&dst, copy);
    if (next == node) {
      break;
    }
    node = next;
  }
}

static void curve_sheet_list_duplicate(Curve *dst, const Curve *src)
{
  if (src == nullptr) {
    BLI_listbase_clear(&dst->sheet_faces);
    BLI_listbase_clear(&dst->sheet_loops);
    BLI_listbase_clear(&dst->sheet_edges);
    BLI_listbase_clear(&dst->sheet_verts);
    BLI_listbase_clear(&dst->sheet_curves);
    BLI_listbase_clear(&dst->sheet_carriers);
    BLI_listbase_clear(&dst->sheet_tags);
    return;
  }
  curve_sheet_nodes_duplicate<CurveSheetFace>(dst->sheet_faces, src->sheet_faces);
  curve_sheet_nodes_duplicate<CurveSheetLoop>(dst->sheet_loops, src->sheet_loops);
  curve_sheet_nodes_duplicate<CurveSheetEdge>(dst->sheet_edges, src->sheet_edges);
  curve_sheet_nodes_duplicate<CurveSheetVertex>(dst->sheet_verts, src->sheet_verts);
  curve_sheet_nodes_duplicate<CurveSheetCurve>(dst->sheet_curves, src->sheet_curves);
  curve_sheet_nodes_duplicate<CurveSheetCarrier>(dst->sheet_carriers, src->sheet_carriers);
  curve_sheet_nodes_duplicate<CurveSheetTag>(dst->sheet_tags, src->sheet_tags);
  for (CurveSheetCurve &curve : listbase_typed<CurveSheetCurve>(dst->sheet_curves)) {
    const ListBaseT<Nurb> geometry = curve.geometry;
    curve.geometry = {nullptr, nullptr};
    BKE_nurbList_duplicate(&curve.geometry, &geometry);
    const size_t n = size_t(std::max(curve.co_num, 0));
    curve.co = (curve.co && n) ? static_cast<float *>(MEM_dupallocN(curve.co)) : nullptr;
    curve.uv_a = (curve.uv_a && n) ? static_cast<float *>(MEM_dupallocN(curve.uv_a)) : nullptr;
    curve.uv_b = (curve.uv_b && n) ? static_cast<float *>(MEM_dupallocN(curve.uv_b)) : nullptr;
  }
}

static void curve_hist_list_duplicate(ListBase *dst, const ListBase *src)
{
  BLI_listbase_clear(dst);
  if (src == nullptr) {
    return;
  }
    for (const CurveHistStep &src_step_ref : listbase_typed<const CurveHistStep>((*(src)))) {
    const CurveHistStep * src_step = &src_step_ref;
    CurveHistStep *step = MEM_callocN<CurveHistStep>("CurveHistStep");
    *step = *src_step;
    step->next = nullptr;
    step->prev = nullptr;
    BLI_listbase_clear(&step->inputs);
    BLI_listbase_clear(&step->refs);
    /* Duplicating an Array seed starts a new group; its outputs belong only to the original. */
    BLI_listbase_clear(&step->sheet_array_instances);
    for (const CurveHistRef &src_ref : listbase_typed<const CurveHistRef>(src_step->refs)) {
      CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
      *ref = src_ref;
      ref->next = nullptr;
      ref->prev = nullptr;
      BLI_addtail(&step->refs, ref);
    }
    BLI_listbase_clear(&step->regions);
    for (const CurveHistRegion &src_region :
         listbase_typed<const CurveHistRegion>(src_step->regions))
    {
      CurveHistRegion *region = MEM_callocN<CurveHistRegion>("CurveHistRegion");
      *region = src_region;
      region->next = nullptr;
      region->prev = nullptr;
      BLI_addtail(&step->regions, region);
    }
        for (const CurveHistInput &src_in_ref : listbase_typed<const CurveHistInput>(src_step->inputs)) {
      const CurveHistInput * src_in = &src_in_ref;
      CurveHistInput *in = MEM_callocN<CurveHistInput>("CurveHistInput");
      *in = *src_in;
      in->next = nullptr;
      in->prev = nullptr;
      BLI_addtail(&step->inputs, in);
    }
    BLI_addtail(dst, step);
  }
}

static void curve_init_data(ID *id)
{
  Curve *curve = id_cast<Curve *>(id);

  const Curve struct_src{};
  BLI_assert(MEMCMP_STRUCT_AFTER_IS_ZERO_OR_EQUAL(curve, &struct_src, id));
  MEMCPY_STRUCT_AFTER(curve, &struct_src, id);
}

static void curve_copy_data(Main *bmain,
                            std::optional<Library *> owner_library,
                            ID *id_dst,
                            const ID *id_src,
                            const int flag)
{
  Curve *curve_dst = id_cast<Curve *>(id_dst);
  const Curve *curve_src = id_cast<const Curve *>(id_src);

  curve_dst->nurb.clear_no_delete();
  BKE_nurbList_duplicate(&(curve_dst->nurb), &(curve_src->nurb));

  curve_dst->mat = MEM_dupalloc(curve_src->mat);

  curve_dst->str = MEM_dupalloc(curve_src->str);
  curve_dst->strinfo = MEM_dupalloc(curve_src->strinfo);
  curve_dst->tb = MEM_dupalloc(curve_src->tb);
  curve_dst->batch_cache = nullptr;

  curve_dst->bevel_profile = BKE_curveprofile_copy(curve_src->bevel_profile);

  if (curve_src->key && (flag & LIB_ID_COPY_SHAPEKEY)) {
    BKE_id_copy_in_lib(bmain,
                       owner_library,
                       &curve_src->key->id,
                       &curve_dst->id,
                       reinterpret_cast<ID **>(&curve_dst->key),
                       flag);
    /* It has one user, but its owner reference (added in #id_copy_libmanagement_cb)
     * is the real owner, remove the reference here, see: #159691. */
    if ((flag & LIB_ID_CREATE_NO_USER_REFCOUNT) == 0) {
      id_us_min(&curve_dst->key->id);
    }
  }

  curve_dst->editnurb = nullptr;
  curve_dst->editfont = nullptr;

  /* fillet_owner, fillet_ob_a and fillet_ob_b are weak links copied with the
   * Curve struct before this function runs. Trim owner_id is copied with each
   * NurbTrim in BKE_nurbList_duplicate.
   * The struct copy aliased these lists at the source. Duplicate them so each
   * Curve owns its curve-on-surface, shared edges, and history steps. */
  curve_on_surf_list_duplicate(&curve_dst->curves_on_surf, &curve_src->curves_on_surf);
  curve_shared_edge_list_duplicate(&curve_dst->shared_edges, &curve_src->shared_edges);
  curve_hist_list_duplicate(&curve_dst->hist_steps, &curve_src->hist_steps);
  curve_sheet_list_duplicate(curve_dst, curve_src);
}

static void curve_free_data(ID *id)
{
  Curve *curve = id_cast<Curve *>(id);

  BKE_curve_batch_cache_free(curve);

  BKE_nurbList_free(&curve->nurb);

  if (!curve->edit_data_from_original) {
    BKE_curve_editfont_free(curve);

    BKE_curve_editNurb_free(curve);
  }

  BKE_curveprofile_free(curve->bevel_profile);

  MEM_SAFE_DELETE(curve->mat);
  MEM_SAFE_DELETE(curve->str);
  MEM_SAFE_DELETE(curve->strinfo);
  MEM_SAFE_DELETE(curve->tb);
  curve_on_surf_list_free(&curve->curves_on_surf);
  curve_shared_edge_list_free(&curve->shared_edges);
  curve_hist_list_free(&curve->hist_steps);
  curve_sheet_list_free(
      &curve->sheet_faces, &curve->sheet_loops, &curve->sheet_edges, &curve->sheet_verts);
  curve_sheet_curves_free(&curve->sheet_curves);
  BLI_freelistN(&curve->sheet_carriers);
  BLI_freelistN(&curve->sheet_tags);

  /* Fillet parents are not owned. Drop the weak links before the ID is freed. */
  curve->fillet_ob_a = nullptr;
  curve->fillet_ob_b = nullptr;
  curve->fillet_owner = 0;
}

static void curve_foreach_id(ID *id, LibraryForeachIDData *data)
{
  Curve *curve = reinterpret_cast<Curve *>(id);

  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->bevobj, IDWALK_CB_NOP);
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->taperobj, IDWALK_CB_NOP);
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->textoncurve, IDWALK_CB_NOP);
  /* Weak links so deleting a parent clears the pointer instead of pinning it. */
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->fillet_ob_a, IDWALK_CB_NOP);
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->fillet_ob_b, IDWALK_CB_NOP);
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(curve->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, cos->host, IDWALK_CB_NOP);
  }
    for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>(curve->shared_edges)) {
    CurveSharedEdge * edge = &edge_ref;
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, edge->ob_a, IDWALK_CB_NOP);
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, edge->ob_b, IDWALK_CB_NOP);
  }
    for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(curve->hist_steps)) {
    CurveHistStep * step = &step_ref;
        for (CurveHistInput &in_ref : listbase_typed<CurveHistInput>(step->inputs)) {
      CurveHistInput * in = &in_ref;
      BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, in->ob, IDWALK_CB_NOP);
    }
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, step->out_surf, IDWALK_CB_NOP);
    for (CurveHistArrayInstance &instance : step->sheet_array_instances) {
      BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, instance.object, IDWALK_CB_NOP);
    }
  }
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->key, IDWALK_CB_USER);
  for (int i = 0; i < curve->totcol; i++) {
    BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->mat[i], IDWALK_CB_USER);
  }
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->vfont, IDWALK_CB_USER);
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->vfontb, IDWALK_CB_USER);
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->vfonti, IDWALK_CB_USER);
  BKE_LIB_FOREACHID_PROCESS_IDSUPER(data, curve->vfontbi, IDWALK_CB_USER);
}

static void curve_blend_write(BlendWriter *writer, ID *id, const void *id_address)
{
  Curve *cu = id_cast<Curve *>(id);

  /* Clean up, important in undo case to reduce false detection of changed datablocks. */
  cu->editnurb = nullptr;
  cu->editfont = nullptr;
  cu->batch_cache = nullptr;

  /* write LibData */
  writer->write_id_struct(id_address, cu);
  BKE_id_blend_write(writer, &cu->id);

  /* direct data */
  writer->write_pointer_array(cu->totcol, cu->mat);

  if (cu->ob_type == OB_FONT) {
    writer->write_string(cu->str);
    writer->write_struct_array(cu->len_char32 + 1, cu->strinfo);
    writer->write_struct_array(cu->totbox, cu->tb);
  }
  else {
    /* is also the order of reading */
    for (Nurb &nu : cu->nurb) {
      writer->write_struct(&nu);
    }
    for (Nurb &nu : cu->nurb) {
      if (nu.type == CU_BEZIER) {
        writer->write_struct_array(nu.pntsu, nu.bezt);
      }
      else {
        writer->write_struct_array(nu.pntsu * nu.pntsv, nu.bp);
        if (nu.knotsu) {
          writer->write_float_array(KNOTSU(&nu), nu.knotsu);
        }
        if (nu.knotsv) {
          writer->write_float_array(KNOTSV(&nu), nu.knotsv);
        }
      }
    }
    /* Trim loops are not part of the Nurb struct payload. Undo memfiles restore
     * raw pointers, so the loops and their curves must be written explicitly. */
        for (Nurb &nu_ref : listbase_typed<Nurb>(cu->nurb)) {
      Nurb * nu = &nu_ref;
            for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims)) {
        NurbTrim * nt = &nt_ref;
        /* owner_id is an int on NurbTrim. Zero is legacy or unowned. */
        writer->write_struct(nt);
                for (Nurb &trim_nu_ref : listbase_typed<Nurb>(nt->nurb_list)) {
          Nurb * trim_nu = &trim_nu_ref;
          writer->write_struct(trim_nu);
          if (trim_nu->type == CU_BEZIER) {
            writer->write_struct_array(trim_nu->pntsu, trim_nu->bezt);
          }
          else if (trim_nu->bp != nullptr) {
            const int trim_points = trim_nu->pntsu * std::max(int(trim_nu->pntsv), 1);
            writer->write_struct_array(trim_points, trim_nu->bp);
            if (trim_nu->knotsu) {
              writer->write_float_array(KNOTSU(trim_nu), trim_nu->knotsu);
            }
            if (trim_nu->knotsv) {
              writer->write_float_array(KNOTSV(trim_nu), trim_nu->knotsv);
            }
          }
        }
      }
    }
  }

  /* Curve-on-surface, shared edges, and history. Written for every curve type.
   * Object pointers inside these blocks are relinked by curve_foreach_id. */
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    float *disp = cos->disp_co;
    const int disp_count = cos->disp_count;
    cos->disp_co = nullptr;
    cos->disp_count = 0;
    writer->write_struct(cos);
    cos->disp_co = disp;
    cos->disp_count = disp_count;
        for (Nurb &uv_nu_ref : listbase_typed<Nurb>(cos->nurb_list)) {
      Nurb * uv_nu = &uv_nu_ref;
      writer->write_struct(uv_nu);
      if (uv_nu->type == CU_BEZIER) {
        writer->write_struct_array(uv_nu->pntsu, uv_nu->bezt);
      }
      else if (uv_nu->bp != nullptr) {
        const int uv_points = uv_nu->pntsu * std::max(int(uv_nu->pntsv), 1);
        writer->write_struct_array(uv_points, uv_nu->bp);
        if (uv_nu->knotsu) {
          writer->write_float_array(KNOTSU(uv_nu), uv_nu->knotsu);
        }
        if (uv_nu->knotsv) {
          writer->write_float_array(KNOTSV(uv_nu), uv_nu->knotsv);
        }
      }
    }
  }
    for (CurveSharedEdge &edge_ref : listbase_typed<CurveSharedEdge>(cu->shared_edges)) {
    CurveSharedEdge * edge = &edge_ref;
    writer->write_struct(edge);
  }
  for (CurveSheetFace &face_ref : listbase_typed<CurveSheetFace>(cu->sheet_faces)) {
    writer->write_struct(&face_ref);
  }
  for (CurveSheetLoop &loop_ref : listbase_typed<CurveSheetLoop>(cu->sheet_loops)) {
    writer->write_struct(&loop_ref);
  }
  for (CurveSheetEdge &edge_ref : listbase_typed<CurveSheetEdge>(cu->sheet_edges)) {
    writer->write_struct(&edge_ref);
  }
  for (CurveSheetVertex &vert_ref : listbase_typed<CurveSheetVertex>(cu->sheet_verts)) {
    writer->write_struct(&vert_ref);
  }
  for (CurveSheetCarrier &carrier_ref : listbase_typed<CurveSheetCarrier>(cu->sheet_carriers)) {
    writer->write_struct(&carrier_ref);
  }
  for (CurveSheetTag &tag_ref : listbase_typed<CurveSheetTag>(cu->sheet_tags)) {
    writer->write_struct(&tag_ref);
  }
  for (CurveSheetCurve &curve_ref : listbase_typed<CurveSheetCurve>(cu->sheet_curves)) {
    writer->write_struct(&curve_ref);
    for (const Nurb &nu : curve_ref.geometry) {
      writer->write_struct(&nu);
      writer->write_struct_array(nu.pntsu, nu.bp);
      if (nu.knotsu != nullptr) {
        writer->write_float_array(KNOTSU(&nu), nu.knotsu);
      }
    }
    if (curve_ref.co_num > 0) {
      if (curve_ref.co) {
        writer->write_float_array(curve_ref.co_num * 3, curve_ref.co);
      }
      if (curve_ref.uv_a) {
        writer->write_float_array(curve_ref.co_num * 2, curve_ref.uv_a);
      }
      if (curve_ref.uv_b) {
        writer->write_float_array(curve_ref.co_num * 2, curve_ref.uv_b);
      }
    }
  }
    for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(cu->hist_steps)) {
    CurveHistStep * step = &step_ref;
    writer->write_struct(step);
        for (CurveHistInput &in_ref : listbase_typed<CurveHistInput>(step->inputs)) {
      CurveHistInput * in = &in_ref;
      writer->write_struct(in);
    }
    for (CurveHistRef &ref_ref : listbase_typed<CurveHistRef>(step->refs)) {
      writer->write_struct(&ref_ref);
    }
    for (CurveHistRegion &region : listbase_typed<CurveHistRegion>(step->regions)) {
      writer->write_struct(&region);
    }
    for (CurveHistArrayInstance &instance : step->sheet_array_instances) {
      writer->write_struct(&instance);
    }
  }

  if (cu->bevel_profile != nullptr) {
    BKE_curveprofile_blend_write(writer, cu->bevel_profile);
  }
}

static void curve_blend_read_data(BlendDataReader *reader, ID *id)
{
  Curve *cu = id_cast<Curve *>(id);

  BLO_read_string(reader, &cu->str);

  /* Old files don't have `cu->len_char32` set. */
  if ((cu->len_char32 == 0) && (cu->str != nullptr) && (cu->str[0] != '\0')) {
    size_t len_bytes;
    size_t len_char32 = BLI_strlen_utf8_ex(cu->str, &len_bytes);
    cu->len_char32 = len_char32;
  }
  /* Protect against integer overflow vulnerability. */
  CLAMP(cu->len_char32, 0, INT_MAX - 4);

  BLO_read_pointer_array_and_validate_size(reader, &cu->mat, &cu->totcol);

  if (!BLO_read_array(reader, &cu->strinfo, cu->len_char32 + 1)) {
    cu->len_char32 = 0;
  }
  BLO_read_array_and_validate_size(reader, &cu->tb, &cu->totbox);

  /* WARNING: for old files `cu->ob_type` won't be initialized,
   * versioning detects fonts based on `cu->vfont` (which won't have run yet)
   * so do the same here. */
  const bool is_font = cu->ob_type ? (cu->ob_type == OB_FONT) : (cu->vfont != nullptr);
  const bool is_sketch = BKE_sketch_id_has(&cu->id);

  if (is_font == false) {
    BLO_read_struct_list(reader, Nurb, &(cu->nurb));
  }
  else {
    cu->nurb.first_ = cu->nurb.last_ = nullptr;

    if (cu->str == nullptr) [[unlikely]] {
      cu->len_char32 = 0;
      cu->str = MEM_new_array_zeroed<char>(cu->len_char32 + 1, "str new");
    }
    if (cu->strinfo == nullptr) [[unlikely]] {
      cu->strinfo = MEM_new_array<CharInfo>(cu->len_char32 + 1, "strinfo new");
    }

    TextBox *tb = MEM_new_array<TextBox>(MAXTEXTBOX, "TextBoxread");
    if (cu->tb) {
      memcpy(tb, cu->tb, cu->totbox * sizeof(TextBox));
      MEM_delete(cu->tb);
      cu->tb = tb;
    }
    else {
      cu->totbox = 1;
      cu->actbox = 1;
      cu->tb = tb;
      cu->tb[0].w = cu->linewidth;
    }
    if (cu->wordspace == 0.0f) {
      cu->wordspace = 1.0f;
    }
  }

  cu->editnurb = nullptr;
  cu->editfont = nullptr;
  cu->batch_cache = nullptr;

  for (Nurb &nu : cu->nurb) {
    /* Only read the arrays that were written, so we don't get errors due
     * to mismatched size. Checking nu.type to find the right arrays to read
     * here is tricky as it is affected by versioning. */
    bool ok = true;
    if (nu.bezt) {
      ok &= BLO_read_array(reader, &nu.bezt, nu.pntsu);
    }
    if (nu.bp) {
      ok &= BLO_read_array(reader, &nu.bp, nu.pntsu, nu.pntsv);
    }
    if (nu.knotsu) {
      ok &= BLO_read_array(reader, &nu.knotsu, KNOTSU(&nu));
    }
    if (nu.knotsv) {
      ok &= BLO_read_array(reader, &nu.knotsv, KNOTSV(&nu));
    }
    if (!ok) {
      nu.pntsu = 0;
      nu.pntsv = 0;
    }
    /* Runtime only. The bytes restored from the file are not allocations. */
    nu.UV_verts = nullptr;
    nu.UV_idxs = nullptr;
    nu.UV_verts_count = 0;
    nu.UV_tri_count = 0;
    nu.editknot = nullptr;
    BLO_read_struct_list(reader, NurbTrim, &nu.trims);
        for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu.trims)) {
      NurbTrim * nt = &nt_ref;
      nt->parent_nurb = &nu;
      BLO_read_struct_list(reader, Nurb, &nt->nurb_list);
            for (Nurb &trim_nu_ref : listbase_typed<Nurb>(nt->nurb_list)) {
        Nurb * trim_nu = &trim_nu_ref;
        BLO_read_array(reader, &trim_nu->bezt, trim_nu->pntsu);
        const int trim_points = trim_nu->pntsu * std::max(int(trim_nu->pntsv), 1);
        BLO_read_array(reader, &trim_nu->bp, trim_points);
        BLO_read_array(reader, &trim_nu->knotsu, KNOTSU(trim_nu));
        BLO_read_array(reader, &trim_nu->knotsv, KNOTSV(trim_nu));
        trim_nu->UV_verts = nullptr;
        trim_nu->UV_idxs = nullptr;
        trim_nu->UV_verts_count = 0;
        trim_nu->UV_tri_count = 0;
        trim_nu->editknot = nullptr;
        trim_nu->trims.first_ = nullptr;
        trim_nu->trims.last_ = nullptr;
      }
    }
    /* A sketch numbers its chains in `charidx`: construction history finds its profiles by it. */
    if (is_font == false && !is_sketch) {
      nu.charidx = 0;
    }
  }
  cu->texspace_flag &= ~CU_TEXSPACE_FLAG_AUTO_EVALUATED;

  BLO_read_struct_list(reader, CurveOnSurf, &cu->curves_on_surf);
    for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf)) {
    CurveOnSurf * cos = &cos_ref;
    cos->disp_co = nullptr;
    cos->disp_count = 0;
    BLO_read_struct_list(reader, Nurb, &cos->nurb_list);
        for (Nurb &uv_nu_ref : listbase_typed<Nurb>(cos->nurb_list)) {
      Nurb * uv_nu = &uv_nu_ref;
      BLO_read_array(reader, &uv_nu->bezt, uv_nu->pntsu);
      const int uv_points = uv_nu->pntsu * std::max(int(uv_nu->pntsv), 1);
      BLO_read_array(reader, &uv_nu->bp, uv_points);
      BLO_read_array(reader, &uv_nu->knotsu, KNOTSU(uv_nu));
      BLO_read_array(reader, &uv_nu->knotsv, KNOTSV(uv_nu));
      uv_nu->UV_verts = nullptr;
      uv_nu->UV_idxs = nullptr;
      uv_nu->UV_verts_count = 0;
      uv_nu->UV_tri_count = 0;
      uv_nu->editknot = nullptr;
      uv_nu->trims.first_ = nullptr;
      uv_nu->trims.last_ = nullptr;
    }
  }
  BLO_read_struct_list(reader, CurveSharedEdge, &cu->shared_edges);
  BLO_read_struct_list(reader, CurveSheetFace, &cu->sheet_faces);
  BLO_read_struct_list(reader, CurveSheetLoop, &cu->sheet_loops);
  BLO_read_struct_list(reader, CurveSheetEdge, &cu->sheet_edges);
  BLO_read_struct_list(reader, CurveSheetVertex, &cu->sheet_verts);
  BLO_read_struct_list(reader, CurveSheetCurve, &cu->sheet_curves);
  BLO_read_struct_list(reader, CurveSheetCarrier, &cu->sheet_carriers);
  BLO_read_struct_list(reader, CurveSheetTag, &cu->sheet_tags);
  for (CurveSheetCurve &curve_ref : listbase_typed<CurveSheetCurve>(cu->sheet_curves)) {
    BLO_read_struct_list(reader, Nurb, &curve_ref.geometry);
    for (Nurb &nu : curve_ref.geometry) {
      BLO_read_array(reader, &nu.bp, nu.pntsu);
      BLO_read_array(reader, &nu.knotsu, KNOTSU(&nu));
      nu.bezt = nullptr;
      nu.knotsv = nullptr;
      nu.editknot = nullptr;
      nu.UV_verts = nullptr;
      nu.UV_idxs = nullptr;
      nu.UV_verts_count = nu.UV_tri_count = 0;
      nu.trims = {nullptr, nullptr};
    }
    const int n = std::max(curve_ref.co_num, 0);
    if (!BLO_read_array(reader, &curve_ref.co, n * 3)) {
      curve_ref.co = nullptr;
    }
    if (!BLO_read_array(reader, &curve_ref.uv_a, n * 2)) {
      curve_ref.uv_a = nullptr;
    }
    if (!BLO_read_array(reader, &curve_ref.uv_b, n * 2)) {
      curve_ref.uv_b = nullptr;
    }
    curve_ref._pad_ptr = nullptr;
    if (curve_ref.co == nullptr) {
      curve_ref.co_num = 0;
    }
  }
  /* Files from before the types were stored: one UNKNOWN carrier per surface, the face
   * orientation from the surface flag, vertex positions from the drawn ones. */
  BKE_curve_sheet_fill_types(cu);
  BLO_read_struct_list(reader, CurveHistStep, &cu->hist_steps);
  for (CurveHistStep &step_ref : listbase_typed<CurveHistStep>(cu->hist_steps)) {
    CurveHistStep *step = &step_ref;
    BLO_read_struct_list(reader, CurveHistInput, &step->inputs);
    BLO_read_struct_list(reader, CurveHistRef, &step->refs);
    BLO_read_struct_list(reader, CurveHistRegion, &step->regions);
    BLO_read_struct_list(reader, CurveHistArrayInstance, &step->sheet_array_instances);
    if (step->type == CU_HIST_SHEET_ARRAY && step->sheet_array_index_version == 0) {
      /* Older bidirectional arrays interleaved the two sides as 1, 2, 3, 4. Convert while
       * loading, before users can change the mode or parameters in the history panel. */
      if (step->sheet_array_mode == CU_SHEET_ARRAY_LINEAR &&
          (step->sheet_array_flag & CU_SHEET_ARRAY_BIDIRECTIONAL) != 0)
      {
        for (CurveHistArrayInstance &instance : step->sheet_array_instances) {
          if (instance.index > 0) {
            instance.index = (instance.index & 1) ? (instance.index + 1) / 2 :
                                                    -(instance.index / 2);
          }
        }
      }
      step->sheet_array_index_version = 1;
    }
  }

  BLO_read_struct(reader, CurveProfile, &cu->bevel_profile);
  if (cu->bevel_profile != nullptr) {
    BKE_curveprofile_blend_read(reader, cu->bevel_profile);
  }
}

IDTypeInfo IDType_ID_CU_LEGACY = {
    .id_code = Curve::id_type,
    .id_filter = FILTER_ID_CU_LEGACY,
    .dependencies_id_types = FILTER_ID_OB | FILTER_ID_MA | FILTER_ID_VF | FILTER_ID_KE,
    .main_listbase_index = INDEX_ID_CU_LEGACY,
    .struct_size = sizeof(Curve),
    .name = "Curve",
    .name_plural = N_("curves"),
    .translation_context = BLT_I18NCONTEXT_ID_CURVE_LEGACY,
    .flags = IDTYPE_FLAGS_APPEND_IS_REUSABLE,
    .asset_type_info = nullptr,

    .init_data = curve_init_data,
    .copy_data = curve_copy_data,
    .free_data = curve_free_data,
    .sanitize_data = nullptr,
    .make_local = nullptr,
    .foreach_id = curve_foreach_id,
    .foreach_cache = nullptr,
    .foreach_path = nullptr,
    .foreach_working_space_color = nullptr,
    .foreach_asset_weak_reference = nullptr,
    .owner_pointer_get = nullptr,
    .foreach_embedded_id = nullptr,

    .blend_write = curve_blend_write,
    .blend_read_data = curve_blend_read_data,
    .blend_read_after_liblink = nullptr,

    .blend_read_undo_preserve = nullptr,

    .lib_override_apply_post = nullptr,
};

void BKE_curve_editfont_free(Curve *cu)
{
  if (cu->editfont) {
    EditFont *ef = cu->editfont;

    if (ef->textbuf) {
      MEM_delete(ef->textbuf);
    }
    if (ef->textbufinfo) {
      MEM_delete(ef->textbufinfo);
    }
    if (ef->selboxes) {
      MEM_delete(ef->selboxes);
    }

    MEM_delete(ef);
    cu->editfont = nullptr;
  }
}

static void curve_editNurb_keyIndex_cv_free_cb(CVKeyIndex *index)
{
  MEM_delete(index);
}

void BKE_curve_editNurb_keyIndex_delCV(CVKeyIndexMap *keyindex, const void *cv)
{
  BLI_assert(keyindex != nullptr);
  if (CVKeyIndex *index = keyindex->pop_default(cv, nullptr)) {
    curve_editNurb_keyIndex_cv_free_cb(index);
  }
}

void BKE_curve_editNurb_keyIndex_free(CVKeyIndexMap **keyindex)
{
  if (!(*keyindex)) {
    return;
  }
  for (CVKeyIndex *index : (*keyindex)->values()) {
    curve_editNurb_keyIndex_cv_free_cb(index);
  }
  MEM_delete(*keyindex);
  *keyindex = nullptr;
}

void BKE_curve_editNurb_free(Curve *cu)
{
  if (cu->editnurb) {
    BKE_nurbList_free(&cu->editnurb->nurbs);
    BKE_curve_editNurb_keyIndex_free(&cu->editnurb->keyindex);
    MEM_delete(cu->editnurb);
    cu->editnurb = nullptr;
  }
}

void BKE_curve_init(Curve *cu, const ObjectType curve_type)
{
  curve_init_data(&cu->id);

  cu->ob_type = curve_type;

  if (cu->ob_type == OB_FONT) {
    cu->flag |= CU_FRONT | CU_BACK;
    cu->fill_solver = CU_FILL_SOLVER_CDT;
    cu->fill_rule = CU_FILL_RULE_NONZERO;
    cu->vfont = cu->vfontb = cu->vfonti = cu->vfontbi = BKE_vfont_builtin_ensure();
    cu->vfont->id.us += 4;

    const char *str = DATA_("Text");
    size_t len_bytes;
    size_t len_char32 = BLI_strlen_utf8_ex(str, &len_bytes);

    cu->str = MEM_new_array_uninitialized<char>(len_bytes + 1, "str");
    memcpy(cu->str, str, len_bytes + 1);
    BLI_assert(cu->str[len_bytes] == '\0');

    cu->len = len_bytes;
    cu->len_char32 = cu->pos = len_char32;

    cu->strinfo = MEM_new_array<CharInfo>(len_char32 + 1, "strinfo new");

    cu->totbox = cu->actbox = 1;
    cu->tb = MEM_new_array<TextBox>(MAXTEXTBOX, "textbox");
    cu->tb[0].w = cu->tb[0].h = 0.0;
  }
  else if (cu->ob_type == OB_SURF) {
    cu->flag |= CU_3D;
    cu->resolu = 8;
    cu->resolv = 8;
  }
  cu->bevel_profile = nullptr;
  /* Initialize the offset to 1.0, to compensate for it being set to -1.0
   * in the property getter. */
  cu->offset = 1.0f;
}

Curve *BKE_curve_add(Main *bmain, const char *name, ObjectType type)
{
  Curve *cu;

  /* We cannot use #BKE_id_new here as we need some custom initialization code. */
  cu = static_cast<Curve *>(BKE_libblock_alloc(bmain, ID_CU_LEGACY, name, 0));

  BKE_curve_init(cu, type);

  return cu;
}

ListBaseT<Nurb> *BKE_curve_editNurbs_get(Curve *cu)
{
  if (cu->editnurb) {
    return &cu->editnurb->nurbs;
  }

  return nullptr;
}

const ListBaseT<Nurb> *BKE_curve_editNurbs_get_for_read(const Curve *cu)
{
  if (cu->editnurb) {
    return &cu->editnurb->nurbs;
  }

  return nullptr;
}

void BKE_curve_dimension_update(Curve *cu)
{
  ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(cu);
  bool is_2d = CU_IS_2D(cu);

  for (Nurb &nu : *nurbs) {
    if (is_2d) {
      BKE_nurb_project_2d(&nu);
    }

    /* since the handles are moved they need to be auto-located again */
    if (nu.type == CU_BEZIER) {
      BKE_nurb_handles_calc(&nu);
    }
  }
}

void BKE_curve_type_test(Object *ob, const bool dimension_update)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  ob->type = cu->ob_type;

  if (dimension_update) {
    if (ob->type == OB_CURVES_LEGACY) {
      if (CU_IS_2D(cu)) {
        BKE_curve_dimension_update(cu);
      }
    }
  }
}

void BKE_curve_texspace_calc(Curve *cu)
{
  if (cu->texspace_flag & CU_TEXSPACE_FLAG_AUTO) {
    std::optional<Bounds<float3>> bounds = BKE_curve_minmax(cu, true);
    if (!bounds) {
      bounds = Bounds<float3>{float3(-FLT_MAX), -float3(FLT_MAX)};
    }

    float texspace_location[3], texspace_size[3];
    mid_v3_v3v3(texspace_location, bounds->min, bounds->max);

    texspace_size[0] = (bounds->max[0] - bounds->min[0]) / 2.0f;
    texspace_size[1] = (bounds->max[1] - bounds->min[1]) / 2.0f;
    texspace_size[2] = (bounds->max[2] - bounds->min[2]) / 2.0f;

    for (int a = 0; a < 3; a++) {
      if (texspace_size[a] == 0.0f) {
        texspace_size[a] = 1.0f;
      }
      else if (texspace_size[a] > 0.0f && texspace_size[a] < 0.00001f) {
        texspace_size[a] = 0.00001f;
      }
      else if (texspace_size[a] < 0.0f && texspace_size[a] > -0.00001f) {
        texspace_size[a] = -0.00001f;
      }
    }

    copy_v3_v3(cu->texspace_location, texspace_location);
    copy_v3_v3(cu->texspace_size, texspace_size);

    cu->texspace_flag |= CU_TEXSPACE_FLAG_AUTO_EVALUATED;
  }
}

void BKE_curve_texspace_ensure(Curve *cu)
{
  if ((cu->texspace_flag & CU_TEXSPACE_FLAG_AUTO) &&
      (cu->texspace_flag & CU_TEXSPACE_FLAG_AUTO_EVALUATED) == 0)
  {
    BKE_curve_texspace_calc(cu);
  }
}

bool BKE_nurbList_index_get_co(ListBaseT<Nurb> *nurb, const int index, float r_co[3])
{
  int tot = 0;

  for (Nurb &nu : *nurb) {
    int tot_nu;
    if (nu.type == CU_BEZIER) {
      tot_nu = nu.pntsu;
      if (index - tot < tot_nu) {
        copy_v3_v3(r_co, nu.bezt[index - tot].vec[1]);
        return true;
      }
    }
    else {
      tot_nu = nu.pntsu * nu.pntsv;
      if (index - tot < tot_nu) {
        copy_v3_v3(r_co, nu.bp[index - tot].vec);
        return true;
      }
    }
    tot += tot_nu;
  }

  return false;
}

int BKE_nurbList_verts_count(const ListBaseT<Nurb> *nurb)
{
  int tot = 0;

  for (const Nurb &nu : *nurb) {
    if (nu.bezt) {
      tot += 3 * nu.pntsu;
    }
    else if (nu.bp) {
      tot += nu.pntsu * nu.pntsv;
    }
  }

  return tot;
}

int BKE_nurbList_verts_count_without_handles(const ListBaseT<Nurb> *nurb)
{
  int tot = 0;

  for (Nurb &nu : *nurb) {
    if (nu.bezt) {
      tot += nu.pntsu;
    }
    else if (nu.bp) {
      tot += nu.pntsu * nu.pntsv;
    }
  }

  return tot;
}

/* **************** NURBS ROUTINES ******************** */

void BKE_nurb_free(Nurb *nu)
{
  if (nu == nullptr) {
    return;
  }

  if (nu->bezt) {
    MEM_delete(nu->bezt);
  }
  nu->bezt = nullptr;
  if (nu->bp) {
    MEM_delete(nu->bp);
  }
  nu->bp = nullptr;
  if (nu->knotsu) {
    MEM_delete(nu->knotsu);
  }
  nu->knotsu = nullptr;
  if (nu->knotsv) {
    MEM_delete(nu->knotsv);
  }
  nu->knotsv = nullptr;

  for (NurbTrim *nt = static_cast<NurbTrim *>(nu->trims.first()); nt;) {
    NurbTrim *nt_to_free = nt;
    nt = nt->next;
    BKE_nurbTrim_free(nt_to_free);
  }

  if (nu->UV_verts) {
    MEM_delete(nu->UV_verts);
  }
  if (nu->UV_idxs) {
    MEM_delete(nu->UV_idxs);
  }
  if (nu->editknot) {
    BKE_nurbs_editKnot_destroy(nu);
  }

  MEM_delete(nu);
}

void BKE_nurbList_free(ListBaseT<Nurb> *lb)
{
  if (lb == nullptr) {
    return;
  }

  for (Nurb &nu : lb->items_mutable()) {
    BKE_nurb_free(&nu);
  }
  lb->clear_no_delete();
}

void BKE_nurbTrim_free(NurbTrim *nt) {
  BKE_nurbList_free(&nt->nurb_list);
  MEM_freeN(nt);
}

NurbTrim *BKE_nurbTrim_duplicate(NurbTrim *nt) {
  NurbTrim *ret = (NurbTrim*)MEM_callocN(sizeof(NurbTrim), "duplicateNurbTrim");
  BKE_nurbList_duplicate(&ret->nurb_list, &nt->nurb_list);
  ret->type = nt->type;
  ret->flag = nt->flag;
  ret->owner_id = nt->owner_id;
  ret->surf_curve_id = nt->surf_curve_id;
  return ret;
}

/**
 * UV polygon of a trim loop. Each curve is sampled `resolu` times per knot span,
 * starting on every knot, so the vertices of a polyline and the C0 corners of a
 * fitted loop are exact samples. Cyclic curves wrap their first `order - 1`
 * control points and end on their first sample, open curves end on their last
 * parameter.
 */
int BKE_nurbTrim_tess(NurbTrim *nt, float (**uv_out)[2])
{
  blender::Vector<blender::float2> pts;
  for (Nurb *nu = (Nurb *)nt->nurb_list.first(); nu; nu = nu->next) {
    if (nu->bp == nullptr || nu->knotsu == nullptr || nu->pntsu < 2 || nu->orderu < 2) {
      continue;
    }
    const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
    const int order = nu->orderu;
    const int wrap = cyclic ? order - 1 : 0;
    blender::Array<BPoint> bp(nu->pntsu + wrap);
    for (int i = 0; i < int(bp.size()); i++) {
      bp[i] = nu->bp[i % nu->pntsu];
    }
    float umin, umax;
    BKE_nurbs_domain(nu, &umin, &umax, nullptr, nullptr);
    const int steps = std::max(int(nu->resolu), 1);
    auto eval = [&](const float u) {
      BPoint pt;
      BKE_nurbs_curve_eval(u, nu->knotsu, int(bp.size()), order, bp.data(), 1, 0, &pt);
      pts.append(blender::float2(pt.vec[0], pt.vec[1]));
    };
    const int first = int(pts.size());
    const int nknots = int(bp.size()) + order;
    for (int k = order - 1; k < nknots - order; k++) {
      const float a = nu->knotsu[k];
      const float b = nu->knotsu[k + 1];
      if (!(b > a) || a < umin || b > umax) {
        continue;
      }
      for (int s = 0; s < steps; s++) {
        eval(a + (b - a) * float(s) / float(steps));
      }
    }
    if (cyclic) {
      if (int(pts.size()) > first) {
        pts.append(pts[first]);
      }
    }
    else {
      eval(umax);
    }
  }
  float(*uv)[2] = (float(*)[2])MEM_mallocN(sizeof(*uv) * std::max(int(pts.size()), 1),
                                            "BKE_nurbTrim_tess");
  for (const int i : pts.index_range()) {
    uv[i][0] = pts[i].x;
    uv[i][1] = pts[i].y;
  }
  *uv_out = uv;
  return int(pts.size());
}

void BKE_nurbTrim_update_data(NurbTrim *nt) {
  BKE_nurbs_cached_UV_mesh_clear((Nurb*)nt->parent_nurb, true);
}

void BKE_curve_on_surf_free(CurveOnSurf *cos)
{
  curve_on_surf_free_one(cos);
}

void BKE_curve_hist_step_free(CurveHistStep *step)
{
  curve_hist_step_free_one(step);
}

bool BKE_curve_on_surf_set_points(
    CurveOnSurf *cos, const float *uv_xy, int count, bool cyclic, short resolu)
{
  if (cos == nullptr || uv_xy == nullptr || count < 2 || (cyclic && count < 3)) {
    return false;
  }
  BKE_nurbList_free(&cos->nurb_list);
  Nurb *nu = MEM_callocN<Nurb>("CurveOnSurfNurb");
  nu->type = CU_NURBS;
  nu->pntsu = count;
  nu->pntsv = 1;
  nu->orderu = 2;
  nu->orderv = 1;
  nu->flagu = cyclic ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT;
  nu->resolu = (resolu > 0) ? resolu : 8;
  nu->resolv = 1;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(count), "CurveOnSurfPoints");
  for (int i = 0; i < count; i++) {
    nu->bp[i].vec[0] = uv_xy[i * 2 + 0];
    nu->bp[i].vec[1] = uv_xy[i * 2 + 1];
    nu->bp[i].vec[2] = 0.0f;
    nu->bp[i].vec[3] = 1.0f;
    nu->bp[i].f1 = SELECT;
    nu->bp[i].radius = 1.0f;
    nu->bp[i].weight = 1.0f;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr) {
    BKE_nurb_free(nu);
    return false;
  }
  BLI_addtail(&cos->nurb_list, nu);
  return true;
}

static int curve_on_surf_sample_one(const Nurb *nu, float *dst, int dst_max)
{
  if (nu == nullptr || nu->bp == nullptr || nu->pntsu < 1 || dst == nullptr || dst_max < 1) {
    return 0;
  }
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  if (nu->orderu <= 2 || nu->knotsu == nullptr) {
    const int n = std::min(nu->pntsu, dst_max);
    for (int i = 0; i < n; i++) {
      dst[i * 2 + 0] = nu->bp[i].vec[0];
      dst[i * 2 + 1] = nu->bp[i].vec[1];
    }
    return n;
  }
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 0.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  /* A cyclic curve is evaluated as the open spline over its control points with
   * the first `order - 1` repeated at the end, as #BKE_nurbTrim_tess does. */
  const int wrap = cyclic ? nu->orderu - 1 : 0;
  blender::Array<BPoint> bp(nu->pntsu + wrap);
  for (int i = 0; i < int(bp.size()); i++) {
    bp[i] = nu->bp[i % nu->pntsu];
  }
  const int samples = std::max(nu->pntsu * std::max(int(nu->resolu), 1), nu->pntsu);
  const int count = std::min(cyclic ? samples : samples + 1, dst_max);
  int n = 0;
  for (int i = 0; i < count; i++) {
    const float denom = float(std::max(cyclic ? samples : samples, 1));
    const float t = float(i) / denom;
    const float u = umin + t * (umax - umin);
    BPoint out{};
    BKE_nurbs_curve_eval(u, nu->knotsu, int(bp.size()), nu->orderu, bp.data(), 1, 0, &out);
    dst[n * 2 + 0] = out.vec[0];
    dst[n * 2 + 1] = out.vec[1];
    n++;
  }
  return n;
}

int BKE_curve_on_surf_sample_uv(const CurveOnSurf *cos, float **r_xy)
{
  if (r_xy != nullptr) {
    *r_xy = nullptr;
  }
  if (cos == nullptr || r_xy == nullptr) {
    return 0;
  }
  int total = 0;
    for (const Nurb &nu_ref : listbase_typed<const Nurb>(cos->nurb_list)) {
    const Nurb * nu = &nu_ref;
    if (nu->bp == nullptr || nu->pntsu < 1) {
      continue;
    }
    if (nu->orderu <= 2 || nu->knotsu == nullptr) {
      total += nu->pntsu;
    }
    else {
      const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
      const int samples = std::max(nu->pntsu * std::max(int(nu->resolu), 1), nu->pntsu);
      total += cyclic ? samples : samples + 1;
    }
  }
  if (total < 1) {
    return 0;
  }
  float *xy = MEM_malloc_arrayN<float>(size_t(total) * 2, "CurveOnSurfSample");
  int filled = 0;
    for (const Nurb &nu_ref : listbase_typed<const Nurb>(cos->nurb_list)) {
    const Nurb * nu = &nu_ref;
    filled += curve_on_surf_sample_one(nu, xy + filled * 2, total - filled);
  }
  *r_xy = xy;
  return filled;
}

void BKE_curve_on_surf_eval_display(const Nurb *host_nu, CurveOnSurf *cos)
{
  if (cos == nullptr) {
    return;
  }
  if (cos->disp_co != nullptr) {
    MEM_freeN(cos->disp_co);
    cos->disp_co = nullptr;
  }
  cos->disp_count = 0;
  if (host_nu == nullptr || host_nu->bp == nullptr || host_nu->knotsu == nullptr ||
      host_nu->knotsv == nullptr)
  {
    return;
  }
  float *uv = nullptr;
  const int n = BKE_curve_on_surf_sample_uv(cos, &uv);
  if (n < 1 || uv == nullptr) {
    return;
  }
  float *co = MEM_malloc_arrayN<float>(size_t(n) * 3, "CurveOnSurfDisp");
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(host_nu), &umin, &umax, &vmin, &vmax);
  const float du = umax - umin;
  const float dv = vmax - vmin;
  for (int i = 0; i < n; i++) {
    const float u = (fabsf(du) < 1.0e-8f) ? umin : umin + uv[i * 2 + 0] * du;
    const float v = (fabsf(dv) < 1.0e-8f) ? vmin : vmin + uv[i * 2 + 1] * dv;
    float p[3];
    BKE_nurb_eval_surface(host_nu, u, v, p, nullptr, nullptr, nullptr, nullptr, nullptr);
    copy_v3_v3(&co[i * 3], p);
  }
  MEM_freeN(uv);
  cos->disp_co = co;
  cos->disp_count = n;
}

Nurb *BKE_nurb_duplicate(const Nurb *nu)
{
  Nurb *newnu;
  int len;

  newnu = MEM_new<Nurb>("duplicateNurb");
  if (newnu == nullptr) {
    return nullptr;
  }
  *newnu = dna::shallow_copy(*nu);

  if (nu->bezt) {
    newnu->bezt = MEM_new_array_uninitialized<BezTriple>(size_t(nu->pntsu), "duplicateNurb2");
    memcpy(newnu->bezt, nu->bezt, nu->pntsu * sizeof(BezTriple));
  }
  else {
    len = nu->pntsu * nu->pntsv;
    newnu->bp = MEM_new_array_uninitialized<BPoint>(size_t(len), "duplicateNurb3");
    memcpy(newnu->bp, nu->bp, len * sizeof(BPoint));

    newnu->knotsu = newnu->knotsv = nullptr;

    if (nu->knotsu) {
      len = KNOTSU(nu);
      if (len) {
        newnu->knotsu = MEM_new_array_uninitialized<float>(size_t(len), "duplicateNurb4");
        memcpy(newnu->knotsu, nu->knotsu, sizeof(float) * len);
      }
    }
    if (nu->pntsv > 1 && nu->knotsv) {
      len = KNOTSV(nu);
      if (len) {
        newnu->knotsv = MEM_new_array_uninitialized<float>(size_t(len), "duplicateNurb5");
        memcpy(newnu->knotsv, nu->knotsv, sizeof(float) * len);
      }
    }
  }

  newnu->trims.first_ = newnu->trims.last_ = nullptr;
  for (NurbTrim *nt = (NurbTrim *)nu->trims.first(); nt; nt = nt->next) {
    NurbTrim *dup_nt = BKE_nurbTrim_duplicate(nt);
    dup_nt->parent_nurb = newnu;
    BLI_addtail(&newnu->trims, dup_nt);
  }
  BKE_nurbs_cached_UV_mesh_clear(newnu,false);
  newnu->editknot = nullptr;

  return newnu;
}

/* NURBS editing functions */
void BKE_nurbs_editKnot_destroy(struct Nurb *nu) {
  if (nu->editknot) {
    if (nu->editknot->breaksu) MEM_freeN(nu->editknot->breaksu);
    if (nu->editknot->breaksv) MEM_freeN(nu->editknot->breaksv);
    /* Note: multiplicityu, multiplicityv, flagu, flagv are never allocated in current code,
     * so don't try to free them to avoid accessing uninitialized pointers */
    MEM_freeN(nu->editknot);
    nu->editknot = nullptr;
  }
}

struct NurbEditKnot* BKE_nurbs_editKnot_get(struct Nurb *nu) {
  if (nu->editknot) return nu->editknot;
  /* Create editknot on demand using safe allocation */
  BKE_nurbs_editKnot_propagate_nurb2ek(nu);
  return nu->editknot;
}

void BKE_nurbs_editKnot_propagate_ek2nurb(struct Nurb *nu) {
  NurbEditKnot *ek = nu->editknot;
  if (!ek) return;
  int ek_knotu=0, ek_knotv=0;

  for (int i=0; i<ek->num_breaksu; i++) ek_knotu += ek->breaksu[i].multiplicity;
  BLI_assert(KNOTSU(nu)==ek_knotu);
  for (int i=0,flatidx=0; i<ek->num_breaksu; i++) {
    int mult = ek->breaksu[i].multiplicity;
    float breakpt = ek->breaksu[i].loc;
    for (int j=0; j<mult; j++)
      nu->knotsu[flatidx++] = breakpt;
  }

  if (ek->num_breaksv) {
    for (int i=0; i<ek->num_breaksv; i++) ek_knotv += ek->breaksv[i].multiplicity;
    BLI_assert(KNOTSV(nu)==ek_knotv);
    for (int i=0,flatidx=0; i<ek->num_breaksv; i++) {
      int mult = ek->breaksv[i].multiplicity;
      float breakpt = ek->breaksv[i].loc;
      for (int j=0; j<mult; j++)
        nu->knotsv[flatidx++] = breakpt;
    }
  }
}

/* Maintains flags for knots at a given location across knot update
 * Also clears NurbTrim SELECT flag whenever it allocates a new editknot (which
 * happens on editmode enter) */
void BKE_nurbs_editKnot_propagate_nurb2ek(struct Nurb *nu) {
  NurbEditKnot *ek = nu->editknot;
  NurbEditKnot old_ek;
  NurbTrim *nt;
  bool update_ek;
  if (ek) {
    old_ek = *ek;
    update_ek = true;
  } else {
    ek = nu->editknot = (NurbEditKnot*)MEM_callocN(sizeof(*ek),"NURBS_editknot_prop");
    for (nt=(NurbTrim*)nu->trims.first(); nt; nt=nt->next) {
      nt->flag &= ~SELECT;
    }
    update_ek = false;
  }

  int capu = ek->capu = KNOTSU(nu);
  /* Free existing breaksu before allocating new one to prevent memory leak */
  if (ek->breaksu) {
    MEM_freeN(ek->breaksu);
  }
  ek->breaksu = (NurbBreakpt*)MEM_callocN(capu*sizeof(NurbBreakpt), "NURBS_editknot_u");
  float last_knot=INFINITY;
  int old_idx=0, breakidx=-1;

  /* Check if knotsu is allocated before accessing it */
  if (nu->knotsu && capu > 0) {
    for (int i=0; i<KNOTSU(nu); i++) {
      float knot = nu->knotsu[i];
      if (knot!=last_knot) {
        breakidx += 1;
        last_knot = knot;
      }
      if (update_ek && old_ek.breaksu) { /* try to propagate SELECT etc from old ek to new ek */
        while (old_ek.breaksu[old_idx].loc<knot && old_idx<old_ek.num_breaksu)
          old_idx++;
        if (old_ek.breaksu[old_idx].loc==knot)
          ek->breaksu[breakidx].flag = old_ek.breaksu[old_idx].flag;
      }
      ek->breaksu[breakidx].loc = knot;
      ek->breaksu[breakidx].multiplicity += 1;
    }
    ek->num_breaksu = breakidx+1;
  } else {
    /* No knots available, set to 0 breaks */
    ek->num_breaksu = 0;
  }

  if (nu->pntsv==1) {
    ek->num_breaksv = 0; /* This is a curve. There are no breakpoints in v direction. */
    ek->breaksv = nullptr;
    ek->multiplicityv = nullptr;
  } else {
    int capv = ek->capv = KNOTSV(nu);
    /* Free existing breaksv before allocating new one to prevent memory leak */
    if (ek->breaksv) {
      MEM_freeN(ek->breaksv);
    }
    ek->breaksv = (NurbBreakpt*)MEM_callocN(capv*sizeof(NurbBreakpt), "NURBS_editknot_v");
    last_knot=INFINITY;
    old_idx=0; breakidx=-1;

    /* Check if knotsv is allocated before accessing it */
    if (nu->knotsv && capv > 0) {
      for (int i=0; i<KNOTSV(nu); i++) {
        float knot = nu->knotsv[i];
        if (knot!=last_knot) {
          breakidx += 1;
          last_knot = knot;
        }
        if (update_ek && old_ek.breaksv) { /* try to propagate SELECT etc from old ek to new ek */
          while (old_ek.breaksv[old_idx].loc<knot && old_idx<old_ek.num_breaksv)
            old_idx++;
          if (old_ek.breaksv[old_idx].loc==knot)
            ek->breaksv[breakidx].flag = old_ek.breaksv[old_idx].flag;
        }
        ek->breaksv[breakidx].loc = knot;
        ek->breaksv[breakidx].multiplicity += 1;
      }
      ek->num_breaksv = breakidx+1;
    } else {
      /* No knots available, set to 0 breaks */
      ek->num_breaksv = 0;
    }
  }

  if (update_ek) {
    MEM_freeN(old_ek.breaksu);
    if (old_ek.breaksv) MEM_freeN(old_ek.breaksv);
  }
}



Nurb *BKE_nurb_copy(Nurb *src, int pntsu, int pntsv)
{
  Nurb *newnu = MEM_new<Nurb>("copyNurb");
  *newnu = dna::shallow_copy(*src);

  if (pntsu == 1) {
    std::swap(pntsu, pntsv);
  }
  newnu->pntsu = pntsu;
  newnu->pntsv = pntsv;

  /* caller can manually handle these arrays */
  newnu->knotsu = nullptr;
  newnu->knotsv = nullptr;

  if (src->bezt) {
    newnu->bezt = MEM_new_array_uninitialized<BezTriple>(size_t(pntsu) * size_t(pntsv),
                                                         "copyNurb2");
  }
  else {
    newnu->bp = MEM_new_array_uninitialized<BPoint>(size_t(pntsu) * size_t(pntsv), "copyNurb3");
  }

  newnu->trims.first_ = newnu->trims.last_ = nullptr;
  for (NurbTrim *nt = (NurbTrim*)src->trims.first(); nt; nt=nt->next) {
    NurbTrim *dup_nt = BKE_nurbTrim_duplicate(nt);
    dup_nt->parent_nurb = newnu;
    BLI_addtail(&newnu->trims, dup_nt);
  }
  BKE_nurbs_cached_UV_mesh_clear(newnu,false);
  newnu->editknot = nullptr;

  return newnu;
}

void BKE_nurbList_duplicate(ListBaseT<Nurb> *lb1, const ListBaseT<Nurb> *lb2)
{
  BKE_nurbList_free(lb1);

  for (const Nurb &nu : *lb2) {
    Nurb *nurb_new = BKE_nurb_duplicate(&nu);
    BLI_addtail(lb1, nurb_new);
  }
}

void BKE_nurb_project_2d(Nurb *nu)
{
  BezTriple *bezt;
  BPoint *bp;
  int a;

  if (nu->type == CU_BEZIER) {
    a = nu->pntsu;
    bezt = nu->bezt;
    while (a--) {
      bezt->vec[0][2] = 0.0;
      bezt->vec[1][2] = 0.0;
      bezt->vec[2][2] = 0.0;
      bezt++;
    }
  }
  else {
    a = nu->pntsu * nu->pntsv;
    bp = nu->bp;
    while (a--) {
      bp->vec[2] = 0.0;
      bp++;
    }
  }
}

void BKE_nurb_ensure2D(Nurb *nu)
{
  BKE_nurb_project_2d(nu);
}

static void calc_nurb_minmax(const Nurb *nu, bool use_radius, float min[3], float max[3])
{
  BezTriple *bezt;
  BPoint *bp;
  int a;
  float point[3];

  if (nu->type == CU_BEZIER) {
    a = nu->pntsu;
    bezt = nu->bezt;
    while (a--) {
      if (use_radius) {
        float radius_vector[3];
        radius_vector[0] = radius_vector[1] = radius_vector[2] = bezt->radius;

        add_v3_v3v3(point, bezt->vec[1], radius_vector);
        minmax_v3v3_v3(min, max, point);

        sub_v3_v3v3(point, bezt->vec[1], radius_vector);
        minmax_v3v3_v3(min, max, point);
      }
      else {
        minmax_v3v3_v3(min, max, bezt->vec[1]);
      }
      minmax_v3v3_v3(min, max, bezt->vec[0]);
      minmax_v3v3_v3(min, max, bezt->vec[2]);
      bezt++;
    }
  }
  else {
    a = nu->pntsu * nu->pntsv;
    bp = nu->bp;
    while (a--) {
      if (nu->pntsv == 1 && use_radius) {
        float radius_vector[3];
        radius_vector[0] = radius_vector[1] = radius_vector[2] = bp->radius;

        add_v3_v3v3(point, bp->vec, radius_vector);
        minmax_v3v3_v3(min, max, point);

        sub_v3_v3v3(point, bp->vec, radius_vector);
        minmax_v3v3_v3(min, max, point);
      }
      else {
        /* Surfaces doesn't use bevel, so no need to take radius into account. */
        minmax_v3v3_v3(min, max, bp->vec);
      }
      bp++;
    }
  }
}

float BKE_nurb_calc_length(const Nurb *nu, int resolution)
{
  BezTriple *bezt, *prevbezt;
  BPoint *bp, *prevbp;
  int a, b;
  float length = 0.0f;
  int resolu = resolution ? resolution : nu->resolu;
  int pntsu = nu->pntsu;
  float *points, *pntsit, *prevpntsit;

  if (nu->type == CU_POLY) {
    a = nu->pntsu - 1;
    bp = nu->bp;
    if (nu->flagu & CU_NURB_CYCLIC) {
      a++;
      prevbp = nu->bp + (nu->pntsu - 1);
    }
    else {
      prevbp = bp;
      bp++;
    }

    while (a--) {
      length += len_v3v3(prevbp->vec, bp->vec);
      prevbp = bp;
      bp++;
    }
  }
  else if (nu->type == CU_BEZIER) {
    points = MEM_new_array_uninitialized<float>(3 * (size_t(resolu) + 1), "getLength_bezier");
    a = nu->pntsu - 1;
    bezt = nu->bezt;
    if (nu->flagu & CU_NURB_CYCLIC) {
      a++;
      prevbezt = nu->bezt + (nu->pntsu - 1);
    }
    else {
      prevbezt = bezt;
      bezt++;
    }

    while (a--) {
      if (prevbezt->h2 == HD_VECT && bezt->h1 == HD_VECT) {
        length += len_v3v3(prevbezt->vec[1], bezt->vec[1]);
      }
      else {
        for (int j = 0; j < 3; j++) {
          BKE_curve_forward_diff_bezier(prevbezt->vec[1][j],
                                        prevbezt->vec[2][j],
                                        bezt->vec[0][j],
                                        bezt->vec[1][j],
                                        points + j,
                                        resolu,
                                        sizeof(float[3]));
        }

        prevpntsit = pntsit = points;
        b = resolu;
        while (b--) {
          pntsit += 3;
          length += len_v3v3(prevpntsit, pntsit);
          prevpntsit = pntsit;
        }
      }
      prevbezt = bezt;
      bezt++;
    }

    MEM_delete(points);
  }
  else if (nu->type == CU_NURBS) {
    if (nu->pntsv == 1) {
      /* important to zero for BKE_nurb_makeCurve. */
      points = MEM_new_array_zeroed<float>(3 * size_t(pntsu) * size_t(resolu), "getLength_nurbs");

      BKE_nurb_makeCurve(nu, points, nullptr, nullptr, nullptr, resolu, sizeof(float[3]));

      if (nu->flagu & CU_NURB_CYCLIC) {
        b = pntsu * resolu + 1;
        prevpntsit = points + 3 * (pntsu * resolu - 1);
        pntsit = points;
      }
      else {
        b = (pntsu - 1) * resolu;
        prevpntsit = points;
        pntsit = points + 3;
      }

      while (--b > 0) {
        length += len_v3v3(prevpntsit, pntsit);
        prevpntsit = pntsit;
        pntsit += 3;
      }

      MEM_delete(points);
    }
  }

  return length;
}

void BKE_nurb_points_add(Nurb *nu, int number)
{
  BPoint *points = MEM_new_array_uninitialized<BPoint>(nu->pntsu + number, __func__);
  std::copy_n(nu->bp, nu->pntsu, points);
  std::fill_n(points + nu->pntsu, number, BPoint{});
  MEM_delete(nu->bp);
  nu->bp = points;

  BPoint *bp;
  int i;
  for (i = 0, bp = &nu->bp[nu->pntsu]; i < number; i++, bp++) {
    bp->radius = 1.0f;
  }

  nu->pntsu += number;
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
}

void BKE_nurb_bezierPoints_add(Nurb *nu, int number)
{
  BezTriple *bezt;
  int i;

  BezTriple *points = MEM_new_array_uninitialized<BezTriple>(nu->pntsu + number, __func__);
  std::copy_n(nu->bezt, nu->pntsu, points);
  std::fill_n(points + nu->pntsu, number, BezTriple{});
  MEM_delete(nu->bezt);
  nu->bezt = points;

  for (i = 0, bezt = &nu->bezt[nu->pntsu]; i < number; i++, bezt++) {
    bezt->radius = 1.0f;
  }

  nu->pntsu += number;
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
}

int BKE_nurb_index_from_uv(Nurb *nu, int u, int v)
{
  const int totu = nu->pntsu;
  const int totv = nu->pntsv;

  if (nu->flagu & CU_NURB_CYCLIC) {
    u = mod_i(u, totu);
  }
  else if (u < 0 || u >= totu) {
    return -1;
  }

  if (nu->flagv & CU_NURB_CYCLIC) {
    v = mod_i(v, totv);
  }
  else if (v < 0 || v >= totv) {
    return -1;
  }

  return (v * totu) + u;
}

void BKE_nurb_index_to_uv(Nurb *nu, int index, int *r_u, int *r_v)
{
  const int totu = nu->pntsu;
  const int totv = nu->pntsv;
  BLI_assert(index >= 0 && index < (nu->pntsu * nu->pntsv));
  *r_u = (index % totu);
  *r_v = (index / totu) % totv;
}

BezTriple *BKE_nurb_bezt_get_next(Nurb *nu, BezTriple *bezt)
{
  BezTriple *bezt_next;

  BLI_assert(ARRAY_HAS_ITEM(bezt, nu->bezt, nu->pntsu));

  if (bezt == &nu->bezt[nu->pntsu - 1]) {
    if (nu->flagu & CU_NURB_CYCLIC) {
      bezt_next = nu->bezt;
    }
    else {
      bezt_next = nullptr;
    }
  }
  else {
    bezt_next = bezt + 1;
  }

  return bezt_next;
}

BPoint *BKE_nurb_bpoint_get_next(Nurb *nu, BPoint *bp)
{
  BPoint *bp_next;

  BLI_assert(ARRAY_HAS_ITEM(bp, nu->bp, nu->pntsu));

  if (bp == &nu->bp[nu->pntsu - 1]) {
    if (nu->flagu & CU_NURB_CYCLIC) {
      bp_next = nu->bp;
    }
    else {
      bp_next = nullptr;
    }
  }
  else {
    bp_next = bp + 1;
  }

  return bp_next;
}

BezTriple *BKE_nurb_bezt_get_prev(Nurb *nu, BezTriple *bezt)
{
  BezTriple *bezt_prev;

  BLI_assert(ARRAY_HAS_ITEM(bezt, nu->bezt, nu->pntsu));
  BLI_assert(nu->pntsv <= 1);

  if (bezt == nu->bezt) {
    if (nu->flagu & CU_NURB_CYCLIC) {
      bezt_prev = &nu->bezt[nu->pntsu - 1];
    }
    else {
      bezt_prev = nullptr;
    }
  }
  else {
    bezt_prev = bezt - 1;
  }

  return bezt_prev;
}

BPoint *BKE_nurb_bpoint_get_prev(Nurb *nu, BPoint *bp)
{
  BPoint *bp_prev;

  BLI_assert(ARRAY_HAS_ITEM(bp, nu->bp, nu->pntsu));
  BLI_assert(nu->pntsv == 1);

  if (bp == nu->bp) {
    if (nu->flagu & CU_NURB_CYCLIC) {
      bp_prev = &nu->bp[nu->pntsu - 1];
    }
    else {
      bp_prev = nullptr;
    }
  }
  else {
    bp_prev = bp - 1;
  }

  return bp_prev;
}

void BKE_nurb_bezt_calc_normal(Nurb * /*nu*/, BezTriple *bezt, float r_normal[3])
{
  /* calculate the axis matrix from the spline */
  float dir_prev[3], dir_next[3];

  sub_v3_v3v3(dir_prev, bezt->vec[0], bezt->vec[1]);
  sub_v3_v3v3(dir_next, bezt->vec[1], bezt->vec[2]);

  normalize_v3(dir_prev);
  normalize_v3(dir_next);

  add_v3_v3v3(r_normal, dir_prev, dir_next);
  normalize_v3(r_normal);
}

void BKE_nurb_bezt_calc_plane(Nurb *nu, BezTriple *bezt, float r_plane[3])
{
  float dir_prev[3], dir_next[3];

  sub_v3_v3v3(dir_prev, bezt->vec[0], bezt->vec[1]);
  sub_v3_v3v3(dir_next, bezt->vec[1], bezt->vec[2]);

  normalize_v3(dir_prev);
  normalize_v3(dir_next);

  cross_v3_v3v3(r_plane, dir_prev, dir_next);
  if (normalize_v3(r_plane) < FLT_EPSILON) {
    BezTriple *bezt_prev = BKE_nurb_bezt_get_prev(nu, bezt);
    BezTriple *bezt_next = BKE_nurb_bezt_get_next(nu, bezt);

    if (bezt_prev) {
      sub_v3_v3v3(dir_prev, bezt_prev->vec[1], bezt->vec[1]);
      normalize_v3(dir_prev);
    }
    if (bezt_next) {
      sub_v3_v3v3(dir_next, bezt->vec[1], bezt_next->vec[1]);
      normalize_v3(dir_next);
    }
    cross_v3_v3v3(r_plane, dir_prev, dir_next);
  }

  /* matches with bones more closely */
  {
    float dir_mid[3], tvec[3];
    add_v3_v3v3(dir_mid, dir_prev, dir_next);
    cross_v3_v3v3(tvec, r_plane, dir_mid);
    copy_v3_v3(r_plane, tvec);
  }

  normalize_v3(r_plane);
}

void BKE_nurb_bpoint_calc_normal(Nurb *nu, BPoint *bp, float r_normal[3])
{
  BPoint *bp_prev = BKE_nurb_bpoint_get_prev(nu, bp);
  BPoint *bp_next = BKE_nurb_bpoint_get_next(nu, bp);

  zero_v3(r_normal);

  if (bp_prev) {
    float dir_prev[3];
    sub_v3_v3v3(dir_prev, bp_prev->vec, bp->vec);
    normalize_v3(dir_prev);
    add_v3_v3(r_normal, dir_prev);
  }
  if (bp_next) {
    float dir_next[3];
    sub_v3_v3v3(dir_next, bp->vec, bp_next->vec);
    normalize_v3(dir_next);
    add_v3_v3(r_normal, dir_next);
  }

  normalize_v3(r_normal);
}

void BKE_nurb_bpoint_calc_plane(Nurb *nu, BPoint *bp, float r_plane[3])
{
  BPoint *bp_prev = BKE_nurb_bpoint_get_prev(nu, bp);
  BPoint *bp_next = BKE_nurb_bpoint_get_next(nu, bp);

  float dir_prev[3] = {0.0f}, dir_next[3] = {0.0f};

  if (bp_prev) {
    sub_v3_v3v3(dir_prev, bp_prev->vec, bp->vec);
    normalize_v3(dir_prev);
  }
  if (bp_next) {
    sub_v3_v3v3(dir_next, bp->vec, bp_next->vec);
    normalize_v3(dir_next);
  }
  cross_v3_v3v3(r_plane, dir_prev, dir_next);

  /* matches with bones more closely */
  {
    float dir_mid[3], tvec[3];
    add_v3_v3v3(dir_mid, dir_prev, dir_next);
    cross_v3_v3v3(tvec, r_plane, dir_mid);
    copy_v3_v3(r_plane, tvec);
  }

  normalize_v3(r_plane);
}

/* ~~~~~~~~~~~~~~~~~~~~Non Uniform Rational B Spline calculations ~~~~~~~~~~~ */

static void calcknots(float *knots, const int pnts, const short order, const short flag)
{
  const bool is_cyclic = flag & CU_NURB_CYCLIC;
  const bool is_bezier = flag & CU_NURB_BEZIER;
  const bool is_end_point = flag & CU_NURB_ENDPOINT;

  /* Special-case: exact quadratic (order=3) NURBS circle with 8 control points.
   * Use canonical quarter-arc segmentation knot vector from The NURBS Book.
   * Works with cyclic evaluation and wraps control points (KNOTSU = 13).
   */
  if (is_cyclic && is_bezier && order == 3 && pnts == 8) {
    static const float kv[13] = {0.0f, 0.0f, 0.0f, 1.0f, 1.0f, 2.0f, 2.0f, 3.0f, 3.0f, 4.0f, 4.0f, 4.0f, 4.0f};
    for (int i = 0; i < 13; i++) {
      knots[i] = kv[i];
    }
    return;
  }

  /* Inner knots are always repeated once except on Bezier case. */
  const int repeat_inner = is_bezier ? order - 1 : 1;
  /* How many times to repeat 0.0 at the beginning of knot. */
  const int head = is_end_point ? (order - (is_cyclic ? 1 : 0)) :
                                  (is_bezier ? min_ii(2, repeat_inner) : 1);
  /* Number of knots replicating widths of the starting knots.
   * Covers both Cyclic and EndPoint cases. */
  const int tail = is_cyclic ? 2 * order - 1 : (is_end_point ? order : 0);

  const int knot_count = pnts + order + (is_cyclic ? order - 1 : 0);

  int r = head;

  float current = 0.0f;

  const int offset = is_end_point && is_cyclic ? 1 : 0;
  if (offset) {
    knots[0] = current;
    current += 1.0f;
  }

  for (const int i : IndexRange(offset, knot_count - offset - tail)) {
    knots[i] = current;
    r--;
    if (r == 0) {
      current += 1.0f;
      r = repeat_inner;
    }
  }

  const int tail_index = knot_count - tail;
  for (const int i : IndexRange(tail)) {
    knots[tail_index + i] = current + (knots[i] - knots[0]);
  }
}

static void makeknots(Nurb *nu, short uv)
{
  if (nu->type == CU_NURBS) {
    if (uv == 1) {
      if (nu->knotsu) {
        MEM_delete(nu->knotsu);
      }
      if (BKE_nurb_check_valid_u(nu)) {
        nu->knotsu = MEM_new_array_zeroed<float>(size_t(KNOTSU(nu)) + 1, "makeknots");
        calcknots(nu->knotsu, nu->pntsu, nu->orderu, nu->flagu);
        nu->flagu &= ~CU_NURB_CUSTOM;
      }
      else {
        nu->knotsu = nullptr;
      }
    }
    else if (uv == 2) {
      if (nu->knotsv) {
        MEM_delete(nu->knotsv);
      }
      if (BKE_nurb_check_valid_v(nu)) {
        nu->knotsv = MEM_new_array_zeroed<float>(size_t(KNOTSV(nu)) + 1, "makeknots");
        calcknots(nu->knotsv, nu->pntsv, nu->orderv, nu->flagv);
        nu->flagv &= ~CU_NURB_CUSTOM;
      }
      else {
        nu->knotsv = nullptr;
      }
    }
  }
}

void BKE_nurb_knot_alloc_u(Nurb *nu)
{
  nu->knotsu = MEM_new_array_zeroed<float>(KNOTSU(nu) + 1, __func__);
}

void BKE_nurb_knot_calc_u(Nurb *nu)
{
	if (nu->type != CU_NURBS) {
		return;
	}

	/* Free existing knots */
	if (nu->knotsu) {
		MEM_freeN(nu->knotsu);
		nu->knotsu = nullptr;
	}

	/* Check if the NURBS configuration is valid */
	if (!BKE_nurb_check_valid_u(nu)) {
		return;
	}

	/* Calculate correct knot vector size using KNOTSU macro */
	int knot_count = KNOTSU(nu);

	/* Allocate knot vector with correct size */
	nu->knotsu = MEM_calloc_arrayN<float>(size_t(knot_count), "NURB_knots_u");

	/* Calculate knots using the standard algorithm */
	calcknots(nu->knotsu, nu->pntsu, nu->orderu, nu->flagu);

	/* Debug: print knots for canonical NURBS circle (quadratic, 8 pts, cyclic+bezier) */
	if (nu->orderu == 3 && nu->pntsu == 8 && (nu->flagu & CU_NURB_CYCLIC) && (nu->flagu & CU_NURB_BEZIER)) {
		int actual_knot_count = KNOTSU(nu);
		/* Safety check: ensure we don't access beyond allocated memory */
		int safe_knot_count = std::min(actual_knot_count, 13);
		NURBS_DLOG( "[DEBUG] NURBS U knots (order=%d, pnts=%d, flags=%d, expected=%d, safe=%d): ",
			int(nu->orderu), int(nu->pntsu), int(nu->flagu), actual_knot_count, safe_knot_count);
		for (int i = 0; i < safe_knot_count; ++i) {
			NURBS_DLOG( "%g ", double(nu->knotsu[i]));
		}
		NURBS_DLOG( "\n");
	}

	/* Clear custom flag since we're using calculated knots */
	nu->flagu &= ~CU_NURB_CUSTOM;
}

void BKE_nurb_knot_calc_v(Nurb *nu)
{
	if (nu->type != CU_NURBS) {
		return;
	}

	/* Free existing knots */
	if (nu->knotsv) {
		MEM_freeN(nu->knotsv);
		nu->knotsv = nullptr;
	}

	/* Check if the NURBS configuration is valid */
	if (!BKE_nurb_check_valid_v(nu)) {
		return;
	}

	/* Calculate correct knot vector size using KNOTSV macro */
	int knot_count = KNOTSV(nu);

	/* Allocate knot vector with correct size */
	nu->knotsv = MEM_calloc_arrayN<float>(size_t(knot_count), "NURB_knots_v");

	/* Calculate knots using the standard algorithm */
	calcknots(nu->knotsv, nu->pntsv, nu->orderv, nu->flagv);

	/* Clear custom flag since we're using calculated knots */
	nu->flagv &= ~CU_NURB_CUSTOM;
}

/* Fills <basis> with <pnts> weights corresponding to the curve evaluated
 * at point t. <start> is the index of the first nz basis function at t, <end>
 * is the index of the last nz basis function at t.
 */
static void basisNurb(
    float t, short order, int pnts, const float *knots, float *basis, int *start, int *end)
{
  float d, e;
  int i, i1 = 0, i2 = 0, j, orderpluspnts, opp2, o2;

  orderpluspnts = order + pnts;
  opp2 = orderpluspnts - 1;

  /* this is for float inaccuracy */
  if (t < knots[0]) {
    t = knots[0];
  }
  else if (t > knots[opp2]) {
    t = knots[opp2];
  }

  /* this part is order '1' */
  o2 = order + 1;
  for (i = 0; i < opp2; i++) {
    if (knots[i] != knots[i + 1] && t >= knots[i] && t <= knots[i + 1]) {
      basis[i] = 1.0;
      i1 = i - o2;
      i1 = std::max(i1, 0);
      i2 = i;
      i++;
      while (i < opp2) {
        basis[i] = 0.0;
        i++;
      }
      break;
    }

    basis[i] = 0.0;
  }
  basis[i] = 0.0;

  /* this is order 2, 3, ... */
  for (j = 2; j <= order; j++) {

    if (i2 + j >= orderpluspnts) {
      i2 = opp2 - j;
    }

    for (i = i1; i <= i2; i++) {
      if (basis[i] != 0.0f) {
        d = ((t - knots[i]) * basis[i]) / (knots[i + j - 1] - knots[i]);
      }
      else {
        d = 0.0f;
      }

      if (basis[i + 1] != 0.0f) {
        e = ((knots[i + j] - t) * basis[i + 1]) / (knots[i + j] - knots[i + 1]);
      }
      else {
        e = 0.0;
      }

      basis[i] = d + e;
    }
  }

  *start = 1000;
  *end = 0;

  for (i = i1; i <= i2; i++) {
    if (basis[i] > 0.0f) {
      *end = i;
      if (*start == 1000) {
        *start = i;
      }
    }
  }
}

void BKE_nurb_makeFaces(const Nurb *nu, float *coord_array, int rowstride, int resolu, int resolv)
{
  BPoint *bp;
  float *basisu, *basis, *basisv, *sum, *fp, *in;
  float u, v, ustart, uend, ustep, vstart, vend, vstep, sumdiv;
  int i, j, iofs, jofs, cycl, len, curu, curv;
  int istart, iend, jsta, jen, *jstart, *jend, ratcomp;

  int totu = nu->pntsu * resolu, totv = nu->pntsv * resolv;

  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    return;
  }
  if (nu->orderu > nu->pntsu) {
    return;
  }
  if (nu->orderv > nu->pntsv) {
    return;
  }
  if (coord_array == nullptr) {
    return;
  }

  /* allocate and initialize */
  len = totu * totv;
  if (len == 0) {
    return;
  }

  sum = MEM_new_array_zeroed<float>(len, "makeNurbfaces1");

  bp = nu->bp;
  i = nu->pntsu * nu->pntsv;
  ratcomp = 0;
  while (i--) {
    if (bp->vec[3] != 1.0f) {
      ratcomp = 1;
      break;
    }
    bp++;
  }

  fp = nu->knotsu;
  ustart = fp[nu->orderu - 1];
  if (nu->flagu & CU_NURB_CYCLIC) {
    uend = fp[nu->pntsu + nu->orderu - 1];
  }
  else {
    uend = fp[nu->pntsu];
  }
  ustep = (uend - ustart) / ((nu->flagu & CU_NURB_CYCLIC) ? totu : totu - 1);

  basisu = MEM_new_array_uninitialized<float>(size_t(KNOTSU(nu)), "makeNurbfaces3");

  fp = nu->knotsv;
  vstart = fp[nu->orderv - 1];

  if (nu->flagv & CU_NURB_CYCLIC) {
    vend = fp[nu->pntsv + nu->orderv - 1];
  }
  else {
    vend = fp[nu->pntsv];
  }
  vstep = (vend - vstart) / ((nu->flagv & CU_NURB_CYCLIC) ? totv : totv - 1);

  len = KNOTSV(nu);
  basisv = MEM_new_array_uninitialized<float>(size_t(len) * size_t(totv), "makeNurbfaces3");
  jstart = MEM_new_array_uninitialized<int>(size_t(totv), "makeNurbfaces4");
  jend = MEM_new_array_uninitialized<int>(size_t(totv), "makeNurbfaces5");

  /* Pre-calculation of `basisv` and `jstart`, `jend`. */
  if (nu->flagv & CU_NURB_CYCLIC) {
    cycl = nu->orderv - 1;
  }
  else {
    cycl = 0;
  }
  v = vstart;
  basis = basisv;
  curv = totv;
  while (curv--) {
    basisNurb(v, nu->orderv, nu->pntsv + cycl, nu->knotsv, basis, jstart + curv, jend + curv);
    basis += KNOTSV(nu);
    v += vstep;
  }

  if (nu->flagu & CU_NURB_CYCLIC) {
    cycl = nu->orderu - 1;
  }
  else {
    cycl = 0;
  }
  in = coord_array;
  u = ustart;
  curu = totu;
  while (curu--) {
    basisNurb(u, nu->orderu, nu->pntsu + cycl, nu->knotsu, basisu, &istart, &iend);

    basis = basisv;
    curv = totv;
    while (curv--) {
      jsta = jstart[curv];
      jen = jend[curv];

      /* calculate sum */
      sumdiv = 0.0;
      fp = sum;

      for (j = jsta; j <= jen; j++) {

        if (j >= nu->pntsv) {
          jofs = (j - nu->pntsv);
        }
        else {
          jofs = j;
        }
        bp = nu->bp + nu->pntsu * jofs + istart - 1;

        for (i = istart; i <= iend; i++, fp++) {
          if (i >= nu->pntsu) {
            iofs = i - nu->pntsu;
            bp = nu->bp + nu->pntsu * jofs + iofs;
          }
          else {
            bp++;
          }

          if (ratcomp) {
            *fp = basisu[i] * basis[j] * bp->vec[3];
            sumdiv += *fp;
          }
          else {
            *fp = basisu[i] * basis[j];
          }
        }
      }

      if (ratcomp) {
        fp = sum;
        for (j = jsta; j <= jen; j++) {
          for (i = istart; i <= iend; i++, fp++) {
            *fp /= sumdiv;
          }
        }
      }

      zero_v3(in);

      /* one! (1.0) real point now */
      fp = sum;
      for (j = jsta; j <= jen; j++) {

        if (j >= nu->pntsv) {
          jofs = (j - nu->pntsv);
        }
        else {
          jofs = j;
        }
        bp = nu->bp + nu->pntsu * jofs + istart - 1;

        for (i = istart; i <= iend; i++, fp++) {
          if (i >= nu->pntsu) {
            iofs = i - nu->pntsu;
            bp = nu->bp + nu->pntsu * jofs + iofs;
          }
          else {
            bp++;
          }

          if (*fp != 0.0f) {
            madd_v3_v3fl(in, bp->vec, *fp);
          }
        }
      }

      in += 3;
      basis += KNOTSV(nu);
    }
    u += ustep;
    if (rowstride != 0) {
      in = reinterpret_cast<float *>((reinterpret_cast<uchar *>(in)) +
                                     (rowstride - 3 * totv * sizeof(*in)));
    }
  }

  /* free */
  MEM_delete(sum);
  MEM_delete(basisu);
  MEM_delete(basisv);
  MEM_delete(jstart);
  MEM_delete(jend);
}

float BKE_nurb_sample_u0(const Nurb *nu, float ustart, float ustep, int tess_mode)
{
  if (nu == nullptr || nu->orderu <= 2) {
    return ustart;
  }
  if ((nu->flagu & CU_NURB_CYCLIC) == 0) {
    return ustart;
  }
  if (tess_mode == CU_TESS_MIDPOINT) {
    return ustart + 0.5f * ustep;
  }
  return ustart;
}

void BKE_nurb_makeCurve(const Nurb *nu,
                        float *coord_array,
                        float *tilt_array,
                        float *radius_array,
                        float *weight_array,
                        int resolu,
                        int stride,
                        int tess_mode)
{
  const float eps = 1e-6f;
  BPoint *bp;
  float u, ustart, uend, ustep, sumdiv;
  float *basisu, *sum, *fp;
  float *coord_fp = coord_array, *tilt_fp = tilt_array, *radius_fp = radius_array,
        *weight_fp = weight_array;
  int i, len, istart, iend, cycl;

  if (nu->knotsu == nullptr) {
    return;
  }
  if (nu->orderu > nu->pntsu) {
    return;
  }
  if (coord_array == nullptr) {
    return;
  }

  /* allocate and initialize */
  len = nu->pntsu;
  if (len == 0) {
    return;
  }
  sum = MEM_new_array_zeroed<float>(len, "makeNurbcurve1");

  resolu = (resolu * SEGMENTSU(nu));

  if (resolu == 0) {
    MEM_delete(sum);
    return;
  }

  fp = nu->knotsu;
  ustart = fp[nu->orderu - 1];
  if (nu->flagu & CU_NURB_CYCLIC) {
    uend = fp[nu->pntsu + nu->orderu - 1];
  }
  else {
    uend = fp[nu->pntsu];
  }
  ustep = (uend - ustart) / (resolu - ((nu->flagu & CU_NURB_CYCLIC) ? 0 : 1));

  basisu = MEM_new_array_uninitialized<float>(size_t(KNOTSU(nu)), "makeNurbcurve3");

  if (nu->flagu & CU_NURB_CYCLIC) {
    cycl = nu->orderu - 1;
  }
  else {
    cycl = 0;
  }

  /* Degree-1 hits knots so polyline corners survive. Higher-order curves start on
   * the first knot unless the user asked for a mid-span shift. */
  u = BKE_nurb_sample_u0(nu, ustart, ustep, tess_mode);
  while (resolu--) {
    basisNurb(u, nu->orderu, nu->pntsu + cycl, nu->knotsu, basisu, &istart, &iend);

    /* calc sum */
    sumdiv = 0.0;
    fp = sum;
    bp = nu->bp + istart - 1;
    for (i = istart; i <= iend; i++, fp++) {
      if (i >= nu->pntsu) {
        bp = nu->bp + (i - nu->pntsu);
      }
      else {
        bp++;
      }

      *fp = basisu[i] * bp->vec[3];
      sumdiv += *fp;
    }
    if (sumdiv != 0.0f) {
      /* Always normalize for NURBS (rational-safe). */
      fp = sum;
      for (i = istart; i <= iend; i++, fp++) {
        *fp /= sumdiv;
      }
    }

    zero_v3(coord_fp);

    /* one! (1.0) real point */
    fp = sum;
    bp = nu->bp + istart - 1;
    for (i = istart; i <= iend; i++, fp++) {
      if (i >= nu->pntsu) {
        bp = nu->bp + (i - nu->pntsu);
      }
      else {
        bp++;
      }

      if (*fp != 0.0f) {
        madd_v3_v3fl(coord_fp, bp->vec, *fp);

        if (tilt_fp) {
          (*tilt_fp) += (*fp) * bp->tilt;
        }

        if (radius_fp) {
          (*radius_fp) += (*fp) * bp->radius;
        }

        if (weight_fp) {
          (*weight_fp) += (*fp) * bp->weight;
        }
      }
    }

    coord_fp = static_cast<float *> POINTER_OFFSET(coord_fp, stride);

    if (tilt_fp) {
      tilt_fp = static_cast<float *> POINTER_OFFSET(tilt_fp, stride);
    }
    if (radius_fp) {
      radius_fp = static_cast<float *> POINTER_OFFSET(radius_fp, stride);
    }
    if (weight_fp) {
      weight_fp = static_cast<float *> POINTER_OFFSET(weight_fp, stride);
    }

    u += ustep;
  }

  /* free */
  MEM_delete(sum);
  MEM_delete(basisu);
}

uint BKE_curve_calc_coords_axis_len(const uint bezt_array_len,
                                    const uint resolu,
                                    const bool is_cyclic,
                                    const bool use_cyclic_duplicate_endpoint)
{
  const uint segments = bezt_array_len - (is_cyclic ? 0 : 1);
  const uint points_len = (segments * resolu) + (is_cyclic ? (use_cyclic_duplicate_endpoint) : 1);
  return points_len;
}

void BKE_curve_calc_coords_axis(const BezTriple *bezt_array,
                                const uint bezt_array_len,
                                const uint resolu,
                                const bool is_cyclic,
                                const bool use_cyclic_duplicate_endpoint,
                                /* Array parameters. */
                                const uint axis,
                                const uint stride,
                                float *r_points)
{
  const uint points_len = BKE_curve_calc_coords_axis_len(
      bezt_array_len, resolu, is_cyclic, use_cyclic_duplicate_endpoint);
  float *r_points_offset = r_points;

  const uint resolu_stride = resolu * stride;
  const uint bezt_array_last = bezt_array_len - 1;

  for (uint i = 0; i < bezt_array_last; i++) {
    const BezTriple *bezt_curr = &bezt_array[i];
    const BezTriple *bezt_next = &bezt_array[i + 1];
    BKE_curve_forward_diff_bezier(bezt_curr->vec[1][axis],
                                  bezt_curr->vec[2][axis],
                                  bezt_next->vec[0][axis],
                                  bezt_next->vec[1][axis],
                                  r_points_offset,
                                  int(resolu),
                                  stride);
    r_points_offset = static_cast<float *> POINTER_OFFSET(r_points_offset, resolu_stride);
  }

  if (is_cyclic) {
    const BezTriple *bezt_curr = &bezt_array[bezt_array_last];
    const BezTriple *bezt_next = &bezt_array[0];
    BKE_curve_forward_diff_bezier(bezt_curr->vec[1][axis],
                                  bezt_curr->vec[2][axis],
                                  bezt_next->vec[0][axis],
                                  bezt_next->vec[1][axis],
                                  r_points_offset,
                                  int(resolu),
                                  stride);
    r_points_offset = static_cast<float *> POINTER_OFFSET(r_points_offset, resolu_stride);
    if (use_cyclic_duplicate_endpoint) {
      *r_points_offset = *r_points;
      r_points_offset = static_cast<float *> POINTER_OFFSET(r_points_offset, stride);
    }
  }
  else {
    float *r_points_last = static_cast<float *> POINTER_OFFSET(r_points,
                                                               bezt_array_last * resolu_stride);
    *r_points_last = bezt_array[bezt_array_last].vec[1][axis];
    r_points_offset = static_cast<float *> POINTER_OFFSET(r_points_offset, stride);
  }

  BLI_assert((float *)POINTER_OFFSET(r_points, points_len * stride) == r_points_offset);
  UNUSED_VARS_NDEBUG(points_len);
}

void BKE_curve_forward_diff_bezier(
    float q0, float q1, float q2, float q3, float *p, int it, int stride)
{
  float rt0, rt1, rt2, rt3, f;
  int a;

  f = float(it);
  rt0 = q0;
  rt1 = 3.0f * (q1 - q0) / f;
  f *= f;
  rt2 = 3.0f * (q0 - 2.0f * q1 + q2) / f;
  f *= it;
  rt3 = (q3 - q0 + 3.0f * (q1 - q2)) / f;

  q0 = rt0;
  q1 = rt1 + rt2 + rt3;
  q2 = 2 * rt2 + 6 * rt3;
  q3 = 6 * rt3;

  for (a = 0; a <= it; a++) {
    *p = q0;
    p = static_cast<float *> POINTER_OFFSET(p, stride);
    q0 += q1;
    q1 += q2;
    q2 += q3;
  }
}

void BKE_curve_forward_diff_tangent_bezier(
    float q0, float q1, float q2, float q3, float *p, int it, int stride)
{
  float rt0, rt1, rt2, f;
  int a;

  f = 1.0f / float(it);

  rt0 = 3.0f * (q1 - q0);
  rt1 = f * (3.0f * (q3 - q0) + 9.0f * (q1 - q2));
  rt2 = 6.0f * (q0 + q2) - 12.0f * q1;

  q0 = rt0;
  q1 = f * (rt1 + rt2);
  q2 = 2.0f * f * rt1;

  for (a = 0; a <= it; a++) {
    *p = q0;
    p = static_cast<float *> POINTER_OFFSET(p, stride);
    q0 += q1;
    q1 += q2;
  }
}

static void forward_diff_bezier_cotangent(const float p0[3],
                                          const float p1[3],
                                          const float p2[3],
                                          const float p3[3],
                                          float p[3],
                                          int it,
                                          int stride)
{
  /* note that these are not perpendicular to the curve
   * they need to be rotated for this,
   *
   * This could also be optimized like BKE_curve_forward_diff_bezier */
  for (int a = 0; a <= it; a++) {
    float t = float(a) / float(it);

    for (int i = 0; i < 3; i++) {
      p[i] = (-6.0f * t + 6.0f) * p0[i] + (18.0f * t - 12.0f) * p1[i] +
             (-18.0f * t + 6.0f) * p2[i] + (6.0f * t) * p3[i];
    }
    normalize_v3(p);
    p = static_cast<float *> POINTER_OFFSET(p, stride);
  }
}

static int cu_isectLL(const float v1[3],
                      const float v2[3],
                      const float v3[3],
                      const float v4[3],
                      short cox,
                      short coy,
                      float *lambda,
                      float *mu,
                      float vec[3])
{
  /* return:
   * -1: collinear
   *  0: no intersection of segments
   *  1: exact intersection of segments
   *  2: cross-intersection of segments
   */
  float deler;

  deler = (v1[cox] - v2[cox]) * (v3[coy] - v4[coy]) - (v3[cox] - v4[cox]) * (v1[coy] - v2[coy]);
  if (deler == 0.0f) {
    return -1;
  }

  *lambda = (v1[coy] - v3[coy]) * (v3[cox] - v4[cox]) - (v1[cox] - v3[cox]) * (v3[coy] - v4[coy]);
  *lambda = -(*lambda / deler);

  deler = v3[coy] - v4[coy];
  if (deler == 0) {
    deler = v3[cox] - v4[cox];
    *mu = -(*lambda * (v2[cox] - v1[cox]) + v1[cox] - v3[cox]) / deler;
  }
  else {
    *mu = -(*lambda * (v2[coy] - v1[coy]) + v1[coy] - v3[coy]) / deler;
  }
  vec[cox] = *lambda * (v2[cox] - v1[cox]) + v1[cox];
  vec[coy] = *lambda * (v2[coy] - v1[coy]) + v1[coy];

  if (*lambda >= 0.0f && *lambda <= 1.0f && *mu >= 0.0f && *mu <= 1.0f) {
    if (*lambda == 0.0f || *lambda == 1.0f || *mu == 0.0f || *mu == 1.0f) {
      return 1;
    }
    return 2;
  }
  return 0;
}

static bool bevelinside(const BevList *bl1, const BevList *bl2)
{
  /* is bl2 INSIDE bl1 ? with left-right method and "lambda's" */
  /* returns '1' if correct hole. */
  BevPoint *bevp, *prevbevp;
  float min, max, vec[3], hvec1[3], hvec2[3], lab, mu;
  int nr, links = 0, rechts = 0, mode;

  /* take first vertex of possible hole */

  bevp = bl2->bevpoints;
  hvec1[0] = bevp->vec[0];
  hvec1[1] = bevp->vec[1];
  hvec1[2] = 0.0;
  copy_v3_v3(hvec2, hvec1);
  hvec2[0] += 1000;

  /* test it with all edges of potential surrounding poly */
  /* count number of transitions left-right. */

  bevp = bl1->bevpoints;
  nr = bl1->nr;
  prevbevp = bevp + (nr - 1);

  while (nr--) {
    min = prevbevp->vec[1];
    max = bevp->vec[1];
    if (max < min) {
      min = max;
      max = prevbevp->vec[1];
    }
    if (min != max) {
      if (min <= hvec1[1] && max >= hvec1[1]) {
        /* there's a transition, calc intersection point */
        mode = cu_isectLL(prevbevp->vec, bevp->vec, hvec1, hvec2, 0, 1, &lab, &mu, vec);
        /* if lab==0.0 or lab==1.0 then the edge intersects exactly a transition
         * only allow for one situation: we choose lab= 1.0
         */
        if (mode >= 0 && lab != 0.0f) {
          if (vec[0] < hvec1[0]) {
            links++;
          }
          else {
            rechts++;
          }
        }
      }
    }
    prevbevp = bevp;
    bevp++;
  }

  return (links & 1) && (rechts & 1);
}

struct BevelSort {
  BevList *bl;
  float left;
  int dir;
};

static int vergxcobev(const void *a1, const void *a2)
{
  const BevelSort *x1 = static_cast<BevelSort *>(const_cast<void *>(a1)),
                  *x2 = static_cast<BevelSort *>(const_cast<void *>(a2));

  if (x1->left > x2->left) {
    return 1;
  }
  if (x1->left < x2->left) {
    return -1;
  }
  return 0;
}

/* this function cannot be replaced with atan2, but why? */

static void calc_bevel_sin_cos(
    float x1, float y1, float x2, float y2, float *r_sina, float *r_cosa)
{
  float t01, t02, x3, y3;

  t01 = sqrtf(x1 * x1 + y1 * y1);
  t02 = sqrtf(x2 * x2 + y2 * y2);
  if (t01 == 0.0f) {
    t01 = 1.0f;
  }
  if (t02 == 0.0f) {
    t02 = 1.0f;
  }

  x1 /= t01;
  y1 /= t01;
  x2 /= t02;
  y2 /= t02;

  t02 = x1 * x2 + y1 * y2;
  if (fabsf(t02) >= 1.0f) {
    t02 = M_PI_2;
  }
  else {
    t02 = safe_acosf(t02) / 2.0f;
  }

  t02 = sinf(t02);
  if (t02 == 0.0f) {
    t02 = 1.0f;
  }

  x3 = x1 - x2;
  y3 = y1 - y2;
  if (x3 == 0 && y3 == 0) {
    x3 = y1;
    y3 = -x1;
  }
  else {
    t01 = sqrtf(x3 * x3 + y3 * y3);
    x3 /= t01;
    y3 /= t01;
  }

  *r_sina = -y3 / t02;
  *r_cosa = x3 / t02;
}

static void tilt_bezpart(const BezTriple *prevbezt,
                         const BezTriple *bezt,
                         const Nurb *nu,
                         float *tilt_array,
                         float *radius_array,
                         float *weight_array,
                         int resolu,
                         int stride)
{
  const BezTriple *pprev, *next, *last;
  float fac, dfac, t[4];
  int a;

  if (tilt_array == nullptr && radius_array == nullptr) {
    return;
  }

  last = nu->bezt + (nu->pntsu - 1);

  /* returns a point */
  if (prevbezt == nu->bezt) {
    if (nu->flagu & CU_NURB_CYCLIC) {
      pprev = last;
    }
    else {
      pprev = prevbezt;
    }
  }
  else {
    pprev = prevbezt - 1;
  }

  /* next point */
  if (bezt == last) {
    if (nu->flagu & CU_NURB_CYCLIC) {
      next = nu->bezt;
    }
    else {
      next = bezt;
    }
  }
  else {
    next = bezt + 1;
  }

  fac = 0.0;
  dfac = 1.0f / float(resolu);

  for (a = 0; a < resolu; a++, fac += dfac) {
    if (tilt_array) {
      if (nu->tilt_interp == KEY_CU_EASE) {
        /* May as well support for tilt also 2.47 ease interp. */
        *tilt_array = prevbezt->tilt +
                      (bezt->tilt - prevbezt->tilt) * (3.0f * fac * fac - 2.0f * fac * fac * fac);
      }
      else {
        key_curve_position_weights(fac, t, KeyInterpolationType(nu->tilt_interp));
        *tilt_array = t[0] * pprev->tilt + t[1] * prevbezt->tilt + t[2] * bezt->tilt +
                      t[3] * next->tilt;
      }

      tilt_array = static_cast<float *> POINTER_OFFSET(tilt_array, stride);
    }

    if (radius_array) {
      if (nu->radius_interp == KEY_CU_EASE) {
        /* Support 2.47 ease interp
         * NOTE: this only takes the 2 points into account,
         * giving much more localized results to changes in radius, sometimes you want that. */
        *radius_array = prevbezt->radius + (bezt->radius - prevbezt->radius) *
                                               (3.0f * fac * fac - 2.0f * fac * fac * fac);
      }
      else {

        /* reuse interpolation from tilt if we can */
        if (tilt_array == nullptr || nu->tilt_interp != nu->radius_interp) {
          key_curve_position_weights(fac, t, KeyInterpolationType(nu->radius_interp));
        }
        *radius_array = t[0] * pprev->radius + t[1] * prevbezt->radius + t[2] * bezt->radius +
                        t[3] * next->radius;
      }

      radius_array = static_cast<float *> POINTER_OFFSET(radius_array, stride);
    }

    if (weight_array) {
      /* Basic interpolation for now, could copy tilt interp too. */
      *weight_array = prevbezt->weight + (bezt->weight - prevbezt->weight) *
                                             (3.0f * fac * fac - 2.0f * fac * fac * fac);

      weight_array = static_cast<float *> POINTER_OFFSET(weight_array, stride);
    }
  }
}

/* `make_bevel_list_3D_*` functions, at a minimum these must
 * fill in the #BevPoint.quat and #BevPoint.dir values. */

/** Utility for `make_bevel_list_3D_*` functions. */
static void bevel_list_calc_bisect(BevList *bl)
{
  BevPoint *bevp2, *bevp1, *bevp0;
  int nr;
  const bool is_cyclic = bl->poly != -1;

  if (is_cyclic) {
    bevp2 = bl->bevpoints;
    bevp1 = bevp2 + (bl->nr - 1);
    bevp0 = bevp1 - 1;
    nr = bl->nr;
  }
  else {
    /* If spline is not cyclic, direction of first and
     * last bevel points matches direction of CV handle.
     *
     * This is getting calculated earlier when we know
     * CV's handles and here we might simply skip evaluation
     * of direction for this guys.
     */

    bevp0 = bl->bevpoints;
    bevp1 = bevp0 + 1;
    bevp2 = bevp1 + 1;

    nr = bl->nr - 2;
  }

  while (nr--) {
    /* totally simple */
    bisect_v3_v3v3v3(bevp1->dir, bevp0->vec, bevp1->vec, bevp2->vec);

    bevp0 = bevp1;
    bevp1 = bevp2;
    bevp2++;
  }

  /* In the unlikely situation that handles define a zeroed direction,
   * calculate it from the adjacent points, see #80742.
   *
   * Only do this as a fallback since we typically want the end-point directions
   * to be exactly aligned with the handles at the end-point, see #83117. */
  if (is_cyclic == false) {
    bevp0 = &bl->bevpoints[0];
    bevp1 = &bl->bevpoints[1];
    if (is_zero_v3(bevp0->dir)) [[unlikely]] {
      sub_v3_v3v3(bevp0->dir, bevp1->vec, bevp0->vec);
      if (normalize_v3(bevp0->dir) == 0.0f) {
        copy_v3_v3(bevp0->dir, bevp1->dir);
      }
    }

    bevp0 = &bl->bevpoints[bl->nr - 2];
    bevp1 = &bl->bevpoints[bl->nr - 1];
    if (is_zero_v3(bevp1->dir)) [[unlikely]] {
      sub_v3_v3v3(bevp1->dir, bevp1->vec, bevp0->vec);
      if (normalize_v3(bevp1->dir) == 0.0f) {
        copy_v3_v3(bevp1->dir, bevp0->dir);
      }
    }
  }
}
static void bevel_list_flip_tangents(BevList *bl)
{
  BevPoint *bevp2, *bevp1, *bevp0;
  int nr;

  bevp2 = bl->bevpoints;
  bevp1 = bevp2 + (bl->nr - 1);
  bevp0 = bevp1 - 1;

  nr = bl->nr;
  while (nr--) {
    if (angle_normalized_v3v3(bevp0->tan, bevp1->tan) > DEG2RADF(90.0f)) {
      negate_v3(bevp1->tan);
    }

    bevp0 = bevp1;
    bevp1 = bevp2;
    bevp2++;
  }
}
/* apply user tilt */
static void bevel_list_apply_tilt(BevList *bl)
{
  BevPoint *bevp2, *bevp1;
  int nr;
  float q[4];

  bevp2 = bl->bevpoints;
  bevp1 = bevp2 + (bl->nr - 1);

  nr = bl->nr;
  while (nr--) {
    axis_angle_to_quat(q, bevp1->dir, bevp1->tilt);
    mul_qt_qtqt(bevp1->quat, q, bevp1->quat);
    normalize_qt(bevp1->quat);

    bevp1 = bevp2;
    bevp2++;
  }
}
/**
 * Smooth quaternions, this function should be optimized,
 * it can get slow with many iterations.
 */
static void bevel_list_smooth(BevList *bl, int smooth_iter)
{
  BevPoint *bevp2, *bevp1, *bevp0;
  int nr;

  float q[4];
  float bevp0_quat[4];
  int a;

  for (a = 0; a < smooth_iter; a++) {
    bevp2 = bl->bevpoints;
    bevp1 = bevp2 + (bl->nr - 1);
    bevp0 = bevp1 - 1;

    nr = bl->nr;

    if (bl->poly == -1) { /* check its not cyclic */
      /* Skip the first point. */
      // bevp0 = bevp1;
      bevp1 = bevp2;
      bevp2++;
      nr--;

      bevp0 = bevp1;
      bevp1 = bevp2;
      bevp2++;
      nr--;
    }

    copy_qt_qt(bevp0_quat, bevp0->quat);

    while (nr--) {
      /* Interpolate quaternions. */
      float zaxis[3] = {0, 0, 1}, cross[3], q2[4];
      interp_qt_qtqt(q, bevp0_quat, bevp2->quat, 0.5);
      normalize_qt(q);

      mul_qt_v3(q, zaxis);
      cross_v3_v3v3(cross, zaxis, bevp1->dir);
      axis_angle_to_quat(q2, cross, angle_normalized_v3v3(zaxis, bevp1->dir));
      normalize_qt(q2);

      copy_qt_qt(bevp0_quat, bevp1->quat);
      mul_qt_qtqt(q, q2, q);
      interp_qt_qtqt(bevp1->quat, bevp1->quat, q, 0.5);
      normalize_qt(bevp1->quat);

      // bevp0 = bevp1; /* UNUSED */
      bevp1 = bevp2;
      bevp2++;
    }
  }
}

static void make_bevel_list_3D_zup(BevList *bl)
{
  BevPoint *bevp = bl->bevpoints;
  int nr = bl->nr;

  bevel_list_calc_bisect(bl);

  while (nr--) {
    vec_to_quat(bevp->quat, bevp->dir, 5, 1);
    bevp++;
  }
}

static void minimum_twist_between_two_points(BevPoint *bevp_curr, const BevPoint *bevp_prev)
{
  float angle = angle_normalized_v3v3(bevp_prev->dir, bevp_curr->dir);

  if (angle > 0.0f) { /* otherwise we can keep as is */
    float q[4];
    float cross_tmp[3];
    cross_v3_v3v3(cross_tmp, bevp_prev->dir, bevp_curr->dir);
    axis_angle_to_quat(q, cross_tmp, angle);
    mul_qt_qtqt(bevp_curr->quat, q, bevp_prev->quat);
  }
  else {
    copy_qt_qt(bevp_curr->quat, bevp_prev->quat);
  }
}

static void make_bevel_list_3D_minimum_twist(BevList *bl)
{
  BevPoint *bevp2, *bevp1, *bevp0; /* Standard for all make_bevel_list_3D_* functions. */
  int nr;
  float q[4];
  const bool is_cyclic = bl->poly != -1;
  /* NOTE(@ideasman42): For non-cyclic curves only initialize the first direction
   * (via `vec_to_quat`), necessary for symmetry, see #71137.
   * Otherwise initialize the first and second points before propagating rotation forward.
   * This is historical as changing this can cause significantly different output.
   * Specifically: `deform_modifiers` test: (`CurveMeshDeform`).
   *
   * While it would seem correct to only use the first point for non-cyclic curves as well
   * the end-points direction is initialized from the input handles (instead of the directions
   * between points), there is often a bigger difference in the first and second directions
   * than you'd otherwise expect. So using only the first direction breaks compatibility
   * enough it's best to leave it as-is. */
  const int nr_init = bl->nr - (is_cyclic ? 1 : 2);

  bevel_list_calc_bisect(bl);

  bevp2 = bl->bevpoints;
  bevp1 = bevp2 + (bl->nr - 1);
  bevp0 = bevp1 - 1;

  nr = bl->nr;
  while (nr--) {

    if (nr >= nr_init) {
      /* Initialize the rotation, otherwise propagate the previous rotation forward. */
      vec_to_quat(bevp1->quat, bevp1->dir, 5, 1);
    }
    else {
      minimum_twist_between_two_points(bevp1, bevp0);
    }

    bevp0 = bevp1;
    bevp1 = bevp2;
    bevp2++;
  }

  if (bl->poly != -1) { /* check for cyclic */

    /* Need to correct for the start/end points not matching
     * do this by calculating the tilt angle difference, then apply
     * the rotation gradually over the entire curve.
     *
     * Note that the split is between last and second last, rather than first/last as you'd expect.
     *
     * real order is like this
     * 0,1,2,3,4 --> 1,2,3,4,0
     *
     * This is why we compare last with second last.
     */
    float vec_1[3] = {0, 1, 0}, vec_2[3] = {0, 1, 0}, angle, ang_fac, cross_tmp[3];

    BevPoint *bevp_first;
    BevPoint *bevp_last;

    bevp_first = bl->bevpoints;
    bevp_first += bl->nr - 1;
    bevp_last = bevp_first;
    bevp_last--;

    /* Quaternions and vectors are normalized, should not need to re-normalize. */
    mul_qt_v3(bevp_first->quat, vec_1);
    mul_qt_v3(bevp_last->quat, vec_2);
    normalize_v3(vec_1);
    normalize_v3(vec_2);

    /* align the vector, can avoid this and it looks 98% OK but
     * better to align the angle quat roll's before comparing */
    {
      cross_v3_v3v3(cross_tmp, bevp_last->dir, bevp_first->dir);
      angle = angle_normalized_v3v3(bevp_first->dir, bevp_last->dir);
      axis_angle_to_quat(q, cross_tmp, angle);
      mul_qt_v3(q, vec_2);
    }

    angle = angle_normalized_v3v3(vec_1, vec_2);

    /* flip rotation if needs be */
    cross_v3_v3v3(cross_tmp, vec_1, vec_2);
    normalize_v3(cross_tmp);
    if (angle_normalized_v3v3(bevp_first->dir, cross_tmp) < DEG2RADF(90.0f)) {
      angle = -angle;
    }

    bevp2 = bl->bevpoints;
    bevp1 = bevp2 + (bl->nr - 1);
    bevp0 = bevp1 - 1;

    nr = bl->nr;
    while (nr--) {
      ang_fac = angle * (1.0f - (float(nr) / bl->nr)); /* also works */

      axis_angle_to_quat(q, bevp1->dir, ang_fac);
      mul_qt_qtqt(bevp1->quat, q, bevp1->quat);

      bevp0 = bevp1;
      bevp1 = bevp2;
      bevp2++;
    }
  }
  else {
    /* Need to correct quat for the first/last point,
     * this is so because previously it was only calculated
     * using its own direction, which might not correspond
     * the twist of neighbor point.
     */
    bevp1 = bl->bevpoints;
    bevp0 = bevp1 + 1;
    minimum_twist_between_two_points(bevp1, bevp0);

    bevp2 = bl->bevpoints;
    bevp1 = bevp2 + (bl->nr - 1);
    bevp0 = bevp1 - 1;
    minimum_twist_between_two_points(bevp1, bevp0);
  }
}

static void make_bevel_list_3D_tangent(BevList *bl)
{
  BevPoint *bevp2, *bevp1, *bevp0; /* Standard for all make_bevel_list_3D_* functions. */
  int nr;

  float bevp0_tan[3];

  bevel_list_calc_bisect(bl);
  bevel_list_flip_tangents(bl);

  /* correct the tangents */
  bevp2 = bl->bevpoints;
  bevp1 = bevp2 + (bl->nr - 1);
  bevp0 = bevp1 - 1;

  nr = bl->nr;
  while (nr--) {
    float cross_tmp[3];
    cross_v3_v3v3(cross_tmp, bevp1->tan, bevp1->dir);
    cross_v3_v3v3(bevp1->tan, cross_tmp, bevp1->dir);
    normalize_v3(bevp1->tan);

    bevp0 = bevp1;
    bevp1 = bevp2;
    bevp2++;
  }

  /* now for the real twist calc */
  bevp2 = bl->bevpoints;
  bevp1 = bevp2 + (bl->nr - 1);
  bevp0 = bevp1 - 1;

  copy_v3_v3(bevp0_tan, bevp0->tan);

  nr = bl->nr;
  while (nr--) {
    /* make perpendicular, modify tan in place, is ok */
    float cross_tmp[3];
    const float zero[3] = {0, 0, 0};

    cross_v3_v3v3(cross_tmp, bevp1->tan, bevp1->dir);
    normalize_v3(cross_tmp);
    tri_to_quat(bevp1->quat, zero, cross_tmp, bevp1->tan); /* XXX: could be faster. */

    // bevp0 = bevp1; /* UNUSED */
    bevp1 = bevp2;
    bevp2++;
  }
}

static void make_bevel_list_3D(BevList *bl, int smooth_iter, int twist_mode)
{
  switch (twist_mode) {
    case CU_TWIST_TANGENT:
      make_bevel_list_3D_tangent(bl);
      break;
    case CU_TWIST_MINIMUM:
      make_bevel_list_3D_minimum_twist(bl);
      break;
    default: /* CU_TWIST_Z_UP default, pre 2.49c */
      make_bevel_list_3D_zup(bl);
      break;
  }

  if (smooth_iter) {
    bevel_list_smooth(bl, smooth_iter);
  }

  bevel_list_apply_tilt(bl);
}

/* only for 2 points */
static void make_bevel_list_segment_3D(BevList *bl)
{
  float q[4];

  BevPoint *bevp2 = bl->bevpoints;
  BevPoint *bevp1 = bevp2 + 1;

  /* simple quat/dir */
  sub_v3_v3v3(bevp1->dir, bevp1->vec, bevp2->vec);
  normalize_v3(bevp1->dir);

  vec_to_quat(bevp1->quat, bevp1->dir, 5, 1);
  axis_angle_to_quat(q, bevp1->dir, bevp1->tilt);
  mul_qt_qtqt(bevp1->quat, q, bevp1->quat);
  normalize_qt(bevp1->quat);

  copy_v3_v3(bevp2->dir, bevp1->dir);
  vec_to_quat(bevp2->quat, bevp2->dir, 5, 1);
  axis_angle_to_quat(q, bevp2->dir, bevp2->tilt);
  mul_qt_qtqt(bevp2->quat, q, bevp2->quat);
  normalize_qt(bevp2->quat);
}

/* only for 2 points */
static void make_bevel_list_segment_2D(BevList *bl)
{
  BevPoint *bevp2 = bl->bevpoints;
  BevPoint *bevp1 = bevp2 + 1;

  const float x1 = bevp1->vec[0] - bevp2->vec[0];
  const float y1 = bevp1->vec[1] - bevp2->vec[1];

  calc_bevel_sin_cos(x1, y1, -x1, -y1, &(bevp1->sina), &(bevp1->cosa));
  bevp2->sina = bevp1->sina;
  bevp2->cosa = bevp1->cosa;

  /* fill in dir & quat */
  make_bevel_list_segment_3D(bl);
}

static void make_bevel_list_2D(BevList *bl)
{
  /* NOTE(@ideasman42): `bevp->dir` and `bevp->quat` are not needed for beveling but are
   * used when making a path from a 2D curve, therefore they need to be set. */

  BevPoint *bevp0, *bevp1, *bevp2;
  int nr;

  if (bl->poly != -1) {
    bevp2 = bl->bevpoints;
    bevp1 = bevp2 + (bl->nr - 1);
    bevp0 = bevp1 - 1;
    nr = bl->nr;
  }
  else {
    bevp0 = bl->bevpoints;
    bevp1 = bevp0 + 1;
    bevp2 = bevp1 + 1;

    nr = bl->nr - 2;
  }

  while (nr--) {
    const float x1 = bevp1->vec[0] - bevp0->vec[0];
    const float x2 = bevp1->vec[0] - bevp2->vec[0];
    const float y1 = bevp1->vec[1] - bevp0->vec[1];
    const float y2 = bevp1->vec[1] - bevp2->vec[1];

    calc_bevel_sin_cos(x1, y1, x2, y2, &(bevp1->sina), &(bevp1->cosa));

    /* from: make_bevel_list_3D_zup, could call but avoid a second loop.
     * no need for tricky tilt calculation as with 3D curves */
    bisect_v3_v3v3v3(bevp1->dir, bevp0->vec, bevp1->vec, bevp2->vec);
    vec_to_quat(bevp1->quat, bevp1->dir, 5, 1);
    /* done with inline make_bevel_list_3D_zup */

    bevp0 = bevp1;
    bevp1 = bevp2;
    bevp2++;
  }

  /* correct non-cyclic cases */
  if (bl->poly == -1) {
    BevPoint *bevp;
    float angle;

    /* first */
    bevp = bl->bevpoints;
    angle = atan2f(bevp->dir[0], bevp->dir[1]) - float(M_PI_2);
    bevp->sina = sinf(angle);
    bevp->cosa = cosf(angle);
    vec_to_quat(bevp->quat, bevp->dir, 5, 1);

    /* last */
    bevp = bl->bevpoints;
    bevp += (bl->nr - 1);
    angle = atan2f(bevp->dir[0], bevp->dir[1]) - float(M_PI_2);
    bevp->sina = sinf(angle);
    bevp->cosa = cosf(angle);
    vec_to_quat(bevp->quat, bevp->dir, 5, 1);
  }
}

static void bevlist_firstlast_direction_calc_from_bpoint(const Nurb *nu, BevList *bl)
{
  if (nu->pntsu > 1) {
    BPoint *first_bp = nu->bp, *last_bp = nu->bp + (nu->pntsu - 1);
    BevPoint *first_bevp, *last_bevp;

    first_bevp = bl->bevpoints;
    last_bevp = first_bevp + (bl->nr - 1);

    sub_v3_v3v3(first_bevp->dir, (first_bp + 1)->vec, first_bp->vec);
    normalize_v3(first_bevp->dir);

    sub_v3_v3v3(last_bevp->dir, last_bp->vec, (last_bp - 1)->vec);
    normalize_v3(last_bevp->dir);
  }
}

void BKE_curve_bevelList_free(ListBaseT<BevList> *bev)
{
  for (BevList &bl : bev->items_mutable()) {
    if (bl.seglen != nullptr) {
      MEM_delete(bl.seglen);
    }
    if (bl.segbevcount != nullptr) {
      MEM_delete(bl.segbevcount);
    }
    if (bl.bevpoints != nullptr) {
      MEM_delete(bl.bevpoints);
    }
    MEM_delete(&bl);
  }

  bev->clear_no_delete();
}

void BKE_curve_bevelList_make(Object *ob, const ListBaseT<Nurb> *nurbs, const bool for_render)
{
  /* - Convert all curves to polys, with indication of resolution and flags for double-vertices.
   * - Possibly; do a smart vertex removal (in case #Nurb).
   * - Separate in individual blocks with #BoundBox.
   * - Auto-hole detection.
   */

  /* This function needs an object, because of `tflag` and `upflag`. */
  Curve *cu = id_cast<Curve *>(ob->data);
  BezTriple *bezt, *prevbezt;
  BPoint *bp;
  BevList *blnew;
  BevPoint *bevp2, *bevp1 = nullptr, *bevp0;
  const float threshold = 0.00001f;
  float min, inp;
  float *seglen = nullptr;
  BevelSort *sortdata, *sd, *sd1;
  int a, b, nr, poly, resolu = 0, len = 0, segcount;
  int *segbevcount;
  bool do_tilt, do_radius, do_weight;
  bool is_editmode = false;
  ListBaseT<BevList> *bev;

  /* segbevcount also requires seglen. */
  const bool need_seglen = ELEM(
                               cu->bevfac1_mapping, CU_BEVFAC_MAP_SEGMENT, CU_BEVFAC_MAP_SPLINE) ||
                           ELEM(cu->bevfac2_mapping, CU_BEVFAC_MAP_SEGMENT, CU_BEVFAC_MAP_SPLINE);

  bev = &ob->runtime->curve_cache->bev;

#if 0
  /* do we need to calculate the radius for each point? */
  do_radius = (cu->bevobj || cu->taperobj || (cu->flag & CU_FRONT) || (cu->flag & CU_BACK)) ? 0 :
                                                                                              1;
#endif

  /* STEP 1: MAKE POLYS */

  BKE_curve_bevelList_free(&ob->runtime->curve_cache->bev);
  std::set<int> sketch_chained;
  if (BKE_sketch_id_has(&cu->id)) {
    for (const Nurb &nu : *nurbs) {
      if (nu.charidx <= 0 || sketch_chained.count(int(nu.charidx)) != 0) {
        continue;
      }
      int run = 0;
      for (const Nurb &other : *nurbs) {
        if (other.charidx == nu.charidx) {
          run++;
        }
      }
      if (run < 2) {
        continue;
      }
      std::vector<BevPoint> samples;
      auto push_co = [&](const float co[3], float radius, float weight, float tilt) {
        if (!samples.empty() && len_v3v3(samples.back().vec, co) <= 1.0e-5f) {
          return;
        }
        BevPoint pt{};
        copy_v3_v3(pt.vec, co);
        pt.radius = radius;
        pt.weight = weight;
        pt.tilt = tilt;
        samples.push_back(pt);
      };
      for (const Nurb &part : *nurbs) {
        if (part.charidx != nu.charidx || part.bp == nullptr) {
          continue;
        }
        if (part.orderu <= 2) {
          for (int i = 0; i < part.pntsu; i++) {
            push_co(part.bp[i].vec, part.bp[i].radius, part.bp[i].weight, part.bp[i].tilt);
          }
        }
        else {
          const int res = std::max(int(resolu > 0 ? resolu : part.resolu), 2);
          const int len = res * std::max(SEGMENTSU(&part), 1);
          BevPoint *tmp = MEM_calloc_arrayN<BevPoint>(size_t(len), __func__);
          BKE_nurb_makeCurve(&part,
                             tmp->vec,
                             &tmp->tilt,
                             &tmp->radius,
                             &tmp->weight,
                             res,
                             int(sizeof(BevPoint)),
                             cu->tess_mode);
          for (int i = 0; i < len; i++) {
            push_co(tmp[i].vec, tmp[i].radius, tmp[i].weight, tmp[i].tilt);
          }
          MEM_freeN(tmp);
        }
      }
      bool closed = false;
      if (samples.size() >= 2 && len_v3v3(samples.front().vec, samples.back().vec) <= 1.0e-4f) {
        samples.pop_back();
        closed = true;
      }
      if (samples.size() >= 2) {
        BevList *bl = MEM_new<BevList>(__func__);
        bl->bevpoints = MEM_new_array_zeroed<BevPoint>(samples.size(), __func__);
        for (int i = 0; i < int(samples.size()); i++) {
          bl->bevpoints[i] = samples[size_t(i)];
        }
        bl->nr = int(samples.size());
        bl->poly = closed ? 0 : -1;
        bl->charidx = nu.charidx;
        BLI_addtail(bev, bl);
        sketch_chained.insert(int(nu.charidx));
      }
    }
  }
  if (cu->editnurb && ob->type != OB_FONT) {
    is_editmode = true;
  }

  for (const Nurb &nu : *nurbs) {
    if (nu.charidx > 0 && sketch_chained.count(int(nu.charidx)) != 0) {
      continue;
    }
    if (nu.hide && is_editmode) {
      continue;
    }

    /* check we are a single point? also check we are not a surface and that the orderu is sane,
     * enforced in the UI but can go wrong possibly */
    if (!BKE_nurb_check_valid_u(&nu)) {
      BevList *bl = MEM_new<BevList>("makeBevelList1");
      bl->bevpoints = MEM_new_array_zeroed<BevPoint>(1, "makeBevelPoints1");
      BLI_addtail(bev, bl);
      bl->nr = 0;
      bl->charidx = nu.charidx;
      continue;
    }

    /* Tilt, as the rotation angle of curve control points, is only calculated for 3D curves,
     * (since this transformation affects the 3D space). */
    do_tilt = (cu->flag & CU_3D) != 0;

    /* Normal display uses the radius, better just to calculate them. */
    do_radius = CU_DO_RADIUS(cu, nu);

    do_weight = true;

    BevPoint *bevp;

    if (for_render && cu->resolu_ren != 0) {
      resolu = cu->resolu_ren;
    }
    else {
      resolu = nu.resolu;
    }

    segcount = SEGMENTSU(&nu);

    if (nu.type == CU_POLY) {
      len = nu.pntsu;
      BevList *bl = MEM_new<BevList>(__func__);
      bl->bevpoints = MEM_new_array_zeroed<BevPoint>(len, __func__);
      if (need_seglen && (nu.flagu & CU_NURB_CYCLIC) == 0) {
        bl->seglen = MEM_new_array_uninitialized<float>(size_t(segcount), __func__);
        bl->segbevcount = MEM_new_array_uninitialized<int>(size_t(segcount), __func__);
      }
      BLI_addtail(bev, bl);

      bl->poly = (nu.flagu & CU_NURB_CYCLIC) ? 0 : -1;
      bl->nr = len;
      bl->dupe_nr = 0;
      bl->charidx = nu.charidx;
      bevp = bl->bevpoints;
      bevp->offset = 0;
      bp = nu.bp;
      seglen = bl->seglen;
      segbevcount = bl->segbevcount;

      while (len--) {
        copy_v3_v3(bevp->vec, bp->vec);
        bevp->tilt = bp->tilt;
        bevp->radius = bp->radius;
        bevp->weight = bp->weight;
        bp++;
        if (seglen != nullptr && len != 0) {
          *seglen = len_v3v3(bevp->vec, bp->vec);
          bevp++;
          bevp->offset = *seglen;
          if (*seglen > threshold) {
            *segbevcount = 1;
          }
          else {
            *segbevcount = 0;
          }
          seglen++;
          segbevcount++;
        }
        else {
          bevp++;
        }
      }

      if ((nu.flagu & CU_NURB_CYCLIC) == 0) {
        bevlist_firstlast_direction_calc_from_bpoint(&nu, bl);
      }
    }
    else if (nu.type == CU_BEZIER) {
      /* in case last point is not cyclic */
      len = segcount * resolu + 1;

      BevList *bl = MEM_new<BevList>(__func__);
      bl->bevpoints = MEM_new_array_zeroed<BevPoint>(len, __func__);
      if (need_seglen && (nu.flagu & CU_NURB_CYCLIC) == 0) {
        bl->seglen = MEM_new_array_uninitialized<float>(size_t(segcount), __func__);
        bl->segbevcount = MEM_new_array_uninitialized<int>(size_t(segcount), __func__);
      }
      BLI_addtail(bev, bl);

      bl->poly = (nu.flagu & CU_NURB_CYCLIC) ? 0 : -1;
      bl->charidx = nu.charidx;

      bevp = bl->bevpoints;
      seglen = bl->seglen;
      segbevcount = bl->segbevcount;

      bevp->offset = 0;
      if (seglen != nullptr) {
        *seglen = 0;
        *segbevcount = 0;
      }

      a = nu.pntsu - 1;
      bezt = nu.bezt;
      if (nu.flagu & CU_NURB_CYCLIC) {
        a++;
        prevbezt = nu.bezt + (nu.pntsu - 1);
      }
      else {
        prevbezt = bezt;
        bezt++;
      }

      sub_v3_v3v3(bevp->dir, prevbezt->vec[2], prevbezt->vec[1]);
      normalize_v3(bevp->dir);

      BLI_assert(segcount >= a);

      while (a--) {
        if (prevbezt->h2 == HD_VECT && bezt->h1 == HD_VECT) {

          copy_v3_v3(bevp->vec, prevbezt->vec[1]);
          bevp->tilt = prevbezt->tilt;
          bevp->radius = prevbezt->radius;
          bevp->weight = prevbezt->weight;
          bevp->dupe_tag = false;
          bevp++;
          bl->nr++;
          bl->dupe_nr = 1;
          if (seglen != nullptr) {
            *seglen = len_v3v3(prevbezt->vec[1], bezt->vec[1]);
            bevp->offset = *seglen;
            seglen++;
            /* match segbevcount to the cleaned up bevel lists (see STEP 2) */
            if (bevp->offset > threshold) {
              *segbevcount = 1;
            }
            segbevcount++;
          }
        }
        else {
          /* Always do all three, to prevent data hanging around. */
          int j;

          /* #BevPoint must stay aligned to 4 so `sizeof(BevPoint) / sizeof(float)` works. */
          for (j = 0; j < 3; j++) {
            BKE_curve_forward_diff_bezier(prevbezt->vec[1][j],
                                          prevbezt->vec[2][j],
                                          bezt->vec[0][j],
                                          bezt->vec[1][j],
                                          &(bevp->vec[j]),
                                          resolu,
                                          sizeof(BevPoint));
          }

          /* If both arrays are `nullptr` do nothing. */
          tilt_bezpart(prevbezt,
                       bezt,
                       &nu,
                       do_tilt ? &bevp->tilt : nullptr,
                       do_radius ? &bevp->radius : nullptr,
                       do_weight ? &bevp->weight : nullptr,
                       resolu,
                       sizeof(BevPoint));

          if (cu->twist_mode == CU_TWIST_TANGENT) {
            forward_diff_bezier_cotangent(prevbezt->vec[1],
                                          prevbezt->vec[2],
                                          bezt->vec[0],
                                          bezt->vec[1],
                                          bevp->tan,
                                          resolu,
                                          sizeof(BevPoint));
          }

          /* `seglen`. */
          if (seglen != nullptr) {
            *seglen = 0;
            *segbevcount = 0;
            for (j = 0; j < resolu; j++) {
              bevp0 = bevp;
              bevp++;
              bevp->offset = len_v3v3(bevp0->vec, bevp->vec);
              /* Match `seglen` and `segbevcount` to the cleaned up bevel lists (see STEP 2). */
              if (bevp->offset > threshold) {
                *seglen += bevp->offset;
                *segbevcount += 1;
              }
            }
            seglen++;
            segbevcount++;
          }
          else {
            bevp += resolu;
          }
          bl->nr += resolu;
        }
        prevbezt = bezt;
        bezt++;
      }

      if ((nu.flagu & CU_NURB_CYCLIC) == 0) { /* not cyclic: endpoint */
        copy_v3_v3(bevp->vec, prevbezt->vec[1]);
        bevp->tilt = prevbezt->tilt;
        bevp->radius = prevbezt->radius;
        bevp->weight = prevbezt->weight;

        sub_v3_v3v3(bevp->dir, prevbezt->vec[1], prevbezt->vec[0]);
        normalize_v3(bevp->dir);

        bl->nr++;
      }
    }
    else if (nu.type == CU_NURBS) {
      if (nu.pntsv == 1) {
        len = (resolu * segcount);

        BevList *bl = MEM_new<BevList>(__func__);
        bl->bevpoints = MEM_new_array_zeroed<BevPoint>(len, __func__);
        if (need_seglen && (nu.flagu & CU_NURB_CYCLIC) == 0) {
          bl->seglen = MEM_new_array_uninitialized<float>(size_t(segcount), __func__);
          bl->segbevcount = MEM_new_array_uninitialized<int>(size_t(segcount), __func__);
        }
        BLI_addtail(bev, bl);
        bl->nr = len;
        bl->dupe_nr = 0;
        bl->poly = (nu.flagu & CU_NURB_CYCLIC) ? 0 : -1;
        bl->charidx = nu.charidx;

        bevp = bl->bevpoints;
        seglen = bl->seglen;
        segbevcount = bl->segbevcount;

        BKE_nurb_makeCurve(&nu,
                           &bevp->vec[0],
                           do_tilt ? &bevp->tilt : nullptr,
                           do_radius ? &bevp->radius : nullptr,
                           do_weight ? &bevp->weight : nullptr,
                           resolu,
                           sizeof(BevPoint),
                           cu->tess_mode);

        /* match seglen and segbevcount to the cleaned up bevel lists (see STEP 2) */
        if (seglen != nullptr) {
          nr = segcount;
          bevp0 = bevp;
          bevp++;
          while (nr) {
            int j;
            *seglen = 0;
            *segbevcount = 0;
            /* We keep last bevel segment zero-length. */
            for (j = 0; j < ((nr == 1) ? (resolu - 1) : resolu); j++) {
              bevp->offset = len_v3v3(bevp0->vec, bevp->vec);
              if (bevp->offset > threshold) {
                *seglen += bevp->offset;
                *segbevcount += 1;
              }
              bevp0 = bevp;
              bevp++;
            }
            seglen++;
            segbevcount++;
            nr--;
          }
        }

        if ((nu.flagu & CU_NURB_CYCLIC) == 0) {
          bevlist_firstlast_direction_calc_from_bpoint(&nu, bl);
        }
      }
    }
  }

  /* STEP 2: DOUBLE POINTS AND AUTOMATIC RESOLUTION, REDUCE DATABLOCKS */
  for (BevList &bl : *bev) {
    if (bl.nr == 0) { /* null bevel items come from single points */
      continue;
    }

    /* Scale the threshold so high resolution shapes don't get over reduced, see: #49850. */
    const float threshold_resolu = 0.00001f / resolu;
    const bool is_cyclic = bl.poly != -1;
    nr = bl.nr;
    if (is_cyclic) {
      bevp1 = bl.bevpoints;
      bevp0 = bevp1 + (nr - 1);
    }
    else {
      bevp0 = bl.bevpoints;
      bevp0->offset = 0;
      bevp1 = bevp0 + 1;
    }
    nr--;
    while (nr--) {
      if (seglen != nullptr) {
        if (fabsf(bevp1->offset) < threshold) {
          bevp0->dupe_tag = true;
          bl.dupe_nr++;
        }
      }
      else {
        if (compare_v3v3(bevp0->vec, bevp1->vec, threshold_resolu)) {
          bevp0->dupe_tag = true;
          bl.dupe_nr++;
        }
      }
      bevp0 = bevp1;
      bevp1++;
    }
  }

  for (BevList &bl : bev->items_mutable()) {
    if (bl.nr == 0 || bl.dupe_nr == 0) {
      continue;
    }

    nr = bl.nr - bl.dupe_nr + 1; /* +1 because vector-bezier sets flag too. */
    blnew = MEM_new<BevList>("makeBevelList4", bl);
    blnew->bevpoints = MEM_new_array_zeroed<BevPoint>(nr, "makeBevelPoints4");
    if (!blnew->bevpoints) {
      MEM_delete(blnew);
      break;
    }
    blnew->segbevcount = bl.segbevcount;
    blnew->seglen = bl.seglen;
    blnew->nr = 0;
    BLI_remlink(bev, &bl);
    BLI_insertlinkbefore(bev, bl.next, blnew); /* Ensure `bevlist` is tuned with `nurblist`. */
    bevp0 = bl.bevpoints;
    bevp1 = blnew->bevpoints;
    nr = bl.nr;
    while (nr--) {
      if (bevp0->dupe_tag == 0) {
        memcpy(bevp1, bevp0, sizeof(BevPoint));
        bevp1++;
        blnew->nr++;
      }
      bevp0++;
    }
    if (bl.bevpoints != nullptr) {
      MEM_delete(bl.bevpoints);
    }
    MEM_delete(&bl);
    blnew->dupe_nr = 0;
  }

  /* STEP 3: POLYS COUNT AND AUTOHOLE */
  poly = 0;
  for (BevList &bl : *bev) {
    if (bl.nr && bl.poly >= 0) {
      poly++;
      bl.poly = poly;
      bl.hole = 0;
    }
  }

  /* find extreme left points, also test (turning) direction */
  if (poly > 0) {
    sd = sortdata = MEM_new_array_uninitialized<BevelSort>(size_t(poly), __func__);
    for (BevList &bl : *bev) {
      if (bl.poly > 0) {
        BevPoint *bevp;

        bevp = bl.bevpoints;
        bevp1 = bl.bevpoints;
        min = bevp1->vec[0];
        nr = bl.nr;
        while (nr--) {
          if (min > bevp->vec[0]) {
            min = bevp->vec[0];
            bevp1 = bevp;
          }
          bevp++;
        }
        sd->bl = &bl;
        sd->left = min;

        bevp = bl.bevpoints;
        if (bevp1 == bevp) {
          bevp0 = bevp + (bl.nr - 1);
        }
        else {
          bevp0 = bevp1 - 1;
        }
        bevp = bevp + (bl.nr - 1);
        if (bevp1 == bevp) {
          bevp2 = bl.bevpoints;
        }
        else {
          bevp2 = bevp1 + 1;
        }

        inp = ((bevp1->vec[0] - bevp0->vec[0]) * (bevp0->vec[1] - bevp2->vec[1]) +
               (bevp0->vec[1] - bevp1->vec[1]) * (bevp0->vec[0] - bevp2->vec[0]));

        if (inp > 0.0f) {
          sd->dir = 1;
        }
        else {
          sd->dir = 0;
        }

        sd++;
      }
    }
    qsort(sortdata, poly, sizeof(BevelSort), vergxcobev);

    sd = sortdata + 1;
    for (a = 1; a < poly; a++, sd++) {
      BevList *bl = sd->bl; /* is bl a hole? */
      sd1 = sortdata + (a - 1);
      for (b = a - 1; b >= 0; b--, sd1--) {    /* all polys to the left */
        if (sd1->bl->charidx == bl->charidx) { /* for text, only check matching char */
          if (bevelinside(sd1->bl, bl)) {
            bl->hole = 1 - sd1->bl->hole;
            break;
          }
        }
      }
    }

    /* turning direction */
    if (CU_IS_2D(cu)) {
      sd = sortdata;
      for (a = 0; a < poly; a++, sd++) {
        BLI_assert(sd->bl->reversed == false);
        if (sd->bl->hole == sd->dir) {
          sd->bl->reversed = true;
          BevList *bl = sd->bl;
          bevp1 = bl->bevpoints;
          bevp2 = bevp1 + (bl->nr - 1);
          nr = bl->nr / 2;
          while (nr--) {
            std::swap(*bevp1, *bevp2);
            bevp1++;
            bevp2--;
          }
        }
      }
    }
    MEM_delete(sortdata);
  }

  /* STEP 4: 2D-COSINES or 3D ORIENTATION */
  if (CU_IS_2D(cu)) {
    /* 2D Curves */
    for (BevList &bl : *bev) {
      if (bl.nr < 2) {
        BevPoint *bevp = bl.bevpoints;
        unit_qt(bevp->quat);
      }
      else if (bl.nr == 2) { /* 2 points, treat separately. */
        make_bevel_list_segment_2D(&bl);
      }
      else {
        make_bevel_list_2D(&bl);
      }
    }
  }
  else {
    /* 3D Curves */
    for (BevList &bl : *bev) {
      if (bl.nr < 2) {
        BevPoint *bevp = bl.bevpoints;
        unit_qt(bevp->quat);
      }
      else if (bl.nr == 2) { /* 2 points, treat separately. */
        make_bevel_list_segment_3D(&bl);
      }
      else {
        make_bevel_list_3D(&bl, int(resolu * cu->twist_smooth), cu->twist_mode);
      }
    }
  }
}

/* ****************** HANDLES ************** */

static void calchandleNurb_intern(BezTriple *bezt,
                                  const BezTriple *prev,
                                  const BezTriple *next,
                                  eBezTriple_Flag handle_sel_flag,
                                  bool is_fcurve,
                                  bool skip_align,
                                  char fcurve_smoothing)
{
  /* defines to avoid confusion */
#define p2_h1 ((p2) - 3)
#define p2_h2 ((p2) + 3)

  const float *p1, *p3;
  float *p2;
  float pt[3];
  float dvec_a[3], dvec_b[3];
  float len, len_a, len_b;
  const float eps = 1e-5;

  /* assume normal handle until we check */
  bezt->auto_handle_type = HD_AUTOTYPE_NORMAL;

  if (bezt->h1 == 0 && bezt->h2 == 0) {
    return;
  }

  if (prev == nullptr && next == nullptr) {
    /* Single point, no need to calculate handles. */
    return;
  }

  p2 = bezt->vec[1];

  if (prev == nullptr) {
    p3 = next->vec[1];
    pt[0] = 2.0f * p2[0] - p3[0];
    pt[1] = 2.0f * p2[1] - p3[1];
    pt[2] = 2.0f * p2[2] - p3[2];
    p1 = pt;
  }
  else {
    p1 = prev->vec[1];
  }

  if (next == nullptr) {
    pt[0] = 2.0f * p2[0] - p1[0];
    pt[1] = 2.0f * p2[1] - p1[1];
    pt[2] = 2.0f * p2[2] - p1[2];
    p3 = pt;
  }
  else {
    p3 = next->vec[1];
  }

  sub_v3_v3v3(dvec_a, p2, p1);
  sub_v3_v3v3(dvec_b, p3, p2);

  if (is_fcurve) {
    len_a = dvec_a[0];
    len_b = dvec_b[0];
  }
  else {
    len_a = len_v3(dvec_a);
    len_b = len_v3(dvec_b);
  }

  if (len_a == 0.0f) {
    len_a = 1.0f;
  }
  if (len_b == 0.0f) {
    len_b = 1.0f;
  }

  if (ELEM(bezt->h1, HD_AUTO, HD_AUTO_ANIM) || ELEM(bezt->h2, HD_AUTO, HD_AUTO_ANIM)) { /* auto */
    float tvec[3];
    tvec[0] = dvec_b[0] / len_b + dvec_a[0] / len_a;
    tvec[1] = dvec_b[1] / len_b + dvec_a[1] / len_a;
    tvec[2] = dvec_b[2] / len_b + dvec_a[2] / len_a;

    if (is_fcurve) {
      if (fcurve_smoothing != FCURVE_SMOOTH_NONE) {
        /* force the horizontal handle size to be 1/3 of the key interval so that
         * the X component of the parametric bezier curve is a linear spline */
        len = 6.0f / 2.5614f;
      }
      else {
        len = tvec[0];
      }
    }
    else {
      len = len_v3(tvec);
    }
    len *= 2.5614f;

    if (len != 0.0f) {
      /* Only for F-Curves. */
      bool leftviolate = false, rightviolate = false;

      if (!is_fcurve || fcurve_smoothing == FCURVE_SMOOTH_NONE) {
        len_a = std::min(len_a, 5.0f * len_b);
        len_b = std::min(len_b, 5.0f * len_a);
      }

      if (ELEM(bezt->h1, HD_AUTO, HD_AUTO_ANIM)) {
        len_a /= len;
        madd_v3_v3v3fl(p2_h1, p2, tvec, -len_a);

        if ((bezt->h1 == HD_AUTO_ANIM) && next && prev) { /* keep horizontal if extrema */
          float ydiff1 = prev->vec[1][1] - bezt->vec[1][1];
          float ydiff2 = next->vec[1][1] - bezt->vec[1][1];
          if ((ydiff1 <= 0.0f && ydiff2 <= 0.0f) || (ydiff1 >= 0.0f && ydiff2 >= 0.0f)) {
            bezt->vec[0][1] = bezt->vec[1][1];
            bezt->auto_handle_type = HD_AUTOTYPE_LOCKED_FINAL;
          }
          else { /* handles should not be beyond y coord of two others */
            if (ydiff1 <= 0.0f) {
              if (prev->vec[1][1] > bezt->vec[0][1]) {
                bezt->vec[0][1] = prev->vec[1][1];
                leftviolate = true;
              }
            }
            else {
              if (prev->vec[1][1] < bezt->vec[0][1]) {
                bezt->vec[0][1] = prev->vec[1][1];
                leftviolate = true;
              }
            }
          }
        }
      }
      if (ELEM(bezt->h2, HD_AUTO, HD_AUTO_ANIM)) {
        len_b /= len;
        madd_v3_v3v3fl(p2_h2, p2, tvec, len_b);

        if ((bezt->h2 == HD_AUTO_ANIM) && next && prev) { /* keep horizontal if extrema */
          float ydiff1 = prev->vec[1][1] - bezt->vec[1][1];
          float ydiff2 = next->vec[1][1] - bezt->vec[1][1];
          if ((ydiff1 <= 0.0f && ydiff2 <= 0.0f) || (ydiff1 >= 0.0f && ydiff2 >= 0.0f)) {
            bezt->vec[2][1] = bezt->vec[1][1];
            bezt->auto_handle_type = HD_AUTOTYPE_LOCKED_FINAL;
          }
          else { /* handles should not be beyond y coord of two others */
            if (ydiff1 <= 0.0f) {
              if (next->vec[1][1] < bezt->vec[2][1]) {
                bezt->vec[2][1] = next->vec[1][1];
                rightviolate = true;
              }
            }
            else {
              if (next->vec[1][1] > bezt->vec[2][1]) {
                bezt->vec[2][1] = next->vec[1][1];
                rightviolate = true;
              }
            }
          }
        }
      }
      if (leftviolate || rightviolate) { /* align left handle */
        BLI_assert(is_fcurve);
        /* simple 2d calculation */
        float h1_x = p2_h1[0] - p2[0];
        float h2_x = p2[0] - p2_h2[0];

        if (leftviolate) {
          p2_h2[1] = p2[1] + ((p2[1] - p2_h1[1]) / h1_x) * h2_x;
        }
        else {
          p2_h1[1] = p2[1] + ((p2[1] - p2_h2[1]) / h2_x) * h1_x;
        }
      }
    }
  }

  if (bezt->h1 == HD_VECT) { /* vector */
    madd_v3_v3v3fl(p2_h1, p2, dvec_a, -1.0f / 3.0f);
  }
  if (bezt->h2 == HD_VECT) {
    madd_v3_v3v3fl(p2_h2, p2, dvec_b, 1.0f / 3.0f);
  }

  if (skip_align ||
      /* When one handle is free, aligning makes no sense, see: #35952 */
      ELEM(HD_FREE, bezt->h1, bezt->h2) ||
      /* Also when no handles are aligned, skip this step. */
      (!ELEM(HD_ALIGN, bezt->h1, bezt->h2) && !ELEM(HD_ALIGN_DOUBLESIDE, bezt->h1, bezt->h2)))
  {
    /* Handles need to be updated during animation and applying stuff like hooks,
     * but in such situations it's quite difficult to distinguish in which order
     * align handles should be aligned so skip them for now. */
    return;
  }

  len_a = len_v3v3(p2, p2_h1);
  len_b = len_v3v3(p2, p2_h2);

  if (len_a == 0.0f) {
    len_a = 1.0f;
  }
  if (len_b == 0.0f) {
    len_b = 1.0f;
  }

  const float len_ratio = len_a / len_b;

  if (bezt->f1 & handle_sel_flag) {                      /* order of calculation */
    if (ELEM(bezt->h2, HD_ALIGN, HD_ALIGN_DOUBLESIDE)) { /* aligned */
      if (len_a > eps) {
        len = 1.0f / len_ratio;
        p2_h2[0] = p2[0] + len * (p2[0] - p2_h1[0]);
        p2_h2[1] = p2[1] + len * (p2[1] - p2_h1[1]);
        p2_h2[2] = p2[2] + len * (p2[2] - p2_h1[2]);
      }
    }
    if (ELEM(bezt->h1, HD_ALIGN, HD_ALIGN_DOUBLESIDE)) {
      if (len_b > eps) {
        len = len_ratio;
        p2_h1[0] = p2[0] + len * (p2[0] - p2_h2[0]);
        p2_h1[1] = p2[1] + len * (p2[1] - p2_h2[1]);
        p2_h1[2] = p2[2] + len * (p2[2] - p2_h2[2]);
      }
    }
  }
  else {
    if (ELEM(bezt->h1, HD_ALIGN, HD_ALIGN_DOUBLESIDE)) {
      if (len_b > eps) {
        len = len_ratio;
        p2_h1[0] = p2[0] + len * (p2[0] - p2_h2[0]);
        p2_h1[1] = p2[1] + len * (p2[1] - p2_h2[1]);
        p2_h1[2] = p2[2] + len * (p2[2] - p2_h2[2]);
      }
    }
    if (ELEM(bezt->h2, HD_ALIGN, HD_ALIGN_DOUBLESIDE)) { /* aligned */
      if (len_a > eps) {
        len = 1.0f / len_ratio;
        p2_h2[0] = p2[0] + len * (p2[0] - p2_h1[0]);
        p2_h2[1] = p2[1] + len * (p2[1] - p2_h1[1]);
        p2_h2[2] = p2[2] + len * (p2[2] - p2_h1[2]);
      }
    }
  }

#undef p2_h1
#undef p2_h2
}

static void calchandlesNurb_intern(Nurb *nu, eBezTriple_Flag handle_sel_flag, bool skip_align)
{
  BezTriple *bezt, *prev, *next;
  int a;

  if (nu->type != CU_BEZIER) {
    return;
  }
  if (nu->pntsu < 2) {
    return;
  }

  a = nu->pntsu;
  bezt = nu->bezt;
  if (nu->flagu & CU_NURB_CYCLIC) {
    prev = bezt + (a - 1);
  }
  else {
    prev = nullptr;
  }
  next = bezt + 1;

  while (a--) {
    calchandleNurb_intern(bezt, prev, next, handle_sel_flag, false, skip_align, 0);
    prev = bezt;
    if (a == 1) {
      if (nu->flagu & CU_NURB_CYCLIC) {
        next = nu->bezt;
      }
      else {
        next = nullptr;
      }
    }
    else if (next != nullptr) {
      next++;
    }

    bezt++;
  }
}

/**
 * A utility function for allocating a number of arrays of the same length
 * with easy error checking and de-allocation, and an easy way to add or remove
 * arrays that are processed in this way when changing code.
 *
 * floats, chars: null-terminated arrays of pointers to array pointers that need to be
 * allocated.
 *
 * Returns: pointer to the buffer that contains all of the arrays.
 */
static void *allocate_arrays(int count, float ***floats, char ***chars, const char *name)
{
  size_t num_floats = 0, num_chars = 0;

  while (floats && floats[num_floats]) {
    num_floats++;
  }

  while (chars && chars[num_chars]) {
    num_chars++;
  }

  void *buffer = MEM_new_array_uninitialized(
      count, (sizeof(float) * num_floats + num_chars), name);

  if (!buffer) {
    return nullptr;
  }

  float *fptr = static_cast<float *>(buffer);

  for (int i = 0; i < num_floats; i++, fptr += count) {
    *floats[i] = fptr;
  }

  char *cptr = reinterpret_cast<char *>(fptr);

  for (int i = 0; i < num_chars; i++, cptr += count) {
    *chars[i] = cptr;
  }

  return buffer;
}

static void free_arrays(void *buffer)
{
  MEM_delete_void(buffer);
}

/* computes in which direction to change h[i] to satisfy conditions better */
static float bezier_relax_direction(const float *a,
                                    const float *b,
                                    const float *c,
                                    const float *d,
                                    const float *h,
                                    int i,
                                    int count)
{
  /* current deviation between sides of the equation */
  float state = a[i] * h[(i + count - 1) % count] + b[i] * h[i] + c[i] * h[(i + 1) % count] - d[i];

  /* only the sign is meaningful */
  return -state * b[i];
}

static void bezier_lock_unknown(float *a, float *b, float *c, float *d, int i, float value)
{
  a[i] = c[i] = 0.0f;
  b[i] = 1.0f;
  d[i] = value;
}

static void bezier_restore_equation(float *a,
                                    float *b,
                                    float *c,
                                    float *d,
                                    const float *a0,
                                    const float *b0,
                                    const float *c0,
                                    const float *d0,
                                    int i)
{
  a[i] = a0[i];
  b[i] = b0[i];
  c[i] = c0[i];
  d[i] = d0[i];
}

static bool tridiagonal_solve_with_limits(float *a,
                                          float *b,
                                          float *c,
                                          float *d,
                                          float *h,
                                          const float *hmin,
                                          const float *hmax,
                                          int solve_count)
{
  float *a0, *b0, *c0, *d0;
  float **arrays[] = {&a0, &b0, &c0, &d0, nullptr};
  char *is_locked, *num_unlocks;
  char **flagarrays[] = {&is_locked, &num_unlocks, nullptr};

  void *tmps = allocate_arrays(solve_count, arrays, flagarrays, "tridiagonal_solve_with_limits");
  if (!tmps) {
    return false;
  }

  memcpy(a0, a, sizeof(float) * solve_count);
  memcpy(b0, b, sizeof(float) * solve_count);
  memcpy(c0, c, sizeof(float) * solve_count);
  memcpy(d0, d, sizeof(float) * solve_count);

  memset(is_locked, 0, solve_count);
  memset(num_unlocks, 0, solve_count);

  bool overshoot, unlocked;

  do {
    if (!BLI_tridiagonal_solve_cyclic(a, b, c, d, h, solve_count)) {
      free_arrays(tmps);
      return false;
    }

    /* first check if any handles overshoot the limits, and lock them */
    bool all = false, locked = false;

    overshoot = unlocked = false;

    do {
      for (int i = 0; i < solve_count; i++) {
        if (h[i] >= hmin[i] && h[i] <= hmax[i]) {
          continue;
        }

        overshoot = true;

        float target = h[i] > hmax[i] ? hmax[i] : hmin[i];

        /* heuristically only lock handles that go in the right direction if there are such ones */
        if (target != 0.0f || all) {
          /* mark item locked */
          is_locked[i] = 1;

          bezier_lock_unknown(a, b, c, d, i, target);
          locked = true;
        }
      }

      all = true;
    } while (overshoot && !locked);

    /* If no handles overshot and were locked,
     * see if it may be a good idea to unlock some handles. */
    if (!locked) {
      for (int i = 0; i < solve_count; i++) {
        /* to definitely avoid infinite loops limit this to 2 times */
        if (!is_locked[i] || num_unlocks[i] >= 2) {
          continue;
        }

        /* if the handle wants to move in allowable direction, release it */
        float relax = bezier_relax_direction(a0, b0, c0, d0, h, i, solve_count);

        if ((relax > 0 && h[i] < hmax[i]) || (relax < 0 && h[i] > hmin[i])) {
          bezier_restore_equation(a, b, c, d, a0, b0, c0, d0, i);

          is_locked[i] = 0;
          num_unlocks[i]++;
          unlocked = true;
        }
      }
    }
  } while (overshoot || unlocked);

  free_arrays(tmps);
  return true;
}

/* Keep ASCII art. */
/* clang-format off */
/*
 * This function computes the handles of a series of auto bezier points
 * on the basis of 'no acceleration discontinuities' at the points.
 * The first and last bezier points are considered 'fixed' (their handles are not touched)
 * The result is the smoothest possible trajectory going through intermediate points.
 * The difficulty is that the handles depends on their neighbors.
 *
 * The exact solution is found by solving a tridiagonal matrix equation formed
 * by the continuity and boundary conditions. Although theoretically handle position
 * is affected by all other points of the curve segment, in practice the influence
 * decreases exponentially with distance.
 *
 * NOTE: this algorithm assumes that the handle horizontal size is always 1/3 of the
 * of the interval to the next point. This rule ensures linear interpolation of time.
 *
 * ^ height (co 1)
 * |                                            yN
 * |                                   yN-1     |
 * |                      y2           |        |
 * |           y1         |            |        |
 * |    y0     |          |            |        |
 * |    |      |          |            |        |
 * |    |      |          |            |        |
 * |    |      |          |            |        |
 * |------dx1--------dx2--------- ~ -------dxN-------------------> time (co 0)
 *
 * Notation:
 *
 *   x[i], y[i] - keyframe coordinates
 *   h[i]       - right handle y offset from y[i]
 *
 *   dx[i] = x[i] - x[i-1]
 *   dy[i] = y[i] - y[i-1]
 *
 * Mathematical basis:
 *
 * 1. Handle lengths on either side of each point are connected by a factor
 *    ensuring continuity of the first derivative:
 *
 *    l[i] = dx[i+1]/dx[i]
 *
 * 2. The tridiagonal system is formed by the following equation, which is derived
 *    by differentiating the bezier curve and specifies second derivative continuity
 *    at every point:
 *
 *    l[i]^2 * h[i-1] + (2*l[i]+2) * h[i] + 1/l[i+1] * h[i+1] = dy[i]*l[i]^2 + dy[i+1]
 *
 * 3. If this point is adjacent to a manually set handle with X size not equal to 1/3
 *    of the horizontal interval, this equation becomes slightly more complex:
 *
 *    l[i]^2 * h[i-1] + (3*(1-R[i-1])*l[i] + 3*(1-L[i+1])) * h[i] + 1/l[i+1] * h[i+1] = dy[i]*l[i]^2 + dy[i+1]
 *
 *    The difference between equations amounts to this, and it's obvious that when R[i-1]
 *    and L[i+1] are both 1/3, it becomes zero:
 *
 *    ( (1-3*R[i-1])*l[i] + (1-3*L[i+1]) ) * h[i]
 *
 * 4. The equations for zero acceleration border conditions are basically the above
 *    equation with parts omitted, so the handle size correction also applies.
 *
 * 5. The fully cyclic curve case is handled by eliminating one of the end points,
 *    and instead of border conditions connecting the curve via a set of equations:
 *
 *    l[0] = l[N] = dx[1] / dx[N]
 *    dy[0] = dy[N]
 *    Continuity equation (item 2) for i = 0.
 *    Substitute h[0] for h[N] and h[N-1] for h[-1]
 */
/* clang-format on */

static void bezier_eq_continuous(
    float *a, float *b, float *c, float *d, const float *dy, const float *l, int i)
{
  a[i] = l[i] * l[i];
  b[i] = 2.0f * (l[i] + 1);
  c[i] = 1.0f / l[i + 1];
  d[i] = dy[i] * l[i] * l[i] + dy[i + 1];
}

static void bezier_eq_noaccel_right(
    float *a, float *b, float *c, float *d, const float *dy, const float *l, int i)
{
  a[i] = 0.0f;
  b[i] = 2.0f;
  c[i] = 1.0f / l[i + 1];
  d[i] = dy[i + 1];
}

static void bezier_eq_noaccel_left(
    float *a, float *b, float *c, float *d, const float *dy, const float *l, int i)
{
  a[i] = l[i] * l[i];
  b[i] = 2.0f * l[i];
  c[i] = 0.0f;
  d[i] = dy[i] * l[i] * l[i];
}

/* auto clamp prevents its own point going the wrong way, and adjacent handles overshooting */
static void bezier_clamp(
    float *hmax, float *hmin, int i, float dy, bool no_reverse, bool no_overshoot)
{
  if (dy > 0) {
    if (no_overshoot) {
      hmax[i] = min_ff(hmax[i], dy);
    }
    if (no_reverse) {
      hmin[i] = 0.0f;
    }
  }
  else if (dy < 0) {
    if (no_reverse) {
      hmax[i] = 0.0f;
    }
    if (no_overshoot) {
      hmin[i] = max_ff(hmin[i], dy);
    }
  }
  else if (no_reverse || no_overshoot) {
    hmax[i] = hmin[i] = 0.0f;
  }
}

/* write changes to a bezier handle */
static void bezier_output_handle_inner(BezTriple *bezt,
                                       bool right,
                                       const float newval[3],
                                       bool endpoint)
{
  float tmp[3];

  int idx = right ? 2 : 0;
  char hr = right ? bezt->h2 : bezt->h1;
  char hm = right ? bezt->h1 : bezt->h2;

  /* only assign Auto/Vector handles */
  if (!ELEM(hr, HD_AUTO, HD_AUTO_ANIM, HD_VECT)) {
    return;
  }

  copy_v3_v3(bezt->vec[idx], newval);

  /* fix up the Align handle if any */
  if (ELEM(hm, HD_ALIGN, HD_ALIGN_DOUBLESIDE)) {
    float hlen = len_v3v3(bezt->vec[1], bezt->vec[2 - idx]);
    float h2len = len_v3v3(bezt->vec[1], bezt->vec[idx]);

    sub_v3_v3v3(tmp, bezt->vec[1], bezt->vec[idx]);
    madd_v3_v3v3fl(bezt->vec[2 - idx], bezt->vec[1], tmp, hlen / h2len);
  }
  /* at end points of the curve, mirror handle to the other side */
  else if (endpoint && ELEM(hm, HD_AUTO, HD_AUTO_ANIM, HD_VECT)) {
    sub_v3_v3v3(tmp, bezt->vec[1], bezt->vec[idx]);
    add_v3_v3v3(bezt->vec[2 - idx], bezt->vec[1], tmp);
  }
}

static void bezier_output_handle(BezTriple *bezt, bool right, float dy, bool endpoint)
{
  float tmp[3];

  copy_v3_v3(tmp, bezt->vec[right ? 2 : 0]);

  tmp[1] = bezt->vec[1][1] + dy;

  bezier_output_handle_inner(bezt, right, tmp, endpoint);
}

static bool bezier_check_solve_end_handle(BezTriple *bezt, char htype, bool end)
{
  return (htype == HD_VECT) || (end && ELEM(htype, HD_AUTO, HD_AUTO_ANIM) &&
                                bezt->auto_handle_type == HD_AUTOTYPE_NORMAL);
}

static float bezier_calc_handle_adj(float hsize[2], float dx)
{
  /* if handles intersect in x direction, they are scaled to fit */
  float fac = dx / (hsize[0] + dx / 3.0f);
  if (fac < 1.0f) {
    mul_v2_fl(hsize, fac);
  }
  return 1.0f - 3.0f * hsize[0] / dx;
}

static void bezier_handle_calc_smooth_fcurve(
    BezTriple *bezt, int total, int start, int count, bool cycle)
{
  float *dx, *dy, *l, *a, *b, *c, *d, *h, *hmax, *hmin;
  float **arrays[] = {&dx, &dy, &l, &a, &b, &c, &d, &h, &hmax, &hmin, nullptr};

  int solve_count = count;

  /* verify index ranges */

  if (count < 2) {
    return;
  }

  BLI_assert(start < total - 1 && count <= total);
  BLI_assert(start + count <= total || cycle);

  bool full_cycle = (start == 0 && count == total && cycle);

  BezTriple *bezt_first = &bezt[start];
  BezTriple *bezt_last =
      &bezt[(start + count > total) ? start + count - total : start + count - 1];

  bool solve_first = bezier_check_solve_end_handle(bezt_first, bezt_first->h2, start == 0);
  bool solve_last = bezier_check_solve_end_handle(
      bezt_last, bezt_last->h1, start + count == total);

  if (count == 2 && !full_cycle && solve_first == solve_last) {
    return;
  }

  /* allocate all */

  void *tmp_buffer = allocate_arrays(count, arrays, nullptr, "bezier_calc_smooth_tmp");
  if (!tmp_buffer) {
    return;
  }

  /* point locations */

  dx[0] = dy[0] = NAN_FLT;

  for (int i = 1, j = start + 1; i < count; i++, j++) {
    dx[i] = bezt[j].vec[1][0] - bezt[j - 1].vec[1][0];
    dy[i] = bezt[j].vec[1][1] - bezt[j - 1].vec[1][1];

    /* when cyclic, jump from last point to first */
    if (cycle && j == total - 1) {
      j = 0;
    }
  }

  /* ratio of x intervals */

  if (full_cycle) {
    dx[0] = dx[count - 1];
    dy[0] = dy[count - 1];

    l[0] = l[count - 1] = dx[1] / dx[0];
  }
  else {
    l[0] = l[count - 1] = 1.0f;
  }

  for (int i = 1; i < count - 1; i++) {
    l[i] = dx[i + 1] / dx[i];
  }

  /* compute handle clamp ranges */

  bool clamped_prev = false, clamped_cur = ELEM(HD_AUTO_ANIM, bezt_first->h1, bezt_first->h2);

  for (int i = 0; i < count; i++) {
    hmax[i] = FLT_MAX;
    hmin[i] = -FLT_MAX;
  }

  for (int i = 1, j = start + 1; i < count; i++, j++) {
    clamped_prev = clamped_cur;
    clamped_cur = ELEM(HD_AUTO_ANIM, bezt[j].h1, bezt[j].h2);

    if (cycle && j == total - 1) {
      j = 0;
      clamped_cur = clamped_cur || ELEM(HD_AUTO_ANIM, bezt[j].h1, bezt[j].h2);
    }

    bezier_clamp(hmax, hmin, i - 1, dy[i], clamped_prev, clamped_prev);
    bezier_clamp(hmax, hmin, i, dy[i] * l[i], clamped_cur, clamped_cur);
  }

  /* full cycle merges first and last points into continuous loop */

  float first_handle_adj = 0.0f, last_handle_adj = 0.0f;

  if (full_cycle) {
    /* reduce the number of unknowns by one */
    int i = solve_count = count - 1;

    hmin[0] = max_ff(hmin[0], hmin[i]);
    hmax[0] = min_ff(hmax[0], hmax[i]);

    solve_first = solve_last = true;

    bezier_eq_continuous(a, b, c, d, dy, l, 0);
  }
  else {
    float tmp[2];

    /* boundary condition: fixed handles or zero curvature */
    if (!solve_first) {
      sub_v2_v2v2(tmp, bezt_first->vec[2], bezt_first->vec[1]);
      first_handle_adj = bezier_calc_handle_adj(tmp, dx[1]);

      bezier_lock_unknown(a, b, c, d, 0, tmp[1]);
    }
    else {
      bezier_eq_noaccel_right(a, b, c, d, dy, l, 0);
    }

    if (!solve_last) {
      sub_v2_v2v2(tmp, bezt_last->vec[1], bezt_last->vec[0]);
      last_handle_adj = bezier_calc_handle_adj(tmp, dx[count - 1]);

      bezier_lock_unknown(a, b, c, d, count - 1, tmp[1]);
    }
    else {
      bezier_eq_noaccel_left(a, b, c, d, dy, l, count - 1);
    }
  }

  /* main tridiagonal system of equations */

  for (int i = 1; i < count - 1; i++) {
    bezier_eq_continuous(a, b, c, d, dy, l, i);
  }

  /* apply correction for user-defined handles with nonstandard x positions */

  if (!full_cycle) {
    if (count > 2 || solve_last) {
      b[1] += l[1] * first_handle_adj;
    }

    if (count > 2 || solve_first) {
      b[count - 2] += last_handle_adj;
    }
  }

  /* solve and output results */

  if (tridiagonal_solve_with_limits(a, b, c, d, h, hmin, hmax, solve_count)) {
    if (full_cycle) {
      h[count - 1] = h[0];
    }

    for (int i = 1, j = start + 1; i < count - 1; i++, j++) {
      bool end = (j == total - 1);

      bezier_output_handle(&bezt[j], false, -h[i] / l[i], end);

      if (end) {
        j = 0;
      }

      bezier_output_handle(&bezt[j], true, h[i], end);
    }

    if (solve_first) {
      bezier_output_handle(bezt_first, true, h[0], start == 0);
    }

    if (solve_last) {
      bezier_output_handle(bezt_last, false, -h[count - 1] / l[count - 1], start + count == total);
    }
  }

  /* free all */

  free_arrays(tmp_buffer);
}

static bool is_free_auto_point(BezTriple *bezt)
{
  return BEZT_IS_AUTOH(bezt) && bezt->auto_handle_type == HD_AUTOTYPE_NORMAL;
}

void BKE_nurb_handle_smooth_fcurve(BezTriple *bezt, int total, bool cyclic)
{
  /* ignore cyclic extrapolation if end points are locked */
  cyclic = cyclic && is_free_auto_point(&bezt[0]) && is_free_auto_point(&bezt[total - 1]);

  /* if cyclic, try to find a sequence break point */
  int search_base = 0;

  if (cyclic) {
    for (int i = 1; i < total - 1; i++) {
      if (!is_free_auto_point(&bezt[i])) {
        search_base = i;
        break;
      }
    }

    /* all points of the curve are freely changeable auto handles - solve as full cycle */
    if (search_base == 0) {
      bezier_handle_calc_smooth_fcurve(bezt, total, 0, total, cyclic);
      return;
    }
  }

  /* Find continuous sub-sequences of free auto handles and smooth them, starting at search_base.
   * In cyclic mode these sub-sequences can span the cycle boundary. */
  int start = search_base, count = 1;

  for (int i = 1, j = start + 1; i < total; i++, j++) {
    /* in cyclic mode: jump from last to first point when necessary */
    if (j == total - 1 && cyclic) {
      j = 0;
    }

    /* non auto handle closes the list (we come here at least for the last handle, see above) */
    if (!is_free_auto_point(&bezt[j])) {
      bezier_handle_calc_smooth_fcurve(bezt, total, start, count + 1, cyclic);
      start = j;
      count = 1;
    }
    else {
      count++;
    }
  }

  if (count > 1) {
    bezier_handle_calc_smooth_fcurve(bezt, total, start, count, cyclic);
  }
}

void BKE_nurb_handle_calc(
    BezTriple *bezt, BezTriple *prev, BezTriple *next, const bool is_fcurve, const char smoothing)
{
  calchandleNurb_intern(bezt, prev, next, BEZT_FLAG_SELECT, is_fcurve, false, smoothing);
}

void BKE_nurb_handle_calc_ex(BezTriple *bezt,
                             BezTriple *prev,
                             BezTriple *next,
                             const eBezTriple_Flag__Alias handle_sel_flag,
                             const bool is_fcurve,
                             const char smoothing)
{
  calchandleNurb_intern(
      bezt, prev, next, eBezTriple_Flag(handle_sel_flag), is_fcurve, false, smoothing);
}

void BKE_nurb_handles_calc(Nurb *nu) /* first, if needed, set handle flags */
{
  calchandlesNurb_intern(nu, BEZT_FLAG_SELECT, false);
}

/**
 * Workaround #BKE_nurb_handles_calc logic
 * that makes unselected align to the selected handle.
 */
static void nurbList_handles_swap_select(Nurb *nu)
{
  BezTriple *bezt;
  int i;

  for (i = nu->pntsu, bezt = nu->bezt; i--; bezt++) {
    if ((bezt->f1 & SELECT) != (bezt->f3 & SELECT)) {
      bezt->f1 ^= BEZT_FLAG_SELECT;
      bezt->f3 ^= BEZT_FLAG_SELECT;
    }
  }
}

/* internal use only (weak) */
static void nurb_handles_calc__align_selected(Nurb *nu)
{
  nurbList_handles_swap_select(nu);
  BKE_nurb_handles_calc(nu);
  nurbList_handles_swap_select(nu);
}

void BKE_nurb_handle_calc_simple(Nurb *nu, BezTriple *bezt)
{
  if (nu->pntsu > 1) {
    BezTriple *prev = BKE_nurb_bezt_get_prev(nu, bezt);
    BezTriple *next = BKE_nurb_bezt_get_next(nu, bezt);
    BKE_nurb_handle_calc(bezt, prev, next, false, 0);
  }
}

void BKE_nurb_handle_calc_simple_auto(Nurb *nu, BezTriple *bezt)
{
  if (nu->pntsu > 1) {
    const eBezTriple_Handle h1_back = bezt->h1, h2_back = bezt->h2;

    bezt->h1 = bezt->h2 = HD_AUTO;

    /* Override handle types to HD_AUTO and recalculate */
    BKE_nurb_handle_calc_simple(nu, bezt);

    bezt->h1 = h1_back;
    bezt->h2 = h2_back;
  }
}

#define SEL_F1 (1 << 0)
#define SEL_F2 (1 << 1)
#define SEL_F3 (1 << 2)

short BKE_nurb_bezt_handle_test_calc_flag(const BezTriple *bezt,
                                          const eBezTriple_Flag__Alias sel_flag,
                                          const eNurbHandleTest_Mode handle_mode)
{
  short flag = 0;

  switch (handle_mode) {
    case NURB_HANDLE_TEST_KNOT_ONLY: {
      flag = (bezt->f2 & sel_flag) ? (SEL_F1 | SEL_F2 | SEL_F3) : 0;
      break;
    }
    case NURB_HANDLE_TEST_KNOT_OR_EACH:
      if (bezt->f2 & sel_flag) {
        flag = (bezt->f2 & sel_flag) ? (SEL_F1 | SEL_F2 | SEL_F3) : 0;
        break;
      }
      [[fallthrough]];
    case NURB_HANDLE_TEST_EACH: {
      if (bezt->f1 & sel_flag) {
        flag |= SEL_F1;
      }
      if (bezt->f2 & sel_flag) {
        flag |= SEL_F2;
      }
      if (bezt->f3 & sel_flag) {
        flag |= SEL_F3;
      }
      break;
    }
  }
  return flag;
}

void BKE_nurb_bezt_handle_test(BezTriple *bezt,
                               const eBezTriple_Flag__Alias sel_flag,
                               const eNurbHandleTest_Mode handle_mode,
                               const bool use_around_local)
{
  short flag = BKE_nurb_bezt_handle_test_calc_flag(bezt, sel_flag, handle_mode);
  if (use_around_local) {
    flag &= ~SEL_F2;
  }

  /* check for partial selection */
  if (!ELEM(flag, 0, SEL_F1 | SEL_F2 | SEL_F3)) {
    if (ELEM(bezt->h1, HD_AUTO, HD_AUTO_ANIM)) {
      bezt->h1 = HD_ALIGN;
    }
    if (ELEM(bezt->h2, HD_AUTO, HD_AUTO_ANIM)) {
      bezt->h2 = HD_ALIGN;
    }

    if (bezt->h1 == HD_VECT) {
      if (!(flag & SEL_F1) != !(flag & SEL_F2)) {
        bezt->h1 = HD_FREE;
      }
    }
    if (bezt->h2 == HD_VECT) {
      if (!(flag & SEL_F3) != !(flag & SEL_F2)) {
        bezt->h2 = HD_FREE;
      }
    }
  }
}

#undef SEL_F1
#undef SEL_F2
#undef SEL_F3

void BKE_nurb_handles_test(Nurb *nu,
                           const eNurbHandleTest_Mode handle_mode,
                           const bool use_around_local)
{
  BezTriple *bezt;
  int a;

  if (nu->type != CU_BEZIER) {
    return;
  }

  bezt = nu->bezt;
  a = nu->pntsu;
  while (a--) {
    BKE_nurb_bezt_handle_test(bezt, SELECT, handle_mode, use_around_local);
    bezt++;
  }

  BKE_nurb_handles_calc(nu);
}

void BKE_nurb_handles_autocalc(Nurb *nu, eBezTriple_Flag flag)
{
  /* checks handle coordinates and calculates type */
  const float eps = 0.0001f;
  const float eps_sq = eps * eps;

  if (nu == nullptr || nu->bezt == nullptr) {
    return;
  }

  BezTriple *bezt2 = nu->bezt;
  BezTriple *bezt1 = bezt2 + (nu->pntsu - 1);
  BezTriple *bezt0 = bezt1 - 1;
  int i = nu->pntsu;

  while (i--) {
    bool align = false, leftsmall = false, rightsmall = false;

    /* left handle: */
    if (flag == 0 || (bezt1->f1 & flag)) {
      bezt1->h1 = HD_FREE;
      /* Distance too short: vector-handle. */
      if (len_squared_v3v3(bezt1->vec[1], bezt0->vec[1]) < eps_sq) {
        bezt1->h1 = HD_VECT;
        leftsmall = true;
      }
      else {
        /* Aligned handle? */
        if (dist_squared_to_line_v3(bezt1->vec[1], bezt1->vec[0], bezt1->vec[2]) < eps_sq) {
          align = true;
          bezt1->h1 = HD_ALIGN;
        }
        /* or vector handle? */
        if (dist_squared_to_line_v3(bezt1->vec[0], bezt1->vec[1], bezt0->vec[1]) < eps_sq) {
          bezt1->h1 = HD_VECT;
        }
      }
    }
    /* right handle: */
    if (flag == 0 || (bezt1->f3 & flag)) {
      bezt1->h2 = HD_FREE;
      /* Distance too short: vector-handle. */
      if (len_squared_v3v3(bezt1->vec[1], bezt2->vec[1]) < eps_sq) {
        bezt1->h2 = HD_VECT;
        rightsmall = true;
      }
      else {
        /* Aligned handle? */
        if (align) {
          bezt1->h2 = HD_ALIGN;
        }

        /* or vector handle? */
        if (dist_squared_to_line_v3(bezt1->vec[2], bezt1->vec[1], bezt2->vec[1]) < eps_sq) {
          bezt1->h2 = HD_VECT;
        }
      }
    }
    if (leftsmall && bezt1->h2 == HD_ALIGN) {
      bezt1->h2 = HD_FREE;
    }
    if (rightsmall && bezt1->h1 == HD_ALIGN) {
      bezt1->h1 = HD_FREE;
    }

    /* undesired combination: */
    if (bezt1->h1 == HD_ALIGN && bezt1->h2 == HD_VECT) {
      bezt1->h1 = HD_FREE;
    }
    if (bezt1->h2 == HD_ALIGN && bezt1->h1 == HD_VECT) {
      bezt1->h2 = HD_FREE;
    }

    bezt0 = bezt1;
    bezt1 = bezt2;
    bezt2++;
  }

  BKE_nurb_handles_calc(nu);
}

void BKE_nurbList_handles_autocalc(ListBaseT<Nurb> *editnurb, eBezTriple_Flag flag)
{
  for (Nurb &nu : *editnurb) {
    BKE_nurb_handles_autocalc(&nu, flag);
  }
}

void BKE_nurbList_handles_set(ListBaseT<Nurb> *editnurb,
                              eNurbHandleTest_Mode handle_mode,
                              eBezTriple_Handle code)
{
  BezTriple *bezt;
  int a;

  if (ELEM(code, HD_AUTO, HD_VECT)) {
    for (Nurb &nu : *editnurb) {
      if (nu.type == CU_BEZIER) {
        bezt = nu.bezt;
        a = nu.pntsu;
        while (a--) {
          const short flag = BKE_nurb_bezt_handle_test_calc_flag(bezt, SELECT, handle_mode);
          if ((flag & (1 << 0)) || (flag & (1 << 2))) {
            if (flag & (1 << 0)) {
              bezt->h1 = code;
            }
            if (flag & (1 << 2)) {
              bezt->h2 = code;
            }
            if (bezt->h1 != bezt->h2) {
              if (ELEM(bezt->h1, HD_ALIGN, HD_AUTO)) {
                bezt->h1 = HD_FREE;
              }
              if (ELEM(bezt->h2, HD_ALIGN, HD_AUTO)) {
                bezt->h2 = HD_FREE;
              }
            }
          }
          bezt++;
        }

        /* like BKE_nurb_handles_calc but moves selected */
        nurb_handles_calc__align_selected(&nu);
      }
    }
  }
  else {
    eBezTriple_Handle h_new = HD_FREE;

    /* There is 1 handle not FREE: FREE it all, else make ALIGNED. */
    if (code == 5) {
      h_new = HD_ALIGN;
    }
    else if (code == 6) {
      h_new = HD_FREE;
    }
    else {
      /* Toggle */
      for (Nurb &nu : *editnurb) {
        if (nu.type == CU_BEZIER) {
          bezt = nu.bezt;
          a = nu.pntsu;
          while (a--) {
            const short flag = BKE_nurb_bezt_handle_test_calc_flag(bezt, SELECT, handle_mode);
            if (((flag & (1 << 0)) && bezt->h1 != HD_FREE) ||
                ((flag & (1 << 2)) && bezt->h2 != HD_FREE))
            {
              h_new = HD_AUTO;
              break;
            }
            bezt++;
          }
        }
      }
      h_new = (h_new == HD_FREE) ? HD_ALIGN : HD_FREE;
    }
    for (Nurb &nu : *editnurb) {
      if (nu.type == CU_BEZIER) {
        bezt = nu.bezt;
        a = nu.pntsu;
        while (a--) {
          const short flag = BKE_nurb_bezt_handle_test_calc_flag(bezt, SELECT, handle_mode);
          if (flag & (1 << 0)) {
            bezt->h1 = h_new;
          }
          if (flag & (1 << 2)) {
            bezt->h2 = h_new;
          }

          bezt++;
        }

        /* like BKE_nurb_handles_calc but moves selected */
        nurb_handles_calc__align_selected(&nu);
      }
    }
  }
}

void BKE_nurbList_handles_recalculate(ListBaseT<Nurb> *editnurb,
                                      const bool calc_length,
                                      const eBezTriple_Flag flag)
{
  BezTriple *bezt;
  int a;

  for (Nurb &nu : *editnurb) {
    if (nu.type != CU_BEZIER) {
      continue;
    }

    bool changed = false;

    for (a = nu.pntsu, bezt = nu.bezt; a--; bezt++) {

      const bool h1_select = (bezt->f1 & flag) == flag;
      const bool h2_select = (bezt->f3 & flag) == flag;

      if (h1_select || h2_select) {

        float co1_back[3], co2_back[3];

        copy_v3_v3(co1_back, bezt->vec[0]);
        copy_v3_v3(co2_back, bezt->vec[2]);

        BKE_nurb_handle_calc_simple_auto(&nu, bezt);

        if (h1_select) {
          if (!calc_length) {
            dist_ensure_v3_v3fl(bezt->vec[0], bezt->vec[1], len_v3v3(co1_back, bezt->vec[1]));
          }
        }
        else {
          copy_v3_v3(bezt->vec[0], co1_back);
        }

        if (h2_select) {
          if (!calc_length) {
            dist_ensure_v3_v3fl(bezt->vec[2], bezt->vec[1], len_v3v3(co2_back, bezt->vec[1]));
          }
        }
        else {
          copy_v3_v3(bezt->vec[2], co2_back);
        }

        changed = true;
      }
    }

    if (changed) {
      /* Recalculate the whole curve */
      BKE_nurb_handles_calc(&nu);
    }
  }
}

void BKE_nurbList_flag_set(ListBaseT<Nurb> *editnurb, eBezTriple_Flag flag, bool set)
{
  BezTriple *bezt;
  BPoint *bp;
  int a;

  for (Nurb &nu : *editnurb) {
    if (nu.type == CU_BEZIER) {
      a = nu.pntsu;
      bezt = nu.bezt;
      while (a--) {
        if (set) {
          bezt->f1 = eBezTriple_Flag(bezt->f1 | flag);
          bezt->f2 = eBezTriple_Flag(bezt->f2 | flag);
          bezt->f3 = eBezTriple_Flag(bezt->f3 | flag);
        }
        else {
          bezt->f1 &= ~flag;
          bezt->f2 &= ~flag;
          bezt->f3 &= ~flag;
        }
        bezt++;
      }
    }
    else {
      a = nu.pntsu * nu.pntsv;
      bp = nu.bp;
      while (a--) {
        SET_FLAG_FROM_TEST(bp->f1, set, flag);
        bp++;
      }
    }
  }
}

bool BKE_nurbList_flag_set_from_flag(ListBaseT<Nurb> *editnurb,
                                     eBezTriple_Flag from_flag,
                                     eBezTriple_Flag flag)
{
  bool changed = false;

  for (Nurb &nu : *editnurb) {
    if (nu.type == CU_BEZIER) {
      for (int i = 0; i < nu.pntsu; i++) {
        BezTriple *bezt = &nu.bezt[i];
        eBezTriple_Flag old_f1 = bezt->f1, old_f2 = bezt->f2, old_f3 = bezt->f3;

        SET_FLAG_FROM_TEST(bezt->f1, bezt->f1 & from_flag, flag);
        SET_FLAG_FROM_TEST(bezt->f2, bezt->f2 & from_flag, flag);
        SET_FLAG_FROM_TEST(bezt->f3, bezt->f3 & from_flag, flag);

        changed |= (old_f1 != bezt->f1) || (old_f2 != bezt->f2) || (old_f3 != bezt->f3);
      }
    }
    else {
      for (int i = 0; i < nu.pntsu * nu.pntsv; i++) {
        BPoint *bp = &nu.bp[i];
        uint8_t old_f1 = bp->f1;

        SET_FLAG_FROM_TEST(bp->f1, bp->f1 & from_flag, flag);
        changed |= (old_f1 != bp->f1);
      }
    }
  }

  return changed;
}

void BKE_nurb_direction_switch(Nurb *nu)
{
  BezTriple *bezt1, *bezt2;
  BPoint *bp1, *bp2;
  float *fp1, *fp2, *tempf;
  int a, b;

  if (nu->pntsu == 1 && nu->pntsv == 1) {
    return;
  }

  if (nu->type == CU_BEZIER) {
    a = nu->pntsu;
    bezt1 = nu->bezt;
    bezt2 = bezt1 + (a - 1);
    if (a & 1) {
      a += 1; /* if odd, also swap middle content */
    }
    a /= 2;
    while (a > 0) {
      if (bezt1 != bezt2) {
        std::swap(*bezt1, *bezt2);
      }

      swap_v3_v3(bezt1->vec[0], bezt1->vec[2]);

      if (bezt1 != bezt2) {
        swap_v3_v3(bezt2->vec[0], bezt2->vec[2]);
      }

      std::swap(bezt1->h1, bezt1->h2);
      std::swap(bezt1->f1, bezt1->f3);

      if (bezt1 != bezt2) {
        std::swap(bezt2->h1, bezt2->h2);
        std::swap(bezt2->f1, bezt2->f3);
        bezt1->tilt = -bezt1->tilt;
        bezt2->tilt = -bezt2->tilt;
      }
      else {
        bezt1->tilt = -bezt1->tilt;
      }
      a--;
      bezt1++;
      bezt2--;
    }
  }
  else if (nu->pntsv == 1) {
    a = nu->pntsu;
    bp1 = nu->bp;
    bp2 = bp1 + (a - 1);
    a /= 2;
    while (bp1 != bp2 && a > 0) {
      std::swap(*bp1, *bp2);
      a--;
      bp1->tilt = -bp1->tilt;
      bp2->tilt = -bp2->tilt;
      bp1++;
      bp2--;
    }
    /* If there are odd number of points no need to touch coord of middle one,
     * but still need to change its tilt.
     */
    if (nu->pntsu & 1) {
      bp1->tilt = -bp1->tilt;
    }
    if (nu->type == CU_NURBS) {
      /* no knots for too short paths */
      if (nu->knotsu) {
        /* inverse knots */
        a = KNOTSU(nu);
        fp1 = nu->knotsu;
        fp2 = fp1 + (a - 1);
        a /= 2;
        while (fp1 != fp2 && a > 0) {
          std::swap(*fp1, *fp2);
          a--;
          fp1++;
          fp2--;
        }
        /* and make in increasing order again */
        a = KNOTSU(nu);
        fp1 = nu->knotsu;
        fp2 = tempf = MEM_new_array_uninitialized<float>(size_t(a), "switchdirect");
        a--;
        fp2[a] = fp1[a];
        while (a--) {
          fp2[0] = fabsf(fp1[1] - fp1[0]);
          fp1++;
          fp2++;
        }

        a = KNOTSU(nu) - 1;
        fp1 = nu->knotsu;
        fp2 = tempf;
        fp1[0] = 0.0;
        fp1++;
        while (a--) {
          fp1[0] = fp1[-1] + fp2[0];
          fp1++;
          fp2++;
        }
        MEM_delete(tempf);
      }
    }
  }
  else {
    for (b = 0; b < nu->pntsv; b++) {
      bp1 = nu->bp + b * nu->pntsu;
      a = nu->pntsu;
      bp2 = bp1 + (a - 1);
      a /= 2;

      while (bp1 != bp2 && a > 0) {
        std::swap(*bp1, *bp2);
        a--;
        bp1++;
        bp2--;
      }
    }
  }
}

void BKE_curve_nurbs_vert_coords_get(const ListBaseT<Nurb> *lb, MutableSpan<float3> vert_coords)
{
  int index = 0;
  for (const Nurb &nu : *lb) {
    if (nu.type == CU_BEZIER) {
      const BezTriple *bezt = nu.bezt;
      for (int i = 0; i < nu.pntsu; i++, bezt++) {
        vert_coords[index] = bezt->vec[0];
        index++;
        vert_coords[index] = bezt->vec[1];
        index++;
        vert_coords[index] = bezt->vec[2];
        index++;
      }
    }
    else {
      const BPoint *bp = nu.bp;
      for (int i = 0; i < nu.pntsu * nu.pntsv; i++, bp++) {
        vert_coords[index] = bp->vec;
        index++;
      }
    }
  }
}

Array<float3> BKE_curve_nurbs_vert_coords_alloc(const ListBaseT<Nurb> *lb)
{
  Array<float3> vert_coords(BKE_nurbList_verts_count(lb));
  BKE_curve_nurbs_vert_coords_get(lb, vert_coords);
  return vert_coords;
}

void BKE_curve_nurbs_vert_coords_apply_with_mat4(ListBaseT<Nurb> *lb,
                                                 const Span<float3> vert_coords,
                                                 const float4x4 &transform,
                                                 const bool constrain_2d)
{
  int index = 0;
  for (Nurb &nu : *lb) {
    if (nu.type == CU_BEZIER) {
      BezTriple *bezt = nu.bezt;

      for (int i = 0; i < nu.pntsu; i++, bezt++) {
        mul_v3_m4v3(bezt->vec[0], transform.ptr(), vert_coords[index]);
        index++;
        mul_v3_m4v3(bezt->vec[1], transform.ptr(), vert_coords[index]);
        index++;
        mul_v3_m4v3(bezt->vec[2], transform.ptr(), vert_coords[index]);
        index++;
      }
    }
    else {
      BPoint *bp = nu.bp;

      for (int i = 0; i < nu.pntsu * nu.pntsv; i++, bp++) {
        mul_v3_m4v3(bp->vec, transform.ptr(), vert_coords[index]);
        index++;
      }
    }

    if (constrain_2d) {
      BKE_nurb_project_2d(&nu);
    }

    calchandlesNurb_intern(&nu, BEZT_FLAG_SELECT, true);
  }
}

void BKE_curve_nurbs_vert_coords_apply(ListBaseT<Nurb> *lb,
                                       const Span<float3> vert_coords,
                                       const bool constrain_2d)
{
  int index = 0;
  for (Nurb &nu : *lb) {
    if (nu.type == CU_BEZIER) {
      BezTriple *bezt = nu.bezt;

      for (int i = 0; i < nu.pntsu; i++, bezt++) {
        copy_v3_v3(bezt->vec[0], vert_coords[index]);
        index++;
        copy_v3_v3(bezt->vec[1], vert_coords[index]);
        index++;
        copy_v3_v3(bezt->vec[2], vert_coords[index]);
        index++;
      }
    }
    else {
      BPoint *bp = nu.bp;

      for (int i = 0; i < nu.pntsu * nu.pntsv; i++, bp++) {
        copy_v3_v3(bp->vec, vert_coords[index]);
        index++;
      }
    }

    if (constrain_2d) {
      BKE_nurb_project_2d(&nu);
    }

    calchandlesNurb_intern(&nu, BEZT_FLAG_SELECT, true);
  }
}

Array<float3> BKE_curve_nurbs_key_vert_coords_alloc(const ListBaseT<Nurb> *lb, const float *key)
{
  Array<float3> vert_coords(BKE_nurbList_verts_count(lb));

  int index = 0;
  for (const Nurb &nu : *lb) {
    if (nu.type == CU_BEZIER) {

      for (int i = 0; i < nu.pntsu; i++) {
        vert_coords[index] = &key[0];
        index++;
        vert_coords[index] = &key[3];
        index++;
        vert_coords[index] = &key[6];
        index++;
        key += KEYELEM_FLOAT_LEN_BEZTRIPLE;
      }
    }
    else {
      for (int i = 0; i < nu.pntsu * nu.pntsv; i++) {
        vert_coords[index] = key;
        index++;
        key += KEYELEM_FLOAT_LEN_BPOINT;
      }
    }
  }
  return vert_coords;
}

void BKE_curve_nurbs_key_vert_tilts_apply(ListBaseT<Nurb> *lb, const float *key)
{
  for (Nurb &nu : *lb) {
    if (nu.type == CU_BEZIER) {
      BezTriple *bezt = nu.bezt;

      for (int i = 0; i < nu.pntsu; i++, bezt++) {
        bezt->tilt = key[9];
        bezt->radius = key[10];
        key += KEYELEM_FLOAT_LEN_BEZTRIPLE;
      }
    }
    else {
      BPoint *bp = nu.bp;

      for (int i = 0; i < nu.pntsu * nu.pntsv; i++, bp++) {
        bp->tilt = key[3];
        bp->radius = key[4];
        key += KEYELEM_FLOAT_LEN_BPOINT;
      }
    }
  }
}

static NURBSValidationStatus nurb_check_valid(const int pnts,
                                              const short order,
                                              const short flag,
                                              const short type,
                                              const bool is_surf,
                                              int *r_points_needed)
{
  if (pnts <= 1) {
    return NURBSValidationStatus::AtLeastTwoPointsRequired;
  }
  if (type == CU_NURBS) {
    if (pnts < order) {
      return NURBSValidationStatus::MorePointsThanOrderRequired;
    }
    if (flag & CU_NURB_BEZIER) {
      int points_needed = 0;
      if (flag & CU_NURB_CYCLIC) {
        const int remainder = pnts % (order - 1);
        points_needed = remainder > 0 ? order - 1 - remainder : 0;
      }
      else if (((flag & CU_NURB_ENDPOINT) == 0) && pnts <= order) {
        points_needed = order + 1 - pnts;
      }
      if (points_needed) {
        *r_points_needed = points_needed;
        return is_surf ? NURBSValidationStatus::MoreRowsForBezierRequired :
                         NURBSValidationStatus::MorePointsForBezierRequired;
      }
    }
  }
  return NURBSValidationStatus::Valid;
}

bool BKE_nurb_valid_message(const int pnts,
                            const short order,
                            const short flag,
                            const short type,
                            const bool is_surf,
                            const int dir,
                            MutableCStr message_dst)
{
  int points_needed;
  NURBSValidationStatus status = nurb_check_valid(
      pnts, order, flag, type, is_surf, &points_needed);

  switch (status) {
    case NURBSValidationStatus::Valid:
      message_dst[0] = 0;
      return false;
    case NURBSValidationStatus::AtLeastTwoPointsRequired:
      if (dir == 1) {
        /* Exception made for curves as their pntsv == 1. */
        message_dst[0] = 0;
        return false;
      }
      STRNCPY(message_dst, RPT_("At least two points required"));
      break;
    case NURBSValidationStatus::MorePointsThanOrderRequired:
      STRNCPY(message_dst, RPT_("Must have more control points than Order"));
      break;
    case NURBSValidationStatus::MoreRowsForBezierRequired:
      SNPRINTF(message_dst,
               RPT_("%d more %s row(s) needed for Bézier"),
               points_needed,
               dir == 0 ? "U" : "V");
      break;
    case NURBSValidationStatus::MorePointsForBezierRequired:
      SNPRINTF(message_dst, RPT_("%d more point(s) needed for Bézier"), points_needed);
      break;
  }

  return true;
}

bool BKE_nurb_check_valid_u(const Nurb *nu)
{
  int points_needed;
  return NURBSValidationStatus::Valid ==
         nurb_check_valid(
             nu->pntsu, nu->orderu, nu->flagu, nu->type, nu->pntsv > 1, &points_needed);
}

bool BKE_nurb_check_valid_v(const Nurb *nu)
{
  int points_needed;
  return NURBSValidationStatus::Valid ==
         nurb_check_valid(
             nu->pntsv, nu->orderv, nu->flagv, nu->type, nu->pntsv > 1, &points_needed);
}

bool BKE_nurb_check_valid_uv(const Nurb *nu)
{
  if (!BKE_nurb_check_valid_u(nu)) {
    return false;
  }
  if ((nu->pntsv > 1) && !BKE_nurb_check_valid_v(nu)) {
    return false;
  }

  return true;
}

bool BKE_nurb_order_clamp_u(Nurb *nu)
{
  bool changed = false;
  if (nu->pntsu < nu->orderu) {
    nu->orderu = max_ii(2, nu->pntsu);
    changed = true;
  }
  return changed;
}

bool BKE_nurb_order_clamp_v(Nurb *nu)
{
  bool changed = false;
  if (nu->pntsv < nu->orderv) {
    nu->orderv = max_ii(2, nu->pntsv);
    changed = true;
  }
  return changed;
}

bool BKE_nurb_type_convert(Nurb *nu,
                           const eNurbType type,
                           const bool use_handles,
                           const char **r_err_msg)
{
  BezTriple *bezt;
  BPoint *bp;
  int a, c, nr;

  if (nu->type == CU_POLY) {
    if (type == CU_BEZIER) { /* To Bezier with vector-handles. */
      nr = nu->pntsu;
      bezt = MEM_new_array_zeroed<BezTriple>(nr, "setsplinetype2");
      nu->bezt = bezt;
      a = nr;
      bp = nu->bp;
      while (a--) {
        copy_v3_v3(bezt->vec[1], bp->vec);
        bezt->f1 = bezt->f2 = bezt->f3 = eBezTriple_Flag(bp->f1);
        bezt->h1 = bezt->h2 = HD_VECT;
        bezt->weight = bp->weight;
        bezt->radius = bp->radius;
        bp++;
        bezt++;
      }
      MEM_delete(nu->bp);
      nu->bp = nullptr;
      nu->pntsu = nr;
      nu->pntsv = 0;
      nu->type = CU_BEZIER;
      BKE_nurb_handles_calc(nu);
    }
    else if (type == CU_NURBS) {
      nu->type = CU_NURBS;
      nu->orderu = 4;
      nu->flagu &= CU_NURB_CYCLIC; /* disable all flags except for cyclic */
      BKE_nurb_knot_calc_u(nu);
      a = nu->pntsu * nu->pntsv;
      bp = nu->bp;
      while (a--) {
        bp->vec[3] = 1.0;
        bp++;
      }
    }
  }
  else if (nu->type == CU_BEZIER) { /* Bezier */
    if (ELEM(type, CU_POLY, CU_NURBS)) {
      nr = use_handles ? (3 * nu->pntsu) : nu->pntsu;
      nu->bp = MEM_new_array_zeroed<BPoint>(nr, "setsplinetype");
      a = nu->pntsu;
      bezt = nu->bezt;
      bp = nu->bp;
      while (a--) {
        if ((type == CU_POLY && bezt->h1 == HD_VECT && bezt->h2 == HD_VECT) ||
            (use_handles == false))
        {
          /* vector handle becomes one poly vertex */
          copy_v3_v3(bp->vec, bezt->vec[1]);
          bp->vec[3] = 1.0;
          bp->f1 = bezt->f2;
          if (use_handles) {
            nr -= 2;
          }
          bp->radius = bezt->radius;
          bp->weight = bezt->weight;
          bp++;
        }
        else {
          const eBezTriple_Flag *f = &bezt->f1;
          for (c = 0; c < 3; c++, f++) {
            copy_v3_v3(bp->vec, bezt->vec[c]);
            bp->vec[3] = 1.0;
            bp->f1 = *f;
            bp->radius = bezt->radius;
            bp->weight = bezt->weight;
            bp++;
          }
        }
        bezt++;
      }
      MEM_delete(nu->bezt);
      nu->bezt = nullptr;
      nu->pntsu = nr;
      nu->pntsv = 1;
      nu->orderu = 4;
      nu->orderv = 1;
      nu->type = type;

      if (type == CU_NURBS) {
        nu->flagu &= CU_NURB_CYCLIC; /* disable all flags except for cyclic */
        nu->flagu |= CU_NURB_BEZIER;
        BKE_nurb_knot_calc_u(nu);
      }
    }
  }
  else if (nu->type == CU_NURBS) {
    if (type == CU_POLY) {
      nu->type = CU_POLY;
      if (nu->knotsu) {
        MEM_delete(nu->knotsu); /* python created nurbs have a knotsu of zero */
      }
      nu->knotsu = nullptr;
      MEM_SAFE_DELETE(nu->knotsv);
    }
    else if (type == CU_BEZIER) { /* to Bezier */
      nr = nu->pntsu / 3;

      if (nr < 2) {
        if (r_err_msg != nullptr) {
          *r_err_msg = "At least 6 points required for conversion";
        }
        return false; /* conversion impossible */
      }

      bezt = MEM_new_array_zeroed<BezTriple>(nr, "setsplinetype2");
      nu->bezt = bezt;
      a = nr;
      bp = nu->bp;
      while (a--) {
        copy_v3_v3(bezt->vec[0], bp->vec);
        bezt->f1 = eBezTriple_Flag(bp->f1);
        bp++;
        copy_v3_v3(bezt->vec[1], bp->vec);
        bezt->f2 = eBezTriple_Flag(bp->f1);
        bp++;
        copy_v3_v3(bezt->vec[2], bp->vec);
        bezt->f3 = eBezTriple_Flag(bp->f1);
        bezt->radius = bp->radius;
        bezt->weight = bp->weight;
        bp++;
        bezt++;
      }
      MEM_delete(nu->bp);
      nu->bp = nullptr;
      MEM_delete(nu->knotsu);
      nu->knotsu = nullptr;
      nu->pntsu = nr;
      nu->type = CU_BEZIER;
    }
  }

  return true;
}

ListBaseT<Nurb> *BKE_curve_nurbs_get(Curve *cu)
{
  if (cu->editnurb) {
    return BKE_curve_editNurbs_get(cu);
  }

  return &cu->nurb;
}

const ListBaseT<Nurb> *BKE_curve_nurbs_get_for_read(const Curve *cu)
{
  if (cu->editnurb) {
    return BKE_curve_editNurbs_get_for_read(cu);
  }

  return &cu->nurb;
}

void BKE_curve_nurb_active_set(Curve *cu, const Nurb *nu)
{
  if (nu == nullptr) {
    cu->actnu = CU_ACT_NONE;
  }
  else {
    BLI_assert(!nu->hide);
    ListBaseT<Nurb> *nurbs = BKE_curve_editNurbs_get(cu);
    cu->actnu = BLI_findindex(nurbs, nu);
  }
}

Nurb *BKE_curve_nurb_active_get(Curve *cu)
{
  ListBaseT<Nurb> *nurbs = BKE_curve_editNurbs_get(cu);
  return static_cast<Nurb *>(BLI_findlink(nurbs, cu->actnu));
}

void *BKE_curve_vert_active_get(Curve *cu)
{
  Nurb *nu = nullptr;
  void *vert = nullptr;

  BKE_curve_nurb_vert_active_get(cu, &nu, &vert);
  return vert;
}

int BKE_curve_nurb_vert_index_get(const Nurb *nu, const void *vert)
{
  if (nu->type == CU_BEZIER) {
    BLI_assert(ARRAY_HAS_ITEM((BezTriple *)vert, nu->bezt, nu->pntsu));
    return static_cast<BezTriple *>(const_cast<void *>(vert)) - nu->bezt;
  }

  BLI_assert(ARRAY_HAS_ITEM((BPoint *)vert, nu->bp, nu->pntsu * nu->pntsv));
  return static_cast<BPoint *>(const_cast<void *>(vert)) - nu->bp;
}

void BKE_curve_nurb_vert_active_set(Curve *cu, const Nurb *nu, const void *vert)
{
  if (nu) {
    BKE_curve_nurb_active_set(cu, nu);

    if (vert) {
      cu->actvert = BKE_curve_nurb_vert_index_get(nu, vert);
    }
    else {
      cu->actvert = CU_ACT_NONE;
    }
  }
  else {
    cu->actnu = cu->actvert = CU_ACT_NONE;
  }
}

bool BKE_curve_nurb_vert_active_get(Curve *cu, Nurb **r_nu, void **r_vert)
{
  Nurb *nu = nullptr;
  void *vert = nullptr;

  if (cu->actvert != CU_ACT_NONE) {
    ListBaseT<Nurb> *nurbs = BKE_curve_editNurbs_get(cu);
    nu = static_cast<Nurb *>(BLI_findlink(nurbs, cu->actnu));

    if (nu) {
      if (nu->type == CU_BEZIER) {
        BLI_assert(nu->pntsu > cu->actvert);
        vert = &nu->bezt[cu->actvert];
      }
      else {
        BLI_assert((nu->pntsu * nu->pntsv) > cu->actvert);
        vert = &nu->bp[cu->actvert];
      }
    }
  }

  *r_nu = nu;
  *r_vert = vert;

  return (*r_vert != nullptr);
}

void BKE_curve_nurb_vert_active_validate(Curve *cu)
{
  Nurb *nu;
  void *vert;

  if (BKE_curve_nurb_vert_active_get(cu, &nu, &vert)) {
    if (nu->type == CU_BEZIER) {
      BezTriple *bezt = static_cast<BezTriple *>(vert);
      if (BEZT_ISSEL_ANY(bezt) == 0) {
        cu->actvert = CU_ACT_NONE;
      }
    }
    else {
      BPoint *bp = static_cast<BPoint *>(vert);
      if ((bp->f1 & SELECT) == 0) {
        cu->actvert = CU_ACT_NONE;
      }
    }

    if (nu->hide) {
      cu->actnu = CU_ACT_NONE;
    }
  }
}

static std::optional<Bounds<float3>> calc_nurblist_bounds(const ListBaseT<Nurb> *nurbs,
                                                          const bool use_radius)
{
  if (nurbs->is_empty()) {
    return std::nullopt;
  }
  float3 min(std::numeric_limits<float>::max());
  float3 max(std::numeric_limits<float>::lowest());
  for (const Nurb &nu : *nurbs) {
    calc_nurb_minmax(&nu, use_radius, min, max);
  }
  return Bounds<float3>{min, max};
}

std::optional<Bounds<float3>> BKE_curve_minmax(const Curve *cu, bool use_radius)
{
  const ListBaseT<Nurb> *nurb_lb = BKE_curve_nurbs_get_for_read(cu);
  const bool is_font = nurb_lb->is_empty() && (cu->len != 0);
  /* For font curves we generate temp list of splines.
   *
   * This is likely to be fine, this function is not supposed to be called
   * often, and it's the only way to get meaningful bounds for fonts.
   */
  if (is_font) {
    ListBaseT<Nurb> temp_nurb_lb{};
    BKE_vfont_to_curve_ex(
        nullptr, *cu, FO_EDIT, &temp_nurb_lb, nullptr, nullptr, nullptr, nullptr, nullptr);
    BLI_SCOPED_DEFER([&]() { BKE_nurbList_free(&temp_nurb_lb); });
    return calc_nurblist_bounds(&temp_nurb_lb, false);
  }

  return calc_nurblist_bounds(nurb_lb, use_radius);
}

bool BKE_curve_center_median(Curve *cu, float cent[3])
{
  ListBaseT<Nurb> *nurb_lb = BKE_curve_nurbs_get(cu);
  int total = 0;

  zero_v3(cent);

  for (Nurb &nu : *nurb_lb) {
    int i;

    if (nu.type == CU_BEZIER) {
      BezTriple *bezt;
      i = nu.pntsu;
      total += i * 3;
      for (bezt = nu.bezt; i--; bezt++) {
        add_v3_v3(cent, bezt->vec[0]);
        add_v3_v3(cent, bezt->vec[1]);
        add_v3_v3(cent, bezt->vec[2]);
      }
    }
    else {
      BPoint *bp;
      i = nu.pntsu * nu.pntsv;
      total += i;
      for (bp = nu.bp; i--; bp++) {
        add_v3_v3(cent, bp->vec);
      }
    }
  }

  if (total) {
    mul_v3_fl(cent, 1.0f / float(total));
  }

  return (total != 0);
}

void BKE_curve_transform_ex(Curve *cu,
                            const float mat[4][4],
                            const bool do_keys,
                            const bool do_props,
                            const float unit_scale)
{
  BPoint *bp;
  BezTriple *bezt;
  int i;

  const bool is_uniform_scaled = is_uniform_scaled_m4(mat);

  for (Nurb &nu : cu->nurb) {
    if (nu.type == CU_BEZIER) {
      i = nu.pntsu;
      for (bezt = nu.bezt; i--; bezt++) {
        mul_m4_v3(mat, bezt->vec[0]);
        mul_m4_v3(mat, bezt->vec[1]);
        mul_m4_v3(mat, bezt->vec[2]);
        if (do_props) {
          bezt->radius *= unit_scale;
        }
        if (!is_uniform_scaled) {
          if (ELEM(bezt->h1, HD_AUTO, HD_AUTO_ANIM) || ELEM(bezt->h2, HD_AUTO, HD_AUTO_ANIM)) {
            bezt->h1 = bezt->h2 = HD_ALIGN;
          }
        }
      }
      BKE_nurb_handles_calc(&nu);
    }
    else {
      i = nu.pntsu * nu.pntsv;
      for (bp = nu.bp; i--; bp++) {
        mul_m4_v3(mat, bp->vec);
        if (do_props) {
          bp->radius *= unit_scale;
        }
      }
    }
  }

  if (do_keys && cu->key) {
    for (KeyBlock &kb : cu->key->block) {
      float *fp = static_cast<float *>(kb.data);
      int n = kb.totelem;

      for (Nurb &nu : cu->nurb) {
        if (nu.type == CU_BEZIER) {
          for (i = nu.pntsu; i && (n -= KEYELEM_ELEM_LEN_BEZTRIPLE) >= 0; i--) {
            mul_m4_v3(mat, &fp[0]);
            mul_m4_v3(mat, &fp[3]);
            mul_m4_v3(mat, &fp[6]);
            if (do_props) {
              fp[10] *= unit_scale; /* radius */
            }
            fp += KEYELEM_FLOAT_LEN_BEZTRIPLE;
          }
        }
        else {
          for (i = nu.pntsu * nu.pntsv; i && (n -= KEYELEM_ELEM_LEN_BPOINT) >= 0; i--) {
            mul_m4_v3(mat, fp);
            if (do_props) {
              fp[4] *= unit_scale; /* radius */
            }
            fp += KEYELEM_FLOAT_LEN_BPOINT;
          }
        }
      }
    }
  }
}

void BKE_curve_transform(Curve *cu, const float mat[4][4], const bool do_keys, const bool do_props)
{
  float unit_scale = mat4_to_scale(mat);
  BKE_curve_transform_ex(cu, mat, do_keys, do_props, unit_scale);
}

void BKE_curve_translate(Curve *cu, const float offset[3], const bool do_keys)
{
  ListBaseT<Nurb> *nurb_lb = BKE_curve_nurbs_get(cu);

  for (Nurb &nu : *nurb_lb) {
    if (nu.type == CU_BEZIER) {
      int i = nu.pntsu;
      for (BezTriple *bezt = nu.bezt; i--; bezt++) {
        add_v3_v3(bezt->vec[0], offset);
        add_v3_v3(bezt->vec[1], offset);
        add_v3_v3(bezt->vec[2], offset);
      }
    }
    else {
      int i = nu.pntsu * nu.pntsv;
      for (BPoint *bp = nu.bp; i--; bp++) {
        add_v3_v3(bp->vec, offset);
      }
    }
  }

  if (do_keys && cu->key) {
    for (KeyBlock &kb : cu->key->block) {
      float *fp = static_cast<float *>(kb.data);
      int n = kb.totelem;

      for (Nurb &nu : cu->nurb) {
        if (nu.type == CU_BEZIER) {
          for (int i = nu.pntsu; i && (n -= KEYELEM_ELEM_LEN_BEZTRIPLE) >= 0; i--) {
            add_v3_v3(&fp[0], offset);
            add_v3_v3(&fp[3], offset);
            add_v3_v3(&fp[6], offset);
            fp += KEYELEM_FLOAT_LEN_BEZTRIPLE;
          }
        }
        else {
          for (int i = nu.pntsu * nu.pntsv; i && (n -= KEYELEM_ELEM_LEN_BPOINT) >= 0; i--) {
            add_v3_v3(fp, offset);
            fp += KEYELEM_FLOAT_LEN_BPOINT;
          }
        }
      }
    }
  }
}

void BKE_curve_material_index_remove(Curve *cu, int index)
{
  if (cu->ob_type == OB_FONT) {
    CharInfo *info = cu->strinfo;
    for (int i = cu->len_char32 - 1; i >= 0; i--, info++) {
      if (info->mat_nr && info->mat_nr >= index) {
        info->mat_nr--;
      }
    }
  }
  else {
    for (Nurb &nu : cu->nurb) {
      if (nu.mat_nr && nu.mat_nr >= index) {
        nu.mat_nr--;
      }
    }
  }
}

bool BKE_curve_material_index_used(const Curve *cu, int index)
{
  if (cu->ob_type == OB_FONT) {
    const CharInfo *info = cu->strinfo;
    for (int i = cu->len_char32 - 1; i >= 0; i--, info++) {
      if (info->mat_nr == index) {
        return true;
      }
    }
  }
  else {
    for (const Nurb &nu : cu->nurb) {
      if (nu.mat_nr == index) {
        return true;
      }
    }
  }

  return false;
}

void BKE_curve_material_index_clear(Curve *cu)
{
  if (cu->ob_type == OB_FONT) {
    CharInfo *info = cu->strinfo;
    for (int i = cu->len_char32 - 1; i >= 0; i--, info++) {
      info->mat_nr = 0;
    }
  }
  else {
    for (Nurb &nu : cu->nurb) {
      nu.mat_nr = 0;
    }
  }
}

bool BKE_curve_material_index_validate(Curve *cu)
{
  bool is_valid = true;

  if (cu->ob_type == OB_FONT) {
    CharInfo *info = cu->strinfo;
    const int max_idx = max_ii(0, cu->totcol); /* OB_FONT use 1 as first mat index, not 0!!! */
    int i;
    for (i = cu->len_char32 - 1; i >= 0; i--, info++) {
      if (info->mat_nr > max_idx) {
        info->mat_nr = 0;
        is_valid = false;
      }
    }
  }
  else {
    const int max_idx = max_ii(0, cu->totcol - 1);
    for (Nurb &nu : cu->nurb) {
      if (nu.mat_nr > max_idx) {
        nu.mat_nr = 0;
        is_valid = false;
      }
    }
  }

  if (!is_valid) {
    DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
    return true;
  }
  return false;
}

void BKE_curve_material_remap(Curve *cu, const uint *remap, uint remap_len)
{
  const short remap_len_short = short(remap_len);

#define MAT_NR_REMAP(n) \
  if (n < remap_len_short) { \
    BLI_assert(n >= 0 && remap[n] < remap_len_short); \
    n = remap[n]; \
  } \
  ((void)0)

  if (cu->ob_type == OB_FONT) {
    CharInfo *strinfo;
    int charinfo_len, i;

    if (cu->editfont) {
      EditFont *ef = cu->editfont;
      strinfo = ef->textbufinfo;
      charinfo_len = ef->len;
    }
    else {
      strinfo = cu->strinfo;
      charinfo_len = cu->len_char32;
    }

    for (i = 0; i <= charinfo_len; i++) {
      MAT_NR_REMAP(strinfo[i].mat_nr);
    }
  }
  else {
    ListBaseT<Nurb> *nurbs = BKE_curve_editNurbs_get(cu);

    if (nurbs) {
      for (Nurb &nu : *nurbs) {
        MAT_NR_REMAP(nu.mat_nr);
      }
    }
  }

#undef MAT_NR_REMAP
}

void BKE_curve_smooth_flag_set(Curve *cu, const bool use_smooth)
{
  if (use_smooth) {
    for (Nurb &nu : cu->nurb) {
      nu.flag |= CU_SMOOTH;
    }
  }
  else {
    for (Nurb &nu : cu->nurb) {
      nu.flag &= ~CU_SMOOTH;
    }
  }
}

void BKE_curve_rect_from_textbox(const Curve *cu, const TextBox *tb, rctf *r_rect)
{
  r_rect->xmin = cu->xof + tb->x;
  r_rect->ymax = cu->yof + tb->y + cu->fsize;

  r_rect->xmax = r_rect->xmin + tb->w;
  r_rect->ymin = r_rect->ymax - tb->h;
}

void BKE_curve_correct_bezpart(const float v1[2], float v2[2], float v3[2], const float v4[2])
{
  float h1[2], h2[2], len1, len2, len, fac;

  /* Calculate handle deltas. */
  h1[0] = v1[0] - v2[0];
  h1[1] = v1[1] - v2[1];

  h2[0] = v4[0] - v3[0];
  h2[1] = v4[1] - v3[1];

  /* Calculate distances:
   * - len  = span of time between keyframes
   * - len1 = length of handle of start key
   * - len2 = length of handle of end key
   */
  len = v4[0] - v1[0];
  len1 = fabsf(h1[0]);
  len2 = fabsf(h2[0]);

  /* If the handles have no length, no need to do any corrections. */
  if ((len1 + len2) == 0.0f) {
    return;
  }

  /* the two handles cross over each other, so force them
   * apart using the proportion they overlap
   */
  if ((len1 + len2) > len) {
    fac = len / (len1 + len2);

    v2[0] = (v1[0] - fac * h1[0]);
    v2[1] = (v1[1] - fac * h1[1]);

    v3[0] = (v4[0] - fac * h2[0]);
    v3[1] = (v4[1] - fac * h2[1]);
  }
}

std::optional<int> Curve::material_index_max() const
{
  if (this->nurb.is_empty()) {
    return std::nullopt;
  }
  int max_index = 0;
  for (const Nurb &nurb : this->nurb) {
    max_index = std::max<int>(max_index, nurb.mat_nr);
  }
  return clamp_i(max_index, 0, MAXMAT);
}

/* **** Depsgraph evaluation **** */

void BKE_curve_eval_geometry(Depsgraph *depsgraph, Curve *curve)
{
  /* Texture space only. Construction history is replayed on the main thread. */
  DEG_debug_print_eval(depsgraph, __func__, curve->id.name, curve);
  BKE_curve_texspace_calc(curve);
  if (DEG_is_active(depsgraph)) {
    Curve *curve_orig = DEG_get_original(curve);
    if (curve->texspace_flag & CU_TEXSPACE_FLAG_AUTO_EVALUATED) {
      curve_orig->texspace_flag |= CU_TEXSPACE_FLAG_AUTO_EVALUATED;
      copy_v3_v3(curve_orig->texspace_location, curve->texspace_location);
      copy_v3_v3(curve_orig->texspace_size, curve->texspace_size);
    }
  }
}

/* Draw Engine */

void (*BKE_curve_batch_cache_dirty_tag_cb)(Curve *cu, int mode) = nullptr;
void (*BKE_curve_batch_cache_free_cb)(Curve *cu) = nullptr;

void BKE_curve_batch_cache_dirty_tag(Curve *cu, int mode)
{
  if (cu->batch_cache) {
    BKE_curve_batch_cache_dirty_tag_cb(cu, mode);
  }
}
void BKE_curve_batch_cache_free(Curve *cu)
{
  if (cu->batch_cache) {
    BKE_curve_batch_cache_free_cb(cu);
  }
}

float subj0[] = {0.512000,0.938000, 0.374000,0.950000, 0.248000,0.908000, 0.170000,0.866000, 0.092000,0.740000, 0.092000,0.602000, 0.092000,0.440000, 0.116000,0.260000, 0.254000,0.110000, 0.476000,0.074000, 0.746000,0.092000, 0.836000,0.206000, 0.848000,0.422000, 0.812000,0.644000, 0.716000,0.686000, 0.614000,0.734000, 0.488000,0.728000, 0.386000,0.710000, 0.260000,0.626000, 0.272000,0.476000, 0.350000,0.338000, 0.482000,0.278000, 0.632000,0.308000, 0.644000,0.404000, 0.638000,0.494000, 0.590000,0.572000, 0.494000,0.584000, 0.422000,0.518000, 0.458000,0.392000, 0.548000,0.398000, 0.506000,0.506000, 0.572000,0.506000, 0.596000,0.386000, 0.566000,0.338000, 0.470000,0.338000, 0.368000,0.434000, 0.374000,0.608000, 0.578000,0.656000, 0.680000,0.644000, 0.740000,0.554000, 0.782000,0.308000, 0.758000,0.224000, 0.548000,0.164000, 0.338000,0.224000, 0.212000,0.374000, 0.170000,0.626000, 0.236000,0.764000, 0.368000,0.824000, 0.524000,0.836000, 1.184000,0.848000}; int subj0_nv=50;

static ThreadMutex debug_gridmesh_mutex = BLI_MUTEX_INITIALIZER;

void debug_gridmesh(GridMesh *gm, const char *filename) {
	BLI_mutex_lock(&debug_gridmesh_mutex);
	FILE *f = fopen(filename, "w");
	if (!f) {
		BLI_mutex_unlock(&debug_gridmesh_mutex);
		return;
	}

	fprintf(f, "# GridMesh Debug Output\n");
	fprintf(f, "# Grid dimensions: %d x %d\n", gm->nx, gm->ny);
	fprintf(f, "# Domain: [%f,%f] x [%f,%f]\n", gm->llx, gm->urx, gm->lly, gm->ury);

	// Output grid coordinates
	for (int i = 1; i < gm->coords_len; i++) {
		GridMeshCoord &coord = gm->coords[i];
		fprintf(f, "v %f %f 0.0\n", coord.x, coord.y);
	}

	fclose(f);
	BLI_mutex_unlock(&debug_gridmesh_mutex);
}
// File-scope hint to carry trim type from trimming stage to render stage
static int g_render_trim_type_hint = 0;


GridMesh *BKE_nurb_compute_trimmed_GridMesh(Nurb* nu) {
	/* H2 ENTRY */
	int grid_entry_trim_count = BLI_listbase_count(&nu->trims);
	int grid_entry_first_type = 0;
	if (grid_entry_trim_count > 0) {
		NurbTrim *entry_nt = (NurbTrim*)nu->trims.first();
		grid_entry_first_type = entry_nt->type;
	}
	NURBS_DLOG( "[H2 ENTRY] GRIDMESH: nu=%p trims=%d first_type=%d\n", (void*)nu, grid_entry_trim_count, grid_entry_first_type);

	// Figure out the domain
	float ustart,uend,vstart,vend;
	BKE_nurbs_domain(nu,&ustart,&uend,&vstart,&vend);
	/* Use correct span count: cyclic uses pntsu/pntsv spans; non-cyclic uses (pntsu - order + 1). */
	int spans_u = (nu->flagu & CU_NURB_CYCLIC) ? nu->pntsu : (nu->pntsu - nu->orderu + 1);
	if (spans_u < 1) spans_u = 1;
	int spans_v = (nu->flagv & CU_NURB_CYCLIC) ? nu->pntsv : (nu->pntsv - nu->orderv + 1);
	if (spans_v < 1) spans_v = 1;
	int resolu = (nu->resolu > 0) ? nu->resolu : 1;
	int resolv = (nu->resolv > 0) ? nu->resolv : 1;
	int totu = spans_u * resolu;
	int totv = spans_v * resolv;

	/* DEBUG: Print GridMesh setup */
	NURBS_DLOG( "[GRIDMESH DEBUG] Creating GridMesh: totu=%d, totv=%d, domain=[%.3f,%.3f]x[%.3f,%.3f]\n",
	        totu, totv, ustart, uend, vstart, vend);
	NURBS_DLOG( "[GRIDMESH DEBUG] Trim count: %d\n", BLI_listbase_count(&nu->trims));

	// Trim the uniform grid in 2D UV space
	GridMesh *gm = new GridMesh();
	gm->totu = totu;
	gm->totv = totv;
	gm->set_ll_ur(ustart,vstart,uend,vend);
		/* Center bins for cyclic directions to avoid sampling exactly on the seam. */
		{
			double llx = ustart, lly = vstart, urx = uend, ury = vend;
			const bool cyclic_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
			const bool cyclic_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
			const double dx = (uend - ustart) / std::max(totu, 1);
			const double dy = (vend - vstart) / std::max(totv, 1);
			if (cyclic_u && totu > 0) { llx += 0.5 * dx; urx -= 0.5 * dx; }
			if (cyclic_v && totv > 0) { lly += 0.5 * dy; ury -= 0.5 * dy; }
			gm->set_ll_ur(llx, lly, urx, ury);
		}

	gm->init_grid(totu,totv);

	/* DEBUG: Print grid initialization */
	NURBS_DLOG( "[GRIDMESH DEBUG] Grid initialized\n");


		// Use a local render trim type captured from the last processed NurbTrim.
		// This avoids relying on gm->last_trim_type which may be mutated elsewhere.
		int render_trim_type = 0;

	// Trim
//	gm->begin_recording();
	int trim_idx = 0;
	for (NurbTrim *nt=(NurbTrim*)nu->trims.first(); nt; nt=nt->next) {
		float (*trim_uv_pts)[2];
		int num_trimpts = BKE_nurbTrim_tess(nt, &trim_uv_pts);

			// H1 minimal diagnostics: confirm we are trimming with this gm/nu and trim type
			NURBS_DLOG( "[H2 TRIM] UV_MESH: gm=%p nu=%p trim_idx=%d nt_type=%d\n",
			        (void*)gm, (void*)nu, trim_idx, nt->type);

		/* DEBUG: Print trim processing */
		NURBS_DLOG( "[GRIDMESH DEBUG] Processing trim %d: type=%d, points=%d\n",
		        trim_idx, nt->type, num_trimpts);
		if (num_trimpts > 0 && trim_uv_pts) {
			NURBS_DLOG( "[GRIDMESH DEBUG]   First point: (%.3f, %.3f)\n",
			        trim_uv_pts[0][0], trim_uv_pts[0][1]);
			NURBS_DLOG( "[GRIDMESH DEBUG]   Last point: (%.3f, %.3f)\n",
			        trim_uv_pts[num_trimpts-1][0], trim_uv_pts[num_trimpts-1][1]);
		}

		int trim_poly = gm->poly_new((float*)trim_uv_pts, num_trimpts*2);
		NURBS_DLOG( "[GRIDMESH DEBUG]   Created poly: %d\n", trim_poly);

		// CRITICAL: Close the polygon into a cycle
		gm->poly_set_cyclic(trim_poly, true);
		NURBS_DLOG( "[GRIDMESH DEBUG]   Set poly cyclic\n");
			// Record op type for render stage on the GridMesh and global hint
			gm->render_trim_type = nt->type;
			g_render_trim_type_hint = nt->type;
			NURBS_DLOG( "[GRIDMESH DEBUG]   Recorded render_trim_type=%d (hint=%d)\n", gm->render_trim_type, g_render_trim_type_hint);



		switch (nt->type) {
			case CU_TRIM_EXTERIOR:
				NURBS_DLOG( "[GRIDMESH DEBUG]   Applying bool_AND\n");
				gm->bool_AND(trim_poly);
				break;
			case CU_TRIM_INTERIOR:
				NURBS_DLOG( "[GRIDMESH DEBUG]   Applying bool_SUB\n");
				gm->bool_SUB(trim_poly);
				break;
			case CU_TRIM_ISLAND:
				NURBS_DLOG( "[GRIDMESH DEBUG]   Applying bool_ADD (treated as SUB for now)\n");
				/* TODO: Implement ADD/UNION properly; fallback to SUB to remove interior island */
				gm->bool_SUB(trim_poly);
				break;


			default:
				fprintf(stderr,"WARNING: invalid trim type %i!\n",nt->type);
				gm->bool_SUB(trim_poly);
				break;
		}

			// Track the applied trim type for render stage decisions.
			render_trim_type = nt->type;

		MEM_freeN(trim_uv_pts);
		trim_idx++;

			// Capture the type of the last processed trim for rendering decisions
			render_trim_type = nt->type;

	}

	NURBS_DLOG( "[GRIDMESH DEBUG] Processed %d trims\n", trim_idx);
//	static ThreadMutex *mutex = NULL;
//	if (!mutex) {
//		mutex = (ThreadMutex*)MEM_callocN(sizeof(ThreadMutex), "ThreadMutex");
//		BLI_mutex_init(mutex);
//	}
//	BLI_mutex_lock(mutex);
//	gm->dump_recording();
//	BLI_mutex_unlock(mutex);
	return gm;
}

/* H2 control: optional forced render op for the current evaluation (0=off, else CU_TRIM_*) */
int g_h2_forced_render_op = 0;

/* Tessellated trim in the same 0-1 UV space the grid boolean uses. */
struct TrimLoop2D {
  int type;
  int npts;
  float (*pts)[2];
};

static void trim_loops_free(std::vector<TrimLoop2D> &loops)
{
  for (TrimLoop2D &loop : loops) {
    if (loop.pts != nullptr) {
      MEM_freeN(loop.pts);
      loop.pts = nullptr;
    }
  }
  loops.clear();
}

/* Kept region after every boolean: inside each exterior loop, outside each hole.
 * This is the region the last boolean left, not the classification of trims.first. */
static bool uv_point_in_final_trim_region(const float pt[2], const std::vector<TrimLoop2D> &loops)
{
  bool seen_exterior = false;
  bool in_all_exteriors = true;
  for (const TrimLoop2D &loop : loops) {
    if (loop.pts == nullptr || loop.npts < 3) {
      continue;
    }
    const bool inside = isect_point_poly_v2(pt, loop.pts, (unsigned int)loop.npts);
    if (loop.type == CU_TRIM_EXTERIOR) {
      seen_exterior = true;
      if (!inside) {
        in_all_exteriors = false;
      }
    }
    else if (ELEM(loop.type, CU_TRIM_INTERIOR, CU_TRIM_ISLAND)) {
      if (inside) {
        return false;
      }
    }
  }
  if (seen_exterior && !in_all_exteriors) {
    return false;
  }
  return true;
}

/* True when the ring is still the cell's four grid corners. A clip replaces that quad. */
static bool poly_matches_cell_corners(GridMesh *gm, int poly, int cell_i, int cell_j)
{
  if (gm == nullptr || poly <= 0 || gm->v[poly].next == 0) {
    return false;
  }
  if (gm->v[poly].is_pristine) {
    return true;
  }
  const int ll = gm->gridpt_for_cell(cell_i, cell_j);
  const int stride = gm->nx + 1;
  const int corner_ids[4] = {ll, ll + 1, ll + stride, ll + stride + 1};
  double cxy[4][2];
  for (int c = 0; c < 4; c++) {
    if (corner_ids[c] <= 0 || corner_ids[c] >= gm->coords_len) {
      return false;
    }
    cxy[c][0] = gm->coords[corner_ids[c]].x;
    cxy[c][1] = gm->coords[corner_ids[c]].y;
  }
  bool seen[4] = {false, false, false, false};
  const double eps = 1.0e-5;
  int count = 0;
  int vert = poly;
  do {
    double xyz[3];
    gm->vert_get_coord(vert, xyz);
    int match = -1;
    for (int c = 0; c < 4; c++) {
      if (fabs(xyz[0] - cxy[c][0]) <= eps && fabs(xyz[1] - cxy[c][1]) <= eps) {
        match = c;
        break;
      }
    }
    if (match < 0) {
      return false;
    }
    seen[match] = true;
    count++;
    vert = gm->v[vert].next;
  } while (vert && vert != poly && count < 8);
  return seen[0] && seen[1] && seen[2] && seen[3];
}

/* One clipped cell, before polyfill.
 * Keep grid corners that are inside the ring, and one intersection each time the
 * trim enters or leaves a grid edge. Adjacent cells share that intersection by
 * the edge and its parameter. Samples inside the cell are added only when the
 * arc's distance to the chord between those anchors exceeds a fraction of the
 * short edge. A straight edge or a shallow arc stays a chord. */
struct CellRingSample {
  double x, y;
  int src_idx;
};

struct TrimKink {
  double x, y;
};

struct SharedTrimVerts {
  GridMesh *gm = nullptr;
  double on_tol = 1.0e-5;
  double match_tol = 1.0e-5;
  double corner_merge = 1.0e-5;
  double cross_span = 1.0e-4;
  double sag_tol = 1.0e-4;
  struct Hit {
    double param;
    int coord;
  };
  std::map<std::pair<int, int>, std::vector<Hit>> edge_hits;

  int add_coord(double x, double y)
  {
    const int idx = gm->coords_len;
    gm->coords_reserve(++gm->coords_len);
    gm->coords[idx].x = float(x);
    gm->coords[idx].y = float(y);
    return idx;
  }

  int corner(int gu, int gv)
  {
    const int idx = gm->gridpt_for_cell(gu, gv);
    if (idx > 0 && idx < gm->coords_len) {
      return idx;
    }
    return add_coord(gm->llx + double(gu) * gm->dx, gm->lly + double(gv) * gm->dy);
  }

  int edge(int axis, int line, double param)
  {
    /* Keep u=0 and u=1 as two columns. Only pull a sample that fell just
     * outside a grid segment back onto that segment before it is shared. */
    if (axis != 0) {
      axis = 1;
    }
    const int line_max = (axis == 0) ? gm->nx : gm->ny;
    if (line < 0) {
      line = 0;
    }
    else if (line > line_max) {
      line = line_max;
    }
    const double origin = (axis == 0) ? gm->lly : gm->llx;
    const double step = (axis == 0) ? gm->dy : gm->dx;
    const int span = (axis == 0) ? gm->ny : gm->nx;
    const double lo = origin;
    const double hi = origin + double(std::max(span, 0)) * step;
    if (!(param >= lo)) {
      param = lo;
    }
    else if (param > hi) {
      param = hi;
    }
    std::vector<Hit> &hits = edge_hits[std::make_pair(axis, line)];
    int best = -1;
    double best_d = 1.0e300;
    for (const Hit &hit : hits) {
      const double d = fabs(hit.param - param);
      if (d <= match_tol && d < best_d) {
        best = hit.coord;
        best_d = d;
      }
    }
    if (best >= 0) {
      return best;
    }
    const double canon = std::round(param / match_tol) * match_tol;
    double sx, sy;
    if (axis == 0) {
      sx = gm->llx + double(line) * gm->dx;
      sy = canon;
    }
    else {
      sx = canon;
      sy = gm->lly + double(line) * gm->dy;
    }
    const int idx = add_coord(sx, sy);
    hits.push_back(Hit{canon, idx});
    return idx;
  }

  int sample(double x, double y, int src_idx)
  {
    if (src_idx > 0 && src_idx < gm->coords_len) {
      return src_idx;
    }
    return add_coord(x, y);
  }
};

static double dir_turn(double ax, double ay, double bx, double by)
{
  const double na = std::hypot(ax, ay);
  const double nb = std::hypot(bx, by);
  if (na < 1.0e-12 || nb < 1.0e-12) {
    return 0.0;
  }
  double c = (ax * bx + ay * by) / (na * nb);
  if (c > 1.0) {
    c = 1.0;
  }
  else if (c < -1.0) {
    c = -1.0;
  }
  return std::acos(c);
}

static bool near_grid_index(
    double t, double origin, double step, int max_line, double tol, int *line)
{
  if (!(step > 0.0)) {
    return false;
  }
  const double k = (t - origin) / step;
  const double r = std::round(k);
  if (r < -0.5 || r > double(max_line) + 0.5) {
    return false;
  }
  if (fabs(k - r) * step > tol) {
    return false;
  }
  *line = int(r);
  return true;
}

static double point_seg_dist(double px, double py, double ax, double ay, double bx, double by)
{
  const double vx = bx - ax;
  const double vy = by - ay;
  const double l2 = vx * vx + vy * vy;
  if (l2 < 1.0e-20) {
    return std::hypot(px - ax, py - ay);
  }
  double t = ((px - ax) * vx + (py - ay) * vy) / l2;
  if (t < 0.0) {
    t = 0.0;
  }
  else if (t > 1.0) {
    t = 1.0;
  }
  return std::hypot(px - (ax + t * vx), py - (ay + t * vy));
}

static void simplify_between(const CellRingSample *pts,
                             int n,
                             int i0,
                             int i1,
                             double ax,
                             double ay,
                             double bx,
                             double by,
                             double tol,
                             std::vector<int> &extra,
                             int depth)
{
  if (depth > 64 || n <= 0) {
    return;
  }
  const int span = (i1 - i0 + n) % n;
  if (span <= 1) {
    return;
  }
  int best = -1;
  double best_d = 0.0;
  for (int s = 1; s < span; s++) {
    const int i = (i0 + s) % n;
    const double d = point_seg_dist(pts[i].x, pts[i].y, ax, ay, bx, by);
    if (d > best_d) {
      best_d = d;
      best = i;
    }
  }
  if (best < 0 || best_d <= tol) {
    return;
  }
  simplify_between(pts, n, i0, best, ax, ay, pts[best].x, pts[best].y, tol, extra, depth + 1);
  extra.push_back(best);
  simplify_between(pts, n, best, i1, pts[best].x, pts[best].y, bx, by, tol, extra, depth + 1);
}

static void collect_trim_kinks(const std::vector<TrimLoop2D> &loops, std::vector<TrimKink> &kinks)
{
  constexpr double k_turn = 30.0 * 3.141592653589793 / 180.0;
  for (const TrimLoop2D &loop : loops) {
    if (loop.pts == nullptr || loop.npts < 3) {
      continue;
    }
    std::vector<TrimKink> seq;
    seq.reserve(size_t(loop.npts));
    for (int i = 0; i < loop.npts; i++) {
      const double x = loop.pts[i][0];
      const double y = loop.pts[i][1];
      if (!seq.empty() && std::hypot(x - seq.back().x, y - seq.back().y) <= 1.0e-8) {
        continue;
      }
      seq.push_back(TrimKink{x, y});
    }
    if (seq.size() >= 2 && std::hypot(seq.front().x - seq.back().x, seq.front().y - seq.back().y) <= 1.0e-8) {
      seq.pop_back();
    }
    const int n = int(seq.size());
    if (n < 3) {
      continue;
    }
    for (int i = 0; i < n; i++) {
      const TrimKink &p = seq[(i + n - 1) % n];
      const TrimKink &c = seq[i];
      const TrimKink &q = seq[(i + 1) % n];
      if (dir_turn(c.x - p.x, c.y - p.y, q.x - c.x, q.y - c.y) >= k_turn) {
        kinks.push_back(c);
      }
    }
  }
}

static bool condense_cell_ring(const CellRingSample *pts,
                               int n,
                               SharedTrimVerts *share,
                               const std::vector<TrimKink> &kinks,
                               float (*coords_out)[2],
                               int *reindex_out,
                               int max_out,
                               int *n_out,
                               int *arc_added)
{
  *n_out = 0;
  if (pts == nullptr || share == nullptr || share->gm == nullptr || n < 3 || max_out < 3) {
    return false;
  }
  GridMesh *gm = share->gm;
  constexpr double k_kink_match = 1.0e-4;

  struct RingClass {
    int kind; /* 0 interior, 1 corner, 2 edge */
    int axis, line, gu, gv;
    double param;
  };
  std::vector<RingClass> ring_kind;
  ring_kind.resize(size_t(n));
  for (int i = 0; i < n; i++) {
    RingClass &c = ring_kind[size_t(i)];
    c.kind = 0;
    c.axis = c.line = c.gu = c.gv = 0;
    c.param = 0.0;
    int uline = 0, vline = 0;
    const bool on_u = near_grid_index(pts[i].x, gm->llx, gm->dx, gm->nx, share->on_tol, &uline);
    const bool on_v = near_grid_index(pts[i].y, gm->lly, gm->dy, gm->ny, share->on_tol, &vline);
    if (on_u && on_v) {
      c.kind = 1;
      c.gu = uline;
      c.gv = vline;
    }
    else if (on_u) {
      c.kind = 2;
      c.axis = 0;
      c.line = uline;
      c.param = pts[i].y;
    }
    else if (on_v) {
      c.kind = 2;
      c.axis = 1;
      c.line = vline;
      c.param = pts[i].x;
    }
  }

  auto near_kink = [&](double x, double y) -> bool {
    for (const TrimKink &kink : kinks) {
      if (std::hypot(x - kink.x, y - kink.y) <= k_kink_match) {
        return true;
      }
    }
    return false;
  };

  std::vector<char> anchor_flag(size_t(n), 0);
  for (int i = 0; i < n; i++) {
    if (ring_kind[size_t(i)].kind == 1) {
      anchor_flag[size_t(i)] = 1;
    }
    else if (near_kink(pts[i].x, pts[i].y)) {
      anchor_flag[size_t(i)] = 2;
    }
  }

  int start = 0;
  for (int i = 0; i < n; i++) {
    const int p = (i + n - 1) % n;
    const bool cont = ring_kind[size_t(i)].kind == 2 && ring_kind[size_t(p)].kind == 2 &&
                      ring_kind[size_t(i)].axis == ring_kind[size_t(p)].axis &&
                      ring_kind[size_t(i)].line == ring_kind[size_t(p)].line;
    if (!cont) {
      start = i;
      break;
    }
  }
  auto near_corner = [&](int id) -> bool {
    for (int k = 0; k < n; k++) {
      if (ring_kind[size_t(k)].kind != 1) {
        continue;
      }
      if (std::hypot(pts[id].x - pts[k].x, pts[id].y - pts[k].y) <= share->corner_merge) {
        return true;
      }
    }
    return false;
  };
  int s = 0;
  while (s < n) {
    const int i = (start + s) % n;
    if (ring_kind[size_t(i)].kind != 2) {
      s++;
      continue;
    }
    std::vector<int> run;
    int t = s;
    const int axis = ring_kind[size_t(i)].axis;
    const int line = ring_kind[size_t(i)].line;
    while (t < n) {
      const int j = (start + t) % n;
      if (ring_kind[size_t(j)].kind != 2 || ring_kind[size_t(j)].axis != axis || ring_kind[size_t(j)].line != line) {
        break;
      }
      run.push_back(j);
      t++;
    }
    double pmin = ring_kind[size_t(run[0])].param;
    double pmax = pmin;
    for (const int id : run) {
      pmin = std::min(pmin, ring_kind[size_t(id)].param);
      pmax = std::max(pmax, ring_kind[size_t(id)].param);
    }
    if (pmax - pmin <= share->cross_span) {
      const double mid = 0.5 * (pmin + pmax);
      int best = run[0];
      double bd = fabs(ring_kind[size_t(best)].param - mid);
      for (const int id : run) {
        const double d = fabs(ring_kind[size_t(id)].param - mid);
        if (d < bd) {
          bd = d;
          best = id;
        }
      }
      const int before = (run.front() + n - 1) % n;
      const int after = (run.back() + 1) % n;
      const bool between_corners = ring_kind[size_t(before)].kind == 1 &&
                                   ring_kind[size_t(after)].kind == 1;
      if (!between_corners && !near_corner(best)) {
        anchor_flag[size_t(best)] = 3;
      }
    }
    else {
      /* A straight run along the edge ends at the cell corner already kept.
       * The first tessellation sample is not a second intersection. */
      const int before = (run.front() + n - 1) % n;
      const int after = (run.back() + 1) % n;
      if (ring_kind[size_t(before)].kind != 1 && !near_corner(run.front())) {
        anchor_flag[size_t(run.front())] = 3;
      }
      if (ring_kind[size_t(after)].kind != 1 && !near_corner(run.back())) {
        anchor_flag[size_t(run.back())] = 3;
      }
    }
    s = t;
  }

  struct Anchor {
    int ring_i;
    int coord;
    double x, y;
  };
  std::vector<Anchor> anchors;
  anchors.reserve(size_t(n));
  auto push_anchor = [&](int ring_i, int coord) {
    for (const Anchor &have : anchors) {
      if (have.ring_i == ring_i || have.coord == coord) {
        return;
      }
    }
    Anchor a;
    a.ring_i = ring_i;
    a.coord = coord;
    a.x = gm->coords[coord].x;
    a.y = gm->coords[coord].y;
    anchors.push_back(a);
  };
  for (int i = 0; i < n; i++) {
    if (!anchor_flag[size_t(i)]) {
      continue;
    }
    int coord;
    if (ring_kind[size_t(i)].kind == 1) {
      coord = share->corner(ring_kind[size_t(i)].gu, ring_kind[size_t(i)].gv);
    }
    else if (ring_kind[size_t(i)].kind == 2) {
      coord = share->edge(ring_kind[size_t(i)].axis, ring_kind[size_t(i)].line, ring_kind[size_t(i)].param);
    }
    else {
      coord = share->sample(pts[i].x, pts[i].y, pts[i].src_idx);
    }
    push_anchor(i, coord);
  }

  auto has_ring = [&](int ring_i) -> bool {
    for (const Anchor &have : anchors) {
      if (have.ring_i == ring_i) {
        return true;
      }
    }
    return false;
  };
  if (anchors.empty()) {
    int best = 0;
    for (int i = 1; i < n; i++) {
      if (pts[i].x < pts[best].x - 1.0e-12 ||
          (fabs(pts[i].x - pts[best].x) <= 1.0e-12 && pts[i].y < pts[best].y))
      {
        best = i;
      }
    }
    push_anchor(best, share->sample(pts[best].x, pts[best].y, pts[best].src_idx));
  }
  while (anchors.size() < 3 && int(anchors.size()) < n) {
    int best = -1;
    double best_d = -1.0;
    for (int i = 0; i < n; i++) {
      if (has_ring(i)) {
        continue;
      }
      double md = 1.0e300;
      for (const Anchor &have : anchors) {
        md = std::min(md, std::hypot(pts[i].x - have.x, pts[i].y - have.y));
      }
      if (md > best_d) {
        best_d = md;
        best = i;
      }
    }
    if (best < 0 || best_d <= share->sag_tol) {
      break;
    }
    push_anchor(best, share->sample(pts[best].x, pts[best].y, pts[best].src_idx));
  }
  std::sort(anchors.begin(), anchors.end(), [](const Anchor &a, const Anchor &b) {
    return a.ring_i < b.ring_i;
  });
  if (anchors.size() < 2) {
    return false;
  }

  std::vector<int> out_idx;
  out_idx.reserve(size_t(std::min(n, max_out)));
  auto push_out = [&](int idx) -> bool {
    if (idx <= 0 || int(out_idx.size()) >= max_out) {
      return false;
    }
    if (!out_idx.empty()) {
      if (out_idx.back() == idx) {
        return false;
      }
      const double dx = double(gm->coords[idx].x) - double(gm->coords[out_idx.back()].x);
      const double dy = double(gm->coords[idx].y) - double(gm->coords[out_idx.back()].y);
      /* 1e-6 UV: the same sample twice. Far tighter than a cell, so a corner
       * stays distinct from an arc point. */
      if (dx * dx + dy * dy < 1.0e-12) {
        return false;
      }
    }
    out_idx.push_back(idx);
    return true;
  };

  const int na = int(anchors.size());
  for (int a = 0; a < na; a++) {
    const Anchor &A = anchors[size_t(a)];
    const Anchor &B = anchors[size_t((a + 1) % na)];
    push_out(A.coord);
    std::vector<int> extra;
    simplify_between(pts, n, A.ring_i, B.ring_i, A.x, A.y, B.x, B.y, share->sag_tol, extra, 0);
    for (const int e : extra) {
      const int coord = share->sample(pts[e].x, pts[e].y, pts[e].src_idx);
      if (push_out(coord) && arc_added != nullptr) {
        (*arc_added)++;
      }
    }
  }
  if (out_idx.size() >= 2) {
    const int a = out_idx.front();
    const int b = out_idx.back();
    const double dx = double(gm->coords[a].x) - double(gm->coords[b].x);
    const double dy = double(gm->coords[a].y) - double(gm->coords[b].y);
    if (a == b || dx * dx + dy * dy < 1.0e-12) {
      out_idx.pop_back();
    }
  }
  if (int(out_idx.size()) < 3) {
    return false;
  }
  const int nout = int(out_idx.size());
  for (int i = 0; i < nout; i++) {
    const int idx = out_idx[size_t(i)];
    coords_out[i][0] = gm->coords[idx].x;
    coords_out[i][1] = gm->coords[idx].y;
    reindex_out[i] = idx;
  }
  *n_out = nout;
  return true;
}

/**
 * A contractible trim on a periodic surface can cross the parameter seam. The 2D
 * trim grid has an ordinary [0, 1] domain, so clip the unwrapped loop into its
 * periodic tiles before trimming. Non-contractible loops (such as
 * a ring around a cylinder) keep their existing band representation.
 */
static Clipper2Lib::PathsD nurb_trim_periodic_tiles(const Nurb *nu,
                                                    const float (*uv)[2],
                                                    const int count,
                                                    bool *r_clipped = nullptr)
{
  using namespace Clipper2Lib;
  if (r_clipped != nullptr) {
    *r_clipped = false;
  }
  PathD original;
  original.reserve(size_t(count));
  for (int i = 0; i < count; i++) {
    original.emplace_back(uv[i][0], uv[i][1]);
  }
  if (nu == nullptr || count < 3 ||
      ((nu->flagu & CU_NURB_CYCLIC) == 0 && (nu->flagv & CU_NURB_CYCLIC) == 0))
  {
    return PathsD{std::move(original)};
  }

  const bool cyclic[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
  PathD unwrapped;
  unwrapped.reserve(size_t(count));
  for (int i = 0; i < count; i++) {
    PointD p(uv[i][0], uv[i][1]);
    if (!unwrapped.empty()) {
      if (cyclic[0]) {
        p.x += std::round(unwrapped.back().x - p.x);
      }
      if (cyclic[1]) {
        p.y += std::round(unwrapped.back().y - p.y);
      }
    }
    unwrapped.push_back(p);
  }

  /* A loop with a non-zero winding bounds a band, not a UV polygon. */
  for (int axis = 0; axis < 2; axis++) {
    if (!cyclic[axis]) {
      continue;
    }
    const double first = (axis == 0) ? unwrapped.front().x : unwrapped.front().y;
    const double last = (axis == 0) ? unwrapped.back().x : unwrapped.back().y;
    if (std::abs(std::round(last - first)) > 0.0) {
      return PathsD{std::move(original)};
    }
  }

  double min_u = unwrapped.front().x, max_u = min_u;
  double min_v = unwrapped.front().y, max_v = min_v;
  for (const PointD &p : unwrapped) {
    min_u = std::min(min_u, p.x);
    max_u = std::max(max_u, p.x);
    min_v = std::min(min_v, p.y);
    max_v = std::max(max_v, p.y);
  }
  const bool crosses_seam = (cyclic[0] && (min_u < -1.0e-8 || max_u > 1.0 + 1.0e-8)) ||
                            (cyclic[1] && (min_v < -1.0e-8 || max_v > 1.0 + 1.0e-8));
  if (!crosses_seam) {
    return PathsD{std::move(original)};
  }

  const int tile_u_min = cyclic[0] ? int(std::floor(min_u)) : 0;
  const int tile_u_max = cyclic[0] ? int(std::ceil(max_u - 1.0e-10)) - 1 : 0;
  const int tile_v_min = cyclic[1] ? int(std::floor(min_v)) : 0;
  const int tile_v_max = cyclic[1] ? int(std::ceil(max_v - 1.0e-10)) - 1 : 0;
  if (tile_u_max - tile_u_min > 4 || tile_v_max - tile_v_min > 4) {
    return PathsD{std::move(original)};
  }

  PathsD pieces;
  for (int tile_v = tile_v_min; tile_v <= tile_v_max; tile_v++) {
    for (int tile_u = tile_u_min; tile_u <= tile_u_max; tile_u++) {
      const RectD tile(double(tile_u), double(tile_v), double(tile_u + 1), double(tile_v + 1));
      PathsD clipped = RectClip(tile, unwrapped, 8);
      for (PathD &piece : clipped) {
        while (piece.size() > 3 && std::hypot(piece.front().x - piece.back().x,
                                              piece.front().y - piece.back().y) < 1.0e-9)
        {
          piece.pop_back();
        }
        if (piece.size() < 3 || std::abs(Area(piece)) < 1.0e-12) {
          continue;
        }
        PathD local;
        local.reserve(piece.size());
        for (const PointD &p : piece) {
          double x = p.x - tile_u;
          double y = p.y - tile_v;
          if (x < 0.0 && x > -1.0e-8) {
            x = 0.0;
          }
          else if (x > 1.0 && x < 1.0 + 1.0e-8) {
            x = 1.0;
          }
          if (y < 0.0 && y > -1.0e-8) {
            y = 0.0;
          }
          else if (y > 1.0 && y < 1.0 + 1.0e-8) {
            y = 1.0;
          }
          local.emplace_back(x, y);
        }
        pieces.push_back(std::move(local));
      }
    }
  }
  if (r_clipped != nullptr) {
    *r_clipped = !pieces.empty();
  }
  return pieces.empty() ? PathsD{std::move(original)} : pieces;
}

void BKE_nurb_clip_periodic_sheet_exteriors(Nurb *nu)
{
  if (nu == nullptr || ((nu->flagu | nu->flagv) & CU_NURB_CYCLIC) == 0) {
    return;
  }
  for (NurbTrim &trim : listbase_typed<NurbTrim>(nu->trims).items_mutable()) {
    if (trim.type != CU_TRIM_EXTERIOR || (trim.flag & CU_TRIM_FROM_SHEET) == 0) {
      continue;
    }
    float (*uv)[2] = nullptr;
    const int count = BKE_nurbTrim_tess(&trim, &uv);
    bool clipped = false;
    const Clipper2Lib::PathsD pieces = nurb_trim_periodic_tiles(nu, uv, count, &clipped);
    MEM_SAFE_FREE(uv);
    if (!clipped) {
      continue;
    }
    /* Exterior trims represent a union of regions. Write each tile separately so
     * surface evaluation tessellates it once, rather than intersecting the tiles.
     * This only changes the display cache, never CurveSheet's curves or topology. */
    for (const Clipper2Lib::PathD &piece : pieces) {
      Vector<float3> points;
      for (const Clipper2Lib::PointD &point : piece) {
        points.append(float3(float(point.x), float(point.y), 0.0f));
      }
      Nurb *boundary = bke::nurbs_fit::polyline_curve(points, true);
      BLI_assert(boundary != nullptr);
      boundary->resolu = 1;
      NurbTrim *tile = MEM_callocN<NurbTrim>("PeriodicSheetTrim");
      tile->type = trim.type;
      tile->flag = trim.flag;
      tile->owner_id = trim.owner_id;
      tile->surf_curve_id = trim.surf_curve_id;
      tile->parent_nurb = nu;
      BLI_addtail(&tile->nurb_list, boundary);
      BLI_insertlinkbefore(&nu->trims, &trim, tile);
    }
    BLI_remlink(&nu->trims, &trim);
    BKE_nurbTrim_free(&trim);
  }
}

void BKE_nurb_compute_trimmed_UV_mesh(Nurb *nu)
{
  /* H1 ENTRY */
  int entry_trim_count = BLI_listbase_count(&nu->trims);
  int entry_first_type = 0;
  if (entry_trim_count > 0) {
    NurbTrim *entry_nt = (NurbTrim *)nu->trims.first();
    entry_first_type = entry_nt->type;
  }
  NURBS_DLOG("[H1 ENTRY] UV_MESH: nu=%p trims=%d first_type=%d\n",
             (void *)nu,
             entry_trim_count,
             entry_first_type);

  /* Freeze op for this call to avoid cross-call drift. */
  const int op_at_entry = entry_first_type;

  /* Inline trim: build GridMesh and apply Nurb trims in the same stack so render uses the same gm
   * and op */
  int spans_u = (nu->flagu & CU_NURB_CYCLIC) ? nu->pntsu : (nu->pntsu - nu->orderu + 1);
  int spans_v = (nu->flagv & CU_NURB_CYCLIC) ? nu->pntsv : (nu->pntsv - nu->orderv + 1);
	if (spans_u < 1) spans_u = 1;
	if (spans_v < 1) spans_v = 1;
	int resolu = (nu->resolu > 0) ? nu->resolu : 1;
	int resolv = (nu->resolv > 0) ? nu->resolv : 1;
	/* A hallmark or seat smaller than one cell never splits that cell, so the
	 * display falls back to the uncut grid and the cut is invisible. Raise the
	 * grid for this tessellation until the smallest hole covers a few cells. */
	{
		float min_u = 1.0f;
		float min_v = 1.0f;
		bool hole = false;
		for (NurbTrim *nt = (NurbTrim *)nu->trims.first(); nt; nt = nt->next) {
			if (nt->type != CU_TRIM_INTERIOR) {
				continue;
			}
			float umin = 1.0e30f, umax = -1.0e30f, vmin = 1.0e30f, vmax = -1.0e30f;
			int count = 0;
			for (Nurb *cnu = (Nurb *)nt->nurb_list.first(); cnu; cnu = cnu->next) {
				if (cnu->bp != nullptr) {
					for (int i = 0; i < cnu->pntsu; i++) {
						umin = std::min(umin, cnu->bp[i].vec[0]);
						umax = std::max(umax, cnu->bp[i].vec[0]);
						vmin = std::min(vmin, cnu->bp[i].vec[1]);
						vmax = std::max(vmax, cnu->bp[i].vec[1]);
						count++;
					}
				}
			}
			if (count < 3 || !(umax > umin) || !(vmax > vmin)) {
				continue;
			}
			hole = true;
			min_u = std::min(min_u, umax - umin);
			min_v = std::min(min_v, vmax - vmin);
		}
		auto cover = [](const float span, const int spans, const int resol) {
			if (span >= 0.5f) {
				return resol;
			}
			const int safe_spans = std::max(spans, 1);
			const float cells = span * float(safe_spans) * float(std::max(resol, 1));
			if (cells >= 4.0f) {
				return resol;
			}
			const int need = int(std::ceil(4.0f / std::max(span * float(safe_spans), 1.0e-4f)));
			const int cap = std::max(512 / safe_spans, 1);
			return std::min(std::max(resol, need), cap);
		};
		if (hole) {
			resolu = cover(min_u, spans_u, resolu);
			resolv = cover(min_v, spans_v, resolv);
		}
	}
	int totu = spans_u * resolu;
	int totv = spans_v * resolv;
	/* Plan A: ensure a minimum grid density for trimmed surfaces for visual verification. */
	double ustart = 0.0, uend = 1.0, vstart = 0.0, vend = 1.0;

	/* DEBUG: Print GridMesh setup */
	NURBS_DLOG( "[GRIDMESH DEBUG] Creating GridMesh: totu=%d, totv=%d, domain=[%.3f,%.3f]x[%.3f,%.3f]\n",
	        totu, totv, ustart, uend, vstart, vend);
	NURBS_DLOG( "[GRIDMESH DEBUG] Trim count: %d\n", BLI_listbase_count(&nu->trims));

	// Trim the uniform grid in 2D UV space
	GridMesh *gm = new GridMesh();
	NURBS_DLOG( "[GM LIFECYCLE] Created GridMesh %p for nu=%p\n", (void*)gm, (void*)nu);
	gm->totu = totu;
	gm->totv = totv;
	/* Full [0,1] domain. Insetting a cyclic seam left a gap: trimmed meshes have no
	 * index wrap, so the u=0 and u=1 columns must both exist and meet in 3D. */
	gm->set_ll_ur(ustart,vstart,uend,vend);

	gm->init_grid(totu,totv);

	/* DEBUG: Print grid initialization */
	NURBS_DLOG( "[GRIDMESH DEBUG] Grid initialized\n");

	// Use a local render trim type captured from the last processed NurbTrim.
	// This avoids relying on gm->last_trim_type which may be mutated elsewhere.
	int render_trim_type = 0;
	int uncut_kept = 0;
	int uncut_dropped = 0;
	int arc_samples = 0;
	std::vector<TrimLoop2D> trim_loops;

	// Trim
	int trim_idx = 0;
	for (NurbTrim *nt=(NurbTrim*)nu->trims.first(); nt; nt=nt->next) {
		float (*trim_uv_pts)[2];
		int num_trimpts = BKE_nurbTrim_tess(nt, &trim_uv_pts);

		// H1 minimal diagnostics: confirm we are trimming with this gm/nu and trim type
		NURBS_DLOG( "[H1 DIAG] TRIM phase: gm=%p nu=%p trim_idx=%d nt_type=%d\n",
		        (void*)gm, (void*)nu, trim_idx, nt->type);

		/* DEBUG: Print trim processing */
		NURBS_DLOG( "[GRIDMESH DEBUG] Processing trim %d: type=%d, points=%d\n",
		        trim_idx, nt->type, num_trimpts);
		if (num_trimpts > 0 && trim_uv_pts) {
			NURBS_DLOG( "[GRIDMESH DEBUG]   First point: (%.3f, %.3f)\n",
			        trim_uv_pts[0][0], trim_uv_pts[0][1]);
			NURBS_DLOG( "[GRIDMESH DEBUG]   Last point: (%.3f, %.3f)\n",
			        trim_uv_pts[num_trimpts-1][0], trim_uv_pts[num_trimpts-1][1]);
			/* Print first 10 and last 10 points for debugging */
			int print_count = (num_trimpts < 20) ? num_trimpts : 10;
			for (int dbg_i = 0; dbg_i < print_count; dbg_i++) {
				NURBS_DLOG( "[GRIDMESH DEBUG]     Point[%d]: (%.6f, %.6f)\n",
				        dbg_i, trim_uv_pts[dbg_i][0], trim_uv_pts[dbg_i][1]);
			}
			if (num_trimpts > 20) {
				NURBS_DLOG( "[GRIDMESH DEBUG]     ... (%d points omitted) ...\n", num_trimpts - 20);
				for (int dbg_i = num_trimpts - 10; dbg_i < num_trimpts; dbg_i++) {
					NURBS_DLOG( "[GRIDMESH DEBUG]     Point[%d]: (%.6f, %.6f)\n",
					        dbg_i, trim_uv_pts[dbg_i][0], trim_uv_pts[dbg_i][1]);
				}
			}
		}

		Clipper2Lib::PathsD trim_paths;
		if (nt->type == CU_TRIM_INTERIOR) {
			trim_paths = nurb_trim_periodic_tiles(nu, trim_uv_pts, num_trimpts);
		}
		else if (trim_uv_pts != nullptr && num_trimpts >= 3) {
			Clipper2Lib::PathD path;
			path.reserve(size_t(num_trimpts));
			for (int i = 0; i < num_trimpts; i++) {
				path.emplace_back(trim_uv_pts[i][0], trim_uv_pts[i][1]);
			}
			trim_paths.push_back(std::move(path));
		}
		NURBS_DLOG( "[GRIDMESH DEBUG]   Trim regions: %zu\n", trim_paths.size());

		for (const Clipper2Lib::PathD &path : trim_paths) {
			if (path.size() < 3) {
				continue;
			}
			std::vector<float> trim_points;
			trim_points.reserve(path.size() * 2);
			for (const Clipper2Lib::PointD &p : path) {
				trim_points.push_back(float(p.x));
				trim_points.push_back(float(p.y));
			}
			const int trim_poly = gm->poly_new(trim_points.data(), int(trim_points.size()));
			gm->poly_set_cyclic(trim_poly, true);
			gm->render_trim_type = nt->type;
			g_render_trim_type_hint = nt->type;

			switch (nt->type) {
				case CU_TRIM_EXTERIOR:
					gm->bool_AND(trim_poly);
					break;
				case CU_TRIM_INTERIOR:
					gm->bool_SUB(trim_poly);
					break;
				case CU_TRIM_ISLAND:
					/* TODO: Implement ADD/UNION properly; fallback to SUB to remove interior island */
					gm->bool_SUB(trim_poly);
					break;
				default:
					fprintf(stderr, "WARNING: invalid trim type %i!\n", nt->type);
					gm->bool_SUB(trim_poly);
					break;
			}

			TrimLoop2D loop_copy;
			loop_copy.type = nt->type;
			loop_copy.npts = int(path.size());
			loop_copy.pts = static_cast<float(*)[2]>(MEM_mallocN(
			    sizeof(float[2]) * path.size(), "trim_region_pts"));
			for (int i = 0; i < loop_copy.npts; i++) {
				loop_copy.pts[i][0] = float(path[size_t(i)].x);
				loop_copy.pts[i][1] = float(path[size_t(i)].y);
			}
			trim_loops.push_back(loop_copy);
		}

		// Track the applied trim type for render stage decisions.
		render_trim_type = nt->type;

		MEM_freeN(trim_uv_pts);
		trim_idx++;

		// Capture the type of the last processed trim for rendering decisions
		render_trim_type = nt->type;
	}

	NURBS_DLOG( "[GRIDMESH DEBUG] Processed %d trims\n", trim_idx);

	std::map<int,int> *used_idxs;
	GridMeshCoord *coords = gm->coords;
	int coords_len = (totu+1)*(totv+1)*2;
	used_idxs = new std::map<int,int>();
	int idxs_len = 4 * 3*sizeof(int)*totu*totv;
	int *idxs = (int*)MEM_mallocN(sizeof(int)*idxs_len, "NURBS_tess_2.0");
	int ii=0; // Index index
#define TESS_MAX_POLY_VERTS 2048
	float coords_tmp[TESS_MAX_POLY_VERTS][2];
	int reindex_tmp[TESS_MAX_POLY_VERTS];
	unsigned idx_tmp[TESS_MAX_POLY_VERTS][3];
	std::vector<int> degenerate_polys;
	/* A cut cell keeps the trim samples on its boundary, and an ear cut fans them from one
	 * corner into slivers. The edge flips below make the triangles as round as they can be in
	 * the surface, so the UV of a cell is measured in the lengths the surface gives it. */
	float cell_scale[2] = {1.0f, 1.0f};
	{
		float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
		BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
		float p00[3], p10[3], p01[3], d[3];
		double len_u = 0.0, len_v = 0.0;
		for (int k = 0; k < 5; k++) {
			const float t = (float(k) + 0.5f) / 5.0f;
			BKE_nurb_eval_surface(nu, umin + (umax - umin) * t, vmin + (vmax - vmin) * 0.5f, p00, d, d, d, d, d);
			BKE_nurb_eval_surface(nu, umin + (umax - umin) * (t + 0.01f), vmin + (vmax - vmin) * 0.5f, p10, d, d, d, d, d);
			len_u += len_v3v3(p00, p10) / 0.01;
			BKE_nurb_eval_surface(nu, umin + (umax - umin) * 0.5f, vmin + (vmax - vmin) * t, p00, d, d, d, d, d);
			BKE_nurb_eval_surface(nu, umin + (umax - umin) * 0.5f, vmin + (vmax - vmin) * (t + 0.01f), p01, d, d, d, d, d);
			len_v += len_v3v3(p00, p01) / 0.01;
		}
		if (len_u > 1.0e-12 && len_v > 1.0e-12) {
			cell_scale[0] = float(len_u / std::max(len_u, len_v));
			cell_scale[1] = float(len_v / std::max(len_u, len_v));
		}
	}
	MemArena *cell_arena = BLI_memarena_new(BLI_MEMARENA_STD_BUFSIZE, __func__);
	Heap *cell_heap = BLI_heap_new_ex(BLI_POLYFILL_ALLOC_NGON_RESERVE);
	float cell_metric[TESS_MAX_POLY_VERTS][2];


		/* Uncut cells follow the region after every boolean. trims.first is often AND;
		 * a later SUB has already changed which quads belong in the mesh. render_trim_type
		 * stays on the last trim so clipped cells use that operation's is_interior. */
		NURBS_DLOG(
		        "[H2 REGION] last_trim_type=%d loops=%d (uncut cells use the final region, not trims.first=%d)\n",
		        render_trim_type,
		        int(trim_loops.size()),
		        entry_first_type);


			// Prefer sticky SUB flag from GridMesh if present

			// H1 minimal diagnostics: confirm render uses same gm/nu and final op
			NURBS_DLOG( "[H2 RENDER] UV_MESH: gm=%p nu=%p render=%d sticky=%d gm_render=%d gm_last=%d hint=%d\n",
			        (void*)gm, (void*)nu, render_trim_type, (int)gm->sticky_is_sub, gm->render_trim_type, gm->last_trim_type, g_render_trim_type_hint);






	// Loop through every cell, triangulate its polys, push them onto idxs.
	// The last cyclic cell is the sector that closes the seam; skipping it opens a gap.
	const int cells_u = totu;
	const int cells_v = totv;

	int total_cells = 0;
	int cells_with_polys = 0;
	int total_polys = 0;
	int skipped_polys = 0;


		// Determine render-time operation mode once (single-trim case)
		const bool op_is_sub = (render_trim_type == CU_TRIM_INTERIOR);

	/* DEBUG: Track render stage call */
	static int render_stage_call_id = 0;
	render_stage_call_id++;
	NURBS_DLOG( "[RENDER STAGE DEBUG] Call #%d: nu=%p, render_trim_type=%d\n",
	        render_stage_call_id, (void*)nu, render_trim_type);

	SharedTrimVerts trim_share;
	trim_share.gm = gm;
	{
		const double cell_min = std::min(gm->dx, gm->dy);
		trim_share.on_tol = std::max(1.0e-5, cell_min * 1.0e-4);
		trim_share.match_tol = std::max(1.0e-5, cell_min * 2.0e-4);
		/* On-edge samples this close to a grid corner are that corner. Interior arc
		 * points are not on the edge, so they are not pulled onto it. */
		trim_share.corner_merge = std::max(1.0e-4, std::min(2.0e-3, cell_min * 0.35));
		trim_share.cross_span = std::max(1.0e-4, cell_min * 1.0e-3);
		/* Trim points closer than this to the chord are dropped inside a cell. The
		 * shared fit tolerance of the UV range, not a fraction of the cell: an eighth
		 * of a cell turned a small round hole on a coarse grid into an octagon. */
		trim_share.sag_tol = double(bke::nurbs_fit::tolerance_from_size(1.0f));
	}
	std::vector<TrimKink> trim_kinks;
	collect_trim_kinks(trim_loops, trim_kinks);

	for (int j=0; j<cells_v; j++) {
		for (int i=0; i<cells_u; i++) {
			total_cells++;
			int cell = gm->poly_for_cell(i, j);
			GridMeshVert *v = &gm->v[0];
			bool has_poly = false;
			// Check if this cell has any non-pristine polys
			bool has_non_pristine = false;

			/* DEBUG: Print for cells (3,3), (4,3), (3,4), (4,4) - ONCE per cell */
			if ((i == 3 || i == 4) && (j == 3 || j == 4)) {
				int first_poly = cell;
				if (first_poly) {
					NURBS_DLOG( "[CIRCLE CELL DEBUG] Render call #%d, Cell (%d,%d) first_poly=%d: is_interior=%d, is_pristine=%d\n",
					        render_stage_call_id, i, j, first_poly, (int)v[first_poly].is_interior, (int)v[first_poly].is_pristine);
				}
			}
			// [DIAGNOSTIC] Add cycle detection
			std::set<int> visited_check;
			int check_count = 0;
			for (int p=cell; p; p=v[p].next_poly) {
				check_count++;
				if (visited_check.count(p)) {
					fprintf(stderr, "[FATAL BKE_nurb_compute_trimmed_UV_mesh] Cycle in next_poly at p=%d (cell %d,%d, check loop)\n", p, i, j);
					fprintf(stderr, "[FATAL] p=%d: next_poly=%d, first=%d, next=%d\n", p, v[p].next_poly, v[p].first, v[p].next);
					break;
				}
				visited_check.insert(p);
				if (check_count > 100) {
					fprintf(stderr, "[FATAL BKE_nurb_compute_trimmed_UV_mesh] Poly count exceeds 100 in check loop (cell %d,%d)\n", i, j);
					break;
				}
				if (v[p].next && !v[p].is_pristine) {
					has_non_pristine = true;
					break;
				}
			}

			// [DIAGNOSTIC] Add cycle detection for main loop
			std::set<int> visited_main;
			int main_count = 0;
			for (int poly=cell; poly; poly=v[poly].next_poly) {
				/* condense_cell_ring may realloc gm->coords. Never keep the old pointer. */
				coords = gm->coords;
				main_count++;
				if (visited_main.count(poly)) {
					fprintf(stderr, "[FATAL BKE_nurb_compute_trimmed_UV_mesh] Cycle in next_poly at poly=%d (cell %d,%d, main loop)\n", poly, i, j);
					fprintf(stderr, "[FATAL] poly=%d: next_poly=%d, first=%d, next=%d, is_pristine=%d\n",
					        poly, v[poly].next_poly, v[poly].first, v[poly].next, (int)v[poly].is_pristine);
					// Dump the cycle
					fprintf(stderr, "[FATAL] Visited polys in cycle: ");
					for (int vp : visited_main) NURBS_DLOG( "%d ", vp);
					NURBS_DLOG( "\n");
					break;
				}
				visited_main.insert(poly);
				if (main_count > 100) {
					fprintf(stderr, "[FATAL BKE_nurb_compute_trimmed_UV_mesh] Poly count exceeds 100 in main loop (cell %d,%d)\n", i, j);
					break;
				}
				total_polys++;
				if (!v[poly].next) {
					skipped_polys++;
					continue;
				}
				has_poly = true;
				/* Uncut quads are the original cell, or a boolean that put the four grid
				 * corners back. Keep one only when its center is still inside the region
				 * after every trim. trims.first is often AND; a later SUB has already
				 * removed the hole, and testing is_interior with that first type keeps
				 * the hole-edge quads. */
				const bool uncut_quad = poly_matches_cell_corners(gm, poly, i, j);
				if (uncut_quad) {
					if (v[poly].is_pristine && has_non_pristine) {
						NURBS_DLOG( "[MESH_GEN] Skipping pristine poly=%d (has_non_pristine=true)\n", poly);
						continue;
					}
					float region_pt[2];
					region_pt[0] = float(gm->llx + (double(i) + 0.5) * gm->dx);
					region_pt[1] = float(gm->lly + (double(j) + 0.5) * gm->dy);
					if (!uv_point_in_final_trim_region(region_pt, trim_loops)) {
						uncut_dropped++;
						continue;
					}
					uncut_kept++;
				}
				if (uncut_quad) {
					int ll_gp = gm->gridpt_for_cell(i, j);
					// [DIAGNOSTIC] Log pristine poly coordinates
					int lr_gp = ll_gp + 1, ur_gp = ll_gp + (totu+1) + 1, ul_gp = ll_gp + (totu+1);
					NURBS_DLOG( "[MESH_GEN] Rendering pristine poly=%d (cell %d,%d): ll=(%.3f,%.3f), ur=(%.3f,%.3f)\n",
					        poly, i, j, coords[ll_gp].x, coords[ll_gp].y, coords[ur_gp].x, coords[ur_gp].y);
					if (ii+6>=idxs_len) {
						//NURBS_DLOG("1Growing idxs %i to %i\n",idxs_len,idxs_len*2);
						idxs_len *= 2;
						idxs = (int*)MEM_reallocN_id(idxs, sizeof(int)*idxs_len, "NURBS_tess_2.1");
					}
					int ll=ll_gp, lr=ll_gp+1, ur=ll_gp+(totu+1)+1, ul=ll_gp+(totu+1);
					// Both triangles use counter-clockwise winding order to ensure consistent normals
					// Triangle 1: ll -> lr -> ur
					// Triangle 2: ur -> ul -> ll
					idxs[ii++]=ll; idxs[ii++]=lr; idxs[ii++]=ur;
					idxs[ii++]=ur; idxs[ii++]=ul; idxs[ii++]=ll;
					(*used_idxs)[ll]=0; (*used_idxs)[lr]=0;
					(*used_idxs)[ul]=0; (*used_idxs)[ur]=0;
				} else {
					/* H2 CLEAN: Non-pristine poly handling based on render_trim_type only */

					// SUB operation: keep only non-pristine polys whose verts are OUTSIDE (inverted semantics) or intersections,
					// so that boundary is formed by accurate arc triangles while the interior (hole) remains empty.
					if (op_is_sub) {
						NURBS_DLOG( "[MESH_GEN] Candidate non-pristine poly=%d (SUB, cell %d,%d)\n", poly, i, j);
						int total_np_verts = 0, ok_np_verts = 0;
						{
							int guard = 0;
							int vcur = poly;
							do {
								/* For SUB, v[vcur].is_interior uses inverted semantics (true == outside). */
								if (v[vcur].is_interior || v[vcur].is_intersection) { ok_np_verts++; }
								total_np_verts++;
								vcur = v[vcur].next;
								guard++;
							} while (vcur && vcur != poly && guard < 200);
						}
						/* Majority-based acceptance: avoid rejecting due to a few mis-labeled verts. */
						if (!(ok_np_verts * 2 >= total_np_verts)) {
							NURBS_DLOG( "[G2_FILTER] Skip non-pristine poly=%d (cell %d,%d): majority not outside in SUB (%d/%d)\n", poly, i, j, ok_np_verts, total_np_verts);
							continue;
						}
						NURBS_DLOG( "[MESH_GEN] Rendering non-pristine poly=%d (SUB, cell %d,%d, ok=%d/%d)\n", poly, i, j, ok_np_verts, total_np_verts);
					}
					else {
					/* Last boolean was not SUB. Keep a clipped poly that is inside the
					 * AND region or straddles its boundary. Do not also apply this test
					 * after SUB: that kept hole-edge fragments labeled by the first AND. */
					NURBS_DLOG( "[MESH_GEN] Rendering non-pristine poly=%d (cell %d,%d, first=%d)\n", poly, i, j, v[poly].first);
					int total_np_verts_and = 0, interior_verts_and = 0, exterior_verts_and = 0;
					{
						int guard = 0;
						int vcur = poly;
						do {
							if (v[vcur].is_interior) {
								interior_verts_and++;
							} else {
								exterior_verts_and++;
							}
							total_np_verts_and++;
							vcur = v[vcur].next;
							guard++;
						} while (vcur && vcur != poly && guard < 200);
					}
					/* For AND: accept if it's a boundary poly (has both interior and exterior verts) OR fully interior. */
					bool is_boundary_poly = (interior_verts_and > 0 && exterior_verts_and > 0);
					bool is_interior_poly = (interior_verts_and == total_np_verts_and);
					if (!is_boundary_poly && !is_interior_poly) {
						NURBS_DLOG( "[G2_FILTER] Skip non-pristine poly=%d (cell %d,%d): not boundary and not interior in AND (int=%d, ext=%d, total=%d)\n", poly, i, j, interior_verts_and, exterior_verts_and, total_np_verts_and);
						continue;
					}
					NURBS_DLOG( "[MESH_GEN] Rendering non-pristine poly=%d (AND, cell %d,%d, int=%d, ext=%d, total=%d, %s)\n", poly, i, j, interior_verts_and, exterior_verts_and, total_np_verts_and, is_boundary_poly ? "boundary" : "interior");
					}

					int num_verts=0; int vert=poly;
					// [ROOT FIX] Add cycle detection in vertex traversal
					std::set<int> visited_verts;
					bool has_cycle = false;
					do {
						// Check for cycle
						if (visited_verts.count(vert)) {
							fprintf(stderr, "[ROOT FIX FATAL] Cycle in vertex chain at vert=%d (poly=%d, cell %d,%d)\n", vert, poly, i, j);
							NURBS_DLOG( "[ROOT FIX] vert=%d: prev=%d, next=%d, first=%d, is_pristine=%d\n",
							        vert, v[vert].prev, v[vert].next, v[vert].first, (int)v[vert].is_pristine);
							NURBS_DLOG( "[ROOT FIX] Visited verts: ");
							for (int vv : visited_verts) NURBS_DLOG( "%d ", vv);
							NURBS_DLOG( "\n");
							has_cycle = true;
							break;
						}
						visited_verts.insert(vert);

						int idx = v[vert].coord_idx;
						GridMeshCoord& crd = coords[idx];
						coords_tmp[num_verts][0] = crd.x;
						coords_tmp[num_verts][1] = crd.y;
						reindex_tmp[num_verts] = idx;
						num_verts++;
						vert=v[vert].next;
						if (num_verts>=TESS_MAX_POLY_VERTS) {
							printf("WARNING: maximum tessellation polygon verts (%i) exceeded. %i<-%i->%i\n",TESS_MAX_POLY_VERTS,v[vert].prev,vert,v[vert].next);
							break;
						}
					} while (vert!=poly && vert!=0);

					// Skip this polygon if it has a cycle
					if (has_cycle) {
						NURBS_DLOG( "[ROOT FIX] Skipping polygon %d due to cycle\n", poly);
						continue;
					}

					// [DIAGNOSTIC] Log vertex count before post-processing
					NURBS_DLOG( "[MESH_GEN] poly=%d has %d vertices before post-processing\n", poly, num_verts);
						/* Post-process polygon: drop consecutive duplicate vertices by coord index
						 * and remove closing duplicate to avoid degenerate triangles at seams. */
						{
							int write_i = 0;
							int last_idx_pp = -1;
							for (int read_i = 0; read_i < num_verts; read_i++) {
								int idx_pp = reindex_tmp[read_i];
								if (idx_pp == last_idx_pp) {
									continue;
								}
								reindex_tmp[write_i] = idx_pp;
								coords_tmp[write_i][0] = coords_tmp[read_i][0];
								coords_tmp[write_i][1] = coords_tmp[read_i][1];
								last_idx_pp = idx_pp;
								write_i++;
							}
							if (write_i >= 2 && reindex_tmp[0] == reindex_tmp[write_i - 1]) {
								write_i -= 1;
							}
							num_verts = write_i;
							/* Corners, one intersection per grid-edge crossing, and arc
							 * samples only where the chord height exceeds the cell tolerance. */
							if (num_verts >= 3) {
								std::vector<CellRingSample> ring;
								ring.reserve(size_t(num_verts));
								for (int k = 0; k < num_verts; k++) {
									ring.push_back(CellRingSample{coords_tmp[k][0], coords_tmp[k][1], reindex_tmp[k]});
								}
								int condensed = 0;
								int added = 0;
								if (!condense_cell_ring(ring.data(),
								                        int(ring.size()),
								                        &trim_share,
								                        trim_kinks,
								                        coords_tmp,
								                        reindex_tmp,
								                        TESS_MAX_POLY_VERTS,
								                        &condensed,
								                        &added))
								{
									continue;
								}
								num_verts = condensed;
								arc_samples += added;
							}
							coords = gm->coords;
							if (num_verts < 3) {
								continue; /* nothing to triangulate */
							}
						}

					// [DIAGNOSTIC] Log vertex coordinates range
					if (num_verts > 0) {
						double min_x = coords_tmp[0][0], max_x = coords_tmp[0][0];
						double min_y = coords_tmp[0][1], max_y = coords_tmp[0][1];
						for (int vi = 1; vi < num_verts; vi++) {
							if (coords_tmp[vi][0] < min_x) min_x = coords_tmp[vi][0];
							if (coords_tmp[vi][0] > max_x) max_x = coords_tmp[vi][0];
							if (coords_tmp[vi][1] < min_y) min_y = coords_tmp[vi][1];
							if (coords_tmp[vi][1] > max_y) max_y = coords_tmp[vi][1];
						}
						NURBS_DLOG( "[MESH_GEN] poly=%d after post-processing: %d verts, x=[%.3f,%.3f], y=[%.3f,%.3f]\n",
						        poly, num_verts, min_x, max_x, min_y, max_y);
					}

					BLI_polyfill_calc(coords_tmp,
									  num_verts,
									  0, // tell polyfill to do concave check
									  idx_tmp);
					if (num_verts > 3) {
						for (int k = 0; k < num_verts; k++) {
							cell_metric[k][0] = coords_tmp[k][0] * cell_scale[0];
							cell_metric[k][1] = coords_tmp[k][1] * cell_scale[1];
						}
						BLI_polyfill_beautify(cell_metric, unsigned(num_verts), idx_tmp, cell_arena, cell_heap);
						BLI_memarena_clear(cell_arena);
					}
					if (ii+(num_verts-2)*3>=idxs_len) {
						int new_idxlen = idxs_len*2 + (num_verts-2)*3;
						//NURBS_DLOG("2Growing idxs %i to %i\n",idxs_len,new_idxlen);
						idxs = (int*)MEM_reallocN_id(idxs, sizeof(int)*new_idxlen, "NURBS_tess_2.2");
						idxs_len = new_idxlen;
					}
					for (int z=0; z<num_verts-2; z++) {
						int i1=reindex_tmp[idx_tmp[z][0]];
						int i2=reindex_tmp[idx_tmp[z][1]];
						int i3=reindex_tmp[idx_tmp[z][2]];
						/* Match pristine quads: counter-clockwise in UV (positive cross).
						 * Polyfill emits clockwise, but a reversed trim ring or a bad ear
						 * comes out the other way. An unconditional swap flips those. */
						const double winding =
						    (coords[i2].x - coords[i1].x) * (coords[i3].y - coords[i1].y) -
						    (coords[i3].x - coords[i1].x) * (coords[i2].y - coords[i1].y);
						if (winding < 0.0) {
							const int swap = i2;
							i2 = i3;
							i3 = swap;
						}
						idxs[ii++]=i1; idxs[ii++]=i2; idxs[ii++]=i3;
						(*used_idxs)[i1]=0;
						(*used_idxs)[i2]=0;
						(*used_idxs)[i3]=0;
					}
				}
				if (has_poly) {
					cells_with_polys++;
				}
			}
		}
	}

	NURBS_DLOG( "[MESH_GEN DEBUG] Total cells: %d, cells with polys: %d, total polys: %d, skipped polys: %d\n",
	        total_cells, cells_with_polys, total_polys, skipped_polys);

	/* Remap Coords */
	int num_used_idxs = int(used_idxs->size());
	coords = (GridMeshCoord*)MEM_mallocN(sizeof(GridMeshCoord)*num_used_idxs, "NURBS_tess_2.3");
	coords_len = num_used_idxs;
	int newidx=0;
	std::map<int,int>::iterator it=used_idxs->begin(),end=used_idxs->end();
	for (; it!=end; it++) {
		int old_idx = it->first;
		coords[newidx] = gm->coords[old_idx];
		it->second = newidx++;
	}
	// ii, the index index, points to the end of idxs, the index array
	for (int i=0; i<ii; i++) {
		idxs[i] = (*used_idxs)[idxs[i]];
	}
	/* End remap coords */

	/* Same grid edge and parameter already share one coordinate. A distance weld
	 * here would also glue a cell corner to a nearby arc sample. */

	// Validate mesh before storing
	int valid_tri_count = 0;
	int degenerate_count = 0;
	int out_of_bounds_count = 0;

	// Check for degenerate triangles (triangles with duplicate vertices or out-of-bounds indices)
	for (int i = 0; i < ii; i += 3) {
		int v0 = idxs[i];
		int v1 = idxs[i+1];
		int v2 = idxs[i+2];

		// Check if indices are within bounds
		if (v0 < 0 || v0 >= coords_len ||
		    v1 < 0 || v1 >= coords_len ||
		    v2 < 0 || v2 >= coords_len) {
			out_of_bounds_count++;
			continue;
		}

		// Check if all three vertices are different
		if (v0 != v1 && v1 != v2 && v2 != v0) {
			// Check if vertices are not at the same position (within tolerance)
			GridMeshCoord &c0 = coords[v0];
			GridMeshCoord &c1 = coords[v1];
			GridMeshCoord &c2 = coords[v2];

			float dx01 = c1.x - c0.x;
			float dy01 = c1.y - c0.y;
			float dx12 = c2.x - c1.x;
			float dy12 = c2.y - c1.y;
			float dx20 = c0.x - c2.x;
			float dy20 = c0.y - c2.y;

			float dist01_sq = dx01*dx01 + dy01*dy01;
			float dist12_sq = dx12*dx12 + dy12*dy12;
			float dist20_sq = dx20*dx20 + dy20*dy20;

			const float min_dist_sq = 1e-10f; // Minimum distance squared
			/* Collinear samples on one trim isocurve have no UV area. Evaluated
			 * on a curved surface they become a fin, and the face normal is not
			 * dU×dV. Measured on RhinoObject_0.006: two such triangles have UV
			 * area 1e-9 and sit 96°/117° from their neighbors; the next real
			 * trim triangle is 4e-5. */
			const float uv_cross = dx01 * (c2.y - c0.y) - (c2.x - c0.x) * dy01;

			if (dist01_sq > min_dist_sq && dist12_sq > min_dist_sq && dist20_sq > min_dist_sq &&
			    fabsf(uv_cross) > 1.0e-7f) {
				// Valid triangle - copy to output
				if (valid_tri_count != i/3) {
					idxs[valid_tri_count*3 + 0] = v0;
					idxs[valid_tri_count*3 + 1] = v1;
					idxs[valid_tri_count*3 + 2] = v2;
				}
				valid_tri_count++;
			} else {
				degenerate_count++;
			}
		} else {
			degenerate_count++;
		}
	}

	if (degenerate_count > 0 || out_of_bounds_count > 0) {
		NURBS_DLOG( "[MESH VALIDATION] Removed %d degenerate + %d out-of-bounds triangles (kept %d valid)\n",
				degenerate_count, out_of_bounds_count, valid_tri_count);
	}

	/* Drop vertices that survived only on a triangle the validator removed. */
	if (valid_tri_count > 0 && coords_len > 0) {
		std::vector<int> vert_used(size_t(coords_len), 0);
		for (int t = 0; t < valid_tri_count; t++) {
			vert_used[size_t(idxs[t * 3 + 0])] = 1;
			vert_used[size_t(idxs[t * 3 + 1])] = 1;
			vert_used[size_t(idxs[t * 3 + 2])] = 1;
		}
		int packed_n = 0;
		std::vector<int> pack_map(size_t(coords_len), -1);
		for (int vi = 0; vi < coords_len; vi++) {
			if (vert_used[size_t(vi)]) {
				pack_map[size_t(vi)] = packed_n++;
			}
		}
		if (packed_n < coords_len) {
			GridMeshCoord *packed = (GridMeshCoord *)MEM_mallocN(sizeof(GridMeshCoord) * size_t(packed_n),
			                                                     "NURBS_tess_2.4");
			for (int vi = 0; vi < coords_len; vi++) {
				if (pack_map[size_t(vi)] >= 0) {
					packed[pack_map[size_t(vi)]] = coords[vi];
				}
			}
			MEM_freeN(coords);
			coords = packed;
			coords_len = packed_n;
			for (int t = 0; t < valid_tri_count * 3; t++) {
				idxs[t] = pack_map[size_t(idxs[t])];
			}
		}
	}

	int shared_edge = 0;
	for (const auto &edge_hit : trim_share.edge_hits) {
		shared_edge += int(edge_hit.second.size());
	}

	nu->UV_verts_count = coords_len;
	nu->UV_tri_count = valid_tri_count;
	if (nu->UV_verts) MEM_freeN(nu->UV_verts);
	nu->UV_verts = (float*)coords;
	if (nu->UV_idxs) MEM_freeN(nu->UV_idxs);
	nu->UV_idxs = idxs;

	NURBS_DLOG( "[MESH_GEN REGION] uncut_kept=%d uncut_dropped=%d arc_samples=%d shared_edge=%d\n",
	        uncut_kept, uncut_dropped, arc_samples, shared_edge);
	trim_loops_free(trim_loops);
	BLI_memarena_free(cell_arena);
	BLI_heap_free(cell_heap, nullptr);

	NURBS_DLOG( "[GM LIFECYCLE] About to delete GridMesh %p for nu=%p\n", (void*)gm, (void*)nu);
	delete gm;
	NURBS_DLOG( "[GM LIFECYCLE] Deleted GridMesh %p\n", (void*)gm);
}

void BKE_nurbs_cached_UV_mesh_clear(Nurb* nu, bool free_mem) {
	nu->UV_verts_count = nu->UV_tri_count = 0;
	if (free_mem) {
		if (nu->UV_verts) MEM_freeN(nu->UV_verts);
		if (nu->UV_idxs) MEM_freeN(nu->UV_idxs);
	}
	/* Always set pointers to nullptr to prevent double-free */
	nu->UV_verts = nullptr;
	nu->UV_idxs = nullptr;
}

void BKE_nurb_make_displist(Nurb *nu, DispList *dl) {
	/* Use standard NURBS surface evaluation to generate quad grid, not triangulated mesh */

	/* Calculate grid dimensions to match displist.cc settings */
	int resolu = (nu->resolu > 0) ? nu->resolu : 1;
	int resolv = (nu->resolv > 0) ? nu->resolv : 1;

	/* Grid size must match displist.cc rules (respect cyclic/endpoint). */
	const bool flag_u_cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
	const bool flag_v_cyclic = (nu->flagv & CU_NURB_CYCLIC) != 0;
	int spans_u = flag_u_cyclic ? nu->pntsu : std::max(nu->pntsu - nu->orderu + 1, 1);
	int spans_v = flag_v_cyclic ? nu->pntsv : std::max(nu->pntsv - nu->orderv + 1, 1);
	/* An open direction samples both ends of its domain, endpoint knots or not. */
	int grid_u = spans_u * resolu + (flag_u_cyclic ? 0 : 1);
	int grid_v = spans_v * resolv + (flag_v_cyclic ? 0 : 1);
	int total_verts = grid_u * grid_v;

		/* Debug consistency: dl->parts/dl->nr must match computed grid_v/grid_u; flags must map. */
		BLI_assert(dl->type == DL_SURF);
		const bool dl_cyc_u = (dl->flag & DL_CYCL_U) != 0;
		const bool dl_cyc_v = (dl->flag & DL_CYCL_V) != 0;
		BLI_assert(dl_cyc_u == flag_u_cyclic);
		BLI_assert(dl_cyc_v == flag_v_cyclic);
		BLI_assert(dl->parts == grid_v);
		BLI_assert(dl->nr == grid_u);


	/* Allocate vertex and normal arrays */
	float (*coords)[3] = (float(*)[3])MEM_mallocN(sizeof(*coords) * total_verts, "NURBS_surf_verts");
	float (*nors)[3] = (float(*)[3])MEM_mallocN(sizeof(*nors) * total_verts, "NURBS_surf_nors");
	float (*uv_coords)[2] = (float(*)[2])MEM_mallocN(sizeof(*uv_coords) * total_verts, "NURBS_surf_uvs");

	/* Get parameter domain using standard calculation */
	float umin, umax, vmin, vmax;
	BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);


		/* Pre-compute robust pole epsilons from knot spans (The NURBS Book: avoid evaluating exactly at
		 * end knots with multiplicity p+1; use interior limits). This particularly matters for sphere-like
		 * surfaces with singularities at U endpoints. Choose epsilon ~ half of the last interior span / resol.
		 */
		auto min_positive_span = [](const float *knots, int knot_count) -> float {
			float min_span = FLT_MAX;
			for (int i = 1; i < knot_count; i++) {
				float d = knots[i] - knots[i - 1];
				if (d > 1e-12f && d < min_span) {
					min_span = d;
				}
			}
			return (min_span == FLT_MAX) ? 0.0f : min_span;
		};
		const int knot_count_u = KNOTSU(nu);
		const int knot_count_v = KNOTSV(nu);
		const float min_span_u = min_positive_span(nu->knotsu, knot_count_u);
		const float min_span_v = min_positive_span(nu->knotsv, knot_count_v);
		const float eps_u_from_knots = (min_span_u > 0.0f) ? (min_span_u / (float)std::max(resolu, 1) * 0.5f) : (0.001f * (umax - umin));
		const float eps_v_from_knots = (min_span_v > 0.0f) ? (min_span_v / (float)std::max(resolv, 1) * 0.5f) : (0.001f * (vmax - vmin));

	/* Generate grid vertices by evaluating NURBS surface */
	BSplineCacheU cacheU;
	cacheU.u = -1.0f; /* Initialize to invalid value, not infinity */

	// Detect cyclic flags for parameter calculation
	bool u_cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
	bool v_cyclic = (nu->flagv & CU_NURB_CYCLIC) != 0;
	bool is_sphere_like = !u_cyclic && v_cyclic;  // U open (meridian), V cyclic (latitude)

	for (int v_idx = 0; v_idx < grid_v; v_idx++) {
		float v;

		/* Calculate V parameter according to The NURBS Book standard */
		if (grid_v == 1) {
			v = (vmin + vmax) * 0.5f; // Use midpoint for single point
		} else if (v_cyclic) {
			/* Cyclic: The NURBS Book compliant periodic parameter sampling
			 * For cyclic NURBS, we sample in [vmin, vmax) to avoid seam duplication
			 * Use grid_v samples distributed evenly across the period */
			const float period = vmax - vmin;
			const float t_v = (float(v_idx) + 0.5f) / float(grid_v);
			v = vmin + t_v * period;
			/* Ensure parameter stays strictly within [vmin, vmax) for cyclic evaluation */
			if (v >= vmax) {
				v = vmin + fmod(v - vmin, period);
			}
			/* Additional safety: ensure we never hit the exact boundary */
			if (v >= vmax) {
				v = vmax - (period * 1e-8f);
			}
		} else if (nu->flagv & CU_NURB_ENDPOINT) {
			/* Endpoint: include both boundaries [0,1] */
			const float t_v = float(v_idx) / float(grid_v - 1);
			v = vmin + (vmax - vmin) * t_v;

			/* Handle singularities for sphere-like surfaces (poles) */
			if (is_sphere_like && grid_v > 2) {
				const float epsilon = eps_v_from_knots;
				if (v_idx == 0) {
					v = vmin + epsilon; // Slightly offset from south pole
				} else if (v_idx == grid_v - 1) {
					v = vmax - epsilon; // Slightly offset from north pole
				}
			}

		} else {
			/* Non-endpoint: [vmin, vmax] is still the whole surface. Centered bins
			 * stopped half a cell short of each side, away from the boundary edges. */
			const float t_v = float(v_idx) / float(grid_v - 1);
			v = vmin + (vmax - vmin) * t_v;
		}


		for (int u_idx = 0; u_idx < grid_u; u_idx++) {

			float u;

			/* Calculate U parameter according to The NURBS Book standard */
			if (grid_u == 1) {
				u = (umin + umax) * 0.5f; // Use midpoint for single point
			} else if (u_cyclic) {
				/* Cyclic: The NURBS Book compliant periodic parameter sampling
				 * For cyclic NURBS, we sample in [umin, umax) to avoid seam duplication
				 * Use grid_u samples distributed evenly across the period */
				const float period = umax - umin;
				const float t_u = (float(u_idx) + 0.5f) / float(grid_u);
				u = umin + t_u * period;
				/* Ensure parameter stays strictly within [umin, umax) for cyclic evaluation */
				if (u >= umax) {
					u = umin + fmod(u - umin, period);
				}
				/* Additional safety: ensure we never hit the exact boundary */
				if (u >= umax) {
					u = umax - (period * 1e-8f);
				}
			} else if (nu->flagu & CU_NURB_ENDPOINT) {
				/* Endpoint: include both boundaries [0,1] */
				const float t_u = float(u_idx) / float(grid_u - 1);
				u = umin + (umax - umin) * t_u;

				/* CRITICAL FIX: For sphere-like surfaces (U endpoint, V cyclic),
				 * poles are at U endpoints. Do NOT offset U parameters - we want
				 * all V samples at u=umin to evaluate to the same point (south pole),
				 * and all V samples at u=umax to evaluate to the same point (north pole).
				 * This creates degenerate quads where 2 vertices coincide at the pole.
				 *
				 * The epsilon offset was PREVENTING pole closure! Remove it to match official Blender.
				 * Official Blender samples exactly at umin and umax for endpoint surfaces.
				 */
			} else {
				/* Non-endpoint: both ends too, as for the V direction. */
				const float t_u = float(u_idx) / float(grid_u - 1);
				u = umin + (umax - umin) * t_u;
			}

			int vert_idx = v_idx * grid_u + u_idx;
			/* Preserve the actual sample parameters, including the half-cell periodic offset. */
			uv_coords[vert_idx][0] = (u - umin) / (umax - umin);
			uv_coords[vert_idx][1] = (v - vmin) / (vmax - vmin);

				/* Layout to match displist: rows (V) contiguous, row length = grid_u. */

			BPoint out[3]; // { surf_pt, u_deriv, v_deriv }

			BKE_nurbs_surf_eval(u, v,
								nu->pntsu, nu->orderu, nu->knotsu,
								nu->pntsv, nu->orderv, nu->knotsv,
								nu->bp, 1, out, &cacheU, u_cyclic, v_cyclic);

			// Check for valid output
			if (isfinite(out[0].vec[0]) && isfinite(out[0].vec[1]) && isfinite(out[0].vec[2])) {
				copy_v3_v3(coords[vert_idx], out[0].vec);
			}
			else {
				/* If eval failed, try tiny parameter adjustments before neighbor fallback. */
				const float du = (umax - umin) * 1e-6f;
				const float dv = (vmax - vmin) * 1e-6f;
				float u_try = u;
				float v_try = v;
				if (u_cyclic) { u_try = u + du; }
				else { u_try = std::min(std::max(u, umin + du), umax - du); }
				BKE_nurbs_surf_eval(u_try, v,
									nu->pntsu, nu->orderu, nu->knotsu,
									nu->pntsv, nu->orderv, nu->knotsv,
									nu->bp, 1, out, &cacheU);
				if (isfinite(out[0].vec[0]) && isfinite(out[0].vec[1]) && isfinite(out[0].vec[2])) {
					copy_v3_v3(coords[vert_idx], out[0].vec);
					uv_coords[vert_idx][0] = (u_try - umin) / (umax - umin);
				}
				else {
					if (v_cyclic) { v_try = v + dv; }
					else { v_try = std::min(std::max(v, vmin + dv), vmax - dv); }
					BKE_nurbs_surf_eval(u_try, v_try,
										nu->pntsu, nu->orderu, nu->knotsu,
										nu->pntsv, nu->orderv, nu->knotsv,
										nu->bp, 1, out, &cacheU);
					if (isfinite(out[0].vec[0]) && isfinite(out[0].vec[1]) && isfinite(out[0].vec[2])) {
						copy_v3_v3(coords[vert_idx], out[0].vec);
						uv_coords[vert_idx][0] = (u_try - umin) / (umax - umin);
						uv_coords[vert_idx][1] = (v_try - vmin) / (vmax - vmin);
					}
					else {
						/* If all eval attempts failed, prefer copying neighbor over keeping origin. */
						if (u_idx > 0) {
							const int nidx = v_idx * grid_u + (u_idx - 1);
							copy_v3_v3(coords[vert_idx], coords[nidx]);
							copy_v2_v2(uv_coords[vert_idx], uv_coords[nidx]);
						}
						else if (v_idx > 0) {
							const int nidx = (v_idx - 1) * grid_u + u_idx;
							copy_v3_v3(coords[vert_idx], coords[nidx]);
							copy_v2_v2(uv_coords[vert_idx], uv_coords[nidx]);
						}
						else {
							zero_v3(coords[vert_idx]);
						}
					}
				}
			}

			// Calculate normal from derivatives
			if (isfinite(out[1].vec[0]) && isfinite(out[1].vec[1]) && isfinite(out[1].vec[2]) &&
				isfinite(out[2].vec[0]) && isfinite(out[2].vec[1]) && isfinite(out[2].vec[2])) {
				/* At a pole one derivative is round-off, so dU x dV points anywhere.
				 * Leave the zero vector so mesh conversion falls back to the averaged
				 * normal for that corner. */
				const float len_u = len_v3(out[1].vec);
				const float len_v = len_v3(out[2].vec);
				if (std::min(len_u, len_v) > 1.0e-4f * std::max(len_u, len_v)) {
					cross_v3_v3v3(nors[vert_idx], out[1].vec, out[2].vec);
					normalize_v3(nors[vert_idx]);
				}
				else {
					zero_v3(nors[vert_idx]);
				}
			} else {
				zero_v3(nors[vert_idx]);
			}
		}
	}

	/* Set up DispList as DL_SURF (quad grid) */
	/* Note: dl->col, dl->charidx, dl->rt, dl->type, dl->parts, dl->nr, and dl->flag
	 * are already set by the caller in displist.cc. We set the sample data and parameters. */
	dl->verts = (float*)coords;
	dl->nors = (float*)nors;
	dl->uv_coords = (float*)uv_coords;
	dl->index = nullptr; // Will be generated by displist_surf_indices

	if (nu->flag & CU_SMOOTH) dl->rt |= CU_SMOOTH;
}

/* Helper for BKE_surf_to_mesh */
struct NurbsMeshInfo {
	/* Output from Pass 1 */
	int num_vert, num_edge, num_loop, num_poly;
	GridMesh *gm;
	std::map<int,int> remap_vert;
	std::map<std::pair<int,int>,int> remap_edge;

	/* Input to Pass 2 */
	float *verts;      /* vertex positions as float[3] array */
	float *normals;    /* vertex normals as float[3] array */
	MEdge *edges;
	MLoop *loops;
	MLoopUV *uvs;
	MPoly *polys;
};

/* **************** NURBS evaluation *************** */

/* Evaluate a NURBS surface at parameter values (u,v), in knot units.
 * Returns the point on the surface and optionally the first and second derivatives.
 * Degree is `order - 1`. Cyclic directions wrap their first `order - 1` control
 * points, as #BKE_nurbs_surf_eval does. Rational derivatives follow The NURBS Book
 * eq. 4.20.
 */
void BKE_nurb_eval_surface(const Nurb *nu, float u, float v,
                          float point[3], float du[3], float dv[3],
                          float duu[3], float duv[3], float dvv[3])
{
  float *outs[6] = {point, du, dv, duu, duv, dvv};
  for (float *o : outs) {
    if (o) {
      zero_v3(o);
    }
  }
  if (nu == nullptr || nu->bp == nullptr || nu->knotsu == nullptr || nu->knotsv == nullptr ||
      nu->orderu < 2 || nu->orderv < 2 || nu->orderu > NURBS_MAX_ORDER ||
      nu->orderv > NURBS_MAX_ORDER || nu->pntsu < nu->orderu || nu->pntsv < nu->orderv)
  {
    return;
  }
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  const int pu = nu->orderu - 1;
  const int pv = nu->orderv - 1;
  const int npu = nu->pntsu + (cyc_u ? pu : 0);
  const int npv = nu->pntsv + (cyc_v ? pv : 0);
  const int nku = npu + nu->orderu;
  const int nkv = npv + nu->orderv;
  u = std::clamp(u, nu->knotsu[pu], nu->knotsu[nku - pu - 1]);
  v = std::clamp(v, nu->knotsv[pv], nu->knotsv[nkv - pv - 1]);
  const int su = BKE_bspline_nz_basis_range(u, nu->knotsu, npu, nu->orderu);
  const int sv = BKE_bspline_nz_basis_range(v, nu->knotsv, npv, nu->orderv);
  float Nu[NURBS_MAX_ORDER][NURBS_MAX_ORDER] = {};
  float Nv[NURBS_MAX_ORDER][NURBS_MAX_ORDER] = {};
  BKE_bspline_basis_eval(u, su, nu->knotsu, nku, nu->orderu, 2, Nu);
  BKE_bspline_basis_eval(v, sv, nu->knotsv, nkv, nu->orderv, 2, Nv);

  /* Homogeneous sums: A = sum(N w P), W = sum(N w), for value, u, v, uu, uv, vv. */
  double A[6][3] = {};
  double W[6] = {};
  for (int l = 0; l <= pv; l++) {
    const int row = (sv - pv + l) % nu->pntsv;
    for (int k = 0; k <= pu; k++) {
      const int col = (su - pu + k) % nu->pntsu;
      const BPoint &bp = nu->bp[row * nu->pntsu + col];
      const double w = bp.vec[3];
      const double b[6] = {double(Nu[0][k]) * Nv[0][l],
                           double(Nu[1][k]) * Nv[0][l],
                           double(Nu[0][k]) * Nv[1][l],
                           double(Nu[2][k]) * Nv[0][l],
                           double(Nu[1][k]) * Nv[1][l],
                           double(Nu[0][k]) * Nv[2][l]};
      for (int d = 0; d < 6; d++) {
        const double bw = b[d] * w;
        W[d] += bw;
        for (int c = 0; c < 3; c++) {
          A[d][c] += bw * bp.vec[c];
        }
      }
    }
  }
  if (W[0] == 0.0) {
    return;
  }
  double S[6][3];
  for (int c = 0; c < 3; c++) {
    S[0][c] = A[0][c] / W[0];
    S[1][c] = (A[1][c] - W[1] * S[0][c]) / W[0];
    S[2][c] = (A[2][c] - W[2] * S[0][c]) / W[0];
    S[3][c] = (A[3][c] - 2.0 * W[1] * S[1][c] - W[3] * S[0][c]) / W[0];
    S[4][c] = (A[4][c] - W[1] * S[2][c] - W[2] * S[1][c] - W[4] * S[0][c]) / W[0];
    S[5][c] = (A[5][c] - 2.0 * W[2] * S[2][c] - W[5] * S[0][c]) / W[0];
  }
  for (int d = 0; d < 6; d++) {
    if (outs[d]) {
      for (int c = 0; c < 3; c++) {
        outs[d][c] = float(S[d][c]);
      }
    }
  }
}

/* Find the knot span index for parameter u in the knot vector.
 * Based on Algorithm A2.1 from "The NURBS Book" by Piegl & Tiller.
 */
int BKE_nurb_find_span(int n, int p, float u, const float *U)
{
    if (u >= U[n]) {
        return n - 1;
    }
    if (u <= U[p]) {
        return p;
    }

    int low = p;
    int high = n;
    int mid = (low + high) / 2;

    while (u < U[mid] || u >= U[mid + 1]) {
        if (u < U[mid]) {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) / 2;
    }

    return mid;
}

/* Compute the non-vanishing basis functions and their derivatives.
 * Based on Algorithm A2.3 from "The NURBS Book" by Piegl & Tiller.
 */
void BKE_nurb_basis_funcs_derivs(int i, float u, int p, int n, const float *U,
                                float *N, float *dN, float *d2N)
{
    /* Callers pass the spline order. Index p is one past the array when order >= 10. */
    if (p < 1 || p >= NURBS_MAX_ORDER || U == nullptr || N == nullptr) {
      return;
    }
    float ndu[NURBS_MAX_ORDER][NURBS_MAX_ORDER];
    float a[2][NURBS_MAX_ORDER];
    float left[NURBS_MAX_ORDER], right[NURBS_MAX_ORDER];

    ndu[0][0] = 1.0f;

    for (int j = 1; j <= p; j++) {
        left[j] = u - U[i + 1 - j];
        right[j] = U[i + j] - u;
        float saved = 0.0f;

        for (int r = 0; r < j; r++) {
            ndu[j][r] = right[r + 1] + left[j - r];
            float temp = ndu[r][j - 1] / ndu[j][r];
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }

        ndu[j][j] = saved;
    }

    // Load the basis functions
    for (int j = 0; j <= p; j++) {
        N[j] = ndu[j][p];
    }

    // Compute the derivatives
    for (int r = 0; r <= p; r++) {
        int s1 = 0, s2 = 1;
        a[0][0] = 1.0f;

        // Compute the kth derivative
        for (int k = 1; k <= n; k++) {
            float d = 0.0f;
            int rk = r - k;
            int pk = p - k;

            if (r >= k) {
                a[s2][0] = a[s1][0] / ndu[pk + 1][rk];
                d = a[s2][0] * ndu[rk][pk];
            }

            int j1 = (rk >= -1) ? 1 : -rk;
            int j2 = (r - 1 <= pk) ? k - 1 : p - r;

            for (int j = j1; j <= j2; j++) {
                a[s2][j] = (a[s1][j] - a[s1][j - 1]) / ndu[pk + 1][rk + j];
                d += a[s2][j] * ndu[rk + j][pk];
            }

            if (r <= pk) {
                a[s2][k] = -a[s1][k - 1] / ndu[pk + 1][r];
                d += a[s2][k] * ndu[r][pk];
            }

            if (k == 1) {
                dN[r] = d;
            } else if (k == 2) {
                d2N[r] = d;
            }

            // Switch rows
            int temp = s1;
            s1 = s2;
            s2 = temp;
        }
    }

    // Multiply through by the correct factors
    int r = p;
    for (int k = 1; k <= n; k++) {
        for (int j = 0; j <= p; j++) {
            if (k == 1) {
                dN[j] *= r;
            } else if (k == 2) {
                d2N[j] *= r * (r - 1);
            }
        }
        r--;
    }
}

void BKE_nurbs_uvbounds(struct Nurb *nu, float *umin, float *umax, float *vmin, float *vmax) {
  *umin = nu->knotsu[0];
  *umax = nu->knotsu[KNOTSU(nu)-1];
  if (nu->pntsv==1) { /* Curve, does not have v breakpoints */
    *vmin = *vmax = 0;
  } else { /* Surface, has full set of v breakpoints */
    *vmin = nu->knotsv[0];
    *vmax = nu->knotsv[KNOTSV(nu)-1];
  }
}

void BKE_nurbs_domain(struct Nurb *nu, float *umin, float *umax, float *vmin, float *vmax) {
  int pu = nu->orderu - 1; /* p{u,v} is the degree of the curve in the {u,v} direction */
  int pv = nu->orderv - 1;
  *umin = nu->knotsu[pu];
  *umax = nu->knotsu[KNOTSU(nu) - pu - 1];
  if (nu->knotsv && nu->pntsv>1) {
    if (vmin) *vmin = nu->knotsv[pv];
    if (vmax) *vmax = nu->knotsv[KNOTSV(nu) - pv - 1];
  } else {
    if (vmin) *vmin = 0;
    if (vmax) *vmax = 0;
  }
}

void BKE_nurbs_printknots(struct Nurb *nu) {
  int i, numknot;
  float umin, umax, vmin, vmax;
  printf("knotsu = {");
  for (i = 0, numknot = KNOTSU(nu); i < numknot; i++) {
    printf((i == numknot - 1) ? "%3f}\n" : "%3f, ", nu->knotsu[i]);
  }
  printf("knotsv = {");
  for (i = 0, numknot = KNOTSV(nu); i < numknot; i++) {
    printf((i == numknot - 1) ? "%3f}\n" : "%3f, ", nu->knotsv[i]);
  }
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  printf("domain = [%3f,%3f]x[%3f,%3f]\n", umin, umax, vmin, vmax);
  BKE_nurbs_uvbounds(nu, &umin, &umax, &vmin, &vmax);
  printf("uvbounds = [%3f,%3f]x[%3f,%3f]\n", umin, umax, vmin, vmax);
}

/* Note: Advanced mesher functionality from patch 0056 temporarily disabled
 * due to API compatibility issues. Basic NURBS functionality remains available. */



/* Helper for BKE_surf_to_mesh */
/* NOTE: Temporarily disabled - requires GridMeshIterator which is not yet ported */
#if 0
void nurbs_meshinfo_pass_1(Nurb *nu, NurbsMeshInfo &nmi) {
	GridMesh *gm = BKE_nurb_compute_trimmed_GridMesh(nu);
	nmi.gm = gm;
	std::map<int,int> &remap_vert = nmi.remap_vert;
	std::map<std::pair<int,int>,int> &remap_edge = nmi.remap_edge;
	int vertid=0, edgeid=0, loopid=0, polyid=0;
	for (GridMeshIterator gmi=gm->begin(); !gmi.done(); gmi.next()) {
		int poly = gmi.poly;
		int vert=poly; do {
			int coordidx = gm->v[vert].coord_idx;
			std::map<int,int>::iterator crd = remap_vert.find(coordidx);
			if (crd==remap_vert.end()) {
				remap_vert[coordidx] = vertid++;
			}
			int nextvert = gm->v[vert].next;
			int c1=coordidx, c2=gm->v[nextvert].coord_idx;
			std::pair<int,int> thisedge = (c1<c2)? std::make_pair(c1,c2) : std::make_pair(c2,c1);
			std::map<std::pair<int,int>,int>::iterator edg = remap_edge.find(thisedge);
			if (edg==remap_edge.end()) {
				remap_edge[thisedge] = edgeid++;
			}
			loopid++;
			vert = nextvert;
		} while (vert!=poly);
		polyid++;
	}
	nmi.num_vert = vertid;
	nmi.num_edge = edgeid;
	nmi.num_loop = loopid;
	nmi.num_poly = polyid;
}
#endif

/* Helper for BKE_surf_to_mesh */
/* NOTE: Temporarily disabled - requires GridMeshIterator which is not yet ported */
#if 0
void nurbs_meshinfo_pass_2(Nurb *nu, NurbsMeshInfo &nmi) {
	/* Cache some data we'll need for surface eval */
	int pntsu=nu->pntsu, orderu=nu->orderu, pntsv=nu->pntsv, orderv=nu->orderv;
	float *U=nu->knotsu, *V=nu->knotsv;
	BPoint *bp=nu->bp;

	/* Fill the newly allocated storage */
	int loopnum=0, polynum=0;
	for (GridMeshIterator gmi=nmi.gm->begin(); !gmi.done(); gmi.next()) {
		int poly = gmi.poly;
		NURBS_DLOG("%i: ",poly);
		int vert=poly;
		GridMeshVert *gmvert = &nmi.gm->v[vert];
		int coordidx = gmvert->coord_idx;
		int remapped_vert_idx = nmi.remap_vert[coordidx];
		int num_edge_in_poly=0, first_loop_of_poly=loopnum;
		/* Loop over each edge {vert,nextvert} in gmi.poly */
		do {
			num_edge_in_poly++;
			int nextvert = gmvert->next;
			GridMeshVert *gmnextvert = &nmi.gm->v[nextvert];
			int nextcoordidx = gmnextvert->coord_idx;
			int remapped_nextvert_idx = nmi.remap_vert[nextcoordidx];

			/* Get pointers to the structures at this poly edge */
			float *mesh_v_co = nmi.verts + remapped_vert_idx * 3;
			GridMeshCoord *gmcoord = &nmi.gm->coords[coordidx];
			int c1=coordidx, c2=nextcoordidx;
			std::pair<int,int> thisedge = (c1<c2)? std::make_pair(c1,c2) : std::make_pair(c2,c1);
			int remapped_edge_idx = nmi.remap_edge[thisedge];
			MEdge *mesh_e = nmi.edges + remapped_edge_idx;
			MLoopUV *mesh_luv = nmi.uvs + (loopnum);
			MLoop *mesh_l = nmi.loops + (loopnum++);

				/* Seam-safe param evaluation setup: avoid exact seam/endpoint coordinates causing
				 * degenerate faces when U/V is cyclic or open without endpoint. */
				float umin, umax, vmin, vmax;
				BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
				const bool u_cyc = (nu->flagu & CU_NURB_CYCLIC) != 0;
				const bool v_cyc = (nu->flagv & CU_NURB_CYCLIC) != 0;
				const bool u_end = (nu->flagu & CU_NURB_ENDPOINT) != 0;
				const bool v_end = (nu->flagv & CU_NURB_ENDPOINT) != 0;
				const float du = (umax - umin) * 1e-6f;


				const float dv = (vmax - vmin) * 1e-6f;
				float ue = gmcoord->x;
				float ve = gmcoord->y;
				if (u_cyc) { ue += du; }
				else if (!u_end) { ue = std::min(std::max(ue, umin + du), umax - du); }
				if (v_cyc) { ve += dv; }
				else if (!v_end) { ve = std::min(std::max(ve, vmin + dv), vmax - dv); }

			/* Vertex position and normal */
			BPoint surfpt[3]; // Coord, d/du, d/dv. The latter two are actually vectors.
			BKE_nurbs_surf_eval(gmcoord->x, gmcoord->y,
								pntsu,orderu,U, pntsv,orderv,V,
								bp, 1, surfpt, nullptr);
			copy_v3_v3(mesh_v_co, surfpt[0].vec);
			float norm[3];
			cross_v3_v3v3(norm, surfpt[1].vec, surfpt[2].vec);
			normalize_v3(norm);
			/* Store normal in separate array for later use */
			if (nmi.normals) {
				copy_v3_v3(nmi.normals + remapped_vert_idx * 3, norm);
			}

			/* MEdge, MLoop, MLoopUV */
			mesh_e->v1 = remapped_vert_idx;
			mesh_e->v2 = remapped_nextvert_idx;
			NURBS_DLOG("(%i-%i.%i.%i-%i) ",coordidx,nextcoordidx,remapped_edge_idx,remapped_vert_idx,remapped_nextvert_idx);

				/* Seam-safe re-evaluation to avoid degenerate faces on seams/endpoints. */
				if (u_cyc || v_cyc || (!u_end) || (!v_end)) {
					BKE_nurbs_surf_eval(ue, ve,
										pntsu,orderu,U, pntsv,orderv,V,
										bp, 1, surfpt, nullptr);
					copy_v3_v3(mesh_v_co, surfpt[0].vec);
					cross_v3_v3v3(norm, surfpt[1].vec, surfpt[2].vec);
					normalize_v3(norm);
					if (nmi.normals) { copy_v3_v3(nmi.normals + remapped_vert_idx * 3, norm); }

				}

			mesh_l->v = remapped_vert_idx;
			mesh_l->e = remapped_edge_idx;
			mesh_luv->uv[0] = gmcoord->x;
			mesh_luv->uv[1] = gmcoord->y;

			vert = nextvert;
			gmvert = gmnextvert;
			remapped_vert_idx = remapped_nextvert_idx;
			coordidx = gmvert->coord_idx;
		} while (vert!=poly);
		NURBS_DLOG("\n");
		MPoly *mesh_p = nmi.polys + (polynum++);
		mesh_p->loopstart = first_loop_of_poly;
		mesh_p->totloop = num_edge_in_poly;
	}
}
#endif

/* Transforms the surface object ob into a mesh representation. */
void BKE_surf_to_mesh(Object *ob) {
	BLI_assert(ob->type == OB_SURF);
	Curve *cu = (Curve*)ob->data;
	BLI_assert(cu->ob_type == OB_SURF);

	/* Pass 0: Count # of surfaces in the Curve object */
	int num_nurbs=0;
	for (Nurb *nu = (Nurb*)cu->nurb.first(); nu; nu=nu->next) num_nurbs++;
	std::vector<NurbsMeshInfo> NMIs(num_nurbs);

	/* Pass 1, for each NURBS surface,
	 *   a. invokes the GridMesh surface tessellator
	 *   b. counts the number of verts, edges, loops, and polys outputted by #1
	 *   c. computes de-duplicated and compacted indices for verts and edges
	 *   d. stores the output in a NurbsMeshInfo object for subsequent passes
	 *   e. keeps track of totals because all surfs in the new mesh share vert/edge/etc buffers
	 */
	int totvert=0, totedge=0, totloop=0, totpoly=0;
	Nurb *nu = (Nurb*)cu->nurb.first();
	for (int i=0; i<num_nurbs; i++) {
		NurbsMeshInfo &nmi = NMIs[i];

		/* NOTE: Temporarily disabled - requires GridMeshIterator */
		#if 0
		nurbs_meshinfo_pass_1(nu, nmi);
		NURBS_DLOG("Meshinfo %i %i %i %i\n",nmi.num_vert,nmi.num_edge,nmi.num_loop,nmi.num_poly);
		#endif

		totvert += nmi.num_vert;
		totloop += nmi.num_loop;
		totedge += nmi.num_edge;
		totpoly += nmi.num_poly;
		nu=nu->next;
	}

	/* Allocate mesh storage now that we know total counts */
	float *allvert = (float*)MEM_callocN(sizeof(float)*3*totvert, "NURBS2mesh_verts");
	float *allnorm = (float*)MEM_callocN(sizeof(float)*3*totvert, "NURBS2mesh_normals");
	MEdge *alledge = (MEdge*)MEM_callocN(sizeof(MEdge)*totedge, "NURBS2mesh_edges");
	MLoop *allloop = (MLoop*)MEM_callocN(sizeof(MLoop)*totloop, "NURBS2mesh_loop");
	MPoly *allpoly = (MPoly*)MEM_callocN(sizeof(MPoly)*totpoly, "NURBS2mesh_poly");
	MLoopUV *alluv = (MLoopUV*)MEM_callocN(sizeof(MLoopUV)*totloop, "NURBS2mesh_uv");

	/* Pass 2 fills the newly allocated buffers */
	nu = (Nurb*)cu->nurb.first();
	int filled_v=0, filled_e=0, filled_l=0, filled_p=0;
	for (int i=0; i<num_nurbs; i++) {
		NurbsMeshInfo &nmi = NMIs[i];
		nmi.verts = allvert + filled_v * 3;
		nmi.normals = allnorm + filled_v * 3;
		nmi.edges = alledge+filled_e;
		nmi.loops = allloop+filled_l;
		nmi.polys = allpoly+filled_p;
		nmi.uvs = alluv+filled_l;

		/* NOTE: Temporarily disabled - requires GridMeshIterator */
		#if 0
		nurbs_meshinfo_pass_2(nu, nmi);
		#endif

		filled_v += nmi.num_vert;
		filled_e += nmi.num_edge;
		filled_l += nmi.num_loop;
		filled_p += nmi.num_poly;
		nu=nu->next;
	}

	/* Put all the mesh data together in a Mesh object */
	Mesh *me = BKE_mesh_new_nomain(totvert, totedge, totpoly, totloop);

	/* Set vertex positions */
	blender::MutableSpan<blender::float3> positions = me->vert_positions_for_write();
	for (int i = 0; i < totvert; i++) {
		copy_v3_v3(positions[i], &allvert[i * 3]);
	}

	/* Set edges */
	blender::MutableSpan<blender::int2> edges = me->edges_for_write();
	for (int i = 0; i < totedge; i++) {
		edges[i][0] = alledge[i].v1;
		edges[i][1] = alledge[i].v2;
	}

	/* Set face data */
	blender::MutableSpan<int> face_offsets = me->face_offsets_for_write();
	blender::MutableSpan<int> corner_verts = me->corner_verts_for_write();
	blender::MutableSpan<int> corner_edges = me->corner_edges_for_write();

	int loop_offset = 0;
	for (int i = 0; i < totpoly; i++) {
		face_offsets[i] = loop_offset;
		for (int j = 0; j < allpoly[i].totloop; j++) {
			corner_verts[loop_offset + j] = allloop[allpoly[i].loopstart + j].v;
			corner_edges[loop_offset + j] = allloop[allpoly[i].loopstart + j].e;
		}
		loop_offset += allpoly[i].totloop;
	}

	/* Add UV coordinates */
	blender::bke::MutableAttributeAccessor attributes = me->attributes_for_write();
	blender::bke::SpanAttributeWriter<blender::float2> uv_map =
		attributes.lookup_or_add_for_write_only_span<blender::float2>(
			"UVMap", blender::bke::AttrDomain::Corner);
	for (int i = 0; i < totloop; i++) {
		uv_map.span[i][0] = alluv[i].uv[0];
		uv_map.span[i][1] = alluv[i].uv[1];
	}
	uv_map.finish();

	/* Clean up temporary arrays */
	MEM_freeN(allvert);
	MEM_freeN(allnorm);
	MEM_freeN(alledge);
	MEM_freeN(allloop);
	MEM_freeN(allpoly);
	MEM_freeN(alluv);

	/* Switch out the Curve datablock for a Mesh datablock */
	BKE_mesh_texspace_calc(me);

	/* Transfer materials */
	if (cu->mat) {
		me->mat = (Material**)MEM_dupallocN(cu->mat);
		me->totcol = cu->totcol;
	}

	/* Replace object data */
	if (ob->data) {
		BKE_id_free(G.main, ob->data);
	}
	ob->data = id_cast<ID *>(me);
	ob->type = OB_MESH;

	/* Update other users */
	for (Object *ob1 = (Object*)G.main->objects.first(); ob1; ob1 = (Object*)ob1->id.next) {
		if (ob1->data == id_cast<ID *>(cu)) {
			ob1->type = OB_MESH;
			ob1->data = ob->data;
			id_us_plus((ID *)ob->data);
		}
	}
}

}  // namespace blender
