/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup RNA
 */

#include <cstdlib>
#include <string>

#include "DNA_curve_types.h"
#include "DNA_key_types.h"
#include "DNA_scene_types.h"

#include "BLI_math_rotation_c.hh"

#include "BLT_translation.hh"

#include "RNA_define.hh"
#include "RNA_enum_types.hh"

#include "rna_internal.hh"

#include "WM_types.hh"

namespace blender {

#ifndef RNA_RUNTIME
static const EnumPropertyItem beztriple_handle_type_items[] = {
    {HD_FREE, "FREE", 0, "Free", ""},
    {HD_VECT, "VECTOR", 0, "Vector", ""},
    {HD_ALIGN, "ALIGNED", 0, "Aligned", ""},
    {HD_AUTO, "AUTO", 0, "Auto", ""},
    {0, nullptr, 0, nullptr, nullptr},
};
#endif

const EnumPropertyItem rna_enum_keyframe_handle_type_items[] = {
    {HD_FREE, "FREE", ICON_HANDLE_FREE, "Free", "Completely independent manually set handle"},
    {HD_ALIGN,
     "ALIGNED",
     ICON_HANDLE_ALIGNED,
     "Aligned",
     "Manually set handle with rotation locked together with its pair"},
    {HD_VECT,
     "VECTOR",
     ICON_HANDLE_VECTOR,
     "Vector",
     "Automatic handles that create straight lines"},
    {HD_AUTO,
     "AUTO",
     ICON_HANDLE_AUTO,
     "Automatic",
     "Automatic handles that create smooth curves"},
    {HD_AUTO_ANIM,
     "AUTO_CLAMPED",
     ICON_HANDLE_AUTOCLAMPED,
     "Auto Clamped",
     "Automatic handles that create smooth curves which only change direction at keyframes"},
    {0, nullptr, 0, nullptr, nullptr},
};

/* NOTE: this is a near exact duplicate of `gpencil_interpolation_type_items`,
 * Changes here will likely apply there too. */

const EnumPropertyItem rna_enum_beztriple_interpolation_mode_items[] = {
    /* Interpolation. */
    RNA_ENUM_ITEM_HEADING(CTX_N_(BLT_I18NCONTEXT_ID_ACTION, "Interpolation"),
                          N_("Standard transitions between keyframes")),
    {BEZT_IPO_CONST,
     "CONSTANT",
     ICON_IPO_CONSTANT,
     "Constant",
     "No interpolation, value of A gets held until B is encountered"},
    {BEZT_IPO_LIN,
     "LINEAR",
     ICON_IPO_LINEAR,
     "Linear",
     "Straight-line interpolation between A and B (i.e. no ease in/out)"},
    {BEZT_IPO_BEZ,
     "BEZIER",
     ICON_IPO_BEZIER,
     "Bézier",
     "Smooth interpolation between A and B, with some control over curve shape"},

    /* Easing. */
    RNA_ENUM_ITEM_HEADING(CTX_N_(BLT_I18NCONTEXT_ID_ACTION, "Easing (by strength)"),
                          N_("Predefined inertial transitions, useful for motion graphics "
                             "(from least to most \"dramatic\")")),
    {BEZT_IPO_SINE,
     "SINE",
     ICON_IPO_SINE,
     "Sinusoidal",
     "Sinusoidal easing (weakest, almost linear but with a slight curvature)"},
    {BEZT_IPO_QUAD, "QUAD", ICON_IPO_QUAD, "Quadratic", "Quadratic easing"},
    {BEZT_IPO_CUBIC, "CUBIC", ICON_IPO_CUBIC, "Cubic", "Cubic easing"},
    {BEZT_IPO_QUART, "QUART", ICON_IPO_QUART, "Quartic", "Quartic easing"},
    {BEZT_IPO_QUINT, "QUINT", ICON_IPO_QUINT, "Quintic", "Quintic easing"},
    {BEZT_IPO_EXPO, "EXPO", ICON_IPO_EXPO, "Exponential", "Exponential easing (dramatic)"},
    {BEZT_IPO_CIRC,
     "CIRC",
     ICON_IPO_CIRC,
     "Circular",
     "Circular easing (strongest and most dynamic)"},

    RNA_ENUM_ITEM_HEADING(CTX_N_(BLT_I18NCONTEXT_ID_ACTION, "Dynamic Effects"),
                          N_("Simple physics-inspired easing effects")),
    {BEZT_IPO_BACK, "BACK", ICON_IPO_BACK, "Back", "Cubic easing with overshoot and settle"},
    {BEZT_IPO_BOUNCE,
     "BOUNCE",
     ICON_IPO_BOUNCE,
     "Bounce",
     "Exponentially decaying parabolic bounce, like when objects collide"},
    {BEZT_IPO_ELASTIC,
     "ELASTIC",
     ICON_IPO_ELASTIC,
     "Elastic",
     "Exponentially decaying sine wave, like an elastic band"},

    {0, nullptr, 0, nullptr, nullptr},
};

#ifndef RNA_RUNTIME
static const EnumPropertyItem curve_type_items[] = {
    {CU_POLY, "POLY", 0, "Poly", ""},
    {CU_BEZIER, "BEZIER", 0, "Bézier", ""},
    {CU_NURBS, "NURBS", 0, "Ease", ""},
    {0, nullptr, 0, nullptr, nullptr},
};
#endif

static const EnumPropertyItem curve3d_fill_mode_items[] = {
    {0, "FULL", 0, "Full", ""},
    {CU_BACK, "BACK", 0, "Back", ""},
    {CU_FRONT, "FRONT", 0, "Front", ""},
    {CU_FRONT | CU_BACK, "HALF", 0, "Half", ""},
    {0, nullptr, 0, nullptr, nullptr},

};

static const EnumPropertyItem fill_solver_items[] = {
    {CU_FILL_SOLVER_SWEEP_LINE,
     "SWEEP_LINE",
     0,
     "Sweep Line",
     "Fast without support for self-intersection"},
    {CU_FILL_SOLVER_CDT,
     "CDT",
     0,
     "Delaunay",
     "Constrained Delaunay Triangulation (CDT), robust with support for self-intersections"},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem fill_rule_items[] = {
    {CU_FILL_RULE_EVEN_ODD,
     "EVEN_ODD",
     0,
     "Even-Odd",
     "Alternate inside/outside based on crossing count"},
    {CU_FILL_RULE_NONZERO,
     "NONZERO",
     0,
     "Non-Zero",
     "Overlapping curves with the same winding direction are filled as a union"},
    {0, nullptr, 0, nullptr, nullptr},
};

#ifdef RNA_RUNTIME
static const EnumPropertyItem curve2d_fill_mode_items[] = {
    {0, "NONE", 0, "None", ""},
    {CU_BACK, "BACK", 0, "Back", ""},
    {CU_FRONT, "FRONT", 0, "Front", ""},
    {CU_FRONT | CU_BACK, "BOTH", 0, "Both", ""},
    {0, nullptr, 0, nullptr, nullptr},
};
#endif
#include "BLI_listbase.hh"
#include "MEM_guardedalloc.h"

}  // namespace blender

#ifdef RNA_RUNTIME

#  include <fmt/format.h>

#  include "DNA_object_types.h"

#  include "BLI_listbase.hh"
#  include "BLI_math_vector_c.hh"
#  include "BLI_string_utf8.hh"

#  include "BKE_curve.hh"
#  include "BKE_curveprofile.h"
#  include "BKE_lib_id.hh"
#  include "BKE_main.hh"
#  include "BKE_vfont.hh"

#  include "DEG_depsgraph.hh"
#  include "DEG_depsgraph_build.hh"

#  include "WM_api.hh"

#  include "MEM_guardedalloc.h"

#  include "ED_curve.hh" /* for BKE_curve_nurbs_get */

namespace blender {

/* highly irritating but from RNA we can't know this */
static Nurb *curve_nurb_from_point(Curve *cu, const void *point, int *nu_index, int *pt_index)
{
  ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(cu);
  Nurb *nu;
  int i = 0;

  for (nu = nurbs->first(); nu; nu = nu->next, i++) {
    if (nu->type == CU_BEZIER) {
      if (point >= static_cast<void *>(nu->bezt) &&
          point < static_cast<void *>(nu->bezt + nu->pntsu))
      {
        break;
      }
    }
    else {
      if (point >= static_cast<void *>(nu->bp) &&
          point < static_cast<void *>(nu->bp + (nu->pntsu * nu->pntsv)))
      {
        break;
      }
    }
  }

  if (nu) {
    if (nu_index) {
      *nu_index = i;
    }

    if (pt_index) {
      if (nu->type == CU_BEZIER) {
        *pt_index = int(static_cast<const BezTriple *>(point) - nu->bezt);
      }
      else {
        *pt_index = int(static_cast<const BPoint *>(point) - nu->bp);
      }
    }
  }

  return nu;
}

static StructRNA *rna_Curve_refine(PointerRNA *ptr)
{
  const Curve *cu = static_cast<Curve *>(ptr->data);
  switch (cu->ob_type) {
    case OB_FONT: {
      return RNA_TextCurve;
    }
    case OB_SURF: {
      return RNA_SurfaceCurve;
    }
    default: {
      return RNA_Curve;
    }
  }
}

static void rna_BezTriple_handle1_get(PointerRNA *ptr, float *values)
{
  BezTriple *bezt = static_cast<BezTriple *>(ptr->data);
  copy_v3_v3(values, bezt->vec[0]);
}

static void rna_BezTriple_handle1_set(PointerRNA *ptr, const float *values)
{
  BezTriple *bezt = static_cast<BezTriple *>(ptr->data);
  copy_v3_v3(bezt->vec[0], values);
}

static void rna_BezTriple_handle2_get(PointerRNA *ptr, float *values)
{
  BezTriple *bezt = static_cast<BezTriple *>(ptr->data);
  copy_v3_v3(values, bezt->vec[2]);
}

static void rna_BezTriple_handle2_set(PointerRNA *ptr, const float *values)
{
  BezTriple *bezt = static_cast<BezTriple *>(ptr->data);
  copy_v3_v3(bezt->vec[2], values);
}

static void rna_BezTriple_ctrlpoint_get(PointerRNA *ptr, float *values)
{
  BezTriple *bezt = static_cast<BezTriple *>(ptr->data);
  copy_v3_v3(values, bezt->vec[1]);
}

static void rna_BezTriple_ctrlpoint_set(PointerRNA *ptr, const float *values)

{
  BezTriple *bezt = static_cast<BezTriple *>(ptr->data);
  copy_v3_v3(bezt->vec[1], values);
}

static void rna_Curve_texspace_set(Main * /*bmain*/, Scene * /*scene*/, PointerRNA *ptr)
{
  Curve *cu = static_cast<Curve *>(ptr->data);

  if (cu->texspace_flag & CU_TEXSPACE_FLAG_AUTO) {
    BKE_curve_texspace_calc(cu);
  }
}

static int rna_Curve_texspace_editable(const PointerRNA *ptr, const char ** /*r_info*/)
{
  Curve *cu = static_cast<Curve *>(ptr->data);
  return (cu->texspace_flag & CU_TEXSPACE_FLAG_AUTO) ? PropertyFlag(0) : PROP_EDITABLE;
}

static void rna_Curve_texspace_location_get(PointerRNA *ptr, float *values)
{
  Curve *cu = static_cast<Curve *>(ptr->data);

  BKE_curve_texspace_ensure(cu);

  copy_v3_v3(values, cu->texspace_location);
}

static void rna_Curve_texspace_location_set(PointerRNA *ptr, const float *values)
{
  Curve *cu = static_cast<Curve *>(ptr->data);

  copy_v3_v3(cu->texspace_location, values);
}

static void rna_Curve_texspace_size_get(PointerRNA *ptr, float *values)
{
  Curve *cu = static_cast<Curve *>(ptr->data);

  BKE_curve_texspace_ensure(cu);

  copy_v3_v3(values, cu->texspace_size);
}

static int rna_CurveHistStep_refs_get(PointerRNA *ptr)
{
  return BLI_listbase_count(&static_cast<CurveHistStep *>(ptr->data)->refs);
}

static int rna_CurveHistStep_regions_get(PointerRNA *ptr)
{
  return BLI_listbase_count(&static_cast<CurveHistStep *>(ptr->data)->regions);
}

static int rna_CurveHistStep_array_outputs_get(PointerRNA *ptr)
{
  const CurveHistStep *step = static_cast<const CurveHistStep *>(ptr->data);
  int count = 0;
  for (const CurveHistArrayInstance &instance : step->sheet_array_instances) {
    count += instance.object != nullptr;
  }
  return count;
}

static int rna_CurveHistStep_array_suppressed_get(PointerRNA *ptr)
{
  const CurveHistStep *step = static_cast<const CurveHistStep *>(ptr->data);
  int count = 0;
  for (const CurveHistArrayInstance &instance : step->sheet_array_instances) {
    count += (instance.flag & CU_SHEET_ARRAY_INSTANCE_SUPPRESSED) != 0;
  }
  return count;
}

static CurveHistInput *rna_CurveHistStep_array_path_input(CurveHistStep *step)
{
  for (CurveHistInput &input : step->inputs) {
    if (input.role == CU_HIST_INPUT_ROLE_ARRAY_PATH) {
      return &input;
    }
  }
  return nullptr;
}

static PointerRNA rna_CurveHistStep_array_path_get(PointerRNA *ptr)
{
  CurveHistInput *input = rna_CurveHistStep_array_path_input(
      static_cast<CurveHistStep *>(ptr->data));
  return input != nullptr && input->ob != nullptr ?
             RNA_id_pointer_create(reinterpret_cast<ID *>(input->ob)) :
             PointerRNA{};
}

static bool rna_CurveHistStep_array_path_poll(PointerRNA * /*ptr*/, PointerRNA value)
{
  const Object *object = static_cast<const Object *>(value.data);
  return object == nullptr || ELEM(object->type, OB_SURF, OB_CURVES_LEGACY);
}

static void rna_CurveHistStep_array_path_set(PointerRNA *ptr,
                                             PointerRNA value,
                                             ReportList *reports)
{
  CurveHistStep *step = static_cast<CurveHistStep *>(ptr->data);
  Object *object = static_cast<Object *>(value.data);
  if (object != nullptr && !ELEM(object->type, OB_SURF, OB_CURVES_LEGACY)) {
    BKE_report(reports, RPT_ERROR, "Array paths must be curve or CurveSheet objects");
    return;
  }
  CurveHistInput *input = rna_CurveHistStep_array_path_input(step);
  if (object == nullptr) {
    if (input != nullptr) {
      BLI_remlink(&step->inputs, input);
      MEM_freeN(input);
    }
    step->sheet_array_path_edge_id = 0;
    BLI_freelistN(&step->refs);
    return;
  }
  if (input == nullptr) {
    input = MEM_callocN<CurveHistInput>("CurveHistInput");
    input->role = CU_HIST_INPUT_ROLE_ARRAY_PATH;
    BLI_addtail(&step->inputs, input);
  }
  input->ob = object;
  input->nu_index = 0;
  input->from_edit = 0;
  memset(input->sketch_uids, 0, sizeof(input->sketch_uids));
  step->sheet_array_path_edge_id = 0;
  BLI_freelistN(&step->refs);
}

static int rna_CurveHistStep_array_path_spline_index_get(PointerRNA *ptr)
{
  CurveHistInput *input = rna_CurveHistStep_array_path_input(
      static_cast<CurveHistStep *>(ptr->data));
  return input != nullptr ? input->nu_index : -1;
}

static void rna_CurveHistStep_array_path_spline_index_set(PointerRNA *ptr, const int index)
{
  CurveHistStep *step = static_cast<CurveHistStep *>(ptr->data);
  CurveHistInput *input = rna_CurveHistStep_array_path_input(step);
  if (input != nullptr) {
    input->nu_index = std::max(index, 0);
    step->sheet_array_path_edge_id = 0;
    BLI_freelistN(&step->refs);
  }
}

static CurveHistInput *rna_CurveHistStep_array_source_input(CurveHistStep *step, const char role)
{
  for (CurveHistInput &input : step->inputs) {
    if (input.role == role) {
      return &input;
    }
  }
  return nullptr;
}

static PointerRNA rna_CurveHistStep_array_source_get(PointerRNA *ptr, const char role)
{
  CurveHistInput *input = rna_CurveHistStep_array_source_input(
      static_cast<CurveHistStep *>(ptr->data), role);
  return input != nullptr && input->ob != nullptr ?
             RNA_id_pointer_create(reinterpret_cast<ID *>(input->ob)) :
             PointerRNA{};
}

static void rna_CurveHistStep_array_source_set(PointerRNA *ptr,
                                              PointerRNA value,
                                              ReportList *reports,
                                              const char role)
{
  CurveHistStep *step = static_cast<CurveHistStep *>(ptr->data);
  Object *object = static_cast<Object *>(value.data);
  if (object != nullptr && !ELEM(object->type, OB_SURF, OB_CURVES_LEGACY)) {
    BKE_report(reports, RPT_ERROR, "Array direction sources must be curve objects");
    return;
  }
  CurveHistInput *input = rna_CurveHistStep_array_source_input(step, role);
  if (object == nullptr) {
    if (input != nullptr) {
      BLI_remlink(&step->inputs, input);
      MEM_freeN(input);
    }
    return;
  }
  if (input == nullptr) {
    input = MEM_callocN<CurveHistInput>("CurveHistInput");
    input->role = role;
    BLI_addtail(&step->inputs, input);
  }
  input->ob = object;
  input->nu_index = 0;
  input->from_edit = 0;
  memset(input->sketch_uids, 0, sizeof(input->sketch_uids));
}

#define RNA_ARRAY_SOURCE_ACCESSORS(name, role) \
  static PointerRNA rna_CurveHistStep_array_##name##_get(PointerRNA *ptr) \
  { \
    return rna_CurveHistStep_array_source_get(ptr, role); \
  } \
  static void rna_CurveHistStep_array_##name##_set(PointerRNA *ptr, \
                                                  PointerRNA value, \
                                                  ReportList *reports) \
  { \
    rna_CurveHistStep_array_source_set(ptr, value, reports, role); \
  }

RNA_ARRAY_SOURCE_ACCESSORS(direction, CU_HIST_INPUT_ROLE_ARRAY_DIRECTION)
RNA_ARRAY_SOURCE_ACCESSORS(direction_b, CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B)
RNA_ARRAY_SOURCE_ACCESSORS(axis, CU_HIST_INPUT_ROLE_ARRAY_AXIS)
#undef RNA_ARRAY_SOURCE_ACCESSORS

static int rna_CurveHistStep_array_source_index_get(PointerRNA *ptr, const char role)
{
  CurveHistInput *input = rna_CurveHistStep_array_source_input(
      static_cast<CurveHistStep *>(ptr->data), role);
  return input != nullptr ? input->nu_index : 0;
}

static void rna_CurveHistStep_array_source_index_set(PointerRNA *ptr,
                                                     const int index,
                                                     const char role)
{
  if (CurveHistInput *input = rna_CurveHistStep_array_source_input(
          static_cast<CurveHistStep *>(ptr->data), role))
  {
    input->nu_index = std::max(index, 0);
  }
}

#define RNA_ARRAY_SOURCE_INDEX_ACCESSORS(name, role) \
  static int rna_CurveHistStep_array_##name##_index_get(PointerRNA *ptr) \
  { \
    return rna_CurveHistStep_array_source_index_get(ptr, role); \
  } \
  static void rna_CurveHistStep_array_##name##_index_set(PointerRNA *ptr, const int index) \
  { \
    rna_CurveHistStep_array_source_index_set(ptr, index, role); \
  }

RNA_ARRAY_SOURCE_INDEX_ACCESSORS(direction, CU_HIST_INPUT_ROLE_ARRAY_DIRECTION)
RNA_ARRAY_SOURCE_INDEX_ACCESSORS(direction_b, CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B)
RNA_ARRAY_SOURCE_INDEX_ACCESSORS(axis, CU_HIST_INPUT_ROLE_ARRAY_AXIS)
#undef RNA_ARRAY_SOURCE_INDEX_ACCESSORS

static float rna_Curve_sheet_volume_get(PointerRNA *ptr)
{
  EdSheetMass mass;
  ED_curve_sheet_mass(static_cast<Curve *>(ptr->data), &mass);
  return float(mass.volume);
}

static float rna_Curve_sheet_area_get(PointerRNA *ptr)
{
  EdSheetMass mass;
  ED_curve_sheet_mass(static_cast<Curve *>(ptr->data), &mass);
  return float(mass.area);
}

static void rna_Curve_sheet_centroid_get(PointerRNA *ptr, float *values)
{
  EdSheetMass mass;
  ED_curve_sheet_mass(static_cast<Curve *>(ptr->data), &mass);
  for (int i = 0; i < 3; i++) {
    values[i] = float(mass.centroid[i]);
  }
}

static void rna_Curve_sheet_inertia_get(PointerRNA *ptr, float *values)
{
  EdSheetMass mass;
  ED_curve_sheet_mass(static_cast<Curve *>(ptr->data), &mass);
  for (int i = 0; i < 6; i++) {
    values[i] = float(mass.inertia[i]);
  }
}

static int rna_Curve_sheet_mass_failed_get(PointerRNA *ptr)
{
  EdSheetMass mass;
  ED_curve_sheet_mass(static_cast<Curve *>(ptr->data), &mass);
  return mass.failed_faces;
}

static int rna_Curve_sheet_mass_sampled_get(PointerRNA *ptr)
{
  EdSheetMass mass;
  ED_curve_sheet_mass(static_cast<Curve *>(ptr->data), &mass);
  return mass.sampled_faces;
}

static void rna_Curve_texspace_size_set(PointerRNA *ptr, const float *values)
{
  Curve *cu = static_cast<Curve *>(ptr->data);

  copy_v3_v3(cu->texspace_size, values);
}

/* --- NURBS Trim RNA runtime helpers --- */
static void rna_Nurb_trims_begin(CollectionPropertyIterator *iter, PointerRNA *ptr)
{
  Nurb *nu = static_cast<Nurb *>(ptr->data);
  rna_iterator_listbase_begin(iter, ptr, &nu->trims, nullptr);
}

static int rna_Nurb_trims_length(PointerRNA *ptr)
{
  Nurb *nu = static_cast<Nurb *>(ptr->data);
  return BLI_listbase_count(&nu->trims);
}

static NurbTrim *rna_Nurb_trim_new(ID *id, Nurb *nu, int type)
{
  NurbTrim *nt = MEM_callocN<NurbTrim>("rna.trim.new");
  BLI_listbase_clear(&nt->nurb_list);
  nt->type = short(type);
  nt->flag = 0;
  nt->parent_nurb = nu;
  BLI_addtail(&nu->trims, nt);

  /* Invalidate cached trimmed data and update. */
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  DEG_id_tag_update(id, ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_GEOM | ND_DATA, id);
  return nt;
}

static void rna_Nurb_trim_remove(ID *id, Nurb *nu, ReportList *reports, PointerRNA *nt_ptr)
{
  NurbTrim *nt = static_cast<NurbTrim *>(nt_ptr->data);
  if (!BLI_remlink_safe(&nu->trims, nt)) {
    BKE_report(reports, RPT_ERROR, "Spline does not contain given Trim");
    return;
  }
  /* Free embedded trim curves. */
  for (Nurb &cnu_ref : listbase_typed<Nurb>(nt->nurb_list)) {
    Nurb *cnu = &cnu_ref;
    BKE_nurb_free(cnu);
  }
  BLI_listbase_clear(&nt->nurb_list);
  MEM_freeN(nt);
  nt_ptr->invalidate();

  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  DEG_id_tag_update(id, ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_GEOM | ND_DATA, id);
}

static void rna_Curve_material_index_range(
    PointerRNA *ptr, int *min, int *max, int * /*softmin*/, int * /*softmax*/)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  *min = 0;
  *max = max_ii(0, cu->totcol - 1);
}

/* simply offset by don't expose -1 */
static int rna_ChariInfo_material_index_get(PointerRNA *ptr)
{
  CharInfo *info = static_cast<CharInfo *>(ptr->data);
  return info->mat_nr ? info->mat_nr : 0;
}

static void rna_ChariInfo_material_index_set(PointerRNA *ptr, int value)
{
  CharInfo *info = static_cast<CharInfo *>(ptr->data);
  info->mat_nr = value;
}

static void rna_Curve_active_textbox_index_range(
    PointerRNA *ptr, int *min, int *max, int * /*softmin*/, int * /*softmax*/)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  *min = 0;
  *max = max_ii(0, cu->totbox - 1);
}

static void rna_Curve_dimension_set(PointerRNA *ptr, int value)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  if (value == CU_3D) {
    cu->flag |= CU_3D;
  }
  else {
    cu->flag &= ~CU_3D;
    BKE_curve_dimension_update(cu);
  }
}

static const EnumPropertyItem *rna_Curve_fill_mode_itemf(bContext * /*C*/,
                                                         PointerRNA *ptr,
                                                         PropertyRNA * /*prop*/,
                                                         bool * /*r_free*/)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);

  /* cast to quiet warning it IS a const still */
  return static_cast<const EnumPropertyItem *>((cu->flag & CU_3D) ? curve3d_fill_mode_items :
                                                                    curve2d_fill_mode_items);
}

static int rna_Nurb_length(PointerRNA *ptr)
{
  Nurb *nu = static_cast<Nurb *>(ptr->data);
  if (nu->type == CU_BEZIER) {
    return 0;
  }
  return nu->pntsv > 0 ? nu->pntsu * nu->pntsv : nu->pntsu;
}

static void rna_Nurb_type_set(PointerRNA *ptr, int value)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  Nurb *nu = static_cast<Nurb *>(ptr->data);
  const int pntsu_prev = nu->pntsu;

  if (BKE_nurb_type_convert(nu, eNurbType(value), true, nullptr)) {
    if (nu->pntsu != pntsu_prev) {
      cu->actvert = CU_ACT_NONE;
    }
  }
}

static void rna_BPoint_array_begin(CollectionPropertyIterator *iter, PointerRNA *ptr)
{
  Nurb *nu = static_cast<Nurb *>(ptr->data);
  rna_iterator_array_begin(iter,
                           ptr,
                           static_cast<void *>(nu->bp),
                           sizeof(BPoint),
                           nu->pntsv > 0 ? nu->pntsu * nu->pntsv : nu->pntsu,
                           0,
                           nullptr);
}

static void rna_Curve_update_data_id(Main * /*bmain*/, Scene * /*scene*/, ID *id)
{
  DEG_id_tag_update(id, 0);
  WM_main_add_notifier(NC_GEOM | ND_DATA, id);
}

static void rna_Curve_update_data(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  rna_Curve_update_data_id(bmain, scene, ptr->owner_id);
}

static void rna_Curve_update_deps(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  DEG_relations_tag_update(bmain);
  rna_Curve_update_data(bmain, scene, ptr);
}

static void rna_Curve_update_points(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  Nurb *nu = curve_nurb_from_point(cu, ptr->data, nullptr, nullptr);

  if (nu) {
    BKE_nurb_handles_calc(nu);
  }

  rna_Curve_update_data(bmain, scene, ptr);
}

static PointerRNA rna_Curve_bevelObject_get(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  Object *ob = cu->bevobj;

  if (ob) {
    return RNA_id_pointer_create(reinterpret_cast<ID *>(ob));
  }

  return {};
}

static void rna_Curve_bevelObject_set(PointerRNA *ptr, PointerRNA value, ReportList * /*reports*/)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  Object *ob = static_cast<Object *>(value.data);

  if (ob) {
    /* If bevel object has got the save curve, as object, for which it's set as bevobj,
     * there could be an infinite loop in curve evaluation. */
    if (ob->type == OB_CURVES_LEGACY && ob->data != id_cast<ID *>(cu)) {
      cu->bevobj = ob;
      id_lib_extern(&ob->id);
    }
  }
  else {
    cu->bevobj = nullptr;
  }
}

/**
 * Special update function for setting the number of segments of the curve
 * that also resamples the segments in the custom profile.
 */
static void rna_Curve_bevel_resolution_update(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  Curve *cu = static_cast<Curve *>(ptr->data);

  if (cu->bevel_mode == CU_BEV_MODE_CURVE_PROFILE) {
    BKE_curveprofile_init(cu->bevel_profile, cu->bevresol + 1);
  }

  rna_Curve_update_data(bmain, scene, ptr);
}

static void rna_Curve_bevel_mode_set(PointerRNA *ptr, int value)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);

  if (value == CU_BEV_MODE_CURVE_PROFILE) {
    if (cu->bevel_profile == nullptr) {
      cu->bevel_profile = BKE_curveprofile_add(PROF_PRESET_LINE);
      BKE_curveprofile_init(cu->bevel_profile, cu->bevresol + 1);
    }
  }

  cu->bevel_mode = eCurveBevelMode(value);
}

static bool rna_Curve_otherObject_poll(PointerRNA *ptr, PointerRNA value)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  Object *ob = static_cast<Object *>(value.data);

  if (ob) {
    if (ob->type == OB_CURVES_LEGACY && ob->data != id_cast<ID *>(cu)) {
      return 1;
    }
  }

  return 0;
}

static PointerRNA rna_Curve_taperObject_get(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  Object *ob = cu->taperobj;

  if (ob) {
    return RNA_id_pointer_create(reinterpret_cast<ID *>(ob));
  }

  return {};
}

static void rna_Curve_taperObject_set(PointerRNA *ptr, PointerRNA value, ReportList * /*reports*/)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  Object *ob = static_cast<Object *>(value.data);

  if (ob) {
    /* If taper object has got the save curve, as object, for which it's set as bevobj,
     * there could be an infinite loop in curve evaluation. */
    if (ob->type == OB_CURVES_LEGACY && ob->data != id_cast<ID *>(cu)) {
      cu->taperobj = ob;
      id_lib_extern(&ob->id);
    }
  }
  else {
    cu->taperobj = nullptr;
  }
}

static void rna_Curve_resolution_u_update_data(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(cu);

  for (Nurb &nu : *nurbs) {
    nu.resolu = cu->resolu;
  }

  rna_Curve_update_data(bmain, scene, ptr);
}

static void rna_Curve_resolution_v_update_data(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(cu);

  for (Nurb &nu : *nurbs) {
    nu.resolv = cu->resolv;
  }

  rna_Curve_update_data(bmain, scene, ptr);
}

static float rna_Curve_offset_get(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  return cu->offset - 1.0f;
}

static void rna_Curve_offset_set(PointerRNA *ptr, float value)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  cu->offset = 1.0f + value;
}

static int rna_Curve_body_length(PointerRNA *ptr);
static void rna_Curve_body_get(PointerRNA *ptr, char *value)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  memcpy(value, cu->str, rna_Curve_body_length(ptr) + 1);
}

static int rna_Curve_body_length(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  return cu->len;
}

/* TODO: how to handle editmode? */
static void rna_Curve_body_set(PointerRNA *ptr, const char *value)
{
  size_t len_bytes;
  size_t len_chars = BLI_strlen_utf8_ex(value, &len_bytes);

  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);

  cu->len_char32 = len_chars;
  cu->len = len_bytes;
  cu->pos = len_chars;

  if (cu->str) {
    MEM_delete(cu->str);
  }
  if (cu->strinfo) {
    MEM_delete(cu->strinfo);
  }

  cu->str = MEM_new_array_uninitialized<char>(len_bytes + sizeof(char32_t), "str");
  memcpy(cu->str, value, len_bytes + 1);

  cu->strinfo = MEM_new_array<CharInfo>((len_chars + 4), "strinfo");
}

static void rna_Nurb_update_cyclic_u(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  Nurb *nu = static_cast<Nurb *>(ptr->data);

  if (nu->type == CU_BEZIER) {
    BKE_nurb_handles_calc(nu);
  }
  else {
    BKE_nurb_knot_calc_u(nu);
  }

  rna_Curve_update_data(bmain, scene, ptr);
}

static void rna_Nurb_update_cyclic_v(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  Nurb *nu = static_cast<Nurb *>(ptr->data);

  BKE_nurb_knot_calc_v(nu);

  rna_Curve_update_data(bmain, scene, ptr);
}

static void rna_Nurb_update_knot_u(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  Nurb *nu = static_cast<Nurb *>(ptr->data);

  BKE_nurb_order_clamp_u(nu);
  BKE_nurb_knot_calc_u(nu);

  rna_Curve_update_data(bmain, scene, ptr);
}

static void rna_Nurb_update_knot_v(Main *bmain, Scene *scene, PointerRNA *ptr)
{
  Nurb *nu = static_cast<Nurb *>(ptr->data);

  BKE_nurb_order_clamp_v(nu);
  BKE_nurb_knot_calc_v(nu);

  rna_Curve_update_data(bmain, scene, ptr);
}

static void rna_Curve_spline_points_add(ID *id, Nurb *nu, ReportList *reports, int number)
{
  if (nu->type == CU_BEZIER) {
    BKE_report(reports, RPT_ERROR, "Bézier spline cannot have points added");
  }
  else if (number == 0) {
    /* do nothing */
  }
  else {

    BKE_nurb_points_add(nu, number);

    /* update */
    BKE_nurb_knot_calc_u(nu);

    rna_Curve_update_data_id(nullptr, nullptr, id);
  }
}

static void rna_Curve_spline_bezpoints_add(ID *id, Nurb *nu, ReportList *reports, int number)
{
  if (nu->type != CU_BEZIER) {
    BKE_report(reports, RPT_ERROR, "Only Bézier splines can be added");
  }
  else if (number == 0) {
    /* do nothing */
  }
  else {
    BKE_nurb_bezierPoints_add(nu, number);

    /* update */
    BKE_nurb_knot_calc_u(nu);

    rna_Curve_update_data_id(nullptr, nullptr, id);
  }
}

static Nurb *rna_Curve_spline_new(Curve *cu, int type_i)
{
  Nurb *nu = MEM_new<Nurb>("spline.new");
  const eNurbType type = eNurbType(type_i);

  if (type == CU_BEZIER) {
    BezTriple *bezt = MEM_new_zeroed<BezTriple>("spline.new.bezt");
    bezt->radius = 1.0;
    nu->bezt = bezt;
  }
  else {
    BPoint *bp = MEM_new_zeroed<BPoint>("spline.new.bp");
    bp->radius = 1.0f;
    nu->bp = bp;
  }

  nu->type = type;
  nu->pntsu = 1;
  nu->pntsv = 1;

  nu->orderu = nu->orderv = 4;
  nu->resolu = cu->resolu;
  nu->resolv = cu->resolv;
  nu->flag = CU_SMOOTH;

  BLI_addtail(BKE_curve_nurbs_get(cu), nu);

  return nu;
}

static void rna_Curve_spline_remove(Curve *cu, ReportList *reports, PointerRNA *nu_ptr)
{
  Nurb *nu = static_cast<Nurb *>(nu_ptr->data);
  ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(cu);

  if (BLI_remlink_safe(nurbs, nu) == false) {
    BKE_reportf(reports, RPT_ERROR, "Curve '%s' does not contain spline given", cu->id.name + 2);
    return;
  }

  BKE_nurb_free(nu);
  nu_ptr->invalidate();

  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_GEOM | ND_DATA, nullptr);
}

static void rna_Curve_spline_clear(Curve *cu)
{
  ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(cu);

  BKE_nurbList_free(nurbs);

  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_main_add_notifier(NC_GEOM | ND_DATA, nullptr);
}

static PointerRNA rna_Curve_active_spline_get(PointerRNA *ptr)
{
  Curve *cu = static_cast<Curve *>(ptr->data);
  Nurb *nu;
  ListBaseT<Nurb> *nurbs = BKE_curve_nurbs_get(cu);

  /* For curve outside editmode will set to -1,
   * should be changed to be allowed outside of editmode. */
  nu = static_cast<Nurb *>(BLI_findlink(nurbs, cu->actnu));

  if (nu) {
    return RNA_pointer_create_with_parent(*ptr, RNA_Spline, nu);
  }

  return {};
}

static void rna_Curve_active_spline_set(PointerRNA *ptr,
                                        PointerRNA value,
                                        ReportList * /*reports*/)
{
  Curve *cu = static_cast<Curve *>(ptr->data);
  Nurb *nu = static_cast<Nurb *>(value.data);
  ListBaseT<Nurb> *nubase = BKE_curve_nurbs_get(cu);

  /* -1 is ok for an unset index */
  if (nu == nullptr) {
    cu->actnu = -1;
  }
  else {
    cu->actnu = BLI_findindex(nubase, nu);
  }
}

static std::optional<std::string> rna_Curve_spline_path(const PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  ListBaseT<Nurb> *nubase = BKE_curve_nurbs_get(cu);
  Nurb *nu = static_cast<Nurb *>(ptr->data);
  int index = BLI_findindex(nubase, nu);

  if (index >= 0) {
    return fmt::format("splines[{}]", index);
  }
  return "";
}

/* use for both bezier and nurbs */
static std::optional<std::string> rna_Curve_spline_point_path(const PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  Nurb *nu;
  void *point = ptr->data;
  int nu_index, pt_index;

  nu = curve_nurb_from_point(cu, point, &nu_index, &pt_index);

  if (nu) {
    if (nu->type == CU_BEZIER) {
      return fmt::format("splines[{}].bezier_points[{}]", nu_index, pt_index);
    }
    return fmt::format("splines[{}].points[{}]", nu_index, pt_index);
  }
  return "";
}

static std::optional<std::string> rna_TextBox_path(const PointerRNA *ptr)
{
  const Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  const TextBox *tb = static_cast<TextBox *>(ptr->data);
  int index = int(tb - cu->tb);

  if (index >= 0 && index < cu->totbox) {
    return fmt::format("text_boxes[{}]", index);
  }
  return "";
}

static void rna_Curve_splines_begin(CollectionPropertyIterator *iter, PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  rna_iterator_listbase_begin(iter, ptr, BKE_curve_nurbs_get(cu), nullptr);
}

static bool rna_Curve_is_editmode_get(PointerRNA *ptr)
{
  const Curve *cu = reinterpret_cast<const Curve *>(ptr->owner_id);
  if (cu->ob_type == OB_FONT) {
    return (cu->editfont != nullptr);
  }
  else {
    return (cu->editnurb != nullptr);
  }
}

static bool rna_TextCurve_is_select_bold_get(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  if (cu->editfont != nullptr) {
    return (cu->editfont->select_char_info_flag & CU_CHINFO_BOLD);
  }
  return false;
}

static bool rna_TextCurve_is_select_italic_get(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  if (cu->editfont != nullptr) {
    return (cu->editfont->select_char_info_flag & CU_CHINFO_ITALIC);
  }
  return false;
}

static bool rna_TextCurve_is_select_underline_get(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  if (cu->editfont != nullptr) {
    return (cu->editfont->select_char_info_flag & CU_CHINFO_UNDERLINE);
  }
  return false;
}

static bool rna_TextCurve_is_select_smallcaps_get(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  if (cu->editfont != nullptr) {
    return (cu->editfont->select_char_info_flag & CU_CHINFO_SMALLCAPS);
  }
  return false;
}

static bool rna_TextCurve_has_selection_get(PointerRNA *ptr)
{
  Curve *cu = reinterpret_cast<Curve *>(ptr->owner_id);
  if (cu->editfont != nullptr) {
    return (cu->editfont->selboxes != nullptr);
  }
  return false;
}

static void rna_CurveSharedEdge_radius_set(PointerRNA *ptr, float value)
{
  CurveSharedEdge *edge = static_cast<CurveSharedEdge *>(ptr->data);
  edge->radius = value;
  edge->flag = short(edge->flag | CU_SHARED_EDGE_HAS_RADIUS);
}

static bool rna_CurveSharedEdge_select_get(PointerRNA *ptr)
{
  return (static_cast<CurveSharedEdge *>(ptr->data)->flag & CU_SHARED_EDGE_SELECT) != 0;
}

static void rna_CurveSharedEdge_clear(Curve *cu)
{
  if (cu == nullptr) {
    return;
  }
  for (CurveSharedEdge &other_ref : listbase_typed<CurveSharedEdge>(cu->shared_edges)) {
    CurveSharedEdge *other = &other_ref;
    other->flag = short(other->flag & ~CU_SHARED_EDGE_SELECT);
  }
}

static void rna_CurveSharedEdge_mark(Object *ob, int edge_id)
{
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return;
  }
  Curve *cu = reinterpret_cast<Curve *>(ob->data);
  for (CurveSharedEdge &other_ref : listbase_typed<CurveSharedEdge>(cu->shared_edges)) {
    CurveSharedEdge *other = &other_ref;
    if (other->edge_id == edge_id) {
      other->flag = short(other->flag | CU_SHARED_EDGE_SELECT);
    }
  }
}

static void rna_CurveSharedEdge_select_set(PointerRNA *ptr, bool value)
{
  CurveSharedEdge *edge = static_cast<CurveSharedEdge *>(ptr->data);
  rna_CurveSharedEdge_clear(reinterpret_cast<Curve *>(ptr->owner_id));
  if (edge->ob_a != nullptr && edge->ob_a->data != nullptr) {
    rna_CurveSharedEdge_clear(reinterpret_cast<Curve *>(edge->ob_a->data));
  }
  if (edge->ob_b != nullptr && edge->ob_b->data != nullptr) {
    rna_CurveSharedEdge_clear(reinterpret_cast<Curve *>(edge->ob_b->data));
  }
  if (value) {
    rna_CurveSharedEdge_mark(edge->ob_a, edge->edge_id);
    rna_CurveSharedEdge_mark(edge->ob_b, edge->edge_id);
    edge->flag = short(edge->flag | CU_SHARED_EDGE_SELECT);
  }
}

static void rna_CurveHistStep_radius_set(PointerRNA *ptr, float value)
{
  CurveHistStep *step = static_cast<CurveHistStep *>(ptr->data);
  step->dim_radius = value;
  step->param_radius = value;
  step->flag |= CU_HIST_DIM_RADIUS;
  step->dim_flag = step->flag;
}

static void rna_CurveHistStep_depth_set(PointerRNA *ptr, float value)
{
  CurveHistStep *step = static_cast<CurveHistStep *>(ptr->data);
  step->dim_depth = value;
  step->param_depth = value;
  step->flag |= CU_HIST_DIM_DEPTH;
  step->dim_flag = step->flag;
}

static void rna_CurveHistStep_angle_set(PointerRNA *ptr, float value)
{
  CurveHistStep *step = static_cast<CurveHistStep *>(ptr->data);
  step->dim_angle = value;
  step->param_angle = value;
  step->flag |= CU_HIST_DIM_ANGLE;
  step->dim_flag = step->flag;
}

static void rna_CurveHistStep_count_set(PointerRNA *ptr, int value)
{
  CurveHistStep *step = static_cast<CurveHistStep *>(ptr->data);
  step->dim_count = value;
  step->param_count = value;
  step->flag |= CU_HIST_DIM_COUNT;
  step->dim_flag = step->flag;
}

static int rna_CurveSheetCurve_points_length(const PointerRNA *ptr,
                                             int length[RNA_MAX_ARRAY_DIMENSION])
{
  const CurveSheetCurve *curve = static_cast<const CurveSheetCurve *>(ptr->data);
  length[0] = (curve->co != nullptr) ? curve->co_num : 0;
  length[1] = 3;
  return length[0] * length[1];
}

static void rna_CurveSheetCurve_points_get(PointerRNA *ptr, float *values)
{
  const CurveSheetCurve *curve = static_cast<const CurveSheetCurve *>(ptr->data);
  if (curve->co != nullptr && curve->co_num > 0) {
    memcpy(values, curve->co, sizeof(float) * 3 * size_t(curve->co_num));
  }
}

}  // namespace blender

#else

namespace blender {

static const float tilt_limit = DEG2RADF(21600.0f);

static void rna_def_bpoint(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "SplinePoint", nullptr);
  RNA_def_struct_sdna(srna, "BPoint");
  RNA_def_struct_ui_text(srna, "SplinePoint", "Spline point without handles");

  /* Boolean values */
  prop = RNA_def_property(srna, "select", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "f1", SELECT);
  RNA_def_property_ui_text(prop, "Select", "Selection status");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "hide", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "hide", 0);
  RNA_def_property_ui_text(prop, "Hide", "Visibility status");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* Vector value */
  prop = RNA_def_property(srna, "co", PROP_FLOAT, PROP_TRANSLATION);
  RNA_def_property_array(prop, 3);
  RNA_def_property_float_sdna(prop, nullptr, "vec");
  RNA_def_property_ui_text(prop, "Point", "Point coordinates");
  RNA_def_property_ui_range(prop, -FLT_MAX, FLT_MAX, 1, RNA_TRANSLATION_PREC_DEFAULT);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "weight", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "vec[3]");
  RNA_def_property_ui_text(prop, "Weight", "NURBS weight");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* Number values */
  prop = RNA_def_property(srna, "tilt", PROP_FLOAT, PROP_ANGLE);
  RNA_def_property_range(prop, -tilt_limit, tilt_limit);
  RNA_def_property_ui_range(prop, -tilt_limit, tilt_limit, 10, 3);
  RNA_def_property_ui_text(prop, "Tilt", "Tilt in 3D View");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "weight_softbody", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "weight");
  RNA_def_property_range(prop, 0.01f, 100.0f);
  RNA_def_property_ui_text(prop, "Weight", "Softbody goal weight");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "radius", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "radius");
  RNA_def_property_range(prop, 0.0f, FLT_MAX);
  RNA_def_property_ui_text(prop, "Bevel Radius", "Radius for beveling");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  RNA_def_struct_path_func(srna, "rna_Curve_spline_point_path");
}

static void rna_def_beztriple(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "BezierSplinePoint", nullptr);
  RNA_def_struct_sdna(srna, "BezTriple");
  RNA_def_struct_ui_text(srna, "Bézier Curve Point", "Bézier curve point with two handles");

  /* Boolean values */
  prop = RNA_def_property(srna, "select_left_handle", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "f1", SELECT);
  RNA_def_property_ui_text(prop, "Handle 1 selected", "Handle 1 selection status");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "select_right_handle", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "f3", SELECT);
  RNA_def_property_ui_text(prop, "Handle 2 selected", "Handle 2 selection status");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "select_control_point", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "f2", SELECT);
  RNA_def_property_ui_text(prop, "Control Point selected", "Control point selection status");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "hide", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "hide", 0);
  RNA_def_property_ui_text(prop, "Hide", "Visibility status");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* Enums */
  prop = RNA_def_property(srna, "handle_left_type", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "h1");
  RNA_def_property_enum_items(prop, beztriple_handle_type_items);
  RNA_def_property_ui_text(prop, "Handle 1 Type", "Handle types");
  RNA_def_property_update(prop, 0, "rna_Curve_update_points");

  prop = RNA_def_property(srna, "handle_right_type", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "h2");
  RNA_def_property_enum_items(prop, beztriple_handle_type_items);

  RNA_def_property_ui_text(prop, "Handle 2 Type", "Handle types");
  RNA_def_property_update(prop, 0, "rna_Curve_update_points");

  /* Vector values */
  prop = RNA_def_property(srna, "handle_left", PROP_FLOAT, PROP_TRANSLATION);
  RNA_def_property_array(prop, 3);
  RNA_def_property_float_funcs(
      prop, "rna_BezTriple_handle1_get", "rna_BezTriple_handle1_set", nullptr);
  RNA_def_property_ui_text(prop, "Handle 1", "Coordinates of the first handle");
  RNA_def_property_ui_range(prop, -FLT_MAX, FLT_MAX, 1, RNA_TRANSLATION_PREC_DEFAULT);
  RNA_def_property_update(prop, 0, "rna_Curve_update_points");

  prop = RNA_def_property(srna, "co", PROP_FLOAT, PROP_TRANSLATION);
  RNA_def_property_array(prop, 3);
  RNA_def_property_float_funcs(
      prop, "rna_BezTriple_ctrlpoint_get", "rna_BezTriple_ctrlpoint_set", nullptr);
  RNA_def_property_ui_text(prop, "Control Point", "Coordinates of the control point");
  RNA_def_property_ui_range(prop, -FLT_MAX, FLT_MAX, 1, RNA_TRANSLATION_PREC_DEFAULT);
  RNA_def_property_update(prop, 0, "rna_Curve_update_points");

  prop = RNA_def_property(srna, "handle_right", PROP_FLOAT, PROP_TRANSLATION);
  RNA_def_property_array(prop, 3);
  RNA_def_property_float_funcs(
      prop, "rna_BezTriple_handle2_get", "rna_BezTriple_handle2_set", nullptr);
  RNA_def_property_ui_text(prop, "Handle 2", "Coordinates of the second handle");
  RNA_def_property_ui_range(prop, -FLT_MAX, FLT_MAX, 1, RNA_TRANSLATION_PREC_DEFAULT);
  RNA_def_property_update(prop, 0, "rna_Curve_update_points");

  /* Number values */
  prop = RNA_def_property(srna, "tilt", PROP_FLOAT, PROP_ANGLE);
  RNA_def_property_range(prop, -tilt_limit, tilt_limit);
  RNA_def_property_ui_range(prop, -tilt_limit, tilt_limit, 10, 3);
  RNA_def_property_ui_text(prop, "Tilt", "Tilt in 3D View");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "weight_softbody", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "weight");
  RNA_def_property_range(prop, 0.01f, 100.0f);
  RNA_def_property_ui_text(prop, "Weight", "Softbody goal weight");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "radius", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "radius");
  RNA_def_property_range(prop, 0.0f, FLT_MAX);
  RNA_def_property_ui_text(prop, "Bevel Radius", "Radius for beveling");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  RNA_def_struct_path_func(srna, "rna_Curve_spline_point_path");
}

static void rna_def_path(BlenderRNA * /*brna*/, StructRNA *srna)
{
  PropertyRNA *prop;

  /* number values */
  prop = RNA_def_property(srna, "path_duration", PROP_INT, PROP_TIME);
  RNA_def_property_int_sdna(prop, nullptr, "pathlen");
  RNA_def_property_range(prop, 1, MAXFRAME);
  RNA_def_property_ui_text(prop,
                           "Path Duration",
                           "The number of frames that are needed to traverse the path, "
                           "defining the maximum value for the 'Evaluation Time' setting");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* flags */
  prop = RNA_def_property(srna, "use_path", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_PATH);
  RNA_def_property_ui_text(prop, "Path", "Enable the curve to become a translation path");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_path_follow", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_FOLLOW);
  RNA_def_property_ui_text(prop, "Follow", "Make curve path children rotate along the path");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_path_clamp", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_PATH_CLAMP);
  RNA_def_property_ui_text(
      prop,
      "Clamp",
      "Clamp the curve path children so they cannot travel past the start/end point of the curve");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_stretch", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_STRETCH);
  RNA_def_property_ui_text(prop,
                           "Stretch",
                           "Option for curve-deform: "
                           "make deformed child stretch along entire path");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_deform_bounds", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_negative_sdna(prop, nullptr, "flag", CU_DEFORM_BOUNDS_OFF);
  RNA_def_property_ui_text(prop,
                           "Bounds Clamp",
                           "Option for curve-deform: "
                           "Use the mesh bounds to clamp the deformation");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_radius", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_PATH_RADIUS);
  RNA_def_property_ui_text(prop,
                           "Radius",
                           "Option for paths and curve-deform: "
                           "apply the curve radius to objects following it "
                           "and to deformed objects");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");
}

static void rna_def_nurbs(BlenderRNA * /*brna*/, StructRNA * /*srna*/)
{
  /* Nothing. */
}

static void rna_def_font(BlenderRNA * /*brna*/, StructRNA *srna)
{
  PropertyRNA *prop;

  static const EnumPropertyItem prop_align_items[] = {
      {CU_ALIGN_X_LEFT, "LEFT", ICON_ALIGN_LEFT, "Left", "Align text to the left"},
      {CU_ALIGN_X_MIDDLE, "CENTER", ICON_ALIGN_CENTER, "Center", "Center text"},
      {CU_ALIGN_X_RIGHT, "RIGHT", ICON_ALIGN_RIGHT, "Right", "Align text to the right"},
      {CU_ALIGN_X_JUSTIFY,
       "JUSTIFY",
       ICON_ALIGN_JUSTIFY,
       "Justify",
       "Align to the left and the right"},
      {CU_ALIGN_X_FLUSH,
       "FLUSH",
       ICON_ALIGN_FLUSH,
       "Flush",
       "Align to the left and the right, with equal character spacing"},
      {0, nullptr, 0, nullptr, nullptr},
  };

  static const EnumPropertyItem prop_align_y_items[] = {
      {CU_ALIGN_Y_TOP, "TOP", ICON_ALIGN_TOP, "Top", "Align text to the top"},
      {CU_ALIGN_Y_TOP_BASELINE,
       "TOP_BASELINE",
       ICON_ALIGN_TOP,
       "Top Baseline",
       "Align text to the top line's baseline"},
      {CU_ALIGN_Y_CENTER, "CENTER", ICON_ALIGN_MIDDLE, "Middle", "Align text to the middle"},
      {CU_ALIGN_Y_BOTTOM_BASELINE,
       "BOTTOM_BASELINE",
       ICON_ALIGN_BOTTOM,
       "Bottom Baseline",
       "Align text to the bottom line's baseline"},
      {CU_ALIGN_Y_BOTTOM, "BOTTOM", ICON_ALIGN_BOTTOM, "Bottom", "Align text to the bottom"},
      {0, nullptr, 0, nullptr, nullptr},
  };

  static const EnumPropertyItem prop_overflow_items[] = {
      {CU_OVERFLOW_NONE, "NONE", 0, "Overflow", "Let the text overflow outside the text boxes"},
      {CU_OVERFLOW_SCALE,
       "SCALE",
       0,
       "Scale to Fit",
       "Scale down the text to fit inside the text boxes"},
      {CU_OVERFLOW_TRUNCATE,
       "TRUNCATE",
       0,
       "Truncate",

       "Truncate the text that would go outside the text boxes"},
      {0, nullptr, 0, nullptr, nullptr},
  };

  /* Enums */
  prop = RNA_def_property(srna, "align_x", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "spacemode");
  RNA_def_property_enum_items(prop, prop_align_items);
  RNA_def_property_ui_text(prop,
                           "Horizontal Alignment",
                           "Text horizontal alignment from the object or text box center");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "align_y", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "align_y");
  RNA_def_property_enum_items(prop, prop_align_y_items);
  RNA_def_property_ui_text(
      prop, "Vertical Alignment", "Text vertical alignment from the object center");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "overflow", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "overflow");
  RNA_def_property_enum_items(prop, prop_overflow_items);
  RNA_def_property_enum_default(prop, CU_OVERFLOW_NONE);
  RNA_def_property_ui_text(
      prop, "TextBox Overflow", "Handle the text behavior when it does not fit in the text boxes");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* number values */
  prop = RNA_def_property(srna, "size", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "fsize");
  RNA_def_property_range(prop, 0.0001f, 10000.0f);
  RNA_def_property_ui_range(prop, 0.01, 10, 1, 3);
  RNA_def_property_ui_text(prop, "Font Size", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "small_caps_scale", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "smallcaps_scale");
  RNA_def_property_ui_range(prop, 0, 1.0, 1, 2);
  RNA_def_property_ui_text(prop, "Small Caps", "Scale of small capitals");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "space_line", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "linedist");
  RNA_def_property_range(prop, 0.0f, 10.0f);
  RNA_def_property_ui_text(prop, "Distance between lines of text", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "space_word", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "wordspace");
  RNA_def_property_range(prop, 0.0f, 10.0f);
  RNA_def_property_ui_text(prop, "Spacing between words", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "space_character", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "spacing");
  RNA_def_property_range(prop, 0.0f, 10.0f);
  RNA_def_property_ui_text(prop, "Global spacing between characters", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "shear", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "shear");
  RNA_def_property_range(prop, -1.0f, 1.0f);
  RNA_def_property_ui_text(prop, "Shear", "Italic angle of the characters");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "offset_x", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "xof");
  RNA_def_property_range(prop, -FLT_MAX, FLT_MAX);
  RNA_def_property_ui_range(prop, -50.0f, 50.0f, 10, 3);
  RNA_def_property_ui_text(prop, "X Offset", "Horizontal offset from the object origin");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "offset_y", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "yof");
  RNA_def_property_range(prop, -FLT_MAX, FLT_MAX);
  RNA_def_property_ui_range(prop, -50.0f, 50.0f, 10, 3);
  RNA_def_property_ui_text(prop, "Y Offset", "Vertical offset from the object origin");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "underline_position", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "ulpos");
  RNA_def_property_range(prop, -0.2f, 0.8f);
  RNA_def_property_ui_text(prop, "Underline Position", "Vertical position of underline");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "underline_height", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "ulheight");
  RNA_def_property_range(prop, 0.0f, 0.8f);
  RNA_def_property_ui_text(prop, "Underline Thickness", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "text_boxes", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "tb", "totbox");
  RNA_def_property_struct_type(prop, "TextBox");
  RNA_def_property_ui_text(prop, "TextBoxes", "");

  prop = RNA_def_property(srna, "active_textbox", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "actbox");
  RNA_def_property_ui_text(prop, "Active Text Box", "");
  RNA_def_property_int_funcs(prop, nullptr, nullptr, "rna_Curve_active_textbox_index_range");

  /* strings */
  prop = RNA_def_property(srna, "family", PROP_STRING, PROP_NONE);
  RNA_def_property_string_maxlength(prop, MAX_ID_NAME - 2);
  RNA_def_property_ui_text(
      prop,
      "Object Font",
      "Use objects as font characters (give font objects a common name "
      "followed by the character they represent, eg. 'family-a', 'family-b', etc, "
      "set this setting to 'family-', and turn on Vertex Instancing)");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "body", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "str");
  RNA_def_property_ui_text(prop, "Body Text", "Content of this text object");
  RNA_def_property_string_funcs(
      prop, "rna_Curve_body_get", "rna_Curve_body_length", "rna_Curve_body_set");
  /* note that originally str did not have a limit! */
  RNA_def_property_string_maxlength(prop, 8192);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "body_format", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "strinfo", "len_char32");
  RNA_def_property_struct_type(prop, "TextCharacterFormat");
  RNA_def_property_ui_text(prop, "Character Info", "Stores the style of each character");

  /* pointers */
  prop = RNA_def_property(srna, "follow_curve", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "textoncurve");
  RNA_def_property_pointer_funcs(prop, nullptr, nullptr, nullptr, "rna_Curve_otherObject_poll");
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_override_flag(prop, PROPOVERRIDE_OVERRIDABLE_LIBRARY);
  RNA_def_property_ui_text(prop, "Text on Curve", "Curve deforming text object");
  RNA_def_property_update(prop, 0, "rna_Curve_update_deps");

  prop = RNA_def_property(srna, "font", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "vfont");
  RNA_def_property_ui_text(prop, "Font", "");
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_override_flag(prop, PROPOVERRIDE_OVERRIDABLE_LIBRARY);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "font_bold", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "vfontb");
  RNA_def_property_ui_text(prop, "Font Bold", "");
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_override_flag(prop, PROPOVERRIDE_OVERRIDABLE_LIBRARY);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "font_italic", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "vfonti");
  RNA_def_property_ui_text(prop, "Font Italic", "");
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_override_flag(prop, PROPOVERRIDE_OVERRIDABLE_LIBRARY);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "font_bold_italic", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "vfontbi");
  RNA_def_property_ui_text(prop, "Font Bold Italic", "");
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_override_flag(prop, PROPOVERRIDE_OVERRIDABLE_LIBRARY);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "edit_format", PROP_POINTER, PROP_NONE);
  RNA_def_property_flag(prop, PROP_NEVER_NULL);
  RNA_def_property_pointer_sdna(prop, nullptr, "curinfo");
  RNA_def_property_ui_text(prop, "Edit Format", "Editing settings character formatting");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* flags */
  prop = RNA_def_property(srna, "use_fast_edit", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_FAST);
  RNA_def_property_ui_text(prop, "Fast Editing", "Don't fill polygons while editing");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "is_select_bold", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_funcs(prop, "rna_TextCurve_is_select_bold_get", nullptr);
  RNA_def_property_ui_text(prop, "Selected Bold", "Whether the selected text is bold");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);

  prop = RNA_def_property(srna, "is_select_italic", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_funcs(prop, "rna_TextCurve_is_select_italic_get", nullptr);
  RNA_def_property_ui_text(prop, "Selected Italic", "Whether the selected text is italics");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);

  prop = RNA_def_property(srna, "is_select_underline", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_funcs(prop, "rna_TextCurve_is_select_underline_get", nullptr);
  RNA_def_property_ui_text(prop, "Selected Underline", "Whether the selected text is underlined");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);

  prop = RNA_def_property(srna, "is_select_smallcaps", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_funcs(prop, "rna_TextCurve_is_select_smallcaps_get", nullptr);
  RNA_def_property_ui_text(prop, "Selected Small Caps", "Whether the selected text is small caps");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);

  prop = RNA_def_property(srna, "has_selection", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_funcs(prop, "rna_TextCurve_has_selection_get", nullptr);
  RNA_def_property_ui_text(prop, "Text Selected", "Whether there is any text selected");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
}

static void rna_def_textbox(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "TextBox", nullptr);
  RNA_def_struct_ui_text(srna, "Text Box", "Text bounding box for layout");

  /* number values */
  prop = RNA_def_property(srna, "x", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "x");
  RNA_def_property_range(prop, -FLT_MAX, FLT_MAX);
  RNA_def_property_ui_range(prop, -50.0f, 50.0f, 10, 3);
  RNA_def_property_ui_text(prop, "TextBox X Offset", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "y", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "y");
  RNA_def_property_range(prop, -FLT_MAX, FLT_MAX);
  RNA_def_property_ui_range(prop, -50.0f, 50.0f, 10, 3);
  RNA_def_property_ui_text(prop, "TextBox Y Offset", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "width", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "w");
  RNA_def_property_range(prop, 0.0f, FLT_MAX);
  RNA_def_property_ui_range(prop, 0.0f, 50.0f, 10, 3);
  RNA_def_property_ui_text(prop, "TextBox Width", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "height", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "h");
  RNA_def_property_range(prop, 0.0f, FLT_MAX);
  RNA_def_property_ui_range(prop, 0.0f, 50.0f, 10, 3);
  RNA_def_property_ui_text(prop, "TextBox Height", "");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  RNA_def_struct_path_func(srna, "rna_TextBox_path");
}

static void rna_def_charinfo(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "TextCharacterFormat", nullptr);
  RNA_def_struct_sdna(srna, "CharInfo");
  RNA_def_struct_ui_text(srna, "Text Character Format", "Text character formatting settings");

  /* flags */
  prop = RNA_def_property(srna, "use_bold", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_CHINFO_BOLD);
  RNA_def_property_ui_text(prop, "Bold", "");
  RNA_def_property_ui_icon(prop, ICON_BOLD, 0);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_italic", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_CHINFO_ITALIC);
  RNA_def_property_ui_text(prop, "Italic", "");
  RNA_def_property_ui_icon(prop, ICON_ITALIC, 0);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_underline", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_CHINFO_UNDERLINE);
  RNA_def_property_ui_text(prop, "Underline", "");
  RNA_def_property_ui_icon(prop, ICON_UNDERLINE, 0);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_small_caps", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_CHINFO_SMALLCAPS);
  RNA_def_property_ui_text(prop, "Small Caps", "");
  RNA_def_property_ui_icon(prop, ICON_SMALL_CAPS, 0);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "material_index", PROP_INT, PROP_UNSIGNED);
  // RNA_def_property_int_sdna(prop, nullptr, "mat_nr");
  RNA_def_property_ui_text(prop, "Material Index", "Material slot index of this character");
  RNA_def_property_int_funcs(prop,
                             "rna_ChariInfo_material_index_get",
                             "rna_ChariInfo_material_index_set",
                             "rna_Curve_material_index_range");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "kerning", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "kern");
  RNA_def_property_ui_text(prop, "Kerning", "Spacing between characters");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");
}

static void rna_def_surface(BlenderRNA *brna)
{
  StructRNA *srna;

  srna = RNA_def_struct(brna, "SurfaceCurve", "Curve");
  RNA_def_struct_sdna(srna, "Curve");
  RNA_def_struct_ui_text(srna, "Surface Curve", "Curve data-block used for storing surfaces");
  RNA_def_struct_ui_icon(srna, ICON_SURFACE_DATA);

  rna_def_nurbs(brna, srna);
}

static void rna_def_text(BlenderRNA *brna)
{
  StructRNA *srna;

  srna = RNA_def_struct(brna, "TextCurve", "Curve");
  RNA_def_struct_sdna(srna, "Curve");
  RNA_def_struct_ui_text(srna, "Text Curve", "Curve data-block used for storing text");
  RNA_def_struct_ui_icon(srna, ICON_FONT_DATA);

  rna_def_font(brna, srna);
  rna_def_nurbs(brna, srna);
}

/* curve.splines[0].points */
static void rna_def_curve_spline_points(BlenderRNA *brna, PropertyRNA *cprop)
{
  StructRNA *srna;
  // PropertyRNA *prop;

  FunctionRNA *func;
  PropertyRNA *parm;

  RNA_def_property_srna(cprop, "SplinePoints");
  srna = RNA_def_struct(brna, "SplinePoints", nullptr);
  RNA_def_struct_sdna(srna, "Nurb");
  RNA_def_struct_ui_text(srna, "Spline Points", "Collection of spline points");

  func = RNA_def_function(srna, "add", "rna_Curve_spline_points_add");
  RNA_def_function_ui_description(func, "Add a number of points to this spline");
  RNA_def_function_flag(func, FUNC_USE_SELF_ID | FUNC_USE_REPORTS);
  parm = RNA_def_int(
      func, "count", 1, 0, INT_MAX, "Number", "Number of points to add to the spline", 0, INT_MAX);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);

#  if 0
  func = RNA_def_function(srna, "remove", "rna_Curve_spline_remove");
  RNA_def_function_ui_description(func, "Remove a spline from a curve");
  RNA_def_function_flag(func, FUNC_USE_REPORTS);
  parm = RNA_def_pointer(func, "spline", "Spline", "", "The spline to remove");
  RNA_def_parameter_flags(parm, PROP_NEVER_NULL, PARM_REQUIRED | PARM_RNAPTR);
  RNA_def_parameter_clear_flags(parm, PROP_THICK_WRAP, 0);
#  endif
}

static void rna_def_curve_spline_bezpoints(BlenderRNA *brna, PropertyRNA *cprop)
{
  StructRNA *srna;
  // PropertyRNA *prop;

  FunctionRNA *func;
  PropertyRNA *parm;

  RNA_def_property_srna(cprop, "SplineBezierPoints");
  srna = RNA_def_struct(brna, "SplineBezierPoints", nullptr);
  RNA_def_struct_sdna(srna, "Nurb");
  RNA_def_struct_ui_text(srna, "Spline Bézier Points", "Collection of spline Bézier points");

  func = RNA_def_function(srna, "add", "rna_Curve_spline_bezpoints_add");
  RNA_def_function_ui_description(func, "Add a number of points to this spline");
  RNA_def_function_flag(func, FUNC_USE_SELF_ID | FUNC_USE_REPORTS);
  parm = RNA_def_int(
      func, "count", 1, 0, INT_MAX, "Number", "Number of points to add to the spline", 0, INT_MAX);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);

#  if 0
  func = RNA_def_function(srna, "remove", "rna_Curve_spline_remove");
  RNA_def_function_ui_description(func, "Remove a spline from a curve");
  RNA_def_function_flag(func, FUNC_USE_REPORTS);
  parm = RNA_def_pointer(func, "spline", "Spline", "", "The spline to remove");
  RNA_def_parameter_flags(parm, PROP_NEVER_NULL, PARM_REQUIRED | PARM_RNAPTR);
  RNA_def_parameter_clear_flags(parm, PROP_THICK_WRAP, 0);
#  endif
}

/* curve.splines */
static void rna_def_curve_splines(BlenderRNA *brna, PropertyRNA *cprop)
{
  StructRNA *srna;
  PropertyRNA *prop;

  FunctionRNA *func;
  PropertyRNA *parm;

  RNA_def_property_srna(cprop, "CurveSplines");
  srna = RNA_def_struct(brna, "CurveSplines", nullptr);
  RNA_def_struct_sdna(srna, "Curve");
  RNA_def_struct_ui_text(srna, "Curve Splines", "Collection of curve splines");

  func = RNA_def_function(srna, "new", "rna_Curve_spline_new");
  RNA_def_function_ui_description(func, "Add a new spline to the curve");
  parm = RNA_def_enum(func, "type", curve_type_items, CU_POLY, "", "type for the new spline");
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  parm = RNA_def_pointer(func, "spline", "Spline", "", "The newly created spline");
  RNA_def_parameter_flags(parm, PROP_NEVER_NULL, ParameterFlag(0));
  RNA_def_function_return(func, parm);

  func = RNA_def_function(srna, "remove", "rna_Curve_spline_remove");
  RNA_def_function_ui_description(func, "Remove a spline from a curve");
  RNA_def_function_flag(func, FUNC_USE_REPORTS);
  parm = RNA_def_pointer(func, "spline", "Spline", "", "The spline to remove");
  RNA_def_parameter_flags(parm, PROP_NEVER_NULL, PARM_REQUIRED | PARM_RNAPTR);
  RNA_def_parameter_clear_flags(parm, PROP_THICK_WRAP, ParameterFlag(0));

  func = RNA_def_function(srna, "clear", "rna_Curve_spline_clear");
  RNA_def_function_ui_description(func, "Remove all splines from a curve");

  prop = RNA_def_property(srna, "active", PROP_POINTER, PROP_NONE);
  RNA_def_property_struct_type(prop, "Spline");
  RNA_def_property_pointer_funcs(
      prop, "rna_Curve_active_spline_get", "rna_Curve_active_spline_set", nullptr, nullptr);
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Active Spline", "Active curve spline");
}

/* --- Trim (NurbTrim) RNA definition and Spline.trims API --- */
#  ifndef RNA_RUNTIME
static const EnumPropertyItem rna_enum_trim_type_items[] = {
    {CU_TRIM_INTERIOR, "SUB", 0, "Subtract", "Subtract area from surface (hole)"},
    {CU_TRIM_EXTERIOR, "AND", 0, "Intersect", "Keep area inside the curve (exterior)"},
    {CU_TRIM_ISLAND, "ADD", 0, "Add", "Add isolated island area"},
    {0, nullptr, 0, nullptr, nullptr},
};

static void rna_def_trim(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "Trim", nullptr);
  RNA_def_struct_sdna(srna, "NurbTrim");
  RNA_def_struct_ui_text(srna, "Trim", "Trim boundary for NURBS surface in UV space");

  prop = RNA_def_property(srna, "type", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_items(prop, rna_enum_trim_type_items);
  RNA_def_property_ui_text(prop, "Type", "Trim type");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "curves", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "nurb_list", nullptr);
  RNA_def_property_struct_type(prop, "Spline");
  RNA_def_property_ui_text(prop, "Curves", "Trim boundary curves (in UV)");
}

/* curve.splines[0].trims */
static void rna_def_curve_spline_trims(BlenderRNA *brna, PropertyRNA *cprop)
{
  StructRNA *srna;
  FunctionRNA *func;
  PropertyRNA *parm;

  RNA_def_property_srna(cprop, "SplineTrims");
  srna = RNA_def_struct(brna, "SplineTrims", nullptr);
  RNA_def_struct_sdna(srna, "Nurb");
  RNA_def_struct_ui_text(srna, "Spline Trims", "Trim curves for this spline (surface only)");

  func = RNA_def_function(srna, "new", "rna_Nurb_trim_new");
  RNA_def_function_flag(func, FUNC_USE_SELF_ID);
  RNA_def_function_ui_description(func, "Add a new trim entry");
  RNA_def_enum(func, "type", rna_enum_trim_type_items, CU_TRIM_INTERIOR, "Type", "");
  parm = RNA_def_pointer(func, "trim", "Trim", "", "Newly created trim");
  RNA_def_function_return(func, parm);

  func = RNA_def_function(srna, "remove", "rna_Nurb_trim_remove");
  RNA_def_function_flag(func, FUNC_USE_SELF_ID | FUNC_USE_REPORTS);
  RNA_def_function_ui_description(func, "Remove a trim entry");
  parm = RNA_def_pointer(func, "trim", "Trim", "", "The trim to remove");
  RNA_def_parameter_flags(parm, PROP_NEVER_NULL, PARM_REQUIRED | PARM_RNAPTR);
  RNA_def_parameter_clear_flags(parm, PROP_THICK_WRAP, ParameterFlag(0));
}
#  endif

static void rna_def_curve_history_lists(BlenderRNA *brna, StructRNA *srna);

static void rna_def_curve(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  static const EnumPropertyItem curve_twist_mode_items[] = {
      {CU_TWIST_Z_UP,
       "Z_UP",
       0,
       "Z-Up",
       "Use Z-Up axis to calculate the curve twist at each point"},
      {CU_TWIST_MINIMUM, "MINIMUM", 0, "Minimum", "Use the least twist over the entire curve"},
      {CU_TWIST_TANGENT, "TANGENT", 0, "Tangent", "Use the tangent to calculate twist"},
      {0, nullptr, 0, nullptr, nullptr},
  };

  static const EnumPropertyItem curve_axis_items[] = {
      {0, "2D", 0, "2D", "Clamp the Z axis of the curve"},
      {CU_3D,
       "3D",
       0,
       "3D",
       "Allow editing on the Z axis of this curve, also allows tilt and curve radius to be used"},
      {0, nullptr, 0, nullptr, nullptr},
  };

  static const EnumPropertyItem bevfac_mapping_items[] = {
      {CU_BEVFAC_MAP_RESOLU,
       "RESOLUTION",
       0,
       "Resolution",
       "Map the geometry factor to the number of subdivisions of a spline (U resolution)"},
      {CU_BEVFAC_MAP_SEGMENT,
       "SEGMENTS",
       0,
       "Segments",
       "Map the geometry factor to the length of a segment and to the number of subdivisions of a "
       "segment"},
      {CU_BEVFAC_MAP_SPLINE,
       "SPLINE",
       0,
       "Spline",
       "Map the geometry factor to the length of a spline"},
      {0, nullptr, 0, nullptr, nullptr},
  };

  static const EnumPropertyItem bevel_mode_items[] = {
      {CU_BEV_MODE_ROUND,
       "ROUND",
       0,
       "Round",
       "Use circle for the section of the curve's bevel geometry"},
      {CU_BEV_MODE_OBJECT,
       "OBJECT",
       0,
       "Object",
       "Use an object for the section of the curve's bevel geometry segment"},
      {CU_BEV_MODE_CURVE_PROFILE,
       "PROFILE",
       0,
       "Profile",
       "Use a custom profile for each quarter of curve's bevel geometry"},
      {0, nullptr, 0, nullptr, nullptr},
  };

  static const EnumPropertyItem curve_taper_radius_mode_items[] = {
      {CU_TAPER_RADIUS_OVERRIDE,
       "OVERRIDE",
       0,
       "Override",
       "Override the radius of the spline point with the taper radius"},
      {CU_TAPER_RADIUS_MULTIPLY,
       "MULTIPLY",
       0,
       "Multiply",
       "Multiply the radius of the spline point by the taper radius"},
      {CU_TAPER_RADIUS_ADD,
       "ADD",
       0,
       "Add",
       "Add the radius of the bevel point to the taper radius"},
      {0, nullptr, 0, nullptr, nullptr},
  };

  srna = RNA_def_struct(brna, "Curve", "ID");
  RNA_def_struct_ui_text(srna, "Curve", "Curve data-block storing curves, splines and NURBS");
  RNA_def_struct_ui_icon(srna, ICON_CURVE_DATA);
  RNA_def_struct_refine_func(srna, "rna_Curve_refine");

  prop = RNA_def_property(srna, "shape_keys", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "key");
  RNA_def_property_override_flag(prop, PROPOVERRIDE_OVERRIDABLE_LIBRARY);
  RNA_def_property_clear_flag(prop, PROP_PTR_NO_OWNERSHIP);
  RNA_def_property_ui_text(prop, "Shape Keys", "");

  prop = RNA_def_property(srna, "splines", PROP_COLLECTION, PROP_NONE);
#  if 0
  RNA_def_property_collection_sdna(prop, nullptr, "nurb", nullptr);
#  else
  /* this way we get editmode nurbs too, keyframe in editmode */
  RNA_def_property_collection_funcs(prop,
                                    "rna_Curve_splines_begin",
                                    "rna_iterator_listbase_next",
                                    "rna_iterator_listbase_end",
                                    "rna_iterator_listbase_get",
                                    nullptr,
                                    nullptr,
                                    nullptr,
                                    nullptr);
#  endif
  RNA_def_property_struct_type(prop, "Spline");
  RNA_def_property_ui_text(prop, "Splines", "Collection of splines in this curve data object");
  rna_def_curve_splines(brna, prop);

  rna_def_path(brna, srna);

  prop = RNA_def_property(srna, "bevel_mode", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "bevel_mode");
  RNA_def_property_enum_items(prop, bevel_mode_items);
  RNA_def_property_ui_text(
      prop, "Bevel Mode", "Determine how to build the curve's bevel geometry");
  RNA_def_property_enum_funcs(prop, nullptr, "rna_Curve_bevel_mode_set", nullptr);
  /* Use this update function so the curve profile is properly initialized when
   * switching back to "Profile" mode after changing the resolution. */
  RNA_def_property_update(prop, 0, "rna_Curve_bevel_resolution_update");

  prop = RNA_def_property(srna, "bevel_profile", PROP_POINTER, PROP_NONE);
  RNA_def_property_struct_type(prop, "CurveProfile");
  RNA_def_property_pointer_sdna(prop, nullptr, "bevel_profile");
  RNA_def_property_ui_text(prop, "Custom Profile Path", "The path for the curve's custom profile");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* Number values */
  prop = RNA_def_property(srna, "bevel_resolution", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "bevresol");
  RNA_def_property_range(prop, 0, 32);
  RNA_def_property_ui_range(prop, 0, 32, 1.0, -1);
  RNA_def_property_ui_text(
      prop, "Bevel Resolution", "The number of segments in each quarter-circle of the bevel");
  RNA_def_property_update(prop, 0, "rna_Curve_bevel_resolution_update");

  prop = RNA_def_property(srna, "offset", PROP_FLOAT, PROP_NONE | PROP_UNIT_LENGTH);
  RNA_def_property_float_sdna(prop, nullptr, "offset");
  RNA_def_property_ui_range(prop, -1.0, 1.0, 0.1, 3);
  RNA_def_property_float_funcs(prop, "rna_Curve_offset_get", "rna_Curve_offset_set", nullptr);
  RNA_def_property_ui_text(prop, "Offset", "Distance to move the curve parallel to its normals");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "extrude", PROP_FLOAT, PROP_NONE | PROP_UNIT_LENGTH);
  RNA_def_property_float_sdna(prop, nullptr, "extrude");
  RNA_def_property_ui_range(prop, 0, 100.0, 0.1, 3);
  RNA_def_property_range(prop, 0.0, FLT_MAX);
  RNA_def_property_ui_text(prop,
                           "Extrude",
                           "Length of the depth added in the local Z direction along the curve, "
                           "perpendicular to its normals");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "bevel_depth", PROP_FLOAT, PROP_NONE | PROP_UNIT_LENGTH);
  RNA_def_property_float_sdna(prop, nullptr, "bevel_radius");
  RNA_def_property_ui_range(prop, 0, 100.0, 0.1, 3);
  RNA_def_property_ui_text(
      prop, "Bevel Depth", "Radius of the bevel geometry, not including extrusion");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "resolution_u", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "resolu");
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_range(prop, 1, 1024);
  RNA_def_property_ui_range(prop, 1, 64, 1, -1);
  RNA_def_property_ui_text(
      prop,
      "Resolution U",
      "Number of computed points in the U direction between every pair of control points");
  RNA_def_property_update(prop, 0, "rna_Curve_resolution_u_update_data");

  static const EnumPropertyItem tess_mode_items[] = {
      {CU_TESS_AUTO,
       "AUTO",
       0,
       "Auto",
       "Degree-1 hits knots. Higher-order curves use even steps from the first knot"},
      {CU_TESS_KNOT, "KNOT", 0, "Knot", "Place a sample on every span knot"},
      {CU_TESS_UNIFORM,
       "UNIFORM",
       0,
       "Uniform",
       "Even parameter steps starting at the first knot"},
      {CU_TESS_MIDPOINT,
       "MIDPOINT",
       0,
       "Midpoint",
       "Shift higher-order cyclic samples by half a step. Degree-1 curves still hit knots"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  prop = RNA_def_property(srna, "tess_mode", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "tess_mode");
  RNA_def_property_enum_items(prop, tess_mode_items);
  RNA_def_property_ui_text(
      prop,
      "Sampling",
      "Where evaluated curve samples sit. Degree-1 profiles always include corners");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "resolution_v", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "resolv");
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_ui_range(prop, 1, 64, 1, -1);
  RNA_def_property_range(prop, 1, 1024);
  RNA_def_property_ui_text(
      prop,
      "Resolution V",
      "The number of computed points in the V direction between every pair of control points");
  RNA_def_property_update(prop, 0, "rna_Curve_resolution_v_update_data");

  prop = RNA_def_property(srna, "render_resolution_u", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "resolu_ren");
  RNA_def_property_range(prop, 0, 1024);
  RNA_def_property_ui_range(prop, 0, 64, 1, -1);
  RNA_def_property_ui_text(
      prop,
      "Render Resolution U",
      "Surface resolution in U direction used while rendering (zero uses preview resolution)");

  prop = RNA_def_property(srna, "render_resolution_v", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "resolv_ren");
  RNA_def_property_ui_range(prop, 0, 64, 1, -1);
  RNA_def_property_range(prop, 0, 1024);
  RNA_def_property_ui_text(
      prop,
      "Render Resolution V",
      "Surface resolution in V direction used while rendering (zero uses preview resolution)");

  prop = RNA_def_property(srna, "eval_time", PROP_FLOAT, PROP_TIME);
  RNA_def_property_float_sdna(prop, nullptr, "ctime");
  RNA_def_property_ui_text(
      prop,
      "Evaluation Time",
      "Parametric position along the length of the curve that Objects 'following' it should be "
      "at (position is evaluated by dividing by the 'Path Length' value)");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* pointers */
  prop = RNA_def_property(srna, "bevel_object", PROP_POINTER, PROP_NONE);
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_pointer_sdna(prop, nullptr, "bevobj");
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_override_flag(prop, PROPOVERRIDE_OVERRIDABLE_LIBRARY);
  RNA_def_property_ui_text(
      prop, "Bevel Object", "The name of the Curve object that defines the bevel shape");
  RNA_def_property_update(prop, 0, "rna_Curve_update_deps");
  RNA_def_property_pointer_funcs(prop,
                                 "rna_Curve_bevelObject_get",
                                 "rna_Curve_bevelObject_set",
                                 nullptr,
                                 "rna_Curve_otherObject_poll");

  prop = RNA_def_property(srna, "taper_object", PROP_POINTER, PROP_NONE);
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_pointer_sdna(prop, nullptr, "taperobj");
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_override_flag(prop, PROPOVERRIDE_OVERRIDABLE_LIBRARY);
  RNA_def_property_ui_text(
      prop, "Taper Object", "Curve object name that defines the taper (width)");
  RNA_def_property_update(prop, 0, "rna_Curve_update_deps");
  RNA_def_property_pointer_funcs(prop,
                                 "rna_Curve_taperObject_get",
                                 "rna_Curve_taperObject_set",
                                 nullptr,
                                 "rna_Curve_otherObject_poll");

  /* Flags */

  prop = RNA_def_property(srna, "dimensions", PROP_ENUM, PROP_NONE); /* as an enum */
  RNA_def_property_enum_bitflag_sdna(prop, nullptr, "flag");
  RNA_def_property_enum_items(prop, curve_axis_items);
  RNA_def_property_enum_funcs(prop, nullptr, "rna_Curve_dimension_set", nullptr);
  RNA_def_property_ui_text(prop, "Dimensions", "Select 2D or 3D curve type");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "fill_mode", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_bitflag_sdna(prop, nullptr, "flag");
  RNA_def_property_enum_items(prop, curve3d_fill_mode_items);
  RNA_def_property_enum_funcs(prop, nullptr, nullptr, "rna_Curve_fill_mode_itemf");
  RNA_def_property_ui_text(prop, "Fill Mode", "Mode of filling curve");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "fill_solver", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "fill_solver");
  RNA_def_property_enum_items(prop, fill_solver_items);
  RNA_def_property_ui_text(prop, "Fill Solver", "Triangulation solver for filling 2D curves");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "fill_rule", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "fill_rule");
  RNA_def_property_enum_items(prop, fill_rule_items);
  RNA_def_property_ui_text(prop, "Fill Rule", "Fill rule for Delaunay fill solver");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "twist_mode", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "twist_mode");
  RNA_def_property_enum_items(prop, curve_twist_mode_items);
  RNA_def_property_ui_text(prop, "Twist Method", "The type of tilt calculation for 3D Curves");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "taper_radius_mode", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "taper_radius_mode");
  RNA_def_property_enum_items(prop, curve_taper_radius_mode_items);
  RNA_def_property_ui_text(prop,
                           "Taper Radius",
                           "Determine how the effective radius of the spline point is computed "
                           "when a taper object is specified");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "bevel_factor_mapping_start", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "bevfac1_mapping");
  RNA_def_property_enum_items(prop, bevfac_mapping_items);
  RNA_def_property_ui_text(
      prop, "Start Mapping Type", "Determine how the geometry start factor is mapped to a spline");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "bevel_factor_mapping_end", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "bevfac2_mapping");
  RNA_def_property_enum_items(prop, bevfac_mapping_items);
  RNA_def_property_ui_text(
      prop, "End Mapping Type", "Determine how the geometry end factor is mapped to a spline");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* XXX: would be nice to have a better way to do this, only add for testing. */
  prop = RNA_def_property(srna, "twist_smooth", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "twist_smooth");
  RNA_def_property_ui_range(prop, 0, 100.0, 1, 2);
  RNA_def_property_ui_text(prop, "Twist Smooth", "Smoothing iteration for tangents");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_fill_caps", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_FILL_CAPS);
  RNA_def_property_ui_text(prop, "Fill Caps", "Fill caps for beveled curves");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_map_taper", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_MAP_TAPER);
  RNA_def_property_ui_text(
      prop, "Map Taper", "Map effect of the taper object to the beveled part of the curve");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* texture space */
  prop = RNA_def_property(srna, "use_auto_texspace", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "texspace_flag", CU_TEXSPACE_FLAG_AUTO);
  RNA_def_property_ui_text(
      prop,
      "Auto Texture Space",
      "Adjust active object's texture space automatically when transforming object");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_texspace_set");

  prop = RNA_def_property(srna, "texspace_location", PROP_FLOAT, PROP_TRANSLATION);
  RNA_def_property_array(prop, 3);
  RNA_def_property_ui_text(prop, "Texture Space Location", "");
  RNA_def_property_ui_range(prop, -FLT_MAX, FLT_MAX, 1, RNA_TRANSLATION_PREC_DEFAULT);
  RNA_def_property_editable_func(prop, "rna_Curve_texspace_editable");
  RNA_def_property_float_funcs(
      prop, "rna_Curve_texspace_location_get", "rna_Curve_texspace_location_set", nullptr);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "texspace_size", PROP_FLOAT, PROP_XYZ);
  RNA_def_property_array(prop, 3);
  RNA_def_property_flag(prop, PROP_PROPORTIONAL);
  RNA_def_property_ui_text(prop, "Texture Space Size", "");
  RNA_def_property_editable_func(prop, "rna_Curve_texspace_editable");
  RNA_def_property_float_funcs(
      prop, "rna_Curve_texspace_size_get", "rna_Curve_texspace_size_set", nullptr);
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* materials */
  prop = RNA_def_property(srna, "materials", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "mat", "totcol");
  RNA_def_property_struct_type(prop, "Material");
  RNA_def_property_ui_text(prop, "Materials", "");
  RNA_def_property_srna(prop, "IDMaterials"); /* see rna_ID.cc */
  RNA_def_property_collection_funcs(prop,
                                    nullptr,
                                    nullptr,
                                    nullptr,
                                    nullptr,
                                    nullptr,
                                    nullptr,
                                    nullptr,
                                    "rna_IDMaterials_assign_int");

  prop = RNA_def_property(srna, "bevel_factor_start", PROP_FLOAT, PROP_FACTOR);
  RNA_def_property_float_sdna(prop, nullptr, "bevfac1");
  RNA_def_property_range(prop, 0, 1.0);
  RNA_def_property_ui_text(prop,
                           "Geometry Start Factor",
                           "Define where along the spline the curve geometry starts (0 for the "
                           "beginning, 1 for the end)");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "bevel_factor_end", PROP_FLOAT, PROP_FACTOR);
  RNA_def_property_float_sdna(prop, nullptr, "bevfac2");
  RNA_def_property_range(prop, 0, 1.0);
  RNA_def_property_ui_text(prop,
                           "Geometry End Factor",
                           "Define where along the spline the curve geometry ends (0 for the "
                           "beginning, 1 for the end)");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "is_editmode", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_funcs(prop, "rna_Curve_is_editmode_get", nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Is Editmode", "True when used in editmode");

  rna_def_animdata_common(srna);
  rna_def_curve_history_lists(brna, srna);

  RNA_api_curve(srna);
}

static void rna_def_curve_nurb(BlenderRNA *brna)
{
  static const EnumPropertyItem spline_interpolation_items[] = {
      {KEY_LINEAR, "LINEAR", 0, "Linear", ""},
      {KEY_CARDINAL, "CARDINAL", 0, "Cardinal", ""},
      {KEY_BSPLINE, "BSPLINE", 0, "BSpline", ""},
      /* TODO: define somewhere, not one of BEZT_IPO_*. */
      {KEY_CU_EASE, "EASE", 0, "Ease", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };

  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "Spline", nullptr);
  RNA_def_struct_sdna(srna, "Nurb");
  RNA_def_struct_ui_text(
      srna,
      "Spline",
      "Element of a curve, either NURBS, Bézier or Polyline or a character with text objects");

  prop = RNA_def_property(srna, "points", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "bp", nullptr);
  RNA_def_property_struct_type(prop, "SplinePoint");
  RNA_def_property_collection_funcs(prop,
                                    "rna_BPoint_array_begin",
                                    "rna_iterator_array_next",
                                    "rna_iterator_array_end",
                                    "rna_iterator_array_get",
                                    "rna_Nurb_length",
                                    nullptr,
                                    nullptr,
                                    nullptr);
  RNA_def_property_ui_text(
      prop, "Points", "Collection of points that make up this poly or nurbs spline");
  rna_def_curve_spline_points(brna, prop);

  prop = RNA_def_property(srna, "bezier_points", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_struct_type(prop, "BezierSplinePoint");
  RNA_def_property_collection_sdna(prop, nullptr, "bezt", "pntsu");
  RNA_def_property_ui_text(prop, "Bézier Points", "Collection of points for Bézier curves only");
  rna_def_curve_spline_bezpoints(brna, prop);

  prop = RNA_def_property(srna, "tilt_interpolation", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "tilt_interp");
  RNA_def_property_enum_items(prop, spline_interpolation_items);
  RNA_def_property_ui_text(
      prop, "Tilt Interpolation", "The type of tilt interpolation for 3D, Bézier curves");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "radius_interpolation", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "radius_interp");
  RNA_def_property_enum_items(prop, spline_interpolation_items);
  RNA_def_property_ui_text(
      prop, "Radius Interpolation", "The type of radius interpolation for Bézier curves");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "type", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_items(prop, curve_type_items);
  RNA_def_property_enum_funcs(prop, nullptr, "rna_Nurb_type_set", nullptr);
  RNA_def_property_ui_text(prop, "Type", "The interpolation type for this curve element");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "point_count_u", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE); /* Editing this needs knot recalc. */
  RNA_def_property_int_sdna(prop, nullptr, "pntsu");
  RNA_def_property_ui_text(
      prop, "Points U", "Total number points for the curve or surface in the U direction");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "point_count_v", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE); /* Editing this needs knot recalc. */
  RNA_def_property_int_sdna(prop, nullptr, "pntsv");
  RNA_def_property_ui_text(
      prop, "Points V", "Total number points for the surface on the V direction");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "order_u", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "orderu");
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_range(prop, 2, 64);
  RNA_def_property_ui_range(prop, 2, 6, 1, -1);
  RNA_def_property_ui_text(prop,
                           "Order U",
                           "NURBS order in the U direction. Higher values make each point "
                           "influence a greater area, but have worse performance.");
  RNA_def_property_update(prop, 0, "rna_Nurb_update_knot_u");

  prop = RNA_def_property(srna, "order_v", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "orderv");
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_range(prop, 2, 64);
  RNA_def_property_ui_range(prop, 2, 6, 1, -1);
  RNA_def_property_ui_text(prop,
                           "Order V",
                           "NURBS order in the V direction. Higher values make each point "
                           "influence a greater area, but have worse performance.");
  RNA_def_property_update(prop, 0, "rna_Nurb_update_knot_v");

  prop = RNA_def_property(srna, "resolution_u", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "resolu");
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_range(prop, 1, 1024);
  RNA_def_property_ui_range(prop, 1, 64, 1, -1);
  RNA_def_property_ui_text(prop, "Resolution U", "Curve or Surface subdivisions per segment");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "resolution_v", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "resolv");
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_range(prop, 1, 1024);
  RNA_def_property_ui_range(prop, 1, 64, 1, -1);
  RNA_def_property_ui_text(prop, "Resolution V", "Surface subdivisions per segment");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "use_cyclic_u", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flagu", CU_NURB_CYCLIC);
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_ui_text(
      prop, "Cyclic U", "Make this curve or surface a closed loop in the U direction");
  RNA_def_property_update(prop, 0, "rna_Nurb_update_cyclic_u");

  prop = RNA_def_property(srna, "use_cyclic_v", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flagv", CU_NURB_CYCLIC);
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_ui_text(prop, "Cyclic V", "Make this surface a closed loop in the V direction");
  RNA_def_property_update(prop, 0, "rna_Nurb_update_cyclic_v");

  prop = RNA_def_property(srna, "use_endpoint_u", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flagu", CU_NURB_ENDPOINT);
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_ui_text(
      prop,
      "Endpoint U",
      "Make this nurbs curve or surface meet the endpoints in the U direction");
  RNA_def_property_update(prop, 0, "rna_Nurb_update_knot_u");

  prop = RNA_def_property(srna, "use_endpoint_v", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flagv", CU_NURB_ENDPOINT);
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_ui_text(
      prop, "Endpoint V", "Make this nurbs surface meet the endpoints in the V direction");
  RNA_def_property_update(prop, 0, "rna_Nurb_update_knot_v");

  prop = RNA_def_property(srna, "use_bezier_u", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flagu", CU_NURB_BEZIER);
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_ui_text(
      prop,
      "Bézier U",
      "Make this nurbs curve or surface act like a Bézier spline in the U direction");
  RNA_def_property_update(prop, 0, "rna_Nurb_update_knot_u");

  prop = RNA_def_property(srna, "use_bezier_v", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flagv", CU_NURB_BEZIER);
  RNA_def_property_clear_flag(prop, PROP_ANIMATABLE);
  RNA_def_property_ui_text(
      prop, "Bézier V", "Make this nurbs surface act like a Bézier spline in the V direction");
  RNA_def_property_update(prop, 0, "rna_Nurb_update_knot_v");

  prop = RNA_def_property(srna, "use_smooth", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SMOOTH);
  RNA_def_property_ui_text(prop, "Smooth", "Smooth the normals of the surface or beveled curve");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "is_face_reversed", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_NURB_FACE_REVERSED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Face Reversed", "The sheet face on this surface points against the surface normal");

  prop = RNA_def_property(srna, "hide", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "hide", 1);
  RNA_def_property_ui_text(prop, "Hide", "Hide this curve in Edit mode");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "material_index", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "mat_nr");
  RNA_def_property_ui_text(prop, "Material Index", "Material slot index of this curve");
  RNA_def_property_int_funcs(prop, nullptr, nullptr, "rna_Curve_material_index_range");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "character_index", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "charidx");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE); /* Editing this needs knot recalc. */
  RNA_def_property_ui_text(prop,
                           "Character Index",
                           "Location of this character in the text data (only for text curves)");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* Trims collection for NURBS surfaces. */
  prop = RNA_def_property(srna, "trims", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "trims", nullptr);
  RNA_def_property_struct_type(prop, "Trim");
  RNA_def_property_ui_text(prop, "Trims", "Trimming boundaries for this NURBS surface");
  RNA_def_property_collection_funcs(prop,
                                    "rna_Nurb_trims_begin",
                                    "rna_iterator_listbase_next",
                                    "rna_iterator_listbase_end",
                                    "rna_iterator_listbase_get",
                                    "rna_Nurb_trims_length",
                                    nullptr,
                                    nullptr,
                                    nullptr);
  rna_def_curve_spline_trims(brna, prop);

  RNA_def_struct_path_func(srna, "rna_Curve_spline_path");

  RNA_api_curve_nurb(srna);
}

static void rna_def_shared_edge(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "CurveSharedEdge", nullptr);
  RNA_def_struct_sdna(srna, "CurveSharedEdge");
  RNA_def_struct_ui_text(srna, "Shared Edge", "Edge recorded between two NURBS surfaces");

  prop = RNA_def_property(srna, "name", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "name");
  RNA_def_property_ui_text(prop, "Name", "");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "edge_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "edge_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Edge ID", "Stable identity of this shared edge");

  prop = RNA_def_property(srna, "radius", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "radius");
  RNA_def_property_range(prop, 0.0f, 1.0e4f);
  RNA_def_property_ui_range(prop, 0.0f, 10.0f, 0.01f, 4);
  RNA_def_property_float_funcs(prop, nullptr, "rna_CurveSharedEdge_radius_set", nullptr);
  RNA_def_property_ui_text(prop, "Radius", "Fillet radius stored on this edge");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "selected", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_funcs(
      prop, "rna_CurveSharedEdge_select_get", "rna_CurveSharedEdge_select_set");
  RNA_def_property_ui_text(prop, "Selected", "Fillet and boolean use the selected edge");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
}

static void rna_def_hist_input(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "CurveHistInput", nullptr);
  RNA_def_struct_sdna(srna, "CurveHistInput");
  RNA_def_struct_ui_text(srna, "History Input", "Object used by one construction step");

  prop = RNA_def_property(srna, "object", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "ob");
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Object", "Input object. Not editable from the history list");

  prop = RNA_def_property(srna, "continuity", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "continuity");
  RNA_def_property_range(prop, 0, 15);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop,
      "Continuity",
      "Patch fill: G0 to G2 at this input's edge. Sheet patch: the level in the low two bits, "
      "then the edge's own non-G1 (4) and non-G2 (8) marks");

  prop = RNA_def_property(srna, "nu_index", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "nu_index");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop,
      "Curve Index",
      "Which curve of the object, as recorded; for a sheet patch, an edge or face id");

  prop = RNA_def_property(srna, "role", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "role");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Role", "Sheet patch: 0 an edge of the hole, 1 a face the patch made");
}

static const EnumPropertyItem rna_enum_surface_role_items[] = {
    {CU_SURF_ROLE_UNSET, "UNSET", 0, "Unset", "Measured, never judged"},
    {CU_SURF_ROLE_MAIN, "MAIN", 0, "Main Surface", "A body panel. Asks for G2 across its seams"},
    {CU_SURF_ROLE_BLEND, "BLEND", 0, "Transition", "A transition between panels. G2"},
    {CU_SURF_ROLE_HIGHLIGHT, "HIGHLIGHT", 0, "Highlight", "A highlight band. G3"},
    {CU_SURF_ROLE_FILLET, "FILLET", 0, "Fillet", "A rolling fillet. G1"},
    {CU_SURF_ROLE_FLANGE, "FLANGE", 0, "Flange", "A flange: the fold at its edge is meant. G0"},
    {0, nullptr, 0, nullptr, nullptr},
};

static void rna_def_hist_step(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;

  srna = RNA_def_struct(brna, "CurveHistArrayInstance", nullptr);
  RNA_def_struct_sdna(srna, "CurveHistArrayInstance");
  RNA_def_struct_ui_text(srna, "Array Instance", "One stable instance in a body array");
  prop = RNA_def_property(srna, "index", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "index");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Index", "Stable layout index; zero is the seed");
  prop = RNA_def_property(srna, "object", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "object");
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Object", "Generated independent body object, if present");
  prop = RNA_def_property(srna, "suppressed", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_ARRAY_INSTANCE_SUPPRESSED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Suppressed", "This instance is not generated during replay");

  static const EnumPropertyItem type_items[] = {
      {CU_HIST_LOFT, "LOFT", 0, "Loft", ""},
      {CU_HIST_SWEEP, "SWEEP", 0, "Sweep", ""},
      {CU_HIST_FILLET, "FILLET", 0, "Fillet", ""},
      {CU_HIST_BOOLEAN, "BOOLEAN", 0, "Boolean", ""},
      {CU_HIST_TRIM, "TRIM", 0, "Trim", ""},
      {CU_HIST_EXTRUDE, "EXTRUDE", 0, "Extrude", ""},
      {CU_HIST_REVOLVE, "REVOLVE", 0, "Revolve", ""},
      {CU_HIST_PATCH, "PATCH", 0, "Patch", ""},
      {CU_HIST_MATCH, "MATCH", 0, "Match", ""},
      {CU_HIST_BLEND, "BLEND", 0, "Blend", ""},
      {CU_HIST_SHEET_PATCH, "SHEET_PATCH", 0, "Sheet Patch", ""},
      {CU_HIST_FLANGE, "FLANGE", 0, "Flange", ""},
      {CU_HIST_HEM, "HEM", 0, "Hem", ""},
      {CU_HIST_GAP, "GAP", 0, "Gap", ""},
      {CU_HIST_SHEET_BOOLEAN, "SHEET_BOOLEAN", 0, "Sheet Boolean", ""},
      {CU_HIST_SHEET_FILLET, "SHEET_FILLET", 0, "Sheet Fillet", ""},
      {CU_HIST_SHEET_OFFSET_FACE, "SHEET_OFFSET_FACE", 0, "Sheet Offset Face", ""},
      {CU_HIST_SHEET_PULL, "SHEET_PULL", 0, "Sheet Pull", ""},
      {CU_HIST_SHEET_THICKEN, "SHEET_THICKEN", 0, "Sheet Thicken", ""},
      {CU_HIST_SHEET_FEATURE, "SHEET_FEATURE", 0, "Sheet Feature", ""},
      {CU_HIST_SHEET_DELETE_FACE, "SHEET_DELETE_FACE", 0, "Sheet Delete Face", ""},
      {CU_HIST_SHEET_DRAFT, "SHEET_DRAFT", 0, "Sheet Draft", ""},
      {CU_HIST_SHEET_MIRROR, "SHEET_MIRROR", 0, "Sheet Mirror", ""},
      {CU_HIST_SHEET_EXTEND, "SHEET_EXTEND", 0, "Sheet Extend", ""},
      {CU_HIST_SHEET_STONES, "SHEET_STONES", 0, "Sheet Stones", ""},
      {CU_HIST_SHEET_WRAP, "SHEET_WRAP", 0, "Sheet Wrap", ""},
      {CU_HIST_SHEET_RING, "SHEET_RING", 0, "Sheet Ring", ""},
      {CU_HIST_SHEET_FLOW, "SHEET_FLOW", 0, "Sheet Flow", ""},
      {CU_HIST_SHEET_PILLOW, "SHEET_PILLOW", 0, "Sheet Pillow", ""},
      {CU_HIST_SHEET_FADE, "SHEET_FADE", 0, "Sheet Fade", ""},
      {CU_HIST_TPMS_RECONSTRUCT, "TPMS_RECONSTRUCT", 0, "TPMS NURBS Reconstruction", ""},
      {CU_HIST_SHEET_IMPRINT, "SHEET_IMPRINT", 0, "Sheet Imprint", ""},
      {CU_HIST_SHEET_PLANAR, "SHEET_PLANAR", 0, "Planar Sheet", ""},
      {CU_HIST_SHEET_TOPOLOGY, "SHEET_TOPOLOGY", 0, "Sheet Topology", ""},
      {CU_HIST_BIRAIL, "BIRAIL", 0, "Birail", ""},
      {CU_HIST_TRIRAIL, "TRIRAIL", 0, "Trirail", ""},
      {CU_HIST_PIPE, "PIPE", 0, "Pipe", ""},
      {CU_HIST_SQUARE, "SQUARE", 0, "Square", ""},
      {CU_HIST_XNURBS, "XNURBS", 0, "XNurbs", ""},
      {CU_HIST_CONSTRAINED, "CONSTRAINED", 0, "Constrained", ""},
      {CU_HIST_CORNER_PATCH, "CORNER_PATCH", 0, "CornerPatch", ""},
      {CU_HIST_CENTER_FILL, "CENTER_FILL", 0, "CenterFill", ""},
      {CU_HIST_OFFSET_SURFACE, "OFFSET_SURFACE", 0, "OffsetSurface", ""},
      {CU_HIST_FIT_MESH, "FIT_MESH", 0, "FitMesh", ""},
      {CU_HIST_PLANAR_CURVES, "PLANAR_CURVES", 0, "Planar Curves", ""},
      {CU_HIST_SHEET_TRANSFORM, "SHEET_TRANSFORM", 0, "Transform Sheet Components", ""},
      {CU_HIST_SHEET_DEFORM, "SHEET_DEFORM", 0, "Deform Between Faces", ""},
      {CU_HIST_SHEET_ARRAY, "SHEET_ARRAY", 0, "Sheet Array", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };

  srna = RNA_def_struct(brna, "CurveHistStep", nullptr);
  RNA_def_struct_sdna(srna, "CurveHistStep");
  RNA_def_struct_ui_text(srna, "Construction Step", "One recorded surface construction step");

  static const EnumPropertyItem array_mode_items[] = {
      {CU_SHEET_ARRAY_LINEAR, "LINEAR", 0, "Linear", ""},
      {CU_SHEET_ARRAY_RECTANGULAR, "RECTANGULAR", 0, "Rectangular", ""},
      {CU_SHEET_ARRAY_CIRCULAR, "CIRCULAR", 0, "Circular", ""},
      {CU_SHEET_ARRAY_CURVE, "CURVE", 0, "Along Curve", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  prop = RNA_def_property(srna, "sheet_array_mode", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "sheet_array_mode");
  RNA_def_property_enum_items(prop, array_mode_items);
  RNA_def_property_ui_text(prop, "Array Mode", "Layout used to place the array instances");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_count", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "sheet_array_count");
  RNA_def_property_range(prop, 1, 512);
  RNA_def_property_ui_text(prop, "Count", "Number of instances, including the seed");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_count_b", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "sheet_array_count_b");
  RNA_def_property_range(prop, 1, 512);
  RNA_def_property_ui_text(prop, "Second Count", "Second direction count for a rectangular array");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_spacing", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_array_spacing");
  RNA_def_property_array(prop, 2);
  RNA_def_property_range(prop, -1.0e6f, 1.0e6f);
  RNA_def_property_ui_text(prop, "Spacing", "Spacing along the layout directions");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_angle", PROP_FLOAT, PROP_ANGLE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_array_angle");
  RNA_def_property_range(prop, -1000.0f, 1000.0f);
  RNA_def_property_ui_text(
      prop,
      "Total Angle",
      "Angular sweep from the seed through the last copy; a full turn overlaps the seed");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_direction", PROP_FLOAT, PROP_DIRECTION);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_array_direction");
  RNA_def_property_array(prop, 3);
  RNA_def_property_ui_text(prop, "Direction", "First direction in seed-local space");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_direction_b", PROP_FLOAT, PROP_DIRECTION);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_array_direction_b");
  RNA_def_property_array(prop, 3);
  RNA_def_property_ui_text(prop, "Second Direction", "Second direction in seed-local space");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_axis_point", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_array_axis_point");
  RNA_def_property_array(prop, 3);
  RNA_def_property_ui_text(prop, "Axis Point", "Rotation center in seed-local space");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_axis", PROP_FLOAT, PROP_DIRECTION);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_array_axis");
  RNA_def_property_array(prop, 3);
  RNA_def_property_ui_text(prop, "Axis", "Rotation axis in seed-local space");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_up", PROP_FLOAT, PROP_DIRECTION);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_array_up");
  RNA_def_property_array(prop, 3);
  RNA_def_property_ui_text(prop, "Up", "Initial up direction for a curve path frame");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_margin", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_array_margin");
  RNA_def_property_array(prop, 2);
  RNA_def_property_range(prop, 0.0f, 1.0e6f);
  RNA_def_property_ui_text(prop, "End Margins", "Distances left clear at the path ends");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_path", PROP_POINTER, PROP_NONE);
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_flag(prop, PROP_EDITABLE);
  RNA_def_property_pointer_funcs(prop,
                                 "rna_CurveHistStep_array_path_get",
                                 "rna_CurveHistStep_array_path_set",
                                 nullptr,
                                 "rna_CurveHistStep_array_path_poll");
  RNA_def_property_ui_text(prop, "Path", "Curve or CurveSheet object used for path placement");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_path_spline_index", PROP_INT, PROP_NONE);
  RNA_def_property_int_funcs(prop,
                             "rna_CurveHistStep_array_path_spline_index_get",
                             "rna_CurveHistStep_array_path_spline_index_set",
                             nullptr);
  RNA_def_property_range(prop, 0, 100000);
  RNA_def_property_ui_text(prop, "Path Spline", "NURBS spline index used for path placement");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  const auto define_array_source = [&](const char *identifier,
                                       const char *label,
                                       const char *get,
                                       const char *set,
                                       const char *index_get,
                                       const char *index_set) {
    PropertyRNA *source_prop = RNA_def_property(srna, identifier, PROP_POINTER, PROP_NONE);
    RNA_def_property_struct_type(source_prop, "Object");
    RNA_def_property_flag(source_prop, PROP_EDITABLE);
    RNA_def_property_pointer_funcs(source_prop, get, set, nullptr, nullptr);
    RNA_def_property_ui_text(
        source_prop, label, "NURBS curve defining the local direction or axis");
    RNA_def_property_update(source_prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

    const std::string index_identifier = std::string(identifier) + "_spline_index";
    PropertyRNA *index_prop = RNA_def_property(srna, index_identifier.c_str(), PROP_INT, PROP_NONE);
    RNA_def_property_int_funcs(index_prop, index_get, index_set, nullptr);
    RNA_def_property_range(index_prop, 0, 100000);
    RNA_def_property_ui_text(
        index_prop, "Source Spline", "NURBS spline supplying the local vector");
    RNA_def_property_update(index_prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  };
  define_array_source("sheet_array_direction_path",
                      "Direction Curve",
                      "rna_CurveHistStep_array_direction_get",
                      "rna_CurveHistStep_array_direction_set",
                      "rna_CurveHistStep_array_direction_index_get",
                      "rna_CurveHistStep_array_direction_index_set");
  define_array_source("sheet_array_direction_b_path",
                      "Second Direction Curve",
                      "rna_CurveHistStep_array_direction_b_get",
                      "rna_CurveHistStep_array_direction_b_set",
                      "rna_CurveHistStep_array_direction_b_index_get",
                      "rna_CurveHistStep_array_direction_b_index_set");
  define_array_source("sheet_array_axis_path",
                      "Axis Curve",
                      "rna_CurveHistStep_array_axis_get",
                      "rna_CurveHistStep_array_axis_set",
                      "rna_CurveHistStep_array_axis_index_get",
                      "rna_CurveHistStep_array_axis_index_set");
  prop = RNA_def_property(srna, "sheet_array_path_edge_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "sheet_array_path_edge_id");
  RNA_def_property_range(prop, 0, INT_MAX);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Path Edge", "Stable CurveSheet edge id, or zero for a spline");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_bidirectional", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "sheet_array_flag", CU_SHEET_ARRAY_BIDIRECTIONAL);
  RNA_def_property_ui_text(prop, "Bidirectional", "Distribute linear instances on both sides");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_total_length", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "sheet_array_flag", CU_SHEET_ARRAY_TOTAL_LENGTH);
  RNA_def_property_ui_text(prop, "Use Total Length", "Treat spacing as total linear length");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_follow_tangent", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "sheet_array_flag", CU_SHEET_ARRAY_FOLLOW_TANGENT);
  RNA_def_property_ui_text(prop, "Follow Tangent", "Rotate each body to the path frame");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "sheet_array_output_count", PROP_INT, PROP_NONE);
  RNA_def_property_int_funcs(prop, "rna_CurveHistStep_array_outputs_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Outputs", "Generated independent body objects");
  prop = RNA_def_property(srna, "sheet_array_suppressed_count", PROP_INT, PROP_NONE);
  RNA_def_property_int_funcs(prop, "rna_CurveHistStep_array_suppressed_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Suppressed", "Number of suppressed instance indices");
  prop = RNA_def_property(srna, "sheet_array_instances", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "sheet_array_instances", nullptr);
  RNA_def_property_struct_type(prop, "CurveHistArrayInstance");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Instances", "Stable instance indices and their output objects");

  prop = RNA_def_property(srna, "sheet_radius_end", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_radius_end");
  RNA_def_property_ui_text(
      prop, "End Radius", "Sheet fillet: the radius at the end of a radius law; zero is constant");
  prop = RNA_def_property(srna, "sheet_setback", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_setback");
  RNA_def_property_ui_text(
      prop, "Setback", "Sheet fillet: how far fillets stop short of a corner");
  prop = RNA_def_property(srna, "sheet_distance_b", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_distance_b");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop,
      "Second Distance",
      "Sheet chamfer: how far it cuts into the other face; zero cuts both faces at the radius");
  prop = RNA_def_property(srna, "sheet_anchor", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_anchor");
  RNA_def_property_array(prop, 2);
  RNA_def_property_ui_text(prop,
                           "Anchor",
                           "Sheet flow: where the middle of the pattern goes, in normalized "
                           "parameters of the face; negative is the middle of the face");
  prop = RNA_def_property(srna, "sheet_scale", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_scale");
  RNA_def_property_ui_text(prop, "Scale", "Sheet flow: the size of the pattern");
  prop = RNA_def_property(srna, "param_angle", PROP_FLOAT, PROP_ANGLE);
  RNA_def_property_float_sdna(prop, nullptr, "param_angle");
  RNA_def_property_ui_text(prop, "Angle", "The angle the step ran with");
  prop = RNA_def_property(srna, "sheet_height", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_height");
  RNA_def_property_ui_text(
      prop,
      "Height Scale",
      "Sheet flow: the heights of the pattern scaled on their own; zero is the scale");
  prop = RNA_def_property(srna, "sheet_image", PROP_STRING, PROP_FILEPATH);
  RNA_def_property_string_sdna(prop, nullptr, "sheet_image");
  RNA_def_property_ui_text(
      prop, "Image", "Sheet pillow and fade: the grayscale image the height comes from");
  prop = RNA_def_property(srna, "sheet_transform", PROP_FLOAT, PROP_MATRIX);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_transform");
  RNA_def_property_multi_array(prop, 2, rna_matrix_dimsize_4x4);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Transform", "Component transform in the owner's local space");
  prop = RNA_def_property(srna, "sheet_rise", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_rise");
  RNA_def_property_ui_text(
      prop, "Rise", "Sheet pillow and fade: how high the face rises; negative goes into the body");
  prop = RNA_def_property(srna, "sheet_width", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_width");
  RNA_def_property_ui_text(prop,
                           "Width",
                           "Sheet pillow and fade: how far in from the outline the rise takes; "
                           "zero is as far as the outline reaches");
  prop = RNA_def_property(srna, "sheet_base", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_base");
  RNA_def_property_ui_text(
      prop, "Base", "Sheet pillow and fade from an image: the height where the image is black");
  static const EnumPropertyItem relief_profile_items[] = {
      {CU_RELIEF_ROUND, "ROUND", 0, "Round", "An arc of a circle, level where it ends"},
      {CU_RELIEF_CHAMFER, "CHAMFER", 0, "Chamfer", "A straight slope"},
      {CU_RELIEF_FADE, "FADE", 0, "Fade", "Level at both ends: meets the face around tangent"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  prop = RNA_def_property(srna, "sheet_profile", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "sheet_profile");
  RNA_def_property_enum_items(prop, relief_profile_items);
  RNA_def_property_ui_text(prop, "Profile", "Sheet pillow and fade: the shape across the width");
  prop = RNA_def_property(srna, "sheet_blur", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_blur");
  RNA_def_property_ui_text(
      prop, "Blur", "Sheet pillow and fade from an image: its blur in pixels; zero is none");
  prop = RNA_def_property(srna, "param_depth", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "param_depth");
  RNA_def_property_ui_text(
      prop,
      "Depth",
      "The depth the step ran with; a sheet fillet from before A4 kept its end radius here");
  prop = RNA_def_property(srna, "extrude_dir", PROP_FLOAT, PROP_DIRECTION);
  RNA_def_property_float_sdna(prop, nullptr, "extrude_dir");
  RNA_def_property_array(prop, 3);
  RNA_def_property_ui_text(
      prop,
      "Direction",
      "Unit extrude direction; a sheet fillet from before A4 kept the way its "
      "radius law runs here");

  prop = RNA_def_property(srna, "type", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_items(prop, type_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Type", "");

  prop = RNA_def_property(srna, "output", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "out_surf");
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Output", "The surface this step made");

  prop = RNA_def_property(srna, "param_profile", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "param_profile");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop,
      "Profile",
      "Loft and sweep: end condition at the first profile. Blend: continuity at edge A");

  prop = RNA_def_property(srna, "param_reverse", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "param_reverse");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Reverse", "Blend: continuity at edge B");

  prop = RNA_def_property(srna, "keep_original", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "param_keep_original", 1);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop,
                           "Keep Original",
                           "The step left its inputs in place. An extrude keeps the profile; "
                           "a sheet Boolean keeps the tool bodies");

  prop = RNA_def_property(srna, "param_clamp_end", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "param_clamp_end");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop,
      "Clamp End",
      "Loft and sweep: end condition at the last profile plus one, 0 for the same as the first");

  prop = RNA_def_property(srna, "step_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "step_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Step", "Replay order");

  prop = RNA_def_property(srna, "suppressed", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_HIST_SUPPRESSED);
  RNA_def_property_ui_text(prop, "Suppressed", "Skip this step during replay");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "failed", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_HIST_FAILED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Failed", "The last replay could not run this step");

  prop = RNA_def_property(srna, "rerun", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_HIST_RERUN);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Rerun", "A setting changed; the next replay runs this step again");

  prop = RNA_def_property(srna, "offset_outward", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_HIST_OFFSET_OUTWARD);
  RNA_def_property_ui_text(prop,
                           "Outward Offset",
                           "The distance of this face offset goes along the outward normal of the "
                           "solid, so a positive one makes a bore smaller. Off on older steps, "
                           "where a positive distance grows every radius");

  prop = RNA_def_property(srna, "reference_count", PROP_INT, PROP_NONE);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_int_funcs(prop, "rna_CurveHistStep_refs_get", nullptr, nullptr);
  RNA_def_property_ui_text(prop, "References", "Sheet elements the step works on, by their tags");

  prop = RNA_def_property(srna, "region_count", PROP_INT, PROP_NONE);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_int_funcs(prop, "rna_CurveHistStep_regions_get", nullptr, nullptr);
  RNA_def_property_ui_text(
      prop, "Regions", "Sketch regions the step was built from, by the curves around them");

  prop = RNA_def_property(srna, "rollback", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_HIST_ROLLBACK_STOP);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Rollback", "Replay includes this step and stops");

  prop = RNA_def_property(srna, "out_role", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "out_role");
  RNA_def_property_enum_items(prop, rna_enum_surface_role_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Output Role", "Role of the surface this step makes; a replay gives it back");

  prop = RNA_def_property(srna, "dim_radius", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "dim_radius");
  RNA_def_property_range(prop, 0.0f, 1.0e6f);
  RNA_def_property_float_funcs(prop, nullptr, "rna_CurveHistStep_radius_set", nullptr);
  RNA_def_property_ui_text(prop, "Radius", "");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "dim_depth", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "dim_depth");
  RNA_def_property_range(prop, -1.0e6f, 1.0e6f);
  RNA_def_property_float_funcs(prop, nullptr, "rna_CurveHistStep_depth_set", nullptr);
  RNA_def_property_ui_text(prop, "Depth", "Extrude length");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "dim_angle", PROP_FLOAT, PROP_ANGLE);
  RNA_def_property_float_sdna(prop, nullptr, "dim_angle");
  RNA_def_property_range(prop, -1000.0f, 1000.0f);
  RNA_def_property_float_funcs(prop, nullptr, "rna_CurveHistStep_angle_set", nullptr);
  RNA_def_property_ui_text(prop, "Angle", "Revolve angle");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "dim_count", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "dim_count");
  RNA_def_property_range(prop, 0, 100000);
  RNA_def_property_int_funcs(prop, nullptr, "rna_CurveHistStep_count_set", nullptr);
  RNA_def_property_ui_text(prop, "Count", "Loft section count");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "expr_radius", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "expr_radius");
  RNA_def_property_ui_text(
      prop,
      "Radius Expression",
      "Empty uses the stored radius. Variables: frame, radius, depth, angle, count");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "expr_depth", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "expr_depth");
  RNA_def_property_ui_text(prop, "Depth Expression", "Empty uses the stored depth");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "expr_angle", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "expr_angle");
  RNA_def_property_ui_text(prop, "Angle Expression", "Empty uses the stored angle");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "expr_count", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "expr_count");
  RNA_def_property_ui_text(prop, "Count Expression", "Empty uses the stored count");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "inputs", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "inputs", nullptr);
  RNA_def_property_struct_type(prop, "CurveHistInput");
  RNA_def_property_ui_text(prop, "Inputs", "Input objects. Pointers are not editable");
}

/** What a surface is for, see #CU_SURF_ROLE_UNSET. Shared by sheet faces and curves. */
static void rna_def_sheet_face(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;
  srna = RNA_def_struct(brna, "CurveSheetFace", nullptr);
  RNA_def_struct_sdna(srna, "CurveSheetFace");
  RNA_def_struct_ui_text(srna, "Sheet Face", "One face of a sheet body");
  prop = RNA_def_property(srna, "face_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "face_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Face ID", "Stable identity of this face");
  prop = RNA_def_property(srna, "spline_index", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "nu_index");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Spline Index", "Index of the surface spline");
  prop = RNA_def_property(srna, "tolerance", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "tolerance");
  RNA_def_property_ui_text(prop, "Tolerance", "Modeling tolerance stored on this face");
  prop = RNA_def_property(srna, "carrier_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "carrier_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Carrier ID", "Surface this face lies on");
  prop = RNA_def_property(srna, "sense", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "sense");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Sense", "+1 when the face points along the normal of its carrier, -1 against it");
  prop = RNA_def_property(srna, "select", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_FACE_SELECT);
  RNA_def_property_ui_text(prop, "Select", "The face is selected in the sheet");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "role", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "role");
  RNA_def_property_enum_items(prop, rna_enum_surface_role_items);
  RNA_def_property_ui_text(
      prop, "Role", "What the face is for, which sets the continuity asked of it and its seams");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");
}

static void rna_def_sheet_tag(BlenderRNA *brna)
{
  static const EnumPropertyItem elem_items[] = {
      {CU_SHEET_TAG_FACE, "FACE", 0, "Face", ""},
      {CU_SHEET_TAG_EDGE, "EDGE", 0, "Edge", ""},
      {CU_SHEET_TAG_VERT, "VERTEX", 0, "Vertex", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem source_items[] = {
      {CU_SHEET_SRC_UNKNOWN, "UNKNOWN", 0, "Unknown", "An old file, or not said by the operation"},
      {CU_SHEET_SRC_SKETCH, "SKETCH", 0, "Sketch", "A sketch entity, by its uid"},
      {CU_SHEET_SRC_PROFILE,
       "PROFILE",
       0,
       "Profile",
       "The position in the profile of an extrusion"},
      {CU_SHEET_SRC_TOOL, "TOOL", 0, "Tool", "A tool body of a Boolean"},
      {CU_SHEET_SRC_IMPORT, "IMPORT", 0, "Import", "An element of an imported file"},
      {CU_SHEET_SRC_PRIMITIVE, "PRIMITIVE", 0, "Primitive", "A primitive body"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem role_items[] = {
      {CU_SHEET_ROLE_UNKNOWN, "UNKNOWN", 0, "Unknown", ""},
      {CU_SHEET_ROLE_SIDE, "SIDE", 0, "Side", "A wall of an extrusion"},
      {CU_SHEET_ROLE_CAP_START, "CAP_START", 0, "Start Cap", ""},
      {CU_SHEET_ROLE_CAP_END, "CAP_END", 0, "End Cap", ""},
      {CU_SHEET_ROLE_LATERAL_EDGE, "LATERAL_EDGE", 0, "Lateral Edge", "Between two walls"},
      {CU_SHEET_ROLE_INTERSECTION_EDGE, "INTERSECTION_EDGE", 0, "Intersection Edge", ""},
      {CU_SHEET_ROLE_FILLET, "FILLET", 0, "Fillet", ""},
      {CU_SHEET_ROLE_CHAMFER, "CHAMFER", 0, "Chamfer", ""},
      {CU_SHEET_ROLE_CORNER, "CORNER", 0, "Corner", ""},
      {CU_SHEET_ROLE_OFFSET, "OFFSET", 0, "Offset", ""},
      {CU_SHEET_ROLE_DRAFT, "DRAFT", 0, "Draft", ""},
      {CU_SHEET_ROLE_PATCH, "PATCH", 0, "Patch", ""},
      {CU_SHEET_ROLE_WALL, "WALL", 0, "Wall", ""},
      {CU_SHEET_ROLE_IMPORTED, "IMPORTED", 0, "Imported", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  StructRNA *srna;
  PropertyRNA *prop;
  srna = RNA_def_struct(brna, "CurveSheetTag", nullptr);
  RNA_def_struct_sdna(srna, "CurveSheetTag");
  RNA_def_struct_ui_text(srna, "Sheet Tag", "Where a sheet face, edge or vertex came from");
  prop = RNA_def_property(srna, "elem_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "elem_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Element ID", "Id of the face, edge or vertex this row names");
  prop = RNA_def_property(srna, "elem_kind", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "elem_kind");
  RNA_def_property_enum_items(prop, elem_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Element Kind", "What the element is");
  prop = RNA_def_property(srna, "role", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "role");
  RNA_def_property_enum_items(prop, role_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Role", "What the element is for");
  prop = RNA_def_property(srna, "step_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "step_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Step", "Construction step that made the root of this source");
  prop = RNA_def_property(srna, "source_kind", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "source_kind");
  RNA_def_property_enum_items(prop, source_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Source Kind", "What the source key refers to");
  prop = RNA_def_property(srna, "source_key", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "source_key");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Source Key", "Sketch uid, wall number or input index");
  prop = RNA_def_property(srna, "parent_elem", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "parent_elem");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Parent", "Element this one was split off from, or zero");
  prop = RNA_def_property(srna, "sub_depth", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "sub_depth");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Depth", "How many splits down from the root");
  prop = RNA_def_property(srna, "sub_path", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "sub_path");
  RNA_def_property_array(prop, 4);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Path", "Position of each split among its siblings, from the root");
}

static void rna_def_sheet_carrier(BlenderRNA *brna)
{
  static const EnumPropertyItem kind_items[] = {
      {CU_SHEET_CARRIER_UNKNOWN, "UNKNOWN", 0, "Unknown", "Not known yet"},
      {CU_SHEET_CARRIER_PLANE, "PLANE", 0, "Plane", ""},
      {CU_SHEET_CARRIER_CYLINDER, "CYLINDER", 0, "Cylinder", ""},
      {CU_SHEET_CARRIER_CONE, "CONE", 0, "Cone", ""},
      {CU_SHEET_CARRIER_SPHERE, "SPHERE", 0, "Sphere", ""},
      {CU_SHEET_CARRIER_TORUS, "TORUS", 0, "Torus", ""},
      {CU_SHEET_CARRIER_NURBS, "NURBS", 0, "NURBS", "A free-form surface"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  StructRNA *srna;
  PropertyRNA *prop;
  srna = RNA_def_struct(brna, "CurveSheetCarrier", nullptr);
  RNA_def_struct_sdna(srna, "CurveSheetCarrier");
  RNA_def_struct_ui_text(srna, "Sheet Carrier", "Surface that sheet faces lie on");
  prop = RNA_def_property(srna, "carrier_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "carrier_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Carrier ID", "Stable identity of this carrier");
  prop = RNA_def_property(srna, "spline_index", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "nu_index");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Spline Index", "Surface spline that evaluates this carrier");
  prop = RNA_def_property(srna, "kind", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "kind");
  RNA_def_property_enum_items(prop, kind_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Kind", "Kind of surface");
  prop = RNA_def_property(srna, "is_guessed", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_CARRIER_GUESSED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Guessed", "The kind was recognized from the surface of an old file");
  prop = RNA_def_property(srna, "is_corner", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_CARRIER_CORNER);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Corner", "A patch that closes the corner where a fillet stopped short");
  prop = RNA_def_property(srna, "is_unbounded_u", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_CARRIER_UNBOUNDED_U);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Unbounded U", "The surface runs on past its spline in U");
  prop = RNA_def_property(srna, "is_unbounded_v", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_CARRIER_UNBOUNDED_V);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Unbounded V", "The surface runs on past its spline in V");
  prop = RNA_def_property(srna, "origin", PROP_FLOAT, PROP_XYZ);
  RNA_def_property_float_sdna(prop, nullptr, "origin");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Origin", "Point on a plane or an axis, or the center");
  prop = RNA_def_property(srna, "axis", PROP_FLOAT, PROP_XYZ);
  RNA_def_property_float_sdna(prop, nullptr, "axis");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Axis", "Axis of a cylinder, cone or torus");
  prop = RNA_def_property(srna, "normal", PROP_FLOAT, PROP_XYZ);
  RNA_def_property_float_sdna(prop, nullptr, "normal");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Normal", "Normal of a plane");
  prop = RNA_def_property(srna, "radius", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "radius");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Radius", "Radius, or the major radius of a torus");
  prop = RNA_def_property(srna, "radius2", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "radius2");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Minor Radius", "Minor radius of a torus");
  prop = RNA_def_property(srna, "angle", PROP_FLOAT, PROP_ANGLE);
  RNA_def_property_float_sdna(prop, nullptr, "angle");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Angle", "Half angle of a cone");
  prop = RNA_def_property(srna, "tolerance", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "tol");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Tolerance", "How far the spline may lie off the surface");
}

static void rna_def_sheet_loop(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;
  srna = RNA_def_struct(brna, "CurveSheetLoop", nullptr);
  RNA_def_struct_sdna(srna, "CurveSheetLoop");
  RNA_def_struct_ui_text(srna, "Sheet Loop", "Outer boundary or hole of one sheet face");
  prop = RNA_def_property(srna, "loop_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "loop_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Loop ID", "Stable identity of this loop");
  prop = RNA_def_property(srna, "face_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "face_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Face ID", "Face that owns this loop");
  prop = RNA_def_property(srna, "kind", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "kind");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Kind", "0 is the outer loop, 1 is a hole");
}

static void rna_def_sheet_edge(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;
  srna = RNA_def_struct(brna, "CurveSheetEdge", nullptr);
  RNA_def_struct_sdna(srna, "CurveSheetEdge");
  RNA_def_struct_ui_text(srna, "Sheet Edge", "One edge of a sheet loop");
  prop = RNA_def_property(srna, "continuity", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "continuity");
  RNA_def_property_range(prop, 0, 2);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Continuity", "G0 to G2 across this edge");

  prop = RNA_def_property(srna, "edge_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "edge_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Edge ID", "Stable identity of this edge");
  prop = RNA_def_property(srna, "face_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "face_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Face ID", "Face that owns this edge");
  prop = RNA_def_property(srna, "partner_edge_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "partner_edge_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Partner", "Shared partner. Zero means the edge is laminar");
  prop = RNA_def_property(srna, "blend_set", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "blend_kind", 0);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Fillet Set", "A fillet is set on this edge and not made yet (Make Fillets makes it)");
  prop = RNA_def_property(srna, "blend_radius", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "blend_radius");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Fillet Radius", "Radius of the fillet set on this edge");
  prop = RNA_def_property(srna, "side", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "side");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Side", "Parameter side 0..3, or negative for a trim boundary");
  prop = RNA_def_property(srna, "tolerance", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "tolerance");
  RNA_def_property_ui_text(prop, "Tolerance", "Modeling tolerance of this edge");
  prop = RNA_def_property(srna, "loop_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "loop_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Loop ID", "Loop this coedge belongs to");
  prop = RNA_def_property(srna, "loop_order", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "loop_order");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Loop Order", "Position of this coedge in its loop walk");
  prop = RNA_def_property(srna, "curve_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "curve_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Curve ID", "Shared 3D curve this coedge lies on");
  prop = RNA_def_property(srna, "reversed", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "reversed", 1);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Reversed", "The coedge runs against its curve");
  prop = RNA_def_property(srna, "vert_a_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "vert_a_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Start Vertex", "Vertex where this coedge starts");
  prop = RNA_def_property(srna, "vert_b_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "vert_b_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "End Vertex", "Vertex where this coedge ends");
  prop = RNA_def_property(srna, "select", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_EDGE_SELECT);
  RNA_def_property_ui_text(
      prop,
      "Select",
      "The coedge is selected in the sheet. Tools take an edge when either coedge is");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");
}

static void rna_def_sheet_vertex(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;
  srna = RNA_def_struct(brna, "CurveSheetVertex", nullptr);
  RNA_def_struct_sdna(srna, "CurveSheetVertex");
  RNA_def_struct_ui_text(srna, "Sheet Vertex", "Corner shared by sheet edges");
  prop = RNA_def_property(srna, "vert_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "vert_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Vertex ID", "Stable identity of this vertex");
  prop = RNA_def_property(srna, "co", PROP_FLOAT, PROP_TRANSLATION);
  RNA_def_property_float_sdna(prop, nullptr, "co");
  RNA_def_property_array(prop, 3);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Location", "Position in the object's space");
  prop = RNA_def_property(srna, "select", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_VERT_SELECT);
  RNA_def_property_ui_text(prop, "Select", "The vertex is selected in the sheet");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");
  prop = RNA_def_property(srna, "degraded", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_VERT_DEGRADED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop,
      "Degraded",
      "The fillets at this vertex are kept, but the corner between them was not closed");
}

static void rna_def_sheet_curve(BlenderRNA *brna)
{
  StructRNA *srna;
  PropertyRNA *prop;
  srna = RNA_def_struct(brna, "CurveSheetCurve", nullptr);
  RNA_def_struct_sdna(srna, "CurveSheetCurve");
  RNA_def_struct_ui_text(
      srna, "Sheet Curve", "3D curve of one sheet edge, shared by the coedges on either side");
  prop = RNA_def_property(srna, "curve_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "curve_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Curve ID", "Stable identity of this curve");
  prop = RNA_def_property(srna, "coedge_a", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "coedge_a");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Coedge A", "First coedge on this curve, zero if none");
  prop = RNA_def_property(srna, "coedge_b", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "coedge_b");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Coedge B", "Second coedge on this curve, zero if laminar");
  prop = RNA_def_property(srna, "vert_a_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "vert_a_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Start Vertex", "Vertex at the first sample");
  prop = RNA_def_property(srna, "vert_b_id", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "vert_b_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "End Vertex", "Vertex at the last sample");
  prop = RNA_def_property(srna, "sample_count", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "co_num");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Samples", "Number of samples of the curve");
  prop = RNA_def_property(srna, "tolerance", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "tolerance");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Tolerance", "Largest gap between the curve and either face at its samples");
  prop = RNA_def_property(srna, "is_closed", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flag", CU_SHEET_CURVE_CLOSED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Closed", "The curve starts and ends at the same vertex");
  prop = RNA_def_property(srna, "points", PROP_FLOAT, PROP_XYZ);
  RNA_def_property_flag(prop, PROP_DYNAMIC);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_multi_array(prop, 2, nullptr);
  RNA_def_property_dynamic_array_funcs(prop, "rna_CurveSheetCurve_points_length");
  RNA_def_property_float_funcs(prop, "rna_CurveSheetCurve_points_get", nullptr, nullptr);
  RNA_def_property_ui_text(prop, "Points", "Samples of the curve in object space");

  static const EnumPropertyItem kind_items[] = {
      {CU_SHEET_CURVE_KIND_UNKNOWN, "UNKNOWN", 0, "Unknown", "Not known yet"},
      {CU_SHEET_CURVE_KIND_LINE, "LINE", 0, "Line", ""},
      {CU_SHEET_CURVE_KIND_CIRCLE, "CIRCLE", 0, "Circle", ""},
      {CU_SHEET_CURVE_KIND_NURBS, "NURBS", 0, "NURBS", "A free-form curve"},
      {CU_SHEET_CURVE_KIND_INTERSECTION,
       "INTERSECTION",
       0,
       "Intersection",
       "Where two carriers meet"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  prop = RNA_def_property(srna, "kind", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "curve_kind");
  RNA_def_property_enum_items(prop, kind_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Kind", "Kind of the exact curve");
  prop = RNA_def_property(srna, "is_guessed", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "curve_flag", CU_SHEET_CURVE_FLAG_GUESSED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Guessed", "The kind was recognized from the samples of an old file");
  prop = RNA_def_property(srna, "is_whole", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "curve_flag", CU_SHEET_CURVE_FLAG_CLOSED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Whole", "The exact curve is a whole circle");
  prop = RNA_def_property(srna, "origin", PROP_FLOAT, PROP_XYZ);
  RNA_def_property_float_sdna(prop, nullptr, "curve_origin");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Origin", "Point of a line, or center of a circle");
  prop = RNA_def_property(srna, "direction", PROP_FLOAT, PROP_XYZ);
  RNA_def_property_float_sdna(prop, nullptr, "curve_dir");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Direction", "Direction of a line, or axis of a circle");
  prop = RNA_def_property(srna, "radius", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "curve_radius");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Radius", "Radius of a circle");
  prop = RNA_def_property(srna, "range_start", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "curve_t0");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Range Start", "Parameter of the first sample");
  prop = RNA_def_property(srna, "range_end", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_sdna(prop, nullptr, "curve_t1");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Range End", "Parameter of the last sample");
  prop = RNA_def_property(srna, "kind_tolerance", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "curve_tol");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Kind Tolerance", "How far the exact curve may lie off the carriers of its faces");
  prop = RNA_def_property(srna, "support_a", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "support_a");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Support A", "First carrier of an intersection");
  prop = RNA_def_property(srna, "support_b", PROP_INT, PROP_UNSIGNED);
  RNA_def_property_int_sdna(prop, nullptr, "support_b");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Support B", "Second carrier of an intersection");
}

static void rna_def_curve_history_lists(BlenderRNA *brna, StructRNA *srna)
{
  PropertyRNA *prop;

  prop = RNA_def_property(srna, "shared_edges", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "shared_edges", nullptr);
  RNA_def_property_struct_type(prop, "CurveSharedEdge");
  RNA_def_property_ui_text(prop, "Shared Edges", "Edges shared with another surface");

  prop = RNA_def_property(srna, "hist_steps", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "hist_steps", nullptr);
  RNA_def_property_struct_type(prop, "CurveHistStep");
  RNA_def_property_ui_text(
      prop, "Construction History", "Recorded construction steps on this curve");

  prop = RNA_def_property(srna, "sheet_faces", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "sheet_faces", nullptr);
  RNA_def_property_struct_type(prop, "CurveSheetFace");
  RNA_def_property_ui_text(prop, "Sheet Faces", "Faces of this sheet body");

  prop = RNA_def_property(srna, "sheet_loops", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "sheet_loops", nullptr);
  RNA_def_property_struct_type(prop, "CurveSheetLoop");
  RNA_def_property_ui_text(prop, "Sheet Loops", "Boundary loops of the sheet faces");

  prop = RNA_def_property(srna, "sheet_edges", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "sheet_edges", nullptr);
  RNA_def_property_struct_type(prop, "CurveSheetEdge");
  RNA_def_property_ui_text(prop, "Sheet Edges", "Edges of the sheet loops");

  prop = RNA_def_property(srna, "sheet_curves", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "sheet_curves", nullptr);
  RNA_def_property_struct_type(prop, "CurveSheetCurve");
  RNA_def_property_ui_text(prop, "Sheet Curves", "Shared 3D curves of the sheet edges");

  prop = RNA_def_property(srna, "sheet_tags", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "sheet_tags", nullptr);
  RNA_def_property_struct_type(prop, "CurveSheetTag");
  RNA_def_property_ui_text(
      prop, "Sheet Tags", "Where each face, edge and vertex of the sheet came from");

  prop = RNA_def_property(srna, "sheet_carriers", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "sheet_carriers", nullptr);
  RNA_def_property_struct_type(prop, "CurveSheetCarrier");
  RNA_def_property_ui_text(prop, "Sheet Carriers", "Surfaces the sheet faces lie on");

  prop = RNA_def_property(srna, "sheet_verts", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "sheet_verts", nullptr);
  RNA_def_property_struct_type(prop, "CurveSheetVertex");
  RNA_def_property_ui_text(prop, "Sheet Vertices", "Corners shared by the sheet edges");

  prop = RNA_def_property(srna, "sheet_open_loops", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "sheet_flag", CU_SHEET_OPEN_LOOP);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Open Loops", "A face loop does not close");

  prop = RNA_def_property(srna, "sheet_misoriented", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "sheet_flag", CU_SHEET_MISORIENTED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Misoriented", "Two faces meet along an edge with normals that disagree");

  prop = RNA_def_property(srna, "sheet_inverted", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "sheet_flag", CU_SHEET_INVERTED);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Inverted", "The sheet faces point into the material");

  prop = RNA_def_property(srna, "sheet_tolerance", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "sheet_tol");
  RNA_def_property_range(prop, 0.0f, 10.0f);
  RNA_def_property_ui_text(
      prop, "Sheet Tolerance", "Edges closer than this belong to the same boundary");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, "rna_Curve_update_data");

  prop = RNA_def_property(srna, "seam_tolerance", PROP_FLOAT, PROP_DISTANCE);
  RNA_def_property_float_sdna(prop, nullptr, "seam_tol");
  RNA_def_property_range(prop, 0.0f, FLT_MAX);
  RNA_def_property_ui_range(prop, 0.0f, 1.0f, 0.0001, 6);
  RNA_def_property_ui_text(
      prop,
      "Seam Tolerance",
      "How far the two sides of a seam may be apart and still meet. Zero is "
      "0.001 mm in the scene's unit. Not the sheet tolerance, which is how far "
      "sewing reaches");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, nullptr);

  prop = RNA_def_property(srna, "seam_angle_tolerance", PROP_FLOAT, PROP_ANGLE);
  RNA_def_property_float_sdna(prop, nullptr, "seam_tol_angle");
  RNA_def_property_range(prop, 0.0f, DEG2RADF(90.0f));
  RNA_def_property_ui_range(prop, 0.0f, DEG2RADF(5.0f), 1, 3);
  RNA_def_property_ui_text(prop,
                           "Seam Angle Tolerance",
                           "How far the normals of the two sides of a seam may turn apart and "
                           "still be tangent. Zero is 0.05 degrees");
  RNA_def_property_update(prop, NC_OBJECT | ND_DRAW, nullptr);

  prop = RNA_def_property(srna, "sheet_kind", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "sheet_kind");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Sheet Kind", "1 is a sheet, 2 is a solid");

  prop = RNA_def_property(srna, "surface_role", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "surf_role");
  RNA_def_property_enum_items(prop, rna_enum_surface_role_items);
  RNA_def_property_ui_text(prop,
                           "Surface Role",
                           "Role of the surfaces of this curve that are in no sheet face. A sheet "
                           "built over them for the first time starts its faces with it");
  RNA_def_property_update(prop, 0, "rna_Curve_update_data");

  /* Mass properties from the faces, in the local space of the curve. */
  prop = RNA_def_property(srna, "sheet_volume", PROP_FLOAT, PROP_NONE);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_float_funcs(prop, "rna_Curve_sheet_volume_get", nullptr, nullptr);
  RNA_def_property_ui_text(prop, "Volume", "Volume of the sheet solid, from its faces");

  prop = RNA_def_property(srna, "sheet_area", PROP_FLOAT, PROP_NONE);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_float_funcs(prop, "rna_Curve_sheet_area_get", nullptr, nullptr);
  RNA_def_property_ui_text(prop, "Area", "Surface area of the sheet faces");

  prop = RNA_def_property(srna, "sheet_centroid", PROP_FLOAT, PROP_TRANSLATION);
  RNA_def_property_array(prop, 3);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_float_funcs(prop, "rna_Curve_sheet_centroid_get", nullptr, nullptr);
  RNA_def_property_ui_text(prop, "Centroid", "Center of volume of the sheet solid");

  prop = RNA_def_property(srna, "sheet_inertia", PROP_FLOAT, PROP_NONE);
  RNA_def_property_array(prop, 6);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_float_funcs(prop, "rna_Curve_sheet_inertia_get", nullptr, nullptr);
  RNA_def_property_ui_text(
      prop, "Inertia", "Inertia about the centroid for unit density: xx, yy, zz, xy, yz, zx");

  prop = RNA_def_property(srna, "sheet_mass_failed_faces", PROP_INT, PROP_NONE);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_int_funcs(prop, "rna_Curve_sheet_mass_failed_get", nullptr, nullptr);
  RNA_def_property_ui_text(prop, "Unmeasured Faces", "Faces the mass properties had to leave out");

  prop = RNA_def_property(srna, "sheet_mass_sampled_faces", PROP_INT, PROP_NONE);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_int_funcs(prop, "rna_Curve_sheet_mass_sampled_get", nullptr, nullptr);
  RNA_def_property_ui_text(
      prop, "Sampled Faces", "Faces measured along stored samples of a boundary curve, not exact");
}

void RNA_def_curve(BlenderRNA *brna)
{
  rna_def_shared_edge(brna);
  rna_def_sheet_face(brna);
  rna_def_sheet_tag(brna);
  rna_def_sheet_carrier(brna);
  rna_def_sheet_loop(brna);
  rna_def_sheet_edge(brna);
  rna_def_sheet_vertex(brna);
  rna_def_sheet_curve(brna);
  rna_def_hist_input(brna);
  rna_def_hist_step(brna);
  rna_def_curve(brna);
  rna_def_surface(brna);
  rna_def_text(brna);
  rna_def_textbox(brna);
  rna_def_charinfo(brna);
  rna_def_bpoint(brna);
  rna_def_beztriple(brna);
  rna_def_trim(brna);
  rna_def_curve_nurb(brna);
}

}  // namespace blender

#endif
