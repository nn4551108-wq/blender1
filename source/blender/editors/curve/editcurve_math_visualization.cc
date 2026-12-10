/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Convert sampled mathematical curves and parameter grids to native NURBS. */

#include <algorithm>
#include <cmath>
#include <string>

#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"

#include "BLI_array.hh"
#include "BLI_listbase.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_attribute.hh"
#include "BKE_curve.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"

#include "MEM_guardedalloc.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "curve_intern.hh"

namespace blender {

enum eMathVisualizationFitKind {
  MATH_VISUALIZATION_FIT_CURVE = 0,
  MATH_VISUALIZATION_FIT_SURFACE = 1,
};

static bool math_visualization_fit_poll(bContext *C)
{
  Object *ob = CTX_data_active_object(C);
  return CTX_data_mode_enum(C) == CTX_MODE_OBJECT && ob != nullptr && ob->data != nullptr &&
         ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF);
}

static void math_visualization_fit_record(Object *ob,
                                          const char *kind,
                                          const int samples,
                                          const int control_points,
                                          const int order,
                                          const float max_error,
                                          const float tolerance,
                                          const bool fitted,
                                          const char *parameterization)
{
  IDProperty *props = IDP_EnsureProperties(&ob->id);
  IDP_ReplaceInGroup(props, IDP_NewString(kind, "math_nurbs_fit_kind"));
  IDP_ReplaceInGroup(props, bke::idprop::create("math_nurbs_fit_samples", samples).release());
  IDP_ReplaceInGroup(
      props, bke::idprop::create("math_nurbs_fit_control_points", control_points).release());
  IDP_ReplaceInGroup(props, bke::idprop::create("math_nurbs_fit_order", order).release());
  IDP_ReplaceInGroup(props,
                     bke::idprop::create("math_nurbs_fit_max_error", double(max_error)).release());
  IDP_ReplaceInGroup(props,
                     bke::idprop::create("math_nurbs_fit_tolerance", double(tolerance)).release());
  IDP_ReplaceInGroup(props,
                     bke::idprop::create("math_nurbs_fit_satisfied", int(fitted)).release());
  IDP_ReplaceInGroup(
      props, IDP_NewString(parameterization, "math_nurbs_fit_parameterization"));
}

static bool math_visualization_fit_curve(bContext *C,
                                         wmOperator *op,
                                         Object *ob,
                                         Curve *cu,
                                         Object *sample_ob)
{
  if (sample_ob->type != OB_MESH || sample_ob->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The sample object must contain a mesh");
    return false;
  }
  const Mesh *mesh = id_cast<const Mesh *>(sample_ob->data);
  const Span<float3> points = mesh->vert_positions();
  if (points.size() < 2 || points.size() > 1000000) {
    BKE_report(op->reports, RPT_ERROR, "A curve fit needs between 2 and 1,000,000 samples");
    return false;
  }
  for (const float3 &point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      BKE_report(op->reports, RPT_ERROR, "Curve samples must all be finite");
      return false;
    }
  }

  const bool cyclic = RNA_boolean_get(op->ptr, "cyclic_u");
  const int order = RNA_int_get(op->ptr, "order");
  const float requested_tolerance = RNA_float_get(op->ptr, "tolerance");
  Array<float> parameters(points.size());
  Span<float> parameter_span;
  const bke::AttributeReader<float> parameter_attribute =
      mesh->attributes().lookup<float>("math_parameter", bke::AttrDomain::Point);
  bool has_parameterization = bool(parameter_attribute) &&
                              parameter_attribute.varray.size() == points.size();
  if (has_parameterization) {
    for (const int index : points.index_range()) {
      parameters[index] = parameter_attribute.varray[index];
      if (!std::isfinite(parameters[index]) || parameters[index] < 0.0f ||
          parameters[index] > 1.0f ||
          (index > 0 && !(parameters[index] > parameters[index - 1])))
      {
        has_parameterization = false;
        break;
      }
    }
    has_parameterization = has_parameterization &&
                           (cyclic ? parameters.last() < 1.0f :
                                     (std::abs(parameters.first()) <= 1.0e-6f &&
                                      std::abs(parameters.last() - 1.0f) <= 1.0e-6f));
    if (has_parameterization) {
      parameter_span = parameters.as_span();
    }
  }
  bke::nurbs_fit::FitStats stats;
  const float tolerance = requested_tolerance > 0.0f ? requested_tolerance :
                                                       bke::nurbs_fit::tolerance_from_points(points);
  Nurb *nu = bke::nurbs_fit::fit_curve(points,
                                       cyclic,
                                       parameter_span,
                                       order,
                                       tolerance,
                                       bke::nurbs_fit::max_fit_rows,
                                       &stats);
  const bool fitted = nu != nullptr;
  if (nu == nullptr) {
    nu = bke::nurbs_fit::polyline_curve(points, cyclic);
  }
  if (nu == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The NURBS curve could not be allocated");
    return false;
  }
  BLI_addtail(&cu->nurb, nu);
  cu->flag |= CU_3D;
  math_visualization_fit_record(ob,
                                "CURVE",
                                int(points.size()),
                                nu->pntsu,
                                nu->orderu,
                                stats.max_error,
                                tolerance,
                                fitted,
                                has_parameterization ? "FORMULA_PARAMETER_TO_NORMALIZED_U" :
                                                       "CHORD_LENGTH");
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY | ID_RECALC_TRANSFORM);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return true;
}

static bool math_visualization_fit_surface(bContext *C,
                                           wmOperator *op,
                                           Object *ob,
                                           Curve *cu,
                                           Object *sample_ob)
{
  if (sample_ob->type != OB_MESH || sample_ob->data == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The sample object must contain a mesh");
    return false;
  }
  const Mesh *mesh = id_cast<const Mesh *>(sample_ob->data);
  const Span<float3> points = mesh->vert_positions();
  const int sample_u = RNA_int_get(op->ptr, "sample_u");
  const int sample_v = RNA_int_get(op->ptr, "sample_v");
  const int64_t expected_count = int64_t(sample_u) * sample_v;
  if (sample_u < 3 || sample_v < 3 || expected_count != points.size() || expected_count > 262144) {
    BKE_report(op->reports, RPT_ERROR, "The surface samples must be a complete U-by-V grid");
    return false;
  }
  for (const float3 &point : points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      BKE_report(op->reports, RPT_ERROR, "Surface samples must all be finite");
      return false;
    }
  }

  const bool cyclic_u = RNA_boolean_get(op->ptr, "cyclic_u");
  const bool cyclic_v = RNA_boolean_get(op->ptr, "cyclic_v");
  const int order = RNA_int_get(op->ptr, "order");
  const float requested_tolerance = RNA_float_get(op->ptr, "tolerance");
  const short flag_u = cyclic_u ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT;
  const short flag_v = cyclic_v ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT;
  Nurb *samples = ed_nurb_new_surface(sample_u, sample_v, 2, 2, flag_u, flag_v);
  if (samples == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The surface sample grid could not be allocated");
    return false;
  }
  Vector<float3> point_vector;
  point_vector.reserve(points.size());
  for (const int index : points.index_range()) {
    BPoint &bp = samples->bp[index];
    bp.vec[0] = points[index].x;
    bp.vec[1] = points[index].y;
    bp.vec[2] = points[index].z;
    bp.vec[3] = 1.0f;
    bp.radius = 1.0f;
    bp.weight = 1.0f;
    point_vector.append(points[index]);
  }

  Array<float> params_u(sample_u), params_v(sample_v);
  for (int i = 0; i < sample_u; i++) {
    params_u[i] = cyclic_u ? float(i) / float(sample_u) : float(i) / float(sample_u - 1);
  }
  for (int j = 0; j < sample_v; j++) {
    params_v[j] = cyclic_v ? float(j) / float(sample_v) : float(j) / float(sample_v - 1);
  }
  const float tolerance = requested_tolerance > 0.0f ? requested_tolerance :
                                                       bke::nurbs_fit::tolerance_from_points(
                                                           point_vector);
  bke::nurbs_fit::FitStats stats_u, stats_v;
  Nurb *nu = bke::nurbs_fit::fit_surface(*samples,
                                         params_u,
                                         params_v,
                                         order,
                                         tolerance,
                                         bke::nurbs_fit::max_fit_rows,
                                         &stats_u,
                                         &stats_v);
  const bool fitted = nu != nullptr;
  if (nu != nullptr) {
    BKE_nurb_free(samples);
  }
  else {
    nu = samples;
  }
  if (!BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    BKE_report(op->reports, RPT_ERROR, "The fitted NURBS surface is invalid");
    return false;
  }
  nu->resolu = short(nu->orderu > 2 ? bke::nurbs_fit::display_resolution(stats_u) : 1);
  nu->resolv = short(nu->orderv > 2 ? bke::nurbs_fit::display_resolution(stats_v) : 1);
  BLI_addtail(&cu->nurb, nu);
  const float max_error = std::max(stats_u.max_error, stats_v.max_error);
  math_visualization_fit_record(ob,
                                "SURFACE",
                                int(points.size()),
                                nu->pntsu * nu->pntsv,
                                std::min(nu->orderu, nu->orderv),
                                max_error,
                                tolerance,
                                fitted,
                                "UNIFORM_NORMALIZED_UV");
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&ob->id, ID_RECALC_GEOMETRY | ID_RECALC_TRANSFORM);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return true;
}

static wmOperatorStatus curve_math_visualization_fit_nurbs_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  const std::string sample_name = RNA_string_get(op->ptr, "samples_object_name");
  Object *sample_ob = id_cast<Object *>(
      BKE_libblock_find_name(CTX_data_main(C), ID_OB, sample_name.c_str()));
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF) ||
      sample_ob == nullptr)
  {
    BKE_report(op->reports, RPT_ERROR, "An active curve/surface and a sample mesh are required");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int kind = RNA_enum_get(op->ptr, "fit_kind");
  if (kind == MATH_VISUALIZATION_FIT_CURVE) {
    if (ob->type != OB_CURVES_LEGACY) {
      BKE_report(op->reports, RPT_ERROR, "Curve samples need a Curve output object");
      return OPERATOR_CANCELLED;
    }
    return math_visualization_fit_curve(C, op, ob, cu, sample_ob) ? OPERATOR_FINISHED :
                                                                     OPERATOR_CANCELLED;
  }
  if (kind == MATH_VISUALIZATION_FIT_SURFACE) {
    if (ob->type != OB_SURF) {
      BKE_report(op->reports, RPT_ERROR, "Surface samples need a Surface output object");
      return OPERATOR_CANCELLED;
    }
    return math_visualization_fit_surface(C, op, ob, cu, sample_ob) ? OPERATOR_FINISHED :
                                                                      OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_ERROR, "Unknown mathematical fit type");
  return OPERATOR_CANCELLED;
}

void CURVE_OT_math_visualization_fit_nurbs(wmOperatorType *ot)
{
  static const EnumPropertyItem fit_kind_items[] = {
      {MATH_VISUALIZATION_FIT_CURVE, "CURVE", 0, "Curve", "Fit a sampled polyline to a NURBS curve"},
      {MATH_VISUALIZATION_FIT_SURFACE,
       "SURFACE",
       0,
       "Surface",
       "Fit a complete U-by-V sample grid to a NURBS surface"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Fit Math Samples to NURBS";
  ot->idname = "CURVE_OT_math_visualization_fit_nurbs";
  ot->description = "Fit sampled math curves or parameter surfaces with Blender's NURBS evaluator";
  ot->poll = math_visualization_fit_poll;
  ot->exec = curve_math_visualization_fit_nurbs_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_string(ot->srna,
                 "samples_object_name",
                 "MathSample",
                 64,
                 "Sample Object",
                 "Name of the mesh object containing formula samples");
  RNA_def_enum(ot->srna,
               "fit_kind",
               fit_kind_items,
               MATH_VISUALIZATION_FIT_CURVE,
               "Fit Type",
               "Whether the source samples represent a curve or a regular surface grid");
  RNA_def_int(ot->srna, "sample_u", 2, 2, 513, "Samples U", "Number of samples along U", 2, 128);
  RNA_def_int(ot->srna, "sample_v", 2, 2, 513, "Samples V", "Number of samples along V", 2, 128);
  RNA_def_int(ot->srna, "order", 4, 2, 6, "Order", "NURBS order (degree plus one)", 2, 6);
  RNA_def_float(ot->srna,
                "tolerance",
                0.001f,
                0.0f,
                1.0e6f,
                "Fit Tolerance",
                "Maximum fitting error in Blender scene units; zero uses a scale-based default",
                0.0f,
                1.0f);
  RNA_def_boolean(ot->srna, "cyclic_u", false, "Cyclic U", "The U samples omit the repeated seam");
  RNA_def_boolean(ot->srna, "cyclic_v", false, "Cyclic V", "The V samples omit the repeated seam");
}

}  // namespace blender
