/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Interactive differential geometry of the source curve/surface, with View Chips. */

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <limits>
#include <string>

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_differential_geometry.hh"
#include "BKE_idprop.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "GPU_immediate.hh"
#include "GPU_matrix.hh"
#include "GPU_state.hh"
#include "MEM_guardedalloc.h"
#include "RNA_access.hh"
#include "RNA_define.hh"
#include "WM_api.hh"
#include "WM_types.hh"

#include "curve_intern.hh"
#include "view_chip.hh"

namespace blender {
namespace dg = bke::differential_geometry;

struct DifferentialSample {
  double3 point{0}, du{0}, dv{0}, duu{0}, duv{0}, dvv{0}, d3{0};
  dg::CurveGeometry curve;
  dg::SurfaceGeometry surface;
  bool evaluated = false, is_surface = false, one_sided = false;
  std::string status;
};

static double3 differential_transform(const Object *ob, const double3 &v, const bool point)
{
  const auto &m = ob->object_to_world();
  double3 r;
  for (int axis = 0; axis < 3; axis++) {
    r[axis] = double(m[0][axis]) * v.x + double(m[1][axis]) * v.y + double(m[2][axis]) * v.z +
              (point ? double(m[3][axis]) : 0.0);
  }
  return r;
}

/** Normalized parameter derivatives; exact Bezier/poly derivatives and rational NURBS jets. */
static DifferentialSample differential_evaluate(
    Object *ob, Nurb *nu, const double u, const double v, bool world, bool reverse)
{
  DifferentialSample s;
  s.is_surface = nu && nu->pntsv > 1;
  if (!nu || !std::isfinite(u) || !std::isfinite(v) || u < 0 || u > 1 || v < 0 || v > 1) {
    s.status = "Invalid spline or parameter (expected 0..1)";
    return s;
  }
  if (nu->type == CU_NURBS) {
    if (!nu->bp || !nu->knotsu || nu->orderu < 2 || nu->orderu > nu->pntsu ||
        (s.is_surface && (!nu->knotsv || nu->orderv < 2 || nu->orderv > nu->pntsv)))
    {
      s.status = "Invalid NURBS knots or order";
      return s;
    }
    float lo, hi, vlo = 0, vhi = 0;
    BKE_nurbs_domain(nu, &lo, &hi, &vlo, &vhi);
    const double a = double(hi) - lo, b = double(vhi) - vlo;
    if (!(a > 0) || (s.is_surface && !(b > 0))) {
      s.status = "Empty NURBS domain";
      return s;
    }
    /* A periodic upper endpoint is the start of the next period. Use that right-hand span:
     * a repeated final knot can otherwise give the shared surface evaluator an empty span. */
    const double ku = lo + (s.is_surface && (nu->flagu & CU_NURB_CYCLIC) && u == 1 ? 0 : u) * a;
    const double kv = vlo + (s.is_surface && (nu->flagv & CU_NURB_CYCLIC) && v == 1 ? 0 : v) * b;
    if (s.is_surface) {
      bke::nurbs_deriv::Deriv3<double> d;
      if (!bke::nurbs_deriv::eval_surface(nu, ku, kv, d)) {
        s.status = "NURBS surface evaluation failed";
        return s;
      }
      s.point = d.point;
      s.du = d.du * a;
      s.dv = d.dv * b;
      s.duu = d.duu * (a * a);
      s.duv = d.duv * (a * b);
      s.dvv = d.dvv * (b * b);
    }
    else {
      bke::nurbs_deriv::CurveDeriv3<double> d;
      if (!bke::nurbs_deriv::eval_curve(nu, ku, d)) {
        s.status = "NURBS curve evaluation failed";
        return s;
      }
      s.point = d.point;
      s.du = d.d1 * a;
      s.duu = d.d2 * (a * a);
      s.d3 = d.d3 * (a * a * a);
    }
    /* The evaluator chooses the right span at knots. Say so whenever the requested derivative
     * order is not guaranteed continuous, rather than presenting a unique two-sided value. */
    auto at_knot = [](const float *knots, int count, int degree, double t, int order) {
      for (int i = degree + 1; i < count - degree - 1;) {
        int end = i + 1;
        while (end < count && knots[end] == knots[i]) {
          end++;
        }
        if (std::abs(t - knots[i]) < 1.0e-8 && degree - (end - i) < order) {
          return true;
        }
        i = end;
      }
      return false;
    };
    s.one_sided = at_knot(nu->knotsu, KNOTSU(nu), nu->orderu - 1, ku, s.is_surface ? 2 : 3) ||
                  (s.is_surface && at_knot(nu->knotsv, KNOTSV(nu), nu->orderv - 1, kv, 2));
  }
  else if (!s.is_surface && ELEM(nu->type, CU_BEZIER, CU_POLY)) {
    if ((nu->type == CU_BEZIER && !nu->bezt) || (nu->type == CU_POLY && !nu->bp)) {
      s.status = "Missing curve control points";
      return s;
    }
    const bool cyclic = nu->flagu & CU_NURB_CYCLIC;
    const int segments = nu->pntsu - (cyclic ? 0 : 1);
    if (segments < 1) {
      s.status = "A curve needs at least two points";
      return s;
    }
    const double f = u * segments;
    const int i = std::min(int(f), segments - 1), j = (i + 1) % nu->pntsu;
    const double t = f - i, q = 1 - t;
    if (nu->type == CU_BEZIER) {
      const double3 p0(nu->bezt[i].vec[1]), p1(nu->bezt[i].vec[2]);
      const double3 p2(nu->bezt[j].vec[0]), p3(nu->bezt[j].vec[1]);
      s.point = p0 * (q * q * q) + p1 * (3 * q * q * t) + p2 * (3 * q * t * t) + p3 * (t * t * t);
      s.du = ((p1 - p0) * (q * q) + (p2 - p1) * (2 * q * t) + (p3 - p2) * (t * t)) *
             (3 * segments);
      s.duu = ((p2 - 2 * p1 + p0) * q + (p3 - 2 * p2 + p1) * t) * (6 * segments * segments);
      s.d3 = (p3 - 3 * p2 + 3 * p1 - p0) * (6.0 * segments * segments * segments);
    }
    else {
      const double3 p0(nu->bp[i].vec), p1(nu->bp[j].vec);
      s.point = p0 * q + p1 * t;
      s.du = (p1 - p0) * segments;
    }
    s.one_sided = u > 0 && u < 1 && std::abs(f - std::round(f)) < 1.0e-8;
  }
  else {
    s.status = "Supported sources: NURBS surfaces; NURBS, Bezier and poly curves";
    return s;
  }
  if (world) {
    s.point = differential_transform(ob, s.point, true);
    for (double3 *d : {&s.du, &s.dv, &s.duu, &s.duv, &s.dvv, &s.d3}) {
      *d = differential_transform(ob, *d, false);
    }
  }
  s.evaluated = dg::finite(s.point);
  if (s.is_surface) {
    s.surface = dg::surface_geometry(s.du, s.dv, s.duu, s.duv, s.dvv, reverse);
    s.status = !s.surface.regular ? "Singular surface parameter: tangent plane undefined" :
               !s.surface.directions_defined ? "Umbilic: principal directions are not unique" :
                                               "Regular surface";
  }
  else {
    s.curve = dg::curve_geometry(s.du, s.duu, s.d3);
    s.status = !s.curve.regular       ? "Zero speed: tangent undefined" :
               !s.curve.frame_defined ? "Zero curvature: Frenet normal and torsion undefined" :
                                        "Regular curve";
  }
  if (s.one_sided) {
    s.status += "; one-sided derivatives at a segment boundary";
  }
  if (!nu->trims.is_empty()) {
    s.status += "; carrier surface (trim boundaries ignored)";
  }
  return s;
}

static Nurb *differential_spline(Object *ob, const int index)
{
  if (!ob || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF) || index < 0) {
    return nullptr;
  }
  return static_cast<Nurb *>(BLI_findlink(BKE_curve_nurbs_get(id_cast<Curve *>(ob->data)), index));
}

struct DifferentialLength {
  double value = 0, error = 0;
  bool converged = true;
  int evaluations = 0;
};

/** Integrate speed on each source span. Interior Gauss nodes avoid choosing either side of a
 * discontinuous derivative at a join; comparing a rule and its two halves estimates error. */
static DifferentialLength differential_length(Object *ob, Nurb *nu, const bool world)
{
  DifferentialLength r;
  if (!nu || nu->pntsv > 1) {
    r.converged = false;
    return r;
  }
  Vector<double> cuts;
  cuts.append(0);
  if (nu->type == CU_NURBS && nu->knotsu) {
    float lo, hi;
    BKE_nurbs_domain(nu, &lo, &hi, nullptr, nullptr);
    for (int i = nu->orderu; i < KNOTSU(nu) - nu->orderu; i++) {
      const double t = (double(nu->knotsu[i]) - lo) / (double(hi) - lo);
      if (t > cuts.last() && t < 1) {
        cuts.append(t);
      }
    }
  }
  else {
    const int segments = nu->pntsu - ((nu->flagu & CU_NURB_CYCLIC) ? 0 : 1);
    for (int i = 1; i < segments; i++) {
      cuts.append(double(i) / segments);
    }
  }
  cuts.append(1);
  auto integrate = [&](double a, double b) {
    static const double nodes[5] = {
        -0.906179845938664, -0.538469310105683, 0, 0.538469310105683, 0.906179845938664};
    static const double weights[5] = {0.236926885056189,
                                      0.478628670499366,
                                      0.568888888888889,
                                      0.478628670499366,
                                      0.236926885056189};
    double value = 0;
    for (int i = 0; i < 5; i++) {
      const auto s = differential_evaluate(
          ob, nu, (a + b) / 2 + nodes[i] * (b - a) / 2, 0.5, world, false);
      r.evaluations++;
      if (!s.evaluated || !std::isfinite(s.curve.speed)) {
        r.converged = false;
        continue;
      }
      value += weights[i] * s.curve.speed;
    }
    return value * (b - a) / 2;
  };
  std::function<double(double, double, double, int)> refine;
  refine = [&](double a, double b, double whole, int depth) {
    const double mid = (a + b) / 2;
    const double left = integrate(a, mid), right = integrate(mid, b);
    const double error = std::abs(left + right - whole);
    const bool within_tolerance = error < 1.0e-8 * ((b - a) + std::abs(left + right));
    if (within_tolerance || depth >= 12 || r.evaluations > 100000) {
      r.error += error;
      r.converged &= within_tolerance;
      return left + right;
    }
    return refine(a, mid, left, depth + 1) + refine(mid, b, right, depth + 1);
  };
  for (int i = 1; i < cuts.size(); i++) {
    r.value += refine(cuts[i - 1], cuts[i], integrate(cuts[i - 1], cuts[i]), 0);
  }
  return r;
}

enum DifferentialFieldMetric {
  DG_FIELD_GAUSSIAN = 0,
  DG_FIELD_MEAN = 1,
  DG_FIELD_PRINCIPAL_1 = 2,
  DG_FIELD_PRINCIPAL_2 = 3,
  DG_FIELD_METRIC_COUNT = 4,
};

static const char *differential_field_metric_name(const int metric)
{
  static const char *names[DG_FIELD_METRIC_COUNT] = {"K", "H", "k1", "k2"};
  return names[std::clamp(metric, 0, DG_FIELD_METRIC_COUNT - 1)];
}

struct DifferentialFieldVertex {
  double3 point{0}, normal{0};
  double values[DG_FIELD_METRIC_COUNT] = {0, 0, 0, 0};
  bool valid = false;
};

struct DifferentialField {
  int resolution = 48;
  Vector<DifferentialFieldVertex> vertices;
  int valid_samples = 0, invalid_samples = 0;
  int metric = DG_FIELD_GAUSSIAN;
  bool visible = false, range_fixed = false, computed = false, reverse = false;
  double min_value = -1, max_value = 1;
  double display_min = -1, display_max = 1;
  double sample_min = 0, sample_max = 0;
  int spline = 0;
  bool world = true;
  uint64_t fingerprint = 0;
};

struct DifferentialCurvePlot {
  int resolution = 128;
  Vector<double> curvature, torsion, curvature_valid, torsion_valid, connected;
  int valid_curvature = 0, valid_torsion = 0;
  bool visible = false, computed = false, world = true;
  double curvature_max = 1.0e-8, torsion_abs_max = 1.0e-8;
  uint64_t fingerprint = 0;
};

static uint64_t differential_curve_fingerprint(Object *ob, const Nurb *nu, const bool world)
{
  if (!ob || !nu || nu->pntsv > 1) {
    return 0;
  }
  uint64_t hash = 1469598103934665603ULL;
  auto add = [&](const uint32_t value) {
    hash ^= value;
    hash *= 1099511628211ULL;
  };
  add(uint32_t(nu->type));
  add(uint32_t(nu->pntsu));
  add(uint32_t(nu->flagu));
  add(uint32_t(nu->orderu));
  add(uint32_t(world));
  if (nu->type == CU_NURBS) {
    if (!nu->bp) {
      return 0;
    }
    for (int i = 0; i < nu->pntsu; i++) {
      for (int axis = 0; axis < 4; axis++) {
        add(std::bit_cast<uint32_t>(nu->bp[i].vec[axis]));
      }
    }
    for (int i = 0; nu->knotsu && i < KNOTSU(nu); i++) {
      add(std::bit_cast<uint32_t>(nu->knotsu[i]));
    }
  }
  else if (nu->type == CU_BEZIER) {
    if (!nu->bezt) {
      return 0;
    }
    for (int i = 0; i < nu->pntsu; i++) {
      for (int handle = 0; handle < 3; handle++) {
        for (int axis = 0; axis < 3; axis++) {
          add(std::bit_cast<uint32_t>(nu->bezt[i].vec[handle][axis]));
        }
      }
    }
  }
  else if (nu->type == CU_POLY) {
    if (!nu->bp) {
      return 0;
    }
    for (int i = 0; i < nu->pntsu; i++) {
      for (int axis = 0; axis < 4; axis++) {
        add(std::bit_cast<uint32_t>(nu->bp[i].vec[axis]));
      }
    }
  }
  else {
    return 0;
  }
  if (world) {
    const auto &matrix = ob->object_to_world();
    for (int row = 0; row < 4; row++) {
      for (int col = 0; col < 4; col++) {
        add(std::bit_cast<uint32_t>(matrix[row][col]));
      }
    }
  }
  return hash;
}

static void differential_curve_plot_rebuild(DifferentialCurvePlot &plot,
                                            Object *ob,
                                            Nurb *nu,
                                            const bool world)
{
  plot.curvature.clear();
  plot.torsion.clear();
  plot.curvature_valid.clear();
  plot.torsion_valid.clear();
  plot.connected.clear();
  plot.curvature_max = plot.torsion_abs_max = 1.0e-8;
  plot.valid_curvature = plot.valid_torsion = 0;
  plot.curvature.reserve(plot.resolution + 1);
  plot.torsion.reserve(plot.resolution + 1);
  plot.curvature_valid.reserve(plot.resolution + 1);
  plot.torsion_valid.reserve(plot.resolution + 1);
  plot.connected.reserve(plot.resolution + 1);
  Vector<double> boundaries;
  if (nu && nu->type == CU_NURBS && nu->knotsu) {
    float lo, hi;
    BKE_nurbs_domain(nu, &lo, &hi, nullptr, nullptr);
    if (hi > lo) {
      for (int i = nu->orderu; i < KNOTSU(nu) - nu->orderu;) {
        int end = i + 1;
        while (end < KNOTSU(nu) && nu->knotsu[end] == nu->knotsu[i]) {
          end++;
        }
        const double t = (double(nu->knotsu[i]) - lo) / (double(hi) - lo);
        if (t > 0 && t < 1 && nu->orderu - 1 - (end - i) < 3) {
          boundaries.append(t);
        }
        i = end;
      }
    }
  }
  else if (nu) {
    const int segments = nu->pntsu - ((nu->flagu & CU_NURB_CYCLIC) ? 0 : 1);
    for (int i = 1; i < segments; i++) {
      boundaries.append(double(i) / segments);
    }
  }
  for (int i = 0; i <= plot.resolution; i++) {
    const DifferentialSample sample = differential_evaluate(
        ob, nu, double(i) / plot.resolution, 0.5, world, false);
    const bool curvature_valid = sample.evaluated && sample.curve.regular &&
                                 std::isfinite(sample.curve.curvature);
    const bool torsion_valid = curvature_valid && sample.curve.frame_defined &&
                               std::isfinite(sample.curve.torsion);
    plot.curvature.append(curvature_valid ? sample.curve.curvature : 0.0);
    plot.torsion.append(torsion_valid ? sample.curve.torsion : 0.0);
    plot.curvature_valid.append(curvature_valid ? 1.0 : 0.0);
    plot.torsion_valid.append(torsion_valid ? 1.0 : 0.0);
    bool connected = i > 0;
    for (const double boundary : boundaries) {
      if (boundary > double(i - 1) / plot.resolution && boundary <= double(i) / plot.resolution) {
        connected = false;
        break;
      }
    }
    plot.connected.append(connected ? 1.0 : 0.0);
    plot.valid_curvature += curvature_valid;
    plot.valid_torsion += torsion_valid;
    if (curvature_valid) {
      plot.curvature_max = std::max(plot.curvature_max, sample.curve.curvature);
    }
    if (torsion_valid) {
      plot.torsion_abs_max = std::max(plot.torsion_abs_max, std::abs(sample.curve.torsion));
    }
  }
  plot.fingerprint = differential_curve_fingerprint(ob, nu, world);
  plot.world = world;
  plot.computed = true;
}

static void differential_curve_plot_publish(bContext *C,
                                            Object *ob,
                                            const DifferentialCurvePlot &plot,
                                            const int spline)
{
  IDProperty *group = bke::idprop::create_group("differential_curve_plot").release();
  auto number = [&](const char *key, const double value) {
    IDP_AddToGroup(group, bke::idprop::create(key, value).release());
  };
  IDP_AddToGroup(group, bke::idprop::create("source_object", &ob->id).release());
  IDP_AddToGroup(group, IDP_NewString("SOURCE_SPLINE_ANALYTIC_CURVE", "source"));
  IDP_AddToGroup(group, IDP_NewString("NORMALIZED_T_INCLUSIVE_0_1", "layout"));
  number("spline", spline);
  number("resolution", plot.resolution);
  number("world_space", plot.world);
  number("visible", plot.visible);
  number("curvature_max", plot.curvature_max);
  number("torsion_abs_max", plot.torsion_abs_max);
  number("valid_curvature", plot.valid_curvature);
  number("valid_torsion", plot.valid_torsion);
  number("source_revision", double(plot.fingerprint & ((1ULL << 52) - 1)));
  if (!plot.curvature.is_empty()) {
    IDP_AddToGroup(group, bke::idprop::create("curvature", plot.curvature.as_span()).release());
    IDP_AddToGroup(group, bke::idprop::create("torsion", plot.torsion.as_span()).release());
    IDP_AddToGroup(
        group, bke::idprop::create("curvature_valid", plot.curvature_valid.as_span()).release());
    IDP_AddToGroup(group,
                   bke::idprop::create("torsion_valid", plot.torsion_valid.as_span()).release());
    IDP_AddToGroup(group, bke::idprop::create("connected", plot.connected.as_span()).release());
  }
  IDP_ReplaceInGroup(IDP_EnsureProperties(&CTX_wm_manager(C)->id), group);
}

static void differential_curve_plot_settings(DifferentialCurvePlot &plot, wmOperator *op)
{
  plot.visible = RNA_boolean_get(op->ptr, "show_curve_plot");
  plot.resolution = RNA_int_get(op->ptr, "curve_plot_resolution");
}

static void differential_field_range_update(DifferentialField &field)
{
  field.sample_min = std::numeric_limits<double>::infinity();
  field.sample_max = -std::numeric_limits<double>::infinity();
  for (const DifferentialFieldVertex &vertex : field.vertices) {
    if (vertex.valid) {
      const double value = vertex.values[std::clamp(field.metric, 0, DG_FIELD_METRIC_COUNT - 1)];
      field.sample_min = std::min(field.sample_min, value);
      field.sample_max = std::max(field.sample_max, value);
    }
  }
  if (!field.valid_samples) {
    field.sample_min = field.sample_max = 0;
  }
  if (field.range_fixed) {
    field.display_min = field.min_value;
    field.display_max = field.max_value;
    return;
  }
  const double magnitude = std::max(
      {std::abs(field.sample_min), std::abs(field.sample_max), 1.0e-8});
  field.display_min = -magnitude;
  field.display_max = magnitude;
}

static uint64_t differential_field_fingerprint(Object *ob, const Nurb *nu, const bool world)
{
  if (!ob || !nu || nu->type != CU_NURBS || !nu->bp) {
    return 0;
  }
  uint64_t hash = 1469598103934665603ULL;
  auto add = [&](const uint32_t value) {
    hash ^= value;
    hash *= 1099511628211ULL;
  };
  add(uint32_t(nu->pntsu));
  add(uint32_t(nu->pntsv));
  add(uint32_t(nu->orderu));
  add(uint32_t(nu->orderv));
  add(uint32_t(nu->flagu));
  add(uint32_t(nu->flagv));
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    for (int axis = 0; axis < 4; axis++) {
      add(std::bit_cast<uint32_t>(nu->bp[i].vec[axis]));
    }
  }
  for (int i = 0; nu->knotsu && i < KNOTSU(nu); i++) {
    add(std::bit_cast<uint32_t>(nu->knotsu[i]));
  }
  for (int i = 0; nu->knotsv && i < KNOTSV(nu); i++) {
    add(std::bit_cast<uint32_t>(nu->knotsv[i]));
  }
  add(uint32_t(world));
  if (world) {
    const auto &matrix = ob->object_to_world();
    for (int row = 0; row < 4; row++) {
      for (int col = 0; col < 4; col++) {
        add(std::bit_cast<uint32_t>(matrix[row][col]));
      }
    }
  }
  return hash;
}

static void differential_field_rebuild(
    DifferentialField &field, Object *ob, Nurb *nu, const bool world, const bool reverse)
{
  field.vertices.clear();
  field.vertices.resize((field.resolution + 1) * (field.resolution + 1));
  field.valid_samples = 0;
  field.invalid_samples = 0;
  for (int j = 0; j <= field.resolution; j++) {
    for (int i = 0; i <= field.resolution; i++) {
      DifferentialFieldVertex &vertex = field.vertices[j * (field.resolution + 1) + i];
      const DifferentialSample sample = differential_evaluate(
          ob, nu, double(i) / field.resolution, double(j) / field.resolution, world, reverse);
      const bool finite_curvature = sample.surface.regular &&
                                    std::isfinite(sample.surface.gaussian) &&
                                    std::isfinite(sample.surface.mean) &&
                                    std::isfinite(sample.surface.k1) &&
                                    std::isfinite(sample.surface.k2);
      if (sample.evaluated && sample.is_surface && finite_curvature) {
        vertex.point = sample.point;
        vertex.normal = sample.surface.normal;
        vertex.values[DG_FIELD_GAUSSIAN] = sample.surface.gaussian;
        vertex.values[DG_FIELD_MEAN] = sample.surface.mean;
        vertex.values[DG_FIELD_PRINCIPAL_1] = sample.surface.k1;
        vertex.values[DG_FIELD_PRINCIPAL_2] = sample.surface.k2;
        vertex.valid = true;
        field.valid_samples++;
      }
      else {
        field.invalid_samples++;
      }
    }
  }
  field.fingerprint = differential_field_fingerprint(ob, nu, world);
  field.world = world;
  field.reverse = reverse;
  field.computed = true;
  differential_field_range_update(field);
}

static float4 differential_field_color(const double value,
                                       const double min_value,
                                       const double max_value)
{
  const float t = float(std::clamp((value - min_value) / (max_value - min_value), 0.0, 1.0));
  const float3 blue(0.12f, 0.31f, 0.78f), pale(0.94f, 0.9f, 0.72f), red(0.78f, 0.12f, 0.08f);
  const float3 color = t < 0.5f ? blue * (1 - t * 2) + pale * (t * 2) :
                                  pale * (1 - (t - 0.5f) * 2) + red * ((t - 0.5f) * 2);
  return float4(color, 0.78f);
}

static void differential_field_publish(bContext *C, Object *ob, const DifferentialField &field)
{
  IDProperty *group = bke::idprop::create_group("differential_field").release();
  auto number = [&](const char *key, const double value) {
    IDP_AddToGroup(group, bke::idprop::create(key, value).release());
  };
  IDP_AddToGroup(group, bke::idprop::create("source_object", &ob->id).release());
  IDP_AddToGroup(group, IDP_NewString("SOURCE_SPLINE_ANALYTIC_GRID", "source"));
  IDP_AddToGroup(group, IDP_NewString("V_ROWS_U_COLUMNS_INCLUSIVE_0_1", "layout"));
  IDP_AddToGroup(group, IDP_NewString("RIGHT_HAND_SPAN_AT_KNOTS", "derivative_side"));
  IDP_AddToGroup(group, IDP_NewString("CARRIER_WITHOUT_MODIFIERS_OR_TRIMS", "scope"));
  IDP_AddToGroup(group, IDP_NewString(differential_field_metric_name(field.metric), "metric"));
  number("resolution", field.resolution);
  number("rows", field.resolution + 1);
  number("columns", field.resolution + 1);
  number("spline", field.spline);
  number("world_space", field.world);
  number("reverse_normal", field.reverse);
  number("visible", field.visible);
  number("range_fixed", field.range_fixed);
  number("range_min", field.display_min);
  number("range_max", field.display_max);
  number("sample_min", field.sample_min);
  number("sample_max", field.sample_max);
  number("valid_samples", field.valid_samples);
  number("invalid_samples", field.invalid_samples);
  number("source_revision", double(field.fingerprint & ((1ULL << 52) - 1)));
  /* Arrays are row-major, v outside/u inside, including both normalized endpoints. Invalid
   * values have a separate mask, so a genuine zero is never confused with a failed evaluation. */
  Vector<double> values, valid;
  values.reserve(field.vertices.size());
  valid.reserve(field.vertices.size());
  for (const DifferentialFieldVertex &vertex : field.vertices) {
    values.append(vertex.values[field.metric]);
    valid.append(vertex.valid ? 1 : 0);
  }
  if (!values.is_empty()) {
    IDP_AddToGroup(group, bke::idprop::create("values", values.as_span()).release());
    IDP_AddToGroup(group, bke::idprop::create("valid", valid.as_span()).release());
  }
  IDP_ReplaceInGroup(IDP_EnsureProperties(&CTX_wm_manager(C)->id), group);
}

static void differential_field_settings(DifferentialField &field, wmOperator *op)
{
  field.visible = RNA_boolean_get(op->ptr, "show_field");
  field.metric = RNA_enum_get(op->ptr, "field_metric");
  field.resolution = RNA_int_get(op->ptr, "field_resolution");
  field.range_fixed = RNA_boolean_get(op->ptr, "field_range_fixed");
  field.min_value = RNA_float_get(op->ptr, "field_min");
  field.max_value = RNA_float_get(op->ptr, "field_max");
  field.spline = RNA_int_get(op->ptr, "spline");
  field.world = RNA_boolean_get(op->ptr, "world_space");
  field.reverse = RNA_boolean_get(op->ptr, "reverse_normal");
}

static bool differential_field_validate(wmOperator *op)
{
  const float min_value = RNA_float_get(op->ptr, "field_min");
  const float max_value = RNA_float_get(op->ptr, "field_max");
  if (RNA_boolean_get(op->ptr, "field_range_fixed") &&
      (!std::isfinite(min_value) || !std::isfinite(max_value) || !(min_value < max_value)))
  {
    BKE_report(op->reports, RPT_ERROR, "The fixed field range needs finite minimum < maximum");
    return false;
  }
  return true;
}

static void differential_publish(bContext *C,
                                 Object *ob,
                                 wmOperator *op,
                                 const DifferentialSample &s,
                                 const DifferentialLength *length = nullptr)
{
  IDProperty *group = bke::idprop::create_group("differential_geometry").release();
  auto number = [&](const char *key, double value) {
    IDP_AddToGroup(group, bke::idprop::create(key, value).release());
  };
  auto vec = [&](const char *key, const double3 &value) {
    IDP_AddToGroup(group, bke::idprop::create(key, Span<double>(value, 3)).release());
  };
  IDP_AddToGroup(group, IDP_NewString(ob->id.name + 2, "object"));
  IDP_AddToGroup(group, bke::idprop::create("source_object", &ob->id).release());
  IDP_AddToGroup(group, IDP_NewString(s.status.c_str(), "status"));
  IDP_AddToGroup(group, IDP_NewString("SOURCE_SPLINE_ANALYTIC", "source"));
  for (const char *key : {"u", "v", "display_scale"}) {
    number(key, RNA_float_get(op->ptr, key));
  }
  number("spline", RNA_int_get(op->ptr, "spline"));
  number("world_space", RNA_boolean_get(op->ptr, "world_space"));
  number("reverse_normal", RNA_boolean_get(op->ptr, "reverse_normal"));
  number("show_field", RNA_boolean_get(op->ptr, "show_field"));
  number("field_metric", RNA_enum_get(op->ptr, "field_metric"));
  number("field_resolution", RNA_int_get(op->ptr, "field_resolution"));
  number("field_range_fixed", RNA_boolean_get(op->ptr, "field_range_fixed"));
  number("field_min", RNA_float_get(op->ptr, "field_min"));
  number("field_max", RNA_float_get(op->ptr, "field_max"));
  number("show_curve_plot", RNA_boolean_get(op->ptr, "show_curve_plot"));
  number("curve_plot_resolution", RNA_int_get(op->ptr, "curve_plot_resolution"));
  IDP_AddToGroup(
      group,
      IDP_NewString(differential_field_metric_name(RNA_enum_get(op->ptr, "field_metric")),
                    "field_metric_name"));
  number("is_surface", s.is_surface);
  number("evaluated", s.evaluated);
  number("one_sided", s.one_sided);
  number("arc_length_measured", length != nullptr);
  if (length) {
    number("arc_length", length->value);
    number("arc_length_error_estimate", length->error);
    number("arc_length_converged", length->converged);
    number("arc_length_evaluations", length->evaluations);
  }
  vec("point", s.point);
  vec("du", s.du);
  vec("dv", s.dv);
  vec("duu", s.duu);
  vec("duv", s.duv);
  vec("dvv", s.dvv);
  vec("d3", s.d3);
  if (s.is_surface) {
    const auto &r = s.surface;
    number("regular", r.regular);
    number("directions_defined", r.directions_defined);
    number("E", r.E);
    number("F", r.F);
    number("G", r.G);
    number("e", r.e);
    number("f", r.f);
    number("g", r.g);
    number("K", r.gaussian);
    number("H", r.mean);
    number("k1", r.k1);
    number("k2", r.k2);
    vec("normal", r.normal);
    vec("tangent_u", r.tangent_u);
    vec("tangent_v", r.tangent_v);
    vec("principal_1", r.principal_1);
    vec("principal_2", r.principal_2);
  }
  else {
    const auto &r = s.curve;
    number("regular", r.regular);
    number("frame_defined", r.frame_defined);
    number("speed", r.speed);
    number("curvature", r.curvature);
    number("torsion", r.torsion);
    vec("tangent", r.tangent);
    vec("normal", r.normal);
    vec("binormal", r.binormal);
  }
  IDP_ReplaceInGroup(IDP_EnsureProperties(&CTX_wm_manager(C)->id), group);
}

static bool differential_poll(bContext *C)
{
  Object *ob = CTX_data_active_object(C);
  return ob && ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF) && ob->mode == OB_MODE_OBJECT;
}

static wmOperatorStatus differential_exec(bContext *C, wmOperator *op)
{
  if (!differential_field_validate(op)) {
    return OPERATOR_CANCELLED;
  }
  Object *ob = CTX_data_active_object(C);
  Nurb *nu = differential_spline(ob, RNA_int_get(op->ptr, "spline"));
  DifferentialField field;
  differential_field_settings(field, op);
  const DifferentialSample s = differential_evaluate(ob,
                                                     nu,
                                                     RNA_float_get(op->ptr, "u"),
                                                     RNA_float_get(op->ptr, "v"),
                                                     RNA_boolean_get(op->ptr, "world_space"),
                                                     RNA_boolean_get(op->ptr, "reverse_normal"));
  if (field.visible && !s.is_surface && s.evaluated) {
    BKE_report(op->reports, RPT_ERROR, "Curvature fields require a NURBS surface");
    return OPERATOR_CANCELLED;
  }
  DifferentialCurvePlot curve_plot;
  differential_curve_plot_settings(curve_plot, op);
  if (curve_plot.visible && s.is_surface && s.evaluated) {
    BKE_report(op->reports, RPT_ERROR, "Curve plots require a source curve");
    return OPERATOR_CANCELLED;
  }
  if (field.visible && s.evaluated && s.is_surface) {
    differential_field_rebuild(field,
                               ob,
                               nu,
                               RNA_boolean_get(op->ptr, "world_space"),
                               RNA_boolean_get(op->ptr, "reverse_normal"));
  }
  differential_field_publish(C, ob, field);
  if (curve_plot.visible && s.evaluated && !s.is_surface) {
    differential_curve_plot_rebuild(curve_plot, ob, nu, RNA_boolean_get(op->ptr, "world_space"));
  }
  differential_curve_plot_publish(C, ob, curve_plot, RNA_int_get(op->ptr, "spline"));
  const bool measure = s.evaluated && !s.is_surface && RNA_boolean_get(op->ptr, "measure_length");
  const auto length = measure ?
                          differential_length(ob, nu, RNA_boolean_get(op->ptr, "world_space")) :
                          DifferentialLength{};
  differential_publish(C, ob, op, s, measure ? &length : nullptr);
  if (!s.evaluated) {
    BKE_report(op->reports, RPT_ERROR, s.status.c_str());
    return OPERATOR_CANCELLED;
  }
  WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
  return OPERATOR_FINISHED;
}

struct DifferentialProbe {
  Object *ob = nullptr;
  ARegion *region = nullptr;
  ARegionType *region_type = nullptr;
  wmOperator *op = nullptr;
  void *draw_view = nullptr, *draw_pixel = nullptr;
  DifferentialSample sample;
  DifferentialLength length;
  DifferentialField field;
  DifferentialCurvePlot curve_plot;
  Vector<int> chip_ids;
  Vector<std::string> texts;
  Vector<float2> centers;
  int hot = -1, editing = -1;
  std::string text;
  float2 mouse{0};
  bool pinned = false, frame = true, circle = false, world = true, reverse = false;
  bool measure_length = false, length_cached = false;
  bool field_snapshot_dirty = false;
  bool curve_plot_snapshot_dirty = false;
  float u = 0.5f, v = 0.5f, scale = 1;
};

static void differential_update(bContext *C, DifferentialProbe &p)
{
  RNA_float_set(p.op->ptr, "u", p.u);
  RNA_float_set(p.op->ptr, "v", p.v);
  RNA_float_set(p.op->ptr, "display_scale", p.scale);
  RNA_boolean_set(p.op->ptr, "world_space", p.world);
  RNA_boolean_set(p.op->ptr, "reverse_normal", p.reverse);
  RNA_boolean_set(p.op->ptr, "show_field", p.field.visible);
  RNA_enum_set(p.op->ptr, "field_metric", p.field.metric);
  RNA_int_set(p.op->ptr, "field_resolution", p.field.resolution);
  RNA_boolean_set(p.op->ptr, "field_range_fixed", p.field.range_fixed);
  RNA_float_set(p.op->ptr, "field_min", float(p.field.min_value));
  RNA_float_set(p.op->ptr, "field_max", float(p.field.max_value));
  RNA_boolean_set(p.op->ptr, "show_curve_plot", p.curve_plot.visible);
  RNA_int_set(p.op->ptr, "curve_plot_resolution", p.curve_plot.resolution);
  p.sample = differential_evaluate(p.ob,
                                   differential_spline(p.ob, RNA_int_get(p.op->ptr, "spline")),
                                   p.u,
                                   p.v,
                                   p.world,
                                   p.reverse);
  RNA_boolean_set(p.op->ptr, "measure_length", p.measure_length);
  if (p.measure_length && !p.sample.is_surface && !p.length_cached) {
    p.length = differential_length(
        p.ob, differential_spline(p.ob, RNA_int_get(p.op->ptr, "spline")), p.world);
    p.length_cached = true;
  }
  if (p.field.visible && p.sample.evaluated && p.sample.is_surface) {
    Nurb *nu = differential_spline(p.ob, RNA_int_get(p.op->ptr, "spline"));
    bool rebuilt = false;
    if (nu && (!p.field.computed || p.field.reverse != p.reverse ||
               p.field.fingerprint != differential_field_fingerprint(p.ob, nu, p.world)))
    {
      differential_field_rebuild(p.field, p.ob, nu, p.world, p.reverse);
      rebuilt = true;
    }
    else {
      differential_field_range_update(p.field);
    }
    p.field_snapshot_dirty |= rebuilt;
  }
  else if (!p.sample.evaluated || !p.sample.is_surface) {
    p.field.vertices.clear();
    p.field.valid_samples = p.field.invalid_samples = 0;
    p.field.computed = false;
    p.field_snapshot_dirty = true;
  }
  if (p.field_snapshot_dirty) {
    p.field.world = p.world;
    p.field.reverse = p.reverse;
    differential_field_publish(C, p.ob, p.field);
    p.field_snapshot_dirty = false;
  }
  if (p.curve_plot.visible && p.sample.evaluated && !p.sample.is_surface) {
    Nurb *nu = differential_spline(p.ob, RNA_int_get(p.op->ptr, "spline"));
    if (nu && (!p.curve_plot.computed || p.curve_plot.world != p.world ||
               p.curve_plot.fingerprint != differential_curve_fingerprint(p.ob, nu, p.world)))
    {
      differential_curve_plot_rebuild(p.curve_plot, p.ob, nu, p.world);
      p.curve_plot_snapshot_dirty = true;
    }
  }
  else if (!p.sample.evaluated || p.sample.is_surface) {
    p.curve_plot.computed = false;
    p.curve_plot_snapshot_dirty = true;
  }
  if (p.curve_plot_snapshot_dirty) {
    p.curve_plot.world = p.world;
    differential_curve_plot_publish(C, p.ob, p.curve_plot, RNA_int_get(p.op->ptr, "spline"));
    p.curve_plot_snapshot_dirty = false;
  }
  differential_publish(
      C, p.ob, p.op, p.sample, p.measure_length && !p.sample.is_surface ? &p.length : nullptr);
  ED_region_tag_redraw(p.region);
  WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, nullptr);
}

static double3 differential_world(const DifferentialProbe &p, const double3 &point)
{
  return p.world ? point : differential_transform(p.ob, point, true);
}

static bool differential_project(const DifferentialProbe &p, const double3 &point, float2 &xy)
{
  const float3 co(differential_world(p, point));
  return ED_view3d_project_float_global(p.region, co, xy, V3D_PROJ_TEST_CLIP_NEAR) ==
         V3D_PROJ_RET_OK;
}

static void differential_layout(DifferentialProbe &p)
{
  p.texts.clear();
  p.chip_ids.clear();
  char text[96];
  auto add = [&](const int id, const char *label) {
    p.chip_ids.append(id);
    p.texts.append(label);
  };
  SNPRINTF(text, "U %.4f", p.u);
  add(0, text);
  SNPRINTF(text, "V %.4f", p.v);
  add(1, text);
  add(2, p.pinned ? "Pinned" : "Follow");
  add(3, p.frame ? "Frame on" : "Frame off");
  add(4, p.circle ? "Circle on" : "Circle off");
  add(5, p.world ? "World" : "Local");
  add(6, p.reverse ? "Normal -" : "Normal +");
  SNPRINTF(text, "Scale %.3g", p.scale);
  add(7, text);
  add(8, "Create");
  add(9, "Close");
  add(10, p.measure_length ? "Length on" : "Length off");
  if (p.sample.is_surface) {
    add(11, p.field.visible ? "Field on" : "Field off");
    SNPRINTF(text, "%s field", differential_field_metric_name(p.field.metric));
    add(12, text);
    add(13, p.field.range_fixed ? "Range fixed" : "Range auto");
    SNPRINTF(text, "Min %.4g", p.field.range_fixed ? p.field.min_value : p.field.display_min);
    add(14, text);
    SNPRINTF(text, "Max %.4g", p.field.range_fixed ? p.field.max_value : p.field.display_max);
    add(15, text);
  }
  else {
    add(16, p.curve_plot.visible ? "κ/τ plot on" : "κ/τ plot off");
  }
  p.centers.resize(p.texts.size());
  float x = 18.0f * UI_SCALE_FAC, y = 44.0f * UI_SCALE_FAC;
  for (int i = 0; i < p.texts.size(); i++) {
    const bool editing = p.editing == p.chip_ids[i];
    const char *label = editing ? p.text.c_str() : p.texts[i].c_str();
    const float2 size = ED_view_chip_size(label, editing);
    if (x + size.x > p.region->winx - 18 * UI_SCALE_FAC) {
      x = 18 * UI_SCALE_FAC;
      y += 24 * UI_SCALE_FAC;
    }
    p.centers[i] = float2(x + 0.5f * size.x, y);
    x += size.x + 7 * UI_SCALE_FAC;
  }
}

static float4 differential_curve_plot_rect(const DifferentialProbe &p)
{
  const float scale = UI_SCALE_FAC;
  const float x = 64.0f * scale;
  const float width = std::min(310.0f * scale,
                               std::max(180.0f * scale, p.region->winx - x - 18 * scale));
  const float height = 150.0f * scale;
  const float y = std::max(170.0f * scale, p.region->winy - height - 100.0f * scale);
  return float4(x, y, width, height);
}

static bool differential_curve_plot_hit(const DifferentialProbe &p, const float2 &mouse)
{
  const float4 rect = differential_curve_plot_rect(p);
  return mouse.x >= rect.x && mouse.x <= rect.x + rect.z && mouse.y >= rect.y &&
         mouse.y <= rect.y + rect.w;
}

static double differential_curve_plot_parameter(const DifferentialProbe &p, const float2 &mouse)
{
  const float4 rect = differential_curve_plot_rect(p);
  const double left = rect.x + 38.0f * UI_SCALE_FAC;
  const double right = rect.x + rect.z - 12.0f * UI_SCALE_FAC;
  return std::clamp((double(mouse.x) - left) / std::max(right - left, 1.0), 0.0, 1.0);
}

static void differential_draw_curve_plot(const DifferentialProbe &p)
{
  if (!p.curve_plot.visible || !p.curve_plot.computed) {
    return;
  }
  const float4 rect = differential_curve_plot_rect(p);
  const float scale = UI_SCALE_FAC;
  const float left = rect.x + 38.0f * scale;
  const float right = rect.x + rect.z - 12.0f * scale;
  const float graph_width = right - left;
  const float low_y = rect.y + 20.0f * scale;
  const float graph_height = 43.0f * scale;
  const float panel_gap = 16.0f * scale;
  const float top_y = low_y + graph_height + panel_gap;
  const GPUBlend old_blend = GPU_blend_get();
  GPU_blend(GPU_BLEND_ALPHA);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor4f(0.035f, 0.045f, 0.065f, 0.84f);
  immBegin(GPU_PRIM_TRI_FAN, 4);
  immVertex2f(pos, rect.x, rect.y);
  immVertex2f(pos, rect.x + rect.z, rect.y);
  immVertex2f(pos, rect.x + rect.z, rect.y + rect.w);
  immVertex2f(pos, rect.x, rect.y + rect.w);
  immEnd();
  immUniformColor4f(0.58f, 0.62f, 0.69f, 0.50f);
  immBegin(GPU_PRIM_LINES, 36);
  for (int i = 0; i <= 4; i++) {
    const float x = left + graph_width * float(i) / 4.0f;
    immVertex2f(pos, x, low_y);
    immVertex2f(pos, x, low_y + graph_height);
    immVertex2f(pos, x, top_y);
    immVertex2f(pos, x, top_y + graph_height);
    if (i < 4) {
      const float y0 = low_y + graph_height * float(i) / 4.0f;
      const float y1 = top_y + graph_height * float(i) / 4.0f;
      immVertex2f(pos, left, y0);
      immVertex2f(pos, right, y0);
      immVertex2f(pos, left, y1);
      immVertex2f(pos, right, y1);
    }
  }
  immEnd();

  const int samples = p.curve_plot.resolution + 1;
  auto draw_series = [&](const Vector<double> &values,
                         const Vector<double> &valid,
                         const double min_value,
                         const double max_value,
                         const float y,
                         const bool signed_range,
                         const float4 &color) {
    immUniformColor4fv(color);
    immBeginAtMost(GPU_PRIM_LINES, uint(p.curve_plot.resolution * 2));
    for (int i = 1; i < samples; i++) {
      if (valid[i - 1] == 0 || valid[i] == 0 || p.curve_plot.connected[i] == 0) {
        continue;
      }
      const float x0 = left + graph_width * float(i - 1) / p.curve_plot.resolution;
      const float x1 = left + graph_width * float(i) / p.curve_plot.resolution;
      auto map_y = [&](const double value) {
        const double normalized = signed_range ? 0.5 + 0.5 * value / max_value :
                                                 (value - min_value) / (max_value - min_value);
        return y + graph_height * float(std::clamp(normalized, 0.0, 1.0));
      };
      immVertex2f(pos, x0, map_y(values[i - 1]));
      immVertex2f(pos, x1, map_y(values[i]));
    }
    immEnd();
  };
  draw_series(p.curve_plot.curvature,
              p.curve_plot.curvature_valid,
              0.0,
              p.curve_plot.curvature_max,
              low_y,
              false,
              float4(0.32f, 0.85f, 0.98f, 1.0f));
  draw_series(p.curve_plot.torsion,
              p.curve_plot.torsion_valid,
              -p.curve_plot.torsion_abs_max,
              p.curve_plot.torsion_abs_max,
              top_y,
              true,
              float4(1.0f, 0.72f, 0.25f, 1.0f));

  const float cursor_x = left + graph_width * p.u;
  immUniformColor4f(1.0f, 0.92f, 0.52f, 0.95f);
  immBegin(GPU_PRIM_LINES, 4);
  immVertex2f(pos, cursor_x, low_y);
  immVertex2f(pos, cursor_x, low_y + graph_height);
  immVertex2f(pos, cursor_x, top_y);
  immVertex2f(pos, cursor_x, top_y + graph_height);
  immEnd();
  immUnbindProgram();
  GPU_blend(old_blend);

  const int font = BLF_default();
  BLF_size(font, 11.0f * scale);
  BLF_color4f(font, 1, 1, 1, 0.96f);
  char label[160];
  SNPRINTF(label,
           "Curvature 0..%.5g  (%d/%d)",
           p.curve_plot.curvature_max,
           p.curve_plot.valid_curvature,
           samples);
  BLF_position(font, rect.x + 6 * scale, low_y + graph_height + 3 * scale, 0);
  BLF_draw(font, label, strlen(label));
  SNPRINTF(label,
           "Torsion ±%.5g  (%d/%d)",
           p.curve_plot.torsion_abs_max,
           p.curve_plot.valid_torsion,
           samples);
  BLF_position(font, rect.x + 6 * scale, top_y + graph_height + 6 * scale, 0);
  BLF_draw(font, label, strlen(label));
  BLF_color4f(font, 1, 1, 1, 0.85f);
  BLF_position(font, left, rect.y + 3 * scale, 0);
  BLF_draw(font, "t: 0", 4);
  BLF_position(font, right - 30 * scale, rect.y + 3 * scale, 0);
  BLF_draw(font, "1", 1);
}

static void differential_draw_field_legend(const DifferentialProbe &p)
{
  if (!p.field.visible || !p.field.computed) {
    return;
  }
  constexpr int segments = 48;
  const float x = 18.0f * UI_SCALE_FAC;
  const float y = p.centers.last().y + 22.0f * UI_SCALE_FAC;
  const float width = 170.0f * UI_SCALE_FAC;
  const float height = 12.0f * UI_SCALE_FAC;
  const GPUBlend old_blend = GPU_blend_get();
  GPU_blend(GPU_BLEND_ALPHA);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);
  const uint color = GPU_vertformat_attr_add(
      format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_SMOOTH_COLOR);
  immBegin(GPU_PRIM_TRIS, segments * 6);
  auto vertex = [&](float px, float py, const float4 &rgba) {
    immAttr4fv(color, rgba);
    immVertex2f(pos, px, py);
  };
  for (int i = 0; i < segments; i++) {
    const float t0 = float(i) / segments, t1 = float(i + 1) / segments;
    const float x0 = x + width * t0, x1 = x + width * t1;
    const float4 c0 = differential_field_color(
        p.field.display_min + (p.field.display_max - p.field.display_min) * t0,
        p.field.display_min,
        p.field.display_max);
    const float4 c1 = differential_field_color(
        p.field.display_min + (p.field.display_max - p.field.display_min) * t1,
        p.field.display_min,
        p.field.display_max);
    vertex(x0, y, c0);
    vertex(x0, y + height, c0);
    vertex(x1, y + height, c1);
    vertex(x0, y, c0);
    vertex(x1, y + height, c1);
    vertex(x1, y, c1);
  }
  immEnd();
  immUnbindProgram();
  GPU_blend(old_blend);
  char label[200];
  SNPRINTF(label,
           "%s %s [%.5g, %.5g]  %d valid / %d invalid",
           differential_field_metric_name(p.field.metric),
           p.field.range_fixed ? "fixed" : "auto",
           p.field.display_min,
           p.field.display_max,
           p.field.valid_samples,
           p.field.invalid_samples);
  const int font = BLF_default();
  BLF_size(font, 11.0f * UI_SCALE_FAC);
  BLF_color4f(font, 1, 1, 1, 0.95f);
  BLF_position(font, x + width + 8 * UI_SCALE_FAC, y + 1 * UI_SCALE_FAC, 0);
  BLF_draw(font, label, strlen(label));
}

static void differential_draw_pixel(const bContext *C, ARegion *region, void *arg)
{
  DifferentialProbe &p = *static_cast<DifferentialProbe *>(arg);
  if (region != p.region || CTX_data_active_object(C) != p.ob) {
    return;
  }
  differential_layout(p);
  Vector<double> chips;
  for (int i = 0; i < p.texts.size(); i++) {
    const int id = p.chip_ids[i];
    ViewChipLook look;
    look.style = id < 2 || id == 7 || id == 14 || id == 15 ? VIEW_CHIP_VALUE : VIEW_CHIP_ACTION;
    look.enabled = (!ELEM(id, 1, 6) || p.sample.is_surface) &&
                   (id != 10 || !p.sample.is_surface) &&
                   (!(id >= 11 && id <= 15) || p.field.visible || id == 11);
    look.hot = id == p.hot;
    look.editing = id == p.editing;
    ED_view_chip_draw_look(p.centers[i], look.editing ? p.text.c_str() : p.texts[i].c_str(), look);
    chips.extend({double(p.centers[i].x + p.region->winrct.xmin),
                  double(p.centers[i].y + p.region->winrct.ymin),
                  double(id)});
  }
  /* Also useful to GUI automation: window-space centers from the real chip layout. */
  IDP_ReplaceInGroup(IDP_EnsureProperties(&CTX_wm_manager(C)->id),
                     bke::idprop::create("differential_chips", chips.as_span()).release());
  differential_draw_field_legend(p);
  differential_draw_curve_plot(p);
  if (p.curve_plot.visible) {
    const float4 rect = differential_curve_plot_rect(p);
    Vector<double> bounds;
    bounds.extend({double(rect.x + p.region->winrct.xmin),
                   double(rect.y + p.region->winrct.ymin),
                   double(rect.z),
                   double(rect.w)});
    IDP_ReplaceInGroup(IDP_EnsureProperties(&CTX_wm_manager(C)->id),
                       bke::idprop::create("differential_plot_rect", bounds.as_span()).release());
  }
  else if (IDProperty *plot_rect = IDP_GetPropertyFromGroup(
               IDP_EnsureProperties(&CTX_wm_manager(C)->id), "differential_plot_rect"))
  {
    IDP_FreeFromGroup(IDP_EnsureProperties(&CTX_wm_manager(C)->id), plot_rect);
  }
  float2 anchor;
  if (!p.sample.evaluated || !differential_project(p, p.sample.point, anchor)) {
    anchor = float2(p.region->winx * 0.5f, p.region->winy * 0.5f);
  }
  char rows[6][200];
  STRNCPY(rows[0], p.sample.status.c_str());
  if (p.sample.is_surface) {
    SNPRINTF(rows[1], "K %.7g   H %.7g", p.sample.surface.gaussian, p.sample.surface.mean);
    SNPRINTF(rows[2], "k1 %.7g   k2 %.7g", p.sample.surface.k1, p.sample.surface.k2);
    SNPRINTF(rows[3],
             "I: E %.5g  F %.5g  G %.5g",
             p.sample.surface.E,
             p.sample.surface.F,
             p.sample.surface.G);
    SNPRINTF(rows[4],
             "II: e %.5g  f %.5g  g %.5g",
             p.sample.surface.e,
             p.sample.surface.f,
             p.sample.surface.g);
    if (p.field.visible && p.field.computed) {
      SNPRINTF(rows[5],
               "%s field; %d valid, %d undefined samples",
               differential_field_metric_name(p.field.metric),
               p.field.valid_samples,
               p.field.invalid_samples);
    }
    else {
      STRNCPY(rows[5], "Field disabled");
    }
  }
  else {
    SNPRINTF(rows[1], "Curvature %.7g", p.sample.curve.curvature);
    SNPRINTF(rows[2],
             "Torsion %s",
             p.sample.curve.frame_defined ? std::to_string(p.sample.curve.torsion).c_str() :
                                            "undefined");
    SNPRINTF(rows[3], "Speed %.7g", p.sample.curve.speed);
    if (p.measure_length) {
      SNPRINTF(rows[3],
               "Arc length %.8g (est. error %.2g)%s",
               p.length.value,
               p.length.error,
               p.length.converged ? "" : " [budget reached]");
    }
    SNPRINTF(rows[4], "%s coordinates; source spline derivatives", p.world ? "World" : "Local");
    rows[5][0] = '\0';
  }
  if (!p.sample.evaluated ||
      (p.sample.is_surface ? !p.sample.surface.regular : !p.sample.curve.regular))
  {
    for (int i = 1; i < (p.sample.is_surface ? 6 : 5); i++) {
      STRNCPY(rows[i], "Undefined at this sample");
    }
  }
  for (int i = 0; i < (p.sample.is_surface ? 6 : 5); i++) {
    ViewChipLook look;
    look.style = VIEW_CHIP_VALUE;
    look.measured = true;
    look.warn = i == 0 && (!p.sample.evaluated || p.sample.one_sided);
    const float2 size = ED_view_chip_size(rows[i]);
    const float x = std::clamp(anchor.x + 20 * UI_SCALE_FAC + size.x / 2,
                               size.x / 2,
                               std::max(size.x / 2, p.region->winx - size.x / 2));
    const float y = std::clamp(anchor.y + (96 - i * 22) * UI_SCALE_FAC,
                               90 * UI_SCALE_FAC,
                               std::max(90 * UI_SCALE_FAC, p.region->winy - 20 * UI_SCALE_FAC));
    ED_view_chip_draw_look(float2(x, y), rows[i], look);
  }
}

static void differential_draw_view(const bContext *C, ARegion *region, void *arg)
{
  const DifferentialProbe &p = *static_cast<DifferentialProbe *>(arg);
  if (region != p.region || CTX_data_active_object(C) != p.ob) {
    return;
  }
  const auto &s = p.sample;
  if (!s.evaluated) {
    return;
  }
  const GPUDepthTest old_depth = GPU_depth_test_get();
  const GPUBlend old_blend = GPU_blend_get();
  const bool old_depth_mask = GPU_depth_mask_get();
  if (p.field.visible && p.field.computed && p.field.valid_samples >= 3) {
    GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
    GPU_depth_mask(true);
    GPU_blend(GPU_BLEND_ALPHA);
    GPU_matrix_push_projection();
    /* The analytic grid is denser than the viewport NURBS display mesh. Keep the field visibly
     * in front of that approximation on grazing angles, where one overlay unit may still z-fight.
     */
    ED_view3d_polygon_offset(static_cast<RegionView3D *>(region->regiondata), 4.0f);
    GPUVertFormat *format = immVertexFormat();
    const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    const uint color = GPU_vertformat_attr_add(
        format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
    immBindBuiltinProgram(GPU_SHADER_3D_SMOOTH_COLOR);
    const int side = p.field.resolution + 1;
    immBeginAtMost(GPU_PRIM_TRIS, uint(p.field.resolution * p.field.resolution * 6));
    auto triangle = [&](const DifferentialFieldVertex &a,
                        const DifferentialFieldVertex &b,
                        const DifferentialFieldVertex &c) {
      if (!a.valid || !b.valid || !c.valid) {
        return;
      }
      for (const DifferentialFieldVertex *vertex : {&a, &b, &c}) {
        const float4 rgba = differential_field_color(
            vertex->values[p.field.metric], p.field.display_min, p.field.display_max);
        const float3 position(differential_world(p, vertex->point));
        immAttr4fv(color, rgba);
        immVertex3fv(pos, position);
      }
    };
    for (int j = 0; j < p.field.resolution; j++) {
      for (int i = 0; i < p.field.resolution; i++) {
        const DifferentialFieldVertex &a = p.field.vertices[j * side + i];
        const DifferentialFieldVertex &b = p.field.vertices[j * side + i + 1];
        const DifferentialFieldVertex &c = p.field.vertices[(j + 1) * side + i + 1];
        const DifferentialFieldVertex &d = p.field.vertices[(j + 1) * side + i];
        triangle(a, b, c);
        triangle(a, c, d);
      }
    }
    immEnd();
    immUnbindProgram();
    ED_view3d_polygon_offset(static_cast<RegionView3D *>(region->regiondata), 0.0f);
    GPU_matrix_pop_projection();
  }
  GPU_depth_mask(false);
  GPU_blend(GPU_BLEND_NONE);
  GPU_depth_test(GPU_DEPTH_NONE);
  const uint pos = GPU_vertformat_attr_add(
      immVertexFormat(), "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  auto line = [&](double3 a, double3 b, float r, float g, float blue) {
    const float3 wa(differential_world(p, a)), wb(differential_world(p, b));
    immUniformColor3f(r, g, blue);
    immBegin(GPU_PRIM_LINES, 2);
    immVertex3fv(pos, wa);
    immVertex3fv(pos, wb);
    immEnd();
  };
  auto axis = [&](double3 direction, float r, float g, float b) {
    line(s.point, s.point + direction * double(p.scale), r, g, b);
  };
  if (p.frame && s.is_surface && s.surface.regular) {
    axis(s.surface.normal, 0.3f, 0.6f, 1);
    axis(s.surface.tangent_u, 1, 0.3f, 0.3f);
    axis(s.surface.tangent_v, 0.3f, 1, 0.4f);
    const double3 a = s.surface.tangent_u * (0.5 * p.scale);
    const double3 b = s.surface.tangent_v * (0.5 * p.scale);
    line(s.point - a - b, s.point + a - b, 0.35f, 0.65f, 0.9f);
    line(s.point + a - b, s.point + a + b, 0.35f, 0.65f, 0.9f);
    line(s.point + a + b, s.point - a + b, 0.35f, 0.65f, 0.9f);
    line(s.point - a + b, s.point - a - b, 0.35f, 0.65f, 0.9f);
    if (s.surface.directions_defined) {
      axis(s.surface.principal_1, 1, 0.8f, 0.15f);
      axis(s.surface.principal_2, 0.9f, 0.4f, 1);
    }
  }
  if (p.frame && !s.is_surface && s.curve.regular) {
    axis(s.curve.tangent, 1, 0.3f, 0.3f);
    if (s.curve.frame_defined) {
      axis(s.curve.normal, 0.3f, 1, 0.4f);
      axis(s.curve.binormal, 0.3f, 0.6f, 1);
    }
  }
  auto circle = [&](double k, double3 tangent, double3 normal) {
    if (std::abs(k) < 1.0e-12 || std::abs(1 / k) > 1.0e6 * p.scale) {
      return;
    }
    const double3 center = s.point + normal / k;
    double3 prev = s.point;
    for (int i = 1; i <= 96; i++) {
      const double a = 2 * M_PI * i / 96;
      const double3 next = center + (tangent * std::sin(a) - normal * std::cos(a)) / k;
      line(prev, next, 1, 0.8f, 0.15f);
      prev = next;
    }
  };
  if (p.circle) {
    if (s.is_surface && s.surface.directions_defined) {
      circle(s.surface.k1, s.surface.principal_1, s.surface.normal);
      circle(s.surface.k2, s.surface.principal_2, s.surface.normal);
    }
    else if (!s.is_surface && s.curve.frame_defined) {
      circle(s.curve.curvature, s.curve.tangent, s.curve.normal);
    }
  }
  immUnbindProgram();
  GPU_depth_test(old_depth);
  GPU_depth_mask(old_depth_mask);
  GPU_blend(old_blend);
}

/** Screen-nearest parameter on the active source, refined without using the display mesh. */
static void differential_pick(bContext *C, DifferentialProbe &p)
{
  if (p.pinned || p.editing >= 0) {
    return;
  }
  Nurb *nu = differential_spline(p.ob, RNA_int_get(p.op->ptr, "spline"));
  double best = std::numeric_limits<double>::infinity(), u = p.u, v = p.v;
  auto try_at = [&](double a, double b) {
    const auto s = differential_evaluate(p.ob, nu, a, b, p.world, p.reverse);
    float2 xy;
    if (s.evaluated && differential_project(p, s.point, xy)) {
      const double d = math::distance(xy, p.mouse);
      if (d < best) {
        best = d;
        u = a;
        v = b;
      }
    }
  };
  const int steps = p.sample.is_surface ? 16 : 96;
  for (int j = 0; j <= (p.sample.is_surface ? steps : 0); j++) {
    for (int i = 0; i <= steps; i++) {
      try_at(double(i) / steps, p.sample.is_surface ? double(j) / steps : 0.5);
    }
  }
  double h = 1.0 / steps;
  for (int pass = 0; pass < 8; pass++) {
    const double a = u, b = v;
    h *= 0.5;
    for (int j = p.sample.is_surface ? -1 : 0; j <= (p.sample.is_surface ? 1 : 0); j++) {
      for (int i = -1; i <= 1; i++) {
        try_at(std::clamp(a + i * h, 0.0, 1.0), std::clamp(b + j * h, 0.0, 1.0));
      }
    }
  }
  if (best < 45 * UI_SCALE_FAC) {
    p.u = float(u);
    p.v = float(v);
    differential_update(C, p);
  }
}

static void differential_end(bContext *C, wmOperator *op)
{
  DifferentialProbe *p = static_cast<DifferentialProbe *>(op->customdata);
  if (!p) {
    return;
  }
  ED_region_draw_cb_exit(p->region_type, p->draw_view);
  ED_region_draw_cb_exit(p->region_type, p->draw_pixel);
  if (CTX_wm_region(C) == p->region) {
    ED_region_tag_redraw(p->region);
  }
  IDProperty *props = IDP_EnsureProperties(&CTX_wm_manager(C)->id);
  if (IDProperty *chips = IDP_GetPropertyFromGroup(props, "differential_chips")) {
    IDP_FreeFromGroup(props, chips);
  }
  if (IDProperty *plot_rect = IDP_GetPropertyFromGroup(props, "differential_plot_rect")) {
    IDP_FreeFromGroup(props, plot_rect);
  }
  ED_area_status_text(CTX_wm_area(C), nullptr);
  MEM_delete(p);
  op->customdata = nullptr;
}

static void differential_cancel(bContext *C, wmOperator *op)
{
  differential_end(C, op);
}

static wmOperatorStatus differential_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  auto &p = *static_cast<DifferentialProbe *>(op->customdata);
  if (CTX_wm_region(C) != p.region || CTX_data_active_object(C) != p.ob ||
      p.ob->mode != OB_MODE_OBJECT)
  {
    differential_end(C, op);
    return OPERATOR_CANCELLED;
  }
  if ((event->type == EVT_ESCKEY || event->type == RIGHTMOUSE) && event->val == KM_PRESS) {
    if (p.editing >= 0) {
      p.editing = -1;
      p.text.clear();
      ED_region_tag_redraw(p.region);
    }
    else {
      differential_end(C, op);
      return OPERATOR_FINISHED;
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if (p.editing >= 0 && event->val == KM_PRESS) {
    if (ELEM(event->type, EVT_RETKEY, EVT_PADENTER)) {
      char *end = nullptr;
      const double value = std::strtod(p.text.c_str(), &end);
      const bool is_field_min = p.editing == 14;
      const bool is_field_max = p.editing == 15;
      double candidate_min = is_field_min ? value : p.field.min_value;
      double candidate_max = is_field_max ? value : p.field.max_value;
      const bool value_in_range = (is_field_min || is_field_max) ?
                                      std::abs(value) <= 1.0e20 && candidate_min < candidate_max :
                                  p.editing == 7 ? value >= 1.0e-6 && value <= 1.0e6 :
                                                   value >= 0 && value <= 1;
      if (end != p.text.c_str() && *end == '\0' && std::isfinite(value) && value_in_range) {
        if (p.editing == 0) {
          p.u = float(value);
        }
        else if (p.editing == 1) {
          p.v = float(value);
        }
        else if (p.editing == 7) {
          p.scale = float(value);
        }
        else if (is_field_min) {
          p.field.min_value = value;
          p.field.range_fixed = true;
          p.field_snapshot_dirty = true;
        }
        else if (is_field_max) {
          p.field.max_value = value;
          p.field.range_fixed = true;
          p.field_snapshot_dirty = true;
        }
        p.pinned = true;
        p.editing = -1;
        differential_update(C, p);
      }
      else {
        BKE_report(op->reports,
                   RPT_WARNING,
                   "Enter a finite value: U/V 0..1; scale 1e-6..1e6; field minimum < maximum");
      }
    }
    else if (event->type == EVT_BACKSPACEKEY) {
      if (!p.text.empty()) {
        p.text.pop_back();
      }
    }
    else if (event->utf8_buf[0] && strchr("0123456789.eE+-", event->utf8_buf[0])) {
      if (p.text.size() < 40) {
        p.text += event->utf8_buf[0];
      }
    }
    ED_region_tag_redraw(p.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == MOUSEMOVE) {
    p.mouse = float2(event->mval[0], event->mval[1]);
    bool source_changed = false;
    if (p.field.visible) {
      Nurb *nu = differential_spline(p.ob, RNA_int_get(p.op->ptr, "spline"));
      if (!nu || !p.field.computed || p.field.reverse != p.reverse ||
          p.field.fingerprint != differential_field_fingerprint(p.ob, nu, p.world))
      {
        p.field_snapshot_dirty = true;
        source_changed = true;
      }
    }
    if (p.curve_plot.visible) {
      Nurb *nu = differential_spline(p.ob, RNA_int_get(p.op->ptr, "spline"));
      if (!nu || !p.curve_plot.computed || p.curve_plot.world != p.world ||
          p.curve_plot.fingerprint != differential_curve_fingerprint(p.ob, nu, p.world))
      {
        source_changed = true;
      }
    }
    if (source_changed) {
      differential_update(C, p);
    }
    differential_layout(p);
    p.hot = -1;
    for (int i = 0; i < p.texts.size(); i++) {
      if (ED_view_chip_hit(p.centers[i], p.texts[i].c_str(), p.mouse)) {
        p.hot = p.chip_ids[i];
      }
    }
    if (p.hot < 0 && p.curve_plot.visible && differential_curve_plot_hit(p, p.mouse)) {
      p.hot = 17;
      if (!p.pinned) {
        p.u = float(differential_curve_plot_parameter(p, p.mouse));
        differential_update(C, p);
      }
    }
    if (p.hot < 0) {
      differential_pick(C, p);
    }
    ED_region_tag_redraw(p.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == LEFTMOUSE && event->val == KM_PRESS) {
    if (p.hot == 17) {
      p.u = float(differential_curve_plot_parameter(p, p.mouse));
      p.pinned = true;
      differential_update(C, p);
    }
    else if (p.hot == 0 || (p.hot == 1 && p.sample.is_surface) || p.hot == 7 ||
             ((p.hot == 14 || p.hot == 15) && p.field.visible))
    {
      if ((p.hot == 14 || p.hot == 15) && !p.field.range_fixed) {
        p.field.min_value = p.field.display_min;
        p.field.max_value = p.field.display_max;
      }
      p.editing = p.hot;
      p.text.clear();
    }
    else if (p.hot == 2) {
      p.pinned = !p.pinned;
    }
    else if (p.hot == 3) {
      p.frame = !p.frame;
    }
    else if (p.hot == 4) {
      p.circle = !p.circle;
    }
    else if (p.hot == 5) {
      p.world = !p.world;
      p.length_cached = false;
      differential_update(C, p);
    }
    else if (p.hot == 6 && p.sample.is_surface) {
      p.reverse = !p.reverse;
      differential_update(C, p);
    }
    else if (p.hot == 8) {
      differential_update(C, p);
      differential_end(C, op);
      WM_operator_name_call(C,
                            "SURFACE_OT_differential_geometry_create",
                            wm::OpCallContext::ExecDefault,
                            nullptr,
                            nullptr);
      return OPERATOR_FINISHED;
    }
    else if (p.hot == 9) {
      differential_end(C, op);
      return OPERATOR_FINISHED;
    }
    else if (p.hot == 10 && !p.sample.is_surface) {
      p.measure_length = !p.measure_length;
      differential_update(C, p);
    }
    else if (p.hot == 16 && !p.sample.is_surface) {
      p.curve_plot.visible = !p.curve_plot.visible;
      p.curve_plot_snapshot_dirty = true;
      differential_update(C, p);
    }
    else if (p.hot == 11 && p.sample.is_surface) {
      p.field.visible = !p.field.visible;
      p.field_snapshot_dirty = true;
      differential_update(C, p);
    }
    else if (p.hot == 12 && p.field.visible) {
      p.field.metric = (p.field.metric + 1) % DG_FIELD_METRIC_COUNT;
      differential_field_range_update(p.field);
      p.field_snapshot_dirty = true;
      differential_update(C, p);
    }
    else if (p.hot == 13 && p.field.visible) {
      if (!p.field.range_fixed) {
        p.field.min_value = p.field.display_min;
        p.field.max_value = p.field.display_max;
      }
      p.field.range_fixed = !p.field.range_fixed;
      differential_field_range_update(p.field);
      p.field_snapshot_dirty = true;
      differential_update(C, p);
    }
    else if (p.hot < 0) {
      p.pinned = !p.pinned;
    }
    ED_region_tag_redraw(p.region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == EVT_RETKEY && event->val == KM_PRESS) {
    differential_end(C, op);
    return OPERATOR_FINISHED;
  }
  return OPERATOR_PASS_THROUGH;
}

static wmOperatorStatus differential_invoke(bContext *C, wmOperator *op, const wmEvent *)
{
  if (!differential_field_validate(op)) {
    return OPERATOR_CANCELLED;
  }
  /* Running state belongs to modal handlers, not saved WindowManager custom properties. */
  for (wmWindow &window : CTX_wm_manager(C)->windows) {
    if (WM_operator_find_modal_by_type(&window, op->type)) {
      BKE_report(op->reports, RPT_WARNING, "Close the current differential probe first");
      return OPERATOR_CANCELLED;
    }
  }
  ARegion *region = CTX_wm_region(C);
  if (!region || region->regiontype != RGN_TYPE_WINDOW || !CTX_wm_region_view3d(C)) {
    BKE_report(op->reports, RPT_ERROR, "Run the probe in a 3D viewport");
    return OPERATOR_CANCELLED;
  }
  auto *p = MEM_new<DifferentialProbe>(__func__);
  p->ob = CTX_data_active_object(C);
  p->region = region;
  p->region_type = region->runtime->type;
  p->op = op;
  p->u = RNA_float_get(op->ptr, "u");
  p->v = RNA_float_get(op->ptr, "v");
  p->scale = RNA_float_get(op->ptr, "display_scale");
  p->world = RNA_boolean_get(op->ptr, "world_space");
  p->reverse = RNA_boolean_get(op->ptr, "reverse_normal");
  p->measure_length = RNA_boolean_get(op->ptr, "measure_length");
  differential_field_settings(p->field, op);
  differential_curve_plot_settings(p->curve_plot, op);
  if (p->field.visible) {
    Nurb *nu = differential_spline(p->ob, p->field.spline);
    if (nu && nu->pntsv <= 1) {
      BKE_report(op->reports, RPT_ERROR, "Curvature fields require a NURBS surface");
      MEM_delete(p);
      return OPERATOR_CANCELLED;
    }
  }
  if (p->curve_plot.visible) {
    Nurb *nu = differential_spline(p->ob, RNA_int_get(op->ptr, "spline"));
    if (nu && nu->pntsv > 1) {
      BKE_report(op->reports, RPT_ERROR, "Curve plots require a source curve");
      MEM_delete(p);
      return OPERATOR_CANCELLED;
    }
  }
  p->field_snapshot_dirty = p->field.visible;
  p->curve_plot_snapshot_dirty = p->curve_plot.visible;
  differential_update(C, *p);
  if (!p->sample.evaluated) {
    BKE_report(op->reports, RPT_ERROR, p->sample.status.c_str());
    MEM_delete(p);
    return OPERATOR_CANCELLED;
  }
  p->draw_view = ED_region_draw_cb_activate(
      region->runtime->type, differential_draw_view, p, REGION_DRAW_POST_VIEW);
  p->draw_pixel = ED_region_draw_cb_activate(
      region->runtime->type, differential_draw_pixel, p, REGION_DRAW_POST_PIXEL);
  op->customdata = p;
  ED_area_status_text(CTX_wm_area(C),
                      "Differential geometry: hover the active spline; click to pin; U/V chips to "
                      "type; middle mouse or wheel to navigate; Esc to close");
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

void SURFACE_OT_differential_geometry(wmOperatorType *ot)
{
  static const EnumPropertyItem field_metric_items[] = {
      {DG_FIELD_GAUSSIAN, "GAUSSIAN", 0, "Gaussian Curvature (K)", ""},
      {DG_FIELD_MEAN, "MEAN", 0, "Mean Curvature (H)", ""},
      {DG_FIELD_PRINCIPAL_1, "PRINCIPAL_1", 0, "Principal Curvature (k1)", ""},
      {DG_FIELD_PRINCIPAL_2, "PRINCIPAL_2", 0, "Principal Curvature (k2)", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Differential Geometry Probe";
  ot->idname = "SURFACE_OT_differential_geometry";
  ot->description =
      "Inspect source spline derivatives, frames, fundamental forms and curvature with "
      "interactive View Chips";
  ot->poll = differential_poll;
  ot->exec = differential_exec;
  ot->invoke = differential_invoke;
  ot->modal = differential_modal;
  ot->cancel = differential_cancel;
  ot->flag = OPTYPE_REGISTER;
  RNA_def_int(ot->srna, "spline", 0, 0, 32767, "Spline", "Source spline index", 0, 100);
  RNA_def_float(ot->srna, "u", 0.5, 0, 1, "U / T", "Normalized source parameter", 0, 1);
  RNA_def_float(ot->srna, "v", 0.5, 0, 1, "V", "Normalized surface parameter", 0, 1);
  RNA_def_float(ot->srna,
                "display_scale",
                1,
                1.0e-6f,
                1.0e6f,
                "Display Scale",
                "Length of displayed vectors",
                0.01f,
                10);
  RNA_def_boolean(ot->srna,
                  "world_space",
                  true,
                  "World Space",
                  "Transform all derivatives before computing geometric quantities");
  RNA_def_boolean(ot->srna,
                  "reverse_normal",
                  false,
                  "Reverse Normal",
                  "Reverse oriented surface quantities; Gaussian curvature is unchanged");
  RNA_def_boolean(ot->srna,
                  "measure_length",
                  false,
                  "Arc Length",
                  "Integrate curve speed with an adaptive error estimate");
  RNA_def_boolean(ot->srna,
                  "show_field",
                  false,
                  "Curvature Field",
                  "Show a sampled curvature field on NURBS surfaces");
  RNA_def_enum(ot->srna,
               "field_metric",
               field_metric_items,
               DG_FIELD_GAUSSIAN,
               "Field Metric",
               "Scalar used to color the surface");
  RNA_def_int(ot->srna,
              "field_resolution",
              48,
              16,
              96,
              "Field Resolution",
              "Samples along each normalized surface parameter",
              16,
              96);
  RNA_def_boolean(ot->srna,
                  "show_curve_plot",
                  false,
                  "Curvature and Torsion Plot",
                  "Show sampled curvature and defined Frenet torsion against normalized curve T");
  RNA_def_int(ot->srna,
              "curve_plot_resolution",
              128,
              16,
              512,
              "Curve Plot Resolution",
              "Uniform analytic samples along normalized curve T",
              16,
              512);
  RNA_def_boolean(ot->srna,
                  "field_range_fixed",
                  false,
                  "Fixed Field Range",
                  "Use typed limits instead of the symmetric automatic range");
  RNA_def_float(
      ot->srna, "field_min", -1, -1.0e20f, 1.0e20f, "Field Minimum", "Color range minimum", -1, 1);
  RNA_def_float(
      ot->srna, "field_max", 1, -1.0e20f, 1.0e20f, "Field Maximum", "Color range maximum", -1, 1);
}

}  // namespace blender
