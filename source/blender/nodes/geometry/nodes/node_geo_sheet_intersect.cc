/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_curve.hh"
#include "BKE_curve_legacy_convert.hh"
#include "BKE_curves.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_pointcloud.hh"
#include "BLI_listbase.hh"
#include "DNA_pointcloud_types.h"
#include "GEO_sheet_surface.hh"
#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_paths.hh"
#include <cmath>
#include <limits>

namespace blender::nodes::node_geo_sheet_intersect_cc {

static void intersect_declare(NodeDeclarationBuilder &b)
{
  for (auto name : {"A"_ustr, "B"_ustr}) {
    b.add_input<decl::Geometry>(name).supported_type(GeometryComponent::Type::Sheet);
  }
  b.add_input<decl::Int>("Body A"_ustr).min(0);
  b.add_input<decl::Int>("Body B"_ustr).min(0);
  b.add_input<decl::Int>("Face A"_ustr).default_value(1).min(1);
  b.add_input<decl::Int>("Face B"_ustr).default_value(1).min(1);
  b.add_input<decl::Float>("Tolerance"_ustr)
      .default_value(.001f)
      .min(1e-7f)
      .subtype(PROP_DISTANCE);
  b.add_output<decl::Geometry>("Curves"_ustr);
  b.add_output<decl::Int>("Count"_ustr);
  b.add_output<decl::Int>("Status"_ustr)
      .description("0 intersection, 1 empty, 2 tangent, 3 coincident, 4 failed");
  b.add_output<decl::Float>("Maximum Residual"_ustr)
      .description("Measured sample residual, not a certified error bound");
  b.add_output<decl::Bool>("Approximate"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

static void intersect_exec(GeoNodeExecParams params)
{
  const auto key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  const auto a = params.extract_input<GeometrySet>("A"_ustr);
  const auto b = params.extract_input<GeometrySet>("B"_ustr);
  const int ia = params.extract_input<int>("Body A"_ustr),
            ib = params.extract_input<int>("Body B"_ustr);
  const int fa = params.extract_input<int>("Face A"_ustr),
            fb = params.extract_input<int>("Face B"_ustr);
  const float tolerance = params.extract_input<float>("Tolerance"_ustr);
  const auto *sa = a.get_component<bke::SheetComponent>();
  const auto *sb = b.get_component<bke::SheetComponent>();
  sheet_query::Intersection query;
  const float4x4 world = sheet_node::tree_to_world(params);
  if (sa && sb && sa->get(ia) && sb->get(ib)) {
    query = sheet_query::intersect_faces(*sa->get(ia),
                                         fa,
                                         world * sa->transform(ia),
                                         *sb->get(ib),
                                         fb,
                                         world * sb->transform(ib),
                                         tolerance);
  }
  else {
    query.error = "Intersection input body is missing";
  }
  if (sheet_solve_cancelled(true)) {
    query = {};
    query.error = "Surface intersection cancelled";
  }
  Curve legacy{};
  for (const auto &branch : query.curves) {
    Vector<float3> points;
    for (const auto &p : branch.points) {
      points.append(math::transform_point(math::invert(world), float3(p)));
    }
    /* This is explicitly a sampled NURBS polyline, suitable for downstream exact interval
     * operations and topology imprint. It is never advertised as an analytic SSI curve. */
    BLI_addtail(&legacy.nurb, bke::nurbs_fit::polyline_curve(points, branch.closed));
  }
  GeometrySet output;
  if (!query.curves.is_empty()) {
    Curves *curves = bke::curve_legacy_to_curves(legacy, legacy.nurb);
    auto attrs = curves->geometry.wrap().attributes_for_write();
    const std::pair<StringRef, int> values[] = {
        {"sheet_body_a", ia}, {"sheet_body_b", ib}, {"sheet_face_a", fa}, {"sheet_face_b", fb}};
    for (auto [name, value] : values) {
      auto writer = attrs.lookup_or_add_for_write_only_span<int>(name, bke::AttrDomain::Curve);
      writer.span.fill(value);
      writer.finish();
    }
    for (const bool second : {false, true}) {
      const auto &identity = second ? sb->identity(ib) : sa->identity(ia);
      for (const bool high : {false, true}) {
        const std::string suffix = std::string(second ? "_b_" : "_a_") + (high ? "high" : "low");
        for (const bool occurrence : {false, true}) {
          auto writer = attrs.lookup_or_add_for_write_only_span<int>(
              std::string(occurrence ? "sheet_occurrence" : "sheet_owner") + suffix,
              bke::AttrDomain::Curve);
          writer.span.fill(int32_t(
              uint32_t((occurrence ? identity.occurrence : identity.owner) >> (high ? 32 : 0))));
          writer.finish();
        }
      }
    }
    auto sampled = attrs.lookup_or_add_for_write_only_span<bool>("sheet_sampled",
                                                                 bke::AttrDomain::Curve);
    sampled.span.fill(true);
    sampled.finish();
    output = GeometrySet::from_curves(curves);
  }
  BKE_nurbList_free(&legacy.nurb);
  const bool success = ELEM(query.status,
                            sheet_query::IntersectionStatus::Success,
                            sheet_query::IntersectionStatus::Empty);
  if (!success) {
    params.error_message_add(NodeWarningType::Warning, query.error);
  }
  params.set_output("Curves"_ustr, std::move(output));
  params.set_output("Count"_ustr, int(query.curves.size()));
  params.set_output("Status"_ustr, int(query.status));
  params.set_output("Maximum Residual"_ustr, float(query.maximum_residual));
  params.set_output("Approximate"_ustr, query.approximate);
  params.set_output("Success"_ustr, success);
  params.set_output("Error"_ustr, std::move(query.error));
}

static void split_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Geometry>("Cutters"_ustr).supported_type(GeometryComponent::Type::Curve);
  b.add_input<decl::Int>("Body Index"_ustr).min(0);
  b.add_input<decl::Int>("Face ID"_ustr).default_value(1).min(1);
  b.add_input<decl::Vector>("Keep UV"_ustr).default_value(float3(.25f, .25f, 0));
  b.add_input<decl::Float>("Tolerance"_ustr)
      .default_value(.001f)
      .min(1e-7f)
      .subtype(PROP_DISTANCE);
  b.add_input<decl::Int>("Samples"_ustr).default_value(64).min(2).max(4096);
  b.add_input<decl::Int>("Max Segments"_ustr)
      .default_value(4096)
      .min(2)
      .max(65536)
      .description("Hard adaptive cutter tessellation budget, including all knot spans");
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all();
  b.add_output<decl::Geometry>("Remainder"_ustr).propagate_all();
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::Bool>("Approximate"_ustr);
  b.add_output<decl::Float>("Cutter Error Bound"_ustr)
      .description(
          "World-space envelope from stored cutters to their polylines; excludes surface "
          "projection and trim topology");
  b.add_output<decl::Int>("Coincident Cutters"_ustr)
      .description("Cutters lying on the selected face boundary and reusing its existing coedges");
  b.add_output<decl::String>("Error"_ustr);
}

static void split_exec(GeoNodeExecParams params)
{
  const auto key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const auto cutters = params.extract_input<GeometrySet>("Cutters"_ustr);
  const int body = params.extract_input<int>("Body Index"_ustr),
            face = params.extract_input<int>("Face ID"_ustr);
  const float3 keep = params.extract_input<float3>("Keep UV"_ustr);
  const float tolerance = params.extract_input<float>("Tolerance"_ustr);
  const int samples = std::clamp(params.extract_input<int>("Samples"_ustr), 2, 4096);
  const int max_segments = params.extract_input<int>("Max Segments"_ustr);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  const Curves *curves = cutters.get_curves();
  GeometrySet other;
  std::string error;
  double cutter_bound = 0;
  int coincident_cutters = 0;
  Curve *first = nullptr, *second = nullptr;
  if (!sheet || !sheet->get(body) || !curves) {
    error = "Split requires a body and curve cutters";
  }
  else {
    Curve *legacy = sheet_curves_to_legacy(curves->geometry.wrap());
    if (BLI_listbase_count(&legacy->nurb) != curves->geometry.wrap().curves_num()) {
      error = "A cutter could not be converted without losing its spline index";
    }
    const float4x4 to_body = math::invert(sheet->transform(body));
    const float scale = math::length(
        (sheet_node::tree_to_world(params) * sheet->transform(body))[0].xyz());
    if (!bke::sheet::transform_is_similarity(sheet_node::tree_to_world(params) *
                                             sheet->transform(body)))
    {
      error = "Surface Split currently requires a similarity-transformed body";
    }
    Vector<Vector<float3>> cuts;
    Vector<bool> closed;
    for (const Nurb &nu : legacy->nurb) {
      if (!error.empty()) {
        break;
      }
      const bool cyclic = nu.flagu & CU_NURB_CYCLIC;
      Vector<float3> points;
      double bound = 0;
      if (!sheet_query::curve_polyline(sheet_query::prepare_curve(nu, to_body),
                                       tolerance / scale * .125,
                                       samples,
                                       max_segments,
                                       points,
                                       bound,
                                       error))
      {
        break;
      }
      cutter_bound = std::max(cutter_bound, bound * scale);
      if (cyclic) {
        points.remove_last();
      }
      cuts.append(std::move(points));
      closed.append(cyclic);
    }
    BKE_id_free(nullptr, legacy);
    if (error.empty()) {
      sheet_query::split_face(*sheet->get(body),
                              face,
                              cuts,
                              closed,
                              double2(keep.x, keep.y),
                              tolerance / scale,
                              first,
                              second,
                              error,
                              &coincident_cutters);
    }
    if (sheet_solve_cancelled(true)) {
      if (first) {
        BKE_id_free(nullptr, first);
        first = nullptr;
      }
      if (second) {
        BKE_id_free(nullptr, second);
        second = nullptr;
      }
      error = "Sheet split cancelled; original input retained";
    }
    if (first && second) {
      GeometrySet result;
      auto &output = result.get_component_for_write<bke::SheetComponent>();
      for (const int i : IndexRange(sheet->bodies_num())) {
        output.add_copy(
            i == body ? *first : *sheet->get(i),
            sheet->transform(i),
            i == body ? sheet_node::derived_version(*sheet->get(i), *first, sheet->version(i)) :
                        sheet->version(i));
        output.set_identity(i, sheet->identity(i));
        output.set_status(i, sheet->status(i));
      }
      Array<int> source_indices(sheet->bodies_num());
      for (const int i : source_indices.index_range()) {
        source_indices[i] = i;
        output.set_path(i, sheet->path(i));
      }
      output.transfer_attributes(*sheet, source_indices);
      output.empty_paths = sheet->empty_paths;
      auto &remainder = other.get_component_for_write<bke::SheetComponent>();
      remainder.add(second,
                    sheet->transform(body),
                    bke::GeometryOwnershipType::Owned,
                    sheet_node::derived_version(*sheet->get(body), *second, sheet->version(body)));
      auto id = sheet->identity(body);
      id.parent = id.occurrence;
      id.occurrence = remainder.identity().occurrence;
      remainder.set_identity(0, id);
      remainder.set_path(0, sheet->path(body));
      remainder.transfer_attributes(*sheet, Span<int>(&body, 1));
      BKE_id_free(nullptr, first);
      geometry = std::move(result);
    }
  }
  if (!error.empty()) {
    sheet_node::set_body_failure(geometry, error);
    params.error_message_add(NodeWarningType::Error, error);
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
  params.set_output("Remainder"_ustr, std::move(other));
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Approximate"_ustr, true);
  const float bound = float(cutter_bound);
  params.set_output("Cutter Error Bound"_ustr,
                    error.empty() ?
                        (double(bound) < cutter_bound ?
                             std::nextafter(bound, std::numeric_limits<float>::infinity()) :
                             bound) :
                        0.0f);
  params.set_output("Coincident Cutters"_ustr, coincident_cutters);
  params.set_output("Error"_ustr, std::move(error));
}

static void project_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Curves"_ustr).supported_type(GeometryComponent::Type::Curve);
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Int>("Body Index"_ustr).min(0);
  b.add_input<decl::Int>("Face ID"_ustr).default_value(1).min(1);
  b.add_input<decl::Bool>("Directional"_ustr)
      .description("Project along Direction; otherwise pull to the nearest retained point");
  b.add_input<decl::Vector>("Direction"_ustr).default_value(float3(0, 0, -1));
  b.add_input<decl::Float>("Tolerance"_ustr).default_value(.001f).min(1e-7f);
  b.add_input<decl::Int>("Samples"_ustr).default_value(32).min(2).max(4096);
  b.add_output<decl::Geometry>("Curves"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::Bool>("Approximate"_ustr);
  b.add_output<decl::Float>("Maximum Residual"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

static sheet_query::ClosestPoint directional_point(const Curve &body,
                                                   const int face,
                                                   const float4x4 &matrix,
                                                   const double3 &position,
                                                   const double3 &direction,
                                                   const double tolerance)
{
  sheet_query::ClosestPoint best;
  best.distance = std::numeric_limits<double>::max();
  const double3 axis = std::abs(direction.z) < .9 ? double3(0, 0, 1) : double3(1, 0, 0);
  const double3 x = math::normalize(math::cross(direction, axis)), y = math::cross(direction, x);
  for (int u = 0; u <= 4; u++) {
    for (int v = 0; v <= 4; v++) {
      double2 uv(double(u) / 4, double(v) / 4);
      for (int iteration = 0; iteration < 40; iteration++) {
        const auto s = sheet_query::evaluate_face(body, face, matrix, uv);
        if (!s.carrier_valid) {
          break;
        }
        const double3 delta = s.position - position;
        const double2 f(math::dot(delta, x), math::dot(delta, y));
        const double a = math::dot(s.du, x), b = math::dot(s.dv, x);
        const double c = math::dot(s.du, y), d = math::dot(s.dv, y);
        const double determinant = a * d - b * c;
        if (std::abs(determinant) < 1e-20) {
          break;
        }
        const double along = math::dot(delta, direction);
        if (s.valid && math::length(f) <= tolerance && along >= -tolerance &&
            along < best.distance)
        {
          best.valid = true;
          best.surface = s;
          best.distance = std::max(0.0, along);
          best.face_id = face;
        }
        const double2 step((d * f.x - b * f.y) / determinant, (a * f.y - c * f.x) / determinant);
        if (math::length(step) < 1e-12) {
          break;
        }
        uv = math::clamp(uv - step, double2(0), double2(1));
      }
    }
  }
  return best;
}

static void project_exec(GeoNodeExecParams params)
{
  const auto key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  const auto input = params.extract_input<GeometrySet>("Curves"_ustr);
  const auto geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const int body = params.extract_input<int>("Body Index"_ustr),
            face = params.extract_input<int>("Face ID"_ustr);
  const bool directional = params.extract_input<bool>("Directional"_ustr);
  double3 direction(params.extract_input<float3>("Direction"_ustr));
  const float tolerance = params.extract_input<float>("Tolerance"_ustr);
  const int samples = std::clamp(params.extract_input<int>("Samples"_ustr), 2, 4096);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  const Curves *source = input.get_curves();
  GeometrySet output;
  Curve legacy_output{};
  std::string error;
  double maximum_residual = 0;
  const float4x4 world = sheet_node::tree_to_world(params);
  if (!sheet || !sheet->get(body) || !source || !(tolerance > 0 && std::isfinite(tolerance))) {
    error = "Projection needs curve geometry, a retained face and positive tolerance";
  }
  else if (directional &&
           (!std::isfinite(math::length(direction)) || math::length(direction) < 1e-20))
  {
    error = "Directional projection requires a finite nonzero world direction";
  }
  else {
    if (directional) {
      direction = math::normalize(direction);
    }
    Curve *legacy = sheet_curves_to_legacy(source->geometry.wrap());
    for (const Nurb &nu : legacy->nurb) {
      if (!error.empty()) {
        break;
      }
      Nurb *working = sheet_surface_working_curve({legacy, &nu, nullptr, world});
      if (!working) {
        error = "Projection curve is invalid";
        break;
      }
      Vector<float3> points;
      const bool closed = working->flagu & CU_NURB_CYCLIC;
      for (int i = 0; i <= samples; i++) {
        if (sheet_solve_cancelled()) {
          error = "Curve projection cancelled";
          break;
        }
        if (closed && i == samples) {
          break;
        }
        const auto sample = sheet_query::evaluate_curve(
            *working, float4x4::identity(), double(i) / samples);
        if (!sample.valid) {
          error = "Projection curve evaluation failed";
          break;
        }
        const auto p = directional ? directional_point(*sheet->get(body),
                                                       face,
                                                       world * sheet->transform(body),
                                                       sample.position,
                                                       direction,
                                                       tolerance) :
                                     sheet_query::closest_point(*sheet->get(body),
                                                                world * sheet->transform(body),
                                                                sample.position,
                                                                tolerance,
                                                                face);
        if (!p.valid) {
          error = "Projection missed the retained face; no partial curve was returned";
          break;
        }
        const double3 delta = p.surface.position - sample.position;
        if (directional) {
          maximum_residual = std::max(
              maximum_residual, math::length(delta - math::dot(delta, direction) * direction));
        }
        points.append(math::transform_point(math::invert(world), float3(p.surface.position)));
      }
      BKE_nurb_free(working);
      if (error.empty()) {
        BLI_addtail(&legacy_output.nurb, bke::nurbs_fit::polyline_curve(points, closed));
      }
    }
    BKE_id_free(nullptr, legacy);
    if (error.empty() && !BLI_listbase_is_empty(&legacy_output.nurb)) {
      Curves *curves = bke::curve_legacy_to_curves(legacy_output, legacy_output.nurb);
      bke::curves_copy_parameters(*source, *curves);
      bke::copy_attributes(source->geometry.wrap().attributes(),
                           bke::AttrDomain::Curve,
                           bke::AttrDomain::Curve,
                           {},
                           curves->geometry.wrap().attributes_for_write());
      output = GeometrySet::from_curves(curves);
    }
  }
  BKE_nurbList_free(&legacy_output.nurb);
  if (sheet_solve_cancelled(true)) {
    output = {};
    error = "Curve projection cancelled";
  }
  if (!error.empty()) {
    params.error_message_add(NodeWarningType::Error, error);
  }
  params.set_output("Curves"_ustr, std::move(output));
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Approximate"_ustr, true);
  params.set_output("Maximum Residual"_ustr, float(maximum_residual));
  params.set_output("Error"_ustr, std::move(error));
}

template<bool face> static void points_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("A"_ustr).supported_type(GeometryComponent::Type::Curve);
  b.add_input<decl::Geometry>("B"_ustr).supported_type(face ? GeometryComponent::Type::Sheet :
                                                              GeometryComponent::Type::Curve);
  b.add_input<decl::Int>("Curve A"_ustr).min(0);
  b.add_input<decl::Int>(face ? "Body B"_ustr : "Curve B"_ustr).min(0);
  if constexpr (face) {
    b.add_input<decl::Int>("Face B"_ustr).default_value(1).min(1);
  }
  b.add_input<decl::Float>("Tolerance"_ustr)
      .default_value(1e-5f)
      .min(1e-9f)
      .subtype(PROP_DISTANCE);
  b.add_input<decl::Int>("Samples"_ustr)
      .default_value(32)
      .min(8)
      .max(128)
      .description("Numerical seed resolution, not a certificate that every event was found");
  b.add_output<decl::Geometry>("Points"_ustr);
  b.add_output<decl::Int>("Count"_ustr);
  b.add_output<decl::Int>("Status"_ustr)
      .description("0 intersection, 1 empty, 2 tangent, 3 coincident interval, 4 failed");
  b.add_output<decl::Float>("Maximum Residual"_ustr);
  b.add_output<decl::Bool>("Approximate"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

template<bool face> static void points_exec(GeoNodeExecParams params)
{
  const auto key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  const auto a = params.extract_input<GeometrySet>("A"_ustr),
             b = params.extract_input<GeometrySet>("B"_ustr);
  const int ia = params.extract_input<int>("Curve A"_ustr);
  const int ib = params.extract_input<int>(face ? "Body B"_ustr : "Curve B"_ustr);
  const float tolerance = params.extract_input<float>("Tolerance"_ustr);
  const int samples = params.extract_input<int>("Samples"_ustr);
  const float4x4 world = sheet_node::tree_to_world(params);
  sheet_query::PointIntersection result;
  Curve *ca = a.get_curves() ? sheet_curves_to_legacy(a.get_curves()->geometry.wrap()) : nullptr;
  Curve *cb = !face && b.get_curves() ? sheet_curves_to_legacy(b.get_curves()->geometry.wrap()) :
                                        nullptr;
  const auto *sheet = b.get_component<bke::SheetComponent>();
  const Nurb *na = ca ? static_cast<Nurb *>(BLI_findlink(&ca->nurb, ia)) : nullptr;
  Nurb *wa = na ? sheet_surface_working_curve({ca, na, nullptr, world}) : nullptr;
  int fb = 0;
  if constexpr (face) {
    fb = params.extract_input<int>("Face B"_ustr);
    if (wa && sheet && sheet->get(ib)) {
      result = sheet_query::intersect_curve_face(*wa,
                                                 float4x4::identity(),
                                                 *sheet->get(ib),
                                                 fb,
                                                 world * sheet->transform(ib),
                                                 tolerance,
                                                 samples);
    }
    else {
      result.error = "Curve-Face input is missing";
    }
  }
  else {
    const Nurb *nb = cb ? static_cast<Nurb *>(BLI_findlink(&cb->nurb, ib)) : nullptr;
    Nurb *wb = nb ? sheet_surface_working_curve({cb, nb, nullptr, world}) : nullptr;
    if (wa && wb) {
      result = sheet_query::intersect_curves(
          *wa, float4x4::identity(), *wb, float4x4::identity(), tolerance, samples);
    }
    else {
      result.error = "Curve intersection input is missing";
    }
    if (wb) {
      BKE_nurb_free(wb);
    }
  }
  if (wa) {
    BKE_nurb_free(wa);
  }
  if (ca) {
    BKE_id_free(nullptr, ca);
  }
  if (cb) {
    BKE_id_free(nullptr, cb);
  }
  if (sheet_solve_cancelled(true)) {
    result = {};
    result.error = "Curve intersection cancelled";
  }
  GeometrySet output;
  double maximum = 0;
  if (!result.events.is_empty()) {
    PointCloud *points = BKE_pointcloud_new_nomain(PointCloudType::Points, result.events.size());
    auto positions = points->positions_for_write();
    auto attrs = points->attributes_for_write();
    for (const auto name : {"sheet_parameter_a", "sheet_parameter_b", "sheet_residual"}) {
      auto writer = attrs.lookup_or_add_for_write_only_span<float>(name, bke::AttrDomain::Point);
      for (const int i : result.events.index_range()) {
        const auto &e = result.events[i];
        writer.span[i] = float(StringRef(name) == "sheet_parameter_a" ? e.a :
                               StringRef(name) == "sheet_parameter_b" ? e.b :
                                                                        e.residual);
      }
      writer.finish();
    }
    auto uv = attrs.lookup_or_add_for_write_only_span<float3>("sheet_uv_b",
                                                              bke::AttrDomain::Point);
    auto tangent = attrs.lookup_or_add_for_write_only_span<bool>("sheet_tangent",
                                                                 bke::AttrDomain::Point);
    for (const int i : result.events.index_range()) {
      const auto &e = result.events[i];
      positions[i] = math::transform_point(math::invert(world), float3(e.position));
      uv.span[i] = float3(float(e.uv.x), float(e.uv.y), 0);
      tangent.span[i] = e.tangent;
      maximum = std::max(maximum, e.residual);
    }
    uv.finish();
    tangent.finish();
    for (const auto &[name, value] : {std::pair{"sheet_curve_a", ia},
                                      {"sheet_curve_b", face ? -1 : ib},
                                      {"sheet_body_b", face ? ib : -1},
                                      {"sheet_face_b", fb}})
    {
      auto writer = attrs.lookup_or_add_for_write_only_span<int>(name, bke::AttrDomain::Point);
      writer.span.fill(value);
      writer.finish();
    }
    if constexpr (face) {
      const auto &id = sheet->identity(ib);
      for (const bool high : {false, true}) {
        for (const bool occurrence : {false, true}) {
          const std::string name = std::string(occurrence ? "sheet_occurrence_b_" :
                                                            "sheet_owner_b_") +
                                   (high ? "high" : "low");
          auto writer = attrs.lookup_or_add_for_write_only_span<int>(name, bke::AttrDomain::Point);
          writer.span.fill(
              int32_t(uint32_t((occurrence ? id.occurrence : id.owner) >> (high ? 32 : 0))));
          writer.finish();
        }
      }
    }
    const auto path = sheet_node::read_path(
        a.get_curves()->geometry.wrap().attributes(), bke::AttrDomain::Curve, ia);
    Vector<Vector<int>> paths(result.events.size(), path);
    sheet_node::write_paths(attrs, bke::AttrDomain::Point, paths);
    output = GeometrySet::from_pointcloud(points);
  }
  const bool success = !ELEM(result.status,
                             sheet_query::IntersectionStatus::Failed,
                             sheet_query::IntersectionStatus::Coincident);
  if (!success) {
    params.error_message_add(NodeWarningType::Warning, result.error);
  }
  params.set_output("Points"_ustr, std::move(output));
  params.set_output("Count"_ustr, int(result.events.size()));
  params.set_output("Status"_ustr, int(result.status));
  params.set_output("Maximum Residual"_ustr, float(maximum));
  params.set_output("Approximate"_ustr, true);
  params.set_output("Success"_ustr, success);
  params.set_output("Error"_ustr, std::move(result.error));
}

static void node_register()
{
  static bke::bNodeType curve_curve;
  geo_node_type_base(&curve_curve, "GeometryNodeSheetIntersectCurves"_ustr);
  curve_curve.ui_name = "Sheet Intersect Curves";
  curve_curve.nclass = NODE_CLASS_GEOMETRY;
  curve_curve.ui_description =
      "Find isolated numerical curve intersections with parameters, tangency and residuals";
  curve_curve.declare = points_declare<false>;
  curve_curve.geometry_node_execute = points_exec<false>;
  bke::node_register_type(curve_curve);
  static bke::bNodeType curve_face;
  geo_node_type_base(&curve_face, "GeometryNodeSheetIntersectCurveFace"_ustr);
  curve_face.ui_name = "Sheet Intersect Curve Face";
  curve_face.nclass = NODE_CLASS_GEOMETRY;
  curve_face.ui_description =
      "Find isolated numerical curve intersections on a retained face, with source parameters";
  curve_face.declare = points_declare<true>;
  curve_face.geometry_node_execute = points_exec<true>;
  bke::node_register_type(curve_face);
  static bke::bNodeType intersection;
  geo_node_type_base(&intersection, "GeometryNodeSheetIntersectFaces"_ustr);
  intersection.ui_name = "Sheet Intersect Faces";
  intersection.ui_description = "Trace and clip a numerical intersection to both retained faces";
  intersection.nclass = NODE_CLASS_GEOMETRY;
  intersection.declare = intersect_declare;
  intersection.geometry_node_execute = intersect_exec;
  bke::node_register_type(intersection);
  static bke::bNodeType split;
  geo_node_type_base(&split, "GeometryNodeSheetSplitFace"_ustr);
  split.ui_name = "Sheet Split Face";
  split.ui_description =
      "Split a retained face with curves using the topology kernel, returning both sides";
  split.nclass = NODE_CLASS_GEOMETRY;
  split.declare = split_declare;
  split.geometry_node_execute = split_exec;
  bke::node_register_type(split);
  static bke::bNodeType project;
  geo_node_type_base(&project, "GeometryNodeSheetProjectCurves"_ustr);
  project.ui_name = "Sheet Project / Pull Curves";
  project.ui_description =
      "Numerically project or pull curves to a retained face, returning sampled rational curves";
  project.nclass = NODE_CLASS_GEOMETRY;
  project.declare = project_declare;
  project.geometry_node_execute = project_exec;
  bke::node_register_type(project);
}
NOD_REGISTER_NODE(node_register)
}  // namespace blender::nodes::node_geo_sheet_intersect_cc
