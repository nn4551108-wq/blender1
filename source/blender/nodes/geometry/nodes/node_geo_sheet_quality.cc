/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <cmath>

#include "BKE_nurbs_seam.hh"
#include "BKE_pointcloud.hh"
#include "BLI_listbase.hh"
#include "DNA_pointcloud_types.h"
#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_quality_cc {

static const EnumPropertyItem sides[] = {{0, "U_MIN", 0, N_("U Minimum"), ""},
                                         {1, "U_MAX", 0, N_("U Maximum"), ""},
                                         {2, "V_MIN", 0, N_("V Minimum"), ""},
                                         {3, "V_MAX", 0, N_("V Maximum"), ""},
                                         {0, nullptr, 0, nullptr, nullptr}};
static const UString metrics[] = {"Position Deviation"_ustr,
                                  "Normal Angle"_ustr,
                                  "Curvature Deviation"_ustr,
                                  "Curvature Rate Deviation"_ustr};

static void declare(NodeDeclarationBuilder &b)
{
  for (const auto name : {"A"_ustr, "B"_ustr}) {
    b.add_input<decl::Geometry>(name).supported_type(GeometryComponent::Type::Sheet);
  }
  for (const auto name : {"Body A"_ustr, "Body B"_ustr}) {
    b.add_input<decl::Int>(name).min(0);
  }
  for (const auto name : {"Face A"_ustr, "Face B"_ustr}) {
    b.add_input<decl::Int>(name).default_value(1).min(1);
  }
  for (const auto name : {"Side A"_ustr, "Side B"_ustr}) {
    b.add_input<decl::Menu>(name).static_items(sides);
  }
  for (const auto name : {"Edge A"_ustr, "Edge B"_ustr}) {
    b.add_input<decl::Int>(name).min(0).description(
        "Logical trim edge ID; zero uses the parameter side");
  }
  b.add_input<decl::Bool>("Reverse B"_ustr);
  b.add_input<decl::Int>("Samples"_ustr).default_value(32).min(4).max(256);
  b.add_input<decl::Int>("Continuity"_ustr).default_value(2).min(0).max(3);
  b.add_input<decl::Float>("Distance Tolerance"_ustr)
      .default_value(1e-5f)
      .min(1e-9f)
      .subtype(PROP_DISTANCE);
  b.add_input<decl::Float>("Angle Tolerance"_ustr)
      .default_value(.001f)
      .min(1e-9f)
      .subtype(PROP_ANGLE);
  b.add_input<decl::Float>("Reference Length"_ustr)
      .default_value(1)
      .min(1e-9f)
      .subtype(PROP_DISTANCE);
  for (const auto name : metrics) {
    b.add_output<decl::Float>(name);
  }
  b.add_output<decl::Float>("Quantization Floor"_ustr);
  b.add_output<decl::Int>("Level"_ustr)
      .description("Measured G0 to G3 level; not a general Class-A certificate");
  b.add_output<decl::Int>("Sample Count"_ustr);
  b.add_output<decl::Bool>("Valid"_ustr);
  b.add_output<decl::Bool>("Passed"_ustr);
  b.add_output<decl::Geometry>("Report Points"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

static void execute(GeoNodeExecParams params)
{
  namespace seam = bke::nurbs_seam;
  const GeometrySet ga = params.extract_input<GeometrySet>("A"_ustr),
                    gb = params.extract_input<GeometrySet>("B"_ustr);
  const auto *a = ga.get_component<bke::SheetComponent>(),
             *b = gb.get_component<bke::SheetComponent>();
  const int ia = params.extract_input<int>("Body A"_ustr),
            ib = params.extract_input<int>("Body B"_ustr);
  const int fa = params.extract_input<int>("Face A"_ustr),
            fb = params.extract_input<int>("Face B"_ustr);
  const int ea = params.extract_input<int>("Edge A"_ustr),
            eb = params.extract_input<int>("Edge B"_ustr);
  const int sa = params.extract_input<MenuValue>("Side A"_ustr).value,
            sb = params.extract_input<MenuValue>("Side B"_ustr).value;
  const bool reverse = params.extract_input<bool>("Reverse B"_ustr);
  const int count = std::clamp(params.extract_input<int>("Samples"_ustr), 4, 256);
  const int wanted = std::clamp(params.extract_input<int>("Continuity"_ustr), 0, 3);
  const seam::Tolerance tolerance{params.extract_input<float>("Distance Tolerance"_ustr),
                                  params.extract_input<float>("Angle Tolerance"_ustr),
                                  params.extract_input<float>("Reference Length"_ustr)};
  const float4x4 world = sheet_node::tree_to_world(params);
  std::string error;
  Vector<seam::UVPair> path;
  Vector<float3> positions;
  Array<float> distances(count + 1, 0), angles(count + 1, 0);
  seam::Measure measure;
  seam::Side side_a, side_b;
  double worst_boundary = 0;
  if (!a || !b || !a->get(ia) || !b->get(ib) ||
      !(tolerance.distance > 0 && tolerance.angle > 0 && tolerance.ref_length > 0 &&
        std::isfinite(tolerance.distance) && std::isfinite(tolerance.angle) &&
        std::isfinite(tolerance.ref_length)))
  {
    error = "Quality report needs two faces and positive finite tolerances";
  }
  auto sample =
      [&](const bke::SheetComponent &sheet, int body, int face, int edge, int side, double t) {
        const auto matrix = world * sheet.transform(body);
        const double2 uv = side < 2 ? double2(side, t) : double2(t, side - 2);
        if (!edge) {
          return sheet_query::evaluate_face(*sheet.get(body), face, matrix, uv);
        }
        const auto p = sheet_query::evaluate_edge(*sheet.get(body), edge, matrix, t);
        const auto nearest = sheet_query::closest_point(
            *sheet.get(body), matrix, p.position, tolerance.distance, face);
        if (!p.valid || !nearest.valid || nearest.distance > tolerance.distance) {
          return sheet_query::SurfaceSample{};
        }
        return nearest.surface;
      };
  if (error.empty()) {
    for (int i = 0; i <= count; i++) {
      const double t = double(i) / count;
      const auto pa = sample(*a, ia, fa, ea, sa, t),
                 pb = sample(*b, ib, fb, eb, sb, reverse ? 1 - t : t);
      if (!pa.valid || !pb.valid) {
        error = "A seam sample is outside its retained face or has invalid derivatives";
        break;
      }
      path.append({pa.domain_min + pa.uv * (pa.domain_max - pa.domain_min),
                   pb.domain_min + pb.uv * (pb.domain_max - pb.domain_min)});
      positions.append(math::transform_point(math::invert(world), float3(pa.position)));
      distances[i] = float(math::distance(pa.position, pb.position));
      angles[i] = float(std::acos(std::clamp(math::dot(pa.normal, pb.normal), -1.0, 1.0)));
      worst_boundary = std::max(worst_boundary, double(distances[i]));
    }
  }
  auto get_side = [&](const bke::SheetComponent &sheet, int body, int face) {
    const Nurb *nu = nullptr;
    for (const CurveSheetFace &f : sheet.get(body)->sheet_faces) {
      if (f.face_id == face) {
        nu = static_cast<const Nurb *>(BLI_findlink(&sheet.get(body)->nurb, f.nu_index));
        break;
      }
    }
    return seam::Side{nu, double4x4(world * sheet.transform(body))};
  };
  if (error.empty()) {
    side_a = get_side(*a, ia, fa);
    side_b = get_side(*b, ib, fb);
    seam::Options options;
    options.samples = count;
    options.corner_zones = false;
    if (!side_a.nu || !side_b.nu || !seam::measure_uv(side_a, side_b, path, options, measure)) {
      error = "The seam derivative measurement failed";
    }
    else {
      measure.g[0].value = std::max(measure.g[0].value, worst_boundary);
    }
  }
  GeometrySet report;
  if (error.empty()) {
    PointCloud *points = BKE_pointcloud_new_nomain(PointCloudType::Points, positions.size());
    points->positions_for_write().copy_from(positions);
    auto attrs = points->attributes_for_write();
    auto distance = attrs.lookup_or_add_for_write_only_span<float>("seam_position_deviation",
                                                                   bke::AttrDomain::Point);
    distance.span.copy_from(distances);
    distance.finish();
    auto angle = attrs.lookup_or_add_for_write_only_span<float>("seam_normal_angle",
                                                                bke::AttrDomain::Point);
    angle.span.copy_from(angles);
    angle.finish();
    auto valid = attrs.lookup_or_add_for_write_only_span<bool>("seam_valid",
                                                               bke::AttrDomain::Point);
    valid.span.fill(true);
    valid.finish();
    report = GeometrySet::from_pointcloud(points);
  }
  const int level = error.empty() ? seam::level(measure, tolerance) : -1;
  for (const int i : IndexRange(4)) {
    params.set_output(metrics[i], error.empty() ? float(measure.g[i].value) : 0.0f);
  }
  params.set_output("Quantization Floor"_ustr, float(measure.floor));
  params.set_output("Level"_ustr, level);
  params.set_output("Sample Count"_ustr, measure.samples);
  params.set_output("Valid"_ustr, error.empty());
  params.set_output("Passed"_ustr, error.empty() && level >= wanted);
  params.set_output("Report Points"_ustr, std::move(report));
  if (!error.empty()) {
    params.error_message_add(NodeWarningType::Error, error);
  }
  params.set_output("Error"_ustr, std::move(error));
}

static void node_register()
{
  static bke::bNodeType type;
  geo_node_type_base(&type, "GeometryNodeSheetSeamQuality"_ustr);
  type.ui_name = "Sheet Seam Quality";
  type.nclass = NODE_CLASS_GEOMETRY;
  type.ui_description =
      "Measure G0 through G3 deviations between retained surface boundaries in world units";
  type.declare = declare;
  type.geometry_node_execute = execute;
  bke::node_register_type(type);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_quality_cc
