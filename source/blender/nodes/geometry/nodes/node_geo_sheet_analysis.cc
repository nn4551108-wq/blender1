/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <cmath>

#include "BKE_curve.hh"
#include "BKE_curves.hh"
#include "BKE_displist.h"
#include "BKE_mesh.hh"
#include "BKE_pointcloud.hh"
#include "BLI_color.hh"
#include "DNA_pointcloud_types.h"
#include "GEO_join_geometries.hh"
#include "GEO_sheet_surface.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_analysis_cc {

static const EnumPropertyItem modes[] = {
    {0, "MEAN", 0, N_("Mean Curvature"), N_("Sampled signed mean curvature in world units")},
    {1, "GAUSSIAN", 0, N_("Gaussian Curvature"), N_("Sampled Gaussian curvature")},
    {2, "MAXIMUM", 0, N_("Maximum Curvature"), N_("Sampled maximum principal curvature")},
    {3,
     "ZEBRA",
     0,
     N_("Zebra"),
     N_("Stripes from sampled surface normals, not a continuity certificate")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Int>("Body Index"_ustr).default_value(-1).min(-1);
  sheet_node::declare_selection(b);
  b.add_input<decl::Menu>("Mode"_ustr).static_items(modes);
  b.add_input<decl::Int>("Resolution"_ustr).default_value(12).min(2).max(32);
  b.add_input<decl::Float>("Range Min"_ustr).default_value(-1);
  b.add_input<decl::Float>("Range Max"_ustr).default_value(1);
  b.add_input<decl::Float>("Comb Scale"_ustr).default_value(.2f);
  b.add_input<decl::Vector>("Stripe Axis"_ustr).default_value({1, 0, 0});
  b.add_input<decl::Float>("Stripe Count"_ustr).default_value(12).min(1).max(128);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
  b.add_output<decl::Geometry>("Display Mesh"_ustr)
      .description("Trimmed sampled analysis mesh; exact input is preserved on Sheet");
  b.add_output<decl::Geometry>("Combs"_ustr)
      .description(
          "Sampled normal curvature teeth and tip lines on retained isoparametric sections");
  b.add_output<decl::Geometry>("Samples"_ustr);
  b.add_output<decl::Color>("Color"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Float>("Value"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Bool>("Sample Valid"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::Bool>("Approximate"_ustr);
  b.add_output<decl::Int>("Sample Count"_ustr);
  b.add_output<decl::String>("Error"_ustr);
}

static ColorGeometry4f heat(const double value, const double low, const double high)
{
  const float t = float(std::clamp((value - low) / (high - low), 0.0, 1.0));
  return {std::clamp(2 * t, 0.0f, 1.0f),
          1.0f - std::abs(2 * t - 1),
          std::clamp(2 - 2 * t, 0.0f, 1.0f),
          1};
}

static bool finite(const double3 &v)
{
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

static Curves *segments(const Vector<float3> &positions)
{
  if (positions.is_empty()) {
    return nullptr;
  }
  Curves *id = bke::curves_new_nomain(positions.size(), positions.size() / 2);
  auto &curves = id->geometry.wrap();
  curves.fill_curve_types(CURVE_TYPE_POLY);
  curves.positions_for_write().copy_from(positions);
  for (const int i : curves.offsets_for_write().index_range()) {
    curves.offsets_for_write()[i] = i * 2;
  }
  return id;
}

static void execute(GeoNodeExecParams params)
{
  GeometrySet input = params.extract_input<GeometrySet>("Sheet"_ustr);
  const int wanted = params.extract_input<int>("Body Index"_ustr);
  const auto selection = params.extract_input<Field<bool>>("Selection"_ustr);
  const int mode = params.extract_input<MenuValue>("Mode"_ustr).value;
  const int resolution = std::clamp(params.extract_input<int>("Resolution"_ustr), 2, 32);
  const double low = params.extract_input<float>("Range Min"_ustr);
  const double high = params.extract_input<float>("Range Max"_ustr);
  const double comb_scale = params.extract_input<float>("Comb Scale"_ustr);
  const double3 axis = math::normalize(double3(params.extract_input<float3>("Stripe Axis"_ustr)));
  const double stripes = params.extract_input<float>("Stripe Count"_ustr);
  const auto key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  const auto *sheet = input.get_component<bke::SheetComponent>();
  const float4x4 world = sheet_node::tree_to_world(params);
  bool invertible;
  const float4x4 to_tree = math::invert(world, invertible);
  std::string error;
  if (!invertible || !std::isfinite(low + high + comb_scale + stripes) || high <= low ||
      !finite(axis) || math::length_squared(axis) < .5 || stripes < 1 || stripes > 128)
  {
    error = "Analysis needs finite parameters, a nonzero stripe axis and an increasing range";
  }
  if (wanted >= 0 && (!sheet || wanted >= sheet->bodies_num())) {
    error = "No Sheet body at the requested analysis index";
  }
  Vector<GeometrySet> meshes;
  Vector<float3> combs, sample_positions, sample_normals;
  Vector<float> sample_values;
  Vector<int> sample_faces, sample_bodies;
  int64_t processed = 0;
  if (sheet && error.empty()) {
    for (const int body : IndexRange(sheet->bodies_num())) {
      if (wanted >= 0 && body != wanted) {
        continue;
      }
      const Curve &curve = *sheet->get(body);
      const float4x4 transform = world * sheet->transform(body);
      const sheet_node::QueryFieldContext context(
          curve, transform, sheet_node::QueryDomain::Face, sheet->version(body), body, sheet);
      fn::FieldEvaluator evaluator(context, context.size());
      evaluator.set_selection(selection);
      evaluator.evaluate();
      evaluator.get_evaluated_selection_as_mask().foreach_index([&](const int64_t index) {
        if (!error.empty()) {
          return;
        }
        if (sheet_solve_cancelled()) {
          error = "Sheet analysis cancelled";
          return;
        }
        const int face = context.id(index);
        const std::array<int, 1> faces = {face};
        Curve *copy = sheet_query::extract_faces(curve, faces, error);
        if (!copy) {
          return;
        }
        int64_t estimate = 0;
        for (Nurb &nu : copy->nurb) {
          nu.resolu = nu.resolv = resolution;
          estimate += int64_t(std::max(1, int(nu.pntsu))) * std::max(1, int(nu.pntsv)) *
                      resolution * resolution * 4;
        }
        copy->resolu = copy->resolv = resolution;
        if (estimate > 1000000 || processed + estimate > 1000000) {
          error = "Analysis sampling budget exceeded; select fewer faces or reduce resolution";
          BKE_id_free(nullptr, copy);
          return;
        }
        Mesh *mesh = BKE_sheet_mesh(copy);
        BKE_id_free(nullptr, copy);
        if (!mesh || mesh->corners_num == 0) {
          if (mesh) {
            BKE_id_free(nullptr, mesh);
          }
          error = "A selected face has no valid display tessellation";
          return;
        }
        processed += mesh->corners_num;
        if (processed > 1000000) {
          BKE_id_free(nullptr, mesh);
          error = "Analysis display corner budget exceeded";
          return;
        }
        GeometrySet part = GeometrySet::from_mesh(mesh);
        auto attributes = mesh->attributes_for_write();
        const VArraySpan<float2> uvs = *attributes.lookup<float2>("UVMap",
                                                                  bke::AttrDomain::Corner);
        auto colors = attributes.lookup_or_add_for_write_only_span<ColorGeometry4f>(
            "sheet_analysis_color", bke::AttrDomain::Corner);
        auto values = attributes.lookup_or_add_for_write_only_span<float>("sheet_analysis_value",
                                                                          bke::AttrDomain::Corner);
        auto valid = attributes.lookup_or_add_for_write_only_span<bool>("sheet_analysis_valid",
                                                                        bke::AttrDomain::Corner);
        auto face_ids = attributes.lookup_or_add_for_write_only_span<int>("sheet_face_id",
                                                                          bke::AttrDomain::Face);
        auto bodies = attributes.lookup_or_add_for_write_only_span<int>("sheet_body_index",
                                                                        bke::AttrDomain::Face);
        face_ids.span.fill(face);
        bodies.span.fill(body);
        const Span<float3> positions = mesh->vert_positions();
        const Span<int> corners = mesh->corner_verts();
        for (const int corner : corners.index_range()) {
          if (sheet_solve_cancelled()) {
            error = "Sheet analysis cancelled";
            break;
          }
          sheet_query::SurfaceSample sample;
          if (uvs.size() == corners.size()) {
            const double2 uv(uvs[corner]);
            const double3 p = math::transform_point(double4x4(transform),
                                                    double3(positions[corners[corner]]));
            const auto a = sheet_query::evaluate_face(curve, face, transform, uv);
            const auto b = sheet_query::evaluate_face(curve, face, transform, double2(uv.y, uv.x));
            /* Grid and trimmed tessellations historically use different UV axis orders. Verify
             * the actual evaluated position before accepting either mapping. */
            sample = !a.valid || (b.valid && math::distance_squared(b.position, p) <
                                                 math::distance_squared(a.position, p)) ?
                         b :
                         a;
            const double tolerance = std::max(1e-5, double(curve.sheet_tol) * 10);
            sample.valid &= math::distance(sample.position, p) <= tolerance;
          }
          double value = mode == 1 ? sample.gaussian :
                         mode == 2 ? sample.maximum_curvature :
                                     sample.mean;
          const bool ok = sample.valid && sample.curvature_valid && std::isfinite(value) &&
                          finite(sample.normal);
          if (mode == 3) {
            value = .5 + .5 * std::cos(stripes * M_PI * math::dot(sample.normal, axis));
          }
          colors.span[corner] = ok ?
                                    (mode == 3 ? ColorGeometry4f(
                                                     float(value), float(value), float(value), 1) :
                                                 heat(value, low, high)) :
                                    ColorGeometry4f(1, 0, 1, 1);
          values.span[corner] = ok ? float(value) : 0;
          valid.span[corner] = ok;
        }
        colors.finish();
        values.finish();
        valid.finish();
        face_ids.finish();
        bodies.finish();
        bke::mesh_transform(*mesh, sheet->transform(body), false);
        meshes.append(std::move(part));
        const Nurb *carrier = nullptr;
        for (const CurveSheetFace &item : curve.sheet_faces) {
          if (item.face_id == face)
            carrier = static_cast<const Nurb *>(BLI_findlink(&curve.nurb, item.nu_index));
        }
        const bool trimmed = carrier && !BLI_listbase_is_empty(&carrier->trims);
        /* Rejected samples break the comb. On trimmed faces emit individual teeth: two retained
         * endpoints do not establish that the section between them avoids a narrow hole. */
        for (const int direction : IndexRange(2)) {
          for (const int row : IndexRange(5)) {
            bool previous_valid = false;
            float3 previous_tip;
            for (const int station : IndexRange(resolution * 2 + 1)) {
              if (sheet_solve_cancelled()) {
                error = "Sheet analysis cancelled";
                return;
              }
              const double t = double(station) / (resolution * 2);
              const double fixed = (row + 1.0) / 6;
              const auto sample = sheet_query::evaluate_face(
                  curve, face, transform, direction ? double2(fixed, t) : double2(t, fixed));
              const double3 derivative = direction ? sample.dv : sample.du;
              const double3 second = direction ? sample.dvv : sample.duu;
              const double denominator = math::length_squared(derivative);
              if (!sample.valid || !sample.curvature_valid || denominator < 1e-24 ||
                  !finite(second) || !finite(sample.normal))
              {
                previous_valid = false;
                continue;
              }
              const double curvature = math::dot(second, sample.normal) / denominator;
              const double3 tip = sample.position + sample.normal * (curvature * comb_scale);
              if (!std::isfinite(curvature) || !finite(tip)) {
                previous_valid = false;
                continue;
              }
              const float3 p = math::transform_point(to_tree, float3(sample.position));
              const float3 end = math::transform_point(to_tree, float3(tip));
              combs.extend({p, end});
              if (previous_valid && !trimmed) {
                combs.extend({previous_tip, end});
              }
              previous_tip = end;
              previous_valid = true;
              sample_positions.append(p);
              sample_normals.append(float3(sample.normal));
              sample_values.append(float(curvature));
              sample_faces.append(face);
              sample_bodies.append(body);
            }
          }
        }
      });
      if (!error.empty()) {
        break;
      }
    }
  }
  if (sheet_solve_cancelled(true)) {
    error = "Sheet analysis cancelled";
  }
  GeometrySet display, comb_geometry, samples;
  if (error.empty()) {
    display = geometry::join_geometries(meshes, {});
    if (Curves *curves = segments(combs)) {
      comb_geometry = GeometrySet::from_curves(curves);
    }
    if (!sample_positions.is_empty()) {
      PointCloud *points = BKE_pointcloud_new_nomain(PointCloudType::Points,
                                                     sample_positions.size());
      points->positions_for_write().copy_from(sample_positions);
      auto attributes = points->attributes_for_write();
      auto value = attributes.lookup_or_add_for_write_only_span<float>("sheet_analysis_value",
                                                                       bke::AttrDomain::Point);
      value.span.copy_from(sample_values);
      value.finish();
      auto valid = attributes.lookup_or_add_for_write_only_span<bool>("sheet_analysis_valid",
                                                                      bke::AttrDomain::Point);
      valid.span.fill(true);
      valid.finish();
      auto normal = attributes.lookup_or_add_for_write_only_span<float3>("sheet_normal",
                                                                         bke::AttrDomain::Point);
      normal.span.copy_from(sample_normals);
      normal.finish();
      auto face = attributes.lookup_or_add_for_write_only_span<int>("sheet_face_id",
                                                                    bke::AttrDomain::Point);
      face.span.copy_from(sample_faces);
      face.finish();
      auto body = attributes.lookup_or_add_for_write_only_span<int>("sheet_body_index",
                                                                    bke::AttrDomain::Point);
      body.span.copy_from(sample_bodies);
      body.finish();
      samples = GeometrySet::from_pointcloud(points);
    }
  }
  else {
    params.error_message_add(NodeWarningType::Warning, error);
  }
  params.set_output("Sheet"_ustr, std::move(input));
  params.set_output("Display Mesh"_ustr, std::move(display));
  params.set_output("Combs"_ustr, std::move(comb_geometry));
  params.set_output("Samples"_ustr, std::move(samples));
  params.set_output("Color"_ustr,
                    bke::AttributeFieldInput::from<ColorGeometry4f>("sheet_analysis_color"));
  params.set_output("Value"_ustr, bke::AttributeFieldInput::from<float>("sheet_analysis_value"));
  params.set_output("Sample Valid"_ustr,
                    bke::AttributeFieldInput::from<bool>("sheet_analysis_valid"));
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Approximate"_ustr, true);
  params.set_output("Sample Count"_ustr, error.empty() ? int(sample_positions.size()) : 0);
  params.set_output("Error"_ustr, std::move(error));
}

static void register_node()
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, "GeometryNodeSheetAnalysis"_ustr);
  ntype.ui_name = "Sheet Analysis";
  ntype.ui_description = "Sample trimmed Sheet curvature, zebra display and curvature combs";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = declare;
  ntype.geometry_node_execute = execute;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(register_node)

}  // namespace blender::nodes::node_geo_sheet_analysis_cc

namespace blender::nodes::node_geo_sheet_curve_analysis_cc {

static void declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Curves"_ustr).supported_type(GeometryComponent::Type::Curve);
  b.add_input<decl::Int>("Curve Index"_ustr).default_value(-1).min(-1);
  b.add_input<decl::Int>("Resolution"_ustr).default_value(64).min(2).max(1024);
  b.add_input<decl::Float>("Comb Scale"_ustr).default_value(.2f);
  b.add_output<decl::Geometry>("Curves"_ustr).propagate_all_geometry();
  b.add_output<decl::Geometry>("Combs"_ustr);
  b.add_output<decl::Geometry>("Samples"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::Bool>("Approximate"_ustr)
      .description("The comb is a finite display sample, not a global continuity certificate");
  b.add_output<decl::String>("Error"_ustr);
}

static void execute(GeoNodeExecParams params)
{
  GeometrySet input = params.extract_input<GeometrySet>("Curves"_ustr);
  const int wanted = params.extract_input<int>("Curve Index"_ustr);
  const int resolution = std::clamp(params.extract_input<int>("Resolution"_ustr), 2, 1024);
  const double scale = params.extract_input<float>("Comb Scale"_ustr);
  const float4x4 world = sheet_node::tree_to_world(params);
  bool invertible;
  const auto to_tree = math::invert(world, invertible);
  sheet_node::EvaluationScope evaluation(sheet_node::node_key(params));
  std::string error;
  const Curves *curves = input.get_curves();
  if (!invertible || !std::isfinite(scale)) {
    error = "Curve combs need a finite scale and nonsingular placement";
  }
  if (wanted >= 0 && (!curves || wanted >= curves->geometry.wrap().curves_num())) {
    error = "No curve at the requested analysis index";
  }
  Vector<float3> combs, positions;
  Vector<float> values, factors;
  Vector<int> indices;
  Vector<bool> valid;
  if (curves && error.empty()) {
    const auto &geometry = curves->geometry.wrap();
    if (int64_t(wanted < 0 ? geometry.curves_num() : 1) * resolution > 1000000) {
      error = "Curve analysis exceeds the 1000000 sample budget";
    }
    else {
      Curve *legacy = sheet_curves_to_legacy(geometry);
      if (BLI_listbase_count(&legacy->nurb) != geometry.curves_num()) {
        error = "Curve analysis needs NURBS, Bezier or polyline inputs";
      }
      int index = 0;
      for (const Nurb &nu : legacy->nurb) {
        const int current = index++;
        if (!error.empty() || (wanted >= 0 && current != wanted)) {
          continue;
        }
        Nurb *working = sheet_surface_working_curve({legacy, &nu, nullptr, world});
        if (!working) {
          error = "The curve cannot supply an exact derivative representation";
          break;
        }
        for (const int i : IndexRange(resolution)) {
          if (sheet_solve_cancelled()) {
            error = "Curve analysis cancelled; input retained";
            break;
          }
          const double factor = double(i) / (resolution - 1);
          const auto sample = sheet_query::evaluate_curve(*working, float4x4::identity(), factor);
          if (!sample.valid || !node_geo_sheet_analysis_cc::finite(sample.position)) {
            error = "Curve analysis encountered an invalid position";
            break;
          }
          const bool usable = sample.tangent_valid && std::isfinite(sample.curvature);
          positions.append(math::transform_point(to_tree, float3(sample.position)));
          values.append(usable ? sample.curvature : 0);
          factors.append(factor);
          indices.append(current);
          valid.append(usable);
          if (usable) {
            const double3 normal = math::normalize(
                sample.second_derivative -
                sample.tangent * math::dot(sample.second_derivative, sample.tangent));
            const double3 tip = sample.position + normal * sample.curvature * scale;
            if (!node_geo_sheet_analysis_cc::finite(tip)) {
              error = "Curve comb coordinates exceed the finite display range";
              break;
            }
            combs.append(positions.last());
            combs.append(math::transform_point(to_tree, float3(tip)));
          }
        }
        BKE_nurb_free(working);
      }
      BKE_id_free(nullptr, legacy);
    }
  }
  GeometrySet display, samples;
  if (error.empty()) {
    if (Curves *comb = node_geo_sheet_analysis_cc::segments(combs)) {
      display = GeometrySet::from_curves(comb);
    }
    if (!positions.is_empty()) {
      PointCloud *points = BKE_pointcloud_new_nomain(PointCloudType::Points, positions.size());
      points->positions_for_write().copy_from(positions);
      auto attributes = points->attributes_for_write();
      auto value = attributes.lookup_or_add_for_write_only_span<float>("sheet_analysis_value",
                                                                       bke::AttrDomain::Point);
      value.span.copy_from(values);
      value.finish();
      auto parameter = attributes.lookup_or_add_for_write_only_span<float>("sheet_curve_factor",
                                                                           bke::AttrDomain::Point);
      parameter.span.copy_from(factors);
      parameter.finish();
      auto curve_index = attributes.lookup_or_add_for_write_only_span<int>("sheet_curve_index",
                                                                           bke::AttrDomain::Point);
      curve_index.span.copy_from(indices);
      curve_index.finish();
      auto validity = attributes.lookup_or_add_for_write_only_span<bool>("sheet_analysis_valid",
                                                                         bke::AttrDomain::Point);
      validity.span.copy_from(valid);
      validity.finish();
      samples = GeometrySet::from_pointcloud(points);
    }
  }
  else {
    params.error_message_add(NodeWarningType::Warning, error);
  }
  params.set_output("Curves"_ustr, std::move(input));
  params.set_output("Combs"_ustr, std::move(display));
  params.set_output("Samples"_ustr, std::move(samples));
  params.set_output("Success"_ustr, error.empty());
  params.set_output("Approximate"_ustr, true);
  params.set_output("Error"_ustr, std::move(error));
}

static void register_curve_node()
{
  static bke::bNodeType type;
  geo_node_type_base(&type, "GeometryNodeSheetCurveAnalysis"_ustr);
  type.ui_name = "Exact Curve Analysis";
  type.ui_description = "Display sampled curvature combs from exact rational curve derivatives";
  type.nclass = NODE_CLASS_GEOMETRY;
  type.declare = declare;
  type.geometry_node_execute = execute;
  bke::node_register_type(type);
}
NOD_REGISTER_NODE(register_curve_node)

}  // namespace blender::nodes::node_geo_sheet_curve_analysis_cc
