/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "node_geometry_sheet_fields.hh"

#include <cmath>

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_query_cc {

static void edge_declare(NodeDeclarationBuilder &b)
{
  b.add_output<decl::Float>("Length"_ustr)
      .subtype(PROP_DISTANCE)
      .structure_type(StructureType::Field)
      .description("Logical edge length in world Blender units; invalid measurements return zero");
  b.add_output<decl::Bool>("Is Boundary"_ustr)
      .structure_type(StructureType::Field)
      .description("Unpaired logical edge, excluding collapsed poles of a closed surface");
  b.add_output<decl::Bool>("Is Seam"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Bool>("Length Valid"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Bool>("Sampled"_ustr)
      .structure_type(StructureType::Field)
      .description(
          "Length uses a sampled or guessed curve; other lengths use numerical quadrature");
  b.add_output<decl::Int>("ID"_ustr)
      .structure_type(StructureType::Field)
      .description("Element ID on the current body, not a persistent cross-body reference");
  for (const UString name :
       {"Vertex A ID"_ustr, "Vertex B ID"_ustr, "Face A ID"_ustr, "Face B ID"_ustr})
  {
    b.add_output<decl::Int>(name).structure_type(StructureType::Field);
  }
}

static void edge_exec(GeoNodeExecParams params)
{
  using sheet_node::EdgeQuery;
  const auto world = sheet_node::tree_to_world(params);
  params.set_output(
      "Length"_ustr,
      sheet_node::native_logical_field(
          sheet_node::edge_query_field(EdgeQuery::Length), sheet_node::QueryDomain::Edge, world));
  params.set_output(
      "Is Boundary"_ustr,
      sheet_node::native_logical_field(sheet_node::edge_query_field(EdgeQuery::Boundary),
                                       sheet_node::QueryDomain::Edge,
                                       world));
  params.set_output("Is Seam"_ustr,
                    sheet_node::native_logical_field(sheet_node::edge_query_field(EdgeQuery::Seam),
                                                     sheet_node::QueryDomain::Edge,
                                                     world));
  params.set_output(
      "Length Valid"_ustr,
      sheet_node::native_logical_field(
          sheet_node::edge_query_field(EdgeQuery::Valid), sheet_node::QueryDomain::Edge, world));
  params.set_output(
      "Sampled"_ustr,
      sheet_node::native_logical_field(
          sheet_node::edge_query_field(EdgeQuery::Sampled), sheet_node::QueryDomain::Edge, world));
  params.set_output("ID"_ustr,
                    sheet_node::native_logical_field(sheet_node::edge_query_field(EdgeQuery::ID),
                                                     sheet_node::QueryDomain::Edge,
                                                     world));
  params.set_output(
      "Vertex A ID"_ustr,
      sheet_node::native_logical_field(
          sheet_node::edge_query_field(EdgeQuery::VertexA), sheet_node::QueryDomain::Edge, world));
  params.set_output(
      "Vertex B ID"_ustr,
      sheet_node::native_logical_field(
          sheet_node::edge_query_field(EdgeQuery::VertexB), sheet_node::QueryDomain::Edge, world));
  params.set_output(
      "Face A ID"_ustr,
      sheet_node::native_logical_field(
          sheet_node::edge_query_field(EdgeQuery::FaceA), sheet_node::QueryDomain::Edge, world));
  params.set_output(
      "Face B ID"_ustr,
      sheet_node::native_logical_field(
          sheet_node::edge_query_field(EdgeQuery::FaceB), sheet_node::QueryDomain::Edge, world));
}

static void face_declare(NodeDeclarationBuilder &b)
{
  b.add_output<decl::Float>("Area"_ustr)
      .structure_type(StructureType::Field)
      .description("Trimmed face area in squared world Blender units; requires uniform scale");
  b.add_output<decl::Bool>("Is Largest"_ustr)
      .structure_type(StructureType::Field)
      .description(
          "One largest face per current body; ties choose the smallest element ID. "
          "False for all faces if any area is invalid");
  b.add_output<decl::Bool>("Area Valid"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Bool>("Sampled"_ustr)
      .structure_type(StructureType::Field)
      .description("Integration uses sampled trim boundaries; all areas use numerical quadrature");
  b.add_output<decl::Int>("ID"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Int>("Edge Count"_ustr).structure_type(StructureType::Field);
}

static void face_exec(GeoNodeExecParams params)
{
  using sheet_node::FaceQuery;
  const auto world = sheet_node::tree_to_world(params);
  params.set_output("Area"_ustr,
                    sheet_node::native_logical_field(sheet_node::face_query_field(FaceQuery::Area),
                                                     sheet_node::QueryDomain::Face,
                                                     world));
  params.set_output(
      "Is Largest"_ustr,
      sheet_node::native_logical_field(
          sheet_node::face_query_field(FaceQuery::Largest), sheet_node::QueryDomain::Face, world));
  params.set_output(
      "Area Valid"_ustr,
      sheet_node::native_logical_field(
          sheet_node::face_query_field(FaceQuery::Valid), sheet_node::QueryDomain::Face, world));
  params.set_output(
      "Sampled"_ustr,
      sheet_node::native_logical_field(
          sheet_node::face_query_field(FaceQuery::Sampled), sheet_node::QueryDomain::Face, world));
  params.set_output("ID"_ustr,
                    sheet_node::native_logical_field(sheet_node::face_query_field(FaceQuery::ID),
                                                     sheet_node::QueryDomain::Face,
                                                     world));
  params.set_output(
      "Edge Count"_ustr,
      sheet_node::native_logical_field(sheet_node::face_query_field(FaceQuery::EdgeCount),
                                       sheet_node::QueryDomain::Face,
                                       world));
}

static void mass_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Int>("Body Index"_ustr)
      .min(0)
      .description("Body to measure, starting at zero");
  b.add_output<decl::Float>("Area"_ustr);
  b.add_output<decl::Float>("Volume"_ustr);
  b.add_output<decl::Vector>("Centroid"_ustr)
      .description("Volume centroid in world space, valid only for a measured closed solid");
  b.add_output<decl::Bool>("Area Valid"_ustr);
  b.add_output<decl::Bool>("Volume Valid"_ustr);
  b.add_output<decl::Bool>("Centroid Valid"_ustr);
  b.add_output<decl::Bool>("Is Closed"_ustr);
  b.add_output<decl::Bool>("Sampled"_ustr)
      .description(
          "Integration uses sampled trim boundaries; all results use numerical quadrature");
  b.add_output<decl::Int>("Edge Count"_ustr)
      .description("Logical edges, counting paired coedges once");
  b.add_output<decl::Int>("Face Count"_ustr);
  b.add_output<decl::Int>("Vertex Count"_ustr);
  b.add_output<decl::Int>("Body Count"_ustr);
  b.add_output<decl::Vector>("Area Centroid"_ustr)
      .description("Surface-area centroid in world space, also valid for measured open sheets");
  b.add_output<decl::Bool>("Area Centroid Valid"_ustr);
}

static void mass_exec(GeoNodeExecParams params)
{
  const GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const int index = params.extract_input<int>("Body Index"_ustr);
  const bke::SheetComponent *sheet = geometry.get_component<bke::SheetComponent>();
  const int count = sheet != nullptr ? sheet->bodies_num() : 0;
  sheet_query::Mass mass;
  sheet_query::Topology topology;
  if (index >= 0 && index < count) {
    const float4x4 matrix = sheet_node::tree_to_world(params) * sheet->transform(index);
    const Curve &body = *sheet->get(index);
    mass = sheet_query::mass(body, matrix);
    topology = sheet_query::topology(body, matrix, false, false);
    mass.area.valid &= std::isfinite(float(mass.area.value));
    mass.volume.valid &= std::isfinite(float(mass.volume.value));
    mass.centroid_valid &= mass.volume.valid && std::isfinite(float(mass.centroid.x)) &&
                           std::isfinite(float(mass.centroid.y)) &&
                           std::isfinite(float(mass.centroid.z));
    mass.area_centroid_valid &= mass.area.valid && std::isfinite(float(mass.area_centroid.x)) &&
                                std::isfinite(float(mass.area_centroid.y)) &&
                                std::isfinite(float(mass.area_centroid.z));
  }
  else {
    params.error_message_add(NodeWarningType::Info, TIP_("No sheet body at this index"));
  }
  params.set_output("Area"_ustr, float(mass.area.valid ? mass.area.value : 0.0));
  params.set_output("Volume"_ustr, float(mass.volume.valid ? mass.volume.value : 0.0));
  params.set_output("Centroid"_ustr, float3(mass.centroid_valid ? mass.centroid : double3(0.0)));
  params.set_output("Area Valid"_ustr, mass.area.valid);
  params.set_output("Volume Valid"_ustr, mass.volume.valid);
  params.set_output("Centroid Valid"_ustr, mass.centroid_valid);
  params.set_output("Area Centroid"_ustr,
                    float3(mass.area_centroid_valid ? mass.area_centroid : double3(0.0)));
  params.set_output("Area Centroid Valid"_ustr, mass.area_centroid_valid);
  params.set_output("Is Closed"_ustr, mass.closed);
  params.set_output("Sampled"_ustr, mass.area.sampled || mass.volume.sampled);
  params.set_output("Edge Count"_ustr, int(topology.edges.size()));
  params.set_output("Face Count"_ustr, int(topology.faces.size()));
  params.set_output("Vertex Count"_ustr, int(topology.vertices.size()));
  params.set_output("Body Count"_ustr, count);
}

enum StatisticsDomain : int { STAT_EDGE = 0, STAT_FACE = 1, STAT_VERTEX = 2 };

static const EnumPropertyItem domain_items[] = {
    {STAT_EDGE, "EDGE", 0, N_("Edge"), N_("Logical sheet edges")},
    {STAT_FACE, "FACE", 0, N_("Face"), N_("Trimmed sheet faces")},
    {STAT_VERTEX, "VERTEX", 0, N_("Vertex"), N_("Sheet vertices")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void statistics_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Menu>("Domain"_ustr).static_items(domain_items).default_value(STAT_EDGE);
  b.add_input<decl::Int>("Body Index"_ustr).min(0);
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field();
  b.add_input<decl::Float>("Value"_ustr)
      .evaluated_geometry_field()
      .description("Sheet field to reduce; connect Length or Area from a Sheet Info node");
  b.add_output<decl::Int>("Count"_ustr);
  b.add_output<decl::Float>("Sum"_ustr);
  b.add_output<decl::Float>("Mean"_ustr);
  b.add_output<decl::Float>("Min"_ustr);
  b.add_output<decl::Float>("Max"_ustr);
  b.add_output<decl::Bool>("Valid"_ustr)
      .description(
          "Nonempty selection with finite values. Combine measurement validity fields "
          "with Selection to exclude measurements that could not be computed");
}

static void statistics_exec(GeoNodeExecParams params)
{
  const GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const StatisticsDomain domain = params.extract_input<StatisticsDomain>("Domain"_ustr);
  const int index = params.extract_input<int>("Body Index"_ustr);
  const Field<bool> selection = params.extract_input<Field<bool>>("Selection"_ustr);
  const Field<float> value = params.extract_input<Field<float>>("Value"_ustr);
  const bke::SheetComponent *sheet = geometry.get_component<bke::SheetComponent>();
  int count = 0;
  double sum = 0.0;
  float minimum = 0.0f, maximum = 0.0f;
  bool valid = false;
  if (sheet != nullptr && index >= 0 && index < sheet->bodies_num()) {
    const sheet_node::QueryFieldContext context(*sheet->get(index),
                                                sheet_node::tree_to_world(params) *
                                                    sheet->transform(index),
                                                sheet_node::QueryDomain(domain),
                                                sheet->version(index),
                                                index,
                                                sheet);
    fn::FieldEvaluator evaluator(context, context.size());
    evaluator.set_selection(selection);
    evaluator.add(value);
    evaluator.evaluate();
    const VArray<float> values = evaluator.get_evaluated<float>(0);
    valid = true;
    evaluator.get_evaluated_selection_as_mask().foreach_index([&](const int64_t i) {
      const float v = values[i];
      if (!std::isfinite(v)) {
        valid = false;
      }
      if (count == 0) {
        minimum = maximum = v;
      }
      else {
        minimum = std::min(minimum, v);
        maximum = std::max(maximum, v);
      }
      sum += v;
      count++;
    });
    valid &= count > 0 && std::isfinite(sum) && std::isfinite(float(sum));
  }
  else {
    params.error_message_add(NodeWarningType::Info, TIP_("No sheet body at this index"));
  }
  params.set_output("Count"_ustr, count);
  params.set_output("Sum"_ustr, valid ? float(sum) : 0.0f);
  params.set_output("Mean"_ustr, valid ? float(sum / count) : 0.0f);
  params.set_output("Min"_ustr, valid ? minimum : 0.0f);
  params.set_output("Max"_ustr, valid ? maximum : 0.0f);
  params.set_output("Valid"_ustr, valid);
}

static void vertex_declare(NodeDeclarationBuilder &b)
{
  b.add_output<decl::Vector>("Position"_ustr)
      .structure_type(StructureType::Field)
      .description("Vertex position in world Blender units");
  for (const UString name : {"ID"_ustr, "Edge Count"_ustr, "Face Count"_ustr}) {
    b.add_output<decl::Int>(name).structure_type(StructureType::Field);
  }
}

static void vertex_exec(GeoNodeExecParams params)
{
  using sheet_node::VertexQuery;
  params.set_output("Position"_ustr, sheet_node::vertex_position_field());
  params.set_output("ID"_ustr, sheet_node::vertex_query_field(VertexQuery::ID));
  params.set_output("Edge Count"_ustr, sheet_node::vertex_query_field(VertexQuery::EdgeCount));
  params.set_output("Face Count"_ustr, sheet_node::vertex_query_field(VertexQuery::FaceCount));
}

static void source_declare(NodeDeclarationBuilder &b)
{
  for (const UString name : {"Step ID"_ustr,
                             "Source Kind"_ustr,
                             "Source Key"_ustr,
                             "Tag Count"_ustr,
                             "Role"_ustr,
                             "Split Depth"_ustr,
                             "Split Path 1"_ustr,
                             "Split Path 2"_ustr,
                             "Split Path 3"_ustr,
                             "Split Path 4"_ustr})
  {
    b.add_output<decl::Int>(name).structure_type(StructureType::Field);
  }
}

static void source_exec(GeoNodeExecParams params)
{
  params.set_output("Step ID"_ustr, sheet_node::source_query_field(0));
  params.set_output("Source Kind"_ustr, sheet_node::source_query_field(1));
  params.set_output("Source Key"_ustr, sheet_node::source_query_field(2));
  params.set_output("Tag Count"_ustr, sheet_node::source_query_field(3));
  params.set_output("Role"_ustr, sheet_node::source_query_field(4));
  params.set_output("Split Depth"_ustr, sheet_node::source_query_field(5));
  params.set_output("Split Path 1"_ustr, sheet_node::source_query_field(6));
  params.set_output("Split Path 2"_ustr, sheet_node::source_query_field(7));
  params.set_output("Split Path 3"_ustr, sheet_node::source_query_field(8));
  params.set_output("Split Path 4"_ustr, sheet_node::source_query_field(9));
}

static void adapt_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Menu>("Source Domain"_ustr).static_items(domain_items);
  b.add_input<decl::Float>("Value"_ustr).structure_type(StructureType::Field);
  b.add_input<decl::Bool>("Selection"_ustr).structure_type(StructureType::Field);
  b.add_input<decl::Bool>("All"_ustr)
      .description("Boolean conversion requires all incident elements instead of any");
  b.add_output<decl::Float>("Value"_ustr)
      .structure_type(StructureType::Field)
      .description("Mean of incident source values; zero when there are none");
  b.add_output<decl::Bool>("Selection"_ustr)
      .structure_type(StructureType::Field)
      .description("Any or all incident source selections; false when there are none");
}

static void adapt_exec(GeoNodeExecParams params)
{
  const auto domain = params.extract_input<sheet_node::QueryDomain>("Source Domain"_ustr);
  const bool all = params.extract_input<bool>("All"_ustr);
  params.set_output(
      "Value"_ustr,
      sheet_node::adapt_field(params.extract_input<Field<float>>("Value"_ustr), domain, all));
  params.set_output(
      "Selection"_ustr,
      sheet_node::adapt_field(params.extract_input<Field<bool>>("Selection"_ustr), domain, all));
}

static void capture_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Menu>("Domain"_ustr).static_items(domain_items);
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field();
  b.add_input<decl::Float>("Value"_ustr).evaluated_geometry_field();
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
  b.add_output<decl::Bool>("Selection"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Float>("Value"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Bool>("Valid"_ustr)
      .structure_type(StructureType::Field)
      .description(
          "Same body version and domain as the capture; false after a topology operation or on "
          "another body");
}

static void capture_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const auto domain = params.extract_input<sheet_node::QueryDomain>("Domain"_ustr);
  const Field<bool> selection = params.extract_input<Field<bool>>("Selection"_ustr);
  const Field<float> value = params.extract_input<Field<float>>("Value"_ustr);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  if (sheet && !sheet->is_empty()) {
    Vector<sheet_node::CapturedFields> captures;
    for (const int i : IndexRange(sheet->bodies_num())) {
      const sheet_node::QueryFieldContext context(*sheet->get(i),
                                                  sheet_node::tree_to_world(params) *
                                                      sheet->transform(i),
                                                  domain,
                                                  sheet->version(i),
                                                  i,
                                                  sheet);
      captures.append(sheet_node::capture_fields(context, selection, value));
    }
    const auto captured = sheet_node::merge_captures(captures);
    params.set_output("Selection"_ustr, captured.selection);
    params.set_output("Value"_ustr, captured.value);
    params.set_output("Valid"_ustr, captured.valid);
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
  params.set_default_remaining_outputs();
}

static void remap_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Source"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Earlier body version on which Selection and Value are evaluated");
  b.add_input<decl::Geometry>("Target"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("The same version or a downstream result of Source");
  b.add_input<decl::Menu>("Domain"_ustr).static_items(domain_items);
  b.add_input<decl::Int>("Source Body Index"_ustr).min(0);
  b.add_input<decl::Int>("Target Body Index"_ustr).min(0);
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field();
  b.add_input<decl::Float>("Value"_ustr).evaluated_geometry_field();
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
  b.add_output<decl::Bool>("Selection"_ustr)
      .structure_type(StructureType::Field)
      .description("Union of the source selections on surviving target elements");
  b.add_output<decl::Float>("Value"_ustr)
      .structure_type(StructureType::Field)
      .description("Splits inherit their value; merges take the mean of selected source values");
  b.add_output<decl::Bool>("Valid"_ustr)
      .structure_type(StructureType::Field)
      .description("Unambiguous finite mapping, valid only on this target version and domain");
  b.add_output<decl::Int>("Match Count"_ustr)
      .structure_type(StructureType::Field)
      .description("Number of source elements mapped to this target; greater than one is a merge");
  b.add_output<decl::Bool>("Is Split"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Int>("Count"_ustr).description("Number of selected target elements");
  b.add_output<decl::Int>("Lost Count"_ustr)
      .description("Selected source elements with no surviving target");
  b.add_output<decl::Int>("Ambiguous Count"_ustr)
      .description("Selected sources rejected because their mapping is ambiguous");
  b.add_output<decl::Bool>("Compatible"_ustr)
      .description("Target belongs to Source's downstream version lineage");
}

static void remap_exec(GeoNodeExecParams params)
{
  const GeometrySet source = params.extract_input<GeometrySet>("Source"_ustr);
  GeometrySet target = params.extract_input<GeometrySet>("Target"_ustr);
  const auto domain = params.extract_input<sheet_node::QueryDomain>("Domain"_ustr);
  const auto selection = params.extract_input<Field<bool>>("Selection"_ustr);
  const auto value = params.extract_input<Field<float>>("Value"_ustr);
  const auto *from = source.get_component<bke::SheetComponent>();
  const auto *to = target.get_component<bke::SheetComponent>();
  const int a = params.extract_input<int>("Source Body Index"_ustr);
  const int b = params.extract_input<int>("Target Body Index"_ustr);
  if (from && to && a >= 0 && a < from->bodies_num() && b >= 0 && b < to->bodies_num()) {
    const float4x4 world = sheet_node::tree_to_world(params);
    const sheet_node::QueryFieldContext source_context(
        *from->get(a), world * from->transform(a), domain, from->version(a), a, from);
    const sheet_node::QueryFieldContext target_context(
        *to->get(b), world * to->transform(b), domain, to->version(b), b, to);
    const auto mapped = sheet_node::remap_fields(source_context, target_context, selection, value);
    params.set_output("Selection"_ustr, mapped.fields.selection);
    params.set_output("Value"_ustr, mapped.fields.value);
    params.set_output("Valid"_ustr, mapped.fields.valid);
    params.set_output("Match Count"_ustr, mapped.match_count);
    params.set_output("Is Split"_ustr, mapped.split);
    params.set_output("Count"_ustr, mapped.count);
    params.set_output("Lost Count"_ustr, mapped.lost);
    params.set_output("Ambiguous Count"_ustr, mapped.ambiguous);
    params.set_output("Compatible"_ustr, mapped.compatible);
    if (!mapped.compatible) {
      params.error_message_add(NodeWarningType::Warning,
                               TIP_("Target must be the Source version or its downstream result; "
                                    "unrelated bodies and sibling branches cannot be remapped"));
    }
  }
  else {
    params.error_message_add(NodeWarningType::Error,
                             TIP_("Remap source or target body index is out of range"));
  }
  params.set_output("Sheet"_ustr, std::move(target));
  params.set_default_remaining_outputs();
}

static void node_register()
{
  static bke::bNodeType edge;
  geo_node_type_base(&edge, "GeometryNodeSheetEdgeInfo"_ustr);
  edge.ui_name = "Sheet Edge Info";
  edge.ui_description = "Query logical sheet edges on a connected Selection input";
  edge.nclass = NODE_CLASS_INPUT;
  edge.declare = edge_declare;
  edge.geometry_node_execute = edge_exec;
  bke::node_register_type(edge);

  static bke::bNodeType face;
  geo_node_type_base(&face, "GeometryNodeSheetFaceInfo"_ustr);
  face.ui_name = "Sheet Face Info";
  face.ui_description = "Query trimmed sheet faces on a connected Selection input";
  face.nclass = NODE_CLASS_INPUT;
  face.declare = face_declare;
  face.geometry_node_execute = face_exec;
  bke::node_register_type(face);

  static bke::bNodeType mass;
  geo_node_type_base(&mass, "GeometryNodeSheetMeasure"_ustr);
  mass.ui_name = "Sheet Measure";
  mass.ui_description = "Measure a sheet body in world space, with validity and sampling status";
  mass.nclass = NODE_CLASS_GEOMETRY;
  mass.declare = mass_declare;
  mass.geometry_node_execute = mass_exec;
  bke::node_register_type(mass);

  static bke::bNodeType statistics;
  geo_node_type_base(&statistics, "GeometryNodeSheetStatistics"_ustr);
  statistics.ui_name = "Sheet Statistics";
  statistics.ui_description =
      "Reduce fields on one body's logical edges or faces to numeric values";
  statistics.nclass = NODE_CLASS_GEOMETRY;
  statistics.declare = statistics_declare;
  statistics.geometry_node_execute = statistics_exec;
  bke::node_register_type(statistics);

  static bke::bNodeType vertex;
  geo_node_type_base(&vertex, "GeometryNodeSheetVertexInfo"_ustr);
  vertex.ui_name = "Sheet Vertex Info";
  vertex.ui_description = "Query sheet vertex positions and adjacency";
  vertex.nclass = NODE_CLASS_INPUT;
  vertex.declare = vertex_declare;
  vertex.geometry_node_execute = vertex_exec;
  bke::node_register_type(vertex);

  static bke::bNodeType source;
  geo_node_type_base(&source, "GeometryNodeSheetSourceInfo"_ustr);
  source.ui_name = "Sheet Source Info";
  source.ui_description =
      "Read root source labels and split path for the first tag in step/kind/key/role order";
  source.nclass = NODE_CLASS_INPUT;
  source.declare = source_declare;
  source.geometry_node_execute = source_exec;
  bke::node_register_type(source);

  static bke::bNodeType adapt;
  geo_node_type_base(&adapt, "GeometryNodeSheetEvaluateOnDomain"_ustr);
  adapt.ui_name = "Sheet Evaluate on Domain";
  adapt.ui_description =
      "Evaluate Sheet fields on a source domain and reduce incident values on the consumer domain";
  adapt.nclass = NODE_CLASS_CONVERTER;
  adapt.declare = adapt_declare;
  adapt.geometry_node_execute = adapt_exec;
  bke::node_register_type(adapt);

  static bke::bNodeType capture;
  geo_node_type_base(&capture, "GeometryNodeSheetCapture"_ustr);
  capture.ui_name = "Sheet Capture";
  capture.ui_description =
      "Capture a selection and numeric field on one body version, with explicit validity";
  capture.nclass = NODE_CLASS_GEOMETRY;
  capture.declare = capture_declare;
  capture.geometry_node_execute = capture_exec;
  bke::node_register_type(capture);

  static bke::bNodeType remap;
  geo_node_type_base(&remap, "GeometryNodeSheetRemap"_ustr);
  remap.ui_name = "Sheet Remap";
  remap.ui_description =
      "Transfer selection and values to downstream topology using recorded sources, with split, "
      "merge and loss reporting";
  remap.nclass = NODE_CLASS_GEOMETRY;
  remap.declare = remap_declare;
  remap.geometry_node_execute = remap_exec;
  bke::node_register_type(remap);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_query_cc
