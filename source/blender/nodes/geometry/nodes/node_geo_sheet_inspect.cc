/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_pointcloud.hh"
#include "DNA_pointcloud_types.h"

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_inspect_cc {

static const EnumPropertyItem domains[] = {
    {0, "EDGE", 0, N_("Edge"), N_("Logical edges, counting coedge partners once")},
    {1, "FACE", 0, N_("Face"), N_("Trimmed faces")},
    {2, "VERTEX", 0, N_("Vertex"), N_("Topological vertices")},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem stored_selections[] = {
    {0, "ALL", 0, N_("All"), N_("All stored references")},
    {1, "NEUTRAL", 0, N_("Draft Neutral"), N_("The first stored reference")},
    {2, "DRAFTED", 0, N_("Draft Faces"), N_("Stored references after the neutral face")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Menu>("Domain"_ustr).static_items(domains).default_value(MenuValue(0));
  b.add_input<decl::Int>("Body Index"_ustr).min(0);
  sheet_node::declare_selection(b);
  b.add_input<decl::Float>("Value"_ustr).evaluated_geometry_field();
  b.add_input<decl::Menu>("Stored Selection"_ustr)
      .static_items(stored_selections)
      .default_value(MenuValue(0));
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
  b.add_output<decl::Bool>("Selection"_ustr).structure_type(StructureType::Field);
  b.add_output<decl::Geometry>("Debug Points"_ustr)
      .description("One point per logical element, with IDs, selection and value attributes");
  b.add_output<decl::Int>("Count"_ustr);
  b.add_output<decl::Int>("Selected Count"_ustr);
  b.add_output<decl::Int>("Lost Count"_ustr);
  b.add_output<decl::Int>("Body Count"_ustr);
}

static void node_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const int index = params.extract_input<int>("Body Index"_ustr);
  const auto domain = params.extract_input<sheet_node::QueryDomain>("Domain"_ustr);
  const int stored_selection = params.extract_input<MenuValue>("Stored Selection"_ustr).value;
  Field<bool> selected = params.extract_input<Field<bool>>("Selection"_ustr);
  const Field<float> value = params.extract_input<Field<float>>("Value"_ustr);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  const int count = sheet ? sheet->bodies_num() : 0;
  params.set_output("Body Count"_ustr, count);
  if (index < 0 || index >= count) {
    params.set_output("Sheet"_ustr, std::move(geometry));
    params.set_default_remaining_outputs();
    return;
  }
  const sheet_node::QueryFieldContext context(*sheet->get(index),
                                              sheet_node::tree_to_world(params) *
                                                  sheet->transform(index),
                                              domain,
                                              sheet->version(index),
                                              index);
  int lost = 0;
  if (!sheet_node::selection_is_linked(params.node())) {
    auto refs = sheet_node::node_refs(params.node());
    auto stored_ids = sheet_node::node_ids(params.node());
    if (stored_selection == 1) {
      refs.resize(std::min<int>(1, refs.size()));
      stored_ids.resize(std::min<int>(1, stored_ids.size()));
    }
    else if (stored_selection == 2) {
      if (!refs.is_empty()) {
        refs.remove(0);
      }
      if (!stored_ids.is_empty()) {
        stored_ids.remove(0);
      }
    }
    Vector<int> ids = refs.is_empty() ? stored_ids :
                                        sheet_query::resolve_refs(context.body, refs, lost);
    const auto *storage = sheet_node::node_storage(params.node());
    if (storage && storage->selection_body && storage->selection_body != index + 1) {
      ids.clear();
      lost = 0;
    }
    for (const int id : ids) {
      bool found = false;
      for (const int64_t i : IndexRange(context.size())) {
        found |= context.id(i) == id;
      }
      lost += !found;
    }
    selected = sheet_node::capture_ids(context, ids).selection;
  }
  const auto frozen = sheet_node::capture_fields(context, selected, value);
  fn::FieldEvaluator evaluator(context, context.size());
  evaluator.add(selected);
  evaluator.add(value);
  evaluator.evaluate();
  const auto selection = evaluator.get_evaluated<bool>(0);
  const auto values = evaluator.get_evaluated<float>(1);
  PointCloud *points = BKE_pointcloud_new_nomain(PointCloudType::Points, int(context.size()));
  auto attributes = points->attributes_for_write();
  auto ids = attributes.lookup_or_add_for_write_only_span<int>("sheet_element_id",
                                                               bke::AttrDomain::Point);
  auto bodies = attributes.lookup_or_add_for_write_only_span<int>("sheet_body_index",
                                                                  bke::AttrDomain::Point);
  auto chosen = attributes.lookup_or_add_for_write_only_span<bool>("sheet_selected",
                                                                   bke::AttrDomain::Point);
  auto data = attributes.lookup_or_add_for_write_only_span<float>("sheet_value",
                                                                  bke::AttrDomain::Point);
  MutableSpan<float3> positions = points->positions_for_write();
  int selected_count = 0;
  for (const int64_t i : IndexRange(context.size())) {
    ids.span[i] = context.id(i);
    bodies.span[i] = index;
    chosen.span[i] = selection[i];
    data.span[i] = values[i];
    selected_count += int(selection[i]);
    double3 center(0.0);
    const Vector<int> vertices = domain == sheet_node::QueryDomain::Vertex ?
                                     Vector<int>{int(i)} :
                                     context.neighbors(sheet_node::QueryDomain::Vertex, i);
    for (const int vertex : vertices) {
      center += context.topology.vertices[vertex].position;
    }
    if (!vertices.is_empty()) {
      center /= vertices.size();
    }
    positions[i] = math::transform_point(math::invert(sheet_node::tree_to_world(params)),
                                         float3(center));
  }
  ids.finish();
  bodies.finish();
  chosen.finish();
  data.finish();
  static const char *sources[] = {"sheet_source_step",
                                  "sheet_source_kind",
                                  "sheet_source_key",
                                  "sheet_source_tag_count",
                                  "sheet_source_role",
                                  "sheet_source_sub_depth",
                                  "sheet_source_split_path_0",
                                  "sheet_source_split_path_1",
                                  "sheet_source_split_path_2",
                                  "sheet_source_split_path_3"};
  fn::FieldEvaluator provenance(context, context.size());
  for (int query = 0; query < 10; query++) {
    provenance.add(sheet_node::source_query_field(query));
  }
  provenance.evaluate();
  for (int query = 0; query < 10; query++) {
    auto source = attributes.lookup_or_add_for_write_only_span<int>(sources[query],
                                                                    bke::AttrDomain::Point);
    provenance.get_evaluated<int>(query).materialize(source.span);
    source.finish();
  }
  params.set_output("Selection"_ustr, frozen.selection);
  params.set_output("Count"_ustr, int(context.size()));
  params.set_output("Selected Count"_ustr, selected_count);
  params.set_output("Lost Count"_ustr, lost);
  params.set_output("Debug Points"_ustr, GeometrySet::from_pointcloud(points));
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void body_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Int>("Body Index"_ustr).min(0);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
  b.add_output<decl::Int>("Body Count"_ustr);
  b.add_output<decl::Bool>("Valid"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
  b.add_output<decl::Bool>("Skipped"_ustr);
  b.add_output<decl::Int>("Input Index"_ustr);
  b.add_output<decl::Int>("Tool Index"_ustr);
  b.add_output<decl::String>("Error"_ustr);
  b.add_output<decl::Int>("Index"_ustr)
      .structure_type(StructureType::Field)
      .description(
          "Current body index on a Sheet field consumer; use to filter individual bodies");
}

static void body_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const int index = params.extract_input<int>("Body Index"_ustr);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  const int count = sheet ? sheet->bodies_num() : 0;
  params.set_output("Body Count"_ustr, count);
  params.set_output("Valid"_ustr, index >= 0 && index < count);
  params.set_output("Index"_ustr, sheet_node::body_index_field());
  if (index >= 0 && index < count) {
    const auto &status = sheet->status(index);
    params.set_output("Success"_ustr, status.success);
    params.set_output("Skipped"_ustr, status.skipped);
    params.set_output("Input Index"_ustr, status.input_index);
    params.set_output("Tool Index"_ustr, status.tool_index);
    params.set_output("Error"_ustr, status.error);
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
  params.set_default_remaining_outputs();
}

static void node_register()
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, "GeometryNodeSheetInspect"_ustr);
  ntype.ui_name = "Sheet Inspect";
  ntype.ui_description = "Inspect logical elements, stored tags, selections and numeric fields";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_exec;
  bke::node_register_type(ntype);

  static bke::bNodeType body;
  geo_node_type_base(&body, "GeometryNodeSheetBodyInfo"_ustr);
  body.ui_name = "Sheet Body Info";
  body.ui_description = "Read per-body operation results, errors and list pairing indices";
  body.nclass = NODE_CLASS_GEOMETRY;
  body.declare = body_declare;
  body.geometry_node_execute = body_exec;
  bke::node_register_type(body);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_inspect_cc
