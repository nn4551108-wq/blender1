/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * A sheet Boolean (#CU_HIST_SHEET_BOOLEAN; M2 of GN1 in memo/geometry_nodes_port_plan.md).
 */

#include "GEO_join_geometries.hh"
#include "GEO_sheet_nodes.hh"
#include "GEO_sheet_op.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"

namespace blender::nodes::node_geo_sheet_boolean_cc {

enum SheetBooleanOperation : int {
  SHEET_BOOLEAN_UNION = 0,
  SHEET_BOOLEAN_DIFFERENCE = 1,
  SHEET_BOOLEAN_INTERSECT = 2,
  SHEET_BOOLEAN_SPLIT = 3,
};

static const EnumPropertyItem operation_items[] = {
    {SHEET_BOOLEAN_UNION, "UNION", 0, N_("Union"), N_("Keep what is in either body")},
    {SHEET_BOOLEAN_DIFFERENCE,
     "DIFFERENCE",
     0,
     N_("Difference"),
     N_("Cut the tools out of the body")},
    {SHEET_BOOLEAN_INTERSECT, "INTERSECT", 0, N_("Intersect"), N_("Keep what is in both")},
    {SHEET_BOOLEAN_SPLIT, "SPLIT", 0, N_("Split"), N_("Outside in Sheet, inside in Inside")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body to change");
  b.add_input<decl::Geometry>("Tools"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .multi_input()
      .description("Tool bodies, applied from the top");
  b.add_input<decl::Menu>("Operation"_ustr)
      .static_items(operation_items)
      .default_value(SHEET_BOOLEAN_DIFFERENCE)
      .optional_label();
  sheet_node::declare_matching(b);
  b.add_input<decl::Float>("Tolerance"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0f)
      .default_value(0.0f)
      .description("How far surfaces may miss and still meet. Zero keeps the body's");
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
  b.add_output<decl::Geometry>("Inside"_ustr)
      .description("Split's inside half, with independent topology and provenance");
  b.add_output<decl::Bool>("New Edges"_ustr)
      .structure_type(StructureType::Field)
      .description("New cut edges between the body and tools, on this result version only");
  b.add_output<decl::Geometry>("New Edge Curves"_ustr)
      .description(
          "Extracted cut edges; retained tool boundaries and split old edges are excluded");
  b.add_output<decl::Int>("New Edge Count"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
}

static void node_geo_exec(GeoNodeExecParams params)
{
  const GeometrySet original = params.extract_input<GeometrySet>("Sheet"_ustr);
  bke::List<GeometrySet> tool_geometries =
      params.extract_input<bke::List<GeometrySet>>("Tools"_ustr);
  const int operation = params.extract_input<MenuValue>("Operation"_ustr).value;
  const int matching = params.extract_input<MenuValue>("Matching"_ustr).value;
  const float tolerance = params.extract_input<float>("Tolerance"_ustr);
  const bke::SheetComponent empty_input;
  const auto *input = original.get_component<bke::SheetComponent>();
  if (!input) {
    input = &empty_input;
  }
  Vector<sheet_op::Tool> tools;
  Vector<bool> valid_tools;
  const bke::SheetComponent *first_tool = nullptr;
  int first_tool_index = -1;
  for (const GeometrySet &geometry : tool_geometries.ensure_array_storage()) {
    if (const auto *component = geometry.get_component<bke::SheetComponent>()) {
      for (const int i : IndexRange(component->bodies_num())) {
        if (BLI_listbase_is_empty(&component->get(i)->sheet_faces)) {
          continue;
        }
        if (first_tool == nullptr) {
          first_tool = component;
          first_tool_index = i;
        }
        tools.append(
            {component->get(i), sheet_node::tree_to_world(params) * component->transform(i)});
        valid_tools.append(bke::sheet::transform_is_similarity(component->transform(i)));
      }
    }
  }
  /* All Tools is a sequential set operation: empty union A union B must solve A union B,
   * rather than output overlapping, uncombined tool items. Independent matching modes
   * have no pairs when the source list is empty. */
  bke::SheetComponent union_seed;
  const bool seeded_union = input->bodies_num() == 0 && operation == SHEET_BOOLEAN_UNION &&
                            matching == 0 && first_tool != nullptr;
  if (seeded_union) {
    union_seed.add_copy(*first_tool->get(first_tool_index),
                        first_tool->transform(first_tool_index),
                        first_tool->version(first_tool_index));
    union_seed.copy_body_attributes(*first_tool, first_tool_index, 0);
    union_seed.set_identity(0, first_tool->identity(first_tool_index));
    union_seed.set_path(0, first_tool->path(first_tool_index));
    union_seed.empty_paths = input->empty_paths;
    input = &union_seed;
    tools.remove(0);
    valid_tools.remove(0);
  }
  GeometrySet geometry = original, inside;
  auto &output = geometry.get_component_for_write<bke::SheetComponent>();
  output.clear();
  auto &inner = inside.get_component_for_write<bke::SheetComponent>();
  output.empty_paths = inner.empty_paths = input->empty_paths;
  if (input->bodies_num() == 0) {
    /* A successful empty result remains empty downstream. */
    params.set_output("Success"_ustr, true);
    params.set_output("Inside"_ustr, std::move(inside));
    params.set_output("Sheet"_ustr, std::move(geometry));
    params.set_default_remaining_outputs();
    return;
  }
  Vector<int> source_indices, inner_indices;
  Set<uint64_t> occurrences;
  Vector<std::pair<int, int>> pairs;
  std::string pairing_error;
  const bool paired = sheet_node::body_pairs(
      input->bodies_num(), tools.size(), matching, pairs, pairing_error);
  if (!paired) {
    for (const int i : IndexRange(input->bodies_num())) {
      output.add_copy(*input->get(i), input->transform(i), input->version(i));
      output.set_status(i, {false, false, i, -1, pairing_error});
      output.set_identity(i, input->identity(i));
      output.set_path(i, input->path(i));
      source_indices.append(i);
    }
    params.error_message_add(NodeWarningType::Error, pairing_error);
  }
  bool all_ok = paired && input->bodies_num() > 0;
  int new_count = 0;
  Vector<sheet_node::CapturedFields> captured;
  Vector<GeometrySet> curves;
  const int step = sheet_node::node_step(params.node());
  const float4x4 world = sheet_node::tree_to_world(params);
  for (const auto &[a, b] : pairs) {
    const Curve &source = *input->get(a);
    const float4x4 transform = input->transform(a);
    const Span<sheet_op::Tool> selected_tools = b < 0 ? tools.as_span() :
                                                        tools.as_span().slice(b, 1);
    sheet_op::Result result;
    Curve *copy = nullptr;
    bool tools_valid = true;
    for (const int i : valid_tools.index_range()) {
      if ((b < 0 || b == i) && !valid_tools[i]) {
        tools_valid = false;
      }
    }
    if (selected_tools.is_empty()) {
      result.ok = true;
    }
    else if (!tools_valid) {
      result.why = "A tool body is scaled unevenly: the sheet operations need one scale";
    }
    else if (!bke::sheet::transform_is_similarity(transform)) {
      result.why = "The sheet body is scaled unevenly: the sheet operations need one scale";
    }
    else {
      sheet_node::CacheKey key = sheet_node::node_key(params);
      sheet_node::EvaluationScope evaluation(key);
      key.add(operation);
      key.add(tolerance);
      key.add_body(source);
      key.add_matrix(transform);
      key.add_matrix(world);
      key.add(selected_tools.size());
      for (const sheet_op::Tool &tool : selected_tools) {
        key.add_body(*tool.cu);
        key.add_matrix(tool.to_world);
      }
      /* Split owns an additional output body. Keep the single-result cache for the other
       * operations, independently for every body/tool pair. */
      const bool use_cache = operation != SHEET_BOOLEAN_SPLIT;
      sheet_node::CacheResult kept;
      if (use_cache && sheet_node::cache_lookup(key, kept)) {
        copy = kept.body;
        result.ok = copy != nullptr;
        result.why = kept.error;
      }
      else {
        lazy_threading::send_hint();
        copy = id_cast<Curve *>(BKE_id_copy_ex(
            nullptr, &source.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
        sheet_op::Body body{copy, world * transform};
        sheet_op::Context context;
        context.in_node = context.replaying = true;
        context.step_id = step;
        if (tolerance > 0.0f) {
          copy->sheet_tol = tolerance;
        }
        result = operation == SHEET_BOOLEAN_SPLIT ?
                     sheet_op::split(body, selected_tools, nullptr, context) :
                     sheet_op::boolean(body, selected_tools, {operation, tolerance}, context);
        if (sheet_solve_cancelled(true)) {
          result.ok = false;
          result.why = "Sheet solve cancelled; original input retained";
        }
        if (use_cache) {
          sheet_node::cache_store(key, result.ok ? copy : nullptr, transform, result.why);
        }
      }
      evaluation.finish();
      if (G.is_break || (key.cancelled && key.cancelled->load(std::memory_order_relaxed))) {
        if (copy) {
          BKE_id_free(nullptr, copy);
        }
        for (Curve *extra : result.extra) {
          BKE_id_free(nullptr, extra);
        }
        GeometrySet retained = original;
        sheet_node::set_body_failure(retained, "Sheet solve cancelled; original input retained");
        params.set_output("Sheet"_ustr, std::move(retained));
        params.set_output("Success"_ustr, false);
        params.set_default_remaining_outputs();
        return;
      }
    }
    const int index = output.bodies_num();
    const bool empty_result = result.ok && copy && BLI_listbase_is_empty(&copy->sheet_faces);
    if (empty_result) {
      BKE_id_free(nullptr, copy);
      copy = nullptr;
      output.empty_paths.append_non_duplicates(input->path(a));
    }
    else if (!result.ok || !copy) {
      if (copy) {
        BKE_id_free(nullptr, copy);
      }
      output.add_copy(source, transform, input->version(a));
      if (!result.ok) {
        all_ok = false;
        params.error_message_add(NodeWarningType::Error,
                                 "Body " + std::to_string(a) + ", tool " + std::to_string(b) +
                                     ": " + result.why);
      }
    }
    else {
      output.add(copy,
                 transform,
                 bke::GeometryOwnershipType::Owned,
                 sheet_node::derived_version(source, *copy, input->version(a)));
      const Vector<int> ids = sheet_node::boolean_new_edges(source, *copy, step);
      const sheet_node::QueryFieldContext query(
          *copy, world * transform, sheet_node::QueryDomain::Edge, output.version(index), index);
      captured.append(sheet_node::capture_ids(query, ids));
      new_count += ids.size();
      if (params.output_is_required("New Edge Curves"_ustr)) {
        std::string error;
        curves.append(sheet_node::extracted_edge_curves(query, transform, ids, error));
        if (!error.empty()) {
          params.error_message_add(NodeWarningType::Warning, error);
        }
      }
    }
    if (!empty_result) {
      output.set_status(index,
                        {result.ok,
                         selected_tools.is_empty() && !seeded_union,
                         seeded_union ? -1 : a,
                         b,
                         result.ok ? "" : result.why});
      source_indices.append(a);
      auto identity = input->identity(a);
      if (!occurrences.add(identity.occurrence)) {
        identity.parent = identity.occurrence;
        identity.occurrence = output.identity(index).occurrence;
      }
      output.set_identity(index, identity);
      output.set_path(index, input->path(a));
    }
    for (Curve *extra : result.extra) {
      if (result.ok && !BLI_listbase_is_empty(&extra->sheet_faces)) {
        inner.add(extra,
                  transform,
                  bke::GeometryOwnershipType::Owned,
                  sheet_node::derived_version(source, *extra, input->version(a)));
        inner.set_status(inner.bodies_num() - 1, {true, false, a, b, ""});
        auto child = input->identity(a);
        child.parent = child.occurrence;
        child.occurrence = inner.identity(inner.bodies_num() - 1).occurrence;
        inner.set_identity(inner.bodies_num() - 1, child);
        inner.set_path(inner.bodies_num() - 1, input->path(a));
        inner_indices.append(a);
      }
      else {
        if (result.ok) {
          inner.empty_paths.append_non_duplicates(input->path(a));
        }
        BKE_id_free(nullptr, extra);
      }
    }
  }
  output.transfer_attributes(*input, source_indices);
  inner.transfer_attributes(*input, inner_indices);
  /* One pair can empty a branch while another pair still contributes to it. */
  for (bke::SheetComponent *component : {&output, &inner}) {
    component->empty_paths.remove_if([&](const Vector<int> &path) {
      for (const int i : IndexRange(component->bodies_num())) {
        if (component->path(i) == path) {
          return true;
        }
      }
      return false;
    });
  }
  params.set_output("New Edges"_ustr, sheet_node::merge_captures(captured).selection);
  params.set_output("New Edge Count"_ustr, new_count);
  if (!curves.is_empty()) {
    params.set_output(
        "New Edge Curves"_ustr,
        geometry::join_geometries(curves, params.get_attribute_filter("New Edge Curves"_ustr)));
  }
  params.set_output("Success"_ustr, all_ok);
  params.set_output("Inside"_ustr, std::move(inside));
  params.set_output("Sheet"_ustr, std::move(geometry));
  params.set_default_remaining_outputs();
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetBoolean"_ustr);
  ntype.ui_name = "Sheet Boolean";
  ntype.ui_description =
      "Join a sheet body with tool bodies, cut them out of it, or keep what they share, on the "
      "exact surfaces";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_boolean_cc
