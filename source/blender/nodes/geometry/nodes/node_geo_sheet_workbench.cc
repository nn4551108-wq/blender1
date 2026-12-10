/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "node_geometry_sheet.hh"

#include <algorithm>
#include <cmath>

namespace blender::nodes::node_geo_sheet_workbench_cc {

static const EnumPropertyItem frame_domains[] = {
    {0, "EDGE", 0, N_("Edge"), N_("First selected logical edge")},
    {1, "FACE", 0, N_("Face"), N_("First selected trimmed face")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void frame_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Menu>("Domain"_ustr).static_items(frame_domains).default_value(MenuValue(0));
  b.add_input<decl::Int>("Body Index"_ustr).default_value(-1).min(-1);
  b.add_input<decl::Int>("Source Node"_ustr)
      .min(0)
      .description("Node identifier whose current stored selection is read; zero uses this node");
  sheet_node::declare_selection(b);
  b.add_input<decl::Bool>("Use Selection"_ustr)
      .default_value(true)
      .description("Disable for construction parameters placed on the first output face");
  b.add_input<decl::String>("Selection Socket"_ustr).default_value("Selection");
  b.add_input<decl::String>("Geometry Socket"_ustr)
      .description("Consumer geometry input to check for changed wiring; empty skips the check");
  b.add_input<decl::Vector>("World Direction"_ustr)
      .description("Zero uses the selected face normal; otherwise a world direction");
  b.add_input<decl::String>("Direction Socket"_ustr);
  b.add_input<decl::Geometry>("Consumer Result"_ustr)
      .description("Dependency on the selected operation, so storage edits update this frame");
  b.add_output<decl::Vector>("Position"_ustr)
      .description("Anchor on the first selected element, in geometry tree space");
  b.add_output<decl::Vector>("Direction"_ustr)
      .description("Surface normal in geometry tree space; numeric orientation for curved faces");
  b.add_output<decl::Vector>("Tangent"_ustr);
  b.add_output<decl::Float>("Value Scale"_ustr)
      .description("World distance to local gizmo distance, including the host transform");
  b.add_output<decl::Bool>("Valid"_ustr);
  b.add_output<decl::Int>("Selected Count"_ustr);
  b.add_output<decl::Int>("Body Index"_ustr);
  b.add_output<decl::Int>("Element ID"_ustr);
}

static sheet_query::SurfaceSample retained_sample(const Curve &body,
                                                  const int face,
                                                  const float4x4 &world)
{
  auto sample = sheet_query::evaluate_face(body, face, world, double2(.5), true);
  if (sample.valid) {
    return sample;
  }
  /* A face center can lie in a trim hole. Search bounded interior samples and never invent an
   * anchor at the origin when no retained point is found. This is display placement, not a
   * certified global search for every arbitrarily narrow retained face. */
  for (const int v : IndexRange(15)) {
    for (const int u : IndexRange(15)) {
      if (sheet_solve_cancelled()) {
        return {};
      }
      sample = sheet_query::evaluate_face(
          body, face, world, double2((u + 1.0) / 16, (v + 1.0) / 16), true);
      if (sample.valid) {
        return sample;
      }
    }
  }
  return {};
}

static bool same_input(const bNode &source,
                       const bNode &frame,
                       const UString source_name,
                       const UString frame_name)
{
  const bNodeSocket *a = source.input_by_identifier(source_name);
  const bNodeSocket *b = frame.input_by_identifier(frame_name);
  if (!a || !b) {
    return false;
  }
  const auto left = a->logically_linked_sockets();
  const auto right = b->logically_linked_sockets();
  return left.size() == right.size() && std::equal(left.begin(), left.end(), right.begin());
}

static void frame_exec(GeoNodeExecParams params)
{
  const GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  params.extract_input<GeometrySet>("Consumer Result"_ustr);
  const auto domain = params.extract_input<sheet_node::QueryDomain>("Domain"_ustr);
  const int wanted_body = params.extract_input<int>("Body Index"_ustr);
  const int source_id = params.extract_input<int>("Source Node"_ustr);
  const Field<bool> field = params.extract_input<Field<bool>>("Selection"_ustr);
  const bool use_selection = params.extract_input<bool>("Use Selection"_ustr);
  const UString selection_name(params.extract_input<std::string>("Selection Socket"_ustr));
  const UString geometry_name(params.extract_input<std::string>("Geometry Socket"_ustr));
  float3 world_direction = params.extract_input<float3>("World Direction"_ustr);
  const UString direction_name(params.extract_input<std::string>("Direction Socket"_ustr));
  const auto key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  const bNode *source = source_id == 0 ? &params.node() :
                                         params.node().owner_tree().node_by_id(source_id);
  bool valid = source && (!use_selection || (source->typeinfo && source->typeinfo->storagename ==
                                                                     "NodeGeometrySheet"));
  if (valid && source_id && !direction_name.is_empty()) {
    const bNodeSocket *socket = source->input_by_identifier(direction_name);
    if (!socket || socket->type != SOCK_VECTOR) {
      valid = false;
    }
    else if (socket->logically_linked_sockets().is_empty()) {
      world_direction = float3(socket->default_value_typed<bNodeSocketValueVector>()->value);
    }
    else if (!same_input(*source, params.node(), direction_name, "World Direction"_ustr)) {
      valid = false;
      params.error_message_add(NodeWarningType::Info,
                               "Direction wiring changed; refresh the Sheet parameter gizmos");
    }
  }
  if (valid && use_selection && source_id &&
      !same_input(*source, params.node(), selection_name, "Selection"_ustr))
  {
    valid = false;
    params.error_message_add(NodeWarningType::Info,
                             "Selection wiring changed; refresh the Sheet parameter gizmos");
  }
  if (valid && source_id && !geometry_name.is_empty() &&
      !same_input(*source, params.node(), geometry_name, "Sheet"_ustr))
  {
    valid = false;
    params.error_message_add(NodeWarningType::Info,
                             "Geometry wiring changed; refresh the Sheet parameter gizmos");
  }
  const float4x4 world = sheet_node::tree_to_world(params);
  bool invertible;
  const float4x4 to_tree = math::invert(world, invertible);
  valid &= invertible;
  float3 position(0), direction(0), tangent(0);
  int count = 0, anchor_body = -1, anchor_element = 0;
  if (valid && sheet) {
    const auto *storage = sheet_node::node_storage(*source);
    const bool linked = use_selection && sheet_node::selection_is_linked(*source, selection_name);
    for (const int body : IndexRange(sheet->bodies_num())) {
      if ((wanted_body >= 0 && wanted_body != body) ||
          (use_selection && !linked && storage->selection_body &&
           storage->selection_body != body + 1))
      {
        continue;
      }
      const Curve &curve = *sheet->get(body);
      const float4x4 to_world = world * sheet->transform(body);
      const sheet_node::QueryFieldContext context(
          curve, to_world, domain, sheet->version(body), body, sheet);
      Vector<int> ids;
      if (!use_selection) {
        for (const int i : IndexRange(context.size())) {
          ids.append(context.id(i));
        }
      }
      else if (linked) {
        fn::FieldEvaluator evaluator(context, context.size());
        evaluator.set_selection(field);
        evaluator.evaluate();
        evaluator.get_evaluated_selection_as_mask().foreach_index(
            [&](const int64_t i) { ids.append(context.id(i)); });
      }
      else {
        auto refs = sheet_node::node_refs(*source);
        auto stored_ids = sheet_node::node_ids(*source);
        if (selection_name == "Neutral Selection"_ustr) {
          refs.resize(std::min<int64_t>(1, refs.size()));
          stored_ids.resize(std::min<int64_t>(1, stored_ids.size()));
        }
        int lost = 0;
        ids = refs.is_empty() ? std::move(stored_ids) :
                                sheet_query::resolve_refs(curve, refs, lost);
        if (lost) {
          valid = false;
          break;
        }
      }
      for (const int id : ids) {
        bool found = false;
        for (const int i : IndexRange(context.size())) {
          found |= context.id(i) == id || (domain == sheet_node::QueryDomain::Edge &&
                                           context.topology.edges[i].partner_id == id);
        }
        if (!found) {
          valid = false;
          break;
        }
        count++;
        if (anchor_body >= 0) {
          continue;
        }
        double3 anchor(0), normal(0), along(0);
        if (domain == sheet_node::QueryDomain::Face) {
          const auto sample = retained_sample(curve, id, to_world);
          if (!sample.valid) {
            valid = false;
            break;
          }
          anchor = sample.position;
          normal = sample.normal;
          along = math::normalize(sample.du);
        }
        else {
          const auto edge = sheet_query::evaluate_edge(curve, id, to_world, .5, true);
          if (!edge.valid || !edge.tangent_valid) {
            valid = false;
            break;
          }
          anchor = edge.position;
          along = edge.tangent;
          for (const auto &item : context.topology.edges) {
            if (item.id != id && item.partner_id != id) {
              continue;
            }
            const auto nearest = sheet_query::closest_point(
                curve, to_world, anchor, std::max(1e-6, double(curve.sheet_tol)), item.face_a);
            if (nearest.valid && nearest.surface.valid) {
              normal = nearest.surface.normal;
            }
            break;
          }
        }
        if (!math::is_zero(world_direction)) {
          normal = math::normalize(double3(world_direction));
        }
        if (math::length_squared(normal) < 1e-16 || !std::isfinite(normal.x + normal.y + normal.z))
        {
          valid = false;
          break;
        }
        position = math::transform_point(to_tree, float3(anchor));
        direction = math::transform_direction(to_tree, float3(normal));
        tangent = math::transform_direction(to_tree, float3(along));
        if (!std::isfinite(position.x + position.y + position.z + direction.x + direction.y +
                           direction.z) ||
            math::length_squared(direction) < 1e-16f)
        {
          valid = false;
          break;
        }
        anchor_body = body;
        anchor_element = id;
      }
      if (!valid || sheet_solve_cancelled()) {
        valid = false;
        break;
      }
    }
  }
  valid &= anchor_body >= 0 && !sheet_solve_cancelled(true);
  params.set_output("Position"_ustr, valid ? position : float3(0));
  params.set_output("Direction"_ustr, valid ? direction : float3(0));
  params.set_output("Tangent"_ustr, valid ? tangent : float3(0));
  params.set_output("Value Scale"_ustr, valid ? math::length(direction) : 1.0f);
  params.set_output("Valid"_ustr, valid);
  params.set_output("Selected Count"_ustr, count);
  params.set_output("Body Index"_ustr, valid ? anchor_body : -1);
  params.set_output("Element ID"_ustr, valid ? anchor_element : 0);
}

static void register_frame()
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, "GeometryNodeSheetGizmoFrame"_ustr);
  ntype.ui_name = "Sheet Gizmo Frame";
  ntype.ui_description = "Locate a parameter gizmo on the current selected Sheet element";
  ntype.nclass = NODE_CLASS_CONVERTER;
  ntype.declare = frame_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = frame_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(register_frame)

}  // namespace blender::nodes::node_geo_sheet_workbench_cc
