/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * A sheet body mirrored (#CU_HIST_SHEET_MIRROR; GN5 of memo/geometry_nodes_port_plan.md).
 */

#include "BKE_geometry_set_instances.hh"
#include "GEO_sheet_nodes.hh"
#include "GEO_sheet_op.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_mirror_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body to mirror");
  b.add_input<decl::Vector>("Origin"_ustr)
      .subtype(PROP_TRANSLATION)
      .description("A point on the plane, in the space of the geometry");
  b.add_input<decl::Vector>("Normal"_ustr)
      .subtype(PROP_XYZ)
      .default_value({1.0f, 0.0f, 0.0f})
      .description("Square to the plane");
  b.add_input<decl::Bool>("Join"_ustr)
      .default_value(true)
      .description("Join the body to its image; else the body becomes the image");
  b.add_input<decl::Object>("Source Object"_ustr);
  b.add_input<decl::Geometry>("Source"_ustr).supported_type(GeometryComponent::Type::Sheet);
  sheet_node::declare_matching(b, 2);
  b.add_input<decl::Bool>("Local Plane"_ustr)
      .description("Measure the plane in the source body's coordinates");
  static const EnumPropertyItem spaces[] = {
      {0,
       "LEGACY",
       0,
       N_("Legacy Source Local"),
       N_("Preserve saved external-source behavior and Local Plane")},
      {1,
       "GEOMETRY",
       0,
       N_("Geometry"),
       N_("Use source placement; Origin and Normal are in the node geometry space")},
      {2,
       "WORLD",
       0,
       N_("World"),
       N_("Use source placement; Origin and Normal are in world space")},
      {0, nullptr, 0, nullptr, nullptr}};
  b.add_input<decl::Menu>("Coordinate Space"_ustr).static_items(spaces);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const float3 origin = params.extract_input<float3>("Origin"_ustr);
  const float3 normal = params.extract_input<float3>("Normal"_ustr);
  const bool unite = params.extract_input<bool>("Join"_ustr);
  const bool local_plane = params.extract_input<bool>("Local Plane"_ustr);
  const int space = params.extract_input<MenuValue>("Coordinate Space"_ustr).value;
  const float4x4 tree_to_world = sheet_node::tree_to_world(params);
  Object *source_object = params.extract_input<Object *>("Source Object"_ustr);
  GeometrySet source_geometry = params.extract_input<GeometrySet>("Source"_ustr);
  const int matching = params.extract_input<MenuValue>("Matching"_ustr).value;
  Vector<const Curve *> sources;
  Vector<float4x4> source_world;
  float4x4 source_base = tree_to_world;
  const Curve *source_curve = nullptr;
  if (!source_geometry.get_component<bke::SheetComponent>() && source_object &&
      DEG_object_geometry_is_evaluated(*source_object))
  {
    source_base = source_object->object_to_world();
    source_geometry = bke::object_get_evaluated_geometry_set(*source_object);
    if (source_object->type == OB_SURF && source_object->data) {
      source_curve = id_cast<const Curve *>(source_object->data);
    }
  }
  if (const bke::SheetComponent *source = source_geometry.get_component<bke::SheetComponent>()) {
    for (const int i : IndexRange(source->bodies_num())) {
      sources.append(source->get(i));
      source_world.append(source_base * source->transform(i));
    }
  }
  if (sources.is_empty() && source_curve) {
    sources.append(source_curve);
    source_world.append(source_base);
  }
  if (source_object && sources.is_empty()) {
    sheet_node::set_body_failure(geometry, "The source body is not evaluated");
    params.error_message_add(NodeWarningType::Error, TIP_("The source body is not evaluated"));
    params.set_output("Sheet"_ustr, std::move(geometry));
    return;
  }
  Vector<std::pair<int, int>> pairs;
  if (!sources.is_empty() && !unite && !geometry.get_component<bke::SheetComponent>()) {
    const auto *source = source_geometry.get_component<bke::SheetComponent>();
    auto &bodies = geometry.get_component_for_write<bke::SheetComponent>();
    for (const int i : sources.index_range()) {
      bodies.add_copy(*sources[i], float4x4::identity(), source ? source->version(i) : nullptr);
    }
  }
  if (!sources.is_empty()) {
    const auto *input = geometry.get_component<bke::SheetComponent>();
    std::string error;
    if ((matching == 0 && sources.size() > 1) ||
        !sheet_node::body_pairs(
            input ? input->bodies_num() : 0, sources.size(), matching, pairs, error))
    {
      if (error.empty()) {
        error = "Mirror needs Pairwise, Broadcast or Cross matching";
      }
      sheet_node::set_body_failure(geometry, error);
      params.error_message_add(NodeWarningType::Error, error);
      params.set_output("Sheet"_ustr, std::move(geometry));
      return;
    }
    GeometrySet expanded = geometry;
    auto &bodies = expanded.get_component_for_write<bke::SheetComponent>();
    bodies.clear();
    Vector<int> indices;
    for (const auto &[a, b] : pairs) {
      indices.append(a);
    }
    auto gathered = input->gather_bodies(indices);
    expanded.remove<bke::SheetComponent>();
    expanded.add(*gathered);
    geometry = std::move(expanded);
  }
  if (math::length_squared(normal) < 1.0e-12f) {
    sheet_node::set_body_failure(geometry, "The plane has no normal");
    params.error_message_add(NodeWarningType::Error, TIP_("The plane has no normal"));
    params.set_output("Sheet"_ustr, std::move(geometry));
    return;
  }
  const float4x4 plane_space = space == 2 ? float4x4::identity() : tree_to_world;
  const float3 world_origin = math::transform_point(plane_space, origin);
  const float3 world_normal = math::normalize(
      math::transform_direction(math::transpose(math::invert(plane_space)), normal));
  float4x4 reflection = float4x4::identity();
  for (int col = 0; col < 3; col++) {
    for (int row = 0; row < 3; row++) {
      reflection[col][row] -= 2 * world_normal[col] * world_normal[row];
    }
  }
  reflection.location() = 2 * math::dot(world_origin, world_normal) * world_normal;
  if (space != 0 && !sources.is_empty() && !unite) {
    const auto *input = geometry.get_component<bke::SheetComponent>();
    const auto *source = source_geometry.get_component<bke::SheetComponent>();
    GeometrySet result = geometry;
    auto &output = result.get_component_for_write<bke::SheetComponent>();
    output.clear();
    Vector<int> indices;
    for (const int i : pairs.index_range()) {
      const int tool = std::max(0, pairs[i].second);
      output.add_copy(*sources[tool],
                      math::invert(tree_to_world) * reflection * source_world[tool],
                      source ? source->version(tool) : nullptr);
      if (source) {
        auto id = source->identity(tool);
        id.parent = id.occurrence;
        id.occurrence = output.identity(i).occurrence;
        output.set_identity(i, id);
      }
      output.set_path(i, input->path(i));
      output.set_status(i, {true, false, pairs[i].first, tool, {}});
      indices.append(tool);
    }
    if (source) {
      output.transfer_attributes(*source, indices);
    }
    output.empty_paths = input->empty_paths;
    params.set_output("Sheet"_ustr, std::move(result));
    return;
  }
  const int step_id = sheet_node::node_step(params.node());
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(origin);
  key.add(normal);
  key.add(unite);
  key.add(local_plane);
  key.add(space);
  for (const Curve *source : sources) {
    key.add_body(*source);
  }
  if (space != 0) {
    for (const auto &matrix : source_world) {
      key.add_matrix(matrix);
    }
  }
  key.add(matching);
  sheet_node::run_on_copy(
      params,
      geometry,
      key,
      [&](Curve &body,
          const float4x4 &to_world,
          std::string &r_error,
          const sheet_node::BodySelection &,
          int index) {
        source_curve = sources.is_empty() ? nullptr : sources[std::max(0, pairs[index].second)];
        /* The plane, from the geometry's space into the body's own coordinates. */
        const float4x4 to_body = math::invert(to_world) * plane_space;
        const float3 body_origin = math::transform_point(to_body, origin);
        const float3 body_normal = math::normalize(
            math::transform_direction(math::transpose(math::invert(to_body)), normal));
        if (space != 0 && source_curve) {
          const int tool = std::max(0, pairs[index].second);
          if (!bke::sheet::transform_is_similarity(source_world[tool])) {
            r_error =
                "Mirror union requires a similarity-transformed source; use a separate image for "
                "non-uniform placement";
            return false;
          }
          sheet_op::Body destination;
          destination.cu = &body;
          destination.to_world = to_world;
          const sheet_op::Tool source{source_curve, reflection * source_world[tool]};
          sheet_op::Context context;
          context.in_node = true;
          context.replaying = true;
          context.step_id = step_id;
          const auto result = sheet_op::boolean(
              destination, Span<sheet_op::Tool>(&source, 1), {}, context);
          r_error = result.why;
          return result.ok;
        }
        if (source_curve || (space == 0 && local_plane)) {
          sheet_op::Body destination;
          destination.cu = &body;
          destination.to_world = to_world;
          sheet_op::Tool source;
          source.cu = source_curve ? source_curve : &body;
          sheet_op::MirrorParams settings;
          settings.origin = local_plane ? origin : body_origin;
          settings.normal = local_plane ? normal : body_normal;
          settings.unite = unite;
          sheet_op::Context context;
          context.in_node = true;
          context.replaying = true;
          context.step_id = step_id;
          const sheet_op::Result result = sheet_op::mirror(destination, source, settings, context);
          r_error = result.why;
          return result.ok;
        }
        return sheet_node_mirror(
            body, to_world, body_origin, body_normal, unite, step_id, r_error);
      });
  if (!pairs.is_empty()) {
    auto &bodies = geometry.get_component_for_write<bke::SheetComponent>();
    for (const int i : pairs.index_range()) {
      auto status = bodies.status(i);
      status.input_index = pairs[i].first;
      status.tool_index = pairs[i].second;
      bodies.set_status(i, std::move(status));
    }
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetMirror"_ustr);
  ntype.ui_name = "Sheet Mirror";
  ntype.ui_description = "Mirror a sheet body across a plane, or join it to its mirror image";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_mirror_cc
