/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * A face of a sheet body pushed or pulled along its normal (#CU_HIST_SHEET_PULL; M2 of GN1 in
 * memo/geometry_nodes_port_plan.md). The face is in the node's ID properties, see
 * `node_geometry_sheet.hh`.
 */

#include "GEO_sheet_nodes.hh"
#include "GEO_sheet_op.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"

namespace blender::nodes::node_geo_sheet_pull_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body whose face moves");
  b.add_input<decl::Float>("Distance"_ustr)
      .subtype(PROP_DISTANCE)
      .default_value(0.1f)
      .description("How far the face moves out of the body; negative pushes it in");
  b.add_input<decl::Vector>("Move Direction"_ustr)
      .description("Zero uses the face normal; otherwise move along this direction");
  sheet_node::declare_selection(b);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const float distance = params.extract_input<float>("Distance"_ustr);
  const float3 direction = params.extract_input<float3>("Move Direction"_ustr);
  auto selections = sheet_node::local_selections(
      params, geometry, sheet_node::QueryDomain::Face, true);
  if (distance == 0.0f) {
    sheet_node::set_body_status(geometry, true, true);
    params.set_output("Sheet"_ustr, std::move(geometry));
    return;
  }
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(distance);
  key.add_bytes(&direction, sizeof(direction));
  sheet_node::run_on_copy(
      params, geometry, key, [&](Curve &body, const float4x4 &to_world, std::string &r_error,
          const sheet_node::BodySelection &selected, int /*body_index*/) {
        const auto &refs = selected.refs;
        const auto &ids = selected.ids;
        sheet_op::Body target;
        target.cu = &body;
        target.to_world = to_world;
        sheet_op::Context context;
        context.in_node = true;
        context.step_id = sheet_node::node_step(params.node());
        sheet_op::PullParams pull;
        pull.distance = distance;
        pull.move_dir = direction;
        const sheet_op::Result result = sheet_op::pull(
            target,
            refs.as_span().take_front(std::min<int64_t>(refs.size(), 1)),
            ids.is_empty() ? 0 : ids[0],
            pull,
            context);
        r_error = result.why;
        return result.ok;
      }, true, selections);
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetPull"_ustr);
  ntype.ui_name = "Sheet Pull";
  ntype.ui_description = "Move a face of a sheet body along its normal, its neighbors following";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_pull_cc
