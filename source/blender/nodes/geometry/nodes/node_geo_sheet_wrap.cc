/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * A sheet body wrapped round a cylinder (#CU_HIST_SHEET_WRAP; GN5 of
 * memo/geometry_nodes_port_plan.md).
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_wrap_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body to bend, flat along the X axis");
  b.add_input<decl::Float>("Radius"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0001f)
      .default_value(1.0f)
      .description("Of the cylinder the body bends round");
  b.add_input<decl::Float>("Overlap"_ustr)
      .subtype(PROP_DISTANCE)
      .default_value(0.0f)
      .description("How far the ends may pass each other when they meet round the cylinder");
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const float radius = params.extract_input<float>("Radius"_ustr);
  const float overlap = params.extract_input<float>("Overlap"_ustr);
  const int step_id = sheet_node::node_step(params.node());
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(radius);
  key.add(overlap);
  sheet_node::run_on_copy(
      params, geometry, key, [&](Curve &body, const float4x4 &to_world, std::string &r_error) {
        return sheet_node_wrap(body, to_world, radius, overlap, step_id, r_error);
      });
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetWrap"_ustr);
  ntype.ui_name = "Sheet Wrap";
  ntype.ui_description = "Bend a flat sheet body round a cylinder about the Z axis";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_wrap_cc
