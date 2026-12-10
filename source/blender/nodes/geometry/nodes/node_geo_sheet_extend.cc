/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * An open sheet lengthened at open edges (#CU_HIST_SHEET_EXTEND; GN5 of
 * memo/geometry_nodes_port_plan.md). The edges are in the node's storage.
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"

namespace blender::nodes::node_geo_sheet_extend_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Open sheet to lengthen");
  b.add_input<decl::Float>("Distance"_ustr)
      .subtype(PROP_DISTANCE)
      .default_value(0.1f)
      .description("How far past the edge the face goes");
  b.add_input<decl::Int>("Side"_ustr)
      .min(0)
      .max(4)
      .description("Fallback side when an edge has no source tag; zero uses its stored side");
  sheet_node::declare_selection(b);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const float distance = params.extract_input<float>("Distance"_ustr);
  auto selections = sheet_node::local_selections(
      params, geometry, sheet_node::QueryDomain::Edge, true);
  SheetNodeLocal local;
  local.kind = SheetNodeLocal::Kind::Extend;
  local.distance = distance;
  local.extend_side = params.extract_input<int>("Side"_ustr);
  const int step_id = sheet_node::node_step(params.node());
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(int(local.kind));
  key.add(local.distance);
  key.add(local.extend_side);
  key.add(local.angle);
  key.add(local.shell_mode);
  key.add(local.with_tangent);
  key.add(local.radius_grows);
  sheet_node::run_on_copy(
      params, geometry, key, [&](Curve &body, const float4x4 &to_world, std::string &r_error,
          const sheet_node::BodySelection &selected, int /*body_index*/) {
        const auto &refs = selected.refs;
        const auto &ids = selected.ids;
        return sheet_node_local(body, to_world, refs, ids, local, step_id, r_error);
      }, true, selections);
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetExtend"_ustr);
  ntype.ui_name = "Sheet Extend";
  ntype.ui_description = "Lengthen the faces of an open sheet past their open edges";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_extend_cc
