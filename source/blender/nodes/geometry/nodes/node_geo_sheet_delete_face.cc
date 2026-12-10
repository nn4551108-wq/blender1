/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * Faces of a sheet body taken out and the opening healed from the faces around it
 * (#CU_HIST_SHEET_DELETE_FACE without a feature; GN5 of memo/geometry_nodes_port_plan.md).
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"

namespace blender::nodes::node_geo_sheet_delete_face_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body to take faces out of");
  sheet_node::declare_selection(b);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  auto selections = sheet_node::local_selections(
      params, geometry, sheet_node::QueryDomain::Face, false);
  SheetNodeLocal local;
  local.kind = SheetNodeLocal::Kind::DeleteFace;
  const int step_id = sheet_node::node_step(params.node());
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(int(local.kind));
  key.add(local.distance);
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

  geo_node_type_base(&ntype, "GeometryNodeSheetDeleteFace"_ustr);
  ntype.ui_name = "Sheet Delete Face";
  ntype.ui_description =
      "Take faces out of a sheet body and close the opening from the faces around it";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_delete_face_cc
