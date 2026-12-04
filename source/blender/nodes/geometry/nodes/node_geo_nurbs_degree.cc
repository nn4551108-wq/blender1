/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_geometry_fields.hh"

#include "node_geometry_util.hh"

namespace blender::nodes::node_geo_nurbs_degree__cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_output<decl::Int>("Degree"_ustr).structure_type(StructureType::Field);
}

static void node_geo_exec(GeoNodeExecParams params)
{
  Field<int> nurbs_degree = AttributeFieldInput::get_field<int, "nurbs_degree">();
  params.set_output("Degree"_ustr, std::move(nurbs_degree));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeNURBSDegree"_ustr);
  ntype.ui_name = "NURBS Degree";
  ntype.ui_description = "Retrieve how many curve control points influence each evaluated point";
  ntype.nclass = NODE_CLASS_INPUT;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_nurbs_degree__cc
