/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * A ring band (#CU_HIST_SHEET_RING; GN5 of memo/geometry_nodes_port_plan.md).
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_ring_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Float>("Inner Radius"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0001f)
      .default_value(8.5f)
      .description("Of the finger hole");
  b.add_input<decl::Float>("Thickness"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0001f)
      .default_value(1.5f)
      .description("Of the band, from the hole out");
  b.add_input<decl::Float>("Width"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0001f)
      .default_value(3.0f)
      .description("Of the band, along the finger");
  b.add_input<decl::Float>("Shank"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0f)
      .default_value(0.0f)
      .description("How much thinner the band is at the bottom than at the top");
  b.add_input<decl::Float>("Cavity"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0f)
      .default_value(0.0f)
      .description("The wall of a hollow band; zero makes it solid");
  b.add_output<decl::Geometry>("Sheet"_ustr);
}

static void node_geo_exec(GeoNodeExecParams params)
{
  const float inner = params.extract_input<float>("Inner Radius"_ustr);
  const float thickness = params.extract_input<float>("Thickness"_ustr);
  const float width = params.extract_input<float>("Width"_ustr);
  const float shank = params.extract_input<float>("Shank"_ustr);
  const float cavity = params.extract_input<float>("Cavity"_ustr);
  const float4x4 world = sheet_node::tree_to_world(params);
  sheet_node::CacheKey key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  key.add(inner);
  key.add(thickness);
  key.add(width);
  key.add(shank);
  key.add(cavity);
  key.add_matrix(world);
  sheet_node::CacheResult kept;
  Curve *made = nullptr;
  std::string error;
  if (sheet_node::cache_lookup(key, kept)) {
    made = kept.body;
    error = kept.error;
  }
  else {
    lazy_threading::send_hint();
    if (!sheet_node_ring(world, inner, thickness, width, shank, cavity, 0, &made, error)) {
      made = nullptr;
    }
    sheet_node::cache_store(key, made, float4x4::identity(), error);
  }
  if (sheet_solve_cancelled(true)) {
    if (made) {
      BKE_id_free(nullptr, made);
    }
    made = nullptr;
    error = "Ring construction cancelled";
  }
  if (made == nullptr) {
    params.error_message_add(NodeWarningType::Error, error.empty() ? TIP_("No ring") : error);
    params.set_default_remaining_outputs();
    return;
  }
  GeometrySet geometry;
  geometry.get_component_for_write<bke::SheetComponent>().replace(made, float4x4::identity());
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetRing"_ustr);
  ntype.ui_name = "Sheet Ring";
  ntype.ui_description = "A finger ring band around the Z axis, as an exact sheet body";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_ring_cc
