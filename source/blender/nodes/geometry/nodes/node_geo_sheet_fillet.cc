/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * A sheet fillet or chamfer (#CU_HIST_SHEET_FILLET; M2 of GN1 in
 * memo/geometry_nodes_port_plan.md). The edges are in the node's ID properties, see
 * `node_geometry_sheet.hh`.
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"

#include <cmath>

namespace blender::nodes::node_geo_sheet_fillet_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body to round");
  b.add_input<decl::Float>("Radius"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0f)
      .default_value(0.1f)
      .evaluated_geometry_field()
      .description("Radius of a fillet, or the cut of a chamfer into the first face");
  b.add_input<decl::Bool>("Chamfer"_ustr).description("A flat section instead of a round one");
  b.add_input<decl::Float>("Second Distance"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0f)
      .default_value(0.0f)
      .description("A chamfer's cut into the other face. Zero cuts both at the radius");
  b.add_input<decl::Bool>("Tangent Chain"_ustr)
      .default_value(true)
      .description("Round the edges that carry on from these tangentially too");
  b.add_input<decl::Float>("Setback"_ustr)
      .subtype(PROP_DISTANCE)
      .min(0.0f)
      .default_value(0.0f)
      .description(
          "How far chains stop short of a vertex where three or more meet. Zero goes "
          "as far as the corner needs");
  b.add_input<decl::Bool>("Numeric"_ustr)
      .description("Solve the fillet surface numerically instead of in closed form");
  b.add_input<decl::Float>("End Radius"_ustr)
      .min(0.0f)
      .subtype(PROP_DISTANCE)
      .evaluated_geometry_field()
      .description("Linear law endpoint on independent straight convex edges; zero is constant");
  b.add_input<decl::Vector>("Radius Direction"_ustr).evaluated_geometry_field();
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field()
      .description(
          "Connected: evaluate on logical edges of this input. Unconnected: use the "
          "picked tags or element IDs stored in the node");
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  bke::sheet::FilletParams fillet;
  const auto radius = params.extract_input<Field<float>>("Radius"_ustr);
  const auto radius_end = params.extract_input<Field<float>>("End Radius"_ustr);
  const auto law_dir = params.extract_input<Field<float3>>("Radius Direction"_ustr);
  fillet.chamfer = params.extract_input<bool>("Chamfer"_ustr);
  fillet.distance_b = params.extract_input<float>("Second Distance"_ustr);
  fillet.tangent_chain = params.extract_input<bool>("Tangent Chain"_ustr);
  fillet.setback = params.extract_input<float>("Setback"_ustr);
  fillet.numeric = params.extract_input<bool>("Numeric"_ustr);
  auto selections = sheet_node::local_selections(
      params, geometry, sheet_node::QueryDomain::Edge, false);
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  Vector<bke::sheet::FilletParams> body_params(selections.size(), fillet);
  for (const int body : selections.index_range()) {
    auto &selection = selections[body];
    if (selection.skip || !selection.error.empty()) {
      continue;
    }
    const sheet_node::QueryFieldContext context(*sheet->get(body),
                                                sheet_node::tree_to_world(params) *
                                                    sheet->transform(body),
                                                sheet_node::QueryDomain::Edge,
                                                sheet->version(body),
                                                body,
                                                sheet);
    fn::FieldEvaluator evaluator(context, context.size());
    evaluator.add(radius);
    evaluator.add(radius_end);
    evaluator.add(law_dir);
    evaluator.evaluate();
    int lost = 0;
    const auto ids = selection.refs.is_empty() ?
                         selection.ids :
                         sheet_query::resolve_refs(*sheet->get(body), selection.refs, lost);
    if (lost) {
      selection.error = "A selected edge reference is lost";
      continue;
    }
    selection.ids.clear();
    selection.refs.clear();
    bool has_law = false;
    for (const int id : ids) {
      int index = -1;
      for (const int i : context.topology.edges.index_range()) {
        const auto &edge = context.topology.edges[i];
        if (edge.id == id || edge.partner_id == id) {
          index = i;
          break;
        }
      }
      if (index < 0) {
        selection.error = "A selected edge is not on the input body";
        break;
      }
      const float value = evaluator.get_evaluated<float>(0)[index];
      const float end = evaluator.get_evaluated<float>(1)[index];
      const float3 direction = evaluator.get_evaluated<float3>(2)[index];
      if (!std::isfinite(value) || value < 0 || !std::isfinite(end) || end < 0 ||
          !std::isfinite(direction.x) || !std::isfinite(direction.y) ||
          !std::isfinite(direction.z))
      {
        selection.error =
            "Each selected radius must be finite and nonnegative; law directions must be finite";
        break;
      }
      if (value == 0) {
        continue;
      }
      if (end > 0) {
        if (fillet.chamfer) {
          selection.error = "A variable radius law cannot be a chamfer";
          break;
        }
        has_law = true;
      }
      selection.ids.append(id);
      body_params[body].edge_radii.append({id, value});
      body_params[body].edge_laws.append({id, value, end, direction});
    }
    if (!has_law) {
      body_params[body].edge_laws.clear();
    }
    if (!body_params[body].edge_radii.is_empty()) {
      body_params[body].radius = body_params[body].edge_radii[0].second;
    }
    else if (selection.error.empty()) {
      selection.skip = true;
    }
  }
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(fillet.radius);
  key.add(fillet.radius_end);
  key.add(fillet.law_dir);
  key.add(fillet.distance_b);
  key.add(fillet.chamfer);
  key.add(fillet.tangent_chain);
  key.add(fillet.setback);
  key.add(fillet.numeric);
  for (const auto &p : body_params) {
    key.add(p.radius_end);
    key.add(p.law_dir);
    for (const auto &[id, value] : p.edge_radii) {
      key.add(id);
      key.add(value);
    }
    key.add(int(p.edge_radii.size()));
    for (const auto &law : p.edge_laws) {
      key.add(law.edge_id);
      key.add(law.radius);
      key.add(law.radius_end);
      key.add(law.direction);
    }
    key.add(int(p.edge_laws.size()));
  }
  sheet_node::run_on_copy(
      params,
      geometry,
      key,
      [&](Curve &body,
          const float4x4 &to_world,
          std::string &r_error,
          const sheet_node::BodySelection &selected,
          int body_index) {
        const auto &refs = selected.refs;
        const auto &ids = selected.ids;
        return sheet_node_fillet(body, to_world, refs, ids, body_params[body_index], r_error);
      },
      true,
      selections);
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetFillet"_ustr);
  ntype.ui_name = "Sheet Fillet";
  ntype.ui_description = "Round or chamfer edges of a sheet body";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_fillet_cc
