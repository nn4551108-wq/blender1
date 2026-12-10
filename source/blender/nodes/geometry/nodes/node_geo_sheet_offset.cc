/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * Faces of a sheet body moved along their normals (#CU_HIST_SHEET_OFFSET_FACE; GN5 of
 * memo/geometry_nodes_port_plan.md). The faces are in the node's storage.
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"

#include <cmath>

namespace blender::nodes::node_geo_sheet_offset_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body whose faces move");
  b.add_input<decl::Float>("Distance"_ustr)
      .subtype(PROP_DISTANCE)
      .default_value(0.1f)
      .evaluated_geometry_field()
      .description("How far the faces move out of the body; negative moves them in");
  b.add_input<decl::Bool>("Tangent"_ustr)
      .default_value(false)
      .description("The faces tangent to them move too");
  b.add_input<decl::Bool>("Grow Radius"_ustr)
      .default_value(true)
      .description(
          "A positive distance grows the radius of a round face, rather than moving it "
          "out of the body");
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field()
      .description(
          "Connected: evaluate on faces of this input. Unconnected: use the picked "
          "tags or element IDs stored in the node");
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const auto distance = params.extract_input<Field<float>>("Distance"_ustr);
  const bool tangent = params.extract_input<bool>("Tangent"_ustr);
  const bool grow = params.extract_input<bool>("Grow Radius"_ustr);
  auto selections = sheet_node::local_selections(
      params, geometry, sheet_node::QueryDomain::Face, false);
  SheetNodeLocal local;
  local.kind = SheetNodeLocal::Kind::Offset;
  local.with_tangent = tangent;
  local.radius_grows = grow;
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  Vector<SheetNodeLocal> body_params(selections.size(), local);
  for (const int body : selections.index_range()) {
    auto &selection = selections[body];
    if (selection.skip || !selection.error.empty()) {
      continue;
    }
    const sheet_node::QueryFieldContext context(*sheet->get(body),
                                                sheet_node::tree_to_world(params) *
                                                    sheet->transform(body),
                                                sheet_node::QueryDomain::Face,
                                                sheet->version(body),
                                                body,
                                                sheet);
    fn::FieldEvaluator evaluator(context, context.size());
    evaluator.add(distance);
    evaluator.evaluate();
    int lost = 0;
    const auto ids = selection.refs.is_empty() ?
                         selection.ids :
                         sheet_query::resolve_refs(*sheet->get(body), selection.refs, lost);
    if (lost) {
      selection.error = "A selected face reference is lost";
      continue;
    }
    selection.refs.clear();
    selection.ids.clear();
    bool any_nonzero = false;
    for (const int id : ids) {
      int index = -1;
      for (const int i : context.topology.faces.index_range()) {
        if (context.topology.faces[i].id == id) {
          index = i;
          break;
        }
      }
      if (index < 0) {
        selection.error = "An offset face is not on the input body";
        break;
      }
      const float value = evaluator.get_evaluated<float>(0)[index];
      if (!std::isfinite(value)) {
        selection.error = "Offset distances must be finite";
        break;
      }
      selection.ids.append(id);
      body_params[body].face_distances.append({id, value});
      any_nonzero |= value != 0;
    }
    if (!body_params[body].face_distances.is_empty()) {
      body_params[body].distance = body_params[body].face_distances[0].second;
    }
    if (!any_nonzero && selection.error.empty()) {
      selection.skip = true;
    }
  }
  const int step_id = sheet_node::node_step(params.node());
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(int(local.kind));
  key.add(local.distance);
  key.add(local.angle);
  key.add(local.shell_mode);
  key.add(local.with_tangent);
  key.add(local.radius_grows);
  for (const auto &p : body_params) {
    key.add(int(p.face_distances.size()));
    for (const auto &[id, value] : p.face_distances) {
      key.add(id);
      key.add(value);
    }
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
        return sheet_node_local(
            body, to_world, refs, ids, body_params[body_index], step_id, r_error);
      },
      true,
      selections);
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetOffset"_ustr);
  ntype.ui_name = "Sheet Offset";
  ntype.ui_description =
      "Move faces of a sheet body along their normals, the faces around them following";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_offset_cc
