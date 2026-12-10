/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * Faces of a sheet body drafted about a neutral face (#CU_HIST_SHEET_DRAFT; GN5 of
 * memo/geometry_nodes_port_plan.md). The faces are in the node's storage, the neutral
 * face first.
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"
#include <cmath>

namespace blender::nodes::node_geo_sheet_draft_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body whose faces tilt");
  b.add_input<decl::Float>("Angle"_ustr)
      .subtype(PROP_ANGLE)
      .default_value(0.0523599f)
      .evaluated_geometry_field()
      .description("How far the faces tilt from the pull direction, the neutral face's normal");
  sheet_node::declare_selection(b);
  sheet_node::declare_selection(b, "Neutral Selection"_ustr);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const auto angle = params.extract_input<Field<float>>("Angle"_ustr);
  const bool fields = sheet_node::selection_is_linked(params.node()) ||
                      sheet_node::selection_is_linked(params.node(), "Neutral Selection"_ustr);
  auto selections = sheet_node::local_selections(params, geometry, sheet_node::QueryDomain::Face);
  const auto neutral = sheet_node::local_selections(
      params, geometry, sheet_node::QueryDomain::Face, true, "Neutral Selection"_ustr);
  for (const int i : selections.index_range()) {
    auto &selected = selections[i];
    if (fields) {
      if (!sheet_node::selection_is_linked(params.node()) ||
          !sheet_node::selection_is_linked(params.node(), "Neutral Selection"_ustr) ||
          neutral[i].ids.size() != 1)
      {
        selected.error = "Connect both selections with exactly one neutral face per body";
        selected.skip = false;
        continue;
      }
      Vector<int> ordered{neutral[i].ids[0]};
      for (const int id : selected.ids) {
        if (id != neutral[i].ids[0]) {
          ordered.append(id);
        }
      }
      selected.ids = std::move(ordered);
      selected.refs.clear();
    }
    selected.skip = selected.refs.size() < 2 && selected.ids.size() < 2;
  }
  SheetNodeLocal local;
  local.kind = SheetNodeLocal::Kind::Draft;
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  Vector<SheetNodeLocal> body_params(selections.size(), local);
  for (const int body : selections.index_range()) {
    auto &selection = selections[body];
    if (selection.skip || !selection.error.empty()) {
      continue;
    }
    int lost = 0;
    const auto ids = selection.refs.is_empty() ?
                         selection.ids :
                         sheet_query::resolve_refs(*sheet->get(body), selection.refs, lost);
    if (lost || ids.size() < 2) {
      selection.error = "A Draft face reference is lost";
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
    evaluator.add(angle);
    evaluator.evaluate();
    bool uniform = true;
    float first = 0;
    for (const int id : ids.as_span().drop_front(1)) {
      int index = -1;
      for (const int i : context.topology.faces.index_range()) {
        if (context.topology.faces[i].id == id) {
          index = i;
          break;
        }
      }
      if (index < 0) {
        selection.error = "Draft face does not belong to the input body";
        break;
      }
      const float value = evaluator.get_evaluated<float>(0)[index];
      if (!std::isfinite(value) || std::abs(value) >= float(M_PI_2)) {
        selection.error = "Draft angles must be finite and smaller than 90 degrees";
        break;
      }
      if (body_params[body].face_angles.is_empty()) {
        first = value;
      }
      uniform &= std::abs(value - first) <= 1e-7f;
      body_params[body].face_angles.append({id, value});
    }
    body_params[body].angle = first;
    if (uniform) {
      body_params[body].face_angles.clear();
    }
  }
  const int step_id = sheet_node::node_step(params.node());
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(fields);
  key.add(int(local.kind));
  key.add(local.distance);
  key.add(local.angle);
  key.add(local.shell_mode);
  key.add(local.with_tangent);
  key.add(local.radius_grows);
  for (const auto &p : body_params) {
    key.add(p.angle);
    key.add(int(p.face_angles.size()));
    for (const auto &[id, value] : p.face_angles) {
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
        return sheet_node_local(body,
                                to_world,
                                selected.refs,
                                selected.ids,
                                body_params[body_index],
                                step_id,
                                r_error);
      },
      true,
      selections);
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetDraft"_ustr);
  ntype.ui_name = "Sheet Draft";
  ntype.ui_description =
      "Tilt faces of a sheet body about where they meet a neutral face, for a mold";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_draft_cc
