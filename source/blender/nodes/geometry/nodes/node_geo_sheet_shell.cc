/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * A sheet body thickened, shelled or hollowed (#CU_HIST_SHEET_THICKEN; GN5 of
 * memo/geometry_nodes_port_plan.md). The face a shell opens at is in the node's storage.
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"
#include <cmath>

namespace blender::nodes::node_geo_sheet_shell_cc {

enum SheetShellMode : int {
  SHEET_SHELL_THICKEN = 0,
  SHEET_SHELL_OPEN = 1,
  SHEET_SHELL_HOLLOW = 2,
  SHEET_SHELL_CLOSED = 3,
};

static const EnumPropertyItem mode_items[] = {
    {SHEET_SHELL_THICKEN, "THICKEN", 0, N_("Thicken"), N_("Give an open sheet a wall")},
    {SHEET_SHELL_OPEN, "OPEN", 0, N_("Shell"), N_("Hollow a solid, open at the face")},
    {SHEET_SHELL_HOLLOW, "HOLLOW", 0, N_("Hollow"), N_("Thicken inward, keeping the outside")},
    {SHEET_SHELL_CLOSED, "CLOSED", 0, N_("Shell Closed"), N_("Hollow a solid, closed all round")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body to thicken or hollow");
  b.add_input<decl::Menu>("Mode"_ustr)
      .static_items(mode_items)
      .default_value(SHEET_SHELL_OPEN)
      .optional_label();
  b.add_input<decl::Float>("Thickness"_ustr)
      .subtype(PROP_DISTANCE)
      .default_value(0.1f)
      .evaluated_geometry_field()
      .description(
          "Per-face wall thickness; independent walls support planar bodies and complete capped "
          "cylinders or frusta");
  sheet_node::declare_selection(b);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const SheetShellMode mode = params.extract_input<SheetShellMode>("Mode"_ustr);
  const auto thickness = params.extract_input<Field<float>>("Thickness"_ustr);
  auto selections = sheet_node::local_selections(params, geometry, sheet_node::QueryDomain::Face);
  if (mode != SHEET_SHELL_OPEN) {
    if (sheet_node::selection_is_linked(params.node())) {
      sheet_node::set_body_failure(
          geometry,
          "Selection chooses the opening in Shell mode; other modes act on the whole body");
      params.error_message_add(NodeWarningType::Error,
          TIP_("Selection chooses the opening in Shell mode; other modes act on the whole body"));
      params.set_output("Sheet"_ustr, std::move(geometry));
      return;
    }
    const NodeGeometrySheet *storage = sheet_node::node_storage(params.node());
    for (const int i : selections.index_range()) {
      selections[i].skip = storage && storage->selection_body && storage->selection_body != i + 1;
    }
  }
  SheetNodeLocal local;
  local.kind = SheetNodeLocal::Kind::Shell;
  local.shell_mode = int(mode);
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
    evaluator.add(thickness);
    evaluator.evaluate();
    bool uniform = true;
    float first = 0;
    for (const int i : context.topology.faces.index_range()) {
      const float value = evaluator.get_evaluated<float>(0)[i];
      if (!std::isfinite(value)) {
        selection.error = "Shell thicknesses must be finite";
        break;
      }
      if (i == 0) {
        first = value;
      }
      uniform &= std::abs(value - first) <= 1e-7f * std::max(1.0f, std::abs(first));
      body_params[body].face_thicknesses.append({context.topology.faces[i].id, value});
    }
    body_params[body].distance = first;
    if (uniform) {
      body_params[body].face_thicknesses.clear();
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
    key.add(p.distance);
    key.add(int(p.face_thicknesses.size()));
    for (const auto &[id, value] : p.face_thicknesses) {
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

  geo_node_type_base(&ntype, "GeometryNodeSheetShell"_ustr);
  ntype.ui_name = "Sheet Shell";
  ntype.ui_description =
      "Thicken a sheet into a solid, hollow a solid, or shell it open at a face";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_shell_cc
