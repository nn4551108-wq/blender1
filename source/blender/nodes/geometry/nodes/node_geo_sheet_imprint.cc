/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * Sketch regions pressed into a face of a sheet body (#CU_HIST_SHEET_IMPRINT; GN5 of
 * memo/geometry_nodes_port_plan.md). The face and the regions are in the node's storage;
 * without regions, the ones picked in the sketch. The sketch is a sketch object, or a solved
 * sketch from the Sketch node (GN9).
 */

#include "DEG_depsgraph_query.hh"

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_imprint_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body whose face takes the imprint");
  b.add_input<decl::Object>("Sketch"_ustr).description("Sketch object whose regions to press");
  b.add_input<decl::Geometry>("Sketch Geometry"_ustr)
      .supported_type(GeometryComponent::Type::Sketch)
      .description(
          "A solved sketch, from the Sketch node, whose regions to press. When it has one, the "
          "sketch object is not used");
  sheet_node::declare_selection(b);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  Object *sketch_ob = params.extract_input<Object *>("Sketch"_ustr);
  const GeometrySet sketch_geometry = params.extract_input<GeometrySet>("Sketch Geometry"_ustr);
  sheet_node::SketchSource source;
  if (!sheet_node::sketch_source(params, sketch_ob, sketch_geometry, source)) {
    sheet_node::set_body_failure(geometry, "Imprint needs an evaluated sketch input");
    params.error_message_add(NodeWarningType::Error,
                             TIP_("Imprint needs an evaluated sketch input"));
    params.set_output("Sheet"_ustr, std::move(geometry));
    return;
  }
  const Curve *sketch = source.curve;
  const auto selections = sheet_node::local_selections(
      params, geometry, sheet_node::QueryDomain::Face, true);
  const Vector<CurveHistRegion> regions = sheet_node::node_regions(params.node());
  const float4x4 sketch_to_world = source.to_world;
  const int step_id = sheet_node::node_step(params.node());
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add_sketch(*sketch);
  key.add_matrix(sketch_to_world);
  key.add(uintptr_t(source.object));
  sheet_node::run_on_copy(
      params, geometry, key, [&](Curve &body, const float4x4 &to_world, std::string &r_error,
                                 const sheet_node::BodySelection &selection, int) {
        return sheet_node_imprint(
            body, to_world, *sketch, sketch_to_world, selection.refs, selection.ids, regions, step_id, r_error);
      }, true, selections);
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetImprint"_ustr);
  ntype.ui_name = "Sheet Imprint";
  ntype.ui_description =
      "Press the regions of a sketch into a face of a sheet body, splitting the face";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_imprint_cc
