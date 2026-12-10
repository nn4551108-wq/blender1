/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * Closed regions of a sketch, each a flat face of an open sheet bounded by the exact curves of
 * the sketch (#CU_HIST_SHEET_PLANAR; GN10a of memo/geometry_nodes_port_plan.md). The regions are
 * in the node's storage; without regions, the ones picked in the sketch. The sketch is a sketch
 * object, or a solved sketch from the Sketch node.
 */

#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_planar_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Object>("Sketch"_ustr).description("Sketch object whose regions to fill");
  b.add_input<decl::Geometry>("Sketch Geometry"_ustr)
      .supported_type(GeometryComponent::Type::Sketch)
      .description(
          "A solved sketch, from the Sketch node, whose regions to fill. When it has one, the "
          "sketch object is not used");
  b.add_output<decl::Geometry>("Sheet"_ustr);
}

static void node_geo_exec(GeoNodeExecParams params)
{
  Object *sketch_ob = params.extract_input<Object *>("Sketch"_ustr);
  const GeometrySet sketch_geometry = params.extract_input<GeometrySet>("Sketch Geometry"_ustr);
  sheet_node::SketchSource source;
  if (!sheet_node::sketch_source(params, sketch_ob, sketch_geometry, source)) {
    params.set_default_remaining_outputs();
    return;
  }
  const Curve *sketch = source.curve;
  const Vector<CurveHistRegion> regions = sheet_node::node_regions(params.node());
  const float4x4 sketch_to_world = source.to_world;
  const int step_id = sheet_node::node_step(params.node());
  /* The body is made in the space of the tree: it goes in with no matrix. */
  const float4x4 world = sheet_node::tree_to_world(params);
  sheet_node::CacheKey key = sheet_node::node_key(params);
  sheet_node::EvaluationScope evaluation(key);
  key.add_sketch(*sketch);
  key.add_matrix(sketch_to_world);
  key.add_matrix(world);
  key.add(uintptr_t(source.object));
  sheet_node::CacheResult kept;
  Curve *made = nullptr;
  std::string error;
  if (sheet_node::cache_lookup(key, kept)) {
    made = kept.body;
    error = kept.error;
  }
  else {
    lazy_threading::send_hint();
    if (!sheet_node_planar(world, *sketch, sketch_to_world, regions, step_id, &made, error)) {
      made = nullptr;
    }
    sheet_node::cache_store(key, made, float4x4::identity(), error);
  }
  if (sheet_solve_cancelled(true)) {
    if (made) {
      BKE_id_free(nullptr, made);
    }
    made = nullptr;
    error = "Planar construction cancelled";
  }
  if (made == nullptr) {
    params.error_message_add(NodeWarningType::Error,
                             error.empty() ? TIP_("No planar sheet") : error);
    params.set_default_remaining_outputs();
    return;
  }
  GeometrySet geometry;
  /* Planar cutters need the same source sketch lookup as extruded cutters. This is runtime
   * provenance on an owned result, never a history edit of the source object. */
  if (source.object) {
    auto *step = MEM_callocN<CurveHistStep>(__func__);
    step->type = CU_HIST_SHEET_PLANAR;
    step->step_id = step_id;
    auto *input = MEM_callocN<CurveHistInput>(__func__);
    input->ob = const_cast<Object *>(source.object);
    BLI_addtail(&step->inputs, input);
    BLI_addtail(&made->hist_steps, step);
  }
  geometry.get_component_for_write<bke::SheetComponent>().replace(made, float4x4::identity());
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetPlanar"_ustr);
  ntype.ui_name = "Sheet Planar";
  ntype.ui_description =
      "Closed regions of a sketch, each a flat face of an open sheet bounded by the exact curves "
      "of the sketch";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_planar_cc
