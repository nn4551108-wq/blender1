/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * The curves a sketch writes, as curves of the tree (GN9 of memo/geometry_nodes_port_plan.md):
 * one exact NURBS curve for each chain of the sketch, with its knots and weights, placed where the
 * sketch is. Each curve has the `sketch_uid` of its chain, the smallest id of its sketch curves,
 * so the curves made from one sketch curve can be found again after the sketch is solved anew.
 */

#include "DNA_curve_types.h"

#include "BLI_listbase.hh"

#include "BKE_curve_legacy_convert.hh"
#include "BKE_curves.hh"
#include "BKE_sketch.hh"

#include "node_geometry_util.hh"

namespace blender::nodes::node_geo_sketch_to_curves_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sketch"_ustr)
      .supported_type(GeometryComponent::Type::Sketch)
      .description("A solved sketch, from the Sketch node");
  b.add_output<decl::Geometry>("Curves"_ustr)
      .description(
          "One NURBS curve for each chain of the sketch, with the id of its chain in the "
          "\"sketch_uid\" attribute");
}

static void node_geo_exec(GeoNodeExecParams params)
{
  const GeometrySet sketch_geometry = params.extract_input<GeometrySet>("Sketch"_ustr);
  const bke::SketchComponent *sketch = sketch_geometry.get_component<bke::SketchComponent>();
  if (sketch == nullptr || sketch->get() == nullptr) {
    params.set_default_remaining_outputs();
    return;
  }
  const Curve &cu = *sketch->get();
  if (BLI_listbase_is_empty(&cu.nurb)) {
    params.error_message_add(NodeWarningType::Info, TIP_("The sketch writes no curves"));
    params.set_default_remaining_outputs();
    return;
  }
  Curves *curves_id = bke::curve_legacy_to_curves(cu, cu.nurb);
  if (curves_id == nullptr) {
    params.set_default_remaining_outputs();
    return;
  }
  bke::CurvesGeometry &curves = curves_id->geometry.wrap();
  curves.transform(sketch->transform());

  /* The chain of a curve is in its `charidx`, one more than its index. */
  ::Sketch *sk = BKE_sketch_read_id(&cu.id, nullptr);
  bke::MutableAttributeAccessor attributes = curves.attributes_for_write();
  bke::SpanAttributeWriter<int> uids = attributes.lookup_or_add_for_write_only_span<int>(
      "sketch_uid", bke::AttrDomain::Curve);
  int curve_i = 0;
  for (const Nurb &nu : listbase_typed<const Nurb>(cu.nurb)) {
    if (curve_i >= curves.curves_num()) {
      break;
    }
    int found[64];
    const int num = (sk != nullptr && nu.charidx > 0) ?
                        BKE_sketch_chain_uids(sk, nu.charidx - 1, found, 64) :
                        0;
    uids.span[curve_i] = (num > 0) ? found[0] : 0;
    curve_i++;
  }
  uids.finish();
  BKE_sketch_free(sk);

  params.set_output("Curves"_ustr, GeometrySet::from_curves(curves_id));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSketchToCurves"_ustr);
  ntype.ui_name = "Sketch to Curves";
  ntype.ui_description =
      "The curves a sketch writes: one exact NURBS curve for each of its chains, with the id of "
      "the chain";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sketch_to_curves_cc
