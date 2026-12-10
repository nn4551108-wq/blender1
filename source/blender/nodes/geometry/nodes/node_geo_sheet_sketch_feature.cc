/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 *
 * Regions of a sketch extruded: a new body, or joined to, cut out of or intersected with one
 * (#CU_HIST_SHEET_FEATURE; M3 of GN1 in memo/geometry_nodes_port_plan.md). The regions are in the
 * node's storage, see `node_geometry_sheet.hh`; without them, what is picked in the sketch. The
 * sketch is a sketch object, or a solved sketch from the Sketch node (GN9).
 */

#include "DNA_object_types.h"

#include "BKE_geometry_set_instances.hh"
#include "BKE_sketch.hh"

#include "DEG_depsgraph_query.hh"

#include "BLI_string.hh"
#include "GEO_sheet.hh"
#include "GEO_sheet_nodes.hh"

#include "node_geometry_sheet.hh"

namespace blender::nodes::node_geo_sheet_sketch_feature_cc {

enum SheetFeatureOperation : int {
  SHEET_FEATURE_NEW = 0,
  SHEET_FEATURE_JOIN = 1,
  SHEET_FEATURE_CUT = 2,
  SHEET_FEATURE_INTERSECT = 3,
};

static const EnumPropertyItem operation_items[] = {
    {SHEET_FEATURE_NEW, "NEW", 0, N_("New"), N_("A body of its own")},
    {SHEET_FEATURE_JOIN, "JOIN", 0, N_("Join"), N_("Add the extrusion to the body")},
    {SHEET_FEATURE_CUT, "CUT", 0, N_("Cut"), N_("Cut the extrusion out of the body")},
    {SHEET_FEATURE_INTERSECT,
     "INTERSECT",
     0,
     N_("Intersect"),
     N_("Keep what the body and the extrusion share")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr)
      .supported_type(GeometryComponent::Type::Sheet)
      .description("Body to join to, cut or intersect. Not used by New");
  b.add_input<decl::Object>("Sketch"_ustr).description("Sketch object whose regions to extrude");
  b.add_input<decl::Menu>("Operation"_ustr)
      .static_items(operation_items)
      .default_value(SHEET_FEATURE_NEW)
      .optional_label();
  b.add_input<decl::Float>("Depth"_ustr)
      .subtype(PROP_DISTANCE)
      .default_value(1.0f)
      .description("How far the extrusion goes");
  b.add_input<decl::Vector>("Direction"_ustr)
      .default_value(float3(0.0f))
      .description("World direction of the extrusion. Zero goes along the sketch normal");
  b.add_input<decl::Float>("Start"_ustr)
      .subtype(PROP_DISTANCE)
      .description("How far from the sketch plane it starts, along the direction");
  b.add_input<decl::Bool>("Through All"_ustr).description("Through the whole body");
  b.add_input<decl::Bool>("Symmetric"_ustr)
      .description("Half the depth each way, or both sides of the body when through all");
  b.add_input<decl::Float>("Draft"_ustr)
      .subtype(PROP_ANGLE)
      .description("Angle of the walls: positive narrows toward the far end");
  /* Last: the drivers a converted history puts on the inputs name them by their index. */
  b.add_input<decl::Geometry>("Sketch Geometry"_ustr)
      .supported_type(GeometryComponent::Type::Sketch)
      .description(
          "A solved sketch, from the Sketch node, whose regions to extrude. When it has one, the "
          "sketch object is not used");
  b.add_input<decl::Int>("Section"_ustr)
      .min(0)
      .max(3)
      .description("0 prism, 1 dome, 2 ramp, 3 prism with a raised cap");
  b.add_input<decl::Float>("Cap Height"_ustr).subtype(PROP_DISTANCE);
  b.add_input<decl::Float>("Cap Width"_ustr).subtype(PROP_DISTANCE);
  b.add_input<decl::Int>("Cap Profile"_ustr).min(0).max(2);
  b.add_input<decl::Int>("Cap Source"_ustr).min(0).max(1);
  b.add_input<decl::String>("Cap Image"_ustr).subtype(PROP_FILEPATH);
  b.add_input<decl::String>("Image Base"_ustr).subtype(PROP_FILEPATH);
  b.add_input<decl::Float>("Cap Blur"_ustr).min(0.0f);
  b.add_input<decl::Float>("Cap Base"_ustr);
  b.add_input<decl::Bool>("Cap Invert"_ustr);
  b.add_input<decl::Object>("Face Object"_ustr);
  b.add_input<decl::Geometry>("Face Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Int>("Face"_ustr).min(0);
  b.add_input<decl::Float>("Face From"_ustr).subtype(PROP_DISTANCE);
  b.add_input<decl::Float>("Face To"_ustr).subtype(PROP_DISTANCE);
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  Object *sketch_ob = params.extract_input<Object *>("Sketch"_ustr);
  const GeometrySet sketch_geometry = params.extract_input<GeometrySet>("Sketch Geometry"_ustr);
  bke::sheet::FeatureParams feature;
  feature.operation = int(params.extract_input<SheetFeatureOperation>("Operation"_ustr));
  feature.depth = params.extract_input<float>("Depth"_ustr);
  feature.direction = params.extract_input<float3>("Direction"_ustr);
  feature.start = params.extract_input<float>("Start"_ustr);
  feature.through_all = params.extract_input<bool>("Through All"_ustr);
  feature.symmetric = params.extract_input<bool>("Symmetric"_ustr);
  feature.draft = params.extract_input<float>("Draft"_ustr);
  feature.section = params.extract_input<int>("Section"_ustr);
  SheetReliefParams pillow;
  pillow.rise = params.extract_input<float>("Cap Height"_ustr);
  pillow.width = params.extract_input<float>("Cap Width"_ustr);
  pillow.profile = params.extract_input<int>("Cap Profile"_ustr);
  pillow.source = params.extract_input<int>("Cap Source"_ustr);
  const std::string image = params.extract_input<std::string>("Cap Image"_ustr);
  const std::string image_base = params.extract_input<std::string>("Image Base"_ustr);
  STRNCPY(pillow.image, image.c_str());
  STRNCPY(pillow.image_base, image_base.c_str());
  pillow.blur = params.extract_input<float>("Cap Blur"_ustr);
  pillow.base = params.extract_input<float>("Cap Base"_ustr);
  pillow.invert = params.extract_input<bool>("Cap Invert"_ustr);
  feature.pillow = &pillow;
  sheet_node::SketchSource source;
  if (!sheet_node::sketch_source(params, sketch_ob, sketch_geometry, source)) {
    sheet_node::set_body_failure(geometry, "Sketch Feature needs an evaluated sketch input");
    params.error_message_add(NodeWarningType::Error,
                             TIP_("Sketch Feature needs an evaluated sketch input"));
    params.set_output("Sheet"_ustr, std::move(geometry));
    return;
  }
  const Curve *sketch = source.curve;
  const Vector<CurveHistRegion> regions = sheet_node::node_regions(params.node());
  feature.sketch_object = source.object;
  feature.step_id = sheet_node::node_step(params.node());
  const float4x4 sketch_to_world = source.to_world;
  sheet_node::CacheKey key = sheet_node::node_key(params);
  key.add(feature.operation);
  key.add(feature.direction);
  key.add(feature.depth);
  key.add(feature.start);
  key.add(feature.through_all);
  key.add(feature.symmetric);
  key.add(feature.draft);
  key.add(feature.section);
  key.add(pillow.rise);
  key.add(pillow.width);
  key.add(pillow.profile);
  key.add(pillow.source);
  key.add_string(image);
  key.add_string(image_base);
  key.add(pillow.blur);
  key.add(pillow.base);
  key.add(pillow.invert);
  key.add_sketch(*sketch);
  key.add_matrix(sketch_to_world);
  key.add(uintptr_t(source.object));
  const Vector<CurveHistRef> refs = sheet_node::node_refs(params.node());
  feature.face_id = params.extract_input<int>("Face"_ustr);
  feature.face_from = params.extract_input<float>("Face From"_ustr);
  feature.face_to = params.extract_input<float>("Face To"_ustr);
  feature.face_ref = refs.is_empty() ? nullptr : &refs[0];
  GeometrySet face_geometry = params.extract_input<GeometrySet>("Face Sheet"_ustr);
  Object *face_object = params.extract_input<Object *>("Face Object"_ustr);
  float4x4 face_world = sheet_node::tree_to_world(params);
  if (face_geometry.get_component<bke::SheetComponent>() == nullptr && face_object &&
      DEG_object_geometry_is_evaluated(*face_object) &&
      DEG_object_transform_is_evaluated(*face_object))
  {
    face_geometry = bke::object_get_evaluated_geometry_set(*face_object);
    face_world = face_object->object_to_world();
  }
  bke::sheet::ToolBody face_body;
  if (const bke::SheetComponent *face = face_geometry.get_component<bke::SheetComponent>()) {
    if (face->bodies_num() == 1 && !face->is_empty()) {
      face_body.curve = face->get();
      face_body.to_world = face_world * face->transform();
      feature.face_body = &face_body;
      key.add_body(*face_body.curve);
      key.add_matrix(face_body.to_world);
    }
  }
  else if (face_object && face_object->type == OB_SURF && face_object->data &&
           DEG_object_geometry_is_evaluated(*face_object) &&
           DEG_object_transform_is_evaluated(*face_object))
  {
    face_body.curve = id_cast<const Curve *>(face_object->data);
    face_body.to_world = face_object->object_to_world();
    feature.face_body = &face_body;
    key.add_body(*face_body.curve);
    key.add_matrix(face_body.to_world);
  }
  if (feature.face_id != 0 && face_object && feature.face_body == nullptr) {
    params.error_message_add(NodeWarningType::Error, TIP_("The supporting body is not evaluated"));
    sheet_node::set_body_failure(geometry, "The supporting body is not evaluated");
    params.set_output("Sheet"_ustr, std::move(geometry));
    return;
  }
  key.add(feature.face_id);
  key.add(feature.face_from);
  key.add(feature.face_to);
  /* Image contents can change at the same path between evaluations. */
  const bool use_cache = pillow.source == 0;
  if (feature.operation == SHEET_FEATURE_NEW && !feature.through_all) {
    sheet_node::EvaluationScope evaluation(key);
    /* A body of its own: what comes in is passed on, the new body becomes the sheet. It is made
     * in the world: its matrix takes it into the tree's space. */
    const float4x4 to_tree = math::invert(sheet_node::tree_to_world(params));
    key.add_matrix(to_tree);
    sheet_node::CacheResult kept;
    Curve *made = nullptr;
    std::string error;
    if (use_cache && sheet_node::cache_lookup(key, kept)) {
      made = kept.body;
      error = kept.error;
    }
    else {
      lazy_threading::send_hint();
      if (!sheet_node_sketch_feature(nullptr,
                                     float4x4::identity(),
                                     *sketch,
                                     sketch_to_world,
                                     regions,
                                     feature,
                                     &made,
                                     error))
      {
        made = nullptr;
      }
      if (use_cache) {
        sheet_node::cache_store(key, made, to_tree, error);
      }
    }
    if (sheet_solve_cancelled(true)) {
      if (made) {
        BKE_id_free(nullptr, made);
        made = nullptr;
      }
      error = "Sheet solve cancelled; original input retained";
    }
    if (made == nullptr) {
      params.error_message_add(NodeWarningType::Error,
                               error.empty() ? TIP_("The extrusion failed") : error);
      sheet_node::set_body_failure(geometry, error.empty() ? "The extrusion failed" : error);
      params.set_output("Sheet"_ustr, std::move(geometry));
      return;
    }
    geometry.get_component_for_write<bke::SheetComponent>().replace(made, to_tree);
    params.set_output("Sheet"_ustr, std::move(geometry));
    return;
  }
  sheet_node::run_on_copy(
      params,
      geometry,
      key,
      [&](Curve &body, const float4x4 &to_world, std::string &r_error) {
        Curve *unused = nullptr;
        return sheet_node_sketch_feature(
            &body, to_world, *sketch, sketch_to_world, regions, feature, &unused, r_error);
      },
      use_cache);
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSheetSketchFeature"_ustr);
  ntype.ui_name = "Sketch Feature";
  ntype.ui_description =
      "Extrude regions of a sketch into a body of their own, or join them to, cut them out of "
      "or intersect them with a sheet body";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_sketch_feature_cc
