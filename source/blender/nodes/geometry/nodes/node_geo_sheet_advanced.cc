/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_curve.hh"
#include "BKE_geometry_set_instances.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_pointcloud.hh"
#include "BKE_vfont.hh"
#include "BLI_string.hh"
#include "DNA_pointcloud_types.h"
#include "GEO_sheet.hh"
#include "GEO_sheet_imprint.hh"
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_surface.hh"
#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_fields.hh"
#include <cmath>

namespace blender::nodes::node_geo_sheet_advanced_cc {

template<int Type> static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  if constexpr (ELEM(Type, CU_HIST_SHEET_PRONG, CU_HIST_SHEET_BEZEL)) {
    b.add_input<decl::Geometry>("Seats"_ustr).supported_type(GeometryComponent::Type::PointCloud);
    b.add_input<decl::Int>("Stone Index"_ustr)
        .default_value(-1)
        .min(-1)
        .description("Minus one processes all seats belonging to each body");
    b.add_input<decl::Object>("Seat Object"_ustr);
    b.add_input<decl::Vector>("Position"_ustr).subtype(PROP_TRANSLATION);
    b.add_input<decl::Float>("Diameter"_ustr).default_value(1.0f).min(0.0f);
    b.add_input<decl::Vector>("Drill Direction"_ustr).default_value(float3(0, 0, -1));
    b.add_input<decl::Float>("Height"_ustr).default_value(0.2f).subtype(PROP_DISTANCE);
    b.add_input<decl::Float>("Thickness"_ustr).default_value(0.1f).subtype(PROP_DISTANCE);
    if constexpr (Type == CU_HIST_SHEET_PRONG) {
      b.add_input<decl::Float>("Count"_ustr).default_value(4).min(4).max(6);
      b.add_input<decl::Float>("Lean"_ustr);
    }
  }
  if constexpr (Type == CU_HIST_SHEET_ENGRAVE) {
    b.add_input<decl::Object>("Font Object"_ustr);
    b.add_input<decl::String>("Text"_ustr);
    b.add_input<decl::Float>("Depth"_ustr).default_value(0.1f).subtype(PROP_DISTANCE);
  }
  if constexpr (Type == CU_HIST_SHEET_PATCH) {
    b.add_input<decl::Int>("Smoothness"_ustr).default_value(1).min(0).max(2);
    b.add_input<decl::Int>("Preference"_ustr).min(0).max(3);
    b.add_input<decl::Int>("Topology"_ustr).min(0).max(2);
    b.add_input<decl::Int>("G1 Mode"_ustr).min(0).max(2);
    b.add_input<decl::Int>("G2 Mode"_ustr).min(0).max(2);
    b.add_input<decl::Float>("Tolerance"_ustr).default_value(0.01f).min(0.0f);
  }
  if constexpr (Type == CU_HIST_SHEET_FLOW) {
    sheet_node::declare_matching(b, 2);
    b.add_input<decl::Object>("Target Object"_ustr);
    b.add_input<decl::Geometry>("Target"_ustr).supported_type(GeometryComponent::Type::Sheet);
    b.add_input<decl::Vector>("Anchor"_ustr).default_value(float3(-1, -1, 0));
    b.add_input<decl::Float>("Angle"_ustr).subtype(PROP_ANGLE);
    b.add_input<decl::Float>("Scale"_ustr).default_value(1.0f).min(0.0f);
    b.add_input<decl::Float>("Height Scale"_ustr);
    b.add_input<decl::Int>("Center"_ustr).min(0).max(1);
    b.add_input<decl::Float>("Overlap"_ustr).subtype(PROP_DISTANCE);
    b.add_input<decl::Float>("Unit Scale"_ustr);
  }
  if constexpr (ELEM(Type, CU_HIST_SHEET_PILLOW, CU_HIST_SHEET_FADE)) {
    if constexpr (Type == CU_HIST_SHEET_FADE) {
      b.add_input<decl::Object>("Sketch"_ustr);
      b.add_input<decl::Geometry>("Sketch Geometry"_ustr)
          .supported_type(GeometryComponent::Type::Sketch);
    }
    b.add_input<decl::Float>("Height"_ustr).default_value(0.1f).subtype(PROP_DISTANCE);
    b.add_input<decl::Float>("Width"_ustr).subtype(PROP_DISTANCE);
    b.add_input<decl::Int>("Profile"_ustr).min(0).max(2);
    b.add_input<decl::Int>("Source"_ustr).min(0).max(1);
    b.add_input<decl::String>("Image"_ustr).subtype(PROP_FILEPATH);
    b.add_input<decl::String>("Image Base"_ustr).subtype(PROP_FILEPATH);
    b.add_input<decl::Float>("Blur"_ustr).min(0.0f);
    b.add_input<decl::Float>("Base"_ustr);
    b.add_input<decl::Bool>("Invert"_ustr);
    b.add_input<decl::Vector>("Image Direction"_ustr);
  }
  if constexpr (ELEM(Type,
                     CU_HIST_SHEET_PATCH,
                     CU_HIST_SHEET_PILLOW,
                     CU_HIST_SHEET_FADE,
                     CU_HIST_SHEET_FLOW))
  {
    sheet_node::declare_selection(b);
  }
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
}

template<int Type> static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  const NodeGeometrySheet *storage = sheet_node::node_storage(params.node());
  CurveHistStep settings{};
  if (storage && storage->construction) {
    settings = *storage->construction;
  }
  settings.type = Type;
  settings.step_id = sheet_node::node_step(params.node());
  const bool use_field = sheet_node::selection_is_linked(params.node());
  Vector<sheet_node::BodySelection> selections;
  if constexpr (ELEM(Type, CU_HIST_SHEET_PATCH, CU_HIST_SHEET_PILLOW, CU_HIST_SHEET_FADE)) {
    selections = sheet_node::local_selections(params,
                                              geometry,
                                              Type == CU_HIST_SHEET_PATCH ?
                                                  sheet_node::QueryDomain::Edge :
                                                  sheet_node::QueryDomain::Face,
                                              Type != CU_HIST_SHEET_PATCH);
  }
  sheet_op::PatchParams patch;
  ReliefFlowParams flow;
  SheetReliefParams relief;
  GeometrySet target_geometry;
  const Curve *target_curve = nullptr;
  float4x4 target_world = float4x4::identity();
  Object *sketch = nullptr;
  float unit_scale = 0.0f;
  JewelSeat seat;
  GeometrySet seats_geometry;
  int stone_index = -1;
  struct FlowTarget {
    const Curve *curve;
    float4x4 world;
    sheet_node::BodySelection selected;
  };
  Vector<FlowTarget> flow_targets;
  Vector<std::pair<int, int>> pairs;
  int matching = 2;
  sheet_op::JewelParams jewel;
  Object *font_object = nullptr;
  std::string text;
  float depth = 0.0f;
  if constexpr (ELEM(Type, CU_HIST_SHEET_PRONG, CU_HIST_SHEET_BEZEL)) {
    seats_geometry = params.extract_input<GeometrySet>("Seats"_ustr);
    stone_index = params.extract_input<int>("Stone Index"_ustr);
    seat.at = params.extract_input<float3>("Position"_ustr);
    seat.diameter = params.extract_input<float>("Diameter"_ustr);
    seat.drill = params.extract_input<float3>("Drill Direction"_ustr);
    Object *object = params.extract_input<Object *>("Seat Object"_ustr);
    if (object && DEG_object_transform_is_evaluated(*object)) {
      seat.at = float3(object->loc);
      const IDProperty *props = IDP_GetProperties(&object->id);
      auto value = [&](const char *name, float fallback) {
        const IDProperty *property = props ? IDP_GetPropertyFromGroup(props, name) : nullptr;
        return property && ELEM(property->type, IDP_INT, IDP_FLOAT, IDP_DOUBLE) ?
                   IDP_coerce_to_float_or_zero(property) :
                   fallback;
      };
      seat.diameter = value("stone_diameter", 2.0f * object->empty_drawsize);
      seat.drill = float3(value("seat_dx", 0), value("seat_dy", 0), value("seat_dz", -1));
    }
    jewel.height = params.extract_input<float>("Height"_ustr);
    jewel.thickness = params.extract_input<float>("Thickness"_ustr);
    if constexpr (Type == CU_HIST_SHEET_PRONG) {
      jewel.count = std::lround(params.extract_input<float>("Count"_ustr));
      jewel.lean = params.extract_input<float>("Lean"_ustr);
    }
  }
  if constexpr (Type == CU_HIST_SHEET_ENGRAVE) {
    font_object = params.extract_input<Object *>("Font Object"_ustr);
    text = params.extract_input<std::string>("Text"_ustr);
    depth = params.extract_input<float>("Depth"_ustr);
  }
  if constexpr (Type == CU_HIST_SHEET_PATCH) {
    patch = sheet_op::patch_params_from_step(settings);
    patch.smoothness = params.extract_input<int>("Smoothness"_ustr);
    patch.preference = params.extract_input<int>("Preference"_ustr);
    patch.topology = params.extract_input<int>("Topology"_ustr);
    patch.g1_mode = params.extract_input<int>("G1 Mode"_ustr);
    patch.g2_mode = params.extract_input<int>("G2 Mode"_ustr);
    patch.tol = params.extract_input<float>("Tolerance"_ustr);
    patch.rerun = false;
  }
  if constexpr (Type == CU_HIST_SHEET_FLOW) {
    matching = params.extract_input<MenuValue>("Matching"_ustr).value;
    target_geometry = params.extract_input<GeometrySet>("Target"_ustr);
    Object *object = params.extract_input<Object *>("Target Object"_ustr);
    target_world = sheet_node::tree_to_world(params);
    if (target_geometry.get_component<bke::SheetComponent>() == nullptr && object &&
        DEG_object_geometry_is_evaluated(*object) && DEG_object_transform_is_evaluated(*object))
    {
      target_geometry = bke::object_get_evaluated_geometry_set(*object);
      target_world = object->object_to_world();
    }
    if (const bke::SheetComponent *sheet = target_geometry.get_component<bke::SheetComponent>()) {
      if (sheet->bodies_num() == 1) {
        target_curve = sheet->get();
        target_world *= sheet->transform();
      }
    }
    else if (object && object->type == OB_SURF && object->data &&
             DEG_object_geometry_is_evaluated(*object) &&
             DEG_object_transform_is_evaluated(*object))
    {
      target_curve = id_cast<const Curve *>(object->data);
      target_world = object->object_to_world();
    }
    const float3 anchor = params.extract_input<float3>("Anchor"_ustr);
    flow.anchor = float2(anchor.x, anchor.y);
    flow.angle = params.extract_input<float>("Angle"_ustr);
    flow.scale = params.extract_input<float>("Scale"_ustr);
    flow.height = params.extract_input<float>("Height Scale"_ustr);
    flow.center = params.extract_input<int>("Center"_ustr);
    flow.overlap = params.extract_input<float>("Overlap"_ustr);
    unit_scale = params.extract_input<float>("Unit Scale"_ustr);
    const Field<bool> selection = params.extract_input<Field<bool>>("Selection"_ustr);
    const auto *targets = target_geometry.get_component<bke::SheetComponent>();
    const int count = targets ? targets->bodies_num() : int(target_curve != nullptr);
    /* target_world above includes the first body's transform only for the single-body case. */
    const float4x4 base_world = targets && count == 1 ?
                                    target_world * math::invert(targets->transform()) :
                                    target_world;
    for (int i = 0; i < count; i++) {
      FlowTarget target{targets ? targets->get(i) : target_curve,
                        targets ? base_world * targets->transform(i) : target_world,
                        {}};
      if (use_field) {
        const sheet_node::QueryFieldContext field_context(*target.curve,
                                                          target.world,
                                                          sheet_node::QueryDomain::Face,
                                                          targets ? targets->version(i) : nullptr,
                                                          i);
        fn::FieldEvaluator evaluator(field_context, field_context.size());
        evaluator.set_selection(selection);
        evaluator.evaluate();
        evaluator.get_evaluated_selection_as_mask().foreach_index(
            [&](int64_t n) { target.selected.ids.append(field_context.id(n)); });
      }
      else if (!storage || storage->selection_body == 0 || storage->selection_body == i + 1) {
        target.selected.refs = sheet_node::node_refs(params.node());
        target.selected.ids = sheet_node::node_ids(params.node());
      }
      const int selected_count = target.selected.refs.is_empty() ? target.selected.ids.size() :
                                                                   target.selected.refs.size();
      target.selected.skip = selected_count == 0;
      if (selected_count > 1) {
        target.selected.error = "Flow needs exactly one selected target face per body";
      }
      /* Flow samples the target's world-space derivatives, including nonuniform scale.
       * Only the edited pattern retains the local operations' similarity requirement. */
      const float determinant = math::determinant(float3x3(target.world));
      if (!std::isfinite(determinant) || determinant == 0.0f) {
        target.selected.error = "The Flow target transform is singular or non-finite";
      }
      flow_targets.append(std::move(target));
    }
  }
  if constexpr (ELEM(Type, CU_HIST_SHEET_PILLOW, CU_HIST_SHEET_FADE)) {
    relief.rise = params.extract_input<float>("Height"_ustr);
    relief.width = params.extract_input<float>("Width"_ustr);
    relief.profile = params.extract_input<int>("Profile"_ustr);
    relief.source = params.extract_input<int>("Source"_ustr);
    const std::string image = params.extract_input<std::string>("Image"_ustr);
    const std::string base = params.extract_input<std::string>("Image Base"_ustr);
    STRNCPY(relief.image, image.c_str());
    STRNCPY(relief.image_base, base.c_str());
    relief.blur = params.extract_input<float>("Blur"_ustr);
    relief.base = params.extract_input<float>("Base"_ustr);
    relief.invert = params.extract_input<bool>("Invert"_ustr);
    copy_v3_v3(relief.image_x, params.extract_input<float3>("Image Direction"_ustr));
    if constexpr (Type == CU_HIST_SHEET_FADE) {
      Object *object = params.extract_input<Object *>("Sketch"_ustr);
      const GeometrySet solved = params.extract_input<GeometrySet>("Sketch Geometry"_ustr);
      sheet_node::SketchSource source;
      if (sheet_node::sketch_source(params, object, solved, source)) {
        sketch = BKE_object_add_only_object(nullptr, OB_CURVES_LEGACY, "Fade Sketch");
        sketch->data = const_cast<ID *>(&source.curve->id);
        BKE_object_apply_mat4(sketch, source.to_world.ptr(), false, false);
        sketch->runtime->object_to_world = source.to_world;
        sketch->runtime->world_to_object = math::invert(source.to_world);
      }
    }
  }
  if constexpr (Type == CU_HIST_SHEET_FLOW) {
    const auto *source = geometry.get_component<bke::SheetComponent>();
    std::string why;
    if (!source || flow_targets.is_empty() || (matching == 0 && flow_targets.size() > 1) ||
        !sheet_node::body_pairs(
            source ? source->bodies_num() : 0, flow_targets.size(), matching, pairs, why))
    {
      if (why.empty()) {
        why = "Flow needs target bodies and Pairwise, Broadcast or Cross matching";
      }
      sheet_node::set_body_failure(geometry, why);
      params.error_message_add(NodeWarningType::Error, why);
      params.set_output("Sheet"_ustr, std::move(geometry));
      return;
    }
    GeometrySet expanded = geometry;
    auto &bodies = expanded.get_component_for_write<bke::SheetComponent>();
    bodies.clear();
    for (const auto &[a, b] : pairs) {
      bodies.add_copy(*source->get(a), source->transform(a), source->version(a));
      selections.append(flow_targets[b < 0 ? 0 : b].selected);
    }
    geometry = std::move(expanded);
  }
  sheet_node::run_on_copy(
      params,
      geometry,
      sheet_node::node_key(params),
      [&](Curve &curve,
          const float4x4 &world,
          std::string &error,
          const sheet_node::BodySelection &selection,
          const int body_index) {
        Curve *copy = &curve;
        Vector<CurveHistRef> refs = selection.refs;
        Vector<int> ids = selection.ids;
        sheet_op::Body body;
        body.cu = copy;
        body.to_world = world;
        sheet_op::Context context;
        context.in_node = true;
        context.replaying = true;
        context.step_id = settings.step_id;
        context.unit_scale = unit_scale;
        sheet_op::Result result;
        if constexpr (Type == CU_HIST_SHEET_PATCH) {
          auto local = patch;
          if (use_field || (local.edge_refs.is_empty() && local.edge_ids.is_empty())) {
            local.edge_refs = refs;
            local.edge_ids = ids;
            local.levels.resize(std::max(refs.size(), ids.size()));
            local.levels.as_mutable_span().fill(local.smoothness);
          }
          sheet_op::PatchMade made;
          result = sheet_op::patch(body, local, context, made);
        }
        else if constexpr (ELEM(Type, CU_HIST_SHEET_PRONG, CU_HIST_SHEET_BEZEL)) {
          auto run = [&](const JewelSeat &item) {
            if constexpr (Type == CU_HIST_SHEET_PRONG) {
              return sheet_op::prongs(body, item, jewel, context);
            }
            else {
              return sheet_op::bezel(body, item, jewel, context);
            }
          };
          if (const PointCloud *points = seats_geometry.get_pointcloud()) {
            const auto attributes = points->attributes();
            const auto bodies = attributes.lookup_or_default<int>(
                "sheet_body_index", bke::AttrDomain::Point, 0);
            const auto stones = attributes.lookup_or_default<int>(
                "sheet_stone_index", bke::AttrDomain::Point, 0);
            const auto diameter = attributes.lookup_or_default<float>(
                "sheet_diameter", bke::AttrDomain::Point, seat.diameter);
            const auto drills = attributes.lookup_or_default<float3>(
                "sheet_drill", bke::AttrDomain::Point, seat.drill);
            const auto positions = points->positions();
            result.ok = true;
            int matched = 0;
            for (const int i : positions.index_range()) {
              if (bodies.varray[i] != body_index ||
                  (stone_index >= 0 && stones.varray[i] != stone_index))
              {
                continue;
              }
              JewelSeat item;
              matched++;
              item.at = math::transform_point(sheet_node::tree_to_world(params), positions[i]);
              item.diameter = diameter.varray[i];
              item.drill = drills.varray[i];
              result = run(item);
              if (!result.ok) {
                result.why = "Stone " + std::to_string(stones.varray[i]) + ": " + result.why;
                break;
              }
            }
            if (matched == 0) {
              result.ok = false;
              result.why = "No seat matches this body and stone index";
            }
          }
          else {
            result = run(seat);
          }
        }
        else if constexpr (Type == CU_HIST_SHEET_ENGRAVE) {
          Curve *scratch = BKE_id_new_nomain<Curve>(nullptr);
          BKE_curve_init(scratch, OB_FONT);
          const Curve *font = scratch;
          scratch->vfont = reinterpret_cast<VFont *>(params.node().id);
          if (font_object && font_object->type == OB_FONT && font_object->data &&
              DEG_object_geometry_is_evaluated(*font_object))
          {
            font = id_cast<const Curve *>(font_object->data);
          }
          result = sheet_op::engrave(body, *font, text.c_str(), depth, context);
          scratch->vfont = nullptr;
          BKE_id_free(nullptr, scratch);
        }
        else {
          if constexpr (Type == CU_HIST_SHEET_FLOW) {
            const int target_index = pairs[body_index].second;
            const FlowTarget &target = flow_targets[target_index < 0 ? 0 : target_index];
            target_curve = target.curve;
            target_world = target.world;
          }
          if (refs.is_empty() && !ids.is_empty()) {
            sheet_refs_of_faces(Type == CU_HIST_SHEET_FLOW && target_curve ?
                                    const_cast<Curve *>(target_curve) :
                                    copy,
                                ids,
                                refs);
          }
          if (refs.is_empty()) {
            result.why = "No face reference given";
          }
          else if constexpr (Type == CU_HIST_SHEET_FLOW) {
            if (target_curve) {
              sheet_op::Tool target;
              target.cu = target_curve;
              target.to_world = target_world;
              result = sheet_op::flow(body, target, refs[0], flow, context);
            }
            else {
              result.why = "Flow needs one target sheet body";
            }
          }
          else if constexpr (Type == CU_HIST_SHEET_PILLOW) {
            result = sheet_op::pillow(body, refs[0], relief, context);
          }
          else if constexpr (Type == CU_HIST_SHEET_FADE) {
            if (sketch) {
              result = sheet_op::fade(
                  body, sketch, refs[0], relief, sheet_node::node_regions(params.node()), context);
            }
            else {
              result.why = "Fade needs a sketch";
            }
          }
        }
        error = result.why;
        return result.ok;
      },
      false,
      selections);
  if constexpr (Type == CU_HIST_SHEET_FLOW) {
    auto &bodies = geometry.get_component_for_write<bke::SheetComponent>();
    for (const int i : pairs.index_range()) {
      auto status = bodies.status(i);
      status.input_index = pairs[i].first;
      status.tool_index = pairs[i].second;
      bodies.set_status(i, std::move(status));
    }
  }
  if (sketch) {
    sketch->data = nullptr;
    BKE_id_free(nullptr, sketch);
  }
  params.set_output("Sheet"_ustr, std::move(geometry));
}

template<int Type> static void register_type(const UString idname, const char *name)
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, idname);
  ntype.ui_name = name;
  ntype.ui_description = "Construct a surface feature on a private sheet body";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare<Type>;
  sheet_node::node_type_sheet_storage(ntype);
  if constexpr (Type == CU_HIST_SHEET_ENGRAVE) {
    ntype.initfunc = [](bNodeTree *, bNode *node) {
      node->storage = MEM_new<NodeGeometrySheet>(__func__);
      node->id = reinterpret_cast<ID *>(BKE_vfont_builtin_ensure());
      id_us_plus(node->id);
    };
  }
  ntype.geometry_node_execute = node_geo_exec<Type>;
  bke::node_register_type(ntype);
}

static void node_register()
{
  register_type<CU_HIST_SHEET_PATCH>("GeometryNodeSheetPatch"_ustr, "Sheet Patch");
  register_type<CU_HIST_SHEET_FLOW>("GeometryNodeSheetFlow"_ustr, "Sheet Flow");
  register_type<CU_HIST_SHEET_PILLOW>("GeometryNodeSheetPillow"_ustr, "Sheet Pillow");
  register_type<CU_HIST_SHEET_FADE>("GeometryNodeSheetFade"_ustr, "Sheet Fade");
  register_type<CU_HIST_SHEET_PRONG>("GeometryNodeSheetProngs"_ustr, "Sheet Prongs");
  register_type<CU_HIST_SHEET_BEZEL>("GeometryNodeSheetBezel"_ustr, "Sheet Bezel");
  register_type<CU_HIST_SHEET_ENGRAVE>("GeometryNodeSheetEngrave"_ustr, "Sheet Engrave");
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_advanced_cc
