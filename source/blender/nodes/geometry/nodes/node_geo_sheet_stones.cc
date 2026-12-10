/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <cmath>

#include "BLI_math_quaternion_types.hh"

#include "BKE_curve.hh"
#include "BKE_curves.hh"
#include "BKE_idprop.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_pointcloud.hh"
#include "DNA_pointcloud_types.h"
#include "GEO_sheet.hh"
#include "GEO_sheet_imprint.hh"
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_surface.hh"
#include "node_geometry_sheet.hh"
#include "node_geometry_sheet_paths.hh"

namespace blender::nodes::node_geo_sheet_stones_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Sheet"_ustr).supported_type(GeometryComponent::Type::Sheet);
  b.add_input<decl::Object>("Path Object"_ustr);
  b.add_input<decl::Geometry>("Path"_ustr)
      .supported_type(GeometryComponent::Type::Curve)
      .description("One curve shared by the input bodies; overrides Path Object");
  b.add_input<decl::Object>("Gems"_ustr)
      .multi_input()
      .description("Optional Gem empties with stone_index and manual position/diameter overrides");
  b.add_input<decl::Float>("Count"_ustr).default_value(8).min(1).max(10000);
  b.add_input<decl::Float>("Diameter"_ustr).default_value(1).min(0).subtype(PROP_DISTANCE);
  b.add_input<decl::Float>("Gap"_ustr).default_value(0.1f).min(0).subtype(PROP_DISTANCE);
  b.add_input<decl::Float>("Depth"_ustr).default_value(1).min(0).subtype(PROP_DISTANCE);
  b.add_input<decl::Float>("Density"_ustr).default_value(15).min(0);
  b.add_input<decl::Vector>("Direction"_ustr).default_value(float3(0, 0, -1));
  b.add_input<decl::Float>("Start"_ustr).description("Circle angle or curve distance");
  b.add_input<decl::Float>("Span"_ustr)
      .description("Circle angle or curve length; zero steps by diameter plus gap");
  b.add_output<decl::Geometry>("Sheet"_ustr).propagate_all_geometry();
  b.add_output<decl::Geometry>("Seats"_ustr)
      .description(
          "One point per stone, carrying body/stone index, diameter, drill and seat status");
  b.add_output<decl::Int>("Seat Count"_ustr);
  b.add_output<decl::Int>("Seated Count"_ustr);
  b.add_output<decl::Int>("Failed Count"_ustr);
  b.add_output<decl::Bool>("Success"_ustr);
}

static bool property(ID &id, const char *name, float &value, const bool legacy)
{
  if (legacy) {
    return ring_id_float_get(&id, name, value);
  }
  const IDProperty *props = IDP_GetProperties(&id);
  const IDProperty *p = props ? IDP_GetPropertyFromGroup(props, name) : nullptr;
  if (!p || !ELEM(p->type, IDP_INT, IDP_FLOAT, IDP_DOUBLE)) {
    return false;
  }
  value = IDP_coerce_to_float_or_zero(p);
  return true;
}

static int integer(ID &id, const char *name, const int fallback)
{
  const IDProperty *props = IDP_GetProperties(&id);
  const IDProperty *p = props ? IDP_GetPropertyTypeFromGroup(props, name, IDP_INT) : nullptr;
  return p ? IDP_int_get(p) : fallback;
}

static void node_exec(GeoNodeExecParams params)
{
  GeometrySet geometry = params.extract_input<GeometrySet>("Sheet"_ustr);
  GeometrySet path_geometry = params.extract_input<GeometrySet>("Path"_ustr);
  Object *path = params.extract_input<Object *>("Path Object"_ustr);
  auto objects = params.extract_input<bke::List<Object *>>("Gems"_ustr);
  StonesParams p;
  p.count = std::clamp(int(std::lround(params.extract_input<float>("Count"_ustr))), 1, 10000);
  p.diameter = params.extract_input<float>("Diameter"_ustr);
  p.gap = params.extract_input<float>("Gap"_ustr);
  p.depth = params.extract_input<float>("Depth"_ustr);
  p.density = params.extract_input<float>("Density"_ustr);
  p.direction = params.extract_input<float3>("Direction"_ustr);
  p.angle_start = params.extract_input<float>("Start"_ustr);
  p.angle_span = params.extract_input<float>("Span"_ustr);
  Curve *legacy = nullptr;
  Object *holder = nullptr;
  if (const Curves *curves = path_geometry.get_curves()) {
    legacy = sheet_curves_to_legacy(curves->geometry.wrap());
    if (BLI_listbase_count(&legacy->nurb) == 1) {
      holder = BKE_object_add_only_object(nullptr, OB_CURVES_LEGACY, "Sheet Stones Path");
      holder->data = &legacy->id;
      const float4x4 world = sheet_node::tree_to_world(params);
      BKE_object_apply_mat4(holder, world.ptr(), false, false);
      holder->runtime->object_to_world = world;
      holder->runtime->world_to_object = math::invert(world);
      path = holder;
    }
    else {
      path = nullptr;
    }
  }
  else if (path &&
           (!DEG_object_geometry_is_evaluated(*path) || !DEG_object_transform_is_evaluated(*path)))
  {
    path = nullptr;
  }
  Vector<StoneGemIn> gems(p.count);
  const auto *storage = sheet_node::node_storage(params.node());
  /* Old histories ignore non-float Gem properties. Preserve that behavior on conversion:
   * interpreting a previously ignored double as a diameter override would change the body. */
  const bool legacy_properties = storage && storage->construction &&
                                 storage->construction->type == CU_HIST_SHEET_STONES;
  int fallback_index = 0;
  for (Object *object : objects.ensure_array_storage()) {
    if (!object) {
      continue;
    }
    const int index = integer(object->id, "stone_index", fallback_index++);
    if (index < 0 || index >= p.count) {
      continue;
    }
    auto &gem = gems[index];
    gem.exists = true;
    gem.loc = float3(object->loc);
    float3 nominal(0);
    const bool has_position = property(object->id, "seat_x", nominal.x, legacy_properties) &&
                              property(object->id, "seat_y", nominal.y, legacy_properties) &&
                              property(object->id, "seat_z", nominal.z, legacy_properties);
    gem.manual = has_position && math::distance(gem.loc, nominal) > 1.0e-3f;
    float nominal_diameter = 0;
    const bool has_diameter = property(
        object->id, "stone_diameter", gem.diameter, legacy_properties);
    const bool has_nominal = property(
        object->id, "stone_nominal", nominal_diameter, legacy_properties);
    gem.own_diameter = has_diameter && has_nominal &&
                       std::abs(gem.diameter - nominal_diameter) > 1.0e-4f;
  }
  Vector<StoneSeat> seats;
  Vector<int> bodies, stones;
  const int step = sheet_node::node_step(params.node());
  const bool ok = sheet_node::run_on_copy(
      params,
      geometry,
      sheet_node::node_key(params),
      [&](Curve &curve,
          const float4x4 &world,
          std::string &error,
          const sheet_node::BodySelection &,
          int index) {
        if (!path || p.diameter <= 0 || p.depth <= 0) {
          error = "Stones needs one evaluated path, a positive diameter and depth";
          return false;
        }
        sheet_op::Body body{&curve, world};
        sheet_op::Context context;
        context.in_node = context.replaying = true;
        context.step_id = step;
        Vector<StoneSeat> row;
        const auto result = sheet_op::stones(body, path, p, gems, row, context);
        error = result.why;
        if (result.ok) {
          for (const int i : row.index_range()) {
            seats.append(row[i]);
            bodies.append(index);
            stones.append(i);
          }
        }
        return result.ok;
      },
      false);
  if (holder) {
    holder->data = nullptr;
    BKE_id_free(nullptr, holder);
  }
  if (legacy) {
    BKE_id_free(nullptr, legacy);
  }
  PointCloud *points = BKE_pointcloud_new_nomain(PointCloudType::Points, seats.size());
  auto attributes = points->attributes_for_write();
  auto body_ids = attributes.lookup_or_add_for_write_only_span<int>("sheet_body_index",
                                                                    bke::AttrDomain::Point);
  auto stone_ids = attributes.lookup_or_add_for_write_only_span<int>("sheet_stone_index",
                                                                     bke::AttrDomain::Point);
  auto diameters = attributes.lookup_or_add_for_write_only_span<float>("sheet_diameter",
                                                                       bke::AttrDomain::Point);
  auto drills = attributes.lookup_or_add_for_write_only_span<float3>("sheet_drill",
                                                                     bke::AttrDomain::Point);
  auto manual = attributes.lookup_or_add_for_write_only_span<bool>("sheet_manual",
                                                                   bke::AttrDomain::Point);
  auto seated = attributes.lookup_or_add_for_write_only_span<bool>("sheet_seated",
                                                                   bke::AttrDomain::Point);
  auto own_diameter = attributes.lookup_or_add_for_write_only_span<bool>("sheet_own_diameter",
                                                                         bke::AttrDomain::Point);
  auto turn = attributes.lookup_or_add_for_write_only_span<bool>("sheet_turn",
                                                                 bke::AttrDomain::Point);
  auto rotation = attributes.lookup_or_add_for_write_only_span<math::Quaternion>(
      "sheet_world_rotation", bke::AttrDomain::Point);
  auto positions = points->positions_for_write();
  const float4x4 to_tree = math::invert(sheet_node::tree_to_world(params));
  int seated_count = 0;
  for (const int i : seats.index_range()) {
    positions[i] = math::transform_point(to_tree, seats[i].loc);
    body_ids.span[i] = bodies[i];
    stone_ids.span[i] = stones[i];
    diameters.span[i] = seats[i].diameter;
    drills.span[i] = seats[i].drill;
    manual.span[i] = seats[i].manual;
    seated.span[i] = seats[i].seated;
    own_diameter.span[i] = seats[i].own_diameter;
    turn.span[i] = seats[i].turn;
    rotation.span[i] = math::Quaternion(seats[i].quat);
    seated_count += seats[i].seated;
  }
  const auto *sheet = geometry.get_component<bke::SheetComponent>();
  Vector<Vector<int>> paths;
  for (const int body : bodies) {
    paths.append(sheet->path(body));
  }
  sheet_node::write_paths(attributes, bke::AttrDomain::Point, paths);
  for (int token = 0; token < 2; token++) {
    for (int high = 0; high < 2; high++) {
      auto writer = attributes.lookup_or_add_for_write_only_span<int>(
          std::string(token ? "sheet_occurrence" : "sheet_owner") + (high ? "_high" : "_low"),
          bke::AttrDomain::Point);
      for (const int i : seats.index_range()) {
        const auto &identity = sheet->identity(bodies[i]);
        const uint64_t value = token ? identity.occurrence : identity.owner;
        writer.span[i] = int32_t(uint32_t(value >> (32 * high)));
      }
      writer.finish();
    }
  }
  body_ids.finish();
  stone_ids.finish();
  diameters.finish();
  drills.finish();
  manual.finish();
  seated.finish();
  own_diameter.finish();
  turn.finish();
  rotation.finish();
  const int failed = seats.size() - seated_count;
  if (failed) {
    auto &output = geometry.get_component_for_write<bke::SheetComponent>();
    for (const int index : IndexRange(output.bodies_num())) {
      int failures = 0;
      for (const int i : seats.index_range()) {
        failures += bodies[i] == index && !seats[i].seated;
      }
      if (failures) {
        auto status = output.status(index);
        status.success = false;
        status.error = std::to_string(failures) + " stone seats did not cut the body";
        output.set_status(index, std::move(status));
      }
    }
  }
  if (failed) {
    params.error_message_add(NodeWarningType::Warning,
                             std::to_string(failed) + " stone seats did not cut the body");
  }
  params.set_output("Seats"_ustr, GeometrySet::from_pointcloud(points));
  params.set_output("Seat Count"_ustr, int(seats.size()));
  params.set_output("Seated Count"_ustr, seated_count);
  params.set_output("Failed Count"_ustr, failed);
  params.set_output("Success"_ustr, ok && failed == 0);
  params.set_output("Sheet"_ustr, std::move(geometry));
}

static void node_register()
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, "GeometryNodeSheetStones"_ustr);
  ntype.ui_name = "Sheet Stones";
  ntype.ui_description = "Drill rows per body and pass live stone seats to jewelry features";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  sheet_node::node_type_sheet_storage(ntype);
  ntype.geometry_node_execute = node_exec;
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_sheet_stones_cc
