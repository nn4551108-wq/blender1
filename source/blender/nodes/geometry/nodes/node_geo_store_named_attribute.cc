/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <atomic>

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "RNA_access.hh"
#include "RNA_enum_types.hh"

#include "BKE_attribute_legacy_convert.hh"
#include "BKE_grease_pencil.hh"
#include "BKE_instances.hh"
#include "BKE_mesh.hh"

#include "NOD_rna_define.hh"
#include "NOD_socket.hh"

#include "GEO_foreach_geometry.hh"

#include "node_geometry_util.hh"

#include <fmt/format.h>

namespace blender::nodes::node_geo_store_named_attribute_cc {

NODE_STORAGE_FUNCS(NodeGeometryStoreNamedAttribute)

static void node_declare(NodeDeclarationBuilder &b)
{
  b.use_custom_socket_order();
  b.allow_any_socket_order();
  b.add_default_layout();
  const bNode *node = b.node_or_null();

  b.add_input<decl::Geometry>("Geometry"_ustr)
      .description("Geometry to store a new attribute with the given name on");
  b.add_output<decl::Geometry>("Geometry"_ustr).propagate_all_geometry().align_with_previous();
  b.add_input<decl::Bool>("Selection"_ustr)
      .default_value(true)
      .hide_value()
      .evaluated_geometry_field();
  b.add_input<decl::String>("Name"_ustr).is_attribute_name().optional_label();

  const GeometryNodeAttributeType type = node ? node_storage(*node).attribute_type :
                                                GeometryNodeAttributeType::Dynamic;
  if (type == GeometryNodeAttributeType::Dynamic) {
    b.add_input<decl::Dynamic>("Value"_ustr)
        .supported_types(ATTRIBUTE_SOCKET_TYPES)
        .store_inferred_type()
        .evaluated_geometry_field();
  }
  else {
    b.add_input(*bke::attr_type_to_socket_type(bke::AttrType(type)), "Value"_ustr)
        .evaluated_geometry_field();
  }
}

static std::optional<GField> get_field_to_store(GeoNodeExecParams &params,
                                                const NodeGeometryStoreNamedAttribute &storage)
{
  SocketValueVariant value = params.extract_input<SocketValueVariant>("Value"_ustr);
  if (storage.attribute_type == GeometryNodeAttributeType::Dynamic) {
    return get_attribute_field_from_value(params, value);
  }
  const CPPType &type = bke::attribute_type_to_cpp_type(bke::AttrType(storage.attribute_type));
  return extract_field_switch_value(value, type);
}

static void node_layout(ui::Layout &layout, bContext * /*C*/, PointerRNA *ptr)
{
  layout.use_property_split_set(true);
  layout.use_property_decorate_set(false);
  layout.prop(ptr, "data_type", UI_ITEM_NONE, "", ICON_NONE);
  layout.prop(ptr, "domain", UI_ITEM_NONE, "", ICON_NONE);
}

static void node_init(bNodeTree * /*tree*/, bNode *node)
{
  node->storage = MEM_new<NodeGeometryStoreNamedAttribute>(__func__);
}

/* Need to tag the drawings because it's not handled by try_capture_field_on_geometry
 * automatically yet.*/
static void grease_pencil_add_missing_update_tags(const std::string &name,
                                                  GeometrySet &geometry_set)
{
  GreasePencil &grease_pencil = *geometry_set.get_grease_pencil_for_write();
  if (name == "fill_id") {
    for (GreasePencilDrawingBase *base : grease_pencil.drawings()) {
      if (base->type != GP_DRAWING) {
        continue;
      }
      bke::greasepencil::Drawing &drawing = reinterpret_cast<GreasePencilDrawing *>(base)->wrap();
      drawing.tag_fills_changed();
    }
  }
  else if (ELEM(name, "uv_rotation", "uv_translation", "uv_scale", "uv_shear")) {
    for (GreasePencilDrawingBase *base : grease_pencil.drawings()) {
      if (base->type != GP_DRAWING) {
        continue;
      }
      bke::greasepencil::Drawing &drawing = reinterpret_cast<GreasePencilDrawing *>(base)->wrap();
      drawing.tag_texture_matrices_changed();
    }
  }
}

static void node_geo_exec(GeoNodeExecParams params)
{
  GeometrySet geometry_set = params.extract_input<GeometrySet>("Geometry"_ustr);
  const std::string name = params.extract_input<std::string>("Name"_ustr);

  if (name.empty()) {
    params.set_output("Geometry"_ustr, std::move(geometry_set));
    return;
  }
  if (!bke::allow_procedural_attribute_access(name)) {
    params.error_message_add(NodeWarningType::Info, TIP_(bke::no_procedural_access_message));
    params.set_output("Geometry"_ustr, std::move(geometry_set));
    return;
  }
  if (bke::attribute_name_is_anonymous(name)) {
    params.error_message_add(NodeWarningType::Info,
                             TIP_("Anonymous attributes cannot be created here"));
    params.set_output("Geometry"_ustr, std::move(geometry_set));
    return;
  }

  params.used_named_attribute(name, NamedAttributeUsage::Write);

  const NodeGeometryStoreNamedAttribute &storage = node_storage(params.node());
  const std::optional<GField> field = get_field_to_store(params, storage);
  if (!field) {
    params.set_output("Geometry"_ustr, std::move(geometry_set));
    return;
  }
  const bke::AttrType data_type = bke::cpp_type_to_attribute_type(field->cpp_type());
  const AttrDomain domain = AttrDomain(storage.domain);

  const Field<bool> selection = params.extract_input<Field<bool>>("Selection"_ustr);

  std::atomic<bool> failure = false;

  /* Run on the instances component separately to only affect the top level of instances. */
  if (domain == AttrDomain::Instance) {
    if (geometry_set.has_instances()) {
      GeometryComponent &component = geometry_set.get_component_for_write(
          GeometryComponent::Type::Instance);

      if (name == "position" && data_type == bke::AttrType::Float3) {
        /* Special case for "position" which is no longer an attribute on instances. */
        bke::Instances &instances = *geometry_set.get_instances_for_write();
        bke::InstancesFieldContext context(instances);
        fn::FieldEvaluator evaluator{context, instances.instances_num()};
        evaluator.set_selection(selection);
        evaluator.add_with_destination(*field, bke::instance_position_varray_for_write(instances));
        evaluator.evaluate();
      }
      else {
        if (!bke::try_capture_field_on_geometry(component, name, domain, selection, *field)) {
          if (component.attribute_domain_size(domain) != 0) {
            failure.store(true);
          }
        }
      }
    }
  }
  else {
    geometry::foreach_real_geometry(geometry_set, [&](GeometrySet &geometry_set) {
      for (const GeometryComponent::Type type : {GeometryComponent::Type::Mesh,
                                                 GeometryComponent::Type::PointCloud,
                                                 GeometryComponent::Type::Curve,
                                                 GeometryComponent::Type::GreasePencil})
      {
        if (geometry_set.has(type)) {
          GeometryComponent &component = geometry_set.get_component_for_write(type);
          if (bke::try_capture_field_on_geometry(component, name, domain, selection, *field)) {
            if (component.type() == GeometryComponent::Type::Mesh) {
              Mesh &mesh = *geometry_set.get_mesh_for_write();
              bke::mesh_ensure_default_color_attribute_on_add(mesh, name, domain, data_type);
              bke::mesh_ensure_default_uv_attribute_on_add(mesh, name, domain, data_type);
            }
            if (component.type() == GeometryComponent::Type::GreasePencil) {
              grease_pencil_add_missing_update_tags(name, geometry_set);
            }
          }
          else if (component.attribute_domain_size(domain) != 0) {
            failure.store(true);
          }
        }
      }
    });
  }

  if (failure) {
    const char *domain_name = nullptr;
    RNA_enum_name_from_value(rna_enum_attribute_domain_items, int(domain), &domain_name);
    const char *type_name = nullptr;
    RNA_enum_name_from_value(rna_enum_attrtype_items, int(data_type), &type_name);
    const std::string message = fmt::format(
        fmt::runtime(
            RPT_("Failed to write to attribute \"{}\" with domain \"{}\" and type \"{}\"")),
        name,
        RPT_(domain_name),
        RPT_(type_name));
    params.error_message_add(NodeWarningType::Warning, message);
  }

  params.set_output("Geometry"_ustr, std::move(geometry_set));
}

static void node_rna(StructRNA *srna)
{
  RNA_def_node_enum(srna,
                    "data_type",
                    "Data Type",
                    "Type of data stored in attribute",
                    rna_enum_geometry_nodes_attribute_type_items,
                    NOD_storage_enum_accessors(attribute_type),
                    int(GeometryNodeAttributeType::Dynamic));

  RNA_def_node_enum(srna,
                    "domain",
                    "Domain",
                    "Which domain to store the data in",
                    rna_enum_attribute_domain_items,
                    NOD_storage_enum_accessors(domain),
                    int(AttrDomain::Point));
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(
      &ntype, "GeometryNodeStoreNamedAttribute"_ustr, GEO_NODE_STORE_NAMED_ATTRIBUTE);
  ntype.ui_name = "Store Named Attribute";
  ntype.ui_description =
      "Store the result of a field on a geometry as an attribute with the specified name";
  ntype.enum_name_legacy = "STORE_NAMED_ATTRIBUTE";
  ntype.nclass = NODE_CLASS_ATTRIBUTE;
  bke::node_type_storage(ntype,
                         "NodeGeometryStoreNamedAttribute",
                         node_free_standard_storage<NodeGeometryStoreNamedAttribute>,
                         node_copy_standard_storage<NodeGeometryStoreNamedAttribute>);
  ntype.initfunc = node_init;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  ntype.draw_buttons = node_layout;
  ntype.default_width = bke::NodeWidth::_160;
  bke::node_register_type(ntype);

  node_rna(ntype.rna_ext.srna);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_store_named_attribute_cc
