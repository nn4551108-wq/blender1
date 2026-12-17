/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <optional>

#include "BLI_string.hh"

#include "node_geometry_util.hh"
#include "node_util.hh"

#include "DNA_space_types.h"
#include "DNA_userdef_types.h"

#include "BKE_node.hh"
#include "BKE_type_conversions.hh"

#include "NOD_rna_define.hh"
#include "NOD_socket.hh"
#include "NOD_socket_search_link.hh"

#include "RNA_access.hh"
#include "RNA_enum_types.hh"

namespace blender {

namespace nodes {

bool check_tool_context_and_error(GeoNodeExecParams &params)
{
  if (!params.user_data()->call_data->operator_data) {
    params.error_message_add(NodeWarningType::Error, TIP_("Node must be run as tool"));
    params.set_default_remaining_outputs();
    return false;
  }
  return true;
}

void search_link_ops_for_tool_node(GatherLinkSearchOpParams &params)
{
  if (params.space_node().node_tree_sub_type == SNODE_GEOMETRY_TOOL) {
    search_link_ops_for_basic_node(params);
  }
}

void node_geo_sdf_grid_error_not_levelset(GeoNodeExecParams &params)
{
  params.error_message_add(
      NodeWarningType::Error,
      "Input grid is not a valid level set. Use a signed distance field grid as input");
  params.set_default_remaining_outputs();
}

namespace enums {

Span<EnumPropertyItem> attribute_type_type_with_socket_fn(bContext * /*C*/,
                                                          PointerRNA * /*ptr*/,
                                                          PropertyRNA * /*prop*/,
                                                          Vector<EnumPropertyItem> &r_items)
{
  return enum_items_filter(
      rna_enum_attribute_type_items,
      [](const EnumPropertyItem &item) -> bool {
        return generic_attribute_type_supported(item) &&
               !ELEM(item.value, CD_PROP_INT8, CD_PROP_BYTE_COLOR, CD_PROP_FLOAT2, CD_PROP_FLOAT4);
      },
      r_items);
}

bool generic_attribute_type_supported(const EnumPropertyItem &item)
{
  return ELEM(item.value,
              CD_PROP_FLOAT,
              CD_PROP_FLOAT2,
              CD_PROP_FLOAT3,
              CD_PROP_FLOAT4,
              CD_PROP_COLOR,
              CD_PROP_BOOL,
              CD_PROP_INT8,
              CD_PROP_INT32,
              CD_PROP_BYTE_COLOR,
              CD_PROP_QUATERNION,
              CD_PROP_FLOAT4X4);
}

}  // namespace enums

Span<EnumPropertyItem> grid_data_type_socket_items_filter_fn(bContext * /*C*/,
                                                             PointerRNA * /*ptr*/,
                                                             PropertyRNA * /*prop*/,
                                                             Vector<EnumPropertyItem> &r_items)
{
  return enum_items_filter(
      rna_enum_volume_grid_data_type_items,
      [](const EnumPropertyItem &item) -> bool {
        return bke::grid_type_to_socket_type(VolumeGridType(item.value)).has_value();
      },
      r_items);
}

Span<EnumPropertyItem> grid_socket_type_items_filter_fn(bContext * /*C*/,
                                                        PointerRNA * /*ptr*/,
                                                        PropertyRNA * /*prop*/,
                                                        Vector<EnumPropertyItem> &r_items)
{
  return enum_items_filter(
      rna_enum_node_socket_data_type_items,
      [](const EnumPropertyItem &item) -> bool {
        return socket_type_supports_grids(eNodeSocketDatatype(item.value));
      },
      r_items);
}

void node_geo_exec_with_missing_openvdb(GeoNodeExecParams &params)
{
  params.set_default_remaining_outputs();
  params.error_message_add(NodeWarningType::Error,
                           TIP_("Disabled, Blender was compiled without OpenVDB"));
}

void node_geo_exec_with_too_old_openvdb(GeoNodeExecParams &params)
{
  params.set_default_remaining_outputs();
  params.error_message_add(NodeWarningType::Error, TIP_("Disabled, OpenVDB version is too old"));
}

const CPPType *get_field_switch_base_type(const Span<const SocketValueVariant *> values)
{
  const CPPType *base_type = nullptr;
  for (const SocketValueVariant *value : values) {
    const CPPType *value_type = value->base_type();
    if (!value_type) {
      continue;
    }
    if (!value->is_single() && !value->is_field()) {
      /* Lists and grids can't be switched by a field. */
      return nullptr;
    }
    if (!base_type) {
      base_type = value_type;
    }
  }
  if (!base_type) {
    return nullptr;
  }
  const std::optional<eNodeSocketDatatype> socket_type =
      bke::geo_nodes_base_cpp_type_to_socket_type(*base_type);
  if (!socket_type || !socket_type_supports_fields(*socket_type)) {
    return nullptr;
  }
  return base_type;
}

GField extract_field_switch_value(SocketValueVariant &value, const CPPType &base_type)
{
  if (value.base_type()) {
    GField field = value.extract<GField>();
    if (field.cpp_type() == base_type) {
      return field;
    }
    const bke::DataTypeConversions &conversions = bke::get_implicit_type_conversions();
    if (std::optional<GField> converted = conversions.try_convert(std::move(field), base_type)) {
      return std::move(*converted);
    }
  }
  return GField::from_constant(base_type, base_type.default_value());
}

std::optional<GField> get_attribute_field_from_value(GeoNodeExecParams &params,
                                                     SocketValueVariant &value)
{
  const CPPType *type = value.base_type();
  if (!type) {
    return std::nullopt;
  }
  const std::optional<eNodeSocketDatatype> socket_type =
      bke::geo_nodes_base_cpp_type_to_socket_type(*type);
  if (!socket_type || !socket_type_supports_attributes(*socket_type)) {
    params.error_message_add(NodeWarningType::Error,
                             "Socket type cannot be stored as an attribute");
    return std::nullopt;
  }
  return value.extract<GField>();
}

}  // namespace nodes

bool geo_node_poll_default(const bke::bNodeType * /*ntype*/,
                           const bNodeTree *ntree,
                           const char **r_disabled_hint)
{
  if (!STREQ(ntree->idname, "GeometryNodeTree")) {
    *r_disabled_hint = RPT_("Not a geometry node tree");
    return false;
  }
  return true;
}

void geo_node_type_base(bke::bNodeType *ntype,
                        UString idname,
                        const std::optional<int16_t> legacy_type)
{
  bke::node_type_base(*ntype, idname, legacy_type);
  ntype->poll = geo_node_poll_default;
  ntype->insert_link = node_insert_link_default;
  ntype->gather_link_search_ops = nodes::search_link_ops_for_basic_node;
}

static bool geo_cmp_node_poll_default(const bke::bNodeType * /*ntype*/,
                                      const bNodeTree *ntree,
                                      const char **r_disabled_hint)
{
  if (!STR_ELEM(ntree->idname, "GeometryNodeTree", "CompositorNodeTree")) {
    *r_disabled_hint = RPT_("Not a geometry or compositor node tree");
    return false;
  }
  return true;
}

void geo_cmp_node_type_base(bke::bNodeType *ntype,
                            UString idname,
                            const std::optional<int16_t> legacy_type)
{
  bke::node_type_base(*ntype, idname, legacy_type);
  ntype->poll = geo_cmp_node_poll_default;
  ntype->insert_link = node_insert_link_default;
  ntype->gather_link_search_ops = nodes::search_link_ops_for_basic_node;
}

}  // namespace blender
