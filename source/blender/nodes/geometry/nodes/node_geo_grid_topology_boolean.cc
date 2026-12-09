/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_list.hh"
#include "BKE_volume_grid.hh"
#include "BKE_volume_openvdb.hh"

#include "NOD_geometry_nodes_values.hh"
#include "NOD_rna_define.hh"
#include "NOD_socket.hh"

#include "RNA_enum_types.hh"
#include "RNA_prototypes.hh"

#include "node_geometry_util.hh"

#ifdef WITH_OPENVDB
#  include <openvdb/tools/Prune.h>
#endif

namespace blender::nodes::node_geo_grid_topology_boolean {

enum class Operation {
  Intersect = 0,
  Union = 1,
  Difference = 2,
};

static const EnumPropertyItem operation_items[] = {
    {int(Operation::Intersect),
     "INTERSECT",
     0,
     N_("Intersect"),
     N_("Keep voxels and tiles that are active in all grids")},
    {int(Operation::Union),
     "UNION",
     0,
     N_("Union"),
     N_("Add voxels or tiles that are active in any grid")},
    {int(Operation::Difference),
     "DIFFERENCE",
     0,
     N_("Difference"),
     N_("Keep active voxels and tiles of the primary grid that are not active in secondary "
        "grids")},
    {0, nullptr, 0, nullptr, nullptr},
};

static void node_declare(NodeDeclarationBuilder &b)
{
  b.use_custom_socket_order();
  b.allow_any_socket_order();

  b.add_input<decl::Menu>("Operation"_ustr)
      .default_value(Operation::Intersect)
      .static_items(operation_items)
      .optional_label();

  b.add_input<decl::Dynamic>("Grid 1"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .hide_value()
      .structure_type(StructureType::Grid);
  b.add_output<decl::Dynamic>("Grid"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .hide_value()
      .structure_type(StructureType::Grid)
      .align_with_previous();

  b.add_input<decl::Dynamic>("Grid 2"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .hide_value()
      .multi_input()
      .structure_type(StructureType::Grid);
}

static void node_rna(StructRNA *srna)
{
  PropertyRNA *prop = RNA_def_node_enum(srna,
                                        "data_type",
                                        "Data Type",
                                        "Node socket data type",
                                        rna_enum_node_socket_data_type_items,
                                        NOD_inline_enum_accessors(custom1),
                                        SOCK_FLOAT,
                                        grid_socket_type_items_filter_fn);
  RNA_def_property_deprecated(prop, "Replaced by dynamic type", 504, 600);
}

#ifdef WITH_OPENVDB
/** Topology can only be combined with grids of the same type. */
static std::optional<bke::GVolumeGrid> convert_grid(bke::GVolumeGrid grid,
                                                    const VolumeGridType dst_type)
{
  if (grid->grid_type() == dst_type) {
    return grid;
  }
  const std::optional<eNodeSocketDatatype> src_socket_type = bke::grid_type_to_socket_type(
      grid->grid_type());
  const std::optional<eNodeSocketDatatype> dst_socket_type = bke::grid_type_to_socket_type(
      dst_type);
  if (!src_socket_type || !dst_socket_type) {
    return std::nullopt;
  }
  std::optional<SocketValueVariant> converted = implicitly_convert_socket_value(
      *bke::node_socket_type_find_static(*src_socket_type),
      SocketValueVariant::from(std::move(grid)),
      *bke::node_socket_type_find_static(*dst_socket_type));
  if (!converted) {
    return std::nullopt;
  }
  return converted->extract<bke::GVolumeGrid>();
}
#endif

static void node_geo_exec(GeoNodeExecParams params)
{
#ifdef WITH_OPENVDB
  const Operation operation = params.extract_input<Operation>("Operation"_ustr);
  Vector<bke::GVolumeGrid> operands;
  if (auto grid = params.extract_input<bke::GVolumeGrid>("Grid 1"_ustr)) {
    operands.append(std::move(grid));
  }
  List<bke::GVolumeGrid> grids_list = params.extract_input<List<bke::GVolumeGrid>>("Grid 2"_ustr);
  for (bke::GVolumeGrid &grid : grids_list.ensure_span_for_write()) {
    if (grid) {
      operands.append(std::move(grid));
    }
  }

  if (operands.is_empty()) {
    params.set_default_remaining_outputs();
    return;
  }

  const VolumeGridType grid_type = operands.first()->grid_type();
  for (bke::GVolumeGrid &grid : operands.as_mutable_span().drop_front(1)) {
    std::optional<bke::GVolumeGrid> converted = convert_grid(std::move(grid), grid_type);
    if (!converted) {
      params.set_default_remaining_outputs();
      return;
    }
    grid = std::move(*converted);
  }

  bool success = true;
  BKE_volume_grid_type_to_static_type(
      grid_type, [&]<std::derived_from<openvdb::GridBase> GridType>() {
        if constexpr (std::is_same_v<GridType, openvdb::BoolGrid> ||
                      std::is_same_v<GridType, openvdb::FloatGrid> ||
                      std::is_same_v<GridType, openvdb::Int32Grid> ||
                      std::is_same_v<GridType, openvdb::Vec3fGrid>)
        {
          bke::VolumeTreeAccessToken result_token;
          GridType &result_grid = static_cast<GridType &>(
              operands.first().get_for_write().grid_for_write(result_token));
          const openvdb::math::Transform &transform = result_grid.transform();

          for (bke::GVolumeGrid &volume_grid : operands.as_mutable_span().drop_front(1)) {
            bke::VolumeTreeAccessToken operand_token;
            const GridType &operand_grid = static_cast<const GridType &>(
                volume_grid.get().grid(operand_token));
            if (operand_grid.transform() != transform) {
              params.error_message_add(NodeWarningType::Warning,
                                       TIP_("Mismatched grid operand transforms"));
            }
            try {
              switch (operation) {
                case Operation::Intersect:
                  result_grid.tree().topologyIntersection(operand_grid.tree());
                  openvdb::tools::pruneInactive(result_grid.tree());
                  break;
                case Operation::Union:
                  result_grid.tree().topologyUnion(operand_grid.tree());
                  break;
                case Operation::Difference:
                  result_grid.tree().topologyDifference(operand_grid.tree());
                  openvdb::tools::pruneInactive(result_grid.tree());
                  break;
              }
            }
            catch (const openvdb::ValueError & /*ex*/) {
              /* May happen if a grid is empty. */
              success = false;
              return;
            }
          }
          operands.first()->tag_tree_modified();
        }
      });

  if (!success) {
    params.set_default_remaining_outputs();
    return;
  }
  params.set_output("Grid"_ustr, std::move(operands.first()));
#else
  node_geo_exec_with_missing_openvdb(params);
#endif
}

static void node_register()
{
  static blender::bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeGridTopologyBoolean"_ustr);
  ntype.ui_name = "Grid Topology Boolean";
  ntype.ui_description = "Combine the topology of multiple grids";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.default_width = bke::NodeWidth::_180;
  ntype.geometry_node_execute = node_geo_exec;
  blender::bke::node_register_type(ntype);

  node_rna(ntype.rna_ext.srna);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_grid_topology_boolean
