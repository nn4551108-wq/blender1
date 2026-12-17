/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "node_geometry_util.hh"

#include "BKE_volume_grid_process.hh"

#include "NOD_rna_define.hh"
#include "NOD_socket.hh"

#include "RNA_enum_types.hh"

namespace blender::nodes::node_geo_set_grid_background {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.use_custom_socket_order();
  b.allow_any_socket_order();
  auto &grid = b.add_input<decl::Dynamic>("Grid"_ustr)
                   .supported_types(GRID_SOCKET_TYPES)
                   .hide_value()
                   .structure_type(StructureType::Grid)
                   .is_default_link_socket();
  b.add_output<decl::Dynamic>("Grid"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .structure_type(StructureType::Grid)
      .shares_dynamic_type_with({grid.index()})
      .align_with_previous();
  /* The value is converted to the type of the grid. */
  b.add_input<decl::Dynamic>("Background"_ustr).structure_type(StructureType::Single);
  b.add_input<decl::Bool>("Update Inactive"_ustr)
      .description("Override all values stored for inactive voxels as well");
}

static void node_geo_exec(GeoNodeExecParams params)
{
#ifdef WITH_OPENVDB
  bke::GVolumeGrid grid = params.extract_input<bke::GVolumeGrid>("Grid"_ustr);
  if (!grid) {
    params.set_default_remaining_outputs();
    return;
  }

  auto background_variant = params.extract_input<bke::SocketValueVariant>("Background"_ustr);
  background_variant.ensure_type(*grid->cpp_type());
  const GPointer background = background_variant.get();

  const bool update_inactive = params.get_input<bool>("Update Inactive"_ustr);

  bke::VolumeTreeAccessToken tree_token;
  openvdb::GridBase &grid_base = grid.get_for_write().grid_for_write(tree_token);
  bke::volume_grid::set_grid_background(grid_base, background);

  if (update_inactive) {
    bke::volume_grid::set_inactive_values(grid_base, background);
  }

  params.set_output("Grid"_ustr, std::move(grid));
#else
  node_geo_exec_with_missing_openvdb(params);
#endif
}

static void node_rna(StructRNA *srna)
{
  RNA_def_node_enum(srna,
                    "data_type",
                    "Data Type",
                    "Node socket data type",
                    rna_enum_node_socket_data_type_items,
                    NOD_inline_enum_accessors(custom1),
                    SOCK_FLOAT,
                    grid_socket_type_items_filter_fn)
      .deprecated("Replaced by dynamic type", 504, 600);
}

static void node_register()
{
  static bke::bNodeType ntype;

  geo_node_type_base(&ntype, "GeometryNodeSetGridBackground"_ustr);
  ntype.ui_name = "Set Grid Background";
  ntype.ui_description = "Set the background value used for inactive voxels and tiles";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.geometry_node_execute = node_geo_exec;
  ntype.declare = node_declare;
  ntype.default_width = bke::NodeWidth::_160;
  bke::node_register_type(ntype);

  node_rna(ntype.rna_ext.srna);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_set_grid_background
