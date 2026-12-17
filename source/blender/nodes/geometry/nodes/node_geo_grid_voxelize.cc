/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_volume_grid.hh"
#include "BKE_volume_grid_process.hh"

#include "NOD_rna_define.hh"
#include "NOD_socket.hh"

#include "RNA_enum_types.hh"

#include "node_geometry_util.hh"

namespace blender::nodes::node_geo_grid_voxelize_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.use_custom_socket_order();
  b.allow_any_socket_order();
  b.add_input<decl::Dynamic>("Grid"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .hide_value()
      .structure_type(StructureType::Grid);
  b.add_output<decl::Dynamic>("Grid"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .structure_type(StructureType::Grid)
      .align_with_previous();
}

static void node_geo_exec(GeoNodeExecParams params)
{
#ifdef WITH_OPENVDB
  bke::GVolumeGrid grid = params.extract_input<bke::GVolumeGrid>("Grid"_ustr);
  if (!grid) {
    params.set_default_remaining_outputs();
    return;
  }
  bke::VolumeTreeAccessToken tree_token;
  openvdb::GridBase &vdb_grid = grid.get_for_write().grid_for_write(tree_token);
  bke::volume_grid::to_typed_grid(vdb_grid,
                                  [&](auto &grid) { grid.tree().voxelizeActiveTiles(); });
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
  geo_node_type_base(&ntype, "GeometryNodeGridVoxelize"_ustr);
  ntype.ui_name = "Voxelize Grid";
  ntype.ui_description =
      "Remove sparseness from a volume grid by making the active tiles into voxels";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);
  node_rna(ntype.rna_ext.srna);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_grid_voxelize_cc
