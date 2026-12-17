/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "node_geometry_util.hh"

#include "BLI_math_matrix.hh"

#include "BKE_attribute_math.hh"
#include "BKE_volume_grid.hh"
#include "BKE_volume_openvdb.hh"

#include "NOD_rna_define.hh"
#include "NOD_socket.hh"

#include "RNA_enum_types.hh"

namespace blender::nodes::node_geo_grid_info_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Dynamic>("Grid"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .hide_value()
      .structure_type(StructureType::Grid);
  b.add_output<decl::Matrix>("Transform"_ustr)
      .description("Transform from grid index space to object space");
  b.add_output<decl::Dynamic>("Background Value"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .description("Default value outside of grid voxels");
}

static void node_geo_exec(GeoNodeExecParams params)
{
#ifdef WITH_OPENVDB
  const auto grid = params.extract_input<bke::GVolumeGrid>("Grid"_ustr);
  if (!grid) {
    params.set_default_remaining_outputs();
    return;
  }

  bke::VolumeTreeAccessToken tree_token;
  const std::shared_ptr<const openvdb::GridBase> vdb_grid = grid->grid_ptr(tree_token);
  params.set_output("Transform"_ustr, BKE_volume_transform_to_blender(vdb_grid->transform()));

  const CPPType *cpp_type = grid->cpp_type();
  if (!cpp_type) {
    params.set_default_remaining_outputs();
    return;
  }
  bke::attribute_math::to_static_type(*cpp_type, [&]<typename ValueT>() {
    using type_traits = typename bke::VolumeGridTraits<ValueT>;
    using TreeType = typename type_traits::TreeType;

    if constexpr (!std::is_same_v<TreeType, void>) {
      using GridType = openvdb::Grid<TreeType>;
      const std::shared_ptr<const GridType> vdb_typed_grid = openvdb::GridBase::grid<GridType>(
          vdb_grid);
      params.set_output("Background Value"_ustr,
                        type_traits::to_blender(vdb_typed_grid->background()));
    }
  });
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

  geo_node_type_base(&ntype, "GeometryNodeGridInfo"_ustr);
  ntype.ui_name = "Grid Info";
  ntype.ui_description = "Retrieve information about a volume grid";
  ntype.nclass = NODE_CLASS_INPUT;
  ntype.geometry_node_execute = node_geo_exec;
  ntype.declare = node_declare;
  bke::node_register_type(ntype);

  node_rna(ntype.rna_ext.srna);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_grid_info_cc
