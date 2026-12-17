/* SPDX-FileCopyrightText: 2023 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "node_geometry_util.hh"

#include "BKE_volume.hh"
#include "BKE_volume_grid.hh"

#include "BLT_translation.hh"

#include "RNA_enum_types.hh"

#include "NOD_rna_define.hh"
#include "NOD_socket.hh"

namespace blender::nodes::node_geo_get_named_grid_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Geometry>("Volume"_ustr).description("Volume to take a named grid out of");
  b.add_input<decl::String>("Name"_ustr).optional_label().is_volume_grid_name();
  b.add_input<decl::Bool>("Remove"_ustr)
      .default_value(true)
      .translation_context(BLT_I18NCONTEXT_OPERATOR_DEFAULT);

  b.add_output<decl::Geometry>("Volume"_ustr);

  b.add_output<decl::Dynamic>("Grid"_ustr)
      .supported_types(GRID_SOCKET_TYPES)
      .structure_type(StructureType::Grid);
}

#ifdef WITH_OPENVDB
static std::optional<bke::GVolumeGrid> try_get_named_grid(Volume &volume,
                                                          const StringRef grid_name,
                                                          const bool remove_grid)
{
  const bke::VolumeGridData *grid = BKE_volume_grid_find(&volume, grid_name);
  if (!grid) {
    return std::nullopt;
  }
  if (!bke::grid_type_to_socket_type(grid->grid_type())) {
    return std::nullopt;
  }
  /* Increment user count before removing from volume. */
  grid->add_user();
  if (remove_grid) {
    BKE_volume_grid_remove(&volume, grid);
  }
  return bke::GVolumeGrid(grid);
}
#endif

static void node_geo_exec(GeoNodeExecParams params)
{
#ifdef WITH_OPENVDB
  GeometrySet geometry_set = params.extract_input<GeometrySet>("Volume"_ustr);
  const std::string grid_name = params.extract_input<std::string>("Name"_ustr);
  const bool remove_grid = params.extract_input<bool>("Remove"_ustr);

  if (Volume *volume = geometry_set.get_volume_for_write()) {
    if (std::optional<bke::GVolumeGrid> grid = try_get_named_grid(*volume, grid_name, remove_grid))
    {
      params.set_output("Grid"_ustr, std::move(*grid));
      params.set_output("Volume"_ustr, std::move(geometry_set));
      return;
    }
  }
  if (!grid_name.empty()) {
    params.error_message_add(NodeWarningType::Warning,
                             "No supported grid found with the given name");
  }
  params.set_output("Volume"_ustr, std::move(geometry_set));
  params.set_default_remaining_outputs();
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

  geo_node_type_base(&ntype, "GeometryNodeGetNamedGrid"_ustr, GEO_NODE_GET_NAMED_GRID);
  ntype.ui_name = "Get Named Grid";
  ntype.ui_description = "Get volume grid from a volume geometry with the specified name";
  ntype.enum_name_legacy = "GET_NAMED_GRID";
  ntype.nclass = NODE_CLASS_GEOMETRY;
  ntype.declare = node_declare;
  ntype.geometry_node_execute = node_geo_exec;
  bke::node_register_type(ntype);

  node_rna(ntype.rna_ext.srna);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_get_named_grid_cc
