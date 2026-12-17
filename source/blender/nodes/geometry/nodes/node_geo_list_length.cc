/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "NOD_geometry_nodes_list.hh"
#include "NOD_rna_define.hh"
#include "NOD_socket.hh"
#include "NOD_socket_search_link.hh"

#include "RNA_enum_types.hh"

#include "node_geometry_util.hh"

namespace blender::nodes::node_geo_list_length_cc {

static void node_declare(NodeDeclarationBuilder &b)
{
  b.add_input<decl::Dynamic>("List"_ustr).structure_type(StructureType::List).hide_value();
  b.add_output<decl::Int>("Length"_ustr);
}

static void node_geo_exec(GeoNodeExecParams params)
{
  auto list = params.extract_input<GListPtr>("List"_ustr);
  if (!list) {
    params.set_default_remaining_outputs();
    return;
  }
  params.set_output("Length"_ustr, int(list->size()));
}

static void node_rna(StructRNA *srna)
{
  RNA_def_node_enum(srna,
                    "data_type",
                    "Data Type",
                    "",
                    rna_enum_node_socket_data_type_items,
                    NOD_inline_enum_accessors(custom1),
                    SOCK_GEOMETRY,
                    [](bContext * /*C*/,
                       PointerRNA *ptr,
                       PropertyRNA * /*prop*/,
                       Vector<EnumPropertyItem> &r_items) -> Span<EnumPropertyItem> {
                      const bNodeTree &ntree = *reinterpret_cast<bNodeTree *>(ptr->owner_id);
                      bke::bNodeTreeType *ntree_type = ntree.typeinfo;
                      return enum_items_filter(
                          rna_enum_node_socket_data_type_items,
                          [&](const EnumPropertyItem &item) -> bool {
                            bke::bNodeSocketType *socket_type = bke::node_socket_type_find_static(
                                item.value);
                            return ntree_type->valid_socket_type(ntree_type, socket_type);
                          },
                          r_items);
                    })
      .deprecated("Replaced by dynamic type", 504, 600);
}

static void node_register()
{
  static bke::bNodeType ntype;
  geo_node_type_base(&ntype, "GeometryNodeListLength"_ustr);
  ntype.ui_name = "List Length";
  ntype.ui_description = "Count how many items are in a given list";
  ntype.nclass = NODE_CLASS_CONVERTER;
  ntype.geometry_node_execute = node_geo_exec;
  ntype.declare = node_declare;
  bke::node_register_type(ntype);
  node_rna(ntype.rna_ext.srna);
}
NOD_REGISTER_NODE(node_register)

}  // namespace blender::nodes::node_geo_list_length_cc
