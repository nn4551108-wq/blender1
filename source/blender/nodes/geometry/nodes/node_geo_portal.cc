/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <optional>

#include "MEM_guardedalloc.h"

#include "BLI_string.hh"
#include "BLI_string_utf8.hh"

#include "BLT_translation.hh"

#include "BKE_node.hh"
#include "BKE_node_legacy_types.hh"
#include "BKE_node_runtime.hh"

#include "BLO_read_write.hh"

#include "NOD_geo_portal.hh"
#include "NOD_node_declaration.hh"
#include "NOD_socket_declarations.hh"
#include "NOD_socket_items_blend.hh"
#include "NOD_socket_items_ops.hh"
#include "NOD_socket_items_ui.hh"
#include "NOD_socket_search_link.hh"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include "UI_interface_layout.hh"

#include "node_geometry_util.hh"
#include "shader/node_shader_util.hh"

namespace blender {

namespace nodes::node_geo_portal_cc {

static bNode *find_portal_output_node(bNodeTree &tree, bNode &node)
{
  if (node.type_legacy == NODE_PORTAL_OUTPUT) {
    return &node;
  }
  const auto &storage = *static_cast<NodePortalInput *>(node.storage);
  bNode *output_node = tree.node_by_id(storage.output_node_id);
  if (output_node == nullptr || output_node->type_legacy != NODE_PORTAL_OUTPUT) {
    return nullptr;
  }
  return output_node;
}

static void node_label(const bNodeTree * /*ntree*/, const bNode * /*node*/, MutableCStr label)
{
  STRNCPY_UTF8(label, CTX_IFACE_(BLT_I18NCONTEXT_ID_NODETREE, "Portal"));
}

static void portal_item_socket_declaration_post(
    BaseSocketDeclarationBuilder &decl,
    const bNodeTree &tree,
    const NodePortalItem &item)
{
  decl.structure_type(StructureType::Dynamic)
      .socket_name_ptr(&tree.id, *PortalItemsAccessor::item_srna, &item, "name");
}

static void node_layout_ex(ui::Layout &layout, bContext *C, PointerRNA *current_node_ptr)
{
  bNodeTree &ntree = *reinterpret_cast<bNodeTree *>(current_node_ptr->owner_id);
  bNode &current_node = *current_node_ptr->data_as<bNode>();

  bNode *output_node = find_portal_output_node(ntree, current_node);
  if (output_node == nullptr) {
    return;
  }
  if (ui::Layout *panel = layout.panel(C, "portal_items", false, IFACE_("Portal Items"))) {
    socket_items::ui::draw_items_list_with_operators<PortalItemsAccessor>(
        C, panel, ntree, *output_node);
    socket_items::ui::draw_active_item_props<PortalItemsAccessor>(
        ntree, *output_node, [&](PointerRNA *item_ptr) {
          panel->use_property_split_set(true);
          panel->use_property_decorate_set(false);
          panel->prop(item_ptr, "socket_type", UI_ITEM_NONE, std::nullopt, ICON_NONE);
          if (RNA_enum_get(item_ptr, "socket_type") == SOCK_VECTOR) {
            panel->prop(
                item_ptr, "vector_socket_dimensions", UI_ITEM_NONE, std::nullopt, ICON_NONE);
          }
        });
  }
}

static void node_gather_link_searches(GatherLinkSearchOpParams &params)
{
  const bNodeSocket &other_socket = params.other_socket();
  if (!PortalItemsAccessor::supports_socket_type(other_socket.type, params.node_tree().type)) {
    return;
  }
  params.add_item_full_name(IFACE_("Portal"), [](LinkSearchOpParams &params) {
    bNode &input_node = params.add_node("NodePortalInput"_ustr);
    bNode &output_node = params.add_node("NodePortalOutput"_ustr);
    output_node.location[0] = 300.0f;

    auto &input_storage = *static_cast<NodePortalInput *>(input_node.storage);
    input_storage.output_node_id = output_node.identifier;
    socket_items::clear<PortalItemsAccessor>(output_node);

    const eNodeSocketDatatype socket_type = params.socket.type;
    const NodePortalItem *item = nullptr;
    if (socket_type == SOCK_VECTOR) {
      item = socket_items::add_item_with_socket_type_and_name<PortalItemsAccessor>(
          params.node_tree,
          output_node,
          socket_type,
          params.socket.name,
          params.socket.default_value_typed<bNodeSocketValueVector>()->dimensions);
    }
    else {
      item = socket_items::add_item_with_socket_type_and_name<PortalItemsAccessor>(
          params.node_tree, output_node, socket_type, params.socket.name);
    }

    nodes::update_node_declaration_and_sockets(params.node_tree, input_node);
    nodes::update_node_declaration_and_sockets(params.node_tree, output_node);

    bNode &connect_node = params.socket.in_out == SOCK_IN ? output_node : input_node;
    params.connect_available_socket_by_identifier(
        connect_node, UString(PortalItemsAccessor::socket_identifier_for_item(*item)));
  });
}

namespace input_node {

NODE_STORAGE_FUNCS(NodePortalInput);

static void node_declare(NodeDeclarationBuilder &b)
{
  const bNode *node = b.node_or_null();
  const bNodeTree *tree = b.tree_or_null();
  if (node && tree) {
    const NodePortalInput &storage = node_storage(*node);
    if (const bNode *output_node = tree->node_by_id(storage.output_node_id)) {
      if (output_node->type_legacy == NODE_PORTAL_OUTPUT) {
        const auto &output_storage = *static_cast<const NodePortalOutput *>(output_node->storage);
        for (const int i : IndexRange(output_storage.items_num)) {
          const NodePortalItem &item = output_storage.items[i];
          const UString name = item.name ? UString(item.name) : ""_ustr;
          const UString identifier(PortalItemsAccessor::socket_identifier_for_item(item));
          BaseSocketDeclarationBuilder *decl;
          if (item.socket_type == SOCK_VECTOR) {
            decl = &b.add_input<decl::Vector>(name, identifier)
                        .dimensions(item.vector_socket_dimensions)
                        .compositor_realization_mode(CompositorInputRealizationMode::None);
          }
          else {
            decl = &b.add_input(item.socket_type, name, identifier)
                        .compositor_realization_mode(CompositorInputRealizationMode::None);
          }
          portal_item_socket_declaration_post(*decl, *tree, item);
        }
      }
    }
  }
  b.add_input<decl::Extend>(""_ustr, "__extend__"_ustr)
      .structure_type(StructureType::Dynamic)
      .custom_draw(socket_items::ui::draw_extend_socket_fn<PortalItemsAccessor>());
}

static void node_init(bNodeTree * /*tree*/, bNode *node)
{
  NodePortalInput *data = MEM_new<NodePortalInput>(__func__);
  data->output_node_id = 0;
  node->storage = data;
}

static bool node_insert_link(bke::NodeInsertLinkParams &params)
{
  const bNode *output_node = params.ntree.node_by_id(node_storage(params.node).output_node_id);
  if (output_node == nullptr || output_node->type_legacy != NODE_PORTAL_OUTPUT) {
    return true;
  }
  return socket_items::try_add_item_via_any_extend_socket<PortalItemsAccessor>(
      params.ntree, params.node, *const_cast<bNode *>(output_node), params.link);
}

static void node_register()
{
  static bke::bNodeType ntype;
  common_node_type_base(&ntype, "NodePortalInput"_ustr, NODE_PORTAL_INPUT);
  ntype.ui_name = "Portal Input";
  ntype.ui_description = "Send data to a paired Portal Output node";
  ntype.enum_name_legacy = "PORTAL_INPUT";
  ntype.nclass = NODE_CLASS_INTERFACE;
  ntype.initfunc = node_init;
  ntype.labelfunc = node_label;
  ntype.declare = node_declare;
  ntype.gather_link_search_ops = nullptr;
  ntype.insert_link = node_insert_link;
  ntype.no_muting = true;
  ntype.draw_buttons_ex = node_layout_ex;
  bke::node_type_storage(ntype,
                         "NodePortalInput",
                         node_free_standard_storage<NodePortalInput>,
                         node_copy_standard_storage<NodePortalInput>);
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace input_node

namespace output_node {

NODE_STORAGE_FUNCS(NodePortalOutput);

static void node_declare(NodeDeclarationBuilder &b)
{
  const bNode *node = b.node_or_null();
  const bNodeTree *tree = b.tree_or_null();
  if (node && tree) {
    const NodePortalOutput &storage = node_storage(*node);
    for (const int i : IndexRange(storage.items_num)) {
      const NodePortalItem &item = storage.items[i];
      const UString name = item.name ? UString(item.name) : ""_ustr;
      const UString identifier(PortalItemsAccessor::socket_identifier_for_item(item));
      BaseSocketDeclarationBuilder *decl;
      if (item.socket_type == SOCK_VECTOR) {
        decl = &b.add_output<decl::Vector>(name, identifier).dimensions(
            item.vector_socket_dimensions);
      }
      else {
        decl = &b.add_output(item.socket_type, name, identifier);
      }
      portal_item_socket_declaration_post(*decl, *tree, item);
    }
  }
  b.add_output<decl::Extend>(""_ustr, "__extend__"_ustr)
      .structure_type(StructureType::Dynamic)
      .custom_draw(socket_items::ui::draw_extend_socket_fn<PortalItemsAccessor>());
}

static void node_init(bNodeTree *tree, bNode *node)
{
  NodePortalOutput *data = MEM_new<NodePortalOutput>(__func__);
  data->next_identifier = 0;
  if (tree->type == NTREE_GEOMETRY) {
    data->items = MEM_new_array<NodePortalItem>(1, __func__);
    data->items[0].name = BLI_strdup(DATA_("Geometry"));
    data->items[0].socket_type = SOCK_GEOMETRY;
    data->items[0].vector_socket_dimensions = 3;
    data->items[0].identifier = data->next_identifier++;
    data->items_num = 1;
  }
  node->storage = data;
}

static void node_free_storage(bNode *node)
{
  socket_items::destruct_array<PortalItemsAccessor>(*node);
  MEM_delete(static_cast<NodePortalOutput *>(node->storage));
}

static void node_copy_storage(bNodeTree * /*dst_tree*/, bNode *dst_node, const bNode *src_node)
{
  const NodePortalOutput &src_storage = node_storage(*src_node);
  auto *dst_storage = MEM_new<NodePortalOutput>(__func__, dna::shallow_copy(src_storage));
  dst_node->storage = dst_storage;
  socket_items::copy_array<PortalItemsAccessor>(*src_node, *dst_node);
}

static bool node_insert_link(bke::NodeInsertLinkParams &params)
{
  return socket_items::try_add_item_via_any_extend_socket<PortalItemsAccessor>(
      params.ntree, params.node, params.node, params.link);
}

static void node_operators()
{
  socket_items::ops::make_common_operators<PortalItemsAccessor>();
}

static void node_blend_write(const bNodeTree & /*tree*/, const bNode &node, BlendWriter &writer)
{
  socket_items::blend_write<PortalItemsAccessor>(&writer, node);
}

static void node_blend_read(bNodeTree & /*tree*/, bNode &node, BlendDataReader &reader)
{
  socket_items::blend_read_data<PortalItemsAccessor>(&reader, node);
}

static void node_register()
{
  static bke::bNodeType ntype;
  common_node_type_base(&ntype, "NodePortalOutput"_ustr, NODE_PORTAL_OUTPUT);
  ntype.ui_name = "Portal Output";
  ntype.ui_description = "Receive data from a paired Portal Input node";
  ntype.enum_name_legacy = "PORTAL_OUTPUT";
  ntype.nclass = NODE_CLASS_INTERFACE;
  ntype.initfunc = node_init;
  ntype.labelfunc = node_label;
  ntype.declare = node_declare;
  ntype.gather_link_search_ops = node_gather_link_searches;
  ntype.insert_link = node_insert_link;
  ntype.no_muting = true;
  ntype.register_operators = node_operators;
  ntype.draw_buttons_ex = node_layout_ex;
  ntype.blend_write_storage_content = node_blend_write;
  ntype.blend_data_read_storage_content = node_blend_read;
  bke::node_type_storage(ntype,
                         "NodePortalOutput",
                         node_free_storage,
                         node_copy_storage);
  bke::node_register_type(ntype);
}
NOD_REGISTER_NODE(node_register)

}  // namespace output_node

}  // namespace nodes::node_geo_portal_cc

namespace nodes {

StructRNA **PortalItemsAccessor::item_srna = &RNA_NodePortalItem;

void PortalItemsAccessor::blend_write_item(BlendWriter *writer, const ItemT &item)
{
  writer->write_string(item.name);
}

void PortalItemsAccessor::blend_read_data_item(BlendDataReader *reader, ItemT &item)
{
  BLO_read_string(reader, &item.name);
}

}  // namespace nodes

}  // namespace blender
