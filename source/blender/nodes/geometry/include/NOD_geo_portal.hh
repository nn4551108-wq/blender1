/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <optional>
#include <string>

#include "MEM_guardedalloc.h"

#include "BLI_string.hh"

#include "DNA_node_types.h"

#include "NOD_socket_items.hh"

namespace blender::nodes {

struct PortalItemsAccessor : public socket_items::SocketItemsAccessorDefaults {
  using ItemT = NodePortalItem;
  static StructRNA **item_srna;
  static constexpr StringRefNull node_idname = "NodePortalOutput";
  static constexpr bool has_type = true;
  static constexpr bool has_name = true;
  static constexpr bool has_vector_dimensions = true;
  struct operator_idnames {
    static constexpr StringRefNull add_item = "NODE_OT_portal_item_add";
    static constexpr StringRefNull remove_item = "NODE_OT_portal_item_remove";
    static constexpr StringRefNull move_item = "NODE_OT_portal_item_move";
  };
  struct ui_idnames {
    static constexpr StringRefNull list = "DATA_UL_portal_items";
  };
  struct rna_names {
    static constexpr StringRefNull items = "portal_items";
    static constexpr StringRefNull active_index = "active_index";
  };

  static socket_items::SocketItemsRef<NodePortalItem> get_items_from_node(bNode &node)
  {
    auto *storage = static_cast<NodePortalOutput *>(node.storage);
    return {&storage->items, &storage->items_num, &storage->active_index};
  }

  static void copy_item(const NodePortalItem &src, NodePortalItem &dst)
  {
    dst = src;
    dst.name = BLI_strdup_null(dst.name);
  }

  static void destruct_item(NodePortalItem *item)
  {
    MEM_SAFE_DELETE(item->name);
  }

  static void blend_write_item(BlendWriter *writer, const ItemT &item);
  static void blend_read_data_item(BlendDataReader *reader, ItemT &item);

  static eNodeSocketDatatype get_socket_type(const NodePortalItem &item)
  {
    return item.socket_type;
  }

  static char **get_name(NodePortalItem &item)
  {
    return &item.name;
  }

  static bool supports_socket_type(const eNodeSocketDatatype socket_type, const int ntree_type)
  {
    return bke::node_tree_type_supports_socket_type_static(ntree_type, socket_type);
  }

  static void init_with_socket_type_and_name(bNode &node,
                                             NodePortalItem &item,
                                             const eNodeSocketDatatype socket_type,
                                             const char *name,
                                             std::optional<int> dimensions = std::nullopt)
  {
    auto *storage = static_cast<NodePortalOutput *>(node.storage);
    item.socket_type = socket_type;
    item.vector_socket_dimensions = char(dimensions.value_or(3));
    item.identifier = storage->next_identifier++;
    socket_items::set_item_name_and_make_unique<PortalItemsAccessor>(node, item, name);
  }

  static std::string socket_identifier_for_item(const NodePortalItem &item)
  {
    return "Item_" + std::to_string(item.identifier);
  }
};

}  // namespace blender::nodes
