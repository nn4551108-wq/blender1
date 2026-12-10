/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup nodes
 *
 * The dimensions the Sketch node sets (GN9 of memo/geometry_nodes_port_plan.md): one input for
 * each named dimension of the sketch in its list.
 */

#include <string>

#include "DNA_node_types.h"

#include "NOD_socket_items.hh"

struct Main;
struct ReportList;

namespace blender {
struct Object;
}

namespace blender::nodes {

struct SketchDimensionItemsAccessor : public socket_items::SocketItemsAccessorDefaults {
  using ItemT = NodeGeometrySketchDimension;
  static StructRNA **item_srna;
  static int node_type;
  static constexpr StringRefNull node_idname = "GeometryNodeSketch";
  static constexpr bool has_type = false;
  static constexpr bool has_name = true;
  struct operator_idnames {
    static constexpr StringRefNull add_item = "NODE_OT_sketch_dimension_item_add";
    static constexpr StringRefNull remove_item = "NODE_OT_sketch_dimension_item_remove";
    static constexpr StringRefNull move_item = "NODE_OT_sketch_dimension_item_move";
  };
  struct ui_idnames {
    static constexpr StringRefNull list = "NODE_UL_sketch_dimension_items";
  };
  struct rna_names {
    static constexpr StringRefNull items = "dimension_items";
    static constexpr StringRefNull active_index = "active_index";
  };

  static socket_items::SocketItemsRef<NodeGeometrySketchDimension> get_items_from_node(
      bNode &node)
  {
    auto *storage = static_cast<NodeGeometrySketch *>(node.storage);
    return {&storage->items, &storage->items_num, &storage->active_index};
  }

  static void copy_item(const NodeGeometrySketchDimension &src, NodeGeometrySketchDimension &dst)
  {
    dst = src;
    dst.name = BLI_strdup_null(dst.name);
  }

  static void destruct_item(NodeGeometrySketchDimension *item)
  {
    MEM_SAFE_DELETE(item->name);
  }

  static void blend_write_item(BlendWriter *writer, const ItemT &item);
  static void blend_read_data_item(BlendDataReader *reader, ItemT &item);

  static char **get_name(NodeGeometrySketchDimension &item)
  {
    return &item.name;
  }

  static void init_with_name(bNode &node, NodeGeometrySketchDimension &item, const char *name)
  {
    auto *storage = static_cast<NodeGeometrySketch *>(node.storage);
    item.identifier = storage->next_identifier++;
    item.kind = NODE_GEO_SKETCH_DIMENSION_LENGTH;
    item.constraint = -1;
    socket_items::set_item_name_and_make_unique<SketchDimensionItemsAccessor>(node, item, name);
  }

  static std::string socket_identifier_for_item(const NodeGeometrySketchDimension &item)
  {
    return "Dimension_" + std::to_string(item.identifier);
  }
};

/**
 * Match the list of `node` with the named dimensions of its sketch object: an item whose name is
 * gone follows its dimension when that was renamed, else it goes; a driving dimension with a name
 * not in the list is added, its input starting at the sketch's value. False, with why in
 * `r_message`, when the node has no sketch object set. `r_message` says what changed otherwise.
 */
bool sketch_node_sync(bNodeTree &tree, bNode &node, std::string &r_message);

/**
 * Write the values of the inputs of `node` into its sketch object and solve it there: an input not
 * linked gives its own value; one linked to the group input, the value on the modifier of
 * `owner` that runs the tree (skipped without one); any other link is skipped. A dimension
 * written loses its expression. False, with why in `r_message`, when nothing could be written or
 * the sketch does not solve with the values (it is then left as it was).
 */
bool sketch_node_write_back(Main &bmain,
                            bNodeTree &tree,
                            bNode &node,
                            const Object *owner,
                            std::string &r_message);

}  // namespace blender::nodes
