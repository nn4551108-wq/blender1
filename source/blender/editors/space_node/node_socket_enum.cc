/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <cmath>
#include <cstdlib>
#include <string>

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_enum_types.hh"
#include "RNA_prototypes.hh"

#include "NOD_socket_search_link.hh"

#include "BKE_context.hh"
#include "BKE_lib_id.hh"
#include "BKE_library.hh"
#include "BKE_main_invariants.hh"
#include "BKE_node.hh"
#include "BKE_node_runtime.hh"
#include "BKE_node_tree_update.hh"

#include "BLI_string.hh"

#include "node_intern.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "UI_interface_layout.hh"

namespace blender::ed::space_node {

static bool is_enum_socket_type(const int type)
{
  return ELEM(type, SOCK_STRING, SOCK_FLOAT, SOCK_INT, SOCK_BOOLEAN);
}

/* Empty if the socket has no enum items or its type can't be driven by them. */
static Span<nodes::SocketEnumItem> socket_enum_items(const bNodeSocket &sock)
{
  if (!is_enum_socket_type(sock.type) || !sock.default_value || !sock.runtime ||
      !sock.runtime->declaration)
  {
    return {};
  }
  return sock.runtime->declaration->enum_items;
}

/* Whether writing identifier to the socket would leave it with the value it already has. */
static bool choice_matches_socket(const bNodeSocket &sock, const std::string &identifier)
{
  switch (sock.type) {
    case SOCK_STRING: {
      const auto *value = static_cast<const bNodeSocketValueString *>(sock.default_value);
      return identifier == value->value;
    }
    case SOCK_FLOAT: {
      const auto *value = static_cast<const bNodeSocketValueFloat *>(sock.default_value);
      return std::fabs(std::strtof(identifier.c_str(), nullptr) - value->value) < 1e-6f;
    }
    case SOCK_INT: {
      const auto *value = static_cast<const bNodeSocketValueInt *>(sock.default_value);
      return std::strtol(identifier.c_str(), nullptr, 0) == value->value;
    }
    case SOCK_BOOLEAN: {
      const auto *value = static_cast<const bNodeSocketValueBoolean *>(sock.default_value);
      return (identifier == "true" || identifier == "1") == value->value;
    }
    default:
      return false;
  }
}

static void set_socket_from_choice(bNodeSocket &sock, const std::string &identifier)
{
  switch (sock.type) {
    case SOCK_STRING: {
      auto *value = static_cast<bNodeSocketValueString *>(sock.default_value);
      STRNCPY(value->value, identifier.c_str());
      break;
    }
    case SOCK_FLOAT: {
      auto *value = static_cast<bNodeSocketValueFloat *>(sock.default_value);
      value->value = std::strtof(identifier.c_str(), nullptr);
      break;
    }
    case SOCK_INT: {
      auto *value = static_cast<bNodeSocketValueInt *>(sock.default_value);
      value->value = static_cast<int>(std::strtol(identifier.c_str(), nullptr, 0));
      break;
    }
    case SOCK_BOOLEAN: {
      auto *value = static_cast<bNodeSocketValueBoolean *>(sock.default_value);
      value->value = (identifier == "true" || identifier == "1");
      break;
    }
    default:
      break;
  }
}

bool socket_enum_is_supported(const bNodeSocket &sock)
{
  return !socket_enum_items(sock).is_empty();
}

int socket_enum_current_index(const bNodeSocket &sock)
{
  const Span<nodes::SocketEnumItem> items = socket_enum_items(sock);
  for (const int i : items.index_range()) {
    if (choice_matches_socket(sock, items[i].identifier)) {
      return i;
    }
  }
  return -1;
}

const EnumPropertyItem enum_fallback[] = {
    {0, "NONE", 0, "None", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem *enum_set_itemf(bContext *C,
                                              PointerRNA * /*ptr*/,
                                              PropertyRNA * /*prop*/,
                                              bool *r_free)
{
  *r_free = false;
  if (!C) {
    return enum_fallback;
  }
  const PointerRNA sock_ptr = CTX_data_pointer_get_type(C, "active_socket", RNA_NodeSocket);
  const bNodeSocket *sock = static_cast<const bNodeSocket *>(sock_ptr.data);
  if (!sock) {
    return enum_fallback;
  }
  const Span<nodes::SocketEnumItem> socket_items = socket_enum_items(*sock);
  if (socket_items.is_empty()) {
    return enum_fallback;
  }

  EnumPropertyItem *items = nullptr;
  int totitem = 0;
  for (const int i : socket_items.index_range()) {
    EnumPropertyItem item{};
    item.value = i;
    item.identifier = socket_items[i].identifier.c_str();
    item.name = socket_items[i].name.c_str();
    item.description = "";
    RNA_enum_item_add(&items, &totitem, &item);
  }
  RNA_enum_item_end(&items, &totitem);
  *r_free = true;
  return items;
}

static wmOperatorStatus enum_set_exec(bContext *C, wmOperator *op)
{
  PointerRNA sock_ptr = CTX_data_pointer_get_type(C, "active_socket", RNA_NodeSocket);
  bNodeSocket *sock = static_cast<bNodeSocket *>(sock_ptr.data);
  if (!sock || !socket_enum_is_supported(*sock)) {
    return OPERATOR_CANCELLED;
  }
  if (!sock_ptr.owner_id || !ID_IS_EDITABLE(sock_ptr.owner_id) ||
      ID_IS_OVERRIDE_LIBRARY(sock_ptr.owner_id))
  {
    return OPERATOR_CANCELLED;
  }
  const Span<nodes::SocketEnumItem> items = socket_enum_items(*sock);

  /* "value" is an int enum whose value is the index into the items. */
  const int idx = RNA_enum_get(op->ptr, "value");
  if (!items.index_range().contains(idx)) {
    return OPERATOR_CANCELLED;
  }

  set_socket_from_choice(*sock, items[idx].identifier);

  /* Propagate the change */
  if (sock->runtime && sock->runtime->owner_node) {
    bNodeTree &ntree = sock->owner_tree();
    bNode &node = sock->owner_node();
    BKE_ntree_update_tag_node_property(&ntree, &node);
    Main *bmain = CTX_data_main(C);
    BKE_main_ensure_invariants(*bmain, ntree.id);
  }
  return OPERATOR_FINISHED;
}

void NODE_OT_socket_enum_set(wmOperatorType *ot)
{
  ot->name = "Set Socket Enum";
  ot->idname = "NODE_OT_socket_enum_set";
  ot->description = "Set a socket to one value of a socket enum";
  ot->exec = enum_set_exec;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  PropertyRNA *prop = RNA_def_enum(ot->srna,
                                   "value",
                                   rna_enum_dummy_DEFAULT_items,
                                   0,
                                   "Value",
                                   "Enum choice to write to the socket");
  RNA_def_property_enum_funcs_runtime(prop, nullptr, nullptr, enum_set_itemf, nullptr, nullptr);
  ot->prop = prop;
}

}  // namespace blender::ed::space_node
