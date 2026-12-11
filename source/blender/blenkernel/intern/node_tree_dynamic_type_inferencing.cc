/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>

#include <fmt/format.h>

#include "BLI_array.hh"
#include "BLI_disjoint_set.hh"
#include "BLI_function_ref.hh"
#include "BLI_map.hh"
#include "BLI_vector.hh"

#include "BKE_node.hh"
#include "BKE_node_runtime.hh"

#include "BLT_translation.hh"

#include "NOD_node_declaration.hh"
#include "NOD_socket.hh"
#include "NOD_socket_declarations.hh"

namespace blender::bke::node_dynamic_type_inferencing {

static bool is_known_socket_type(const eNodeSocketDatatype type)
{
  return !ELEM(type, SOCK_DYNAMIC, SOCK_CUSTOM);
}

static const nodes::decl::Dynamic *get_dynamic_declaration(const bNodeSocket &socket)
{
  return dynamic_cast<const nodes::decl::Dynamic *>(socket.runtime->declaration);
}

static bool supports_type(const bNodeSocket &socket, const eNodeSocketDatatype type)
{
  const nodes::decl::Dynamic *decl = get_dynamic_declaration(socket);
  return !decl || decl->supports_type(type);
}

static bool stores_type(const bNodeSocket &socket)
{
  const nodes::decl::Dynamic *decl = get_dynamic_declaration(socket);
  return decl && decl->store_inferred_type;
}

/**
 * Indices of the inputs that share their type with the output, if they are given explicitly by
 * #nodes::SocketDeclaration::dynamic_type_shared_inputs.
 */
static std::optional<Span<int>> get_explicit_shared_inputs(const bNodeSocket &output)
{
  const nodes::NodeDeclaration *declaration = output.owner_node().declaration();
  if (!declaration || !declaration->outputs.index_range().contains(output.index())) {
    return std::nullopt;
  }
  if (const std::optional<Vector<int>> &inputs =
          declaration->outputs[output.index()]->dynamic_type_shared_inputs)
  {
    return inputs->as_span();
  }
  return std::nullopt;
}

/**
 * Join the sets of sockets that have to have the same type, because they are linked or because
 * they share their type within a node. Only sockets that pass the filter are joined.
 */
static void join_sockets_with_shared_type(const bNodeTree &tree,
                                          const FunctionRef<bool(const bNodeSocket &)> filter,
                                          DisjointSet<int> &sets)
{
  for (const bNodeLink *link : tree.all_links()) {
    if (link->is_used() && filter(*link->fromsock) && filter(*link->tosock)) {
      sets.join(link->fromsock->index_in_tree(), link->tosock->index_in_tree());
    }
  }
  for (const bNode *node : tree.all_nodes()) {
    if (node->is_undefined()) {
      continue;
    }
    for (const bNodeSocket *output : node->output_sockets()) {
      if (!filter(*output)) {
        continue;
      }
      const auto join_input = [&](const bNodeSocket &input) {
        if (filter(input)) {
          sets.join(output->index_in_tree(), input.index_in_tree());
        }
      };
      if (const std::optional<Span<int>> shared_inputs = get_explicit_shared_inputs(*output)) {
        for (const int i : *shared_inputs) {
          join_input(node->input_socket(i));
        }
      }
      else {
        for (const bNodeSocket *input : node->input_sockets()) {
          join_input(*input);
        }
      }
    }
  }
}

/** How many different known types are linked to a group of sockets that share their type. */
enum class LinkedTypeCount : int8_t {
  None,
  One,
  Multiple,
};

/** The known types linked to a group of sockets that share their type. */
struct LinkedType {
  /** The first linked type, or #SOCK_DYNAMIC. */
  eNodeSocketDatatype type = SOCK_DYNAMIC;
  /** The first linked type that is different from #type, for #LinkedTypeCount::Multiple. */
  eNodeSocketDatatype other_type = SOCK_DYNAMIC;
  LinkedTypeCount count = LinkedTypeCount::None;

  void add(const eNodeSocketDatatype new_type)
  {
    if (this->count == LinkedTypeCount::None) {
      this->type = new_type;
      this->count = LinkedTypeCount::One;
    }
    else if (this->count == LinkedTypeCount::One && new_type != this->type) {
      this->other_type = new_type;
      this->count = LinkedTypeCount::Multiple;
    }
  }
};

struct InferredTypes {
  /** The resulting type of every socket, indexed by #bNodeSocket::index_in_tree(). */
  Array<eNodeSocketDatatype> types;
  /** The types linked to every inferred socket, indexed like #types. */
  Array<LinkedType> linked_types;
};

/**
 * Propagates dynamic types statically, first from left to right in the direction of data flow.
 * Sockets that are still unknown afterwards get types from right to left, but only when the
 * choice isn't arbitrary.
 */
class DynamicTypeInferencer {
 private:
  const bNodeTree &tree_;
  /**
   * To support updating types when the user requests, the inferencing runs again, this time not
   * skipping reroutes and sockets with stored types.
   */
  const bool reinfer_stored_types_;
  /** The resulting type of every socket, indexed by #bNodeSocket::index_in_tree(). */
  Array<eNodeSocketDatatype> types_;
  /** See #InferredTypes::linked_types. */
  Array<LinkedType> linked_types_;

 public:
  DynamicTypeInferencer(const bNodeTree &tree, const bool reinfer_stored_types)
      : tree_(tree),
        reinfer_stored_types_(reinfer_stored_types),
        types_(tree.all_sockets().size()),
        linked_types_(tree.all_sockets().size())
  {
    const Span<const bNodeSocket *> sockets = tree.all_sockets();
    for (const int i : sockets.index_range()) {
      /* Re-inferred sockets don't start with their current type, so that it can also come from
       * the right. */
      types_[i] = this->is_inferred(*sockets[i]) ? SOCK_DYNAMIC :
                                                   eNodeSocketDatatype(sockets[i]->type);
    }
  }

  InferredTypes infer() &&
  {
    for (const bNode *node : tree_.toposort_left_to_right()) {
      if (!node->is_undefined()) {
        this->infer_node(*node);
      }
    }
    this->infer_right_to_left();
    return {std::move(types_), std::move(linked_types_)};
  }

 private:
  bool is_inferred(const bNodeSocket &socket) const
  {
    if (socket.type == SOCK_DYNAMIC) {
      return true;
    }
    if (reinfer_stored_types_) {
      return socket.owner_node().is_reroute() || stores_type(socket);
    }
    return false;
  }

  /** The known and supported type of the first used link connected to the input. */
  eNodeSocketDatatype get_linked_type(const bNodeSocket &input) const
  {
    for (const bNodeLink *link : input.directly_linked_links()) {
      if (!link->is_used()) {
        continue;
      }
      const eNodeSocketDatatype type = types_[link->fromsock->index_in_tree()];
      if (is_known_socket_type(type) && supports_type(input, type)) {
        return type;
      }
    }
    return SOCK_DYNAMIC;
  }

  /**
   * The type shared by the given inputs and output: the first known type linked to the inputs that
   * is supported by all of them.
   *
   * \param linked_types: The known type linked to each input of the node, or #SOCK_DYNAMIC.
   */
  LinkedType get_shared_type(const bNode &node,
                             const Span<eNodeSocketDatatype> linked_types,
                             const Span<int> input_indices,
                             const bNodeSocket &output) const
  {
    /* The type has to be supported by all sockets in the group. */
    const auto is_valid = [&](const eNodeSocketDatatype type) {
      if (!is_known_socket_type(type) || !supports_type(output, type)) {
        return false;
      }
      return std::ranges::all_of(
          input_indices, [&](const int i) { return supports_type(node.input_socket(i), type); });
    };
    LinkedType shared_type;
    for (const int input_index : input_indices) {
      if (is_valid(linked_types[input_index])) {
        shared_type.add(linked_types[input_index]);
      }
    }
    return shared_type;
  }

  /** Without a linked type, the socket keeps the type it has already. */
  void set_type(const bNodeSocket &socket, const LinkedType &type)
  {
    if (type.count == LinkedTypeCount::None) {
      return;
    }
    const int index = socket.index_in_tree();
    linked_types_[index] = type;
    /* Sockets with conflicting linked types stay dynamic. When re-inferring stored types, the
     * first type is used so that updating to it can be suggested. */
    if (type.count == LinkedTypeCount::Multiple && !reinfer_stored_types_) {
      return;
    }
    types_[index] = type.type;
  }

  void infer_node(const bNode &node)
  {
    const Span<const bNodeSocket *> inputs = node.input_sockets();
    Array<eNodeSocketDatatype, 16> linked_types(inputs.size(), SOCK_DYNAMIC);
    Vector<int, 16> inferred_inputs;
    for (const int i : inputs.index_range()) {
      if (this->is_inferred(*inputs[i])) {
        inferred_inputs.append(i);
        linked_types[i] = this->get_linked_type(*inputs[i]);
      }
    }
    /* Inputs that don't share their type with an output use their own link. */
    Array<LinkedType, 16> input_types(inputs.size());
    for (const int i : inferred_inputs) {
      if (is_known_socket_type(linked_types[i])) {
        input_types[i].add(linked_types[i]);
      }
    }
    for (const bNodeSocket *output : node.output_sockets()) {
      if (!this->is_inferred(*output)) {
        continue;
      }
      const Span<int> shared_inputs = get_explicit_shared_inputs(*output).value_or(
          inferred_inputs);
      const LinkedType type = this->get_shared_type(node, linked_types, shared_inputs, *output);
      this->set_type(*output, type);
      input_types.as_mutable_span().fill_indices(shared_inputs, type);
    }
    for (const int i : inferred_inputs) {
      this->set_type(*inputs[i], input_types[i]);
    }
  }

  /**
   * Unknown sockets that have to share their type form groups. A group gets the type of the known
   * sockets it is linked to on its right side, but only if they all have the same type and all
   * sockets in the group support it. Known types never change, so the left to right propagation
   * takes precedence, and every link into a group comes from a socket in the group or from one
   * whose type the group doesn't support, so the new types don't have to be propagated further.
   */
  void infer_right_to_left()
  {
    const auto is_unknown = [&](const bNodeSocket &socket) {
      const int index = socket.index_in_tree();
      return !is_known_socket_type(types_[index]) &&
             linked_types_[index].count != LinkedTypeCount::Multiple &&
             this->is_inferred(socket) && !socket.owner_node().is_undefined();
    };
    Vector<const bNodeSocket *> unknown_sockets;
    for (const bNodeSocket *socket : tree_.all_sockets()) {
      if (is_unknown(*socket)) {
        unknown_sockets.append(socket);
      }
    }
    if (unknown_sockets.is_empty()) {
      return;
    }
    DisjointSet<int> sets(tree_.all_sockets().size());
    join_sockets_with_shared_type(tree_, is_unknown, sets);

    Map<int, LinkedType> type_by_group;
    for (const bNodeLink *link : tree_.all_links()) {
      if (!link->is_used() || !is_unknown(*link->fromsock) || is_unknown(*link->tosock)) {
        continue;
      }
      const eNodeSocketDatatype type = types_[link->tosock->index_in_tree()];
      if (!is_known_socket_type(type)) {
        continue;
      }
      type_by_group.lookup_or_add_default(sets.find_root(link->fromsock->index_in_tree()))
          .add(type);
    }
    if (type_by_group.is_empty()) {
      return;
    }
    for (const bNodeSocket *socket : unknown_sockets) {
      LinkedType *type = type_by_group.lookup_ptr(sets.find_root(socket->index_in_tree()));
      if (type && type->count == LinkedTypeCount::One && !supports_type(*socket, type->type)) {
        *type = {};
      }
    }
    for (const bNodeSocket *socket : unknown_sockets) {
      const LinkedType type = type_by_group.lookup_default(sets.find_root(socket->index_in_tree()),
                                                           {});
      if (type.count == LinkedTypeCount::Multiple) {
        /* Choosing a type to propagate would be arbitrary. */
        linked_types_[socket->index_in_tree()] = type;
        continue;
      }
      this->set_type(*socket, type);
    }
  }
};

/**
 * The type to suggest for a socket that stores its type, or #SOCK_DYNAMIC if no type is linked.
 * When different types are linked, a type other than the stored type is suggested, so that the
 * choice is left to the user.
 */
static eNodeSocketDatatype suggested_stored_type(const bNodeTree &tree,
                                                 const bNodeSocket &socket,
                                                 const InferredTypes &reinferred)
{
  const LinkedType &linked_type = reinferred.linked_types[socket.index_in_tree()];
  eNodeSocketDatatype type = linked_type.type;
  if (linked_type.count == LinkedTypeCount::Multiple && type == socket.type) {
    type = linked_type.other_type;
  }
  if (!is_known_socket_type(type)) {
    return SOCK_DYNAMIC;
  }
  if (!node_tree_type_supports_socket_type_static(tree.type, type)) {
    return SOCK_DYNAMIC;
  }
  return type;
}

/** Sockets that store their type, as opposed to dynamic sockets that will store it later. */
static bool has_stored_type(const bNodeSocket &socket)
{
  return socket.type != SOCK_DYNAMIC && stores_type(socket);
}

struct StoredTypeChange {
  bNode *node;
  bNodeSocket *socket;
  eNodeSocketDatatype type;
};

/**
 * Sockets with stored types that become dynamic again, because their type was inferred from links
 * before, but none of the sockets sharing their type has a linked type anymore.
 */
static Vector<StoredTypeChange> find_disconnected_stored_types(bNodeTree &tree,
                                                               const InferredTypes &reinferred)
{
  const auto is_unlinked = [&](const bNodeSocket *socket) {
    return reinferred.linked_types[socket->index_in_tree()].count == LinkedTypeCount::None;
  };
  Vector<StoredTypeChange> changes;
  for (bNodeSocket *socket : tree.all_sockets()) {
    if (!has_stored_type(*socket)) {
      continue;
    }
    if (!is_known_socket_type(socket->runtime->inferred_dynamic_type) || !is_unlinked(socket)) {
      continue;
    }
    bNode &node = socket->owner_node();
    if (std::ranges::all_of(nodes::get_stored_dynamic_type_group(node, *socket), is_unlinked)) {
      changes.append({&node, socket, SOCK_DYNAMIC});
    }
  }
  return changes;
}

/**
 * Sockets whose stored type was the only linked type, but isn't anymore. They take the type of the
 * remaining links if there is only one, or become dynamic again if the linked types conflict.
 */
static Vector<StoredTypeChange> find_switched_stored_types(bNodeTree &tree,
                                                           const InferredTypes &reinferred)
{
  Vector<StoredTypeChange> changes;
  for (bNodeSocket *socket : tree.all_sockets()) {
    if (!has_stored_type(*socket)) {
      continue;
    }
    /* Only the stored type was linked before. Otherwise updating the type is still suggested. */
    if (socket->runtime->inferred_dynamic_type != socket->type) {
      continue;
    }
    const LinkedTypeCount count = reinferred.linked_types[socket->index_in_tree()].count;
    if (count == LinkedTypeCount::Multiple) {
      changes.append({&socket->owner_node(), socket, SOCK_DYNAMIC});
      continue;
    }
    if (count != LinkedTypeCount::One) {
      continue;
    }
    const eNodeSocketDatatype type = suggested_stored_type(tree, *socket, reinferred);
    if (ELEM(type, SOCK_DYNAMIC, socket->type)) {
      continue;
    }
    changes.append({&socket->owner_node(), socket, type});
  }
  return changes;
}

/** Dynamic sockets that can store their type and have a known inferred type. */
static Vector<StoredTypeChange> find_first_stored_types(bNodeTree &tree,
                                                        const Span<eNodeSocketDatatype> types)
{
  Vector<StoredTypeChange> changes;
  for (bNodeSocket *socket : tree.all_sockets()) {
    if (socket->type != SOCK_DYNAMIC || !stores_type(*socket)) {
      continue;
    }
    const eNodeSocketDatatype type = types[socket->index_in_tree()];
    if (!is_known_socket_type(type) ||
        !node_tree_type_supports_socket_type_static(tree.type, type))
    {
      continue;
    }
    changes.append({&socket->owner_node(), socket, type});
  }
  return changes;
}

/** Changing socket types invalidates the topology cache, so the changes are found beforehand. */
static void apply_stored_type_changes(bNodeTree &tree, const Span<StoredTypeChange> changes)
{
  for (const StoredTypeChange &change : changes) {
    /* Sockets sharing the type are changed together. */
    if (change.socket->type == change.type) {
      continue;
    }
    nodes::set_stored_dynamic_type(tree, *change.node, *change.socket, change.type);
    change.node->flag &= ~NODE_KEEP_STORED_DYNAMIC_TYPES;
  }
  tree.ensure_topology_cache();
}

/**
 * Suggest updating the stored types of nodes with #NODE_KEEP_STORED_DYNAMIC_TYPES again when the
 * types inferred for them change. The previously suggested types are still stored in
 * #bNodeSocketRuntime::inferred_dynamic_type.
 */
static void clear_kept_types_on_change(bNodeTree &tree, const InferredTypes &reinferred)
{
  for (bNode *node : tree.all_nodes()) {
    if (!(node->flag & NODE_KEEP_STORED_DYNAMIC_TYPES)) {
      continue;
    }
    for (const Span<bNodeSocket *> sockets : {node->input_sockets(), node->output_sockets()}) {
      for (const bNodeSocket *socket : sockets) {
        if (!has_stored_type(*socket)) {
          continue;
        }
        const eNodeSocketDatatype old_type = socket->runtime->inferred_dynamic_type;
        /* The type is unknown after loading a file. */
        if (old_type == SOCK_DYNAMIC) {
          continue;
        }
        if (suggested_stored_type(tree, *socket, reinferred) != old_type) {
          node->flag &= ~NODE_KEEP_STORED_DYNAMIC_TYPES;
        }
      }
    }
  }
}

void update_inferred_types(bNodeTree &tree)
{
  tree.ensure_topology_cache();
  const bool has_stored_types = std::ranges::any_of(
      tree.all_sockets(), [](const bNodeSocket *socket) { return stores_type(*socket); });

  /* Stored types are ignored here, so changing them doesn't change the result. */
  InferredTypes reinferred;
  if (has_stored_types) {
    reinferred = DynamicTypeInferencer(tree, true).infer();
    Vector<StoredTypeChange> changes = find_disconnected_stored_types(tree, reinferred);
    changes.extend(find_switched_stored_types(tree, reinferred));
    apply_stored_type_changes(tree, changes);
    clear_kept_types_on_change(tree, reinferred);
  }

  /* Stored types are used like static types here, so this has to happen after changing them.
   * Storing the types found here afterwards doesn't change the result. */
  const Array<eNodeSocketDatatype> types = DynamicTypeInferencer(tree, false).infer().types;
  if (has_stored_types) {
    apply_stored_type_changes(tree, find_first_stored_types(tree, types));
  }

  for (bNodeSocket *socket : tree.all_sockets()) {
    if (socket->type == SOCK_DYNAMIC) {
      socket->runtime->inferred_dynamic_type = types[socket->index_in_tree()];
    }
    else if (stores_type(*socket)) {
      socket->runtime->inferred_dynamic_type = suggested_stored_type(tree, *socket, reinferred);
    }
    else {
      socket->runtime->inferred_dynamic_type = SOCK_DYNAMIC;
    }
  }
}

std::optional<std::string> get_link_type_error(const bNodeTree &tree,
                                               const bNodeSocket &from_socket,
                                               const bNodeSocket &to_socket)
{
  const auto unsupported_error = [](const eNodeSocketDatatype type) {
    const bNodeSocketType *typeinfo = node_socket_type_find_static(type);
    return fmt::format(fmt::runtime(TIP_("Type is not supported by the socket: {}")),
                       typeinfo ? TIP_(typeinfo->label) : "");
  };
  /* Values are passed to dynamic inputs without conversion, even if they store a type. */
  const eNodeSocketDatatype from_type = node_socket_display_type(from_socket);
  if (is_known_socket_type(from_type) && !supports_type(to_socket, from_type)) {
    return unsupported_error(from_type);
  }
  /* Values from dynamic outputs can be converted implicitly. */
  const eNodeSocketDatatype to_type = node_socket_display_type(to_socket);
  const nodes::decl::Dynamic *from_decl = get_dynamic_declaration(from_socket);
  if (from_decl && !from_decl->supported_types.is_empty() && is_known_socket_type(to_type)) {
    const bool is_convertible = std::ranges::any_of(
        from_decl->supported_types, [&](const eNodeSocketDatatype type) {
          return !tree.typeinfo->validate_link || tree.typeinfo->validate_link(type, to_type);
        });
    if (!is_convertible) {
      return unsupported_error(to_type);
    }
  }
  return std::nullopt;
}

}  // namespace blender::bke::node_dynamic_type_inferencing
