/* SPDX-FileCopyrightText: 2007 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 */

#pragma once

#include "BLI_vector.hh"

#include "BKE_node.hh"

namespace blender {

struct bNode;
struct bNodeTree;

bNodeSocket *node_add_socket_from_template(bNodeTree *ntree,
                                           bNode *node,
                                           bke::bNodeSocketTemplate *stemp,
                                           eNodeSocketInOut in_out);

void node_verify_sockets(Main *bmain, bNodeTree *ntree, bNode *node, bool do_id_user);

void register_standard_node_socket_types();

namespace nodes {

/**
 * Change the sockets of the node so that it matches the declaration.
 *
 * \param bmain: Optional, necessary for updating animation data.
 */
void update_node_declaration_and_sockets(bNodeTree &ntree, bNode &node, Main *bmain = nullptr);

/**
 * Change the type of a socket (and other sockets sharing the type) that stores its dynamic type
 * (see #decl::Dynamic::store_inferred_type).
 */
void set_stored_dynamic_type(bNodeTree &ntree,
                             bNode &node,
                             bNodeSocket &socket,
                             eNodeSocketDatatype type);

/**
 * The sockets in the node that have to have the same type as the given socket, which stores its
 * dynamic type, including the socket itself.
 */
Vector<const bNodeSocket *> get_stored_dynamic_type_group(const bNode &node,
                                                          const bNodeSocket &socket);

/**
 * Store the inferred type of dynamic sockets that store their type
 * (#decl::Dynamic::store_inferred_type) but don't have one yet, so that unlinked inputs get an
 * editable default value. Types are only stored the first time they are known. Afterwards they
 * are only changed explicitly, see #bke::bNodeSocketRuntime::inferred_dynamic_type.
 *
 * \return True if any socket type changed.
 */
bool store_first_inferred_dynamic_types(bNodeTree &ntree);

/**
 * The socket type that values passed through the socket are evaluated with. Dynamic sockets that
 * store their inferred type only do that for the UI and for the default value of unlinked inputs,
 * so their values keep the type they have at run-time.
 */
const bke::bNodeSocketType &get_evaluation_typeinfo(const bNodeSocket &socket);

constexpr std::array FIELD_SOCKET_TYPES{SOCK_FLOAT,
                                        SOCK_VECTOR,
                                        SOCK_RGBA,
                                        SOCK_BOOLEAN,
                                        SOCK_INT,
                                        SOCK_ROTATION,
                                        SOCK_MENU,
                                        SOCK_MATRIX,
                                        SOCK_STRING};

constexpr std::array ATTRIBUTE_SOCKET_TYPES{
    SOCK_FLOAT, SOCK_VECTOR, SOCK_RGBA, SOCK_BOOLEAN, SOCK_INT, SOCK_ROTATION, SOCK_MATRIX};

constexpr std::array GRID_SOCKET_TYPES{SOCK_FLOAT, SOCK_VECTOR, SOCK_INT, SOCK_BOOLEAN};

constexpr std::array DATA_BLOCK_TYPES{SOCK_OBJECT,
                                      SOCK_IMAGE,
                                      SOCK_COLLECTION,
                                      SOCK_MATERIAL,
                                      SOCK_FONT,
                                      SOCK_SCENE,
                                      SOCK_TEXT_ID,
                                      SOCK_MASK,
                                      SOCK_SOUND};

bool socket_type_supports_fields(eNodeSocketDatatype socket_type);
bool socket_type_supports_attributes(eNodeSocketDatatype socket_type);
bool socket_type_supports_grids(eNodeSocketDatatype socket_type);
bool socket_type_is_data_block(eNodeSocketDatatype socket_type);

}  // namespace nodes
}  // namespace blender
