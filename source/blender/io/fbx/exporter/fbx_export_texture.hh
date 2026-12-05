/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "fbx_export_context.hh"

namespace blender {
struct bNode;
struct bNodeSocket;
}  // namespace blender

namespace blender::io::fbx {

/* Input socket \a name of \a node, or null if the node is null or has no such input. */
const bNodeSocket *input_socket(const bNode *node, const char *name);
/* Node linked to input socket \a name of \a node, if any. */
const bNode *input_node(const bNode *node, const char *name);

ufbxw_texture export_texture(FbxExportContext &ctx, const bNode &image_node);
void write_texture_copies(const FbxExportContext &ctx);

}  // namespace blender::io::fbx
