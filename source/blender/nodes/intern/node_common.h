/* SPDX-FileCopyrightText: 2007 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup nodes
 */

#pragma once

#include <string>

namespace blender {

struct bNodeTree;

/** Groups display their internal tree name as label. */
void node_group_label(const struct bNodeTree *ntree, const struct bNode *node, MutableCStr label);
bool node_group_poll_instance(const struct bNode *node,
                              const struct bNodeTree *nodetree,
                              const char **r_disabled_hint);

std::string node_group_ui_description(const bNode &node);

}  // namespace blender
