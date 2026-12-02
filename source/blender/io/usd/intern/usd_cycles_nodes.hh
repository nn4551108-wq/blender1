/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * Names of Cycles shader nodes, as used for a Cycles node network in USD.
 *
 * A Cycles node, its sockets and its enum items are matched to the Blender node with the same
 * name. Only the names that differ are listed, in `usd_cycles_nodes.cc`. The import and
 * the export share this list.
 */

#include "BLI_generic_array.hh"
#include "BLI_generic_span.hh"
#include "BLI_string_ref.hh"
#include "BLI_vector.hh"

#include <pxr/base/vt/value.h>

#include <string>

namespace blender {

struct bNode;
struct bNodeTree;

namespace io::usd {

struct CyclesNamePair {
  const char *cycles;
  const char *blender;
};

struct CyclesPropertyValue {
  const char *property;
  const char *value;
};

struct CyclesNodeMapping {
  const char *cycles_name;
  /** Blender node type, null for the node with the same name. */
  const char *idname = nullptr;
  /** Cycles input -> Blender input socket identifier or node property. */
  Vector<CyclesNamePair> inputs = {};
  /** Cycles output -> Blender output socket identifier. */
  Vector<CyclesNamePair> outputs = {};
  /** Property values that select this variant of the Blender node. */
  Vector<CyclesPropertyValue> variant = {};
  /** Properties of the Blender node that the Cycles node does not have. */
  Vector<const char *> blender_only = {};
  /** Cycles enum item -> Blender enum identifier, for all the enums of the node. */
  Vector<CyclesNamePair> enum_items = {};
  /** Cycles input whose value is the value of the first output socket in Blender. */
  const char *output_value = nullptr;
};

/** Lower case letters and digits only, so that `base_color`, `Base Color` and `BASE_COLOR` match.
 */
std::string cycles_normalized_name(StringRef name);

/** The mapping of a Cycles node, null when all its names match. */
const CyclesNodeMapping *cycles_node_mapping_find(StringRef cycles_name);
/** The mapping to use for a Blender node, null when all its names match. */
const CyclesNodeMapping *cycles_node_mapping_find(const bNodeTree &ntree, const bNode &node);

/** The name in Cycles of a Blender node. */
std::string cycles_node_name(const bNode &node, const CyclesNodeMapping *mapping);

/** The Blender socket identifier or node property for an input or output of a Cycles node. */
StringRef cycles_to_blender_name(const CyclesNodeMapping *mapping,
                                 StringRef cycles_name,
                                 bool is_output);
/** The input or output of a Cycles node for a Blender socket identifier or node property. */
std::string blender_to_cycles_name(const CyclesNodeMapping *mapping,
                                   StringRef blender_name,
                                   bool is_output);

/** Cycles `alpha_type` of an image texture -> identifier of #Image.alpha_mode. */
Span<CyclesNamePair> cycles_alpha_types();

/** Where a node keeps what its Cycles node does not have, see #nodes::CyclesNodeWriter. */
inline constexpr const char *cycles_blender_namespace = "userProperties:blender:";

/** A value given by a node to its Cycles node, see #nodes::CyclesNodeWriter. */
pxr::VtValue cycles_value_to_usd(GSpan values, bool is_array);
/** A value for a node from its Cycles node: empty if it holds another type. */
GArray<> cycles_value_from_usd(const pxr::VtValue &value, const CPPType &type);

/** Positions of nodes in USD are in units of roughly one node, with Y pointing down. */
inline constexpr float cycles_node_size[2] = {200.0f, -200.0f};

/** The Blender enum identifier for an enum item of a Cycles node, to compare normalized. */
StringRef cycles_to_blender_enum(const CyclesNodeMapping *mapping, StringRef cycles_item);
/** The enum item of a Cycles node for a Blender enum identifier. */
std::string blender_to_cycles_enum(const CyclesNodeMapping *mapping, StringRef identifier);

}  // namespace io::usd
}  // namespace blender
