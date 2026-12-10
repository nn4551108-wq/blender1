/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include "BKE_attribute.hh"
#include "BLI_vector.hh"

namespace blender::nodes::sheet_node {

/** Explicit interchange protocol on extracted Curve/Point domains. Depth zero is the root
 * branch. Empty branches are carried by the accompanying Sheet component's empty_paths. */
inline Vector<int> read_path(const bke::AttributeAccessor attributes,
                             const bke::AttrDomain domain,
                             const int index)
{
  const auto depth = attributes.lookup_or_default<int>("sheet_path_depth", domain, 0);
  Vector<int> result;
  for (int i = 0; i < std::clamp(depth.varray[index], 0, 64); i++) {
    const auto value = attributes.lookup_or_default<int>(
        "sheet_path_" + std::to_string(i), domain, 0);
    result.append(value.varray[index]);
  }
  return result;
}

inline void write_paths(bke::MutableAttributeAccessor attributes,
                        const bke::AttrDomain domain,
                        const Span<Vector<int>> paths)
{
  auto depth = attributes.lookup_or_add_for_write_only_span<int>("sheet_path_depth", domain);
  int maximum = 0;
  for (const int i : paths.index_range()) {
    depth.span[i] = paths[i].size();
    maximum = std::max<int>(maximum, paths[i].size());
  }
  depth.finish();
  for (int segment = 0; segment < maximum; segment++) {
    auto value = attributes.lookup_or_add_for_write_only_span<int>(
        "sheet_path_" + std::to_string(segment), domain);
    for (const int i : paths.index_range()) {
      value.span[i] = segment < paths[i].size() ? paths[i][segment] : 0;
    }
    value.finish();
  }
}

}  // namespace blender::nodes::sheet_node
