/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <memory>
#include <string>

#include "BKE_bake_data_block_id.hh"
#include "BLI_function_ref.hh"
#include "BLI_serialize.hh"

namespace blender {
struct Curve;
struct ID;
namespace bke {
struct GeometrySet;
namespace bake {
struct BakeDataBlockMap;
}

namespace curve_io {
/** Bound size and nesting before parsing persisted geometry or detached attribute JSON. */
bool json_input_is_bounded(StringRef data);
/** Versioned, named fields; never memory images, session addresses or runtime caches. */
std::string serialize(
    const Curve &curve, FunctionRef<void(ID &)> add_id = [](ID &) {});
/** Owns the returned no-Main curve. Invalid or unsupported schemas return null. */
Curve *deserialize(
    StringRef data,
    FunctionRef<ID *(const bake::BakeDataBlockID &)> resolve =
        [](const bake::BakeDataBlockID &) -> ID * { return nullptr; });

/** Pointer-free curves in the bake cache retain stable dependency descriptors. */
void prepare_bake(GeometrySet &geometry, bake::BakeDataBlockMap *data_block_map);
void restore_bake(GeometrySet &geometry, bake::BakeDataBlockMap *data_block_map);
std::string bake_data(const Curve &curve);
Curve *read_bake_data(StringRef data);
/** Allocated control nets, trim/p-curves, topology, samples, history and properties. */
int64_t memory_usage(const Curve &curve);
}  // namespace curve_io
}  // namespace bke
}  // namespace blender
