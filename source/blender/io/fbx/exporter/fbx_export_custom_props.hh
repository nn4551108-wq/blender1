/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include <optional>

#include "BLI_math_vector_types.hh"
#include "ufbx_write.h"

namespace blender {
struct ID;
struct IDProperty;
struct Object;
struct bPoseChannel;
}  // namespace blender

namespace blender::io::fbx {

struct FbxExportContext;

std::optional<double3> animatable_custom_property_value_get(const IDProperty *prop);

void export_custom_properties(const FbxExportContext &ctx, ufbxw_id element, const ID &id);
/* Custom properties of a pose bone, like the Python exporter writes for bones. */
void export_custom_properties(const FbxExportContext &ctx,
                              ufbxw_id element,
                              const Object &armature,
                              const bPoseChannel &pchan);

}  // namespace blender::io::fbx
