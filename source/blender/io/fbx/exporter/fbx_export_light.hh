/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "fbx_export_context.hh"

namespace blender {
struct Light;
}

namespace blender::io::fbx {

ufbxw_light export_light(FbxExportContext &ctx, const FbxExportNode &record, const Object &object);
Vector<FbxAnimatableValue> light_animatable_values_get(const Light &light);

}  // namespace blender::io::fbx
