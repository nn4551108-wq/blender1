/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "fbx_export_context.hh"

namespace blender::io::fbx {

ufbxw_camera export_camera(FbxExportContext &ctx,
                           const FbxExportNode &record,
                           const Object &object);
Vector<FbxAnimatableValue> camera_animatable_values_get(const FbxExportContext &ctx,
                                                        const Object &object);

}  // namespace blender::io::fbx
