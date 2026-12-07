/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "fbx_export_util.hh"

namespace blender {
struct Mesh;
struct ModifierData;
}  // namespace blender

namespace blender::io::fbx {

void find_skin_armatures(FbxExportContext &ctx);
void evaluate_bind_meshes(const FbxExportContext &ctx);
bool is_skin_modifier(const FbxExportContext &ctx,
                      const FbxExportNode &record,
                      const ModifierData &modifier);
void export_skin(const FbxExportContext &ctx,
                 const FbxExportNode &record,
                 const Mesh &mesh,
                 ufbxw_mesh fmesh,
                 ufbxw_bind_pose pose);

}  // namespace blender::io::fbx
