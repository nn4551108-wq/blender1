/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "fbx_export_util.hh"

namespace blender {
struct Material;
namespace io::fbx {

ufbxw_material export_material(FbxExportContext &ctx, const Material *mat);
float3 material_diffuse_color_get(const Material *mat);

/* Copy or write out referenced texture files, after the FBX file is written. */
void write_texture_copies(const FbxExportContext &ctx);

}  // namespace io::fbx
}  // namespace blender
