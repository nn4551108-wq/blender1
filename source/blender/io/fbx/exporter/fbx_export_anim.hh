/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

namespace blender::io::fbx {

struct FbxExportContext;
class FbxHierarchyIterator;

/* Returns whether any take was written. */
bool export_animation(FbxExportContext &ctx, FbxHierarchyIterator &iterator);

}  // namespace blender::io::fbx
