/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <pxr/usd/usdShade/material.h>

namespace blender {

struct Material;

namespace io::usd {

struct USDExporterContext;

/**
 * Write the shader nodes of a material as a Cycles node network: one shader per node, with
 * `info:id` set to `cycles_` followed by the name of the node in Cycles, connected to the
 * `cycles` outputs of the USD material. This is what the Hydra render delegate of Cycles renders,
 * and what `import_cycles_nodes()` reads.
 */
void create_usd_cycles_material(const USDExporterContext &usd_export_context,
                                const Material *material,
                                pxr::UsdShadeMaterial &usd_material);

}  // namespace io::usd
}  // namespace blender
