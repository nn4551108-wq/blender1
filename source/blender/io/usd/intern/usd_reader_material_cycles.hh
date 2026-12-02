/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <pxr/usd/usdShade/material.h>

namespace blender {

struct Main;
struct Material;

namespace io::usd {

class USDMaterialReader;

/**
 * Create the shader nodes of a material from its Cycles node network, if it has one.
 *
 * Such a network is connected to the `cycles` outputs of the USD material, and each of its
 * shaders is one Cycles node: `info:id` is `cycles_` followed by the name of the node in Cycles,
 * and inputs and outputs are named like the sockets of that node. This is what the Hydra render
 * delegate of Cycles renders.
 *
 * \return true if the material has such a network.
 */
bool import_cycles_nodes(const USDMaterialReader &reader,
                         Main &bmain,
                         Material *mtl,
                         const pxr::UsdShadeMaterial &usd_material);

}  // namespace io::usd
}  // namespace blender
