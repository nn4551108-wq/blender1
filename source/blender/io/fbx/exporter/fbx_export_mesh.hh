/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "BLI_math_matrix_types.hh"
#include "BLI_vector.hh"
#include "ufbx_write.h"

namespace blender {
struct Mesh;
struct FBXExportParams;
struct Key;
struct Object;
struct SubsurfModifierData;
namespace io::fbx {

struct FbxExportShape {
  int64_t key_index;
  ufbxw_blend_channel channel;
  ufbxw_mesh mesh_property; /* Mesh carrying the matching shape weight property, if written. */
  double initial_weight;    /* In percent. */
};

struct FbxExportMesh {
  ufbxw_mesh mesh;
  bool has_shapes;
};

/* Transform baked into exported geometry. Positions and offsets use the rotation+scale;
 * directions only the rotation. */
struct FbxGeometryTransform {
  float3x3 points;
  float3x3 directions;
};

FbxExportMesh export_mesh(ufbxw_scene *fscene,
                          const Mesh *mesh,
                          const FBXExportParams &params,
                          const Object &object,
                          const Key *shape_keys,
                          Vector<FbxExportShape> *shape_channels,
                          const FbxGeometryTransform *transform,
                          const SubsurfModifierData *subdiv = nullptr);

}  // namespace io::fbx
}  // namespace blender
