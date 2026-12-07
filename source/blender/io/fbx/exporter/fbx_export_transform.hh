/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "fbx_export_context.hh"

namespace blender {
struct bPose;
}

namespace blender::io::fbx {

/* Whether the forward and up axes are different, so that they define a coordinate system. */
bool export_axes_valid(const FBXExportParams &params);
/* Rotation from Blender space to the chosen forward and up axes. */
float3x3 export_axis_rotation(const FBXExportParams &params);

/* World matrix of a node in Blender space, oriented for FBX camera and light conventions. */
float4x4 export_node_matrix(const FbxExportNode &record);
/* World matrix of a node in exported space. */
float4x4 export_world_matrix(const FbxExportContext &ctx, const FbxExportNode &record);

/* Create a named node that inherits its parent's transform the same way as Blender children. */
ufbxw_node create_fbx_node(ufbxw_scene *fbx, const char *name);

struct FbxNodeTransform {
  float3 translation;
  float3 rotation;
  float3 scale;
};

float4x4 export_local_matrix(const FbxExportContext &ctx,
                             const FbxExportNode &record,
                             ufbxw_node *r_parent = nullptr);
float4x4 export_bone_local_matrix(const FbxExportContext &ctx,
                                  const Bone &bone,
                                  const bPose *pose);
/* Rest matrix of a bone relative to its armature, in exported space. */
float4x4 export_bone_rest_matrix(const FbxExportContext &ctx, const Bone &bone);
/* Rest matrix of a bone relative to its parent bone, in exported space. */
float4x4 export_bone_rest_local_matrix(const FbxExportContext &ctx, const Bone &bone);

/* Whether the bones of the armature at this node index store their rest pose as
 * static transforms, with the pose written as animation. This is the case for armatures
 * that no exported mesh is skinned to, since importers then take the rest pose from
 * the static transforms. */
bool export_bones_static_rest(const FbxExportContext &ctx, int64_t armature_index);
/* Write the current pose as static bone transforms, when no animation was written. */
void export_bones_static_pose(FbxExportContext &ctx);

ufbxw_matrix to_fbx_matrix(const double4x4 &matrix);

FbxNodeTransform decompose_transform(const float4x4 &local,
                                     const float3 *previous_rotation = nullptr);

void export_transforms(FbxExportContext &ctx);

}  // namespace blender::io::fbx
