/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_transform.hh"

#include "fbx_export_util.hh"

#include "BKE_action.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_set.hh"
#include "DNA_action_types.h"
#include "DNA_armature_types.h"
#include "DNA_object_types.h"

#include <algorithm>

namespace blender::io::fbx {

static float3 axis_vector(const eIOAxis axis)
{
  float3 vector(0.0f);
  vector[axis % 3] = axis < IO_AXIS_NEGATIVE_X ? 1.0f : -1.0f;
  return vector;
}

bool export_axes_valid(const FBXExportParams &params)
{
  return params.forward_axis % 3 != params.up_axis % 3;
}

float3x3 export_axis_rotation(const FBXExportParams &params)
{
  if (!export_axes_valid(params)) {
    return float3x3::identity();
  }
  /* Blender's forward (+Y) and up (+Z) axes map to the chosen axes. */
  const float3 forward = axis_vector(params.forward_axis);
  const float3 up = axis_vector(params.up_axis);
  float3x3 rotation;
  rotation.x_axis() = math::cross(forward, up);
  rotation.y_axis() = forward;
  rotation.z_axis() = up;
  return rotation;
}

/* Camera and light nodes are oriented to match the FBX conventions of their attributes. */
static bool has_attribute_frame(const FbxExportNode &record)
{
  return record.export_data && ELEM(record.object->type, OB_CAMERA, OB_LAMP);
}

float4x4 export_node_matrix(const FbxExportNode &record)
{
  float4x4 matrix = record.matrix_world;
  if (has_attribute_frame(record)) {
    /* Blender cameras and lights face -Z; FBX cameras face +X and lights face -Y. */
    if (record.object->type == OB_CAMERA) {
      rotate_m4(matrix.ptr(), 'Y', M_PI_2);
    }
    else {
      rotate_m4(matrix.ptr(), 'X', M_PI_2);
    }
  }
  return matrix;
}

float4x4 export_world_matrix(const FbxExportContext &ctx, const FbxExportNode &record)
{
  const float4x4 &frame = has_attribute_frame(record) ? ctx.attribute_frame : ctx.node_frame;
  return ctx.axis_conversion * export_node_matrix(record) * frame;
}

/* Convert a bone local matrix from Blender space to exported space. */
static float4x4 convert_bone_local(const FbxExportContext &ctx, const float4x4 &local)
{
  return ctx.node_frame_inv * local * ctx.node_frame;
}

ufbxw_matrix to_fbx_matrix(const double4x4 &matrix)
{
  ufbxw_matrix result;
  std::copy_n(matrix.base_ptr(), 16, result.m);
  return result;
}

FbxNodeTransform decompose_transform(const float4x4 &local, const float3 *previous_rotation)
{
  FbxNodeTransform transform;
  float3x3 rotation;
  mat4_to_loc_rot_size(transform.translation, rotation.ptr(), transform.scale, local.ptr());
  if (previous_rotation) {
    mat3_to_compatible_eul(transform.rotation, *previous_rotation, rotation.ptr());
  }
  else {
    mat3_to_eul(transform.rotation, rotation.ptr());
  }
  return transform;
}

static void set_local_transform(ufbxw_scene *fbx, ufbxw_node node, const float4x4 &local)
{
  const FbxNodeTransform transform = decompose_transform(local);
  const float3 &translation = transform.translation;
  const float3 &euler = transform.rotation;
  const float3 &scale = transform.scale;
  ufbxw_node_set_translation(fbx, node, {translation.x, translation.y, translation.z});
  ufbxw_node_set_rotation(fbx, node, {RAD2DEGF(euler.x), RAD2DEGF(euler.y), RAD2DEGF(euler.z)});
  ufbxw_node_set_scaling(fbx, node, {scale.x, scale.y, scale.z});
}

static float4x4 bone_pose_matrix(const Bone &bone, const bPose *pose)
{
  const bPoseChannel *pchan = BKE_pose_channel_find_name(pose, bone.name);
  return float4x4(pchan ? pchan->pose_mat : bone.arm_mat);
}

float4x4 export_bone_local_matrix(const FbxExportContext &ctx, const Bone &bone, const bPose *pose)
{
  const float4x4 matrix = bone_pose_matrix(bone, pose);
  if (!bone.parent) {
    return convert_bone_local(ctx, matrix);
  }
  const float4x4 parent_matrix = bone_pose_matrix(*bone.parent, pose);
  float4x4 parent_inverse;
  invert_m4_m4_safe(parent_inverse.ptr(), parent_matrix.ptr());
  float4x4 local = convert_bone_local(ctx, parent_inverse * matrix);
  if (bone.inherit_scale_mode == BONE_INHERIT_SCALE_NONE) {
    /* With disabled scale inheritance, FBX still applies the parent's local scale to the
     * child's translation. Cancel the inverse scale only for the child's three axes. */
    const float4x4 parent_local = export_bone_local_matrix(ctx, *bone.parent, pose);
    const float3 scale = math::to_scale<true>(parent_local);
    local.x_axis() *= scale;
    local.y_axis() *= scale;
    local.z_axis() *= scale;
  }
  return local;
}

/* Rest matrices computed from bone head, tail and roll can have tiny skew (by around 1e-6) due
 * to floating point inaccuracies. Some importers reject such bind poses (#163711), so explicitly
 * orthonormalize them. */
static float4x4 calc_bone_rest_matrix(const Bone &bone)
{
  float4x4 matrix(bone.arm_mat);
  const float3 y = math::normalize(matrix.y_axis());
  const float3 z = math::normalize(math::cross(matrix.x_axis(), y));
  matrix.x_axis() = math::cross(y, z);
  matrix.y_axis() = y;
  matrix.z_axis() = z;
  return matrix;
}

float4x4 export_bone_rest_matrix(const FbxExportContext &ctx, const Bone &bone)
{
  return convert_bone_local(ctx, calc_bone_rest_matrix(bone));
}

float4x4 export_bone_rest_local_matrix(const FbxExportContext &ctx, const Bone &bone)
{
  const float4x4 matrix = calc_bone_rest_matrix(bone);
  if (!bone.parent) {
    return convert_bone_local(ctx, matrix);
  }
  return convert_bone_local(ctx, math::invert(calc_bone_rest_matrix(*bone.parent)) * matrix);
}

bool export_bones_static_rest(const FbxExportContext &ctx, const int64_t armature_index)
{
  /* Without animation, the static transforms are the only place for the pose. */
  return ctx.params.export_animation && !ctx.nodes[armature_index].is_skin_armature;
}

ufbxw_node create_fbx_node(ufbxw_scene *fbx, const char *name)
{
  const ufbxw_node node = ufbxw_create_node(fbx);
  ufbxw_set_name(fbx, node.id, name);
  ufbxw_node_set_inherit_type(fbx, node, UFBXW_INHERIT_TYPE_NORMAL);
  return node;
}

static ufbxw_node create_bone_node(ufbxw_scene *fbx, const char *name, ufbxw_node parent)
{
  const ufbxw_node node = create_fbx_node(fbx, name);
  ufbxw_node_set_parent(fbx, node, parent);
  const ufbxw_bone attribute = ufbxw_create_bone(fbx, UFBXW_BONE_LIMB_NODE, node);
  ufbxw_set_name(fbx, attribute.id, name);
  return node;
}

/* With Only Deform Bones, deforming bones and their ancestors are exported, so the parent of an
 * exported bone is always exported too. */
static void collect_deform_bones(const ListBaseT<Bone> &bones, Set<const Bone *> &r_bones)
{
  for (const Bone &bone : bones) {
    if (!(bone.flag & BONE_NO_DEFORM)) {
      for (const Bone *ancestor = &bone; ancestor; ancestor = ancestor->parent) {
        if (!r_bones.add(ancestor)) {
          break;
        }
      }
    }
    collect_deform_bones(bone.childbase, r_bones);
  }
}

static void export_bones(const FbxExportContext &ctx,
                         const Object &armature,
                         const ListBaseT<Bone> &bones,
                         const Set<const Bone *> *exported_bones,
                         const bool static_rest,
                         ufbxw_node parent,
                         FbxExportArmature &bone_nodes)
{
  ufbxw_scene *fbx = ctx.fbx;
  const bPose *pose = armature.pose;
  for (const Bone &bone : bones) {
    if (exported_bones && !exported_bones->contains(&bone)) {
      continue;
    }
    const ufbxw_node node = create_bone_node(fbx, bone.name, parent);
    if (bone.parent && bone.inherit_scale_mode == BONE_INHERIT_SCALE_NONE) {
      ufbxw_node_set_inherit_type(fbx, node, UFBXW_INHERIT_TYPE_IGNORE_PARENT_SCALE);
    }
    set_local_transform(fbx,
                        node,
                        static_rest ? export_bone_rest_local_matrix(ctx, bone) :
                                      export_bone_local_matrix(ctx, bone, pose));
    if (const bPoseChannel *pchan = BKE_pose_channel_find_name(pose, bone.name)) {
      export_custom_properties(ctx, node.id, armature, *pchan);
    }
    bone_nodes.bone_indices.add_new(bone.name, bone_nodes.bones.size());
    bone_nodes.bones.append({&bone, node});

    const int64_t exported_num = bone_nodes.bones.size();
    export_bones(ctx, armature, bone.childbase, exported_bones, static_rest, node, bone_nodes);
    if (ctx.params.add_leaf_bones && bone_nodes.bones.size() == exported_num) {
      /* Static child at the bone tail, so that importers know the length of the last bone. */
      const std::string leaf_name = std::string(bone.name) + "_end";
      const ufbxw_node leaf = create_bone_node(fbx, leaf_name.c_str(), node);
      set_local_transform(
          fbx, leaf, convert_bone_local(ctx, math::from_location<float4x4>({0, bone.length, 0})));
    }
  }
}

float4x4 export_local_matrix(const FbxExportContext &ctx,
                             const FbxExportNode &record,
                             ufbxw_node *r_parent)
{
  ufbxw_node parent = ufbxw_null_node;
  float4x4 parent_world = float4x4::identity();

  /* Skin clusters provide the link to the armature, other parents are kept. */
  if (record.parent_index >= 0 && !record.is_skinned_to(record.parent_index)) {
    const FbxExportNode &parent_record = ctx.nodes[record.parent_index];
    parent = parent_record.fnode;
    parent_world = export_world_matrix(ctx, parent_record);
    if ((record.object->partype & PARTYPE) == PARBONE &&
        record.object->parent == parent_record.object)
    {
      if (const auto *bones = ctx.armature_bones.lookup_ptr(record.parent_index)) {
        if (const FbxExportBone *bone = bones->lookup_bone(record.object->parsubstr)) {
          parent = bone->node;
          /* FBX children are relative to the bone head. */
          const bPose *pose = ctx.get_evaluated_object(record.parent_index)->pose;
          parent_world = ctx.axis_conversion * export_node_matrix(parent_record) *
                         bone_pose_matrix(*bone->bone, pose) * ctx.node_frame;
        }
      }
    }
  }
  if (r_parent) {
    *r_parent = parent;
  }
  float4x4 parent_inverse;
  invert_m4_m4_safe(parent_inverse.ptr(), parent_world.ptr());
  return parent_inverse * export_world_matrix(ctx, record);
}

void export_transforms(FbxExportContext &ctx)
{
  for (const int64_t i : ctx.nodes.index_range()) {
    const FbxExportNode &record = ctx.nodes[i];
    if (record.export_data && record.object->type == OB_ARMATURE) {
      const bArmature *armature = id_cast<const bArmature *>(record.object->data);
      Set<const Bone *> deform_bones;
      if (ctx.params.only_deform_bones) {
        collect_deform_bones(armature->bonebase, deform_bones);
      }
      export_bones(ctx,
                   *ctx.get_evaluated_object(i),
                   armature->bonebase,
                   ctx.params.only_deform_bones ? &deform_bones : nullptr,
                   export_bones_static_rest(ctx, i),
                   record.fnode,
                   ctx.armature_bones.lookup_or_add_default(i));
    }
  }

  for (const FbxExportNode &record : ctx.nodes) {
    ufbxw_node parent;
    const float4x4 local = export_local_matrix(ctx, record, &parent);
    ufbxw_node_set_parent(ctx.fbx, record.fnode, parent);
    set_local_transform(ctx.fbx, record.fnode, local);
  }

  /* Armatures without skinned meshes have no skin clusters to carry the rest pose, so write it as
   * a bind pose of the armature and its bones. Some importers read it, others only use static
   * transforms, see #export_bones_static_rest. */
  for (const auto item : ctx.armature_bones.items()) {
    const FbxExportNode &armature = ctx.nodes[item.key];
    if (armature.is_skin_armature || item.value.bones.is_empty()) {
      continue;
    }
    const ufbxw_bind_pose pose = ufbxw_create_bind_pose(ctx.fbx);
    ufbxw_set_name(ctx.fbx, pose.id, armature.name.c_str());
    const ufbxw_matrix armature_bind = ufbxw_node_get_global_transform(ctx.fbx, armature.fnode);
    ufbxw_bind_pose_add_node(ctx.fbx, pose, armature.fnode, armature_bind);
    const double4x4 armature_matrix(armature_bind.m);
    for (const FbxExportBone &bone : item.value.bones) {
      const double4x4 bone_bind = armature_matrix *
                                  double4x4(export_bone_rest_matrix(ctx, *bone.bone));
      ufbxw_bind_pose_add_node(ctx.fbx, pose, bone.node, to_fbx_matrix(bone_bind));
    }
  }
}

void export_bones_static_pose(FbxExportContext &ctx)
{
  for (const auto item : ctx.armature_bones.items()) {
    if (!export_bones_static_rest(ctx, item.key)) {
      continue;
    }
    const bPose *pose = ctx.get_evaluated_object(item.key)->pose;
    for (const FbxExportBone &bone : item.value.bones) {
      set_local_transform(ctx.fbx, bone.node, export_bone_local_matrix(ctx, *bone.bone, pose));
    }
  }
}

}  // namespace blender::io::fbx
