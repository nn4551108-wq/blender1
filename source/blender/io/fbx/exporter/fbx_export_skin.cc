/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_skin.hh"
#include "fbx_export_transform.hh"

#include "BKE_deform.hh"
#include "BKE_modifier.hh"
#include "BLI_array.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_memory_utils.hh"
#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_armature_types.h"
#include "DNA_mesh_types.h"
#include "DNA_meshdata_types.h"
#include "DNA_modifier_types.h"
#include "DNA_object_types.h"

namespace blender::io::fbx {

static Object *skin_modifier_target(const ModifierData &modifier)
{
  if (modifier.type != eModifierType_Armature) {
    return nullptr;
  }
  const auto &armature = reinterpret_cast<const ArmatureModifierData &>(modifier);
  return (armature.deformflag & ARM_DEF_VGROUP) && armature.object ?
             DEG_get_original(armature.object) :
             nullptr;
}

void find_skin_armatures(FbxExportContext &ctx)
{
  Map<const Object *, Vector<ObjectIdentifier>> armatures;
  for (const auto item : ctx.node_indices.items()) {
    const FbxExportNode &record = ctx.nodes[item.value];
    if (record.export_data && record.object->type == OB_ARMATURE &&
        !id_cast<const bArmature *>(record.object->data)->bonebase.is_empty())
    {
      armatures.lookup_or_add_default(record.object).append(item.key);
    }
  }
  if (armatures.is_empty()) {
    return;
  }

  for (const auto item : ctx.node_indices.items()) {
    FbxExportNode &record = ctx.nodes[item.value];
    if (!record.export_data || record.object->type != OB_MESH || record.instance_mesh) {
      continue;
    }
    const int mode = ctx.params.evaluation_mode == DAG_EVAL_RENDER ? eModifierMode_Render :
                                                                     eModifierMode_Realtime;
    for (ModifierData &modifier : ctx.get_evaluated_object(item.value)->modifiers) {
      const auto *candidates = armatures.lookup_ptr(skin_modifier_target(modifier));
      if (!candidates ||
          !BKE_modifier_is_enabled(DEG_get_evaluated_scene(ctx.depsgraph), &modifier, mode))
      {
        continue;
      }
      const ObjectIdentifier *armature = nullptr;
      for (const ObjectIdentifier &candidate : *candidates) {
        if (candidate.duplicated_by == item.key.duplicated_by &&
            candidate.persistent_id.is_from_same_instancer_as(item.key.persistent_id))
        {
          armature = &candidate;
          break;
        }
        if (!candidate.duplicated_by) {
          armature = &candidate;
        }
      }
      if (armature) {
        const int64_t armature_index = ctx.node_indices.lookup(*armature);
        if (record.is_skinned_to(armature_index)) {
          continue;
        }
        const auto &amd = reinterpret_cast<const ArmatureModifierData &>(modifier);
        record.skin_armatures.append(
            {armature_index, amd.defgrp_name, bool(amd.deformflag & ARM_DEF_INVERT_VGROUP)});
        ctx.nodes[armature_index].is_skin_armature = true;
      }
    }
  }
}

bool is_skin_modifier(const FbxExportContext &ctx,
                      const FbxExportNode &record,
                      const ModifierData &modifier)
{
  if (const Object *armature = skin_modifier_target(modifier)) {
    for (const FbxSkinArmature &skin : record.skin_armatures) {
      if (ctx.nodes[skin.index].object == armature) {
        return true;
      }
    }
  }
  return false;
}

void evaluate_bind_meshes(const FbxExportContext &ctx)
{
  Set<bArmature *> changed;
  /* Restore armature flags on return. */
  BLI_SCOPED_DEFER([&]() {
    for (bArmature *armature : changed) {
      armature->flag &= ~ARM_RESTPOS;
      if (ctx.params.export_animation) {
        DEG_graph_id_tag_update(ctx.bmain, ctx.depsgraph, &armature->id, 0);
      }
    }
  });

  for (const FbxExportNode &record : ctx.nodes) {
    for (const FbxSkinArmature &skin : record.skin_armatures) {
      bArmature *armature = id_cast<bArmature *>(ctx.nodes[skin.index].object->data);
      if (!(armature->flag & ARM_RESTPOS)) {
        changed.add(armature);
        armature->flag |= ARM_RESTPOS;
        DEG_graph_id_tag_update(ctx.bmain, ctx.depsgraph, &armature->id, 0);
      }
    }
  }
  if (!changed.is_empty()) {
    /* Evaluate the other mesh modifiers on the undeformed rest pose (matches Python exporter).
     * The hierarchy has already captured the original evaluated object transforms. */
    DEG_evaluate_on_refresh(ctx.depsgraph);
  }
}

struct FbxSkinWeights {
  Vector<int32_t> vertices;
  Vector<ufbxw_real> weights;
};

void export_skin(const FbxExportContext &ctx,
                 const FbxExportNode &record,
                 const Mesh &mesh,
                 ufbxw_mesh fmesh,
                 ufbxw_bind_pose pose)
{
  const ufbxw_matrix mesh_bind = ufbxw_node_get_global_transform(ctx.fbx, record.fnode);
  const double4x4 mesh_matrix(mesh_bind.m);
  for (const FbxSkinArmature &binding : record.skin_armatures) {
    const FbxExportNode &armature = ctx.nodes[binding.index];
    const auto &bones = ctx.armature_bones.lookup(binding.index);
    const ufbxw_skin_deformer skin = ufbxw_create_skin_deformer(ctx.fbx, fmesh);
    ufbxw_set_name(ctx.fbx, skin.id, armature.name.c_str());
    ufbxw_skin_deformer_set_bind_pose(ctx.fbx, skin, pose);

    const ufbxw_matrix armature_bind = ufbxw_node_get_global_transform(ctx.fbx, armature.fnode);
    ufbxw_bind_pose_add_node(ctx.fbx, pose, armature.fnode, armature_bind);
    const double4x4 armature_matrix(armature_bind.m);

    /* Index into the armature's bones for each vertex group, or -1. */
    Vector<int64_t> group_bones;
    for (const bDeformGroup &group : mesh.vertex_group_names) {
      const int64_t index = bones.bone_indices.lookup_default(group.name, -1);
      const bool deforms = index >= 0 && !(bones.bones[index].bone->flag & BONE_NO_DEFORM);
      group_bones.append(deforms ? index : -1);
    }

    const int mask_group = BKE_defgroup_name_index(&mesh.vertex_group_names, binding.mask_group);
    Array<FbxSkinWeights> bone_weights(bones.bones.size());
    const Span<MDeformVert> deform_verts = mesh.deform_verts();
    for (const int vertex : deform_verts.index_range()) {
      const MDeformVert &deform = deform_verts[vertex];
      /* Skinning normalizes bone weights, so only fully masked vertices can be safely excluded. */
      if (mask_group >= 0) {
        const float mask = BKE_defvert_find_weight(&deform, mask_group);
        if (mask == (binding.invert_mask ? 1.0f : 0.0f)) {
          continue;
        }
      }
      for (const MDeformWeight &weight : Span(deform.dw, deform.totweight)) {
        if (weight.weight != 0.0f && group_bones.index_range().contains(weight.def_nr) &&
            group_bones[weight.def_nr] >= 0)
        {
          FbxSkinWeights &weights = bone_weights[group_bones[weight.def_nr]];
          weights.vertices.append(vertex);
          weights.weights.append(weight.weight);
        }
      }
    }

    for (const int64_t bone_index : bones.bones.index_range()) {
      const FbxExportBone &bone = bones.bones[bone_index];
      const ufbxw_skin_cluster cluster = ufbxw_create_skin_cluster(ctx.fbx, skin, bone.node);
      ufbxw_set_name(ctx.fbx, cluster.id, bone.bone->name);

      /* Bone nodes store the current pose, skinning binds to the rest pose. */
      const double4x4 bone_bind = armature_matrix *
                                  double4x4(export_bone_rest_matrix(ctx, *bone.bone));
      const ufbxw_matrix link_transform = to_fbx_matrix(bone_bind);
      ufbxw_bind_pose_add_node(ctx.fbx, pose, bone.node, link_transform);
      ufbxw_skin_cluster_set_link_transform(ctx.fbx, cluster, link_transform);

      /* FBX stores the cluster's bind transform relative to the bone. */
      const double4x4 mesh_to_bone = math::invert(bone_bind) * mesh_matrix;
      ufbxw_skin_cluster_set_transform(ctx.fbx, cluster, to_fbx_matrix(mesh_to_bone));

      const FbxSkinWeights &weights = bone_weights[bone_index];
      if (!weights.vertices.is_empty()) {
        const ufbxw_int_buffer indices = ufbxw_copy_int_array(
            ctx.fbx, weights.vertices.data(), weights.vertices.size());
        const ufbxw_real_buffer values = ufbxw_copy_real_array(
            ctx.fbx, weights.weights.data(), weights.weights.size());
        ufbxw_skin_cluster_set_weights(ctx.fbx, cluster, indices, values);
      }
    }
  }
}

}  // namespace blender::io::fbx
