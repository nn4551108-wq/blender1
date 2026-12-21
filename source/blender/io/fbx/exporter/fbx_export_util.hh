/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "BLI_map.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_set.hh"
#include "BLI_string_ref.hh"
#include "BLI_utility_mixins.hh"
#include "BLI_vector.hh"
#include "IO_abstract_hierarchy_iterator.h"
#include "IO_fbx.hh"
#include "ufbx_write.h"

#include "fbx_export_mesh.hh"

namespace blender {
struct Bone;
struct ID;
struct IDProperty;
struct Image;
struct Key;
struct Material;
struct PackedFile;
struct bPoseChannel;
}  // namespace blender

namespace blender::io::fbx {

struct FbxExportBone {
  const Bone *bone;
  ufbxw_node node;
};

/* Exported bones of one armature, in hierarchy order. */
struct FbxExportArmature {
  Vector<FbxExportBone> bones;
  Map<StringRef, int64_t> bone_indices; /* Bone name -> index into #bones. */

  const FbxExportBone *lookup_bone(const StringRef name) const
  {
    const int64_t *index = this->bone_indices.lookup_ptr(name);
    return index ? &this->bones[*index] : nullptr;
  }
};

/* Blend shape channels written for the meshes of one shape key datablock. */
struct FbxExportShapeKey {
  const Key *key; /* Original datablock. */
  Vector<FbxExportShape> channels;
};

/* A property of an exported FBX element that can be animated, with its current value in exported
 * units. */
struct FbxAnimatableValue {
  const char *name = nullptr;
  int components = 1;
  double3 value = double3(0.0);
  double unit = 1.0;
  double curve_scale = 1.0;
};

/* Writes the current values as static properties of the element. */
void write_static_values(ufbxw_scene *fbx, ufbxw_id element, Span<FbxAnimatableValue> values);

struct FbxSkinArmature {
  int64_t index; /* Armature in FbxExportContext::nodes. */
  std::string mask_group;
  bool invert_mask;
};

struct FbxExportNode {
  Object *object = nullptr; /* Original object, also for instances. */
  /* Evaluated mesh shown by a geometry instance instead of the object's own data. Only valid until
   * the depsgraph is evaluated again, i.e. during the first part of #export_object_data. */
  const Mesh *instance_mesh = nullptr;
  std::string name;
  int64_t parent_index = -1; /* Index into FbxExportContext::nodes, or -1 for roots. */
  bool export_data = false;
  /* Created by an instancer, so its world matrix is only known to the hierarchy iterator. */
  bool is_instance = false;
  /* Visibility for the export evaluation mode, updated together with #matrix_world. */
  bool visible = true;
  float4x4 matrix_world = float4x4::identity();
  ufbxw_node fnode = {};
  Vector<FbxSkinArmature> skin_armatures;
  /* Armature that is in #skin_armatures of some node. */
  bool is_skin_armature = false;

  bool is_skinned_to(const int64_t index) const
  {
    for (const FbxSkinArmature &skin : skin_armatures) {
      if (skin.index == index) {
        return true;
      }
    }
    return false;
  }
};

struct FbxExportContext : NonCopyable, NonMovable {
  Main *bmain;
  Depsgraph *depsgraph;
  const FBXExportParams &params;
  ufbxw_scene *fbx;

  /* Meters per unit of the exported file. */
  double meters_per_unit = 1.0;
  /* Blender lengths to exported lengths: the global scale and the unit conversion. */
  float length_scale = 1.0f;
  /* Rotation from Blender space to the exported axes. */
  float3x3 axis_rotation = float3x3::identity();
  /* Blender world space to exported world space: the length scale and axis rotation. */
  float4x4 axis_conversion = float4x4::identity();
  /* Right-multiplied to node world matrices in exported space. This keeps the part of the
   * conversion that is baked (the unit conversion, or all of it with Bake Axis Conversion) out of
   * node local spaces, so that it ends up in the node data instead. */
  float4x4 node_frame = float4x4::identity();
  float4x4 node_frame_inv = float4x4::identity();
  /* Same for camera and light nodes, which keep the FBX conventions of their attributes. */
  float4x4 attribute_frame = float4x4::identity();
  /* The baked part of the conversion, applied to exported geometry. */
  FbxGeometryTransform geometry_transform;
  Vector<FbxExportNode> nodes;
  Map<ObjectIdentifier, int64_t> node_indices;

  /* Armature index in nodes -> exported bones. */
  Map<int64_t, FbxExportArmature> armature_bones;

  /* Object index in nodes -> exported camera or light attribute, for animation. */
  Map<int64_t, ufbxw_id> node_attributes;

  /* Evaluated material -> exported material. */
  Map<const Material *, ufbxw_material> materials;

  /* Shape key datablocks with blend channels, in export order (a vector rather than a map keyed by
   * pointer, so that animation is written in the same order on every export). */
  Vector<FbxExportShapeKey> shape_keys;
  Map<const Key *, int64_t> shape_key_indices; /* Original datablock -> index into #shape_keys. */

  Map<const Image *, ufbxw_video> image_videos;
  /* Pending texture copies, as pairs of absolute source and destination paths. */
  Set<std::pair<std::string, std::string>> texture_copies;
  /* Reserved destination filenames (lowercase) mapped to the sources copied
   * there (absolute paths or keys of packed images). */
  Map<std::string, std::string> texture_copy_sources;
  /* Pending writes of packed image data, as destination paths and packed files. */
  Vector<std::pair<std::string, const PackedFile *>> packed_texture_writes;
  /* Generated paths (lowercase) of packed images without a file path. */
  Set<std::string> packed_texture_paths;
  /* Contents of embedded image files. */
  Vector<std::unique_ptr<Vector<char>>> embedded_files;
  FbxExportContext(Main *bmain, Depsgraph *depsgraph, const FBXExportParams &params);
  ~FbxExportContext();
  Object *get_evaluated_object(int64_t node_index) const;
};

std::optional<double3> animatable_custom_property_value_get(const IDProperty *prop);

void export_custom_properties(const FbxExportContext &ctx, ufbxw_id element, const ID &id);
/* Custom properties of a pose bone. */
void export_custom_properties(const FbxExportContext &ctx,
                              ufbxw_id element,
                              const Object &armature,
                              const bPoseChannel &pchan);

}  // namespace blender::io::fbx
