/* SPDX-FileCopyrightText: 2025 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#pragma once

#include "BLI_enum_flags.hh"
#include "BLI_path_utils.hh"

#include "DEG_depsgraph.hh"

#include "DNA_ID.h"

#include "IO_orientation.hh"

namespace blender {

struct Mesh;
struct bContext;
struct ReportList;

/**
 * Behavior when the name of an imported material
 * conflicts with an existing material.
 */
enum class eFBXMtlNameCollisionMode {
  MakeUnique = 0,
  ReferenceExisting = 1,
};

enum class eFBXVertexColorMode {
  None = 0,
  sRGB = 1,
  Linear = 2,
};

struct FBXImportParams {
  char filepath[FILE_MAX] = "";
  float global_scale = 1.0f;
  bool bake_space_transform = false;
  bool use_manual_orientation = false;
  eIOAxis forward_axis = IO_AXIS_NEGATIVE_Z; /* Only used for use_manual_orientation. */
  eIOAxis up_axis = IO_AXIS_Y;               /* Only used for use_manual_orientation. */
  eFBXMtlNameCollisionMode mtl_name_collision_mode = eFBXMtlNameCollisionMode::MakeUnique;
  eFBXVertexColorMode vertex_colors = eFBXVertexColorMode::sRGB;
  bool validate_meshes = true;
  bool use_custom_normals = true;
  bool import_subdivision = false;
  bool use_custom_props = true;
  bool props_enum_as_string = true;
  bool ignore_leaf_bones = false;
  bool auto_bone_orientation = true;

  bool use_anim = true;
  float anim_offset = 1.0f;

  ReportList *reports = nullptr;
};

enum class eFBXSmoothingMode {
  Normals = 0,
  Face = 1,
  Edge = 2,
  SmoothingGroup = 3,
};

enum class eFBXTextureMode {
  Relative = 0,
  Absolute = 1,
  Copy = 2,
  Embed = 3,
};

enum class eFBXSceneUnits {
  Meters = 0,
  Kilometers = 1,
  Centimeters = 2,
  Millimeters = 3,
  Inches = 4,
  Feet = 5,
  Yards = 6,
};

enum class eFBXObjectTypes {
  None = 0,
  Mesh = 1 << 0,
  Armature = 1 << 1,
  Light = 1 << 2,
  Camera = 1 << 3,
  Empty = 1 << 4,
  Other = 1 << 5,
  All = Mesh | Armature | Light | Camera | Empty | Other,
};
ENUM_OPERATORS(eFBXObjectTypes)

enum class eFBXAnimationMode {
  Scene = 0,
  Actions = 1,
};

struct FBXExportParams {
  char filepath[FILE_MAX] = "";          /* Full path to the destination file. */
  char collection[MAX_ID_NAME - 2] = ""; /* Used for collection exports. */
  bool ascii_format = false;
  bool selected_objects_only = false;
  bool visible_objects_only = false;
  bool export_custom_properties = true;
  eFBXObjectTypes object_types = eFBXObjectTypes::All;

  eIOAxis forward_axis = IO_AXIS_NEGATIVE_Z;
  eIOAxis up_axis = IO_AXIS_Y;
  float global_scale = 1.0f;
  eFBXSceneUnits scene_units = eFBXSceneUnits::Centimeters;
  bool bake_axis_conversion = false;

  bool export_animation = true;
  eFBXAnimationMode animation_mode = eFBXAnimationMode::Actions;
  bool animation_slide_to_zero = true; /* Actions mode only. */
  float animation_frame_step = 1.0f;

  eFBXSmoothingMode smoothing = eFBXSmoothingMode::Normals;
  bool apply_modifiers = true;
  bool export_subdivision = false;
  bool export_tangents = false;
  bool export_loose_edges = false;
  bool triangulate_meshes = false;
  eFBXTextureMode texture_mode = eFBXTextureMode::Relative;

  bool only_deform_bones = false;
  bool add_leaf_bones = true;

  eEvaluationMode evaluation_mode = DAG_EVAL_VIEWPORT;
  eFBXVertexColorMode vertex_colors = eFBXVertexColorMode::sRGB;
  ReportList *reports = nullptr;
};

void FBX_import(bContext *C, const FBXImportParams &params);
void FBX_export(bContext *C, const FBXExportParams &params);

}  // namespace blender
