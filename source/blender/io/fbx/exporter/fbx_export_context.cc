/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_context.hh"
#include "fbx_export_transform.hh"

#include "BLI_math_matrix.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_scene_types.h"

namespace blender::io::fbx {

void write_static_values(ufbxw_scene *fbx, const ufbxw_id element, Span<FbxAnimatableValue> values)
{
  for (const FbxAnimatableValue &value : values) {
    if (value.components == 3) {
      ufbxw_set_vec3(fbx, element, value.name, {value.value.x, value.value.y, value.value.z});
    }
    else {
      ufbxw_set_real(fbx, element, value.name, value.value.x);
    }
  }
}

static double fbx_meters_per_unit(const eFBXSceneUnits units)
{
  switch (units) {
    case eFBXSceneUnits::Meters:
      return 1.0;
    case eFBXSceneUnits::Kilometers:
      return 1000.0;
    case eFBXSceneUnits::Centimeters:
      return 0.01;
    case eFBXSceneUnits::Millimeters:
      return 0.001;
    case eFBXSceneUnits::Inches:
      return 0.0254;
    case eFBXSceneUnits::Feet:
      return 0.3048;
    case eFBXSceneUnits::Yards:
      return 0.9144;
  }
  return 1.0;
}

FbxExportContext::FbxExportContext(Main *bmain,
                                   Depsgraph *depsgraph,
                                   const FBXExportParams &params)
    : bmain(bmain), depsgraph(depsgraph), params(params)
{
  this->meters_per_unit = fbx_meters_per_unit(params.scene_units);
  const Scene *scene = DEG_get_input_scene(depsgraph);

  /* Blender units to file units. Unlike the global scale, it is always baked into data,
   * so that root nodes do not get a scale. */
  const double scene_unit_meters = scene->unit.system == USER_UNIT_NONE ?
                                       1.0 :
                                       double(scene->unit.scale_length);
  const float unit_scale = float(scene_unit_meters / this->meters_per_unit);
  this->length_scale = params.global_scale * unit_scale;

  this->axis_rotation = export_axis_rotation(params);
  this->axis_conversion = math::from_scale<float4x4>(float3(this->length_scale)) *
                          float4x4(this->axis_rotation);
  /* The baked part of the conversion. */
  const float baked_scale = params.bake_axis_conversion ? this->length_scale : unit_scale;
  const float3x3 baked_rotation = params.bake_axis_conversion ? this->axis_rotation :
                                                                float3x3::identity();
  this->node_frame_inv = math::from_scale<float4x4>(float3(baked_scale)) *
                         float4x4(baked_rotation);
  this->node_frame = math::invert(this->node_frame_inv);
  this->attribute_frame = math::from_scale<float4x4>(float3(1.0f / baked_scale));
  this->geometry_transform = {baked_scale * baked_rotation, baked_rotation};
  ufbxw_scene_opts options = {};
  options.no_default_anim_stack = !params.export_animation ||
                                  params.animation_mode == eFBXAnimationMode::Actions;
  options.no_default_anim_layer = options.no_default_anim_stack;
  this->fbx = ufbxw_create_scene(&options);
}

FbxExportContext::~FbxExportContext()
{
  if (this->fbx) {
    ufbxw_free_scene(this->fbx);
  }
}

Object *FbxExportContext::get_evaluated_object(int64_t node_index) const
{
  return DEG_get_evaluated(this->depsgraph, this->nodes[node_index].object);
}

}  // namespace blender::io::fbx
