/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_light.hh"

#include "fbx_export_custom_props.hh"

#include <cmath>

#include "BKE_lib_id.hh"
#include "DNA_light_types.h"
#include "DNA_object_types.h"
#include "IMB_colormanagement.hh"

namespace blender::io::fbx {

Vector<FbxAnimatableValue> light_animatable_values_get(const Light &light)
{
  float3 color(light.r, light.g, light.b);
  if (light.mode & LA_USE_TEMPERATURE) {
    float temperature[4];
    IMB_colormanagement_blackbody_temperature_to_rgb(temperature, light.temperature);
    color *= float3(temperature);
  }
  /* Bake exposure into the intensity, since other apps might not understand a non-standard
   * "Exposure" property. FBX intensity is in percent. */
  const double intensity = light.energy * 100.0 * std::pow(2.0, light.exposure);
  Vector<FbxAnimatableValue> values = {{"Color", 3, double3(color)},
                                       {"Intensity", 1, double3(intensity, 0.0, 0.0)}};
  if (light.type == LA_SPOT) {
    const double outer = RAD2DEG(double(light.spotsize));
    values.append({"OuterAngle", 1, double3(outer, 0.0, 0.0)});
    values.append({"InnerAngle", 1, double3(outer * (1.0 - light.spotblend), 0.0, 0.0)});
  }
  return values;
}

ufbxw_light export_light(FbxExportContext &ctx, const FbxExportNode &record, const Object &object)
{
  const Light &light = *id_cast<const Light *>(object.data);
  const ufbxw_light flight = ufbxw_create_light(ctx.fbx, record.fnode);
  ufbxw_set_name(ctx.fbx, flight.id, BKE_id_name(light.id));
  ufbxw_light_type type = UFBXW_LIGHT_POINT;
  switch (light.type) {
    case LA_SUN:
      type = UFBXW_LIGHT_DIRECTIONAL;
      break;
    case LA_SPOT:
      type = UFBXW_LIGHT_SPOT;
      break;
    case LA_AREA:
      type = UFBXW_LIGHT_AREA;
      break;
    default:
      break;
  }
  ufbxw_light_set_type(ctx.fbx, flight, type);
  write_static_values(ctx.fbx, flight.id, light_animatable_values_get(light));
  ufbxw_light_set_decay(ctx.fbx, flight, UFBXW_LIGHT_DECAY_QUADRATIC);
  ufbxw_set_bool(ctx.fbx, flight.id, "CastShadows", light.mode & LA_SHADOW);

  /* Properties below were exported by Python exporter as well, so do the same. */
  ufbxw_set_real(ctx.fbx, flight.id, "DecayStart", 25.0 * ctx.length_scale);
  ufbxw_set_vec3(ctx.fbx, flight.id, "ShadowColor", {0, 0, 0});
  ufbxw_add_bool(ctx.fbx, flight.id, "CastLight", UFBXW_PROP_TYPE_BOOL, true);

  /* TODO: Area size/shape, point radius, sun angle, light linking and node shaders need
   * FBX mappings and importer support. The importer currently treats area lights as points. */
  export_custom_properties(ctx, flight.id, light.id);
  return flight;
}

}  // namespace blender::io::fbx
