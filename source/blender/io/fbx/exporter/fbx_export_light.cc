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

void export_light(FbxExportContext &ctx, const FbxExportNode &record, const Object &object)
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
  float color[4] = {light.r, light.g, light.b, 1};
  if (light.mode & LA_USE_TEMPERATURE) {
    float temperature[4];
    IMB_colormanagement_blackbody_temperature_to_rgb(temperature, light.temperature);
    for (const int i : IndexRange(3)) {
      color[i] *= temperature[i];
    }
  }
  ufbxw_light_set_color(ctx.fbx, flight, {color[0], color[1], color[2]});
  /* Bake exposure into the intensity, since other apps might not understand
   * a non-standard "Exposure" property. */
  ufbxw_light_set_intensity(ctx.fbx, flight, light.energy * 100.0 * std::pow(2.0, light.exposure));
  ufbxw_light_set_decay(ctx.fbx, flight, UFBXW_LIGHT_DECAY_QUADRATIC);
  ufbxw_set_bool(ctx.fbx, flight.id, "CastShadows", light.mode & LA_SHADOW);
  if (light.type == LA_SPOT) {
    ufbxw_light_set_outer_angle(ctx.fbx, flight, RAD2DEGF(light.spotsize));
    ufbxw_light_set_inner_angle(
        ctx.fbx, flight, RAD2DEGF(light.spotsize * (1.0f - light.spotblend)));
  }

  /* Properties below were exported by Python exporter as well, so do the same. */
  ufbxw_set_real(ctx.fbx, flight.id, "DecayStart", 25.0 * ctx.length_scale);
  ufbxw_set_vec3(ctx.fbx, flight.id, "ShadowColor", {0, 0, 0});
  ufbxw_add_bool(ctx.fbx, flight.id, "CastLight", UFBXW_PROP_TYPE_BOOL, true);

  /* TODO: Area size/shape, point radius, sun angle, light linking and node shaders need
   * FBX mappings and importer support. The importer currently treats area lights as points. */
  export_custom_properties(ctx, flight.id, light.id);
}

}  // namespace blender::io::fbx
