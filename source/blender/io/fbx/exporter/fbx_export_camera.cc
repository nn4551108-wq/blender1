/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_camera.hh"

#include "fbx_export_custom_props.hh"
#include "fbx_export_transform.hh"

#include "BKE_camera.h"
#include "BKE_lib_id.hh"
#include "BLI_math_vector.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_camera_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"

namespace blender::io::fbx {

constexpr double mm_to_inch = 1.0 / 25.4;

Vector<FbxAnimatableValue> camera_animatable_values_get(const FbxExportContext &ctx,
                                                        const Object &object)
{
  const Camera &camera = *id_cast<const Camera *>(object.data);
  const double scale = ctx.length_scale;
  const double film_width = camera.sensor_x * mm_to_inch;
  const auto real = [](const char *name,
                       const double value,
                       const double unit = 1.0,
                       const double curve_scale = 1.0) {
    return FbxAnimatableValue{name, 1, double3(value, 0.0, 0.0), unit, curve_scale};
  };
  return {
      real("FocalLength", camera.lens),
      /* Match Python exporter (animated focus distance in mm). */
      real("FocusDistance", BKE_camera_object_dof_distance(&object) * scale, scale, 1000.0),
      real("NearPlane", camera.clip_start * scale, scale),
      real("FarPlane", camera.clip_end * scale, scale),
      real("FilmOffsetX", film_width * camera.shiftx),
      real("FilmOffsetY", film_width * camera.shifty),
      /* Match Python exporter and importers: ortho scale is unit-less. */
      real("OrthoZoom", camera.ortho_scale),
  };
}

ufbxw_camera export_camera(FbxExportContext &ctx,
                           const FbxExportNode &record,
                           const Object &object)
{
  const Camera &camera = *id_cast<const Camera *>(object.data);
  const RenderData &render = DEG_get_evaluated_scene(ctx.depsgraph)->r;
  const ufbxw_camera fcamera = ufbxw_create_camera(ctx.fbx, record.fnode);
  const ufbxw_id id = fcamera.id;
  ufbxw_set_name(ctx.fbx, id, BKE_id_name(camera.id));

  const float4x4 matrix = export_world_matrix(ctx, record);
  const double scale = ctx.length_scale;
  const float3 position = matrix.location();
  const float3 up = math::normalize(matrix.y_axis());
  const float3 interest = position + math::normalize(matrix.x_axis());
  ufbxw_set_vec3(ctx.fbx, id, "Position", {position.x, position.y, position.z});
  ufbxw_set_vec3(ctx.fbx, id, "UpVector", {up.x, up.y, up.z});
  ufbxw_set_vec3(ctx.fbx, id, "InterestPosition", {interest.x, interest.y, interest.z});

  ufbxw_set_int(ctx.fbx, id, "AspectRatioMode", 2); /* Fixed resolution. */
  ufbxw_set_real(ctx.fbx, id, "AspectWidth", render.xsch);
  ufbxw_set_real(ctx.fbx, id, "AspectHeight", render.ysch);
  ufbxw_set_real(ctx.fbx, id, "PixelAspectRatio", double(render.xasp) / render.yasp);
  const double film_width = camera.sensor_x * mm_to_inch;
  const double film_height = camera.sensor_y * mm_to_inch;
  ufbxw_set_real(ctx.fbx, id, "FilmWidth", film_width);
  ufbxw_set_real(ctx.fbx, id, "FilmHeight", film_height);
  ufbxw_set_real(ctx.fbx, id, "FilmAspectRatio", film_width / film_height);
  ufbxw_set_int(ctx.fbx, id, "ApertureMode", 3); /* Focal length. */
  ufbxw_set_int(ctx.fbx, id, "GateFit", camera.sensor_fit == CAMERA_SENSOR_FIT_VERT ? 1 : 2);
  const double angle_x = RAD2DEG(2.0 * atan(camera.sensor_x / (2.0 * camera.lens)));
  const double angle_y = RAD2DEG(2.0 * atan(camera.sensor_y / (2.0 * camera.lens)));
  ufbxw_set_real(ctx.fbx, id, "FieldOfView", angle_x);
  ufbxw_set_real(ctx.fbx, id, "FieldOfViewX", angle_x);
  ufbxw_set_real(ctx.fbx, id, "FieldOfViewY", angle_y);
  ufbxw_set_bool(ctx.fbx, id, "UseDepthOfField", camera.dof.flag & CAM_DOF_ENABLED);
  ufbxw_set_int(ctx.fbx, id, "CameraProjectionType", camera.type == CAM_ORTHO ? 1 : 0);
  write_static_values(ctx.fbx, id, camera_animatable_values_get(ctx, object));

  /* Properties below were exported by Python exporter as well, so do the same. */
  ufbxw_set_vec3(ctx.fbx, id, "BackgroundColor", {0, 0, 0});
  ufbxw_set_bool(ctx.fbx, id, "DisplayTurnTableIcon", true);
  ufbxw_set_real(ctx.fbx, id, "SafeAreaAspectRatio", double(render.xsch) / render.ysch);
  ufbxw_set_int(ctx.fbx, id, "BackPlaneDistanceMode", 1); /* Relative to camera. */
  ufbxw_set_real(ctx.fbx, id, "BackPlaneDistance", camera.clip_end * scale);

  /* TODO: Panorama projection, aperture shape/f-stop, background images and stereo settings
   * need ufbx mapping and importer support. */
  export_custom_properties(ctx, id, camera.id);
  return fcamera;
}

}  // namespace blender::io::fbx
