/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/overlay_surface_analysis_infos.hh"

VERTEX_SHADER_CREATE_INFO(overlay_surface_stripes_base)
VERTEX_SHADER_CREATE_INFO(draw_modelmat)

#include "draw_model_lib.glsl"
#include "draw_view_clipping_lib.glsl"
#include "draw_view_lib.glsl"

void main()
{
  /* Fragment-side object transforms read this. Without it the ray is in the wrong space and the
   * surface projection fails, so the stripes fall back to the interpolated mesh normal. */
  drw_ResourceID_iface.resource_id = drw_resource_id_raw();
  object_pos = pos;
  surf_uv = uv_id.xy;
  surf_id = uv_id.z;
  world_pos = drw_point_object_to_world(pos);
  world_nor = drw_normal_object_to_world(nor.xyz);
  gl_Position = drw_point_world_to_homogenous(world_pos);
  gl_Position.z -= depth_bias * gl_Position.w;
  view_clipping_distances(world_pos);
}
