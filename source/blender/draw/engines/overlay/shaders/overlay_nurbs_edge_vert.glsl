/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/overlay_surface_analysis_infos.hh"

VERTEX_SHADER_CREATE_INFO(overlay_nurbs_edge_base)
VERTEX_SHADER_CREATE_INFO(draw_modelmat)

#include "draw_model_lib.glsl"
#include "draw_view_clipping_lib.glsl"
#include "draw_view_lib.glsl"

void main()
{
  float3 world_pos = drw_point_object_to_world(pos);
  gl_Position = drw_point_world_to_homogenous(world_pos);
  /* Same depth offset as edit mesh edges. The line lies on the surface, and near the
   * silhouette of a cap or wall the surface depth changes faster than the view-ray lift
   * on the CPU covers, which broke the rim into dashes. */
  gl_Position.z -= ndc_offset_factor;
  /* Screen position for the line anti-aliasing pass, same as the wire overlays. */
  edge_start = edge_pos = ((gl_Position.xy / gl_Position.w) * 0.5f + 0.5f) *
                          uniform_buf.size_viewport;
  final_color = color;
  view_clipping_distances(world_pos);
}
