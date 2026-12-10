/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#ifdef GPU_SHADER
#  pragma once
#  include "gpu_shader_compat.hh"

#  include "draw_object_infos_infos.hh"
#  include "draw_view_infos.hh"
#  include "overlay_common_infos.hh"
#endif

#include "gpu_shader_create_info.hh"

GPU_SHADER_INTERFACE_INFO(overlay_surface_stripes_iface)
SMOOTH(float3, world_pos)
SMOOTH(float3, world_nor)
SMOOTH(float3, object_pos)
SMOOTH(float2, surf_uv)
FLAT(float, surf_id)
GPU_SHADER_INTERFACE_END()

GPU_SHADER_CREATE_INFO(overlay_surface_stripes_base)
VERTEX_IN(0, float3, pos)
/* Knot-domain parameter of this corner, and the surface index in analysis_buf. */
VERTEX_IN(1, float4, uv_id)
/* Fallback normal when the ray misses the Bézier patch. */
VERTEX_IN(2, float4, nor)
VERTEX_OUT(overlay_surface_stripes_iface)
PUSH_CONSTANT(int, analysis_mode)
PUSH_CONSTANT(float, stripe_count)
/* World direction of the analysis light; zero follows the view. */
PUSH_CONSTANT(float3, light_dir)
/* NDC depth pulled toward the eye so the overlay passes the solid-mesh depth test. */
PUSH_CONSTANT(float, depth_bias)
/* Object diagonal, the ray-hit tolerance scales with it. */
PUSH_CONSTANT(float, surf_diag)
STORAGE_BUF(0, read, float4, analysis_buf[])
VERTEX_SOURCE("overlay_surface_stripes_vert.glsl")
FRAGMENT_SOURCE("overlay_surface_stripes_frag.glsl")
FRAGMENT_OUT(0, float4, frag_color)
ADDITIONAL_INFO(draw_view)
ADDITIONAL_INFO(draw_globals)
/* Fragment ray is in object space; the vertex stage must forward the resource id. */
ADDITIONAL_INFO(draw_resource_id_varying)
GPU_SHADER_CREATE_END()

/* clang-format off */
CREATE_INFO_VARIANT(overlay_surface_stripes, overlay_surface_stripes_base, draw_modelmat)
CREATE_INFO_VARIANT(overlay_surface_stripes_clipped, overlay_surface_stripes, drw_clipped)
/* clang-format on */

GPU_SHADER_INTERFACE_INFO(overlay_surface_analysis_color_iface)
SMOOTH(float4, final_color)
GPU_SHADER_INTERFACE_END()

GPU_SHADER_CREATE_INFO(overlay_surface_analysis_fill_base)
VERTEX_IN(0, float3, pos)
VERTEX_IN(1, float4, color)
VERTEX_OUT(overlay_surface_analysis_color_iface)
VERTEX_SOURCE("overlay_surface_analysis_fill_vert.glsl")
FRAGMENT_SOURCE("overlay_surface_analysis_fill_frag.glsl")
FRAGMENT_OUT(0, float4, frag_color)
ADDITIONAL_INFO(draw_view)
ADDITIONAL_INFO(draw_globals)
GPU_SHADER_CREATE_END()

/* clang-format off */
CREATE_INFO_VARIANT(overlay_surface_analysis_fill, overlay_surface_analysis_fill_base, draw_modelmat)
CREATE_INFO_VARIANT(overlay_surface_analysis_fill_clipped, overlay_surface_analysis_fill, drw_clipped)
/* clang-format on */

GPU_SHADER_CREATE_INFO(overlay_surface_analysis_line_base)
VERTEX_IN(0, float3, pos)
VERTEX_IN(1, float4, color)
VERTEX_OUT(overlay_surface_analysis_color_iface)
VERTEX_SOURCE("overlay_surface_analysis_line_vert.glsl")
FRAGMENT_SOURCE("overlay_surface_analysis_line_frag.glsl")
FRAGMENT_OUT(0, float4, frag_color)
FRAGMENT_OUT(1, float4, line_output)
ADDITIONAL_INFO(draw_view)
ADDITIONAL_INFO(draw_globals)
GPU_SHADER_CREATE_END()

/* clang-format off */
CREATE_INFO_VARIANT(overlay_surface_analysis_line, overlay_surface_analysis_line_base, draw_modelmat)
CREATE_INFO_VARIANT(overlay_surface_analysis_line_clipped, overlay_surface_analysis_line, drw_clipped)
/* clang-format on */

/* NURBS boundary edges. Writes line data so the overlay anti-aliasing pass smooths them
 * like mesh wires. */
GPU_SHADER_INTERFACE_INFO(overlay_nurbs_edge_iface)
FLAT(float4, final_color)
FLAT(float2, edge_start)
NO_PERSPECTIVE(float2, edge_pos)
GPU_SHADER_INTERFACE_END()

GPU_SHADER_CREATE_INFO(overlay_nurbs_edge_base)
PUSH_CONSTANT(float, ndc_offset_factor)
VERTEX_IN(0, float3, pos)
VERTEX_IN(1, float4, color)
VERTEX_OUT(overlay_nurbs_edge_iface)
VERTEX_SOURCE("overlay_nurbs_edge_vert.glsl")
FRAGMENT_SOURCE("overlay_nurbs_edge_frag.glsl")
FRAGMENT_OUT(0, float4, frag_color)
FRAGMENT_OUT(1, float4, line_output)
ADDITIONAL_INFO(draw_view)
ADDITIONAL_INFO(draw_globals)
GPU_SHADER_CREATE_END()

/* clang-format off */
CREATE_INFO_VARIANT(overlay_nurbs_edge, overlay_nurbs_edge_base, draw_modelmat)
CREATE_INFO_VARIANT(overlay_nurbs_edge_clipped, overlay_nurbs_edge, drw_clipped)
/* clang-format on */
