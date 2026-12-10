/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/overlay_surface_analysis_infos.hh"

FRAGMENT_SHADER_CREATE_INFO(overlay_nurbs_edge_base)

#include "overlay_common_lib.glsl"

void main()
{
  frag_color = final_color;
  line_output = pack_line_data(gl_FragCoord.xy, edge_start, edge_pos);
}
