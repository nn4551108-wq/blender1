/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "infos/overlay_surface_analysis_infos.hh"

FRAGMENT_SHADER_CREATE_INFO(overlay_surface_analysis_line_base)

void main()
{
  frag_color = final_color;
  frag_color.rgb *= frag_color.a;
  line_output = float4(0.0f);
}
