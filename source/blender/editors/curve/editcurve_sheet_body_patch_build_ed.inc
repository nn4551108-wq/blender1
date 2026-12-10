/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_patch_build.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/** Drop patch scratch buffers. Called while the rest of Blender is still alive. */
void ed_sheet_patch_cache_exit()
{
  patch_hole_want().clear_and_shrink();
  patch_edge_levels().clear();
}
