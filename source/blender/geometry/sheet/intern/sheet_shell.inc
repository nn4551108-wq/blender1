/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Shell topology on top of #CurveSheetFace: vertices, imprint (MEV/MEF), boolean classification, face pull, and edge picking. This file is the entry point; the fragments below hold one functional area each.
 * Included by sheet_kernel.cc.
 */
#include "sheet_shell_types.inc"
#include "sheet_shell_fwd.inc"
#include "sheet_shell_intersections.inc"
#include "sheet_shell_uv_trim_sync.inc"
#include "sheet_patch_map.inc"
#include "sheet_shell_basis.inc"
#include "sheet_shell_imprint_closed.inc"
#include "sheet_shell_imprint_open.inc"
#include "sheet_shell_imprint_loop.inc"
#include "sheet_shell_region_probe.inc"
#include "sheet_shell_coplanar.inc"
#include "sheet_shell_merge_cylinder.inc"
#include "sheet_shell_copy.inc"
#include "sheet_shell_boolean.inc"
#include "sheet_shell_slice.inc"
#include "sheet_shell_fillet.inc"
#include "sheet_shell_pull_face.inc"
