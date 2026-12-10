/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

#include "editcurve_sheet_shell_types_ed.inc"
#include "editcurve_sheet_shell_fwd_ed.inc"
#include "editcurve_sheet_shell_uv_trim_sync_ed.inc"
#include "editcurve_sheet_shell_basis_ed.inc"
#include "editcurve_sheet_shell_imprint_open_ed.inc"
#include "editcurve_sheet_shell_imprint_loop_ed.inc"
#include "editcurve_sheet_shell_region_probe_ed.inc"
#include "editcurve_sheet_shell_boolean_ed.inc"
#include "editcurve_sheet_shell_pull_face_ed.inc"
#include "editcurve_sheet_shell_select.inc"
