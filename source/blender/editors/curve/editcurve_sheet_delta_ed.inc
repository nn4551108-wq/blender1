/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_delta.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/** While one lives, an operation works on a sheet it will put back: its stages are not audited
 * (#SheetKernelState::delta_quiet). */
struct SheetDeltaQuiet {
  SheetDeltaQuiet() { sheet_state().delta_quiet++; }
  ~SheetDeltaQuiet() { sheet_state().delta_quiet--; }
};

void ed_sheet_delta_snapshot_drop(const Curve *snap)
{
  if (snap != nullptr) {
    sheet_delta_snapshot_marks().remove(snap);
  }
}
