/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_state.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

void ed_sheet_replay_step_set(const int step_id)
{
  sheet_state().replay_step = step_id;
}

bool ed_sheet_seam_dirty_take()
{
  SheetKernelState &state = sheet_state();
  const bool dirty = state.seam_dirty;
  state.seam_dirty = false;
  return dirty;
}
