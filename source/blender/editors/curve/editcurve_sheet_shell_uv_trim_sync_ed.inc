/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_uv_trim_sync.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static bool face_all_imprint(const Curve *cu, int face_id)
{
  bool any = false;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    any = true;
    if (edge.side >= 0) {
      return false;
    }
  }
  return any;
}
