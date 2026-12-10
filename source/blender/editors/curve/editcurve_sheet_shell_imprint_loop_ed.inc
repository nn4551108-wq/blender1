/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_imprint_loop.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/**
 * Cut closed loops of world-space points into `face_id` of `ob`: what a sketch region pressed
 * into the face it was drawn on becomes. The loop turns into a seam of the sheet and the area
 * inside it into a face of its own, which a pull can raise into a boss. Each loop's points are
 * a flat array of `counts[l] * 3` floats, and the first point may also end the list.
 *
 * \return How many loops went in. Failure restores all loops and returns zero with `r_err`.
 */
int ed_sheet_imprint_loops(
    Object *ob, int face_id, const float *const *loops, const int *counts, int loop_num, const char **r_err)
{
  return ed_sheet_imprint_loops_pressed(ob, face_id, loops, counts, loop_num, r_err, nullptr);
}
