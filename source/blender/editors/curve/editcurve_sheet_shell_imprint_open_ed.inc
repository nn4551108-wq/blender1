/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_imprint_open.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/** Douglas-Peucker: append the points between `i0` and `i1` that keep the polyline within `tol`. */
static void polyline_simplify(
    const Vector<float> &pts, const int i0, const int i1, const float tol, Vector<int> &keep)
{
  if (i1 - i0 < 2) {
    return;
  }
  int best = -1;
  float best_d = tol;
  for (int i = i0 + 1; i < i1; i++) {
    float t = 0.0f;
    const float d = seg_param(&pts[int64_t(i0) * 3], &pts[int64_t(i1) * 3], &pts[int64_t(i) * 3], &t);
    if (d > best_d) {
      best_d = d;
      best = i;
    }
  }
  if (best < 0) {
    return;
  }
  polyline_simplify(pts, i0, best, tol, keep);
  keep.append(best);
  polyline_simplify(pts, best, i1, tol, keep);
}
