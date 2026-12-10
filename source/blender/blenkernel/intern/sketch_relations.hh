/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 * Extra analytic sketch equations. Included inside sketch_detail.
 */

#pragma once

inline void eq_parallel(Assembler &as, int ent_a, int ent_b, double scale)
{
  const SketchEntity &a = as.sk->entities[ent_a];
  const SketchEntity &b = as.sk->entities[ent_b];
  const double ax = as.work->x[size_t(a.p1)] - as.work->x[size_t(a.p0)];
  const double ay = as.work->y[size_t(a.p1)] - as.work->y[size_t(a.p0)];
  const double bx = as.work->x[size_t(b.p1)] - as.work->x[size_t(b.p0)];
  const double by = as.work->y[size_t(b.p1)] - as.work->y[size_t(b.p0)];
  const double la = std::hypot(ax, ay);
  const double lb = std::hypot(bx, by);
  if (la < 1.0e-12 || lb < 1.0e-12) {
    as.commit(scale);
    return;
  }
  const double cross = ax * by - ay * bx;
  const double inv = 1.0 / (la * lb);
  const double dinv_dla = -inv / la;
  const double dinv_dlb = -inv / lb;
  const double d_ax = by * inv + cross * dinv_dla * (ax / la);
  const double d_ay = -bx * inv + cross * dinv_dla * (ay / la);
  const double d_bx = -ay * inv + cross * dinv_dlb * (bx / lb);
  const double d_by = ax * inv + cross * dinv_dlb * (by / lb);
  as.px(a.p0, -d_ax * scale);
  as.py(a.p0, -d_ay * scale);
  as.px(a.p1, d_ax * scale);
  as.py(a.p1, d_ay * scale);
  as.px(b.p0, -d_bx * scale);
  as.py(b.p0, -d_by * scale);
  as.px(b.p1, d_bx * scale);
  as.py(b.p1, d_by * scale);
  as.commit(cross * inv * scale);
}

inline void eq_perpendicular(Assembler &as, int ent_a, int ent_b, double scale)
{
  const SketchEntity &a = as.sk->entities[ent_a];
  const SketchEntity &b = as.sk->entities[ent_b];
  const double ax = as.work->x[size_t(a.p1)] - as.work->x[size_t(a.p0)];
  const double ay = as.work->y[size_t(a.p1)] - as.work->y[size_t(a.p0)];
  const double bx = as.work->x[size_t(b.p1)] - as.work->x[size_t(b.p0)];
  const double by = as.work->y[size_t(b.p1)] - as.work->y[size_t(b.p0)];
  const double la = std::hypot(ax, ay);
  const double lb = std::hypot(bx, by);
  if (la < 1.0e-12 || lb < 1.0e-12) {
    as.commit(scale);
    return;
  }
  const double dot = ax * bx + ay * by;
  const double inv = 1.0 / (la * lb);
  const double dinv_dla = -inv / la;
  const double dinv_dlb = -inv / lb;
  const double d_ax = bx * inv + dot * dinv_dla * (ax / la);
  const double d_ay = by * inv + dot * dinv_dla * (ay / la);
  const double d_bx = ax * inv + dot * dinv_dlb * (bx / lb);
  const double d_by = ay * inv + dot * dinv_dlb * (by / lb);
  as.px(a.p0, -d_ax * scale);
  as.py(a.p0, -d_ay * scale);
  as.px(a.p1, d_ax * scale);
  as.py(a.p1, d_ay * scale);
  as.px(b.p0, -d_bx * scale);
  as.py(b.p0, -d_by * scale);
  as.px(b.p1, d_bx * scale);
  as.py(b.p1, d_by * scale);
  as.commit(dot * inv * scale);
}

inline void eq_midpoint(Assembler &as, int point, int line_ent)
{
  const SketchEntity &line = as.sk->entities[line_ent];
  const double mx = as.work->x[size_t(line.p0)] + as.work->x[size_t(line.p1)];
  const double my = as.work->y[size_t(line.p0)] + as.work->y[size_t(line.p1)];
  as.px(point, 2.0);
  as.px(line.p0, -1.0);
  as.px(line.p1, -1.0);
  as.commit(2.0 * as.work->x[size_t(point)] - mx);
  as.py(point, 2.0);
  as.py(line.p0, -1.0);
  as.py(line.p1, -1.0);
  as.commit(2.0 * as.work->y[size_t(point)] - my);
}

inline void eq_symmetric(Assembler &as, int point_a, int point_b, int line_ent)
{
  const SketchEntity &line = as.sk->entities[line_ent];
  const double x0 = as.work->x[size_t(line.p0)];
  const double y0 = as.work->y[size_t(line.p0)];
  const double x1 = as.work->x[size_t(line.p1)];
  const double y1 = as.work->y[size_t(line.p1)];
  const double xa = as.work->x[size_t(point_a)];
  const double ya = as.work->y[size_t(point_a)];
  const double xb = as.work->x[size_t(point_b)];
  const double yb = as.work->y[size_t(point_b)];
  const double mx = 0.5 * (xa + xb);
  const double my = 0.5 * (ya + yb);
  double dist, d_lx, d_ly, d_qx, d_qy, d_px, d_py;
  line_point_derivs(x0, y0, x1, y1, mx, my, dist, d_lx, d_ly, d_qx, d_qy, d_px, d_py);
  as.px(line.p0, d_lx);
  as.py(line.p0, d_ly);
  as.px(line.p1, d_qx);
  as.py(line.p1, d_qy);
  as.px(point_a, 0.5 * d_px);
  as.py(point_a, 0.5 * d_py);
  as.px(point_b, 0.5 * d_px);
  as.py(point_b, 0.5 * d_py);
  as.commit(dist);

  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const double vx = xb - xa;
  const double vy = yb - ya;
  as.px(point_a, -dx);
  as.py(point_a, -dy);
  as.px(point_b, dx);
  as.py(point_b, dy);
  as.px(line.p0, -vx);
  as.py(line.p0, -vy);
  as.px(line.p1, vx);
  as.py(line.p1, vy);
  as.commit(vx * dx + vy * dy);
}

/** Point \a b is point \a a turned by \a angle about point \a center: two rows, x and y. */
inline void eq_point_rotate(Assembler &as, int a, int b, int center, double angle)
{
  const double co = std::cos(angle), si = std::sin(angle);
  const double ax = as.work->x[size_t(a)] - as.work->x[size_t(center)];
  const double ay = as.work->y[size_t(a)] - as.work->y[size_t(center)];
  const double cx = as.work->x[size_t(center)], cy = as.work->y[size_t(center)];
  as.px(b, 1.0);
  as.px(a, -co);
  as.py(a, si);
  as.px(center, co - 1.0);
  as.py(center, -si);
  as.commit(as.work->x[size_t(b)] - (cx + co * ax - si * ay));
  as.py(b, 1.0);
  as.px(a, -si);
  as.py(a, -co);
  as.px(center, si);
  as.py(center, co - 1.0);
  as.commit(as.work->y[size_t(b)] - (cy + si * ax + co * ay));
}

/** Point \a b less point \a a is line \a line_ent from its p0 to its p1: two rows, x and y. */
inline void eq_point_translate(Assembler &as, int a, int b, int line_ent)
{
  const SketchEntity &line = as.sk->entities[line_ent];
  as.px(b, 1.0);
  as.px(a, -1.0);
  as.px(line.p1, -1.0);
  as.px(line.p0, 1.0);
  as.commit((as.work->x[size_t(b)] - as.work->x[size_t(a)]) -
            (as.work->x[size_t(line.p1)] - as.work->x[size_t(line.p0)]));
  as.py(b, 1.0);
  as.py(a, -1.0);
  as.py(line.p1, -1.0);
  as.py(line.p0, 1.0);
  as.commit((as.work->y[size_t(b)] - as.work->y[size_t(a)]) -
            (as.work->y[size_t(line.p1)] - as.work->y[size_t(line.p0)]));
}

inline void eq_curvature(Assembler &as, int spline_ent, bool at_end, double target, double scale)
{
  const SketchEntity &e = as.sk->entities[spline_ent];
  if (e.p1 < 3 || as.sk->extra_pts == nullptr) {
    as.commit(scale);
    return;
  }
  const int n = e.p1;
  const int base = e.p0;
  const int i0 = at_end ? n - 3 : 0;
  if (i0 < 0 || base < 0 || base + i0 + 2 >= as.sk->extra_pts_num) {
    as.commit(scale);
    return;
  }
  const int p0 = as.sk->extra_pts[base + i0];
  const int p1 = as.sk->extra_pts[base + i0 + 1];
  const int p2 = as.sk->extra_pts[base + i0 + 2];
  if (p0 < 0 || p1 < 0 || p2 < 0 || p0 >= as.sk->points_num || p1 >= as.sk->points_num ||
      p2 >= as.sk->points_num)
  {
    as.commit(scale);
    return;
  }
  const double ax = as.work->x[size_t(p1)] - as.work->x[size_t(p0)];
  const double ay = as.work->y[size_t(p1)] - as.work->y[size_t(p0)];
  const double bx = as.work->x[size_t(p2)] - as.work->x[size_t(p1)];
  const double by = as.work->y[size_t(p2)] - as.work->y[size_t(p1)];
  const double cross = ax * by - ay * bx;
  as.px(p0, -by / scale);
  as.py(p0, bx / scale);
  as.px(p1, (by + ay) / scale);
  as.py(p1, -(bx + ax) / scale);
  as.px(p2, -ay / scale);
  as.py(p2, ax / scale);
  as.commit((cross - target) / scale);
}
