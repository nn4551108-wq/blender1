/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 */

#include <algorithm>
#include <cmath>

#include "GEO_garment_offset.hh"

namespace blender::geometry {

static double glen(const double2 &v)
{
  return std::sqrt(v.x * v.x + v.y * v.y);
}

static double gdot(const double2 &a, const double2 &b)
{
  return a.x * b.x + a.y * b.y;
}

static double gcross(const double2 &a, const double2 &b)
{
  return a.x * b.y - a.y * b.x;
}

static double2 gnorm(const double2 &v)
{
  const double len = glen(v);
  if (!(len > 1.0e-15)) {
    return {0.0, 0.0};
  }
  return v * (1.0 / len);
}

static double2 gright(const double2 &direction)
{
  return {direction.y, -direction.x};
}

static bool glines_hit(const double2 &p, const double2 &r, const double2 &q, const double2 &s, double2 &hit)
{
  const double den = gcross(r, s);
  if (std::abs(den) < 1.0e-14) {
    return false;
  }
  const double t = gcross(q - p, s) / den;
  hit = p + r * t;
  return std::isfinite(hit.x) && std::isfinite(hit.y);
}

static double gdist_seg(const double2 &p, const double2 &a, const double2 &b)
{
  const double2 ab = b - a;
  const double len2 = gdot(ab, ab);
  if (!(len2 > 1.0e-20)) {
    return glen(p - a);
  }
  const double t = std::clamp(gdot(p - a, ab) / len2, 0.0, 1.0);
  return glen(p - (a + ab * t));
}

static bool gsegments_cross(const double2 &a, const double2 &b, const double2 &c, const double2 &d, double2 &hit)
{
  const double2 r = b - a;
  const double2 s = d - c;
  const double den = gcross(r, s);
  if (std::abs(den) < 1.0e-12) {
    return false;
  }
  const double t = gcross(c - a, s) / den;
  const double u = gcross(c - a, r) / den;
  if (t > 1.0e-8 && t < 1.0 - 1.0e-8 && u > 1.0e-8 && u < 1.0 - 1.0e-8) {
    hit = a + r * t;
    return std::isfinite(hit.x) && std::isfinite(hit.y);
  }
  return false;
}

bool GEO_garment_self_intersects(const Span<double2> points, const bool closed, double2 &r_hit)
{
  const int n = int(points.size());
  if (n < 4) {
    return false;
  }
  const int seg_n = closed ? n : n - 1;
  for (int i = 0; i < seg_n; i++) {
    const double2 a = points[i];
    const double2 b = points[(i + 1) % n];
    for (int j = i + 1; j < seg_n; j++) {
      if (j == i + 1) {
        continue;
      }
      if (closed && i == 0 && j == seg_n - 1) {
        continue;
      }
      const double2 c = points[j];
      const double2 d = points[(j + 1) % n];
      if (gsegments_cross(a, b, c, d, r_hit)) {
        return true;
      }
    }
  }
  return false;
}

static void gappend(Vector<double2> &points, const double2 &p)
{
  if (!points.is_empty() && glen(points.last() - p) < 1.0e-8) {
    return;
  }
  points.append(p);
}

GEO_GarmentOffset GEO_garment_offset_lines(const Span<GEO_GarmentLineEdge> edges)
{
  GEO_GarmentOffset out;
  const int n = int(edges.size());
  if (n < 3) {
    out.status = GEO_GARMENT_OFFSET_DEGENERATE;
    return out;
  }

  struct Off {
    double2 a;
    double2 b;
    double2 dir;
    double len;
  };
  Vector<Off> offs(n);
  for (int i = 0; i < n; i++) {
    const GEO_GarmentLineEdge &e = edges[i];
    const double2 a{e.ax, e.ay};
    const double2 b{e.bx, e.by};
    const double2 dir = gnorm(b - a);
    if (glen(dir) < 0.5) {
      out.status = GEO_GARMENT_OFFSET_DEGENERATE;
      out.loc_x = e.ax;
      out.loc_y = e.ay;
      return out;
    }
    if (!std::isfinite(e.width_start) || !std::isfinite(e.width_end) || e.width_start < -1.0e-9 ||
        e.width_end < -1.0e-9)
    {
      out.status = GEO_GARMENT_OFFSET_DEGENERATE;
      out.loc_x = e.ax;
      out.loc_y = e.ay;
      return out;
    }
    const double2 normal = gright(dir);
    offs[i].a = a + normal * e.width_start;
    offs[i].b = b + normal * e.width_end;
    offs[i].dir = offs[i].b - offs[i].a;
    offs[i].len = glen(offs[i].dir);
  }

  for (int i = 0; i < n; i++) {
    const int prev = (i + n - 1) % n;
    const double2 vertex{edges[i].ax, edges[i].ay};
    const double2 d_prev = gnorm(double2{edges[prev].bx - edges[prev].ax, edges[prev].by - edges[prev].ay});
    const double2 d_next = gnorm(double2{edges[i].bx - edges[i].ax, edges[i].by - edges[i].ay});
    const double turn = gcross(d_prev, d_next);
    const int corner = edges[prev].corner_end;
    const double w_prev = edges[prev].width_end;
    const double w_next = edges[i].width_start;
    double2 hit;
    const bool crossed = offs[prev].len > 1.0e-12 && offs[i].len > 1.0e-12 &&
                         glines_hit(offs[prev].a, offs[prev].dir, offs[i].a, offs[i].dir, hit);
    if (!crossed) {
      gappend(out.points, offs[prev].b);
      gappend(out.points, offs[i].a);
      continue;
    }
    const bool convex = turn > 1.0e-10;
    const double limit = std::max(w_prev, w_next) * std::sqrt(2.0);
    if (corner == GEO_GARMENT_CORNER_SQUARE && convex && glen(hit - vertex) > limit + 1.0e-7) {
      gappend(out.points, offs[prev].b);
      gappend(out.points, offs[i].a);
    }
    else {
      gappend(out.points, hit);
    }
  }

  if (out.points.size() < 3) {
    out.status = GEO_GARMENT_OFFSET_DEGENERATE;
    out.points.clear();
    return out;
  }
  double2 hit;
  if (GEO_garment_self_intersects(out.points, true, hit)) {
    out.status = GEO_GARMENT_OFFSET_SELF_INTERSECTION;
    out.loc_x = hit.x;
    out.loc_y = hit.y;
    out.points.clear();
    return out;
  }
  out.status = GEO_GARMENT_OFFSET_OK;
  return out;
}

GEO_GarmentOffset GEO_garment_offset_arc(const double cx,
                                         const double cy,
                                         const double radius,
                                         const double angle_start,
                                         const double angle_end,
                                         const double width,
                                         int segments)
{
  GEO_GarmentOffset out;
  const double nr = radius + width;
  if (!(radius > 1.0e-9) || !(std::abs(nr) > 1.0e-9) || !std::isfinite(width)) {
    out.status = GEO_GARMENT_OFFSET_DEGENERATE;
    out.loc_x = cx;
    out.loc_y = cy;
    return out;
  }
  if (segments < 2) {
    segments = 2;
  }
  if (segments > 256) {
    segments = 256;
  }
  const double sweep = angle_end - angle_start;
  for (int i = 0; i <= segments; i++) {
    const double t = angle_start + sweep * (double(i) / double(segments));
    out.points.append(double2{cx + std::cos(t) * nr, cy + std::sin(t) * nr});
  }
  out.status = GEO_GARMENT_OFFSET_OK;
  return out;
}

GEO_GarmentOffset GEO_garment_offset_spline(const Span<double2> points,
                                            const Span<double2> normals,
                                            const double width,
                                            const double tolerance_mm,
                                            const bool closed)
{
  GEO_GarmentOffset out;
  const int n = int(points.size());
  if (n < 2 || normals.size() != points.size() || !(tolerance_mm >= 0.0) || !std::isfinite(width)) {
    out.status = GEO_GARMENT_OFFSET_DEGENERATE;
    return out;
  }
  Vector<double2> off(n);
  for (int i = 0; i < n; i++) {
    const double2 normal = gnorm(normals[i]);
    if (glen(normal) < 0.5) {
      out.status = GEO_GARMENT_OFFSET_TOLERANCE;
      out.error = tolerance_mm + 1.0;
      out.loc_x = points[i].x;
      out.loc_y = points[i].y;
      return out;
    }
    off[i] = points[i] + normal * width;
  }

  const int seg_n = closed ? n : n - 1;
  double worst = 0.0;
  double2 worst_at = off[0];
  for (int i = 0; i < seg_n; i++) {
    const int j = (i + 1) % n;
    const double2 chord = (points[j] - points[i]);
    const double2 step = off[j] - off[i];
    if (gdot(step, chord) < -1.0e-8) {
      out.status = GEO_GARMENT_OFFSET_TOLERANCE;
      out.error = tolerance_mm + glen(step);
      out.loc_x = off[i].x;
      out.loc_y = off[i].y;
      return out;
    }
    const double2 mid = (points[i] + points[j]) * 0.5;
    const double2 nmid = gnorm(normals[i] + normals[j]);
    if (glen(nmid) < 0.5) {
      out.status = GEO_GARMENT_OFFSET_TOLERANCE;
      out.error = tolerance_mm + 1.0;
      out.loc_x = mid.x;
      out.loc_y = mid.y;
      return out;
    }
    const double2 ideal = mid + nmid * width;
    const double2 chord_mid = (off[i] + off[j]) * 0.5;
    const double err = glen(ideal - chord_mid);
    if (err > worst) {
      worst = err;
      worst_at = chord_mid;
    }
  }
  for (int i = 0; i < n; i++) {
    double best = 1.0e300;
    const int check_n = closed ? n : n - 1;
    for (int s = 0; s < check_n; s++) {
      best = std::min(best, gdist_seg(off[i], points[s], points[(s + 1) % n]));
    }
    const double err = std::abs(best - std::abs(width));
    if (err > worst) {
      worst = err;
      worst_at = off[i];
    }
  }
  if (worst > tolerance_mm) {
    out.status = GEO_GARMENT_OFFSET_TOLERANCE;
    out.error = worst;
    out.loc_x = worst_at.x;
    out.loc_y = worst_at.y;
    return out;
  }
  double2 hit;
  if (GEO_garment_self_intersects(off, closed, hit)) {
    out.status = GEO_GARMENT_OFFSET_SELF_INTERSECTION;
    out.loc_x = hit.x;
    out.loc_y = hit.y;
    out.error = worst;
    return out;
  }
  out.status = GEO_GARMENT_OFFSET_OK;
  out.error = worst;
  out.points = std::move(off);
  return out;
}

}  // namespace blender::geometry
