/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Strokes of the garment draw tools as sketch definitions, and appending a
 * drawn sketch to a piece's sketch.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "MEM_guardedalloc.h"

#include "BLI_math_base.hh"
#include "BLI_math_constants.hh"
#include "BLI_math_vector.hh"

#include "DNA_sketch_types.h"

#include "BKE_garment_draw.hh"
#include "BKE_garment_sew.hh"

namespace blender {

/** Control points of a Bezier quarter circle sit this share of the radius out. */
constexpr double DRAW_KAPPA = 0.5522847498307936;

static double draw_signed_area(const Span<GarmentDrawPoint> points)
{
  double area = 0.0;
  for (const int i : points.index_range()) {
    const double2 &a = points[i].co;
    const double2 &b = points[(i + 1) % points.size()].co;
    area += a.x * b.y - b.x * a.y;
  }
  return 0.5 * area;
}

static void draw_append_point(std::string &text, const double2 &p)
{
  char line[96];
  std::snprintf(line, sizeof(line), "point %.6f %.6f\n", p.x, p.y);
  text += line;
}

bool BKE_garment_draw_definition(const Span<GarmentDrawPoint> points,
                                 const bool closed,
                                 const double2 &origin,
                                 std::string &r_text)
{
  r_text.clear();
  Vector<GarmentDrawPoint> stroke;
  for (const GarmentDrawPoint &point : points) {
    if (!stroke.is_empty() && math::distance(stroke.last().co, point.co) < GARMENT_DRAW_MERGE_MM) {
      continue;
    }
    stroke.append(point);
  }
  if (closed && stroke.size() > 1 &&
      math::distance(stroke.last().co, stroke.first().co) < GARMENT_DRAW_MERGE_MM)
  {
    stroke.remove_last();
  }
  if (stroke.size() < (closed ? 3 : 2)) {
    return false;
  }
  if (closed) {
    if (draw_signed_area(stroke) < 0.0) {
      std::reverse(stroke.begin(), stroke.end());
    }
    /* Start at a corner, making the first point one when there is none. */
    int first = 0;
    while (first < stroke.size() && stroke[first].curve) {
      first++;
    }
    if (first == stroke.size()) {
      stroke.first().curve = false;
      first = 0;
    }
    std::rotate(stroke.begin(), stroke.begin() + first, stroke.end());
  }
  else {
    stroke.first().curve = false;
    stroke.last().curve = false;
  }

  for (const GarmentDrawPoint &point : stroke) {
    draw_append_point(r_text, point.co - origin);
  }
  /* Runs from corner to corner; a closed stroke's last run ends on point 0. */
  const int count = int(stroke.size());
  const int end = closed ? count : count - 1;
  int start = 0;
  while (start < end) {
    int next = start + 1;
    while (next < end && stroke[next % count].curve) {
      next++;
    }
    char line[256];
    if (next == start + 1) {
      std::snprintf(line, sizeof(line), "line %d %d\n", start, next % count);
      r_text += line;
    }
    else {
      const int controls = next - start + 1;
      std::string entity = "spline " + std::to_string(std::min(controls, 4));
      for (int i = start; i <= next; i++) {
        entity += " " + std::to_string(i % count);
      }
      r_text += entity + "\n";
    }
    start = next;
  }
  return true;
}

Vector<GarmentDrawPoint> BKE_garment_draw_rectangle(const double2 &a, const double2 &b)
{
  const double2 lo = math::min(a, b);
  const double2 hi = math::max(a, b);
  return {{lo, false}, {double2(hi.x, lo.y), false}, {hi, false}, {double2(lo.x, hi.y), false}};
}

Vector<GarmentDrawPoint> BKE_garment_draw_ellipse(const double2 &center, const double2 &radii)
{
  const double2 r = math::abs(radii);
  const double kx = DRAW_KAPPA * r.x;
  const double ky = DRAW_KAPPA * r.y;
  /* Counter-clockwise from the +X end. */
  return {{center + double2(r.x, 0.0), false},
          {center + double2(r.x, ky), true},
          {center + double2(kx, r.y), true},
          {center + double2(0.0, r.y), false},
          {center + double2(-kx, r.y), true},
          {center + double2(-r.x, ky), true},
          {center + double2(-r.x, 0.0), false},
          {center + double2(-r.x, -ky), true},
          {center + double2(-kx, -r.y), true},
          {center + double2(0.0, -r.y), false},
          {center + double2(kx, -r.y), true},
          {center + double2(r.x, -ky), true}};
}

double2 BKE_garment_draw_next(const double2 &prev,
                              const double2 &cursor,
                              const bool lock,
                              const double length)
{
  double2 dir = cursor - prev;
  const double reach = math::length(dir);
  if (reach < 1.0e-9) {
    return length > 0.0 ? prev + double2(length, 0.0) : prev;
  }
  dir /= reach;
  if (lock) {
    const double step = M_PI / 4.0;
    const double angle = std::round(std::atan2(dir.y, dir.x) / step) * step;
    dir = double2(std::cos(angle), std::sin(angle));
  }
  if (length > 0.0) {
    return prev + dir * length;
  }
  /* Locked, the point is the cursor's projection on the locked direction. */
  return lock ? prev + dir * std::max(0.0, math::dot(cursor - prev, dir)) : cursor;
}

bool BKE_garment_outline_contains(const GarmentOutline &outline, const double2 &point)
{
  const int count = int(outline.samples.size());
  if (count < 3) {
    return false;
  }
  bool inside = false;
  for (int i = 0, j = count - 1; i < count; j = i++) {
    const double2 &a = outline.samples[i].point;
    const double2 &b = outline.samples[j].point;
    if ((a.y > point.y) != (b.y > point.y) &&
        point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x)
    {
      inside = !inside;
    }
  }
  return inside;
}

template<typename T>
static void draw_grow(T *&array, int &num, const T *extra, const int extra_num)
{
  if (extra_num <= 0) {
    return;
  }
  T *grown = MEM_calloc_arrayN<T>(size_t(num + extra_num), __func__);
  if (num > 0 && array != nullptr) {
    memcpy(grown, array, sizeof(T) * size_t(num));
  }
  memcpy(grown + num, extra, sizeof(T) * size_t(extra_num));
  if (array != nullptr) {
    MEM_freeN(array);
  }
  array = grown;
  num += extra_num;
}

bool BKE_garment_sketch_append(::Sketch *dst, const ::Sketch *src, Vector<int> &r_entities)
{
  r_entities.clear();
  if (dst == nullptr || src == nullptr || src->constraints_num > 0) {
    return false;
  }
  const int point_base = dst->points_num;
  const int extra_base = dst->extra_pts_num;
  const int knot_base = dst->knots_num;
  const int entity_base = dst->entities_num;

  Vector<SketchEntity> entities(Span<SketchEntity>(src->entities, src->entities_num));
  int next_uid = std::max(dst->next_uid, 1);
  for (int i = 0; i < dst->entities_num; i++) {
    next_uid = std::max(next_uid, dst->entities[i].uid + 1);
  }
  for (SketchEntity &entity : entities) {
    if (entity.type == SKETCH_ENT_SPLINE) {
      entity.p0 += extra_base;
      if (entity.p2 >= 0) {
        entity.p2 += knot_base;
      }
    }
    else {
      for (int *p : {&entity.p0, &entity.p1, &entity.p2}) {
        if (*p >= 0) {
          *p += point_base;
        }
      }
    }
    entity.uid = next_uid++;
  }
  Vector<int> extra(Span<int>(src->extra_pts, src->extra_pts_num));
  for (int &index : extra) {
    index += point_base;
  }

  draw_grow(dst->points, dst->points_num, src->points, src->points_num);
  draw_grow(dst->entities, dst->entities_num, entities.data(), int(entities.size()));
  draw_grow(dst->extra_pts, dst->extra_pts_num, extra.data(), int(extra.size()));
  draw_grow(dst->knots, dst->knots_num, src->knots, src->knots_num);
  dst->next_uid = next_uid;
  for (const int i : entities.index_range()) {
    r_entities.append(entity_base + i);
  }
  return true;
}

}  // namespace blender
