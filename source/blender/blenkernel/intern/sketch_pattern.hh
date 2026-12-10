/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 * Pattern generators and the extra sketch text commands.
 * Included inside namespace blender::bke.
 */

#pragma once

inline void sketch_reflect(double x,
                           double y,
                           double x0,
                           double y0,
                           double x1,
                           double y1,
                           double *ox,
                           double *oy)
{
  const double dx = x1 - x0;
  const double dy = y1 - y0;
  const double len2 = dx * dx + dy * dy;
  if (len2 < 1.0e-20) {
    *ox = x;
    *oy = y;
    return;
  }
  const double t = ((x - x0) * dx + (y - y0) * dy) / len2;
  const double fx = x0 + t * dx;
  const double fy = y0 + t * dy;
  *ox = 2.0 * fx - x;
  *oy = 2.0 * fy - y;
}

inline int sketch_add_reflected_point(SketchBuf &buf, int src, int line_ent)
{
  const SketchEntity &line = buf.entities[size_t(line_ent)];
  double ox = 0.0, oy = 0.0;
  sketch_reflect(buf.points[size_t(src)].co[0],
                 buf.points[size_t(src)].co[1],
                 buf.points[size_t(line.p0)].co[0],
                 buf.points[size_t(line.p0)].co[1],
                 buf.points[size_t(line.p1)].co[0],
                 buf.points[size_t(line.p1)].co[1],
                 &ox,
                 &oy);
  return buf.add_point(float(ox), float(oy), SKETCH_POINT_DERIVED);
}

inline void sketch_symmetric_ends(SketchBuf &buf, int seed, int copy, int sub, int line_ent)
{
  const int id = buf.add_constraint(
      SKETCH_CONS_SYMMETRIC, seed, copy, sub, sub, 0.0f, SKETCH_CONS_GENERATED);
  buf.constraints[size_t(id)]._pad = line_ent;
  buf.sync();
}

inline void sketch_expand_patterns(SketchBuf &buf)
{
  buf.sync();
  std::vector<SketchConstraint> generators;
  for (const SketchConstraint &c : buf.constraints) {
    if ((c.flag & SKETCH_CONS_GENERATED) == 0 &&
        (c.type == SKETCH_CONS_MIRROR || c.type == SKETCH_CONS_ARRAY_LINEAR ||
         c.type == SKETCH_CONS_ARRAY_POLAR))
    {
      generators.push_back(c);
    }
  }
  /* Modern rigid patterns are stored in `pattern_data` and do not use the legacy generator path.
   * Do not compact every entity and spline on every solve when there is no legacy geometry to
   * expand or remove. Apart from the wasted work, that path cannot safely assume that a spline's
   * extra-point range is well formed. */
  bool has_legacy_derived = false;
  if (generators.empty()) {
    has_legacy_derived = std::any_of(buf.entities.begin(), buf.entities.end(), [](const SketchEntity &e) {
      return (e.flag & SKETCH_ENT_DERIVED) != 0;
    });
    has_legacy_derived |= std::any_of(buf.points.begin(), buf.points.end(), [](const SketchPoint &p) {
      return (p.flag & SKETCH_POINT_DERIVED) != 0;
    });
    if (!has_legacy_derived) {
      return;
    }
  }
  std::vector<char> point_keep(buf.points.size(), 0);
  std::vector<SketchEntity> kept_ent;
  std::vector<int> ent_map(buf.entities.size(), -1);
  for (int i = 0; i < int(buf.entities.size()); i++) {
    const SketchEntity &e = buf.entities[size_t(i)];
    if (e.flag & SKETCH_ENT_DERIVED) {
      continue;
    }
    if (e.type == SKETCH_ENT_SPLINE) {
      const bool range_bad = e.p0 < 0 || e.p1 < 2 ||
                             int64_t(e.p0) + e.p1 > int64_t(buf.extra_pts.size());
      bool point_bad = range_bad;
      if (!range_bad) {
        for (int k = 0; k < e.p1; k++) {
          const int p = buf.extra_pts[size_t(e.p0 + k)];
          point_bad |= p < 0 || p >= int(buf.points.size());
        }
      }
      if (point_bad) {
        /* A malformed spline cannot be copied or compacted. Keep its entity unmapped so
         * constraints referring to it are discarded instead of indexing outside extra_pts. */
        continue;
      }
    }
    ent_map[size_t(i)] = int(kept_ent.size());
    kept_ent.push_back(e);
    if (e.p0 >= 0 && e.p0 < int(buf.points.size())) {
      point_keep[size_t(e.p0)] = 1;
    }
    if (e.type != SKETCH_ENT_SPLINE) {
      if (e.p1 >= 0 && e.p1 < int(buf.points.size())) {
        point_keep[size_t(e.p1)] = 1;
      }
      if (e.p2 >= 0 && e.p2 < int(buf.points.size())) {
        point_keep[size_t(e.p2)] = 1;
      }
    }
    else if (e.p0 >= 0 && e.p1 > 0 &&
             int64_t(e.p0) + int64_t(e.p1) <= int64_t(buf.extra_pts.size()))
    {
      for (int k = 0; k < e.p1; k++) {
        const int p = buf.extra_pts[size_t(e.p0 + k)];
        if (p >= 0 && p < int(buf.points.size())) {
          point_keep[size_t(p)] = 1;
        }
      }
    }
  }
  for (int i = 0; i < int(buf.points.size()); i++) {
    if ((buf.points[size_t(i)].flag & SKETCH_POINT_DERIVED) == 0) {
      point_keep[size_t(i)] = 1;
    }
  }
  std::vector<int> point_map(buf.points.size(), -1);
  std::vector<SketchPoint> kept_pts;
  for (int i = 0; i < int(buf.points.size()); i++) {
    if (!point_keep[size_t(i)]) {
      continue;
    }
    point_map[size_t(i)] = int(kept_pts.size());
    kept_pts.push_back(buf.points[size_t(i)]);
  }
  auto map_pt = [&](int p) {
    if (p < 0 || p >= int(point_map.size())) {
      return p;
    }
    return point_map[size_t(p)];
  };
  for (int i = 0; i < int(buf.points.size()); i++) {
    const int destination = point_map[size_t(i)];
    if (destination < 0) {
      continue;
    }
    SketchPoint &point = kept_pts[size_t(destination)];
    if (point.pattern_source > 0) {
      const int source = point.pattern_source - 1;
      const int mapped_source = (source >= 0 && source < int(point_map.size())) ?
                                    point_map[size_t(source)] :
                                    -1;
      point.pattern_source = (mapped_source >= 0) ? mapped_source + 1 : 0;
      if (mapped_source < 0) {
        point.pattern_copy = 0;
      }
    }
  }
  std::vector<int> kept_extra;
  for (SketchEntity &e : kept_ent) {
    if (e.type == SKETCH_ENT_SPLINE) {
      std::vector<int> idx;
      if (e.p0 < 0 || e.p1 < 2 || int64_t(e.p0) + e.p1 > int64_t(buf.extra_pts.size())) {
        /* This is also checked before the entity is kept. Leave a defensive guard here because
         * this code operates on persisted DNA data and should never turn corruption into a crash. */
        e.p0 = 0;
        e.p1 = 0;
        continue;
      }
      for (int k = 0; k < e.p1; k++) {
        idx.push_back(map_pt(buf.extra_pts[size_t(e.p0 + k)]));
      }
      e.p0 = int(kept_extra.size());
      kept_extra.insert(kept_extra.end(), idx.begin(), idx.end());
    }
    else {
      e.p0 = map_pt(e.p0);
      e.p1 = map_pt(e.p1);
      e.p2 = map_pt(e.p2);
    }
  }
  std::vector<SketchConstraint> kept_con;
  std::vector<char> kept_names;
  for (int i = 0; i < int(buf.constraints.size()); i++) {
    const SketchConstraint &c = buf.constraints[size_t(i)];
    if (c.flag & SKETCH_CONS_GENERATED) {
      continue;
    }
    if (c.type == SKETCH_CONS_MIRROR || c.type == SKETCH_CONS_ARRAY_LINEAR ||
        c.type == SKETCH_CONS_ARRAY_POLAR)
    {
      continue;
    }
    if (c.entity_a < 0 || c.entity_a >= int(ent_map.size()) || ent_map[size_t(c.entity_a)] < 0 ||
        (c.entity_b >= 0 &&
         (c.entity_b >= int(ent_map.size()) || ent_map[size_t(c.entity_b)] < 0)) ||
        (BKE_sketch_constraint_pad_entity(c) && c._pad >= 0 &&
         (c._pad >= int(ent_map.size()) || ent_map[size_t(c._pad)] < 0)))
    {
      continue;
    }
    SketchConstraint n = c;
    if (n.entity_a >= 0 && n.entity_a < int(ent_map.size())) {
      n.entity_a = ent_map[size_t(n.entity_a)];
    }
    if (n.entity_b >= 0 && n.entity_b < int(ent_map.size())) {
      n.entity_b = ent_map[size_t(n.entity_b)];
    }
    if (BKE_sketch_constraint_pad_entity(n) && n._pad >= 0 && n._pad < int(ent_map.size())) {
      n._pad = ent_map[size_t(n._pad)];
    }
    kept_con.push_back(n);
    const size_t src = size_t(i) * 64;
    if (buf.names.size() >= src + 64) {
      kept_names.insert(kept_names.end(), buf.names.begin() + src, buf.names.begin() + src + 64);
    }
    else {
      kept_names.insert(kept_names.end(), 64, 0);
    }
  }
  buf.points.swap(kept_pts);
  buf.entities.swap(kept_ent);
  buf.constraints.swap(kept_con);
  buf.extra_pts.swap(kept_extra);
  buf.names.swap(kept_names);
  buf.sync();

  for (SketchConstraint gen : generators) {
    if (gen.entity_a < 0 || gen.entity_a >= int(ent_map.size()) || ent_map[size_t(gen.entity_a)] < 0) {
      continue;
    }
    const int seed = ent_map[size_t(gen.entity_a)];
    const int ref = (gen.entity_b >= 0 && gen.entity_b < int(ent_map.size())) ?
                        ent_map[size_t(gen.entity_b)] :
                        -1;
    if (gen.type == SKETCH_CONS_MIRROR) {
      if (ref < 0 || buf.entities[size_t(ref)].type != SKETCH_ENT_LINE) {
        continue;
      }
      const SketchEntity src = buf.entities[size_t(seed)];
      int copy = -1;
      if (src.type == SKETCH_ENT_LINE) {
        const int a = sketch_add_reflected_point(buf, src.p0, ref);
        const int b = sketch_add_reflected_point(buf, src.p1, ref);
        copy = buf.add_line(a, b, SKETCH_ENT_DERIVED);
        sketch_symmetric_ends(buf, seed, copy, SKETCH_SUB_P0, ref);
        sketch_symmetric_ends(buf, seed, copy, SKETCH_SUB_P1, ref);
      }
      else if (src.type == SKETCH_ENT_ARC || src.type == SKETCH_ENT_ELLIPSE) {
        const int c = sketch_add_reflected_point(buf, src.p0, ref);
        if (src.p1 >= 0 && src.p2 >= 0) {
          const int s = sketch_add_reflected_point(buf, src.p1, ref);
          const int e = sketch_add_reflected_point(buf, src.p2, ref);
          copy = buf.add_arc(c, s, e, -src.sweep, src.radius, SKETCH_ENT_DERIVED);
          sketch_symmetric_ends(buf, seed, copy, SKETCH_SUB_P1, ref);
          sketch_symmetric_ends(buf, seed, copy, SKETCH_SUB_P2, ref);
        }
        else {
          copy = buf.add_circle(c, src.radius, SKETCH_ENT_DERIVED);
        }
        sketch_symmetric_ends(buf, seed, copy, SKETCH_SUB_P0, ref);
        buf.add_constraint(SKETCH_CONS_EQUAL, seed, copy, 0, 0, 0.0f, SKETCH_CONS_GENERATED);
      }
    }
    else if (gen.type == SKETCH_CONS_ARRAY_LINEAR && ref >= 0) {
      const int copies = std::max(gen._pad, 2);
      const SketchEntity axis = buf.entities[size_t(ref)];
      if (axis.type != SKETCH_ENT_LINE) {
        continue;
      }
      if (axis.p0 < 0 || axis.p0 >= int(buf.points.size()) || axis.p1 < 0 ||
          axis.p1 >= int(buf.points.size()))
      {
        continue;
      }
      double dx = buf.points[size_t(axis.p1)].co[0] - buf.points[size_t(axis.p0)].co[0];
      double dy = buf.points[size_t(axis.p1)].co[1] - buf.points[size_t(axis.p0)].co[1];
      const double len = std::hypot(dx, dy);
      if (len < 1.0e-8) {
        continue;
      }
      dx /= len;
      dy /= len;
      const SketchEntity src = buf.entities[size_t(seed)];
      if (src.type != SKETCH_ENT_LINE || src.p0 < 0 || src.p0 >= int(buf.points.size()) ||
          src.p1 < 0 || src.p1 >= int(buf.points.size()) ||
          copies > sketch_pattern::pattern_max_instances)
      {
        continue;
      }
      for (int i = 1; i < copies; i++) {
        const float ox = float(gen.value * float(i) * dx);
        const float oy = float(gen.value * float(i) * dy);
        const int a = buf.add_point(buf.points[size_t(src.p0)].co[0] + ox,
                                    buf.points[size_t(src.p0)].co[1] + oy,
                                    SKETCH_POINT_DERIVED);
        const int b = buf.add_point(buf.points[size_t(src.p1)].co[0] + ox,
                                    buf.points[size_t(src.p1)].co[1] + oy,
                                    SKETCH_POINT_DERIVED);
        const int copy = buf.add_line(a, b, SKETCH_ENT_DERIVED);
        const int link = buf.add_line(src.p0, a, SKETCH_ENT_DERIVED | SKETCH_ENT_CONSTRUCTION);
        buf.add_constraint(SKETCH_CONS_DISTANCE,
                           link,
                           link,
                           SKETCH_SUB_P0,
                           SKETCH_SUB_P1,
                           float(std::fabs(gen.value) * float(i)),
                           SKETCH_CONS_GENERATED);
        buf.add_constraint(SKETCH_CONS_PARALLEL, link, ref, 0, 0, 0.0f, SKETCH_CONS_GENERATED);
        (void)copy;
      }
    }
    else if (gen.type == SKETCH_CONS_ARRAY_POLAR && ref >= 0) {
      const int copies = std::max(gen._pad, 2);
      const int center = buf.entities[size_t(ref)].p0;
      if (center < 0 || center >= int(buf.points.size()) ||
          copies > sketch_pattern::pattern_max_instances)
      {
        continue;
      }
      const SketchEntity src = buf.entities[size_t(seed)];
      if (src.type != SKETCH_ENT_LINE || src.p0 < 0 || src.p0 >= int(buf.points.size()) ||
          src.p1 < 0 || src.p1 >= int(buf.points.size()))
      {
        continue;
      }
      const double cx = buf.points[size_t(center)].co[0];
      const double cy = buf.points[size_t(center)].co[1];
      for (int i = 1; i < copies; i++) {
        const double ang = double(gen.value) * double(i);
        const double co = std::cos(ang);
        const double si = std::sin(ang);
        auto spin = [&](int p) {
          const double x = buf.points[size_t(p)].co[0] - cx;
          const double y = buf.points[size_t(p)].co[1] - cy;
          return buf.add_point(float(cx + x * co - y * si),
                               float(cy + x * si + y * co),
                               SKETCH_POINT_DERIVED);
        };
        const int a = spin(src.p0);
        const int b = spin(src.p1);
        buf.add_line(a, b, SKETCH_ENT_DERIVED);
        const int ray0 = buf.add_line(center, src.p0, SKETCH_ENT_DERIVED | SKETCH_ENT_CONSTRUCTION);
        const int ray1 = buf.add_line(center, a, SKETCH_ENT_DERIVED | SKETCH_ENT_CONSTRUCTION);
        buf.add_constraint(SKETCH_CONS_ANGLE, ray0, ray1, 0, 0, float(ang), SKETCH_CONS_GENERATED);
        buf.add_constraint(SKETCH_CONS_EQUAL, ray0, ray1, 0, 0, 0.0f, SKETCH_CONS_GENERATED);
      }
    }
  }
  for (SketchConstraint gen : generators) {
    SketchConstraint stored = gen;
    if (gen.entity_a >= 0 && gen.entity_a < int(ent_map.size())) {
      stored.entity_a = ent_map[size_t(gen.entity_a)];
    }
    if (gen.entity_b >= 0 && gen.entity_b < int(ent_map.size())) {
      stored.entity_b = ent_map[size_t(gen.entity_b)];
    }
    buf.constraints.push_back(stored);
  }
  buf.sync();
}
