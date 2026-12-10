/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** Shared pattern records and rigid placement for sketch creation, solving and preview. */

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <unordered_map>
#include <utility>
#include <vector>

#include "BLI_math_vector.hh"
#include "BLI_utildefines.hh"
#include "BKE_sketch_geom.hh"

namespace blender::bke::sketch_pattern {

struct PatternRecord {
  int type = 0;
  int count = 0;
  int count_b = 0;
  int axis_uid = 0;
  int axis_b_uid = 0;
  int options = 0;
  uint32_t skip = 0;
  double value = 0.0;
  double value_b = 0.0;
  double angle = 0.0;
  double angle_b = 0.0;
  int value_data_index = -1;
  int value_b_data_index = -1;
  int angle_data_index = -1;
  int angle_b_data_index = -1;
  std::vector<int> skip_more;
  std::vector<int> seeds;
  std::vector<std::pair<int, int>> made;
};

inline bool sketch_pattern_is_array(const int type)
{
  return ELEM(type, SKETCH_PATTERN_LINEAR, SKETCH_PATTERN_POLAR, SKETCH_PATTERN_RECT,
              SKETCH_PATTERN_CURVE);
}

inline std::vector<PatternRecord> sketch_pattern_records(const Sketch *sk)
{
  std::vector<PatternRecord> records;
  if (sk == nullptr || sk->pattern_data == nullptr || sk->pattern_data_num <= 0) {
    return records;
  }
  const int *data = sk->pattern_data;
  const int size = sk->pattern_data_num;
  constexpr int header_size = int(sizeof(SketchPatternHeader) / sizeof(int));
  int at = 0;
  while (at + header_size <= size) {
    const int header_at = at;
    SketchPatternHeader header;
    std::memcpy(&header, data + at, sizeof(header));
    at += header_size;
    const bool v3 = (header.type & SKETCH_PATTERN_HEADER_VERSION_3) != 0;
    const bool v4 = (header.type & SKETCH_PATTERN_HEADER_VERSION_4) != 0;
    const bool v5 = (header.type & SKETCH_PATTERN_HEADER_VERSION_5) != 0;
    const bool v6 = (header.type & SKETCH_PATTERN_HEADER_VERSION_6) != 0;
    const bool v2 = (header.type & SKETCH_PATTERN_HEADER_VERSION_2) != 0;
    const int extra = (v3 ? 3 : 0) + (v4 ? 2 : 0) + (v6 ? 1 : 0);
    if (header.seeds_num < 0 || header.made_num < 0 || at + extra > size) {
      break;
    }
    PatternRecord record;
    record.type = header.type & ~(SKETCH_PATTERN_HEADER_VERSION_2 | SKETCH_PATTERN_HEADER_VERSION_3 |
                                  SKETCH_PATTERN_HEADER_VERSION_4 | SKETCH_PATTERN_HEADER_VERSION_5 |
                                  SKETCH_PATTERN_HEADER_VERSION_6);
    record.count = header.count;
    record.axis_uid = header.axis;
    record.skip = uint32_t(header.skip);
    record.value_data_index = header_at + 2;
    auto read_float = [](const int bits) {
      float value;
      std::memcpy(&value, &bits, sizeof(value));
      return double(value);
    };
    record.value = read_float(header.value);
    if (!v2 && record.type == SKETCH_PATTERN_POLAR) {
      record.value *= std::max(record.count, 1);
    }
    if (v3) {
      record.axis_b_uid = data[at++];
      record.count_b = data[at++];
      record.value_b_data_index = at;
      record.value_b = read_float(data[at++]);
    }
    if (v4) {
      record.options = data[at++];
      record.angle_data_index = at;
      record.angle = read_float(data[at++]);
    }
    if (v6) {
      record.angle_b_data_index = at;
      record.angle_b = read_float(data[at++]);
    }
    if (v5) {
      if (at >= size) {
        break;
      }
      const int skip_count = data[at++];
      if (skip_count < 0 || int64_t(at) + skip_count + header.seeds_num +
                                int64_t(2) * header.made_num > size)
      {
        break;
      }
      record.skip_more.assign(data + at, data + at + skip_count);
      at += skip_count;
    }
    if (int64_t(at) + header.seeds_num + int64_t(2) * header.made_num > size) {
      break;
    }
    record.seeds.assign(data + at, data + at + header.seeds_num);
    at += header.seeds_num;
    for (int i = 0; i < header.made_num; i++, at += 2) {
      record.made.emplace_back(data[at], data[at + 1]);
    }
    records.push_back(std::move(record));
  }
  return records;
}

inline int pattern_entity_uid(const Sketch *sk, const int uid)
{
  for (int i = 0; uid > 0 && i < sk->entities_num; i++) {
    if (sk->entities[i].uid == uid) {
      return i;
    }
  }
  return -1;
}

inline int pattern_entity_uid(const Sketch *sk,
                              const int uid,
                              const std::unordered_map<int, int> *entity_index)
{
  if (entity_index == nullptr) {
    return pattern_entity_uid(sk, uid);
  }
  const auto found = entity_index->find(uid);
  return found == entity_index->end() ? -1 : found->second;
}

struct PatternPlacement {
  double c = 1.0;
  double s = 0.0;
  double tx = 0.0;
  double ty = 0.0;
};

/** Resource limits are explicit; requested counts are never silently reduced. */
inline constexpr int pattern_max_instances = 100000;
inline constexpr int pattern_max_geometry = 1000000;

inline int pattern_instance_count(const PatternRecord &pattern)
{
  int64_t count = pattern.count;
  if (pattern.type == SKETCH_PATTERN_RECT) {
    count = int64_t(std::max(pattern.count, 1)) * std::max(pattern.count_b, 1);
  }
  else if (pattern.type == SKETCH_PATTERN_LINEAR &&
           (pattern.options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL))
  {
    count = int64_t(std::max(pattern.count, 1)) * 2 + 1;
  }
  return count >= 2 && count <= pattern_max_instances ? int(count) : 0;
}

struct PatternFrame {
  double2 origin{0.0, 0.0};
  double angle = 0.0;
};

struct PatternArcTable {
  std::vector<double> t;
  std::vector<double> s;
  double total = 0.0;
  bool closed = false;
};

inline void pattern_arc_table(const SketchCurve &curve, PatternArcTable &r_table)
{
  r_table = PatternArcTable();
  r_table.closed = curve.closed();
  double2 previous(0.0);
  constexpr int samples = 256;
  for (int i = 0; i <= samples; i++) {
    const double t = curve.at_frac(double(i) / double(samples));
    const double2 p = curve.eval(t);
    if (i > 0) {
      r_table.total += math::distance(previous, p);
    }
    r_table.t.push_back(t);
    r_table.s.push_back(r_table.total);
    previous = p;
  }
}

inline double pattern_arc_parameter(const PatternArcTable &table, double distance)
{
  if (table.t.size() < 2 || !(table.total > 0.0)) {
    return table.t.empty() ? 0.0 : table.t.front();
  }
  if (table.closed) {
    distance = std::fmod(distance, table.total);
    if (distance < 0.0) {
      distance += table.total;
    }
  }
  distance = std::clamp(distance, 0.0, table.total);
  int lo = 0;
  int hi = int(table.s.size()) - 1;
  while (hi - lo > 1) {
    const int mid = (lo + hi) / 2;
    if (table.s[size_t(mid)] <= distance) {
      lo = mid;
    }
    else {
      hi = mid;
    }
  }
  const double ds = table.s[size_t(hi)] - table.s[size_t(lo)];
  const double f = (ds > 0.0) ? (distance - table.s[size_t(lo)]) / ds : 0.0;
  return table.t[size_t(lo)] + (table.t[size_t(hi)] - table.t[size_t(lo)]) * f;
}

inline double pattern_arc_length_to(const SketchCurve &curve,
                                    const PatternArcTable &table,
                                    const double parameter)
{
  double fraction = curve.span_frac(parameter);
  if (table.closed) {
    fraction -= std::floor(fraction);
  }
  constexpr int samples = 256;
  const double x = std::clamp(fraction, 0.0, 1.0) * double(samples);
  const int i = std::clamp(int(x), 0, samples - 1);
  return table.s[size_t(i)] + (table.s[size_t(i + 1)] - table.s[size_t(i)]) * (x - double(i));
}

inline PatternFrame pattern_curve_frame(const SketchCurve &curve, const double t, const bool follow)
{
  PatternFrame frame;
  frame.origin = curve.eval(t);
  if (follow) {
    const double2 tangent = curve.tangent(t);
    frame.angle = std::atan2(tangent.y, tangent.x);
  }
  return frame;
}

inline bool pattern_seed_middle(const Sketch *sk,
                                const SketchGeomSrc &src,
                                const std::vector<int> &seeds,
                                double2 &r_middle)
{
  double2 lo(1.0e300), hi(-1.0e300);
  bool any = false;
  for (const int ent : seeds) {
    if (ent < 0 || ent >= sk->entities_num) {
      continue;
    }
    if (sk->entities[ent].type == SKETCH_ENT_POINT) {
      const int p = sk->entities[ent].p0;
      if (p < 0 || p >= sk->points_num) {
        continue;
      }
      const double2 co(src.co(p).x, src.co(p).y);
      lo = math::min(lo, co);
      hi = math::max(hi, co);
      any = true;
    }
    else {
      SketchCurve curve;
      if (!BKE_sketch_curve_build(src, ent, curve)) {
        continue;
      }
      double2 a, b;
      BKE_sketch_curve_bounds(curve, a, b);
      lo = math::min(lo, a);
      hi = math::max(hi, b);
      any = true;
    }
  }
  r_middle = (lo + hi) * 0.5;
  return any;
}

inline bool pattern_curve_placements(const Sketch *sk,
                                     const PatternRecord &pattern,
                                     const SketchGeomSrc &src,
                                     const std::vector<int> &seeds,
                                     std::vector<PatternPlacement> &r_placements,
                                     const bool fit = false,
                                     const std::unordered_map<int, int> *entity_index = nullptr)
{
  r_placements.assign(size_t(std::max(pattern.count, 0)), PatternPlacement());
  const int path = pattern_entity_uid(sk, pattern.axis_uid, entity_index);
  SketchCurve curve;
  if (path < 0 || !BKE_sketch_curve_build(src, path, curve)) {
    return false;
  }
  PatternArcTable table;
  pattern_arc_table(curve, table);
  double2 middle;
  if (!(table.total > 1.0e-9) || !pattern_seed_middle(sk, src, seeds, middle)) {
    return false;
  }
  if (pattern.value < 0.0 || pattern.value_b < 0.0 ||
      (!table.closed && pattern.value_b > table.total * 0.5 + 1.0e-9))
  {
    return false;
  }
  double t_seed = curve.t0;
  BKE_sketch_curve_closest(curve, middle, false, &t_seed);
  const double seed_distance = pattern_arc_length_to(curve, table, t_seed);
  const bool follow = (pattern.options & SKETCH_PATTERN_CURVE_FIXED_TURN) == 0;
  const PatternFrame from = pattern_curve_frame(curve, t_seed, follow);
  const int count = std::max(pattern.count, 2);
  const double margin = std::min(pattern.value_b, table.total * 0.5);
  std::vector<double> stations;
  if (table.closed) {
    const double step = pattern.value > 0.0 ? pattern.value : table.total / double(count);
    for (int k = 1; k < count; k++) {
      if (double(k) * step >= table.total - 1.0e-9) {
        if (fit) {
          break;
        }
        return false;
      }
      stations.push_back(seed_distance + double(k) * step);
    }
  }
  else if (pattern.value > 0.0) {
    const double direction = (pattern.options & SKETCH_PATTERN_CURVE_BACKWARD) ? -1.0 : 1.0;
    for (int k = 1; k < count; k++) {
      const double distance = seed_distance + direction * double(k) * pattern.value;
      if (distance < margin - 1.0e-9 || distance > table.total - margin + 1.0e-9) {
        if (fit) {
          break;
        }
        return false;
      }
      stations.push_back(distance);
    }
  }
  else {
    const double start = margin;
    const double end = table.total - margin;
    int nearest = 0;
    double best = 1.0e300;
    for (int k = 0; k < count; k++) {
      const double distance = start + (end - start) * double(k) / double(count - 1);
      if (std::fabs(distance - seed_distance) < best) {
        best = std::fabs(distance - seed_distance);
        nearest = k;
      }
    }
    for (int k = 0; k < count; k++) {
      if (k != nearest) {
        stations.push_back(start + (end - start) * double(k) / double(count - 1));
      }
    }
  }
  const int copies = std::min(int(stations.size()), count - 1);
  if (fit) {
    r_placements.resize(size_t(copies + 1));
  }
  for (int i = 0; i < copies; i++) {
    const PatternFrame to = pattern_curve_frame(curve, pattern_arc_parameter(table, stations[size_t(i)]), follow);
    const double angle = to.angle - from.angle;
    const double c = std::cos(angle), s = std::sin(angle);
    r_placements[size_t(i + 1)] = {c,
                                  s,
                                  to.origin.x - c * from.origin.x + s * from.origin.y,
                                  to.origin.y - s * from.origin.x - c * from.origin.y};
  }
  return true;
}

inline bool pattern_placements(const Sketch *sk,
                               const PatternRecord &pattern,
                               const SketchGeomSrc &src,
                               const std::vector<int> &seed_entities,
                               std::vector<PatternPlacement> &r_placements,
                               const bool fit = false,
                               const std::unordered_map<int, int> *entity_index = nullptr)
{
  const int count = pattern_instance_count(pattern);
  r_placements.assign(size_t(count), PatternPlacement());
  if (count <= 1 || !std::isfinite(pattern.value) || !std::isfinite(pattern.value_b) ||
      !std::isfinite(pattern.angle) || !std::isfinite(pattern.angle_b)) {
    return false;
  }
  if (pattern.type == SKETCH_PATTERN_CURVE) {
    return pattern_curve_placements(
        sk, pattern, src, seed_entities, r_placements, fit, entity_index);
  }
  if (pattern.type == SKETCH_PATTERN_POLAR) {
    double center_x = 0.0, center_y = 0.0;
    const int axis = pattern_entity_uid(sk, pattern.axis_uid, entity_index);
    if (pattern.axis_uid > 0 && axis < 0) {
      return false;
    }
    if (axis >= 0) {
      const SketchEntity &entity = sk->entities[axis];
      if (!ELEM(entity.type, SKETCH_ENT_POINT, SKETCH_ENT_ARC) || entity.p0 < 0 ||
          entity.p0 >= sk->points_num)
      {
        return false;
      }
      center_x = src.co(entity.p0).x;
      center_y = src.co(entity.p0).y;
    }
    const double full = 2.0 * 3.14159265358979323846;
    const double intervals = (std::fabs(pattern.value) >= full - 1.0e-5) ? double(count) : double(count - 1);
    for (int k = 1; k < count; k++) {
      const double angle = pattern.value * double(k) / intervals;
      const double c = std::cos(angle), s = std::sin(angle);
      r_placements[size_t(k)] = {c,
                                 s,
                                 center_x - c * center_x + s * center_y,
                                 center_y - s * center_x - c * center_y};
    }
    return true;
  }
  if (pattern.type == SKETCH_PATTERN_LINEAR) {
    double dx = std::cos(pattern.angle), dy = std::sin(pattern.angle);
    const int axis = pattern_entity_uid(sk, pattern.axis_uid, entity_index);
    if (pattern.axis_uid > 0 &&
        (axis < 0 || sk->entities[axis].type != SKETCH_ENT_LINE))
    {
      return false;
    }
    if (axis >= 0 && sk->entities[axis].type == SKETCH_ENT_LINE) {
      const SketchEntity &line = sk->entities[axis];
      dx = src.co(line.p1).x - src.co(line.p0).x;
      dy = src.co(line.p1).y - src.co(line.p0).y;
      const double len = std::hypot(dx, dy);
      if (len > 1.0e-12) {
        dx /= len;
        dy /= len;
      }
    }
    const bool bidirectional = (pattern.options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) != 0;
    const bool total_length = (pattern.options & SKETCH_PATTERN_LINEAR_TOTAL_LENGTH) != 0;
    const double intervals = bidirectional ? 2.0 * double(pattern.count) : double(pattern.count - 1);
    const double spacing = total_length ? pattern.value / std::max(intervals, 1.0) : pattern.value;
    for (int k = 1; k < count; k++) {
      const int step = bidirectional && k > pattern.count ? k - pattern.count : k;
      const double sign = bidirectional && k > pattern.count ? -1.0 : 1.0;
      const double distance = sign * double(step) * spacing;
      r_placements[size_t(k)].tx = dx * distance;
      r_placements[size_t(k)].ty = dy * distance;
    }
    return true;
  }
  if (pattern.type == SKETCH_PATTERN_RECT) {
    double dx = std::cos(pattern.angle), dy = std::sin(pattern.angle);
    double bx = std::cos(pattern.angle_b), by = std::sin(pattern.angle_b);
    const int axis = pattern_entity_uid(sk, pattern.axis_uid, entity_index);
    if (pattern.axis_uid > 0 &&
        (axis < 0 || sk->entities[axis].type != SKETCH_ENT_LINE))
    {
      return false;
    }
    if (axis >= 0 && sk->entities[axis].type == SKETCH_ENT_LINE) {
      const SketchEntity &line = sk->entities[axis];
      dx = src.co(line.p1).x - src.co(line.p0).x;
      dy = src.co(line.p1).y - src.co(line.p0).y;
      const double len = std::hypot(dx, dy);
      if (len > 1.0e-12) {
        dx /= len;
        dy /= len;
      }
    }
    const int axis_b = pattern_entity_uid(sk, pattern.axis_b_uid, entity_index);
    if (pattern.axis_b_uid > 0 &&
        (axis_b < 0 || sk->entities[axis_b].type != SKETCH_ENT_LINE))
    {
      return false;
    }
    if (axis_b >= 0 && sk->entities[axis_b].type == SKETCH_ENT_LINE) {
      const SketchEntity &line = sk->entities[axis_b];
      bx = src.co(line.p1).x - src.co(line.p0).x;
      by = src.co(line.p1).y - src.co(line.p0).y;
      const double len = std::hypot(bx, by);
      if (len > 1.0e-12) {
        bx /= len;
        by /= len;
      }
    }
    const int columns = std::max(pattern.count, 1);
    for (int k = 1; k < count; k++) {
      const int col = k % columns;
      const int row = k / columns;
      r_placements[size_t(k)].tx = double(col) * pattern.value * dx + double(row) * pattern.value_b * bx;
      r_placements[size_t(k)].ty = double(col) * pattern.value * dy + double(row) * pattern.value_b * by;
    }
    return true;
  }
  return false;
}


}  // namespace blender::bke::sketch_pattern
