/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Board zones and body silhouettes from the avatar mesh. The body is cut into
 * horizontal slices; each slice gives, along world X and along world Y, the
 * ranges the body covers. A silhouette is the outer edge of those ranges
 * slice by slice, so it is the body's envelope seen from that side: rough at
 * an armpit, but it only serves as a reference to draw on.
 */

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "BLI_array.hh"
#include "BLI_math_vector.hh"

#include "BKE_garment_zones.hh"

namespace blender {

/** Ranges of a slice closer than this are one. */
constexpr float ZONE_JOIN_MM = 0.5f;
/** A central range wider than this share of the body's extent includes the arms. */
constexpr float ZONE_TORSO_SHARE = 0.6f;
/** A silhouette reaches this far into its column's margin before it is cut. */
constexpr float ZONE_REACH_SHARE = 0.5f;
constexpr double ZONE_PACK_VERSION = 1.0;

/** Sort and join the ranges of one slice. A range is (low, high). */
static void zone_merge(Vector<float2> &ranges)
{
  std::sort(
      ranges.begin(), ranges.end(), [](const float2 &a, const float2 &b) { return a.x < b.x; });
  Vector<float2> merged;
  for (const float2 &range : ranges) {
    if (!merged.is_empty() && range.x <= merged.last().y + ZONE_JOIN_MM) {
      merged.last().y = std::max(merged.last().y, range.y);
    }
    else {
      merged.append(range);
    }
  }
  ranges = std::move(merged);
}

/**
 * Half the torso's extent along one axis: the widest range holding the body's centre that
 * is narrow enough not to include the arms. A body that is never that narrow, such as a
 * plain box, uses its widest central range.
 */
static float zone_torso_half(const Span<Vector<float2>> slices,
                             const float center,
                             const float extent)
{
  float narrow = 0.0f;
  float widest = 0.0f;
  for (const Vector<float2> &ranges : slices) {
    for (const float2 &range : ranges) {
      if (range.x <= center && center <= range.y) {
        const float width = range.y - range.x;
        widest = std::max(widest, width);
        if (width < ZONE_TORSO_SHARE * extent) {
          narrow = std::max(narrow, width);
        }
      }
    }
  }
  const float width = narrow > 0.0f ? narrow : (widest > 0.0f ? widest : extent);
  return 0.5f * width;
}

/** Drop points in the middle of a straight vertical run. */
static Vector<float2> zone_simplify(const Span<float2> chain)
{
  Vector<float2> kept;
  for (const int i : chain.index_range()) {
    if (i > 0 && i + 1 < chain.size() && std::abs(chain[i - 1].x - chain[i].x) < 0.05f &&
        std::abs(chain[i + 1].x - chain[i].x) < 0.05f)
    {
      continue;
    }
    kept.append(chain[i]);
  }
  return kept;
}

bool BKE_garment_board_zones(const Span<float3> positions,
                             const Span<int3> tris,
                             GarmentBoardZones &r_zones,
                             float3 &r_body_min,
                             float3 &r_body_max)
{
  r_zones = GarmentBoardZones();
  if (tris.is_empty()) {
    return false;
  }
  float3 min(FLT_MAX);
  float3 max(-FLT_MAX);
  for (const int3 &tri : tris) {
    for (const int i : {tri.x, tri.y, tri.z}) {
      min = math::min(min, positions[i]);
      max = math::max(max, positions[i]);
    }
  }
  const float height = max.z - min.z;
  if (!(height > 0.0f)) {
    return false;
  }
  r_body_min = min;
  r_body_max = max;

  /* Slices start and end just inside the body, where a cut still meets it. */
  const float inset = std::min(0.5f, 0.001f * height);
  const int count = std::max(2, int(std::ceil(height / GARMENT_ZONE_SLICE_MM)) + 1);
  const float z0 = min.z + inset;
  const float step = (height - 2.0f * inset) / float(count - 1);
  Array<Vector<float2>> along_x(count);
  Array<Vector<float2>> along_y(count);
  for (const int3 &tri : tris) {
    const float3 p[3] = {positions[tri.x], positions[tri.y], positions[tri.z]};
    const float low = std::min({p[0].z, p[1].z, p[2].z});
    const float high = std::max({p[0].z, p[1].z, p[2].z});
    const int k0 = std::max(0, int(std::ceil((low - z0) / step)));
    const int k1 = std::min(count - 1, int(std::floor((high - z0) / step)));
    for (int k = k0; k <= k1; k++) {
      const float z = z0 + step * float(k);
      float2 range_x(FLT_MAX, -FLT_MAX);
      float2 range_y(FLT_MAX, -FLT_MAX);
      bool hit = false;
      for (int e = 0; e < 3; e++) {
        const float3 &a = p[e];
        const float3 &b = p[(e + 1) % 3];
        if (a.z == b.z || (a.z - z) * (b.z - z) > 0.0f) {
          continue;
        }
        const float3 q = a + (b - a) * ((z - a.z) / (b.z - a.z));
        range_x = float2(std::min(range_x.x, q.x), std::max(range_x.y, q.x));
        range_y = float2(std::min(range_y.x, q.y), std::max(range_y.y, q.y));
        hit = true;
      }
      if (hit) {
        along_x[k].append(range_x);
        along_y[k].append(range_y);
      }
    }
  }
  for (const int k : IndexRange(count)) {
    zone_merge(along_x[k]);
    zone_merge(along_y[k]);
  }

  const float2 center = 0.5f * (float2(min.x, min.y) + float2(max.x, max.y));
  const float half_x = zone_torso_half(along_x, center.x, max.x - min.x);
  const float half_y = zone_torso_half(along_y, center.y, max.y - min.y);
  const float width_x = 2.0f * (half_x + GARMENT_ZONE_MARGIN_MM);
  const float width_y = std::max(2.0f * (half_y + GARMENT_ZONE_MARGIN_MM),
                                 GARMENT_ZONE_SIDE_MIN_MM);
  const float widths[4] = {width_x, width_y, width_x, width_y};
  float left[4];
  float x = 0.0f;
  for (const int view : IndexRange(4)) {
    left[view] = x;
    x += widths[view];
  }
  r_zones.width = x;
  r_zones.height = height;

  for (const int view : IndexRange(4)) {
    /* The back and front look along world Y and show X; the sides look along X and show Y.
     * Seen from the back or the right, the shown axis runs right to left. */
    const bool shows_x = view == GARMENT_VIEW_BACK || view == GARMENT_VIEW_FRONT;
    const Span<Vector<float2>> slices = shows_x ? along_x.as_span() : along_y.as_span();
    const float c = shows_x ? center.x : center.y;
    const float sign = (view == GARMENT_VIEW_FRONT || view == GARMENT_VIEW_LEFT) ? 1.0f : -1.0f;
    const float mid = left[view] + 0.5f * widths[view];
    const float reach = (shows_x ? half_x : half_y) + ZONE_REACH_SHARE * GARMENT_ZONE_MARGIN_MM;
    Vector<float2> lower;
    Vector<float2> upper;
    for (const int k : IndexRange(count)) {
      float low = FLT_MAX;
      float high = -FLT_MAX;
      for (const float2 &range : slices[k]) {
        const float a = std::max(range.x - c, -reach);
        const float b = std::min(range.y - c, reach);
        if (a <= b) {
          low = std::min(low, a);
          high = std::max(high, b);
        }
      }
      if (low > high) {
        continue;
      }
      const float y = z0 + step * float(k) - min.z;
      const float bx0 = mid + sign * low;
      const float bx1 = mid + sign * high;
      lower.append(float2(std::min(bx0, bx1), y));
      upper.append(float2(std::max(bx0, bx1), y));
    }
    Vector<float2> &outline = r_zones.silhouettes[view];
    outline.extend(zone_simplify(lower));
    const Vector<float2> right = zone_simplify(upper);
    for (int i = int(right.size()) - 1; i >= 0; i--) {
      outline.append(right[i]);
    }
  }

  const auto column = [&](const int view, const float y0, const float y1, const int part) {
    GarmentBoardZone zone;
    zone.part = part;
    zone.min = float2(left[view], y0);
    zone.max = float2(left[view] + widths[view], y1);
    r_zones.zones.append(zone);
  };
  column(GARMENT_VIEW_BACK, 0.0f, height, GARMENT_PART_BACK);
  column(GARMENT_VIEW_RIGHT, 0.0f, height, GARMENT_PART_SLEEVE_RIGHT);
  column(GARMENT_VIEW_FRONT, 0.0f, height, GARMENT_PART_FRONT);
  column(GARMENT_VIEW_LEFT, 0.0f, height, GARMENT_PART_SLEEVE_LEFT);
  column(GARMENT_VIEW_FRONT, height, height + GARMENT_ZONE_BAND_MM, GARMENT_PART_COLLAR);
  column(GARMENT_VIEW_RIGHT, -GARMENT_ZONE_BAND_MM, 0.0f, GARMENT_PART_CUFF_RIGHT);
  column(GARMENT_VIEW_LEFT, -GARMENT_ZONE_BAND_MM, 0.0f, GARMENT_PART_CUFF_LEFT);
  return true;
}

int BKE_garment_zone_part(const Span<GarmentBoardZone> zones, const float2 point)
{
  for (const GarmentBoardZone &zone : zones) {
    if (point.x >= zone.min.x && point.x <= zone.max.x && point.y >= zone.min.y &&
        point.y <= zone.max.y)
    {
      return zone.part;
    }
  }
  return GARMENT_PART_NONE;
}

void BKE_garment_board_zones_pack(const GarmentBoardZones &zones, Vector<double> &r_values)
{
  r_values.clear();
  r_values.append(ZONE_PACK_VERSION);
  r_values.append(zones.width);
  r_values.append(zones.height);
  r_values.append(double(zones.zones.size()));
  for (const GarmentBoardZone &zone : zones.zones) {
    const double row[5] = {double(zone.part), zone.min.x, zone.min.y, zone.max.x, zone.max.y};
    r_values.extend(Span<double>(row, 5));
  }
  for (const Vector<float2> &outline : zones.silhouettes) {
    r_values.append(double(outline.size()));
    for (const float2 &point : outline) {
      r_values.append(point.x);
      r_values.append(point.y);
    }
  }
}

bool BKE_garment_board_zones_unpack(const Span<double> values, GarmentBoardZones &r_zones)
{
  r_zones = GarmentBoardZones();
  int64_t at = 0;
  const auto take = [&](double &r_value) {
    if (at >= values.size()) {
      return false;
    }
    r_value = values[at++];
    return std::isfinite(r_value);
  };
  double version = 0.0;
  double width = 0.0;
  double height = 0.0;
  double zone_count = 0.0;
  if (!take(version) || version != ZONE_PACK_VERSION || !take(width) || !take(height) ||
      !take(zone_count) || zone_count < 0.0 || zone_count > 64.0)
  {
    return false;
  }
  r_zones.width = float(width);
  r_zones.height = float(height);
  for (int i = 0; i < int(zone_count); i++) {
    double part = 0.0;
    double2 lo;
    double2 hi;
    if (!take(part) || !take(lo.x) || !take(lo.y) || !take(hi.x) || !take(hi.y)) {
      r_zones = GarmentBoardZones();
      return false;
    }
    GarmentBoardZone zone;
    zone.part = int(part);
    zone.min = float2(lo);
    zone.max = float2(hi);
    r_zones.zones.append(zone);
  }
  for (Vector<float2> &outline : r_zones.silhouettes) {
    double point_count = 0.0;
    if (!take(point_count) || point_count < 0.0 || point_count > double(values.size())) {
      r_zones = GarmentBoardZones();
      return false;
    }
    for (int i = 0; i < int(point_count); i++) {
      double2 point;
      if (!take(point.x) || !take(point.y)) {
        r_zones = GarmentBoardZones();
        return false;
      }
      outline.append(float2(point));
    }
  }
  return at == values.size();
}

}  // namespace blender
