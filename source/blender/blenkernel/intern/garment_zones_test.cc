/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Board zones from a box body in T pose: the columns follow the torso, not the
 * arm span, each column shows the body from its own side, and a point takes the
 * body part of the zone it is in.
 */

#include <algorithm>
#include <cfloat>

#include "BLI_vector.hh"

#include "BKE_garment_zones.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

static void add_box(Vector<float3> &positions,
                    Vector<int3> &tris,
                    const float3 &min,
                    const float3 &max)
{
  const int base = int(positions.size());
  for (int corner = 0; corner < 8; corner++) {
    positions.append(float3(
        (corner & 1) ? max.x : min.x, (corner & 2) ? max.y : min.y, (corner & 4) ? max.z : min.z));
  }
  const int quads[6][4] = {
      {0, 1, 3, 2}, {4, 6, 7, 5}, {0, 4, 5, 1}, {2, 3, 7, 6}, {0, 2, 6, 4}, {1, 5, 7, 3}};
  for (const auto &quad : quads) {
    tris.append(int3(base + quad[0], base + quad[1], base + quad[2]));
    tris.append(int3(base + quad[0], base + quad[2], base + quad[3]));
  }
}

/**
 * Torso 360 wide and 290 deep, 790 high; arms straight out to x = +-577 between z 527 and
 * 623; a nose block on the front (-Y) out to y = -200 between z 700 and 740.
 */
struct ZoneBody {
  Vector<float3> positions;
  Vector<int3> tris;

  ZoneBody()
  {
    add_box(positions, tris, float3(-180, -145, 0), float3(180, 145, 790));
    add_box(positions, tris, float3(-577, -48, 527), float3(-180, 48, 623));
    add_box(positions, tris, float3(180, -48, 527), float3(577, 48, 623));
    add_box(positions, tris, float3(-20, -200, 700), float3(20, -145, 740));
  }
};

/** Leftmost and rightmost crossing of a closed outline with the line at height \a y. */
static float2 outline_span(const Span<float2> outline, const float y)
{
  float2 span(FLT_MAX, -FLT_MAX);
  for (const int i : outline.index_range()) {
    const float2 a = outline[i];
    const float2 b = outline[(i + 1) % outline.size()];
    if ((a.y - y) * (b.y - y) > 0.0f || a.y == b.y) {
      continue;
    }
    const float x = a.x + (b.x - a.x) * ((y - a.y) / (b.y - a.y));
    span = float2(std::min(span.x, x), std::max(span.y, x));
  }
  return span;
}

TEST(garment_zones, ColumnsFollowTheTorso)
{
  const ZoneBody body;
  GarmentBoardZones zones;
  float3 body_min;
  float3 body_max;
  ASSERT_TRUE(BKE_garment_board_zones(body.positions, body.tris, zones, body_min, body_max));
  EXPECT_FLOAT_EQ(body_min.x, -577.0f);
  EXPECT_FLOAT_EQ(body_max.z, 790.0f);
  EXPECT_NEAR(zones.height, 790.0f, 1.0e-3f);
  /* Front and back: the torso's 360 without the arms; sides: the body's 345 depth. */
  const float front = 360.0f + 2.0f * GARMENT_ZONE_MARGIN_MM;
  const float side = 345.0f + 2.0f * GARMENT_ZONE_MARGIN_MM;
  EXPECT_NEAR(zones.width, 2.0f * (front + side), 0.01f);
  ASSERT_EQ(zones.zones.size(), 7);
  EXPECT_EQ(zones.zones[0].part, GARMENT_PART_BACK);
  EXPECT_NEAR(zones.zones[0].max.x, front, 0.01f);
  EXPECT_NEAR(zones.zones[2].min.x, front + side, 0.01f);

  const float back_mid = 0.5f * front;
  const float right_mid = front + 0.5f * side;
  const float front_mid = front + side + 0.5f * front;
  const float left_mid = 2.0f * front + 1.5f * side;
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(back_mid, 400)), GARMENT_PART_BACK);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(right_mid, 400)), GARMENT_PART_SLEEVE_RIGHT);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(front_mid, 400)), GARMENT_PART_FRONT);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(left_mid, 400)), GARMENT_PART_SLEEVE_LEFT);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(front_mid, 940)), GARMENT_PART_COLLAR);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(right_mid, -150)), GARMENT_PART_CUFF_RIGHT);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(left_mid, -150)), GARMENT_PART_CUFF_LEFT);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(-10, 400)), GARMENT_PART_NONE);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(back_mid, 940)), GARMENT_PART_NONE);
  EXPECT_EQ(BKE_garment_zone_part(zones.zones, float2(front_mid, -150)), GARMENT_PART_NONE);
}

TEST(garment_zones, SilhouettesFaceTheirSide)
{
  const ZoneBody body;
  GarmentBoardZones zones;
  float3 body_min;
  float3 body_max;
  ASSERT_TRUE(BKE_garment_board_zones(body.positions, body.tris, zones, body_min, body_max));
  const float front = 360.0f + 2.0f * GARMENT_ZONE_MARGIN_MM;
  const float side = 345.0f + 2.0f * GARMENT_ZONE_MARGIN_MM;
  const float right_mid = front + 0.5f * side;
  const float front_mid = front + side + 0.5f * front;
  const float left_mid = 2.0f * front + 1.5f * side;
  for (const Vector<float2> &outline : zones.silhouettes) {
    EXPECT_GT(outline.size(), 4);
  }

  /* Front: the torso below the arms, the arms cut half a margin past it. */
  const float2 waist = outline_span(zones.silhouettes[GARMENT_VIEW_FRONT], 300.0f);
  EXPECT_NEAR(waist.x, front_mid - 180.0f, 0.01f);
  EXPECT_NEAR(waist.y, front_mid + 180.0f, 0.01f);
  const float2 arms = outline_span(zones.silhouettes[GARMENT_VIEW_FRONT], 575.0f);
  const float reach = 180.0f + 0.5f * GARMENT_ZONE_MARGIN_MM;
  EXPECT_NEAR(arms.x, front_mid - reach, 0.01f);
  EXPECT_NEAR(arms.y, front_mid + reach, 0.01f);

  /* Body centre in Y is -27.5. Seen from the right, the front (-Y) is on the right; seen
   * from the left, on the left. The nose sits out by 172.5, the chest by 117.5. */
  const float2 right_chest = outline_span(zones.silhouettes[GARMENT_VIEW_RIGHT], 400.0f);
  const float2 right_nose = outline_span(zones.silhouettes[GARMENT_VIEW_RIGHT], 720.0f);
  EXPECT_NEAR(right_chest.y, right_mid + 117.5f, 0.01f);
  EXPECT_NEAR(right_nose.y, right_mid + 172.5f, 0.01f);
  EXPECT_NEAR(right_nose.x, right_chest.x, 0.01f);
  const float2 left_chest = outline_span(zones.silhouettes[GARMENT_VIEW_LEFT], 400.0f);
  const float2 left_nose = outline_span(zones.silhouettes[GARMENT_VIEW_LEFT], 720.0f);
  EXPECT_NEAR(left_chest.x, left_mid - 117.5f, 0.01f);
  EXPECT_NEAR(left_nose.x, left_mid - 172.5f, 0.01f);
}

TEST(garment_zones, PackRoundTrip)
{
  const ZoneBody body;
  GarmentBoardZones zones;
  float3 body_min;
  float3 body_max;
  ASSERT_TRUE(BKE_garment_board_zones(body.positions, body.tris, zones, body_min, body_max));
  Vector<double> values;
  BKE_garment_board_zones_pack(zones, values);
  GarmentBoardZones back;
  ASSERT_TRUE(BKE_garment_board_zones_unpack(values, back));
  EXPECT_FLOAT_EQ(back.width, zones.width);
  EXPECT_FLOAT_EQ(back.height, zones.height);
  ASSERT_EQ(back.zones.size(), zones.zones.size());
  for (const int i : zones.zones.index_range()) {
    EXPECT_EQ(back.zones[i].part, zones.zones[i].part);
    EXPECT_FLOAT_EQ(back.zones[i].max.x, zones.zones[i].max.x);
  }
  for (const int view : IndexRange(4)) {
    ASSERT_EQ(back.silhouettes[view].size(), zones.silhouettes[view].size());
  }
  values.remove_last();
  EXPECT_FALSE(BKE_garment_board_zones_unpack(values, back));
  EXPECT_FALSE(BKE_garment_board_zones(body.positions, Span<int3>(), zones, body_min, body_max));
}

}  // namespace blender::bke::tests
