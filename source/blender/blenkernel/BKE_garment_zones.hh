/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Zones of the pattern board, laid out from the avatar:
 * four columns left to right, back | right side | front | left side, each with
 * the body seen from that side drawn 1:1 behind it; a collar band above the
 * front and a cuff band below each side. A piece drawn in a zone takes its
 * body part.
 *
 * Board millimetres: x from the left edge of the back column, y up from the
 * avatar's lowest point, so a silhouette stands at the avatar's own heights.
 * The avatar faces -Y, so world +X is its left.
 */

#pragma once

#include <array>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_garment_types.h"

namespace blender {

/** Board columns, left to right. */
enum eGarmentBoardView {
  GARMENT_VIEW_BACK = 0,
  GARMENT_VIEW_RIGHT = 1,
  GARMENT_VIEW_FRONT = 2,
  GARMENT_VIEW_LEFT = 3,
};

/** Margin either side of the body in a column. */
constexpr float GARMENT_ZONE_MARGIN_MM = 100.0f;
/** Narrowest side column: room for a sleeve. */
constexpr float GARMENT_ZONE_SIDE_MIN_MM = 500.0f;
/** Height of the collar band above the front and of the cuff bands below the sides. */
constexpr float GARMENT_ZONE_BAND_MM = 300.0f;
/** Height between silhouette slices. */
constexpr float GARMENT_ZONE_SLICE_MM = 10.0f;

/** A board rectangle and the body part a piece in it takes. */
struct GarmentBoardZone {
  int part = GARMENT_PART_NONE;
  float2 min = float2(0.0f);
  float2 max = float2(0.0f);
};

struct GarmentBoardZones {
  Vector<GarmentBoardZone> zones;
  /** One closed outline per #eGarmentBoardView, empty when the body has no slice. */
  std::array<Vector<float2>, 4> silhouettes;
  /** Right edge of the left column. */
  float width = 0.0f;
  /** Avatar height, the top of the columns. */
  float height = 0.0f;
};

/**
 * Zones and silhouettes of a body given by world positions in millimetres and triangles.
 * A column is as wide as the torso seen from its side plus a margin either way; arms
 * reaching past it are cut at its edge. Also returns the body's world bounds, which place
 * the board. False when the body has no triangle or no height.
 */
bool BKE_garment_board_zones(Span<float3> positions,
                             Span<int3> tris,
                             GarmentBoardZones &r_zones,
                             float3 &r_body_min,
                             float3 &r_body_max);

/** The body part of the first zone holding \a point, or #GARMENT_PART_NONE. */
int BKE_garment_zone_part(Span<GarmentBoardZone> zones, float2 point);

/** Flatten \a zones into numbers, for an ID property on the board object. */
void BKE_garment_board_zones_pack(const GarmentBoardZones &zones, Vector<double> &r_values);
/** Read back what #BKE_garment_board_zones_pack wrote. False when the numbers do not fit. */
bool BKE_garment_board_zones_unpack(Span<double> values, GarmentBoardZones &r_zones);

}  // namespace blender
