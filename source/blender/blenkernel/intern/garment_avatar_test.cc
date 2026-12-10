/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Avatar winding. Cloth contact takes the face winding as the outward side.
 */

#include <algorithm>
#include <cstdio>
#include <string>

#include "BLI_math_vector.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_path_utils.hh"
#include "BLI_vector.hh"

#include "BKE_garment.hh"
#include "BKE_garment_zones.hh"
#include "BKE_gtest_base.hh"
#include "BKE_lib_id.hh"
#include "BKE_mesh.hh"

#include "DNA_mesh_types.h"

#include "testing/testing.h"

namespace blender::bke::tests {

class garment_avatar : public BlenderGTestBase {};

/** Closed tetrahedron, every face wound outward. */
static Mesh *tetrahedron()
{
  Mesh *mesh = BKE_mesh_new_nomain(4, 0, 4, 12);
  mesh->vert_positions_for_write().copy_from(
      {float3(0, 0, 0), float3(1, 0, 0), float3(0, 1, 0), float3(0, 0, 1)});
  mesh->face_offsets_for_write().copy_from({0, 3, 6, 9, 12});
  mesh->corner_verts_for_write().copy_from({0, 2, 1, 0, 1, 3, 0, 3, 2, 1, 2, 3});
  return mesh;
}

static void reverse_face(Mesh *mesh, const int face)
{
  MutableSpan<int> corners = mesh->corner_verts_for_write().slice(mesh->faces()[face]);
  std::reverse(corners.begin(), corners.end());
}

TEST_F(garment_avatar, WindingCheckSeesFlips)
{
  Mesh *mesh = tetrahedron();
  GarmentAvatarWinding winding = BKE_garment_avatar_winding(*mesh);
  EXPECT_EQ(winding.boundary_edges, 0);
  EXPECT_EQ(winding.flipped_edges, 0);
  EXPECT_EQ(winding.nonmanifold_edges, 0);
  EXPECT_EQ(winding.parts, 1);
  EXPECT_EQ(winding.inward_parts, 0);

  /* One face against its three neighbours. */
  reverse_face(mesh, 3);
  winding = BKE_garment_avatar_winding(*mesh);
  EXPECT_EQ(winding.flipped_edges, 3);

  /* Every face inward: consistent, but the part encloses negative volume. */
  for (const int face : IndexRange(3)) {
    reverse_face(mesh, face);
  }
  winding = BKE_garment_avatar_winding(*mesh);
  EXPECT_EQ(winding.flipped_edges, 0);
  EXPECT_EQ(winding.inward_parts, 1);
  BKE_id_free(nullptr, mesh);
}

static std::string hm08_dir()
{
  char dir[FILE_MAX];
  BLI_path_join(dir,
                blender::tests::flags_test_release_dir().c_str(),
                "datafiles",
                "garment",
                "hm08");
  return dir;
}

/** The installed body group matches base.obj and is a closed outward surface. */
TEST_F(garment_avatar, Hm08BaseMatchesFile)
{
  const std::string dir = hm08_dir();
  Mesh *mesh = BKE_garment_avatar_hm08_base(dir.c_str());
  ASSERT_NE(mesh, nullptr) << dir;
  EXPECT_EQ(mesh->verts_num, 13380);
  EXPECT_EQ(mesh->faces_num, 13378);
  const GarmentAvatarWinding winding = BKE_garment_avatar_winding(*mesh);
  EXPECT_EQ(winding.boundary_edges, 0);
  EXPECT_EQ(winding.flipped_edges, 0);
  EXPECT_EQ(winding.nonmanifold_edges, 0);
  EXPECT_EQ(winding.parts, 1);
  EXPECT_EQ(winding.inward_parts, 0);
  EXPECT_EQ(BKE_garment_avatar_crossing_pairs(*mesh), 0);

  const std::string obj_path = dir + "/3dobjs/base.obj";
  FILE *file = fopen(obj_path.c_str(), "rb");
  ASSERT_NE(file, nullptr) << obj_path;
  Vector<float3> obj;
  char line[256];
  while (fgets(line, sizeof(line), file) != nullptr && obj.size() < 13380) {
    if (line[0] == 'v' && line[1] == ' ') {
      float x, y, z;
      if (sscanf(line + 2, "%f %f %f", &x, &y, &z) == 3) {
        obj.append(float3(x, y, z));
      }
    }
  }
  fclose(file);
  ASSERT_EQ(obj.size(), 13380);
  float ymin = obj[0].y;
  for (const float3 &p : obj) {
    ymin = std::min(ymin, p.y);
  }
  const Span<float3> got = mesh->vert_positions();
  for (const int i : IndexRange(13380)) {
    const float3 expect((obj[i].x) * 100.0f,
                        (-obj[i].z) * 100.0f,
                        (obj[i].y - ymin) * 100.0f);
    EXPECT_NEAR(got[i].x, expect.x, 0.05f) << i;
    EXPECT_NEAR(got[i].y, expect.y, 0.05f) << i;
    EXPECT_NEAR(got[i].z, expect.z, 0.05f) << i;
    if (HasFailure()) {
      break;
    }
  }
  BKE_id_free(nullptr, mesh);
}

/** Fitted T-pose bodies hit the tape targets and stay closed, with a level arm. */
TEST_F(garment_avatar, Hm08PresetsFitAndPose)
{
  const std::string dir = hm08_dir();
  for (const int standard : {int(GARMENT_AVATAR_WOMEN_160_84A), int(GARMENT_AVATAR_MEN_170_88A)}) {
    const GarmentAvatarSpec spec = BKE_garment_avatar_spec(standard);
    Vector<GarmentAvatarGirth> girths;
    Vector<GarmentAvatarPoint> points;
    bool self_hit = true;
    GarmentAvatarArm arm;
    Mesh *mesh = BKE_garment_avatar_create_from_dir(
        dir.c_str(), spec, girths, self_hit, &arm, &points);
    ASSERT_NE(mesh, nullptr) << spec.name;
    EXPECT_FALSE(self_hit);
    const GarmentAvatarWinding winding = BKE_garment_avatar_winding(*mesh);
    EXPECT_EQ(winding.boundary_edges, 0) << spec.name;
    EXPECT_EQ(winding.flipped_edges, 0) << spec.name;
    EXPECT_EQ(winding.nonmanifold_edges, 0) << spec.name;
    EXPECT_EQ(winding.inward_parts, 0) << spec.name;
    ASSERT_EQ(girths.size(), 3);
    for (const GarmentAvatarGirth &girth : girths) {
      EXPECT_NEAR(girth.measured_mm, girth.target_mm, 1.0f) << spec.name << " " << girth.name;
    }
    const float reach = math::distance(arm.tip, arm.root);
    EXPECT_GT(reach, 400.0f) << spec.name;
    EXPECT_LT(std::abs(arm.tip.z - arm.root.z), 0.09f * reach) << spec.name;
    EXPECT_GT(arm.tip.x, 100.0f) << spec.name;
    EXPECT_GT(points.size(), 0);
    const Span<float3> positions = mesh->vert_positions();
    for (const GarmentAvatarPoint &point : points) {
      ASSERT_GE(point.vertex, 0);
      ASSERT_LT(point.vertex, mesh->verts_num);
      EXPECT_LT(math::distance(positions[point.vertex], point.position), 0.05f) << point.name;
    }
    Vector<int3> tris;
    const OffsetIndices faces = mesh->faces();
    const Span<int> corners = mesh->corner_verts();
    for (const int face_index : faces.index_range()) {
      const IndexRange face = faces[face_index];
      const int i0 = corners[face[0]];
      for (const int k : IndexRange(1, face.size() - 2)) {
        tris.append(int3(i0, corners[face[k]], corners[face[k + 1]]));
      }
    }
    GarmentBoardZones zones;
    float3 body_min, body_max;
    ASSERT_TRUE(BKE_garment_board_zones(positions, tris, zones, body_min, body_max));
    ASSERT_EQ(zones.zones.size(), 7);
    EXPECT_EQ(zones.zones[0].part, GARMENT_PART_BACK);
    EXPECT_EQ(zones.zones[1].part, GARMENT_PART_SLEEVE_RIGHT);
    EXPECT_EQ(zones.zones[2].part, GARMENT_PART_FRONT);
    EXPECT_EQ(zones.zones[3].part, GARMENT_PART_SLEEVE_LEFT);
    EXPECT_GT(zones.silhouettes[GARMENT_VIEW_FRONT].size(), 4);
    BKE_id_free(nullptr, mesh);
  }
}

}  // namespace blender::bke::tests
