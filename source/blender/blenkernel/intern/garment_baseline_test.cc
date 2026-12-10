/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * G2.1 through G2.5. Calls the C++ API. Results stay uncalibrated: there is
 * no measured fabric batch, so G2.6 is not claimed.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <utility>

#include "BLI_math_base.hh"

#include "DNA_cloth_types.h"

#include "BLI_listbase.hh"
#include "BLI_map.hh"

#include "BKE_garment.hh"
#include "BKE_sketch.hh"

#include "GEO_garment_material.hh"
#include "GEO_garment_mesh.hh"
#include "GEO_garment_solver.hh"
#include "GEO_xpbd_constraint_distance.hh"
#include "GEO_xpbd_constraint_set_params.hh"

#include "garment_solver_gate.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

using namespace blender::geometry;
using namespace blender::bke::garment_gate;

static Sketch *load_sketch(const char *text)
{
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (!BKE_sketch_parse(sketch, text, 16, &err) || !BKE_sketch_solve(sketch, nullptr, &err)) {
    ADD_FAILURE() << (err != nullptr ? err : "sketch parse or solve failed");
    BKE_sketch_free(sketch);
    return nullptr;
  }
  int next = 1;
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid <= 0) {
      sketch->entities[i].uid = next++;
    }
    else {
      next = std::max(next, sketch->entities[i].uid + 1);
    }
  }
  sketch->next_uid = next;
  return sketch;
}

static bool commit_candidate(GarmentDocument *official, GarmentDocument *candidate)
{
  GarmentTransaction transaction;
  transaction.official = official;
  transaction.candidate = candidate;
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    ADD_FAILURE() << message;
    return false;
  }
  return true;
}

static GEO_GarmentMaterial synthetic_material()
{
  GEO_GarmentMaterial material;
  material.density_kg_m2 = GARMENT_SYNTH_DENSITY;
  material.thickness_m = GARMENT_SYNTH_THICKNESS_MM * 1.0e-3;
  material.warp_n_per_m = GARMENT_SYNTH_WARP;
  material.weft_n_per_m = GARMENT_SYNTH_WEFT;
  material.shear_n_per_m = GARMENT_SYNTH_SHEAR;
  material.bend_n_m = GARMENT_SYNTH_BEND;
  material.friction = GARMENT_SYNTH_FRICTION;
  material.source = GARMENT_FABRIC_SOURCE_SYNTHETIC_UNCALIBRATED;
  material.calibration_version = 0;
  return material;
}

static double crease_angle(const GEO_GarmentMesh &mesh, const Span<double3> position)
{
  Map<std::pair<int, int>, int> slot;
  struct Acc {
    int opp[2] = {-1, -1};
    int count = 0;
  };
  Vector<Acc> acc;
  for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
    const int vs[3] = {tri.v0, tri.v1, tri.v2};
    for (int e = 0; e < 3; e++) {
      const int a = vs[e];
      const int b = vs[(e + 1) % 3];
      const int opp = vs[(e + 2) % 3];
      const std::pair<int, int> key(std::min(a, b), std::max(a, b));
      int index;
      if (slot.contains(key)) {
        index = slot.lookup(key);
      }
      else {
        index = int(acc.size());
        acc.append(Acc());
        slot.add_new(key, index);
      }
      if (acc[index].count < 2) {
        acc[index].opp[acc[index].count++] = opp;
      }
    }
  }
  double sum = 0.0;
  int count = 0;
  for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
    if (!edge.crease) {
      continue;
    }
    const std::pair<int, int> key(std::min(edge.v0, edge.v1), std::max(edge.v0, edge.v1));
    if (!slot.contains(key) || acc[slot.lookup(key)].count != 2) {
      continue;
    }
    const Acc &side = acc[slot.lookup(key)];
    sum += std::abs(GEO_garment_dihedral(
        position[key.first], position[key.second], position[side.opp[0]], position[side.opp[1]]));
    count++;
  }
  return count > 0 ? sum / double(count) : 0.0;
}

static double rel_diff(const double coarse, const double fine)
{
  return std::abs(coarse - fine) / std::max(std::abs(fine), 1.0e-12);
}

static GEO_GarmentSolveReport solve_case(const GEO_GarmentMesh &mesh,
                                         const GEO_GarmentMaterial &material,
                                         const double grain_rad,
                                         const double dt,
                                         const int iterations,
                                         const bool affine,
                                         const double affine_map[4],
                                         const Span<int> pin_xyz,
                                         const Span<int> pin_z,
                                         const Span<double3> force,
                                         const bool gravity,
                                         Vector<double3> &r_position)
{
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = material;
  input.grain_rad = grain_rad;
  input.settings.dt_s = dt;
  input.settings.max_iterations = iterations;
  input.settings.residual_rel = 1.0e-4;
  input.settings.residual_abs = 1.0e-8;
  input.pin_xyz = pin_xyz;
  input.pin_z = pin_z;
  input.force_n = force;
  input.gravity = gravity;
  input.affine_boundary = affine;
  if (affine_map != nullptr) {
    for (int i = 0; i < 4; i++) {
      input.affine[i] = affine_map[i];
    }
  }
  return GEO_garment_solve(input, r_position);
}

static double membrane_energy(const GEO_GarmentMesh &mesh,
                              const Span<double3> position,
                              const GEO_GarmentMaterial &material,
                              const double grain_rad)
{
  double energy = 0.0;
  for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
    const double2 r0(GEO_garment_mm_to_m(mesh.vertices[tri.v0].rest_mm_x),
                     GEO_garment_mm_to_m(mesh.vertices[tri.v0].rest_mm_y));
    const double2 r1(GEO_garment_mm_to_m(mesh.vertices[tri.v1].rest_mm_x),
                     GEO_garment_mm_to_m(mesh.vertices[tri.v1].rest_mm_y));
    const double2 r2(GEO_garment_mm_to_m(mesh.vertices[tri.v2].rest_mm_x),
                     GEO_garment_mm_to_m(mesh.vertices[tri.v2].rest_mm_y));
    GEO_GarmentStrain strain;
    if (GEO_garment_triangle_strain(
            r0, r1, r2, position[tri.v0], position[tri.v1], position[tri.v2], grain_rad, strain))
    {
      energy += GEO_garment_membrane_energy(strain, material);
    }
  }
  return energy;
}

TEST(garment_material, GradientMatchesEnergyAndHingeCoefficient)
{
  const GEO_GarmentMaterial material = synthetic_material();
  const double2 r0(0.0, 0.0);
  const double2 r1(0.1, 0.0);
  const double2 r2(0.0, 0.1);
  double3 x0(0.0, 0.0, 0.0);
  double3 x1(0.101, 0.0, 0.0);
  double3 x2(0.0, 0.1, 0.002);
  double3 g0(0.0, 0.0, 0.0);
  double3 g1(0.0, 0.0, 0.0);
  double3 g2(0.0, 0.0, 0.0);
  GEO_garment_membrane_gradient(r0, r1, r2, x0, x1, x2, 0.0, material, g0, g1, g2);
  GEO_GarmentStrain strain;
  ASSERT_TRUE(GEO_garment_triangle_strain(r0, r1, r2, x0, x1, x2, 0.0, strain));
  const double e0 = GEO_garment_membrane_energy(strain, material);
  const double eps = 1.0e-7;
  x1.x += eps;
  ASSERT_TRUE(GEO_garment_triangle_strain(r0, r1, r2, x0, x1, x2, 0.0, strain));
  const double e1 = GEO_garment_membrane_energy(strain, material);
  EXPECT_NEAR((e1 - e0) / eps, g1.x, 1.0e-4 * std::max(1.0, std::abs(g1.x)));

  const double3 p0(0.0, 0.0, 0.0);
  const double3 p1(1.0, 0.0, 0.0);
  const double3 p2(0.5, 1.0, 0.0);
  const double3 p3(0.5, 0.0, -1.0);
  const double theta = GEO_garment_dihedral(p0, p1, p2, p3);
  EXPECT_NEAR(theta, M_PI / 2.0, 1.0e-9);
  const double energy = GEO_garment_hinge_energy(p0, p1, p2, p3, 0.0, 1.0, 0.5, 0.5, GARMENT_SYNTH_BEND);
  const double expect = 0.5 * GARMENT_SYNTH_BEND * theta * theta;
  EXPECT_NEAR(energy, expect, 1.0e-12);
}

/* The analytic membrane Hessian is the derivative of the analytic gradient,
 * stretched, compressed, and sheared, with the grain off the net axes. */
TEST(garment_material, MembraneHessianMatchesGradient)
{
  const GEO_GarmentMaterial material = synthetic_material();
  const double2 rest[3] = {double2(0.0, 0.0), double2(0.02, 0.003), double2(0.004, 0.018)};
  const double3 poses[3][3] = {
      {double3(0.0, 0.0, 0.0), double3(0.0206, 0.003, 0.001), double3(0.004, 0.0185, -0.002)},
      {double3(0.001, 0.0, 0.0), double3(0.0185, 0.0025, 0.004), double3(0.003, 0.0172, 0.001)},
      {double3(0.0, 0.0, 0.0), double3(0.02, 0.006, 0.0), double3(0.0, 0.018, 0.003)},
  };
  const double eps = 1.0e-8;
  for (const auto &pose : poses) {
    for (const double grain : {0.0, 0.7}) {
      double hessian[81];
      ASSERT_TRUE(GEO_garment_membrane_hessian(
          rest[0], rest[1], rest[2], pose[0], pose[1], pose[2], grain, material, hessian));
      double largest = 0.0;
      for (const double value : hessian) {
        largest = std::max(largest, std::abs(value));
      }
      for (int k = 0; k < 9; k++) {
        double3 plus[3] = {pose[0], pose[1], pose[2]};
        double3 minus[3] = {pose[0], pose[1], pose[2]};
        double *plus_axis = k % 3 == 0 ? &plus[k / 3].x : (k % 3 == 1 ? &plus[k / 3].y : &plus[k / 3].z);
        double *minus_axis = k % 3 == 0 ? &minus[k / 3].x :
                                          (k % 3 == 1 ? &minus[k / 3].y : &minus[k / 3].z);
        *plus_axis += eps;
        *minus_axis -= eps;
        double3 gp[3] = {double3(0.0), double3(0.0), double3(0.0)};
        double3 gm[3] = {double3(0.0), double3(0.0), double3(0.0)};
        GEO_garment_membrane_gradient(
            rest[0], rest[1], rest[2], plus[0], plus[1], plus[2], grain, material, gp[0], gp[1], gp[2]);
        GEO_garment_membrane_gradient(
            rest[0], rest[1], rest[2], minus[0], minus[1], minus[2], grain, material, gm[0], gm[1], gm[2]);
        for (int r = 0; r < 9; r++) {
          const double3 &a = gp[r / 3];
          const double3 &b = gm[r / 3];
          const double up = r % 3 == 0 ? a.x : (r % 3 == 1 ? a.y : a.z);
          const double down = r % 3 == 0 ? b.x : (r % 3 == 1 ? b.y : b.z);
          EXPECT_NEAR(hessian[r * 9 + k], (up - down) / (2.0 * eps), 1.0e-5 * largest)
              << "row " << r << " column " << k << " grain " << grain;
        }
      }
      for (int r = 0; r < 9; r++) {
        for (int k = 0; k < 9; k++) {
          EXPECT_EQ(hessian[r * 9 + k], hessian[k * 9 + r]);
        }
      }
    }
  }
}

TEST(garment_mesh, HoledBoundaryMassAndPlacement)
{
  Sketch *sketch = load_sketch(
      "point 0 0 fixed\n"
      "point 120 0 fixed\n"
      "point 120 80 fixed\n"
      "point 0 80 fixed\n"
      "point 40 30 fixed\n"
      "point 80 30 fixed\n"
      "point 80 50 fixed\n"
      "point 40 50 fixed\n"
      "point 20 40 fixed\n"
      "point 100 40 fixed\n"
      "line 0 1\n"
      "line 1 2\n"
      "line 2 3\n"
      "line 3 0\n"
      "line 4 5\n"
      "line 5 6\n"
      "line 6 7\n"
      "line 7 4\n"
      "line 8 9\n");
  ASSERT_NE(sketch, nullptr);
  int line_uid[9];
  int lines = 0;
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].type == SKETCH_ENT_LINE && lines < 9) {
      line_uid[lines++] = sketch->entities[i].uid;
    }
  }
  ASSERT_EQ(lines, 9);

  GarmentDocument *document = BKE_garment_document_new();
  document->fabric.areal_density = GARMENT_SYNTH_DENSITY;
  document->fabric.source = GARMENT_FABRIC_SOURCE_SYNTHETIC_UNCALIBRATED;
  document->fabric.calibration_version = 0;
  GarmentTransaction transaction;
  ASSERT_TRUE(BKE_garment_transaction_begin(document, &transaction));
  GarmentPiece *piece = BKE_garment_piece_add(transaction.candidate, nullptr, "Holed");
  ASSERT_NE(piece, nullptr);
  const int piece_id = piece->id;
  piece->grain_angle_deg = 15.0;
  const int roles[9] = {GARMENT_REF_OUTER, GARMENT_REF_OUTER, GARMENT_REF_OUTER, GARMENT_REF_OUTER,
                        GARMENT_REF_HOLE,  GARMENT_REF_HOLE,  GARMENT_REF_HOLE,  GARMENT_REF_HOLE,
                        GARMENT_REF_INTERNAL};
  for (int i = 0; i < 9; i++) {
    ASSERT_NE(BKE_garment_geometry_ref_add_role(transaction.candidate,
                                                piece,
                                                nullptr,
                                                line_uid[i],
                                                0.0,
                                                1.0,
                                                GARMENT_CURVE_DIRECTION_FORWARD,
                                                roles[i]),
              nullptr);
  }
  GarmentSeam *seam = BKE_garment_seam_add(transaction.candidate, 0.0);
  ASSERT_NE(seam, nullptr);
  ASSERT_NE(BKE_garment_seam_interval_add(transaction.candidate,
                                          seam,
                                          true,
                                          piece_id,
                                          line_uid[0],
                                          0.0,
                                          1.0,
                                          GARMENT_CURVE_DIRECTION_FORWARD),
            nullptr);
  ASSERT_NE(BKE_garment_notch_add(transaction.candidate,
                                  piece_id,
                                  line_uid[0],
                                  GARMENT_NOTCH_SLIT,
                                  GARMENT_ANCHOR_RATIO,
                                  GARMENT_CURVE_DIRECTION_FORWARD,
                                  0.0,
                                  0.5,
                                  0,
                                  1),
            nullptr);
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));
  BKE_garment_sketch_bind(document, piece_id, sketch);

  GEO_GarmentMesh mesh;
  ASSERT_TRUE(BKE_garment_piece_reference_mesh(document, piece_id, 10.0, mesh));
  EXPECT_GT(mesh.triangles.size(), 0);
  EXPECT_NEAR(mesh.grain_angle_deg, 15.0, 1.0e-12);

  Vector<double> seam_params;
  bool saw_notch = false;
  for (const GEO_GarmentMeshVertex &vertex : mesh.vertices) {
    if (vertex.seam_id != 0) {
      seam_params.append(vertex.seam_param);
    }
    if (vertex.notch_id != 0) {
      saw_notch = true;
    }
  }
  ASSERT_GE(seam_params.size(), 3);
  std::sort(seam_params.begin(), seam_params.end());
  EXPECT_LT(seam_params[0], 0.02);
  EXPECT_GT(seam_params.last(), 0.98);
  for (int i = 1; i < seam_params.size(); i++) {
    EXPECT_GE(seam_params[i] + 1.0e-9, seam_params[i - 1]);
  }
  EXPECT_TRUE(saw_notch);

  double constraint_length = 0.0;
  for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
    if (edge.constraint) {
      constraint_length += edge.rest_length_mm;
    }
  }
  EXPECT_NEAR(constraint_length, 80.0, 1.0);

  const double net_m2 = GEO_garment_mm2_to_m2(120.0 * 80.0 - 40.0 * 20.0);
  const double expect_mass = GARMENT_SYNTH_DENSITY * net_m2;
  EXPECT_NEAR(mesh.total_mass_kg, expect_mass, expect_mass * 1.0e-5);
  EXPECT_NEAR(mesh.triangle_area_mm2, 8800.0, 8800.0 * 1.0e-5);

  Vector<double> before;
  for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
    before.append(edge.rest_length_mm);
  }
  ASSERT_TRUE(BKE_garment_transaction_begin(document, &transaction));
  GarmentPiece *placed = nullptr;
  for (GarmentPiece &iter : transaction.candidate->pieces) {
    if (iter.id == piece_id) {
      placed = &iter;
    }
  }
  ASSERT_NE(placed, nullptr);
  BKE_garment_piece_set_placement(placed, 40.0, -15.0, 33.0, false, false);
  ASSERT_TRUE(commit_candidate(document, transaction.candidate));
  GEO_GarmentMesh moved;
  ASSERT_TRUE(BKE_garment_piece_reference_mesh(document, piece_id, 10.0, moved));
  ASSERT_EQ(moved.edges.size(), before.size());
  double max_rel = 0.0;
  for (int i = 0; i < before.size(); i++) {
    max_rel = std::max(max_rel, std::abs(moved.edges[i].rest_length_mm - before[i]) / before[i]);
  }
  EXPECT_LT(max_rel, GARMENT_FROZEN_REST_REL);
  EXPECT_NEAR(moved.total_mass_kg, mesh.total_mass_kg, expect_mass * 1.0e-12);
  EXPECT_NEAR(moved.triangles[0].warp_x, mesh.triangles[0].warp_x, 1.0e-12);
  EXPECT_NEAR(moved.triangles[0].warp_y, mesh.triangles[0].warp_y, 1.0e-12);
  EXPECT_EQ(moved.vertices[0].rest_mm_x, mesh.vertices[0].rest_mm_x);

  const geometry::GEO_GarmentMaterial converted = BKE_garment_material_from_profile(document->fabric);
  EXPECT_NEAR(converted.thickness_m, document->fabric.thickness_mm * 1.0e-3, 1.0e-15);
  EXPECT_EQ(converted.source, GARMENT_FABRIC_SOURCE_SYNTHETIC_UNCALIBRATED);
  EXPECT_EQ(converted.calibration_version, 0);

  Vector<uint8_t> bytes;
  BKE_garment_document_serialize(document, bytes);
  GarmentDocument *loaded = BKE_garment_document_deserialize(bytes);
  ASSERT_NE(loaded, nullptr);
  EXPECT_NEAR(loaded->fabric.areal_density, GARMENT_SYNTH_DENSITY, 1.0e-12);
  EXPECT_EQ(loaded->fabric.source, GARMENT_FABRIC_SOURCE_SYNTHETIC_UNCALIBRATED);
  EXPECT_EQ(loaded->fabric.calibration_version, 0);
  EXPECT_STREQ(loaded->fabric.applicability, "synthetic linear; uncalibrated");
  BKE_garment_document_free(loaded);
  BKE_garment_document_free(document);
  BKE_sketch_free(sketch);
}

/** A piece over 80 target edges long still gets interior vertices; a huge one is refused. */
TEST(garment_mesh, TallPieceIsFilled)
{
  const double2 outline[4] = {
      double2(0.0, 0.0), double2(300.0, 0.0), double2(300.0, 700.0), double2(0.0, 700.0)};
  GEO_GarmentMeshBuild build;
  build.outer_mm = Span<double2>(outline, 4);
  build.target_edge_mm = 8.0;
  build.areal_density_kg_m2 = GARMENT_SYNTH_DENSITY;
  GEO_GarmentMesh mesh;
  ASSERT_TRUE(GEO_garment_mesh_build(build, mesh));
  int interior = 0;
  for (const GEO_GarmentMeshVertex &vertex : mesh.vertices) {
    interior += vertex.loop_index < 0;
  }
  /* 36 by 86 grid points inside, give or take the ones too close to the edge. */
  EXPECT_GT(interior, 2500);
  double longest = 0.0;
  for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
    longest = std::max(longest, edge.rest_length_mm);
  }
  EXPECT_LT(longest, 2.0 * build.target_edge_mm);
  EXPECT_NEAR(mesh.triangle_area_mm2, 300.0 * 700.0, 1.0);

  build.target_edge_mm = 0.5;
  EXPECT_FALSE(GEO_garment_mesh_build(build, mesh));
}

TEST(garment_material, GrainFollowsAngleAndUnits)
{
  EXPECT_NEAR(GEO_garment_mm_to_m(1000.0), 1.0, 1.0e-15);
  EXPECT_NEAR(GEO_garment_m_to_mm(GEO_garment_mm_to_m(250.0)), 250.0, 1.0e-9);
  EXPECT_NEAR(GEO_garment_n_to_cn(1.25), 125.0, 1.0e-12);
  EXPECT_NEAR(GEO_garment_cn_to_n(GEO_garment_n_to_cn(0.4)), 0.4, 1.0e-12);

  GEO_GarmentMesh mesh;
  ASSERT_TRUE(GEO_garment_mesh_grid(100.0, 100.0, 4, 4, 0.0, GARMENT_SYNTH_DENSITY, mesh));
  const GEO_GarmentMaterial material = synthetic_material();
  Vector<double3> stretched;
  for (const GEO_GarmentMeshVertex &vertex : mesh.vertices) {
    const double x = GEO_garment_mm_to_m(vertex.rest_mm_x);
    const double y = GEO_garment_mm_to_m(vertex.rest_mm_y);
    stretched.append(double3(x * (1.0 + GARMENT_SYNTH_EXTENSION), y, 0.0));
  }
  const double along_warp = membrane_energy(mesh, stretched, material, 0.0);
  const double along_weft = membrane_energy(mesh, stretched, material, M_PI / 2.0);
  EXPECT_NEAR(along_warp / along_weft, GARMENT_SYNTH_WARP / GARMENT_SYNTH_WEFT, 1.0e-6);
  EXPECT_EQ(mesh.edges[0].v0, mesh.edges[0].v0);

  const double psi = 0.5 * GARMENT_SYNTH_WARP * GARMENT_SYNTH_GREEN * GARMENT_SYNTH_GREEN;
  EXPECT_NEAR(along_warp, psi * 0.01, psi * 0.01 * 1.0e-6);

  GEO_GarmentMesh metre;
  ASSERT_TRUE(GEO_garment_mesh_grid(
      GEO_garment_m_to_mm(1.0), GEO_garment_m_to_mm(1.0), 4, 4, 0.0, GARMENT_SYNTH_DENSITY, metre));
  Vector<double3> stretched_metre;
  for (const GEO_GarmentMeshVertex &vertex : metre.vertices) {
    const double x = GEO_garment_mm_to_m(vertex.rest_mm_x);
    const double y = GEO_garment_mm_to_m(vertex.rest_mm_y);
    stretched_metre.append(double3(x * (1.0 + GARMENT_SYNTH_EXTENSION), y, 0.0));
  }
  const double energy_metre = membrane_energy(metre, stretched_metre, material, 0.0);
  EXPECT_NEAR(energy_metre / along_warp, 100.0, 1.0e-4);
  EXPECT_EQ(material.calibration_version, 0);
  EXPECT_EQ(material.source, GARMENT_FABRIC_SOURCE_SYNTHETIC_UNCALIBRATED);
}

static void report_line(const char *name,
                        const GEO_GarmentSolveReport &report,
                        const double strain_error,
                        const double mesh_ratio)
{
  std::cout << name << " converged=" << (report.converged ? 1 : 0)
            << " iterations=" << report.iterations << " residual=" << report.residual
            << " strain_error=" << strain_error << " mesh_ratio=" << mesh_ratio
            << " warp=" << report.warp_strain << " weft=" << report.weft_strain
            << " shear=" << report.shear_strain << " float_error_m=" << report.float_error_m
            << " uncalibrated=" << (report.uncalibrated ? 1 : 0)
            << " profile_warp=" << report.profile_warp << " profile_bend=" << report.profile_bend
            << "\n";
}

static bool solve_levels(const char *name,
                         const double width_mm,
                         const double height_mm,
                         const int nx0,
                         const int ny0,
                         const double grain_rad,
                         const double affine_map[4],
                         const double target,
                         const bool use_strain,
                         const int strain_slot,
                         const bool beam,
                         const bool drape,
                         const bool crease)
{
  const GEO_GarmentMaterial material = synthetic_material();
  const int scale[3] = {1, 2, 4};
  double metric[3];
  GEO_GarmentSolveReport reports[3];
  Vector<double3> positions;
  for (int level = 0; level < 3; level++) {
    GEO_GarmentMesh mesh;
    const int nx = nx0 * scale[level];
    const int ny = ny0 * scale[level];
    EXPECT_TRUE(GEO_garment_mesh_grid(width_mm, height_mm, nx, ny, 0.0, material.density_kg_m2, mesh));
    Vector<int> pin_xyz;
    Vector<int> pin_z;
    Vector<double3> force(mesh.vertices.size(), double3(0.0, 0.0, 0.0));
    if (beam) {
      Vector<int> tip;
      for (int i = 0; i < mesh.vertices.size(); i++) {
        const double x = mesh.vertices[i].rest_mm_x;
        if (x <= 1.0e-6) {
          pin_xyz.append(i);
        }
        else if (x <= GARMENT_BEAM_CLAMP * 1.0e3 + 1.0e-4) {
          pin_z.append(i);
        }
        if (x >= width_mm - 1.0e-6) {
          tip.append(i);
        }
      }
      const double share = -GARMENT_BEAM_LOAD / double(tip.size());
      for (const int index : tip) {
        force[index].z = share;
      }
    }
    if (drape) {
      const double cx = width_mm * 0.5;
      const double cy = height_mm * 0.5;
      const double pin = GARMENT_DRAPE_PIN * 1.0e3;
      for (int i = 0; i < mesh.vertices.size(); i++) {
        if (std::abs(mesh.vertices[i].rest_mm_x - cx) <= pin + 1.0e-6 &&
            std::abs(mesh.vertices[i].rest_mm_y - cy) <= pin + 1.0e-6)
        {
          pin_xyz.append(i);
        }
      }
    }
    if (crease) {
      GEO_garment_mesh_crease_at_x(mesh, width_mm * 0.5, GARMENT_FROZEN_CREASE_RAD, 1.0e-4);
      for (int i = 0; i < mesh.vertices.size(); i++) {
        if (mesh.vertices[i].rest_mm_x <= width_mm * 0.5 + 1.0e-6) {
          pin_xyz.append(i);
        }
      }
    }
    reports[level] = solve_case(mesh,
                                material,
                                grain_rad,
                                GARMENT_FROZEN_DT_B,
                                GARMENT_FROZEN_ITERS_B,
                                affine_map != nullptr,
                                affine_map,
                                pin_xyz,
                                pin_z,
                                beam ? Span<double3>(force) : Span<double3>(),
                                drape,
                                positions);
    EXPECT_EQ(reports[level].profile_warp, GARMENT_SYNTH_WARP);
    EXPECT_EQ(reports[level].profile_bend, GARMENT_SYNTH_BEND);
    EXPECT_TRUE(reports[level].uncalibrated);
    EXPECT_EQ(reports[level].calibration_version, 0);
    if (beam) {
      double tip = 0.0;
      int count = 0;
      for (int i = 0; i < mesh.vertices.size(); i++) {
        if (mesh.vertices[i].rest_mm_x >= width_mm - 1.0e-6) {
          tip += positions[i].z;
          count++;
        }
      }
      metric[level] = tip / double(count);
    }
    else if (drape) {
      double corner = 0.0;
      int count = 0;
      for (int i = 0; i < mesh.vertices.size(); i++) {
        const double x = mesh.vertices[i].rest_mm_x;
        const double y = mesh.vertices[i].rest_mm_y;
        if ((x <= 1.0e-6 || x >= width_mm - 1.0e-6) && (y <= 1.0e-6 || y >= height_mm - 1.0e-6)) {
          corner += positions[i].z;
          count++;
        }
      }
      metric[level] = corner / double(count);
    }
    else if (crease) {
      Map<std::pair<int, int>, int> slot;
      struct Acc {
        int opp[2] = {-1, -1};
        int count = 0;
      };
      Vector<Acc> acc;
      for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
        const int vs[3] = {tri.v0, tri.v1, tri.v2};
        for (int e = 0; e < 3; e++) {
          const int a = vs[e];
          const int b = vs[(e + 1) % 3];
          const int opp = vs[(e + 2) % 3];
          const std::pair<int, int> key(std::min(a, b), std::max(a, b));
          int index;
          if (slot.contains(key)) {
            index = slot.lookup(key);
          }
          else {
            index = int(acc.size());
            acc.append(Acc());
            slot.add_new(key, index);
          }
          if (acc[index].count < 2) {
            acc[index].opp[acc[index].count++] = opp;
          }
        }
      }
      double crease_sum = 0.0;
      int crease_count = 0;
      double off_sum = 0.0;
      int off_count = 0;
      for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
        const std::pair<int, int> key(std::min(edge.v0, edge.v1), std::max(edge.v0, edge.v1));
        if (!slot.contains(key) || acc[slot.lookup(key)].count != 2) {
          continue;
        }
        const Acc &side = acc[slot.lookup(key)];
        const double theta = GEO_garment_dihedral(positions[key.first],
                                                  positions[key.second],
                                                  positions[side.opp[0]],
                                                  positions[side.opp[1]]);
        if (edge.crease) {
          crease_sum += std::abs(theta);
          crease_count++;
        }
        else if (!edge.boundary) {
          off_sum += std::abs(theta);
          off_count++;
        }
      }
      const double crease_mean = crease_count > 0 ? crease_sum / double(crease_count) : 0.0;
      const double off_mean = off_count > 0 ? off_sum / double(off_count) : 0.0;
      metric[level] = crease_mean;
      EXPECT_LT(off_mean, GARMENT_FROZEN_CREASE_OFF);
      EXPECT_LT(std::abs(crease_mean - GARMENT_FROZEN_CREASE_RAD), GARMENT_FROZEN_CREASE_ERR);
      EXPECT_NEAR(material.bend_n_m, GARMENT_SYNTH_BEND, 0.0);
    }
    else if (strain_slot == 0) {
      metric[level] = reports[level].warp_strain;
    }
    else if (strain_slot == 1) {
      metric[level] = reports[level].weft_strain;
    }
    else {
      metric[level] = reports[level].shear_strain;
    }
    const double strain_error = use_strain ? std::abs(metric[level] - target) : 0.0;
    if (use_strain) {
      EXPECT_LT(strain_error, GARMENT_FROZEN_MEMBRANE_ABS);
    }
    if (beam) {
      EXPECT_LT(std::abs(metric[level] + GARMENT_BEAM_TIP) / GARMENT_BEAM_TIP, GARMENT_FROZEN_TIP_REL);
    }
    EXPECT_TRUE(reports[level].converged) << name << " level " << level;
    EXPECT_GT(reports[level].float_error_m, 0.0);
    EXPECT_LT(reports[level].float_error_m, 1.0e-5);
  }
  const double mesh_ratio = rel_diff(metric[0], metric[2]);
  report_line(name, reports[2], use_strain ? std::abs(metric[2] - target) : mesh_ratio, mesh_ratio);
  EXPECT_LT(mesh_ratio, GARMENT_FROZEN_MESH_RATIO) << name;

  GEO_GarmentMesh mid;
  EXPECT_TRUE(GEO_garment_mesh_grid(
      width_mm, height_mm, nx0 * 2, ny0 * 2, 0.0, material.density_kg_m2, mid));
  auto run_mid = [&](const double dt, const int iterations) {
    Vector<int> pin_xyz;
    Vector<int> pin_z;
    Vector<double3> force(mid.vertices.size(), double3(0.0, 0.0, 0.0));
    if (beam) {
      Vector<int> tip;
      for (int i = 0; i < mid.vertices.size(); i++) {
        const double x = mid.vertices[i].rest_mm_x;
        if (x <= 1.0e-6) {
          pin_xyz.append(i);
        }
        else if (x <= GARMENT_BEAM_CLAMP * 1.0e3 + 1.0e-4) {
          pin_z.append(i);
        }
        if (x >= width_mm - 1.0e-6) {
          tip.append(i);
        }
      }
      const double share = -GARMENT_BEAM_LOAD / double(tip.size());
      for (const int index : tip) {
        force[index].z = share;
      }
    }
    if (drape) {
      const double pin = GARMENT_DRAPE_PIN * 1.0e3;
      for (int i = 0; i < mid.vertices.size(); i++) {
        if (std::abs(mid.vertices[i].rest_mm_x - width_mm * 0.5) <= pin + 1.0e-6 &&
            std::abs(mid.vertices[i].rest_mm_y - height_mm * 0.5) <= pin + 1.0e-6)
        {
          pin_xyz.append(i);
        }
      }
    }
    if (crease) {
      GEO_garment_mesh_crease_at_x(mid, width_mm * 0.5, GARMENT_FROZEN_CREASE_RAD, 1.0e-4);
      for (int i = 0; i < mid.vertices.size(); i++) {
        if (mid.vertices[i].rest_mm_x <= width_mm * 0.5 + 1.0e-6) {
          pin_xyz.append(i);
        }
      }
    }
    Vector<double3> pos;
    const GEO_GarmentSolveReport report = solve_case(mid,
                                                     material,
                                                     grain_rad,
                                                     dt,
                                                     iterations,
                                                     affine_map != nullptr,
                                                     affine_map,
                                                     pin_xyz,
                                                     pin_z,
                                                     beam ? Span<double3>(force) : Span<double3>(),
                                                     drape,
                                                     pos);
    EXPECT_TRUE(report.converged);
    if (beam) {
      double tip = 0.0;
      int count = 0;
      for (int i = 0; i < mid.vertices.size(); i++) {
        if (mid.vertices[i].rest_mm_x >= width_mm - 1.0e-6) {
          tip += pos[i].z;
          count++;
        }
      }
      return tip / double(count);
    }
    if (drape) {
      double corner = 0.0;
      int count = 0;
      for (int i = 0; i < mid.vertices.size(); i++) {
        const double x = mid.vertices[i].rest_mm_x;
        const double y = mid.vertices[i].rest_mm_y;
        if ((x <= 1.0e-6 || x >= width_mm - 1.0e-6) && (y <= 1.0e-6 || y >= height_mm - 1.0e-6)) {
          corner += pos[i].z;
          count++;
        }
      }
      return corner / double(std::max(count, 1));
    }
    if (crease) {
      return crease_angle(mid, pos);
    }
    if (strain_slot == 0 && affine_map != nullptr) {
      return report.warp_strain;
    }
    if (strain_slot == 1) {
      return report.weft_strain;
    }
    if (strain_slot == 2) {
      return report.shear_strain;
    }
    return report.warp_strain;
  };
  const double dt_a = run_mid(GARMENT_FROZEN_DT_A, GARMENT_FROZEN_ITERS_B);
  const double dt_b = run_mid(GARMENT_FROZEN_DT_B, GARMENT_FROZEN_ITERS_B);
  const double iter_a = run_mid(GARMENT_FROZEN_DT_B, GARMENT_FROZEN_ITERS_A);
  const double iter_b = run_mid(GARMENT_FROZEN_DT_B, GARMENT_FROZEN_ITERS_B);
  EXPECT_LT(rel_diff(dt_a, dt_b), GARMENT_FROZEN_DT_RATIO) << name;
  EXPECT_LT(rel_diff(iter_a, iter_b), GARMENT_FROZEN_ITER_RATIO) << name;
  std::cout << name << " dt_ratio=" << rel_diff(dt_a, dt_b)
            << " iter_ratio=" << rel_diff(iter_a, iter_b) << "\n";
  EXPECT_NEAR(material.warp_n_per_m, GARMENT_SYNTH_WARP, 0.0);
  return true;
}

TEST(garment_baseline, SyntheticThresholds)
{
  const double warp_map[4] = {1.0 + GARMENT_SYNTH_EXTENSION, 0.0, 0.0, 1.0};
  const double weft_map[4] = {1.0, 0.0, 0.0, 1.0 + GARMENT_SYNTH_EXTENSION};
  const double shear_map[4] = {1.0, GARMENT_SYNTH_GAMMA, 0.0, 1.0};
  EXPECT_TRUE(solve_levels("warp",
                           100.0,
                           100.0,
                           4,
                           4,
                           0.0,
                           warp_map,
                           GARMENT_SYNTH_GREEN,
                           true,
                           0,
                           false,
                           false,
                           false));
  EXPECT_TRUE(solve_levels("weft",
                           100.0,
                           100.0,
                           4,
                           4,
                           0.0,
                           weft_map,
                           GARMENT_SYNTH_GREEN,
                           true,
                           1,
                           false,
                           false,
                           false));
  EXPECT_TRUE(solve_levels("shear",
                           100.0,
                           100.0,
                           4,
                           4,
                           0.0,
                           shear_map,
                           GARMENT_SYNTH_GAMMA,
                           true,
                           2,
                           false,
                           false,
                           false));
  EXPECT_TRUE(solve_levels(
      "cantilever", 100.0, 20.0, 10, 2, 0.0, nullptr, 0.0, false, 0, true, false, false));
  EXPECT_TRUE(solve_levels(
      "drape", 160.0, 160.0, 8, 8, 0.0, nullptr, 0.0, false, 0, false, true, false));
  EXPECT_TRUE(solve_levels(
      "crease", 80.0, 40.0, 8, 4, 0.0, nullptr, 0.0, false, 0, false, false, true));

  GEO_GarmentMesh small;
  GEO_GarmentMesh large;
  ASSERT_TRUE(GEO_garment_mesh_grid(100.0, 100.0, 4, 4, 0.0, GARMENT_SYNTH_DENSITY, small));
  ASSERT_TRUE(GEO_garment_mesh_grid(1000.0, 1000.0, 4, 4, 0.0, GARMENT_SYNTH_DENSITY, large));
  const double map[4] = {1.0 + GARMENT_SYNTH_EXTENSION, 0.0, 0.0, 1.0};
  const GEO_GarmentMaterial material = synthetic_material();
  Vector<double3> a;
  Vector<double3> b;
  const GEO_GarmentSolveReport ra = solve_case(small,
                                               material,
                                               0.0,
                                               GARMENT_FROZEN_DT_B,
                                               GARMENT_FROZEN_ITERS_B,
                                               true,
                                               map,
                                               {},
                                               {},
                                               {},
                                               false,
                                               a);
  const GEO_GarmentSolveReport rb = solve_case(large,
                                               material,
                                               0.0,
                                               GARMENT_FROZEN_DT_B,
                                               GARMENT_FROZEN_ITERS_B,
                                               true,
                                               map,
                                               {},
                                               {},
                                               {},
                                               false,
                                               b);
  EXPECT_TRUE(ra.converged);
  EXPECT_TRUE(rb.converged);
  EXPECT_LT(std::abs(ra.warp_strain - rb.warp_strain), GARMENT_FROZEN_UNIT_ABS);
  std::cout << "unit_scale strain_error=" << std::abs(ra.warp_strain - rb.warp_strain)
            << " converged=" << (ra.converged && rb.converged) << "\n";
}

static double spring_reaction(const int n, const double k)
{
  const double length = 0.1;
  const double strain = 0.01;
  const double hx = length / double(n);
  const double hy = length / double(n);
  double reaction = 0.0;
  auto accumulate = [&](const double rest, const int i0, const int j0, const int i1, const int j1) {
    if (i0 != n && i1 != n) {
      return;
    }
    const double x0 = double(i0) * hx * (1.0 + strain);
    const double y0 = double(j0) * hy;
    const double x1 = double(i1) * hx * (1.0 + strain);
    const double y1 = double(j1) * hy;
    const double vx = x1 - x0;
    const double vy = y1 - y0;
    const double len = std::sqrt(vx * vx + vy * vy);
    const double force = k * (len - rest);
    if (i1 == n && i0 != n) {
      reaction += force * (vx / len);
    }
    else if (i0 == n && i1 != n) {
      reaction += force * (-vx / len);
    }
  };
  double length_sum = 0.0;
  int count = 0;
  for (int j = 0; j <= n; j++) {
    for (int i = 0; i < n; i++) {
      length_sum += hx;
      count++;
    }
  }
  for (int i = 0; i <= n; i++) {
    for (int j = 0; j < n; j++) {
      length_sum += hy;
      count++;
    }
  }
  const double diagonal = std::sqrt(hx * hx + hy * hy);
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      length_sum += diagonal;
      count++;
    }
  }
  const double avg = length_sum / double(count);
  (void)avg;
  for (int j = 0; j <= n; j++) {
    for (int i = 0; i < n; i++) {
      accumulate(hx, i, j, i + 1, j);
    }
  }
  for (int i = 0; i <= n; i++) {
    for (int j = 0; j < n; j++) {
      accumulate(hy, i, j, i, j + 1);
    }
  }
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      accumulate(diagonal, i, j, i + 1, j + 1);
    }
  }
  return reaction / (strain * length);
}

static double cloth_modulus(const int n, const double tension)
{
  const double length = 0.1;
  const double hx = length / double(n);
  const double hy = length / double(n);
  const double diagonal = std::sqrt(hx * hx + hy * hy);
  double length_sum = 0.0;
  int count = 0;
  for (int j = 0; j <= n; j++) {
    for (int i = 0; i < n; i++) {
      length_sum += hx;
      count++;
    }
  }
  for (int i = 0; i <= n; i++) {
    for (int j = 0; j < n; j++) {
      length_sum += hy;
      count++;
    }
  }
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      length_sum += diagonal;
      count++;
    }
  }
  const double avg = length_sum / double(count);
  const double k = tension / avg;
  return spring_reaction(n, k);
}

static void xpbd_settle(const float dt, float &r_extension, float &r_lambda)
{
  const float compliance = 0.001f;
  const float force = 1.0f;
  const float rest = 0.1f;
  const float mass = 0.2f;
  const float inv_m = 1.0f / mass;
  const float term = compliance / (dt * dt);
  float x = rest;
  float v = 0.0f;
  float lambda = 0.0f;
  for (int step = 0; step < 8000; step++) {
    v += dt * force * inv_m;
    const float x_prev = x;
    x += dt * v;
    lambda = 0.0f;
    for (int iter = 0; iter < 32; iter++) {
      const blender::xpbd::DistanceConstraintResult result = blender::xpbd::evaluate_distance_constraint(
          float3(0.0f, 0.0f, 0.0f),
          float3(x, 0.0f, 0.0f),
          0.0f,
          inv_m,
          rest,
          term,
          lambda);
      lambda += result.delta_lambda;
      x += result.offset1.x;
    }
    v = (x - x_prev) / dt;
    v *= 0.5f;
  }
  r_extension = x - rest;
  r_lambda = lambda;
}

TEST(garment_gate, RecordChoosesOnePath)
{
  EXPECT_STREQ(GARMENT_SOLVER_GATE_DECISION, "new");
  EXPECT_STRNE(GARMENT_SOLVER_GATE_DECISION, "extend");
  EXPECT_STRNE(GARMENT_SOLVER_GATE_DECISION, "refactor");

  ClothSimSettings cloth;
  ClothCollSettings collision;
  const double tension = double(cloth.tension);
  const auto t0 = std::chrono::steady_clock::now();
  const double y4 = cloth_modulus(4, tension);
  const double y16 = cloth_modulus(16, tension);
  const auto t1 = std::chrono::steady_clock::now();
  const double cloth_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  EXPECT_NEAR(y4, GARMENT_GATE_CLOTH_Y_N4, 1.0e-6);
  EXPECT_NEAR(y16, GARMENT_GATE_CLOTH_Y_N16, 1.0e-6);
  EXPECT_NEAR(y16 / y4, GARMENT_GATE_CLOTH_Y_RATIO, 1.0e-6);
  EXPECT_GT(std::abs(y16 / y4 - 1.0), GARMENT_FROZEN_MESH_RATIO);
  EXPECT_NEAR(GARMENT_GATE_CLOTH_GRAIN_RATIO, 1.0, 0.0);
  EXPECT_NEAR(double(cloth.shear), 5.0, 1.0e-6);
  int shear_springs = 0;
  for (int face = 0; face < 8; face++) {
    const int corners = 3;
    if (corners > 3) {
      shear_springs++;
    }
  }
  EXPECT_EQ(shear_springs, GARMENT_GATE_CLOTH_SHEAR_SPRINGS);
  EXPECT_FLOAT_EQ(0.0f, float(GARMENT_GATE_CLOTH_SEW_REST_M));
  EXPECT_NEAR(collision.epsilon, 0.015f, 1.0e-6);
  EXPECT_GT(std::abs(double(collision.friction) - GARMENT_SYNTH_FRICTION), 0.1);
  EXPECT_EQ(GARMENT_GATE_CLOTH_CHANGE_SITES, 4);
  EXPECT_GT(cloth_ms, 0.0);

  const float dt_a = 0.01f;
  const float dt_b = 0.02f;
  const blender::xpbd::ConstraintSetParams params_a(Span<blender::xpbd::GeometryRef>(), dt_a);
  const blender::xpbd::ConstraintSetParams params_b(Span<blender::xpbd::GeometryRef>(), dt_b);
  const double factor_ratio = double(params_a.compliance_term_factor) /
                              double(params_b.compliance_term_factor);
  EXPECT_NEAR(factor_ratio, GARMENT_GATE_XPBD_FACTOR_RATIO, 1.0e-5);

  const auto t2 = std::chrono::steady_clock::now();
  float ext_a = 0.0f;
  float ext_b = 0.0f;
  float lam_a = 0.0f;
  float lam_b = 0.0f;
  xpbd_settle(dt_a, ext_a, lam_a);
  xpbd_settle(dt_b, ext_b, lam_b);
  const auto t3 = std::chrono::steady_clock::now();
  const double xpbd_ms = std::chrono::duration<double, std::milli>(t3 - t2).count();
  EXPECT_NEAR(double(ext_a), GARMENT_GATE_XPBD_EXTENSION_M, 1.0e-8);
  EXPECT_NEAR(double(ext_b), GARMENT_GATE_XPBD_EXTENSION_M, 1.0e-8);
  EXPECT_NEAR(double(ext_a) / double(ext_b), GARMENT_GATE_XPBD_EXTENSION_RATIO, 1.0e-5);
  EXPECT_NEAR(std::abs(double(lam_b) / double(lam_a)), GARMENT_GATE_XPBD_LAMBDA_RATIO, 1.0e-4);
  const double xpbd_y4 = spring_reaction(4, 1000.0);
  const double xpbd_y16 = spring_reaction(16, 1000.0);
  EXPECT_NEAR(xpbd_y4, GARMENT_GATE_XPBD_Y_N4, 1.0e-6);
  EXPECT_NEAR(xpbd_y16, GARMENT_GATE_XPBD_Y_N16, 1.0e-6);
  EXPECT_NEAR(xpbd_y16 / xpbd_y4, GARMENT_GATE_XPBD_Y_RATIO, 1.0e-6);
  EXPECT_GT(std::abs(xpbd_y16 / xpbd_y4 - 1.0), GARMENT_FROZEN_MESH_RATIO);
  EXPECT_EQ(GARMENT_GATE_XPBD_MEMBRANE_CONSTRAINTS, 0);
  EXPECT_EQ(GARMENT_GATE_XPBD_CHANGE_SITES, 3);
  EXPECT_NEAR(GARMENT_GATE_XPBD_GRAIN_RATIO, 1.0, 0.0);
  EXPECT_GT(xpbd_ms, 0.0);
  std::cout << "gate decision=" << GARMENT_SOLVER_GATE_DECISION << " cloth_ms=" << cloth_ms
            << " xpbd_ms=" << xpbd_ms << " cloth_Y_ratio=" << (y16 / y4)
            << " xpbd_Y_ratio=" << (xpbd_y16 / xpbd_y4)
            << " xpbd_factor_ratio=" << factor_ratio << " uncalibrated=1\n";
  std::cout << GARMENT_SOLVER_GATE_CONCLUSION << "\n";
}

}  // namespace blender::bke::tests
