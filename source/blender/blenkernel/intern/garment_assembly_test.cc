/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * G3.1 through G3.4. The profile is synthetic, so the sample stays uncalibrated.
 * G3.5 needs a sewn garment and is not claimed here.
 */

#include <cmath>
#include <iostream>

#include "BLI_math_vector_types.hh"

#include "GEO_garment_assembly.hh"
#include "GEO_garment_mesh.hh"

#include "testing/testing.h"

namespace blender::bke::tests {

using namespace blender::geometry;

static GEO_GarmentMaterial synthetic_cloth()
{
  GEO_GarmentMaterial material;
  material.density_kg_m2 = 0.20;
  material.thickness_m = 0.0004;
  material.warp_n_per_m = 4000.0;
  material.weft_n_per_m = 1000.0;
  material.shear_n_per_m = 400.0;
  material.bend_n_m = 1.0e-3;
  material.friction = 0.30;
  material.source = 1;
  material.calibration_version = 0;
  return material;
}

static void mark_notch(GEO_GarmentMesh &mesh, const int notch_id)
{
  int best = -1;
  double best_dist = 1.0e9;
  for (int i = 0; i < mesh.vertices.size(); i++) {
    if (mesh.vertices[i].seam_id != 1) {
      continue;
    }
    const double dist = std::abs(mesh.vertices[i].seam_param - 0.5);
    if (dist < best_dist) {
      best_dist = dist;
      best = i;
    }
  }
  if (best >= 0) {
    mesh.vertices[best].notch_id = notch_id;
  }
}

static double solve_gap(const GEO_GarmentMesh &side_a,
                        const GEO_GarmentMesh &side_b,
                        const double stiffness,
                        const int iterations,
                        const GEO_GarmentNewtonStrategy strategy = GEO_GarmentNewtonStrategy::Legacy)
{
  GEO_GarmentSeamChain chain_a;
  GEO_GarmentSeamChain chain_b;
  chain_a.mesh = &side_a;
  chain_b.mesh = &side_b;
  GEO_GarmentSeamCouple couple;
  couple.stiffness_n_per_m = stiffness;
  couple.designed_ease_mm = 10.0;
  EXPECT_TRUE(GEO_garment_seam_couple(chain_a, chain_b, side_a.vertices.size(), couple));
  GEO_GarmentMesh joined;
  Vector<double3> positions;
  EXPECT_TRUE(GEO_garment_mesh_join(side_a, side_b, double3(0.0, 0.0, 0.004), joined, positions));
  GEO_GarmentSolveInput input;
  input.mesh = &joined;
  input.material = synthetic_cloth();
  input.settings.max_iterations = iterations;
  input.settings.dt_s = 0.01;
  input.settings.strategy = strategy;
  input.seam_links = couple.links;
  Vector<double3> solved;
  const GEO_GarmentSolveReport report = GEO_garment_solve(input, solved);
  EXPECT_EQ(solved.size(), joined.vertices.size());
  (void)report;
  return GEO_garment_seam_gap(solved, couple.links);
}

static void seam_ease_survives(const GEO_GarmentNewtonStrategy strategy)
{
  GEO_GarmentMesh coarse_a;
  GEO_GarmentMesh coarse_b;
  ASSERT_TRUE(GEO_garment_mesh_grid(100.0, 30.0, 4, 2, 0.0, 0.20, coarse_a));
  ASSERT_TRUE(GEO_garment_mesh_grid(110.0, 30.0, 8, 2, 0.0, 0.20, coarse_b));
  mark_notch(coarse_a, 7);
  mark_notch(coarse_b, 7);
  GEO_GarmentSeamChain chain_a;
  GEO_GarmentSeamChain chain_b;
  chain_a.mesh = &coarse_a;
  chain_b.mesh = &coarse_b;
  GEO_GarmentSeamCouple couple;
  couple.designed_ease_mm = 10.0;
  ASSERT_TRUE(GEO_garment_seam_couple(chain_a, chain_b, coarse_a.vertices.size(), couple));
  EXPECT_NEAR(couple.pattern_ease_mm, 10.0, 1.0e-6);
  bool notch_linked = false;
  for (const GEO_GarmentSeamLink &link : couple.links) {
    if (coarse_a.vertices[link.vertex].notch_id != 7) {
      continue;
    }
    const int local0 = link.target0 - coarse_a.vertices.size();
    const int local1 = link.target1 - coarse_a.vertices.size();
    notch_linked = coarse_b.vertices[local0].notch_id == 7 || coarse_b.vertices[local1].notch_id == 7;
  }
  EXPECT_TRUE(notch_linked);

  const double rest_b = coarse_b.vertices.last().rest_mm_x;
  const double gap_soft = solve_gap(coarse_a, coarse_b, 1.0, 1, strategy);
  const double gap_stiff = solve_gap(coarse_a, coarse_b, 1.0e5, 40, strategy);
  EXPECT_LT(gap_stiff, gap_soft);
  EXPECT_LT(gap_stiff, 0.001);
  EXPECT_NEAR(coarse_b.vertices.last().rest_mm_x, rest_b, 1.0e-12);

  GEO_GarmentMesh fine_a;
  GEO_GarmentMesh fine_b;
  ASSERT_TRUE(GEO_garment_mesh_grid(100.0, 30.0, 8, 2, 0.0, 0.20, fine_a));
  ASSERT_TRUE(GEO_garment_mesh_grid(110.0, 30.0, 16, 2, 0.0, 0.20, fine_b));
  GEO_GarmentSeamCouple fine;
  fine.designed_ease_mm = 10.0;
  chain_a.mesh = &fine_a;
  chain_b.mesh = &fine_b;
  ASSERT_TRUE(GEO_garment_seam_couple(chain_a, chain_b, fine_a.vertices.size(), fine));
  EXPECT_NEAR(fine.pattern_ease_mm, couple.pattern_ease_mm, 1.0e-6);
  EXPECT_NEAR(fine.designed_ease_mm, 10.0, 1.0e-12);
}

TEST(garment_assembly, SeamEaseSurvivesSamplingAndStiffness)
{
  seam_ease_survives(GEO_GarmentNewtonStrategy::Legacy);
}

TEST(garment_assembly, SeamEaseSurvivesDirectStrategy)
{
  seam_ease_survives(GEO_GarmentNewtonStrategy::Direct);
}

TEST(garment_assembly, ContactReportsFacesNotVertexGaps)
{
  const double3 cloth[3] = {double3(0.0, 0.0, 0.0), double3(1.0, 0.0, 0.0), double3(0.0, 1.0, 0.0)};
  const double3 stab[3] = {double3(0.2, 0.2, 0.2), double3(0.2, 0.2, -0.2), double3(0.8, 0.2, 0.0)};
  const int3 cloth_tri(0, 1, 2);
  const int3 body_tri(0, 1, 2);
  GEO_GarmentContactReport fold;
  GEO_garment_contact_query(Span<double3>(cloth, 3),
                            Span<int3>(&cloth_tri, 1),
                            Span<double3>(stab, 3),
                            Span<int3>(&body_tri, 1),
                            0.0004,
                            0.3,
                            true,
                            fold);
  EXPECT_GT(fold.edge_hits + fold.face_hits, 0);
  EXPECT_GT(fold.initial_hits, 0);
  EXPECT_FALSE(fold.used_vertex_distance);
  EXPECT_TRUE(GEO_garment_friction_sticks(10.0, 2.0, 0.3));
  EXPECT_FALSE(GEO_garment_friction_sticks(10.0, 4.0, 0.3));

  const double3 apart[3] = {double3(0.2, 0.2, 0.05), double3(0.8, 0.2, 0.05), double3(0.5, 0.8, 0.05)};
  GEO_GarmentContactReport clear;
  GEO_garment_contact_query(Span<double3>(cloth, 3),
                            Span<int3>(&cloth_tri, 1),
                            Span<double3>(apart, 3),
                            Span<int3>(&body_tri, 1),
                            0.0004,
                            0.3,
                            false,
                            clear);
  EXPECT_EQ(clear.face_hits + clear.edge_hits, 0);

  const double3 above_a(0.3, 0.3, 0.03);
  const double3 above_b(0.3, 0.3, 0.02);
  const double3 below_a(0.3, 0.3, -0.02);
  const double3 below_b(0.3, 0.3, -0.03);
  GEO_GarmentContactReport swept;
  GEO_garment_contact_swept(above_a, above_b, below_a, below_b, cloth[0], cloth[1], cloth[2], swept);
  EXPECT_EQ(swept.edge_hits, 1);
  EXPECT_EQ(swept.swept_hits, 1);

  GEO_GarmentMesh front;
  GEO_GarmentMesh back;
  GEO_GarmentMesh sleeve;
  ASSERT_TRUE(GEO_garment_mesh_grid(80.0, 100.0, 2, 2, 90.0, 0.20, front));
  ASSERT_TRUE(GEO_garment_mesh_grid(80.0, 100.0, 2, 2, 90.0, 0.20, back));
  ASSERT_TRUE(GEO_garment_mesh_grid(40.0, 60.0, 2, 2, 0.0, 0.20, sleeve));
  Vector<double3> placed;
  Vector<int3> tris;
  auto place = [&](const GEO_GarmentMesh &mesh, const double z) {
    const int base = int(placed.size());
    for (const GEO_GarmentMeshVertex &vertex : mesh.vertices) {
      placed.append(double3(GEO_garment_mm_to_m(vertex.rest_mm_x), GEO_garment_mm_to_m(vertex.rest_mm_y), z));
    }
    for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
      tris.append(int3(tri.v0 + base, tri.v1 + base, tri.v2 + base));
    }
  };
  place(front, 0.05);
  place(back, 0.10);
  place(sleeve, 0.15);
  const double3 body[3] = {double3(0.0, 0.0, 0.0), double3(0.2, 0.0, 0.0), double3(0.0, 0.3, 0.0)};
  const int3 body_one(0, 1, 2);
  GEO_GarmentContactReport tee;
  GEO_garment_contact_query(placed, tris, Span<double3>(body, 3), Span<int3>(&body_one, 1), 0.0004, 0.3, false, tee);
  EXPECT_EQ(tee.face_hits + tee.edge_hits, 0);
  EXPECT_FALSE(tee.used_vertex_distance);
}

TEST(garment_assembly, SessionDragPoseAndUncalibratedReport)
{
  GEO_GarmentSession session;
  session.document_hash = GEO_garment_document_hash(3, 9, 3, 10.0, 0);
  session.positions_m.append(double3(0.0, 0.0, 0.0));
  session.positions_m.append(double3(0.1, 0.0, 0.0));
  GEO_garment_session_pause(session);
  session.document_hash = GEO_garment_document_hash(4, 9, 3, 0.0, 0);
  session.positions_m[0] = double3(1.0, 1.0, 1.0);
  GEO_garment_session_cancel(session);
  EXPECT_EQ(session.document_hash, session.paused_hash);
  EXPECT_NEAR(session.positions_m[0].x, 0.0, 1.0e-15);

  GEO_GarmentMesh grid;
  ASSERT_TRUE(GEO_garment_mesh_grid(40.0, 20.0, 2, 1, 0.0, 0.20, grid));
  Vector<double3> positions;
  for (const GEO_GarmentMeshVertex &vertex : grid.vertices) {
    positions.append(double3(GEO_garment_mm_to_m(vertex.rest_mm_x), GEO_garment_mm_to_m(vertex.rest_mm_y), 0.0));
  }
  GEO_GarmentSolveReport drag_report;
  GEO_GarmentSolveSettings settings;
  settings.max_iterations = 8;
  ASSERT_TRUE(GEO_garment_drag(grid, synthetic_cloth(), settings, 0, double3(0.002, 0.0, 0.0), positions, drag_report));
  EXPECT_NEAR(positions[0].x, 0.002, 1.0e-12);
  EXPECT_EQ(positions.size(), grid.vertices.size());

  const double3 neck_a(0.0, 0.55, 0.0);
  const double3 neck_b(0.12, 0.55, 0.0);
  const double3 bust_a(0.0, 0.35, 0.0);
  const double3 bust_b(0.22, 0.35, 0.0);
  const double3 hem(0.11, 0.0, 0.0);
  const double3 shoulder(0.12, 0.55, 0.0);
  const double3 cuff(0.42, 0.55, 0.0);
  const double3 cuff_raised(0.12 + 0.30 * std::cos(1.0), 0.55, 0.30 * std::sin(1.0));
  const GEO_GarmentWornMeasure pose0 = GEO_garment_worn_measure(neck_a, neck_b, bust_a, bust_b, hem, shoulder, cuff, 0.010);
  const GEO_GarmentWornMeasure pose1 = GEO_garment_worn_measure(
      neck_a, neck_b, bust_a, bust_b, hem, shoulder, cuff_raised, 0.010);
  EXPECT_NEAR(pose0.neck_m, pose1.neck_m, 1.0e-12);
  EXPECT_NEAR(pose0.bust_m, pose1.bust_m, 1.0e-12);
  EXPECT_NEAR(pose0.length_m, pose1.length_m, 1.0e-12);
  EXPECT_NEAR(pose0.sleeve_m, pose1.sleeve_m, 1.0e-9);
  EXPECT_NEAR(pose1.pattern_ease_m, 0.010, 1.0e-15);

  GEO_GarmentMesh side_a;
  GEO_GarmentMesh side_b;
  ASSERT_TRUE(GEO_garment_mesh_grid(100.0, 30.0, 4, 2, 0.0, 0.20, side_a));
  ASSERT_TRUE(GEO_garment_mesh_grid(110.0, 30.0, 8, 2, 0.0, 0.20, side_b));
  const double gap_a = solve_gap(side_a, side_b, 1.0e5, 40);
  const double gap_b = solve_gap(side_a, side_b, 1.0e5, 40);
  EXPECT_NEAR(gap_a, gap_b, 1.0e-5);

  GEO_GarmentSolveReport solve;
  solve.converged = true;
  solve.uncalibrated = true;
  solve.calibration_version = 0;
  solve.warp_strain = 0.01;
  solve.iterations = 6;
  GEO_GarmentContactReport contact;
  GEO_GarmentFingerprint fingerprint;
  fingerprint.pattern_revision = 3;
  fingerprint.mesh_vertex_count = side_a.vertices.size() + side_b.vertices.size();
  fingerprint.material_version = 0;
  fingerprint.seam_id = 1;
  fingerprint.designed_ease_mm = 10.0;
  fingerprint.body_id = 1;
  fingerprint.dt_s = 0.01;
  fingerprint.iterations = solve.iterations;
  GEO_GarmentSampleReport report;
  GEO_garment_sample_report(solve, contact, gap_a, fingerprint, 3, report);
  EXPECT_TRUE(report.uncalibrated);
  EXPECT_EQ(report.result_class, GEO_GARMENT_RESULT_PREVIEW);
  EXPECT_FALSE(report.strain_is_pressure);
  EXPECT_FALSE(report.expired);
  EXPECT_EQ(report.fingerprint.hash, GEO_garment_document_hash(3, 1, fingerprint.mesh_vertex_count, 10.0, 0));
  GEO_GarmentSampleReport stale;
  GEO_garment_sample_report(solve, contact, gap_a, fingerprint, 4, stale);
  EXPECT_TRUE(stale.expired);
  EXPECT_NE(stale.result_class, GEO_GARMENT_RESULT_CALIBRATED);
}

TEST(garment_assembly, SleeveCapEaseWrinklesAlongSeam)
{
  /* 6 mm edges. Cap rest length stays longer than the armhole; the seam pulls
   * those boundaries together and the extra length bends out of plane.
   * A few folds at this edge length, not micro-wrinkles. */
  GEO_GarmentMesh armhole;
  GEO_GarmentMesh cap;
  ASSERT_TRUE(GEO_garment_mesh_grid(72.0, 30.0, 12, 5, 0.0, 0.20, armhole));
  ASSERT_TRUE(GEO_garment_mesh_grid(84.0, 30.0, 14, 5, 0.0, 0.20, cap));
  const double edge_mm = 72.0 / 12.0;
  EXPECT_NEAR(edge_mm, 6.0, 1.0e-9);
  EXPECT_NEAR(84.0 / 14.0, 6.0, 1.0e-9);
  EXPECT_GE(edge_mm, 4.0);
  EXPECT_LE(edge_mm, 8.0);

  const double stored_cap_x = cap.vertices.last().rest_mm_x;
  GEO_GarmentSeamChain chain_cap;
  GEO_GarmentSeamChain chain_arm;
  chain_cap.mesh = &cap;
  chain_arm.mesh = &armhole;
  GEO_GarmentSeamCouple couple;
  couple.designed_ease_mm = 12.0;
  couple.stiffness_n_per_m = 5.0e3;
  ASSERT_TRUE(GEO_garment_seam_couple(chain_cap, chain_arm, cap.vertices.size(), couple));
  /* Side A is the longer cap, so the stored difference is armhole minus cap. */
  EXPECT_NEAR(couple.pattern_ease_mm, -12.0, 1.0e-6);
  EXPECT_NEAR(couple.designed_ease_mm, 12.0, 1.0e-12);

  GEO_GarmentMesh joined;
  Vector<double3> ignored;
  ASSERT_TRUE(GEO_garment_mesh_join(cap, armhole, double3(0.0, 0.0, 0.0), joined, ignored));

  GEO_GarmentMaterial material = synthetic_cloth();
  material.bend_n_m = 5.0e-5;

  GEO_GarmentSolveInput input;
  input.mesh = &joined;
  input.material = material;
  input.settings.max_iterations = 30;
  input.settings.dt_s = 0.02;
  input.settings.residual_rel = 1.0e-4;
  input.settings.residual_abs = 1.0e-8;
  input.seam_links = couple.links;
  Vector<double3> solved;
  const GEO_GarmentSolveReport report = GEO_garment_solve(input, solved);
  EXPECT_NEAR(cap.vertices.last().rest_mm_x, stored_cap_x, 0.0);
  const double gap = GEO_garment_seam_gap(solved, couple.links);

  const int cap_n = int(cap.vertices.size());
  double max_abs_z = 0.0;
  for (int i = 0; i < cap_n; i++) {
    if (joined.vertices[i].loop_index >= 0) {
      continue;
    }
    max_abs_z = std::max(max_abs_z, std::abs(solved[i].z));
  }
  const int cols = 15;
  int peaks = 0;
  double previous_slope = 0.0;
  bool have_slope = false;
  for (int i = 0; i <= 14; i++) {
    const double z = solved[cols + i].z;
    if (i == 0) {
      continue;
    }
    const double slope = z - solved[cols + i - 1].z;
    if (have_slope && previous_slope > 0.0 && slope <= 0.0 && std::abs(z) > 5.0e-4) {
      peaks++;
    }
    previous_slope = slope;
    have_slope = true;
  }
  std::cout << "sleeve_ease converged=" << (report.converged ? 1 : 0) << " gap_m=" << gap
            << " max_abs_z_m=" << max_abs_z << " peaks=" << peaks
            << " iterations=" << report.iterations << "\n";
  EXPECT_LT(gap, 0.008);
  EXPECT_GT(max_abs_z, 0.001);
  EXPECT_GE(peaks, 2);
  (void)report;
}

static void cloth_triangles(const GEO_GarmentMesh &mesh, Vector<int3> &tris)
{
  tris.clear();
  for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
    tris.append(int3(tri.v0, tri.v1, tri.v2));
  }
}

static GEO_GarmentContactReport contact_report(const Span<double3> cloth,
                                                const Span<int3> cloth_tris,
                                                const Span<double3> body,
                                                const Span<int3> body_tris,
                                                const double thickness,
                                                const double friction)
{
  GEO_GarmentContactReport report;
  GEO_garment_contact_query(cloth, cloth_tris, body, body_tris, thickness, friction, false, report);
  EXPECT_FALSE(report.used_vertex_distance);
  return report;
}

static int contact_count(const Span<double3> cloth,
                         const Span<int3> cloth_tris,
                         const Span<double3> body,
                         const Span<int3> body_tris,
                         const double thickness,
                         const double friction)
{
  const GEO_GarmentContactReport report = contact_report(
      cloth, cloth_tris, body, body_tris, thickness, friction);
  return report.face_hits + report.edge_hits;
}

static double3 folded_from_rest(const double rest_x, const double rest_y, const double crease_x, const double rad)
{
  const double dx = rest_x - crease_x;
  if (dx <= 1.0e-8) {
    return double3(rest_x, rest_y, 0.0);
  }
  return double3(crease_x + dx * std::cos(rad), rest_y, -dx * std::sin(rad));
}

static void fold_contact_clears(const GEO_GarmentNewtonStrategy strategy)
{
  const double thickness = 0.0004;
  const double3 body_v[4] = {
      double3(-0.02, -0.02, -0.005),
      double3(0.10, -0.02, -0.005),
      double3(0.10, 0.08, -0.005),
      double3(-0.02, 0.08, -0.005),
  };
  const int3 body_t[2] = {int3(0, 1, 2), int3(0, 2, 3)};
  const Span<double3> body_pos(body_v, 4);
  const Span<int3> body_tris(body_t, 2);

  GEO_GarmentMesh cloth;
  ASSERT_TRUE(GEO_garment_mesh_grid(80.0, 40.0, 8, 4, 0.0, 0.20, cloth));
  const double crease_m = GEO_garment_mm_to_m(40.0);
  const double fold_rad = 2.6;
  GEO_garment_mesh_crease_at_x(cloth, 40.0, fold_rad, 1.0e-4);
  Vector<int> pin;
  Vector<double3> posed;
  for (int i = 0; i < cloth.vertices.size(); i++) {
    const double x = GEO_garment_mm_to_m(cloth.vertices[i].rest_mm_x);
    const double y = GEO_garment_mm_to_m(cloth.vertices[i].rest_mm_y);
    posed.append(folded_from_rest(x, y, crease_m, fold_rad));
    if (cloth.vertices[i].rest_mm_x <= 40.0 + 1.0e-6) {
      pin.append(i);
    }
  }
  Vector<int3> tris;
  cloth_triangles(cloth, tris);
  const int posed_hits = contact_count(posed, tris, body_pos, body_tris, thickness, 0.3);
  EXPECT_GT(posed_hits, 0);

  GEO_GarmentMaterial material = synthetic_cloth();
  GEO_GarmentSolveInput input;
  input.mesh = &cloth;
  input.material = material;
  input.settings.max_iterations = 40;
  input.settings.dt_s = 0.02;
  input.pin_xyz = pin;
  input.body_position_m = body_pos;
  input.body_triangles = body_tris;
  Vector<double3> solved;
  const GEO_GarmentSolveReport report = GEO_garment_solve(input, solved);
  const int after = contact_count(
      solved, tris, body_pos, body_tris, material.thickness_m, material.friction);
  double min_sd = 1.0e9;
  const double3 body_n(0.0, 0.0, 1.0);
  for (int i = 0; i < solved.size(); i++) {
    if (cloth.vertices[i].rest_mm_x <= 40.0 + 1.0e-6) {
      continue;
    }
    const double sd = (solved[i].z - body_v[0].z) * body_n.z;
    min_sd = std::min(min_sd, sd);
  }
  std::cout << "fold_penetration_after=" << after << " posed_hits=" << posed_hits
            << " min_sd_m=" << min_sd << " converged=" << (report.converged ? 1 : 0)
            << " iterations=" << report.iterations << "\n";
  EXPECT_EQ(after, 0);
  EXPECT_GT(min_sd, -1.0e-5);

  GEO_GarmentMesh folder;
  ASSERT_TRUE(GEO_garment_mesh_grid(60.0, 30.0, 6, 3, 0.0, 0.20, folder));
  const double piece_crease = GEO_garment_mm_to_m(30.0);
  GEO_garment_mesh_crease_at_x(folder, 30.0, fold_rad, 1.0e-4);
  GEO_GarmentMesh obstacle;
  const double obst_mm[4][2] = {{-20.0, -20.0}, {100.0, -20.0}, {100.0, 80.0}, {-20.0, 80.0}};
  for (int i = 0; i < 4; i++) {
    GEO_GarmentMeshVertex vertex;
    vertex.rest_mm_x = obst_mm[i][0];
    vertex.rest_mm_y = obst_mm[i][1];
    obstacle.vertices.append(vertex);
  }
  GEO_GarmentMeshTriangle obst_a;
  obst_a.v0 = 0;
  obst_a.v1 = 1;
  obst_a.v2 = 2;
  GEO_GarmentMeshTriangle obst_b;
  obst_b.v0 = 0;
  obst_b.v1 = 2;
  obst_b.v2 = 3;
  obstacle.triangles.append(obst_a);
  obstacle.triangles.append(obst_b);
  auto add_obst_edge = [&](const int a, const int b) {
    GEO_GarmentMeshEdge edge;
    edge.v0 = a;
    edge.v1 = b;
    const double dx = obst_mm[b][0] - obst_mm[a][0];
    const double dy = obst_mm[b][1] - obst_mm[a][1];
    edge.rest_length_mm = std::sqrt(dx * dx + dy * dy);
    obstacle.edges.append(edge);
  };
  add_obst_edge(0, 1);
  add_obst_edge(1, 2);
  add_obst_edge(2, 3);
  add_obst_edge(3, 0);
  add_obst_edge(0, 2);
  GEO_GarmentMesh joined;
  Vector<double3> ignored;
  ASSERT_TRUE(GEO_garment_mesh_join(folder, obstacle, double3(0.0, 0.0, 0.0), joined, ignored));
  const int n_folder = int(folder.vertices.size());
  Vector<int> piece(joined.vertices.size(), 0);
  Vector<int> piece_pin;
  Vector<double3> piece_init;
  for (int i = 0; i < joined.vertices.size(); i++) {
    const double x = GEO_garment_mm_to_m(joined.vertices[i].rest_mm_x);
    const double y = GEO_garment_mm_to_m(joined.vertices[i].rest_mm_y);
    if (i < n_folder) {
      piece[i] = 0;
      piece_init.append(folded_from_rest(x, y, piece_crease, fold_rad));
      if (joined.vertices[i].rest_mm_x <= 30.0 + 1.0e-6) {
        piece_pin.append(i);
      }
    }
    else {
      piece[i] = 1;
      piece_init.append(double3(x, y, -0.005));
      piece_pin.append(i);
    }
  }
  Vector<int3> joined_tris;
  cloth_triangles(joined, joined_tris);
  const int piece_before = contact_count(
      piece_init, joined_tris, Span<double3>(), Span<int3>(), thickness, 0.3);
  EXPECT_GT(piece_before, 0);
  GEO_GarmentSolveInput piece_input;
  piece_input.mesh = &joined;
  piece_input.material = material;
  piece_input.settings.max_iterations = 80;
  piece_input.settings.dt_s = 0.02;
  piece_input.settings.strategy = strategy;
  piece_input.settings.keep_cloth_crossings = strategy == GEO_GarmentNewtonStrategy::Direct;
  piece_input.pin_xyz = piece_pin;
  piece_input.vertex_piece = piece;
  piece_input.initial_position_m = piece_init;
  Vector<double3> piece_solved;
  GEO_garment_solve(piece_input, piece_solved);
  const int piece_after = contact_count(
      piece_solved, joined_tris, Span<double3>(), Span<int3>(), material.thickness_m, material.friction);
  std::cout << "fold_piece_penetration_after=" << piece_after << " posed_hits=" << piece_before
            << "\n";
  EXPECT_EQ(piece_after, 0);

  GEO_GarmentMesh self_cloth;
  ASSERT_TRUE(GEO_garment_mesh_grid(40.0, 20.0, 4, 2, 0.0, 0.20, self_cloth));
  const double self_rad = 3.14159265358979323846;
  const double self_crease = GEO_garment_mm_to_m(20.0);
  GEO_garment_mesh_crease_at_x(self_cloth, 20.0, self_rad, 1.0e-4);
  Vector<int> self_pin;
  Vector<double3> self_init;
  for (int i = 0; i < self_cloth.vertices.size(); i++) {
    const double x = GEO_garment_mm_to_m(self_cloth.vertices[i].rest_mm_x);
    const double y = GEO_garment_mm_to_m(self_cloth.vertices[i].rest_mm_y);
    self_init.append(folded_from_rest(x, y, self_crease, self_rad));
    if (self_cloth.vertices[i].rest_mm_x <= 20.0 + 1.0e-6) {
      self_pin.append(i);
    }
  }
  GEO_GarmentSolveInput self_input;
  self_input.mesh = &self_cloth;
  self_input.material = material;
  self_input.settings.max_iterations = 30;
  self_input.settings.dt_s = 0.02;
  self_input.pin_xyz = self_pin;
  self_input.initial_position_m = self_init;
  Vector<double3> self_solved;
  GEO_garment_solve(self_input, self_solved);
  Vector<int3> self_tris;
  cloth_triangles(self_cloth, self_tris);
  const int self_after = contact_count(
      self_solved, self_tris, Span<double3>(), Span<int3>(), material.thickness_m, material.friction);
  double layer_gap = 0.0;
  int layer_count = 0;
  for (int i = 0; i < self_solved.size(); i++) {
    if (self_cloth.vertices[i].rest_mm_x <= 25.0) {
      continue;
    }
    layer_gap += std::abs(self_solved[i].z);
    layer_count++;
  }
  layer_gap = layer_count > 0 ? layer_gap / double(layer_count) : 0.0;
  std::cout << "fold_self_penetration_after=" << self_after << " layer_gap_m=" << layer_gap << "\n";
  EXPECT_EQ(self_after, 0);
  EXPECT_GT(layer_gap, 0.5 * material.thickness_m);
}

TEST(garment_assembly, FoldContactClearsFaceEdgePenetrations)
{
  fold_contact_clears(GEO_GarmentNewtonStrategy::Legacy);
}

TEST(garment_assembly, FoldContactDirectStrategy)
{
  fold_contact_clears(GEO_GarmentNewtonStrategy::Direct);
}

static void sleeve_ease_contact(const GEO_GarmentNewtonStrategy strategy)
{
  GEO_GarmentMesh armhole;
  GEO_GarmentMesh cap;
  ASSERT_TRUE(GEO_garment_mesh_grid(72.0, 30.0, 12, 5, 0.0, 0.20, armhole));
  ASSERT_TRUE(GEO_garment_mesh_grid(84.0, 30.0, 14, 5, 0.0, 0.20, cap));
  GEO_GarmentSeamChain chain_cap;
  GEO_GarmentSeamChain chain_arm;
  chain_cap.mesh = &cap;
  chain_arm.mesh = &armhole;
  GEO_GarmentSeamCouple couple;
  couple.designed_ease_mm = 12.0;
  couple.stiffness_n_per_m = 5.0e3;
  ASSERT_TRUE(GEO_garment_seam_couple(chain_cap, chain_arm, cap.vertices.size(), couple));
  GEO_GarmentMesh joined;
  Vector<double3> ignored;
  ASSERT_TRUE(GEO_garment_mesh_join(cap, armhole, double3(0.0, 0.0, 0.0), joined, ignored));
  GEO_GarmentMaterial material = synthetic_cloth();
  material.bend_n_m = 5.0e-5;
  GEO_GarmentSolveInput input;
  input.mesh = &joined;
  input.material = material;
  input.settings.max_iterations = 30;
  input.settings.dt_s = 0.02;
  input.settings.strategy = strategy;
  input.seam_links = couple.links;
  Vector<double3> solved;
  const GEO_GarmentSolveReport report = GEO_garment_solve(input, solved);
  const double gap = GEO_garment_seam_gap(solved, couple.links);
  const int cap_n = int(cap.vertices.size());
  const int cols = 15;
  auto count_peaks = [&](const Span<double3> pos) {
    int found = 0;
    double previous_slope = 0.0;
    bool have_slope = false;
    for (int i = 0; i <= 14; i++) {
      const double z = pos[cols + i].z;
      if (i == 0) {
        continue;
      }
      const double slope = z - pos[cols + i - 1].z;
      if (have_slope && previous_slope > 0.0 && slope <= 0.0 && std::abs(z) > 5.0e-4) {
        found++;
      }
      previous_slope = slope;
      have_slope = true;
    }
    return found;
  };
  double max_abs_z = 0.0;
  int peak_vertex = -1;
  double off_row = -1.0;
  for (int i = 0; i < cap_n; i++) {
    if (joined.vertices[i].loop_index >= 0) {
      continue;
    }
    const double az = std::abs(solved[i].z);
    max_abs_z = std::max(max_abs_z, az);
    const bool measured_row = i >= cols && i < cols + 15;
    if (!measured_row && az >= off_row) {
      off_row = az;
      peak_vertex = i;
    }
  }
  const int peaks = count_peaks(solved);
  Vector<int3> tris;
  cloth_triangles(joined, tris);
  EXPECT_LT(gap, 0.008);
  EXPECT_GT(max_abs_z, 0.001);
  EXPECT_GE(peaks, 2);
  ASSERT_GE(peak_vertex, 0);

  /* Drop that off-row vertex through a torso triangle and equilibrate again. */
  const double plane_z = solved[peak_vertex].z;
  const double3 fin_v[3] = {
      double3(solved[peak_vertex].x - 0.012, solved[peak_vertex].y - 0.008, plane_z),
      double3(solved[peak_vertex].x + 0.012, solved[peak_vertex].y - 0.008, plane_z),
      double3(solved[peak_vertex].x, solved[peak_vertex].y + 0.012, plane_z),
  };
  const int3 fin_t(0, 1, 2);
  Vector<double3> poked = solved;
  poked[peak_vertex].z = plane_z - 0.004;
  const GEO_GarmentContactReport poked_report = contact_report(
      poked, tris, Span<double3>(fin_v, 3), Span<int3>(&fin_t, 1), material.thickness_m, material.friction);
  EXPECT_GT(poked_report.edge_hits, 0);
  GEO_GarmentSolveInput again;
  again.mesh = &joined;
  again.material = material;
  again.settings.max_iterations = 40;
  again.settings.dt_s = 0.02;
  again.settings.strategy = strategy;
  again.settings.keep_body_crossings = strategy == GEO_GarmentNewtonStrategy::Direct;
  again.seam_links = couple.links;
  again.initial_position_m = poked;
  again.body_position_m = Span<double3>(fin_v, 3);
  again.body_triangles = Span<int3>(&fin_t, 1);
  Vector<double3> rested;
  GEO_garment_solve(again, rested);
  const GEO_GarmentContactReport rested_report = contact_report(
      rested, tris, Span<double3>(fin_v, 3), Span<int3>(&fin_t, 1), material.thickness_m, material.friction);
  const int rested_peaks = count_peaks(rested);
  const double rested_gap = GEO_garment_seam_gap(rested, couple.links);
  std::cout << "sleeve_contact gap_m=" << gap << " max_abs_z_m=" << max_abs_z << " peaks=" << peaks
            << " poked_body_hits=" << poked_report.edge_hits
            << " body_penetrations=" << rested_report.edge_hits << " rested_peaks=" << rested_peaks
            << " rested_gap_m=" << rested_gap << " converged=" << (report.converged ? 1 : 0)
            << "\n";
  EXPECT_EQ(rested_report.edge_hits, 0);
  EXPECT_GE(rested_peaks, 2);
  EXPECT_LT(rested_gap, 0.008);
  (void)report;
}

TEST(garment_assembly, SleeveEaseWrinkleSurvivesContact)
{
  sleeve_ease_contact(GEO_GarmentNewtonStrategy::Legacy);
}

TEST(garment_assembly, SleeveEaseContactDirectStrategy)
{
  sleeve_ease_contact(GEO_GarmentNewtonStrategy::Direct);
}

}  // namespace blender::bke::tests
