/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Time and effect of the Newton, XPBD, and projective integrators on the same
 * inputs: a pinned sheet under gravity, a closing seam, and a sheet falling
 * onto a floor. The two new integrators are not the Newton equilibrium, so the
 * checks are finite motion, a shorter seam, and a sheet that sags and lands.
 */

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <string>

#include "GEO_garment_assembly.hh"
#include "GEO_garment_dynamics.hh"
#include "GEO_garment_mesh.hh"
#include "GEO_garment_solver.hh"

#include "BLI_math_geom_c.hh"
#include "BLI_math_vector.hh"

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

static const char *solver_name(const GEO_GarmentNewtonStrategy strategy)
{
  switch (strategy) {
    case GEO_GarmentNewtonStrategy::XPBD:
      return "XPBD";
    case GEO_GarmentNewtonStrategy::Projective:
      return "Projective";
    default:
      return "Direct";
  }
}

static bool finite_positions(const Span<double3> positions)
{
  for (const double3 &p : positions) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) || std::abs(p.x) > 2.0 ||
        std::abs(p.y) > 2.0 || std::abs(p.z) > 2.0)
    {
      return false;
    }
  }
  return !positions.is_empty();
}

static GEO_GarmentSolveReport solve_with(const GEO_GarmentMesh &mesh,
                                         const Span<double3> start,
                                         const Span<int> pins,
                                         const Span<GEO_GarmentSeamLink> links,
                                         const Span<GEO_GarmentContactPlane> planes,
                                         const GEO_GarmentNewtonStrategy strategy,
                                         const int iterations,
                                         Vector<double3> &r_solved,
                                         double &r_ms)
{
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.triangle_grain = true;
  input.settings.strategy = strategy;
  input.settings.max_iterations = iterations;
  input.settings.dt_s = 0.02;
  input.settings.settle_search = false;
  input.settings.max_step_m = 0.02;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  input.initial_position_m = start;
  input.pin_xyz = pins;
  input.seam_links = links;
  input.planes = planes;
  const auto t0 = std::chrono::steady_clock::now();
  const GEO_GarmentSolveReport report = GEO_garment_solve(input, r_solved);
  const auto t1 = std::chrono::steady_clock::now();
  r_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
  return report;
}

TEST(garment_dynamics, time_and_effect)
{
  const GEO_GarmentNewtonStrategy strategies[3] = {GEO_GarmentNewtonStrategy::Direct,
                                                   GEO_GarmentNewtonStrategy::XPBD,
                                                   GEO_GarmentNewtonStrategy::Projective};

  GEO_GarmentMesh sheet;
  ASSERT_TRUE(GEO_garment_mesh_grid(100.0, 80.0, 4, 4, 0.0, 0.20, sheet));
  Vector<double3> sheet_start;
  Vector<int> pins;
  for (int i = 0; i < sheet.vertices.size(); i++) {
    sheet_start.append(double3(GEO_garment_mm_to_m(sheet.vertices[i].rest_mm_x),
                               GEO_garment_mm_to_m(sheet.vertices[i].rest_mm_y),
                               0.0));
    if (sheet.vertices[i].rest_mm_y > 79.0) {
      pins.append(i);
    }
  }
  ASSERT_FALSE(pins.is_empty());

  GEO_GarmentMesh side_a;
  GEO_GarmentMesh side_b;
  ASSERT_TRUE(GEO_garment_mesh_grid(100.0, 30.0, 4, 2, 0.0, 0.20, side_a));
  ASSERT_TRUE(GEO_garment_mesh_grid(110.0, 30.0, 8, 2, 0.0, 0.20, side_b));
  GEO_GarmentSeamChain chain_a;
  GEO_GarmentSeamChain chain_b;
  chain_a.mesh = &side_a;
  chain_b.mesh = &side_b;
  GEO_GarmentSeamCouple couple;
  couple.stiffness_n_per_m = 1.0e5;
  couple.designed_ease_mm = 10.0;
  ASSERT_TRUE(GEO_garment_seam_couple(chain_a, chain_b, side_a.vertices.size(), couple));
  GEO_GarmentMesh joined;
  Vector<double3> seam_start;
  ASSERT_TRUE(GEO_garment_mesh_join(side_a, side_b, double3(0.0, 0.0, 0.004), joined, seam_start));
  const double gap0 = GEO_garment_seam_gap(seam_start, couple.links);

  GEO_GarmentMesh drop;
  ASSERT_TRUE(GEO_garment_mesh_grid(60.0, 60.0, 3, 3, 0.0, 0.20, drop));
  Vector<double3> drop_start;
  for (const GEO_GarmentMeshVertex &vertex : drop.vertices) {
    drop_start.append(double3(
        GEO_garment_mm_to_m(vertex.rest_mm_x), GEO_garment_mm_to_m(vertex.rest_mm_y), 0.03));
  }
  GEO_GarmentContactPlane floor;
  floor.origin = double3(0.0, 0.0, 0.0);
  floor.normal = double3(0.0, 0.0, 1.0);
  floor.thickness_m = 0.001;
  floor.stiffness_n_per_m = 1.0e5;
  Vector<GEO_GarmentContactPlane> floors;
  floors.append(floor);

  std::cout << "DYNAMICS gap0_mm=" << gap0 * 1000.0 << "\n";
  for (const GEO_GarmentNewtonStrategy strategy : strategies) {
    Vector<double3> draped;
    double drape_ms = 0.0;
    const Span<GEO_GarmentSeamLink> no_links;
    const Span<GEO_GarmentContactPlane> no_planes;
    const GEO_GarmentSolveReport drape_report = solve_with(
        sheet, sheet_start, pins, no_links, no_planes, strategy, 20, draped, drape_ms);
    ASSERT_TRUE(finite_positions(draped));
    double hem = 0.0;
    for (int i = 0; i < draped.size(); i++) {
      if (sheet.vertices[i].rest_mm_y > 79.0) {
        EXPECT_NEAR(draped[i].z, 0.0, 1.0e-6);
        continue;
      }
      hem = std::min(hem, draped[i].z);
    }

    Vector<double3> sewn;
    double seam_ms = 0.0;
    const Vector<int> no_pins;
    const GEO_GarmentSolveReport seam_report = solve_with(
        joined, seam_start, no_pins, couple.links, no_planes, strategy, 24, sewn, seam_ms);
    ASSERT_TRUE(finite_positions(sewn));
    const double gap1 = GEO_garment_seam_gap(sewn, couple.links);

    Vector<double3> landed;
    double floor_ms = 0.0;
    const GEO_GarmentSolveReport floor_report = solve_with(
        drop, drop_start, no_pins, {}, floors, strategy, 16, landed, floor_ms);
    ASSERT_TRUE(finite_positions(landed));
    double floor_z = 1.0;
    for (const double3 &p : landed) {
      floor_z = std::min(floor_z, p.z);
    }

    std::cout << "DYNAMICS " << solver_name(strategy) << " drape_ms=" << drape_ms
              << " hem_mm=" << hem * 1000.0 << " drape_energy=" << drape_report.energy
              << " seam_ms=" << seam_ms << " gap_mm=" << gap1 * 1000.0
              << " seam_energy=" << seam_report.energy << " floor_ms=" << floor_ms
              << " floor_mm=" << floor_z * 1000.0 << " floor_energy=" << floor_report.energy
              << "\n";

    EXPECT_LT(hem, -0.002);
    EXPECT_LT(gap1, gap0 * 0.75);
    EXPECT_GT(floor_z, -0.008);
    EXPECT_LT(floor_z, 0.02);
    EXPECT_GT(drape_ms, 0.0);
    EXPECT_GT(seam_ms, 0.0);
    EXPECT_GT(floor_ms, 0.0);
  }
}

TEST(garment_dynamics, projective_point_edge_seam_and_gravity)
{
  /* With no triangles, a closed point-edge seam is a quadratic with a known
   * implicit solution. The three free masses must also fall together. */
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(3);
  for (GEO_GarmentMeshVertex &vertex : mesh.vertices) {
    vertex.mass_kg = 1.0;
  }
  const Vector<double3> start = {
      double3(0.01, 0.0, 0.0), double3(0.0, -0.01, 0.0), double3(0.0, 0.01, 0.0)};
  Vector<GEO_GarmentSeamLink> links = {{0, 1, 2, 1, 0.5, 0.0, 1000.0}};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.seam_links = links;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  input.settings.strategy = GEO_GarmentNewtonStrategy::Projective;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;

  Vector<double3> solved;
  GEO_garment_solve_pd(input, solved);
  ASSERT_EQ(solved.size(), 3);
  const double inertial = 1.0 / (0.02 * 0.02);
  const double correction = 1000.0 * 0.01 / (inertial + 1.5 * 1000.0);
  EXPECT_NEAR(solved[0].x, start[0].x - correction, 1.0e-10);
  EXPECT_NEAR(solved[1].x, 0.5 * correction, 1.0e-10);
  EXPECT_NEAR(solved[2].x, 0.5 * correction, 1.0e-10);
  for (const double3 &p : solved) {
    EXPECT_NEAR(p.z, -9.81 * 0.02 * 0.02, 1.0e-10);
  }
  EXPECT_NEAR(solved[0].x + solved[1].x + solved[2].x, 0.01, 1.0e-10);

  links[0].stiffness_n_per_m = 0.0;
  GEO_garment_solve_pd(input, solved);
  for (int i = 0; i < 3; i++) {
    EXPECT_NEAR(solved[i].x, start[i].x, 1.0e-10);
  }
}

TEST(garment_dynamics, projective_fixed_prediction_local_global)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(3);
  for (auto &vertex : mesh.vertices) {
    vertex.mass_kg = 0.01;
  }
  const Vector<double3> start = {
      double3(-0.008, 0.0, 0.0), double3(0.008, 0.0, 0.0), double3(0.001, 0.02, 0.0)};
  const Vector<int> pins = {0, 1};
  const Vector<GEO_GarmentSeamLink> links = {{2, 0, -1, 1, 0.0, 0.01, 1000.0},
                                             {2, 1, -1, 2, 0.0, 0.01, 1000.0}};
  const Vector<double3> force = {double3(0.0), double3(0.0), double3(0.15, 0.0, 0.0)};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.pin_xyz = pins;
  input.seam_links = links;
  input.force_n = force;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  input.settings.projective_local_iterations = 1;
  Vector<double3> once, iterated;
  GEO_garment_solve_pd(input, once);
  input.settings.projective_local_iterations = 16;
  const auto report = GEO_garment_solve_pd(input, iterated);
  /* The inertial target is frozen for the whole implicit step. Extra local
   * solves minimize this same incremental energy; they do not add another force step. */
  const double3 predicted = start[2] + force[2] * (0.02 * 0.02 / 0.01);
  auto incremental_energy = [&](const double3 &p) {
    const double3 d = p - predicted;
    double energy = 0.5 * (0.01 / (0.02 * 0.02)) * (d.x * d.x + d.y * d.y + d.z * d.z);
    for (int i = 0; i < 2; i++) {
      const double3 edge = p - start[i];
      const double extension = std::sqrt(edge.x * edge.x + edge.y * edge.y + edge.z * edge.z) -
                               0.01;
      energy += 0.5 * 1000.0 * extension * extension;
    }
    return energy;
  };
  EXPECT_LT(incremental_energy(iterated[2]), 0.9 * incremental_energy(once[2]));
  EXPECT_GT(report.ldlt_solves, 3);
  for (int i = 0; i < 2; i++) {
    EXPECT_EQ(iterated[i], start[i]);
  }
}

TEST(garment_dynamics, projective_small_outer_motion_requires_inner_convergence)
{
  /* Two nonlinear seam lengths pull one free point against a frictionless plane.
   * A small outer displacement does not mean its fixed-prediction solve is done. */
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(3);
  for (auto &vertex : mesh.vertices) {
    vertex.mass_kg = 0.01;
  }
  const Vector<double3> start = {
      double3(-0.008, 0.0, 0.0), double3(0.008, 0.0, 0.0), double3(0.0002, 0.006, 0.0)};
  const Vector<int> pins = {0, 1};
  const Vector<GEO_GarmentSeamLink> links = {{2, 0, -1, 1, 0.0, 0.01, 1000.0},
                                             {2, 1, -1, 2, 0.0, 0.01, 1000.0}};
  const Vector<double3> force = {double3(0.0), double3(0.0), double3(0.003, -0.002, 0.0)};
  GEO_GarmentContactPlane floor;
  floor.normal = double3(0.0, 1.0, 0.0);
  floor.thickness_m = 0.00596;
  const Vector<GEO_GarmentContactPlane> planes = {floor};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.pin_xyz = pins;
  input.seam_links = links;
  input.force_n = force;
  input.planes = planes;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  input.settings.projective_local_iterations = 1;
  Vector<double3> once, settled;
  const auto incomplete = GEO_garment_solve_pd(input, once);
  EXPECT_LT(incomplete.residual, 5.0e-4);
  EXPECT_LT(incomplete.contact_residual_m, 1.0e-6);
  EXPECT_GT(incomplete.local_residual_m, 1.0e-5);
  EXPECT_FALSE(incomplete.converged);
  input.settings.projective_local_iterations = 64;
  const auto complete = GEO_garment_solve_pd(input, settled);
  EXPECT_LT(complete.local_residual_m, 1.0e-6);
  EXPECT_TRUE(complete.converged);
  EXPECT_GE(settled[2].y, floor.thickness_m);
}

TEST(garment_dynamics, projective_supported_equilibrium_is_local_fixed_point)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  GEO_GarmentContactPlane floor;
  floor.thickness_m = 0.0;
  const Vector<GEO_GarmentContactPlane> planes = {floor};
  const Vector<double3> start = {double3(0.0)};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.planes = planes;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  input.settings.projective_local_iterations = 1;
  Vector<double3> solved;
  const auto report = GEO_garment_solve_pd(input, solved);
  ASSERT_EQ(solved.size(), 1);
  EXPECT_EQ(solved[0], start[0]);
  EXPECT_NEAR(report.local_residual_m, 0.0, 1.0e-12);
  EXPECT_TRUE(report.converged);
}

TEST(garment_dynamics, projective_triangle_area_and_grain)
{
  /* A 100:1 triangle, stretched across its short altitude. Edge springs can
   * miss this stiffness. The continuum row gives k * area / altitude^2. */
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(3);
  for (auto &vertex : mesh.vertices) {
    vertex.mass_kg = 1.0;
  }
  mesh.vertices[1].rest_mm_x = 100.0;
  mesh.vertices[2].rest_mm_y = 1.0;
  GEO_GarmentMeshTriangle triangle;
  triangle.v0 = 0;
  triangle.v1 = 1;
  triangle.v2 = 2;
  triangle.rest_area_mm2 = 50.0;
  mesh.triangles.append(triangle);
  const Vector<double3> start = {double3(0.0), double3(0.1, 0.0, 0.0), double3(0.0, 0.002, 0.0)};
  const Vector<int> pins = {0, 1};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.initial_position_m = start;
  input.pin_xyz = pins;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  input.material = synthetic_cloth();
  input.material.shear_n_per_m = 0.0;
  input.material.bend_n_m = 0.0;
  for (const double stiffness : {10.0, 1000.0}) {
    for (const bool rotate_grain : {false, true}) {
      input.grain_rad = rotate_grain ? M_PI_2 : 0.0;
      input.material.warp_n_per_m = rotate_grain ? stiffness : 0.0;
      input.material.weft_n_per_m = rotate_grain ? 0.0 : stiffness;
      Vector<double3> solved;
      GEO_garment_solve_pd(input, solved);
      const double inertial = 1.0 / (0.02 * 0.02);
      const double transverse = stiffness * 0.00005 / (0.001 * 0.001);
      EXPECT_NEAR(
          solved[2].y, (inertial * 0.002 + transverse * 0.001) / (inertial + transverse), 1.0e-9);
      EXPECT_NEAR(solved[2].x, 0.0, 1.0e-9);
      EXPECT_NEAR(solved[2].z, 0.0, 1.0e-9);
      EXPECT_EQ(solved[0], start[0]);
      EXPECT_EQ(solved[1], start[1]);
    }
  }
}

TEST(garment_dynamics, projective_contact_reaction_in_global_solve)
{
  /* Two equal masses joined by a zero-length stitch and constrained above a
   * plane. The first mass is active at z=0. Its reaction must also change the
   * other mass's equilibrium, as given by this two-variable quadratic. */
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(2);
  for (auto &vertex : mesh.vertices) {
    vertex.mass_kg = 1.0;
  }
  const Vector<double3> start = {double3(0.0, 0.0, -0.01), double3(0.0, 0.0, 0.01)};
  const Vector<GEO_GarmentSeamLink> links = {{0, 1, -1, 1, 0.0, 0.0, 1000.0}};
  GEO_GarmentContactPlane floor;
  floor.thickness_m = 0.0;
  const Vector<GEO_GarmentContactPlane> planes = {floor};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.seam_links = links;
  input.planes = planes;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  Vector<double3> solved;
  GEO_garment_solve_pd(input, solved);
  const double inertial = 1.0 / (0.02 * 0.02);
  EXPECT_NEAR(solved[0].z, 0.0, 1.0e-10);
  EXPECT_NEAR(solved[1].z, inertial * 0.01 / (inertial + 1000.0), 1.0e-8);
}

TEST(garment_dynamics, projective_soft_support_and_complete_release)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  const Vector<double3> start = {double3(0.0, 0.0, 0.02)};
  Vector<GEO_GarmentSoftAnchor> anchors = {{0, start[0], 1000.0}};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.soft_anchors = anchors;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  Vector<double3> supported, released;
  GEO_garment_solve_pd(input, supported);
  const double inertial = 1.0 / (0.02 * 0.02);
  EXPECT_NEAR(supported[0].z, start[0].z - 9.81 / (inertial + 1000.0), 1.0e-10);
  EXPECT_LT(supported[0].z, start[0].z);

  input.initial_position_m = supported;
  input.soft_anchors = {};
  GEO_garment_solve_pd(input, released);
  EXPECT_NEAR(released[0].z, supported[0].z - 9.81 * 0.02 * 0.02, 1.0e-10);
  /* A zero-weight support must also have no residual effect. */
  anchors[0].stiffness_n_per_m = 0.0;
  input.soft_anchors = anchors;
  Vector<double3> zero_weight;
  GEO_garment_solve_pd(input, zero_weight);
  EXPECT_EQ(zero_weight[0], released[0]);
}

TEST(garment_dynamics, projective_contact_load_and_friction)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  const Vector<double3> body = {
      double3(0.0, -1.0, -1.0), double3(0.0, 1.0, -1.0), double3(0.0, 0.0, 1.0)};
  const Vector<int3> triangles = {int3(0, 1, 2)};
  const Vector<double3> start = {double3(0.0034, 0.0, 0.0)};
  Vector<double3> force = {double3(-20.0, 0.0, -10.0)};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.body_position_m = body;
  input.body_triangles = triangles;
  input.body_clearance_m = 0.003;
  input.force_n = force;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;

  /* Normal pressure includes force_n, not only gravity. For one mass the
   * implicit Coulomb response is analytic: mu * 20 N leaves 4 N of sliding load. */
  Vector<double3> solved;
  GEO_garment_solve_pd(input, solved);
  EXPECT_NEAR(solved[0].x, start[0].x, 1.0e-9);
  EXPECT_NEAR(solved[0].z, -4.0 * 0.02 * 0.02, 1.0e-9);
  force[0].x = -40.0;
  GEO_garment_solve_pd(input, solved);
  EXPECT_NEAR(solved[0].z, 0.0, 1.0e-9);

  /* Pulling off the body removes the normal reaction and therefore friction. */
  force[0].x = 20.0;
  GEO_garment_solve_pd(input, solved);
  EXPECT_NEAR(solved[0].x, start[0].x + 20.0 * 0.02 * 0.02, 1.0e-9);
  EXPECT_NEAR(solved[0].z, -10.0 * 0.02 * 0.02, 1.0e-9);

  /* An outward support can lift off against inward gravity. The full gravity
   * must enter the quadratic, even if roundoff puts the start just inside skin. */
  Vector<double3> touching = {double3(start[0].x - 1.0e-10, 0.0, 0.0)};
  const Vector<GEO_GarmentSoftAnchor> anchors = {{0, double3(0.05, 0.0, 0.0), 1000.0}};
  input.initial_position_m = touching;
  input.soft_anchors = anchors;
  input.force_n = {};
  input.accel_m_s2 = double3(-9.81, 0.0, 0.0);
  GEO_garment_solve_pd(input, solved);
  const double inertial = 1.0 / (0.02 * 0.02);
  EXPECT_NEAR(solved[0].x, (inertial * touching[0].x - 9.81 + 50.0) / (inertial + 1000.0), 1.0e-9);

  /* A stitch can supply normal pressure without any external normal force.
   * Its 10 N reaction must also provide friction in the coupled solve. */
  mesh.vertices.resize(2);
  mesh.vertices[1].mass_kg = 1.0;
  const Vector<double3> stitched = {start[0], double3(-0.0066, 0.0, 0.0)};
  const Vector<int> pins = {1};
  const Vector<GEO_GarmentSeamLink> links = {{0, 1, -1, 1, 0.0, 0.0, 1000.0}};
  const Vector<double3> tangent_force = {double3(0.0, 0.0, -10.0), double3(0.0)};
  input.initial_position_m = stitched;
  input.pin_xyz = pins;
  input.seam_links = links;
  input.force_n = tangent_force;
  input.soft_anchors = {};
  input.accel_m_s2 = double3(0.0);
  GEO_garment_solve_pd(input, solved);
  EXPECT_NEAR(solved[0].x, start[0].x, 1.0e-9);
  EXPECT_NEAR(solved[0].z, (-10.0 + 0.3 * 10.0) / (inertial + 1000.0), 1.0e-9);
  EXPECT_EQ(solved[1], stitched[1]);
}

TEST(garment_dynamics, projective_infeasible_contact_is_not_convergence)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  const Vector<double3> start = {double3(0.0)};
  GEO_GarmentContactPlane floor, ceiling;
  floor.thickness_m = 0.01;
  ceiling.thickness_m = 0.01;
  ceiling.normal = double3(0.0, 0.0, -1.0);
  const Vector<GEO_GarmentContactPlane> planes = {floor, ceiling};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.planes = planes;
  input.settings.max_iterations = 4;
  Vector<double3> solved;
  const auto report = GEO_garment_solve_pd(input, solved);
  /* Repeated projections can stop moving while the two half-spaces remain
   * incompatible. Motion alone must not report a contact equilibrium. */
  EXPECT_FALSE(report.converged);
}

TEST(garment_dynamics, projective_nearest_body_side_and_free_sliding)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  const Vector<double3> body = {double3(0.02, -0.1, -0.1),
                                double3(0.02, 0.1, -0.1),
                                double3(0.02, 0.0, 0.1),
                                double3(-0.02, -0.1, -0.1),
                                double3(-0.02, 0.0, 0.1),
                                double3(-0.02, 0.1, -0.1)};
  const Vector<int3> triangles = {int3(0, 1, 2), int3(3, 4, 5)};
  Vector<double3> start = {double3(0.025, 0.0, 0.0)};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.body_position_m = body;
  input.body_triangles = triangles;
  input.body_clearance_m = 0.003;
  input.settings.strategy = GEO_GarmentNewtonStrategy::Projective;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;

  Vector<double3> solved;
  GEO_garment_solve_pd(input, solved);
  ASSERT_EQ(solved.size(), 1);
  EXPECT_NEAR(solved[0].x, 0.025, 1.0e-10);

  start[0].x = 0.019;
  input.initial_position_m = start;
  GEO_garment_solve_pd(input, solved);
  EXPECT_NEAR(solved[0].x, 0.0234, 1.0e-8);

  start[0].x = 0.0233;
  input.initial_position_m = start;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  GEO_garment_solve_pd(input, solved);
  EXPECT_NEAR(solved[0].x, 0.0234, 1.0e-8);
  EXPECT_NEAR(solved[0].z, -9.81 * 0.02 * 0.02, 1.0e-8);

  /* Both endpoints are outside a thin body. Endpoint-only contact would let
   * the vertex pass from +25 mm to -25 mm without seeing a penetration. */
  start[0].x = 0.025;
  input.initial_position_m = start;
  input.accel_m_s2 = double3(-125.0, 0.0, 0.0);
  GEO_garment_solve_pd(input, solved);
  EXPECT_NEAR(solved[0].x, 0.0234, 1.0e-8);

  /* The contact is unilateral: an outward force releases the vertex. */
  start[0].x = 0.0234;
  input.initial_position_m = start;
  input.accel_m_s2 = double3(125.0, 0.0, 0.0);
  GEO_garment_solve_pd(input, solved);
  EXPECT_NEAR(solved[0].x, 0.0734, 1.0e-8);
}

TEST(garment_dynamics, body_features_between_cloth_vertices)
{
  /* A small peak under a coarse triangle, and a long ridge whose endpoints
   * project outside it. The first needs face-interior response, the second
   * edge response. No cloth vertex touches the obstacle in either case. */
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(3);
  const Vector<double3> start = {
      double3(-0.04, -0.03, 0.016), double3(0.04, -0.03, 0.016), double3(0.0, 0.05, 0.016)};
  for (int i = 0; i < 3; i++) {
    mesh.vertices[i].rest_mm_x = 1000.0 * start[i].x;
    mesh.vertices[i].rest_mm_y = 1000.0 * start[i].y;
    mesh.vertices[i].mass_kg = 1.0;
  }
  GEO_GarmentMeshTriangle face;
  face.v0 = 0;
  face.v1 = 1;
  face.v2 = 2;
  face.rest_area_mm2 = 3200.0;
  mesh.triangles.append(face);
  for (const bool ridge : {false, true}) {
    Vector<double3> body;
    Vector<int3> body_faces;
    if (ridge) {
      body = {double3(-0.08, 0.003, 0.010),
              double3(-0.08, -0.012, 0.0),
              double3(-0.08, 0.012, 0.0),
              double3(0.08, 0.003, 0.010),
              double3(0.08, -0.012, 0.0),
              double3(0.08, 0.012, 0.0)};
      body_faces = {int3(0, 1, 2),
                    int3(3, 4, 5),
                    int3(0, 1, 4),
                    int3(0, 4, 3),
                    int3(1, 2, 5),
                    int3(1, 5, 4),
                    int3(2, 0, 3),
                    int3(2, 3, 5)};
    }
    else {
      body = {double3(0.003, 0.002, 0.010),
              double3(-0.012, -0.012, 0.0),
              double3(0.012, -0.012, 0.0),
              double3(0.0, 0.012, 0.0)};
      body_faces = {int3(0, 1, 2), int3(0, 2, 3), int3(0, 3, 1), int3(1, 3, 2)};
    }
    double3 centre(0.0);
    for (const auto &p : body) {
      centre += p / body.size();
    }
    for (int3 &tri : body_faces) {
      const double3 normal = math::cross(body[tri.y] - body[tri.x], body[tri.z] - body[tri.x]);
      if (math::dot(normal, body[tri.x] - centre) < 0.0) {
        std::swap(tri.y, tri.z);
      }
    }
    for (const auto strategy :
         {GEO_GarmentNewtonStrategy::Projective, GEO_GarmentNewtonStrategy::XPBD})
    {
      GEO_GarmentSolveInput input;
      input.mesh = &mesh;
      input.material = synthetic_cloth();
      input.material.warp_n_per_m = 0.0;
      input.material.weft_n_per_m = 0.0;
      input.material.shear_n_per_m = 0.0;
      input.material.bend_n_m = 0.0;
      input.material.friction = 0.0;
      input.body_clearance_m = 0.001;
      input.initial_position_m = start;
      input.body_position_m = body;
      input.body_triangles = body_faces;
      input.accel_m_s2 = double3(0.0, 0.0, -9.81);
      input.settings.strategy = strategy;
      input.settings.dt_s = 0.03;
      input.settings.max_iterations = 1;
      Vector<double3> solved;
      GEO_garment_solve(input, solved);
      ASSERT_EQ(solved.size(), 3);
      for (const int3 &tri : body_faces) {
        const float3 a(body[tri.x]), b(body[tri.y]), c(body[tri.z]);
        const float3 d(solved[0]), e(solved[1]), f(solved[2]);
        float p[3], q[3];
        EXPECT_FALSE(isect_tri_tri_v3(a, b, c, d, e, f, p, q))
            << solver_name(strategy) << " ridge=" << ridge;
      }
      /* Full gravity still acts away from the small contact patch. */
      EXPECT_LT(std::min({solved[0].z, solved[1].z, solved[2].z}), start[0].z - 0.001);
    }
  }
}

TEST(garment_dynamics, xpbd_sewn_cloth_keeps_material_and_gravity)
{
  GEO_GarmentMesh mesh;
  ASSERT_TRUE(GEO_garment_mesh_grid(100.0, 80.0, 4, 4, 0.0, 0.20, mesh));
  Vector<double3> start;
  for (const auto &v : mesh.vertices) {
    start.append(double3(0.001 * v.rest_mm_x, 0.001 * v.rest_mm_y, 0.0));
  }
  /* Even a disabled stitch used to select the seam-only path. With it disabled,
   * positions must match the same physical solve with no seam list at all. */
  const Vector<GEO_GarmentSeamLink> links = {{0, 1, -1, 1, 0.0, 0.0, 0.0}};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  input.settings.strategy = GEO_GarmentNewtonStrategy::XPBD;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  Vector<double3> plain, sewn;
  GEO_garment_solve(input, plain);
  input.seam_links = links;
  GEO_garment_solve(input, sewn);
  for (const int i : sewn.index_range()) {
    EXPECT_NEAR(sewn[i].z, -9.81 * 0.02 * 0.02, 1.0e-7);
    EXPECT_LT(math::distance(sewn[i], plain[i]), 1.0e-7);
  }
  for (auto &p : start) {
    p.x *= 1.3;
  }
  input.accel_m_s2 = double3(0.0);
  Vector<double3> stiff, soft;
  GEO_garment_solve(input, stiff);
  input.material.warp_n_per_m = input.material.weft_n_per_m = 0.0;
  input.material.shear_n_per_m = input.material.bend_n_m = 0.0;
  GEO_garment_solve(input, soft);
  double material_motion = 0.0;
  for (const int i : stiff.index_range()) {
    material_motion = std::max(material_motion, math::distance(stiff[i], soft[i]));
  }
  EXPECT_GT(material_motion, 0.001);
}

TEST(garment_dynamics, xpbd_point_edge_and_clamped_momentum)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(3);
  for (auto &vertex : mesh.vertices) {
    vertex.mass_kg = 1.0;
  }
  const Vector<double3> start = {
      double3(0.01, 0.0, 0.0), double3(0.0, -0.01, 0.0), double3(0.0, 0.01, 0.0)};
  const Vector<GEO_GarmentSeamLink> links = {{0, 1, 2, 1, 0.5, 0.0, 1000.0}};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.seam_links = links;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  input.settings.strategy = GEO_GarmentNewtonStrategy::XPBD;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  Vector<double3> solved;
  GEO_garment_solve_xpbd(input, solved);
  ASSERT_EQ(solved.size(), 3);
  EXPECT_NEAR(solved[0].x, 0.0075, 1.0e-8);
  EXPECT_NEAR(solved[1].x, 0.00125, 1.0e-8);
  EXPECT_NEAR(solved[2].x, 0.00125, 1.0e-8);
  for (const auto &p : solved) {
    EXPECT_NEAR(p.z, -9.81 * 0.02 * 0.02, 1.0e-8);
  }
  /* Scaling one multiplier preserves momentum with unequal masses. Clamping
   * each corner independently used to break this even without external forces. */
  const Vector<double3> stretched = {
      double3(0.0), double3(0.2, 0.0, 0.0), double3(0.0, 0.08, 0.0)};
  mesh.vertices[1].rest_mm_x = 100.0;
  mesh.vertices[2].rest_mm_y = 80.0;
  mesh.vertices[1].mass_kg = 2.0;
  mesh.vertices[2].mass_kg = 5.0;
  GEO_GarmentMeshTriangle triangle;
  triangle.v0 = 0;
  triangle.v1 = 1;
  triangle.v2 = 2;
  triangle.rest_area_mm2 = 4000.0;
  mesh.triangles.append(triangle);
  input.initial_position_m = stretched;
  input.seam_links = {};
  input.accel_m_s2 = double3(0.0);
  input.settings.max_step_m = 0.001;
  GEO_garment_solve_xpbd(input, solved);
  double3 impulse(0.0);
  for (int i = 0; i < 3; i++) {
    impulse += (solved[i] - stretched[i]) * mesh.vertices[i].mass_kg;
  }
  EXPECT_LT(math::length(impulse), 1.0e-7);
  EXPECT_GT(math::distance(solved[1], stretched[1]), 0.0001);
}

TEST(garment_dynamics, xpbd_zero_slack_seams_match_coupled_springs)
{
  /* Two stitches share a vertex and change direction during the solve. For
   * zero slack their energy is quadratic in the vector gap. A scalar distance
   * multiplier cannot retain the previous reaction as that direction rotates. */
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(3);
  for (auto &vertex : mesh.vertices) {
    vertex.mass_kg = 1.0;
  }
  const Vector<double3> start = {double3(0.0), double3(0.01, 0.0, 0.0), double3(0.0, 0.01, 0.0)};
  const int pinned = 0;
  GEO_GarmentSeamLink first;
  first.vertex = 1;
  first.target0 = 2;
  first.stiffness_n_per_m = 100.0;
  GEO_GarmentSeamLink second = first;
  second.vertex = 2;
  second.target0 = 0;
  const Vector<GEO_GarmentSeamLink> links = {first, second};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.pin_xyz = Span<int>(&pinned, 1);
  input.seam_links = links;
  input.settings.dt_s = 0.1;
  input.settings.max_iterations = 1;
  input.settings.xpbd_constraint_iterations = 64;
  Vector<double3> solved;
  GEO_garment_solve_xpbd(input, solved);
  ASSERT_EQ(solved.size(), 3);
  /* (M/dt^2 + K) x = M/dt^2 y, with both m/dt^2 and k equal to 100. */
  EXPECT_NEAR(solved[1].x, 0.006, 1.0e-8);
  EXPECT_NEAR(solved[1].y, 0.002, 1.0e-8);
  EXPECT_NEAR(solved[2].x, 0.002, 1.0e-8);
  EXPECT_NEAR(solved[2].y, 0.004, 1.0e-8);
  EXPECT_EQ(solved[0], start[0]);
}

TEST(garment_dynamics, projective_step_limit_preserves_contact_load)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  const double3 start(0.0, 0.0, 0.001);
  const double3 force(10.0, 0.0, -20.0);
  GEO_GarmentContactPlane floor;
  floor.thickness_m = start.z;
  floor.friction = 0.3;
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.initial_position_m = Span<double3>(&start, 1);
  input.force_n = Span<double3>(&force, 1);
  input.planes = Span<GEO_GarmentContactPlane>(&floor, 1);
  input.settings.dt_s = 0.01;
  input.settings.max_iterations = 1;
  for (const double max_step : {0.0, 0.001}) {
    input.settings.max_step_m = max_step;
    Vector<double3> solved;
    GEO_garment_solve_pd(input, solved);
    ASSERT_EQ(solved.size(), 1);
    /* The 20 N normal load supplies 6 N friction, leaving 4 N tangential.
     * Its 0.4 mm accepted displacement is below the enabled 1 mm limit;
     * limiting a longer inertial prediction must not reduce either force. */
    EXPECT_NEAR(solved[0].x, 0.0004, 1.0e-8);
    EXPECT_NEAR(solved[0].z, start.z, 1.0e-8);
  }
}

TEST(garment_dynamics, projective_limited_motion_is_not_equilibrium)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  input.settings.dt_s = 0.02;
  input.settings.max_step_m = 0.0001;
  input.settings.max_iterations = 3;
  Vector<double3> solved;
  const auto report = GEO_garment_solve_pd(input, solved);
  ASSERT_EQ(solved.size(), 1);
  EXPECT_NEAR(solved[0].z, -0.0003, 1.0e-8);
  EXPECT_EQ(report.iterations, 3);
  EXPECT_FALSE(report.converged);
}

TEST(garment_dynamics, projective_reports_contact_after_step_clipping)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  const double3 start(0.0, 0.0, -0.004);
  const Vector<double3> body = {
      double3(-1.0, -1.0, 0.0), double3(1.0, -1.0, 0.0), double3(0.0, 1.0, 0.0)};
  const int3 triangle(0, 1, 2);
  GEO_GarmentContactPlane floor;
  floor.thickness_m = 0.001;
  for (const bool use_body : {false, true}) {
    for (const double max_step : {0.001, 0.0001}) {
      GEO_GarmentSolveInput input;
      input.mesh = &mesh;
      input.material.thickness_m = 0.0;
      input.initial_position_m = Span<double3>(&start, 1);
      if (use_body) {
        input.body_position_m = body;
        input.body_triangles = Span<int3>(&triangle, 1);
        input.body_clearance_m = floor.thickness_m;
      }
      else {
        input.planes = Span<GEO_GarmentContactPlane>(&floor, 1);
      }
      input.settings.max_step_m = max_step;
      input.settings.max_iterations = 2;
      Vector<double3> solved;
      const auto report = GEO_garment_solve_pd(input, solved);
      ASSERT_EQ(solved.size(), 1);
      /* A projected trial is feasible, but the complete-step limit accepts
       * only part of its repair. A small accepted move is not equilibrium. */
      EXPECT_NEAR(solved[0].z, start.z + 2.0 * max_step, 1.0e-8);
      EXPECT_NEAR(report.contact_residual_m, floor.thickness_m - solved[0].z, 1.0e-8);
      EXPECT_EQ(report.iterations, 2);
      EXPECT_FALSE(report.converged);
    }
  }
}

TEST(garment_dynamics, xpbd_reports_contact_after_step_clipping)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  const double3 start(0.0, 0.0, -0.004);
  GEO_GarmentContactPlane floor;
  floor.thickness_m = 0.001;
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.initial_position_m = Span<double3>(&start, 1);
  input.planes = Span<GEO_GarmentContactPlane>(&floor, 1);
  input.settings.max_step_m = 0.001;
  input.settings.max_iterations = 1;
  Vector<double3> solved;
  const auto report = GEO_garment_solve_xpbd(input, solved);
  ASSERT_EQ(solved.size(), 1);
  EXPECT_NEAR(solved[0].z, -0.003, 1.0e-8);
  EXPECT_NEAR(report.contact_residual_m, floor.thickness_m - solved[0].z, 1.0e-8);
  EXPECT_FALSE(report.converged);
}

TEST(garment_dynamics, xpbd_nearest_skin_friction_and_release)
{
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(1);
  mesh.vertices[0].mass_kg = 1.0;
  const Vector<double3> body = {double3(0.02, -0.1, -0.1),
                                double3(0.02, 0.1, -0.1),
                                double3(0.02, 0.0, 0.1),
                                double3(-0.02, -0.1, -0.1),
                                double3(-0.02, 0.0, 0.1),
                                double3(-0.02, 0.1, -0.1)};
  const Vector<int3> faces = {int3(0, 1, 2), int3(3, 4, 5)};
  Vector<double3> start = {double3(0.025, 0.0, 0.0)};
  Vector<double3> force = {double3(0.0)};
  GEO_GarmentSolveInput input;
  input.mesh = &mesh;
  input.material = synthetic_cloth();
  input.initial_position_m = start;
  input.body_position_m = body;
  input.body_triangles = faces;
  input.body_clearance_m = 0.003;
  input.force_n = force;
  input.settings.strategy = GEO_GarmentNewtonStrategy::XPBD;
  input.settings.dt_s = 0.02;
  input.settings.max_iterations = 1;
  Vector<double3> solved;
  GEO_garment_solve_xpbd(input, solved);
  EXPECT_NEAR(solved[0].x, 0.025, 1.0e-8);
  start[0].x = 0.0233;
  input.accel_m_s2 = double3(0.0, 0.0, -9.81);
  GEO_garment_solve_xpbd(input, solved);
  EXPECT_NEAR(solved[0].x, 0.0234, 1.0e-8);
  EXPECT_NEAR(solved[0].z, -9.81 * 0.02 * 0.02, 1.0e-8);
  start[0].x = 0.0234;
  input.accel_m_s2 = double3(0.0);
  force[0] = double3(-20.0, 0.0, -10.0);
  GEO_garment_solve_xpbd(input, solved);
  EXPECT_NEAR(solved[0].z, -4.0 * 0.02 * 0.02, 1.0e-8);
  force[0].x = -40.0;
  GEO_garment_solve_xpbd(input, solved);
  EXPECT_NEAR(solved[0].z, 0.0, 1.0e-8);
  force[0].x = 20.0;
  GEO_garment_solve_xpbd(input, solved);
  EXPECT_NEAR(solved[0].x, 0.0234 + 20.0 * 0.02 * 0.02, 1.0e-8);
  EXPECT_NEAR(solved[0].z, -10.0 * 0.02 * 0.02, 1.0e-8);
  start[0].x = 0.025;
  force[0] = double3(-125.0, 0.0, 0.0);
  GEO_garment_solve_xpbd(input, solved);
  EXPECT_NEAR(solved[0].x, 0.0234, 1.0e-8);
}

/** Opt-in numerical probe, not a garment quality gate. Its text fixture is
 * generated from an actual trace by tests/garment/replay_pd_trace.py. */
TEST(garment_dynamics, DISABLED_projective_trace_replay)
{
  const char *path = std::getenv("BLENDER_GARMENT_PD_REPLAY");
  ASSERT_NE(path, nullptr);
  std::ifstream file(path);
  ASSERT_TRUE(file.good());
  std::string version;
  int nv, nt, nb, nf, nl;
  file >> version >> nv >> nt >> nb >> nf >> nl;
  ASSERT_EQ(version, "GARMENT_PD_REPLAY_V1");
  ASSERT_GT(nv, 0);
  ASSERT_LT(nv, 1000000);
  ASSERT_GE(nt, 0);
  ASSERT_GE(nb, 0);
  ASSERT_GE(nf, 0);
  ASSERT_GE(nl, 0);
  GEO_GarmentMesh mesh;
  mesh.vertices.resize(nv);
  mesh.triangles.resize(nt);
  Vector<double3> start(nv), body(nb);
  Vector<int3> body_faces(nf);
  Vector<int> piece(nv);
  Vector<GEO_GarmentSeamLink> links(nl);
  GEO_GarmentSolveInput input;
  file >> input.material.warp_n_per_m >> input.material.weft_n_per_m >>
      input.material.shear_n_per_m >> input.material.bend_n_m >> input.material.thickness_m >>
      input.material.friction;
  file >> input.settings.dt_s >> input.settings.max_step_m >> input.body_clearance_m >>
      input.settings.max_iterations >> input.settings.projective_local_iterations >>
      input.settings.projective_contact_iterations >> input.accel_m_s2.x >> input.accel_m_s2.y >>
      input.accel_m_s2.z;
  for (int i = 0; i < nv; i++) {
    auto &v = mesh.vertices[i];
    file >> v.rest_mm_x >> v.rest_mm_y >> v.mass_kg >> start[i].x >> start[i].y >> start[i].z >>
        piece[i];
  }
  for (auto &tri : mesh.triangles) {
    file >> tri.v0 >> tri.v1 >> tri.v2 >> tri.rest_area_mm2 >> tri.warp_x >> tri.warp_y;
  }
  for (auto &p : body) {
    file >> p.x >> p.y >> p.z;
  }
  for (auto &tri : body_faces) {
    file >> tri.x >> tri.y >> tri.z;
  }
  for (auto &link : links) {
    file >> link.vertex >> link.target0 >> link.target1 >> link.target_u >> link.seam_id >>
        link.rest_m >> link.stiffness_n_per_m;
  }
  ASSERT_FALSE(file.fail());
  input.mesh = &mesh;
  input.initial_position_m = start;
  input.body_position_m = body;
  input.body_triangles = body_faces;
  input.vertex_piece = piece;
  input.seam_links = links;
  input.triangle_grain = true;
  input.settings.strategy = GEO_GarmentNewtonStrategy::Projective;
  input.settings.settle_search = false;
  Vector<double3> solved;
  const auto report = GEO_garment_solve_pd(input, solved);
  ASSERT_EQ(solved.size(), nv);
  ASSERT_TRUE(finite_positions(solved));
  ASSERT_FALSE(report.cancelled);
  const char *output = std::getenv("BLENDER_GARMENT_PD_REPLAY_OUTPUT");
  if (output != nullptr) {
    std::ofstream result(output);
    ASSERT_TRUE(result.good());
    result << std::setprecision(17)
           << "{\"quality_gate\":false,\"iterations\":" << report.iterations
           << ",\"converged\":" << (report.converged ? "true" : "false")
           << ",\"motion_m\":" << report.residual << ",\"local_m\":" << report.local_residual_m
           << ",\"contact_m\":" << report.contact_residual_m << ",\"positions_m\":[";
    for (int i = 0; i < nv; i++) {
      result << (i ? "," : "") << '[' << solved[i].x << ',' << solved[i].y << ',' << solved[i].z
             << ']';
    }
    result << "]}\n";
  }
  std::cout << "PD REPLAY numerical probe only; garment quality has not been checked\n";
}

}  // namespace blender::bke::tests
