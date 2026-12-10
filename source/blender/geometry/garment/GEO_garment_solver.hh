/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The one garment solver. It is the new path chosen by the G2.4 gate:
 * a double-precision grain-frame energy, not Cloth springs and not XPBD.
 * Profiles from this phase are synthetic and uncalibrated.
 */

#pragma once

#include <cstdint>

#include "GEO_garment_material.hh"
#include "GEO_garment_mesh.hh"

#include "BLI_span.hh"
#include "BLI_vector.hh"

namespace blender::geometry {

/**
 * Which integrator #GEO_garment_solve runs.
 * Legacy and Direct minimise the same grain-frame energy. XPBD and Projective
 * read the same mesh, seams, body, and material, then use their own updates,
 * so the settled shape is not the Newton equilibrium.
 */
enum class GEO_GarmentNewtonStrategy : int8_t {
  /**
   * Finite-difference membrane Hessian; dense elimination up to a size, 80
   * Jacobi-PCG steps above it. The frozen material thresholds were measured
   * with it.
   */
  Legacy = 0,
  /**
   * Analytic membrane Hessian with each element block projected positive
   * semidefinite, a sparse LDLT factor (pivoted LU when it is indefinite), and
   * a line search that never adds an edge-triangle crossing.
   */
  Direct = 1,
  /**
   * Quasi-static XPBD. Grain strain, dihedral, and contact are garment
   * constraint sets. Positive-slack point seams use Blender distance constraints;
   * closed zero-slack seams retain vector multipliers.
   */
  XPBD = 2,
  /** Local/global projective dynamics with a constrained nodal contact solve. */
  Projective = 3,
};

struct GEO_GarmentSolveSettings {
  /** Changes the Newton regularisation. The equilibrium of the energy does not. */
  double dt_s = 0.01;
  int max_iterations = 12;
  /** Local/global iterations per fixed inertial prediction in Projective; other solvers ignore it.
   */
  int projective_local_iterations = 8;
  /** Maximum projected sweeps per contact-constrained global update. */
  int projective_contact_iterations = 64;
  /** Constraint sweeps per fixed prediction for XPBD. Multipliers reset per outer step. */
  int xpbd_constraint_iterations = 16;
  double residual_rel = 1.0e-4;
  double residual_abs = 1.0e-8;
  /**
   * After each Newton step, also try a step down the transverse gradient with
   * edges relaxed to rest length. It settles a flat sheet under a vertical load;
   * a garment on a body rarely takes it, so its energies are wasted there.
   */
  bool settle_search = true;
  GEO_GarmentNewtonStrategy strategy = GEO_GarmentNewtonStrategy::Legacy;
  /**
   * Step guards, independent of the strategy. The largest move of one vertex
   * in one Newton step, metres, 0 for none: a full step can carry cloth
   * through a thin limb, beyond the reach of the penalty.
   */
  double max_step_m = 0.0;
  /** Refuse a step that adds cloth edges through body triangles. */
  bool keep_body_crossings = false;
  /** Refuse a step that adds cloth edges through cloth triangles. */
  bool keep_cloth_crossings = false;
};

struct GEO_GarmentSolveReport {
  bool converged = false;
  int iterations = 0;
  double residual = 0.0;
  /**
   * Solver-specific contact and inner-iteration residuals, metres. Projective
   * reports projected updates and requires local convergence before rest;
   * both also check returned nodal feasibility.
   * These are not full nonlinear contact KKT residuals.
   */
  double contact_residual_m = 0.0;
  double local_residual_m = 0.0;
  double energy = 0.0;
  double warp_strain = 0.0;
  double weft_strain = 0.0;
  double shear_strain = 0.0;
  /** Max |float(x) - x| over the positions written for a display mesh. */
  double float_error_m = 0.0;
  int source = 1;
  int calibration_version = 0;
  double profile_warp = 0.0;
  double profile_bend = 0.0;
  bool uncalibrated = true;
  /** Wall time, seconds: assembling the Newton system, solving it, and line-search energies. */
  double assemble_s = 0.0;
  double linear_s = 0.0;
  double line_search_s = 0.0;
  int energy_evaluations = 0;
  /** Energies tried along the Newton direction, and along the transverse settle step. */
  int newton_trials = 0;
  int settle_trials = 0;
  /** Settle steps that lowered the energy. */
  int settle_accepted = 0;
  /** Newton systems the LDLT factor took, and those that needed the pivoted LU. */
  int ldlt_solves = 0;
  int lu_solves = 0;
  /** Of #linear_s: building the sparse matrix, ordering it, and the numeric factor. */
  double compress_s = 0.0;
  double analyze_s = 0.0;
  double factor_s = 0.0;
  /** Gradients after accepted steps, and the ease waves, outside the timers above. */
  double gradient_s = 0.0;
  double wave_s = 0.0;
  /** Stopped by #GEO_GarmentSolveInput::stop. */
  bool cancelled = false;
};

/**
 * Sew a vertex to a point on another edge.
 * The target is (1 - #target_u) * target0 + #target_u * target1.
 * A negative #target1 means the target is the single vertex #target0.
 * #rest_m is the slack of a closed seam. Zero pulls the two sides to one point.
 * Pattern rest lengths are not changed.
 */
struct GEO_GarmentSeamLink {
  int vertex = -1;
  int target0 = -1;
  int target1 = -1;
  /** Document seam this pair belongs to. 0 when the link is not tagged. */
  int seam_id = 0;
  double target_u = 0.0;
  double rest_m = 0.0;
  double stiffness_n_per_m = 0.0;
};

/** Half-space. #normal points out of the body. Vertices may not pass inside by more than
 * #thickness_m. */
struct GEO_GarmentContactPlane {
  double3 origin = double3(0.0, 0.0, 0.0);
  double3 normal = double3(0.0, 0.0, 1.0);
  double thickness_m = 0.0004;
  double friction = 0.0;
  double stiffness_n_per_m = 1.0e5;
};

/** Temporary positional support, E = k/2 * |x - target|^2. Empty after release.
 * Currently implemented by Projective only; these supports do not pin any DoF. */
struct GEO_GarmentSoftAnchor {
  int vertex = -1;
  double3 target_m = double3(0.0);
  double stiffness_n_per_m = 0.0;
};

struct GEO_GarmentSolveInput {
  const GEO_GarmentMesh *mesh = nullptr;
  GEO_GarmentMaterial material;
  double grain_rad = 0.0;
  /**
   * Take each triangle's warp direction (#GEO_GarmentMeshTriangle::warp_x and
   * #warp_y, from the piece grain) instead of #grain_rad. A joined garment has
   * one grain per piece.
   */
  bool triangle_grain = false;
  GEO_GarmentSolveSettings settings;
  Span<int> pin_xyz;
  Span<int> pin_z;
  /** Empty, or one force per vertex, in newtons. */
  Span<double3> force_n;
  bool gravity = false;
  /**
   * Acceleration of every vertex mass, metres per second squared, such as
   * gravity in the avatar's frame. A plain load: unlike #gravity it does not
   * switch to the flat-sheet transverse drape steps.
   */
  double3 accel_m_s2 = double3(0.0, 0.0, 0.0);
  /**
   * Move outer-boundary vertices by the in-plane map and pin them.
   * x' = a00 x + a01 y, y' = a10 x + a11 y. Components are dimensionless.
   * Interior vertices start on the undeformed net.
   */
  bool affine_boundary = false;
  double affine[4] = {1.0, 0.0, 0.0, 1.0};
  /** Closed-seam couplings. Empty for a single-piece material test. */
  Span<GEO_GarmentSeamLink> seam_links;
  /** Body planes. Empty when the fixture has no avatar contact. */
  Span<GEO_GarmentContactPlane> planes;
  Span<GEO_GarmentSoftAnchor> soft_anchors;
  /**
   * When set, one entry per vertex. Friction pulls toward this tangent anchor
   * while the vertex is inside a contact thickness.
   */
  Span<double3> friction_anchor_m;
  /**
   * Fixed torso. Triangle winding points out of the body.
   * Empty skips torso repulsion. The cloth rests #body_clearance_m outside
   * the skin, and then one fabric thickness beyond that.
   */
  Span<double3> body_position_m;
  Span<int3> body_triangles;
  /** Air between the skin and the cloth, metres. Cloth-cloth contact ignores it. */
  double body_clearance_m = 0.0;
  /**
   * One piece id per vertex. Empty means a single piece.
   * A different id is another cloth piece. The same id repels only from
   * triangles that do not share a vertex.
   */
  Span<int> vertex_piece;
  /**
   * Optional start positions in metres, one per vertex.
   * Empty starts on the net, or on a prescribed crease.
   * The returned positions are the energy minimum.
   */
  Span<double3> initial_position_m;
  /** When set and true, the solve stops before its next Newton step, as not converged. */
  const bool *stop = nullptr;
};

/**
 * Minimise membrane, hinge, seam, and contact energy. Positions are metres.
 * Contact repels torso triangles, another cloth piece, and self triangles that
 * share no vertex, within the fabric thickness, along the face normal.
 * On return, #r_position_m has one entry per reference vertex.
 */
GEO_GarmentSolveReport GEO_garment_solve(const GEO_GarmentSolveInput &input,
                                         Vector<double3> &r_position_m);

}  // namespace blender::geometry
