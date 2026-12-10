/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Seam coupling, contact queries, and the virtual-sample session.
 * Ease stays on the pattern. This layer does not rewrite rest lengths.
 * Reports from a synthetic profile are uncalibrated.
 */

#pragma once

#include "GEO_garment_solver.hh"

namespace blender::geometry {

constexpr char GEO_GARMENT_SOLVER_VERSION[] = "garment-new-1";

/** 0 assembly, 1 uncalibrated preview, 2 calibrated solve. Strain is never pressure. */
enum GEO_GarmentResultClass : int {
  GEO_GARMENT_RESULT_ASSEMBLY = 0,
  GEO_GARMENT_RESULT_PREVIEW = 1,
  GEO_GARMENT_RESULT_CALIBRATED = 2,
};

struct GEO_GarmentSeamChain {
  const GEO_GarmentMesh *mesh = nullptr;
  int seam_id = 1;
  /** Pattern length of this chain, in millimetres. Filled by the coupler. */
  double pattern_length_mm = 0.0;
};

struct GEO_GarmentSeamCouple {
  double designed_ease_mm = 0.0;
  double stiffness_n_per_m = 1.0e5;
  /** Largest 3D gap of a coupling after the positions are known. */
  double gap_m = 0.0;
  /** Pattern length difference. Not taken from the solved edge lengths. */
  double pattern_ease_mm = 0.0;
  Vector<GEO_GarmentSeamLink> links;
};

struct GEO_GarmentContactHit {
  /** 0 is a face hit, 1 is an edge hit. */
  int kind = 0;
  int cloth_index = -1;
  int other_index = -1;
  bool swept = false;
  bool initial = false;
};

struct GEO_GarmentContactReport {
  int face_hits = 0;
  int edge_hits = 0;
  int initial_hits = 0;
  int swept_hits = 0;
  double thickness_m = 0.0004;
  double friction = 0.0;
  /** Completion checks must not use a vertex-distance threshold. */
  bool used_vertex_distance = false;
  Vector<GEO_GarmentContactHit> hits;
};

struct GEO_GarmentBody {
  int id = 1;
  double bust_m = 0.88;
  double waist_m = 0.70;
  double hip_m = 0.92;
  double height_m = 1.65;
  int pose = 0;
};

struct GEO_GarmentWornMeasure {
  double neck_m = 0.0;
  double bust_m = 0.0;
  double length_m = 0.0;
  double sleeve_m = 0.0;
  /** Copied from the seam relation. Pose changes must not rewrite it. */
  double pattern_ease_m = 0.0;
};

struct GEO_GarmentFingerprint {
  int pattern_revision = 0;
  int mesh_vertex_count = 0;
  int material_version = 0;
  int seam_id = 0;
  double designed_ease_mm = 0.0;
  int body_id = 0;
  int unit_mm = 1;
  double dt_s = 0.01;
  int iterations = 0;
  uint64_t hash = 0;
};

struct GEO_GarmentSampleReport {
  int result_class = GEO_GARMENT_RESULT_PREVIEW;
  bool uncalibrated = true;
  bool converged = false;
  bool expired = false;
  bool strain_is_pressure = false;
  double warp_strain = 0.0;
  double weft_strain = 0.0;
  double shear_strain = 0.0;
  double seam_error_m = 0.0;
  int contact_count = 0;
  GEO_GarmentFingerprint fingerprint;
};

struct GEO_GarmentSession {
  uint64_t document_hash = 0;
  uint64_t paused_hash = 0;
  bool paused = false;
  int pose = 0;
  Vector<double3> positions_m;
  Vector<double3> paused_positions_m;
};

uint64_t GEO_garment_document_hash(int revision,
                                   int document_id,
                                   int piece_count,
                                   double designed_ease_mm,
                                   int calibration_version);

/** Pair seam samples by each side's own arc-length fraction. Notches with the same id are knots. */
bool GEO_garment_seam_couple(const GEO_GarmentSeamChain &side_a,
                             const GEO_GarmentSeamChain &side_b,
                             int index_offset_b,
                             GEO_GarmentSeamCouple &r_couple);

double GEO_garment_seam_gap(const Span<double3> position_m, const Span<GEO_GarmentSeamLink> links);

/**
 * Copy #mesh_a then #mesh_b into one mesh. Rest coordinates are unchanged.
 * #origin_b_m is added to the initial 3D position of the second piece only.
 */
bool GEO_garment_mesh_join(const GEO_GarmentMesh &mesh_a,
                           const GEO_GarmentMesh &mesh_b,
                           const double3 &origin_b_m,
                           GEO_GarmentMesh &r_mesh,
                           Vector<double3> &r_position_m);

bool GEO_garment_friction_sticks(double normal_force_n, double tangent_force_n, double friction);

void GEO_garment_contact_query(const Span<double3> cloth_position_m,
                               const Span<int3> cloth_triangles,
                               const Span<double3> body_position_m,
                               const Span<int3> body_triangles,
                               double thickness_m,
                               double friction,
                               bool initial,
                               GEO_GarmentContactReport &r_report);

/**
 * Discrete samples of a moving edge. Used only after the end state has no hit,
 * which is the fixture that shows a discrete query can miss a crossing.
 */
void GEO_garment_contact_swept(const double3 &edge_a0,
                               const double3 &edge_b0,
                               const double3 &edge_a1,
                               const double3 &edge_b1,
                               const double3 &tri0,
                               const double3 &tri1,
                               const double3 &tri2,
                               GEO_GarmentContactReport &r_report);

void GEO_garment_session_pause(GEO_GarmentSession &session);
void GEO_garment_session_cancel(GEO_GarmentSession &session);

bool GEO_garment_drag(const GEO_GarmentMesh &mesh,
                      const GEO_GarmentMaterial &material,
                      GEO_GarmentSolveSettings settings,
                      int vertex,
                      const double3 &delta_m,
                      Vector<double3> &positions_m,
                      GEO_GarmentSolveReport &r_report);

GEO_GarmentWornMeasure GEO_garment_worn_measure(const double3 &neck_a,
                                                const double3 &neck_b,
                                                const double3 &bust_a,
                                                const double3 &bust_b,
                                                const double3 &hem,
                                                const double3 &shoulder,
                                                const double3 &cuff,
                                                double pattern_ease_m);

void GEO_garment_sample_report(const GEO_GarmentSolveReport &solve,
                               const GEO_GarmentContactReport &contact,
                               double seam_error_m,
                               const GEO_GarmentFingerprint &fingerprint,
                               int current_revision,
                               GEO_GarmentSampleReport &r_report);

}  // namespace blender::geometry
