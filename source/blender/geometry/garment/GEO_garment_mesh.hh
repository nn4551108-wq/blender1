/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Reference mesh of a pattern piece. Rest lengths, areas, and the grain frame
 * come from the 2D net. A rigid table placement is not an input.
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

namespace blender::geometry {

struct GEO_GarmentNotchMark {
  int loop_index = 0;
  /** Arc-length fraction along that loop, in [0, 1]. */
  double loop_param = 0.0;
  int notch_id = 0;
};

struct GEO_GarmentSeamMark {
  int loop_index = 0;
  double param_start = 0.0;
  double param_end = 1.0;
  int seam_id = 0;
};

struct GEO_GarmentMeshVertex {
  double rest_mm_x = 0.0;
  double rest_mm_y = 0.0;
  /** -1 is interior. 0 is the outer loop. Positive values are holes. */
  int loop_index = -1;
  double boundary_param = -1.0;
  int seam_id = 0;
  double seam_param = -1.0;
  int notch_id = 0;
  double mass_kg = 0.0;
};

struct GEO_GarmentMeshEdge {
  int v0 = 0;
  int v1 = 0;
  double rest_length_mm = 0.0;
  bool boundary = false;
  bool constraint = false;
  bool crease = false;
  double crease_rest_rad = 0.0;
};

struct GEO_GarmentMeshTriangle {
  int v0 = 0;
  int v1 = 0;
  int v2 = 0;
  double rest_area_mm2 = 0.0;
  double warp_x = 1.0;
  double warp_y = 0.0;
};

struct GEO_GarmentMesh {
  Vector<GEO_GarmentMeshVertex> vertices;
  Vector<GEO_GarmentMeshEdge> edges;
  Vector<GEO_GarmentMeshTriangle> triangles;
  double net_area_mm2 = 0.0;
  double triangle_area_mm2 = 0.0;
  double grain_angle_deg = 0.0;
  double total_mass_kg = 0.0;
};

struct GEO_GarmentMeshBuild {
  Span<double2> outer_mm;
  Span<int> hole_offsets;
  Span<double2> hole_points_mm;
  Span<int> internal_offsets;
  Span<double2> internal_points_mm;
  /** One entry per internal line. Nonzero marks a prescribed crease. */
  Span<int> internal_crease;
  double crease_rest_rad = 0.0;
  double grain_angle_deg = 0.0;
  double target_edge_mm = 10.0;
  double areal_density_kg_m2 = 0.0;
  Span<GEO_GarmentNotchMark> notches;
  Span<GEO_GarmentSeamMark> seams;
};

bool GEO_garment_mesh_build(const GEO_GarmentMeshBuild &request, GEO_GarmentMesh &r_mesh);

/**
 * Regular rectangle in the net plane, split into triangles on one diagonal.
 * #nx and #ny are quad counts. Rest data does not depend on a placement.
 */
bool GEO_garment_mesh_grid(double width_mm,
                           double height_mm,
                           int nx,
                           int ny,
                           double grain_angle_deg,
                           double areal_density_kg_m2,
                           GEO_GarmentMesh &r_mesh);

/** Vertical edges whose rest x is within #tol_mm of #x_mm become a prescribed crease. */
void GEO_garment_mesh_crease_at_x(GEO_GarmentMesh &mesh,
                                  double x_mm,
                                  double rest_rad,
                                  double tol_mm);

}  // namespace blender::geometry
