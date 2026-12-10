/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Carry a solved shape from one reference mesh of the pieces to another, by
 * pattern coordinates. The fine level starts from the coarse result this way:
 * the seams are already closed and only finishing iterations remain.
 */

#include <algorithm>
#include <cmath>
#include <limits>

#include "BLI_map.hh"

#include "GEO_garment_mesh.hh"

#include "garment_intern.hh"

namespace blender {

/** Barycentric weights of #p in the 2D triangle a, b, c. False for a degenerate triangle. */
static bool garment_bary2(
    const double2 &p, const double2 &a, const double2 &b, const double2 &c, double3 &r_weights)
{
  const double2 ab = b - a;
  const double2 ac = c - a;
  const double det = ab.x * ac.y - ab.y * ac.x;
  if (!(std::abs(det) > 1.0e-12)) {
    return false;
  }
  const double2 ap = p - a;
  const double u = (ap.x * ac.y - ap.y * ac.x) / det;
  const double v = (ab.x * ap.y - ab.y * ap.x) / det;
  r_weights = double3(1.0 - u - v, u, v);
  return true;
}

void garment_carry_positions(const geometry::GEO_GarmentMesh &from_mesh,
                             const Span<int> from_piece,
                             const Span<double3> from_m,
                             const geometry::GEO_GarmentMesh &to_mesh,
                             const Span<int> to_piece,
                             MutableSpan<double3> r_to_m)
{
  auto rest_of = [](const geometry::GEO_GarmentMesh &mesh, const int i) {
    return double2(mesh.vertices[i].rest_mm_x, mesh.vertices[i].rest_mm_y);
  };
  /* Coarse triangles of each piece. */
  Map<int, Vector<int>> piece_tris;
  for (const int t : from_mesh.triangles.index_range()) {
    const geometry::GEO_GarmentMeshTriangle &tri = from_mesh.triangles[t];
    piece_tris.lookup_or_add_default(from_piece[tri.v0]).append(t);
  }
  for (const int i : to_mesh.vertices.index_range()) {
    const Vector<int> *tris = piece_tris.lookup_ptr(to_piece[i]);
    if (tris == nullptr) {
      continue;
    }
    const double2 p = rest_of(to_mesh, i);
    /* The triangle that holds the point, or failing that the one it is least outside of.
     * A fine vertex on a curved edge lies outside the coarse chords and extrapolates. */
    int best = -1;
    double best_inside = -std::numeric_limits<double>::infinity();
    double3 best_weights(0.0);
    for (const int t : *tris) {
      const geometry::GEO_GarmentMeshTriangle &tri = from_mesh.triangles[t];
      double3 weights;
      if (!garment_bary2(p,
                         rest_of(from_mesh, tri.v0),
                         rest_of(from_mesh, tri.v1),
                         rest_of(from_mesh, tri.v2),
                         weights))
      {
        continue;
      }
      const double inside = std::min({weights.x, weights.y, weights.z});
      if (inside > best_inside) {
        best_inside = inside;
        best = t;
        best_weights = weights;
        if (inside >= 0.0) {
          break;
        }
      }
    }
    if (best < 0) {
      continue;
    }
    const geometry::GEO_GarmentMeshTriangle &tri = from_mesh.triangles[best];
    r_to_m[i] = from_m[tri.v0] * best_weights.x + from_m[tri.v1] * best_weights.y +
                from_m[tri.v2] * best_weights.z;
  }
}

}  // namespace blender
