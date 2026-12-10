/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once
#include "BLI_math_vector_c.hh"
#include "GEO_sheet_match.hh"

namespace blender::surface_match {
struct CenterCap {
  Vector<Vec3> pos;
  Vector<Vec3> into;
  Vector<Vec3> row2;
  /* Order and clamped knots (normalized to 0-1) of the source row. Zero when the
   * points are read as one Bezier span of their count. */
  int order = 0;
  Vector<float> knots;
  /* A face edge kept as its own boundary, not a blend end. */
  bool edge_span = false;
};

bool exact_rows_surface(const Nurb *nu);

bool exact_edge_jet(Object *ob, const Nurb *nu, const int side, const float t, EdgeSample &s);

bool attach_domain_trim(Nurb *nu, const char **r_err);

Nurb *build_match(Object *ob_a,
                  Nurb *nu_a,
                  const int side_a_in,
                  Object *ob_b,
                  Nurb *nu_b,
                  const int side_b_in,
                  const int continuity,
                  const float tangent_scale,
                  const bool user_flip,
                  const float range_start,
                  const float range_end,
                  const bool preserve_opposite,
                  const bool geometric,
                  const char **note,
                  const char **r_err,
                  const TrimChain *boundary_a = nullptr,
                  const TrimChain *boundary_b = nullptr);

Nurb *build_blend(Object *ob_a,
                  Nurb *nu_a,
                  const int side_a_in,
                  Object *ob_b,
                  Nurb *nu_b,
                  const int side_b_in,
                  const int cont_a,
                  const int cont_b,
                  const int resolution,
                  const float tangent_scale,
                  const bool user_flip,
                  const char **note,
                  const char **r_err,
                  const int spans = 1,
                  const float bulge = 0.0f,
                  const float bias = 0.0f,
                  const TrimChain *boundary_a = nullptr,
                  const TrimChain *boundary_b = nullptr);

Nurb *build_corner(Object *obs[3],
                   Nurb *nus[3],
                   const int sides_in[3],
                   const int continuity,
                   const float tangent_scale,
                   const char **note,
                   const char **r_err,
                   const TrimChain *const *boundaries = nullptr);

bool fill_cap(Object *ob,
              const Nurb *nu,
              const int v_bound,
              const int v_in,
              const int v_in2,
              CenterCap &cap);

Nurb *build_center_surface(CenterCap caps[4][2],
                           const int continuity,
                           const int cross_order,
                           const float tangent_scale,
                           float &r_gap,
                           const char **r_err);

bool build_hex_centers(CenterCap caps[6][2],
                       const int continuity,
                       const int cross_order,
                       const float tangent_scale,
                       Nurb **r_a,
                       Nurb **r_b,
                       float &r_gap,
                       const char **r_err);

bool unify_cap_counts(CenterCap caps[][2], const int nsurf, const char **r_err);

bool build_oct_centers(CenterCap caps[8][2],
                       const int continuity,
                       const int cross_order,
                       const float tangent_scale,
                       Nurb **r_a,
                       Nurb **r_b,
                       Nurb **r_c,
                       float &r_gap,
                       const char **r_err);
}  // namespace blender::surface_match
