/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"
#include "DNA_curve_types.h"
namespace blender::surface_trim {
struct UV2 {
  float x, y;
};
Vector<float> curve_sample_params(const Nurb *nu, int per_span);
Vector<float3> curve_eval_points(const Nurb *nu, const Span<float> params);
void uv_curve_samples(const Nurb *nu, Vector<float3> &pts);
bool uv_all_corners(const Span<float3> pts, const bool cyclic);
Nurb *fit_uv_curve(const Span<float3> pts, const bool cyclic);
Nurb *uv_curve_nurb(const Span<float3> pts, const bool cyclic, const short resolu);
float uv_area(const Vector<UV2> &p);
void uv_orient_ccw(Vector<UV2> &p);
bool uv_inside(const Vector<UV2> &p, float x, float y);
Nurb *uv_loop_nurb(const Vector<UV2> &pts, short resolu);
bool sample_trim_uv(const NurbTrim *nt, Vector<UV2> &pts);
NurbTrim *exterior_trim(Nurb *nu);
Vector<UV2> uv_from_xy(const float *uv_xy, int count);
void square_boundary(Vector<UV2> &b);
void boundary_of(Nurb *nu, Vector<UV2> &b);
bool nearest_boundary(
    const Vector<UV2> &boundary, float x, float y, int &edge, float &t, UV2 &hit);
void walk_boundary(const Vector<UV2> &boundary,
                   int edge_a,
                   float /*ta*/,
                   int edge_b,
                   float tb,
                   bool forward,
                   Vector<UV2> &out);
bool kept_loop(Nurb *nu,
               const float *open_xy,
               int count,
               const float test_uv[2],
               bool keep_containing,
               bool domain_boundary,
               float **r_xy,
               int *r_count,
               const char **r_err);
}  // namespace blender::surface_trim
