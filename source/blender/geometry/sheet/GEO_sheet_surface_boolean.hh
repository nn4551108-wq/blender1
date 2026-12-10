/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */
#pragma once
#include "BLI_vector.hh"
#include "DNA_curve_types.h"
namespace blender::surface_boolean {
void boolean_clear_trims(Nurb *nu);
/** Attach the same two-stage fitted UV loop used by legacy Curve On Surface and trim commit. */
bool attach_trim(Nurb *nu, const float *xy, int count, int type);
float uv_polygon_area(const float *xy, int n);
bool boolean_uv_loop(Nurb *nu,
                     const Vector<float> &uv,
                     bool closed,
                     float **r_xy,
                     int *r_count,
                     const char **r_err);
int seam_shift(const Nurb *nu, const Vector<float> &uv, const int dir);
void shift_uv(Vector<float> &uv, const int dir, const int k, const int n);
void rotate_cyclic_rows(Nurb *nu, const int dir, const int k);
bool build(Object *a,
           Nurb *nu_a,
           Object *b,
           Nurb *nu_b,
           int operation,
           Vector<Nurb *> &parts,
           const char **r_error);
}  // namespace blender::surface_boolean
