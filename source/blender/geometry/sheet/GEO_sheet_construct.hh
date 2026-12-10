/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** Numeric curve-to-surface constructors shared by operators, replay and Geometry Nodes. */
#include "GEO_sheet_sketch_feature.hh"

namespace blender::surface_construct {
bool surf_eval_01(const Nurb *nu, float un, float vn, float co[3], float du[3], float dv[3]);

SkinRow row_from_nurb(const Nurb *nu);

bool align_curves(const Vector<Nurb *> &src, Vector<SkinRow> &rows, const char **r_err);

Nurb *duplicate_as_nurbs(const Nurb *src);

Nurb *build_sweep(const Nurb *rail, const Nurb *section, bool rotate, const char **r_err);

Nurb *build_birail(const Vector<Nurb *> &rails_in,
                   const Vector<Nurb *> &sections,
                   const char **r_err);

Nurb *try_trirail_coons(const Vector<Nurb *> &curves, const char **r_err);

Nurb *build_trirail_columns(const Vector<Nurb *> &curves, const char **r_err);

Nurb *boundary_curve_from_surface(const Nurb *surf);

Nurb *build_revolve(const Nurb *sec,
                    const float center[3],
                    const float axis_in[3],
                    float angle,
                    const char **r_err);

bool elevate_u(Nurb *nu, const char **r_err);

bool elevate_v(Nurb *nu, const char **r_err);

bool insert_direction(Nurb *nu, bool u_dir, float t01, const char **r_err);

void replace_geometry(Nurb *dst, Nurb *src);

bool rebuild_surface(Nurb *nu,
                     int pntsu,
                     int pntsv,
                     short orderu,
                     short orderv,
                     const char **r_err,
                     const bool bezier = false);

bool refit_surface(Nurb *nu, short orderu, short orderv, float tol);

bool smooth_interior(Nurb *nu, float factor, int repeat);

bool offset_surface(Nurb *nu, float distance, const char **r_err);

bool build_prism(const Nurb *section,
                 const float direction[3],
                 Vector<Nurb *> &parts,
                 int &r_walls,
                 const char **r_error);

Nurb *build_loft(const Vector<Nurb *> &profiles,
                 const Vector<Nurb *> &guides,
                 int clamp,
                 int clamp_end,
                 float tangent_scale,
                 const char **r_error);
Nurb *build_extrude(const Nurb *section, const float direction[3], const char **r_error);

}  // namespace blender::surface_construct
