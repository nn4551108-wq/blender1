/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * What editcurve_patch.cc uses of sheet_patch_fill.cc: its types, and its functions, which are
 * documented where they are defined.
 */

#include <string>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

#include "GEO_sheet.hh"

namespace blender {

struct PatchSrc {
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  bool curve = false;
  int continuity = 0;
};

struct PatchChoice {
  int src = 0;
  int side = 0;
  bool flip = false;
};

struct PatchPoint {
  float v[3];
};

struct PatchStats {
  float zebra = 0.0f;
  float zebra_coons = 0.0f;
  bool have_zebra = false;
  float g0 = 0.0f;
  float g1 = 0.0f;
  float point_error = 0.0f;
  int trim_edges = 0;
  int free_arcs = 0;
  Vector<float> conflicts;
};

struct PatchNotes {
  bool curve_g0 = false;
  bool bridged = false;
  bool raised = false;
  bool no_free = false;
  bool singular = false;
};

bool sample_raw(
    const PatchSrc &src, const int side, const float t, float p[3], float d1[3], float d2[3]);

struct PatchCand {
  int side = 0;
  bool flip = false;
  float a[3];
  float b[3];
};

/** Project every result patch to the plane defined by the selected boundaries. */
bool sheet_patch_project_planar(Nurb *nurbs, const PatchSrc *sources, int count, const char **r_error);

void source_centroid(const PatchSrc &src, float c[3]);

double energy_coeff(const double *Gu0,
                    const double *Gu1,
                    const double *Gu2,
                    const double *Gv0,
                    const double *Gv1,
                    const double *Gv2,
                    const int nu,
                    const int nv,
                    const int i,
                    const int j,
                    const int k,
                    const int l);

void free_nurb_chain(Nurb *nu);

/** \} */

/**
 * Sources and side choices made by the caller (a sheet hole whose four edges are whole sides of
 * its faces): they stand for the selection, and each edge is the side the caller names.
 */
struct PatchGiven {
  PatchSrc src[4];
  PatchChoice choice[4];
  float gap = 0.0f;
};

/**
 * The patch over the sources `src` (`nsrc` of them): the sides given (#PatchGiven) when there
 * are, else the curves and surfaces the user picked. Reads no context.
 */
Nurb *build_patch_fill_sources(PatchSrc src[16],
                               const int nsrc,
                               const int degree_in,
                               const int points_u_in,
                               const int points_v_in,
                               const int continuity_in[16],
                               const float tangent_scale,
                               const float tension,
                               const int uv_flow,
                               const float tol_g0,
                               const float tol_g1,
                               const bool quad_corners,
                               const Vector<PatchPoint> &points,
                               const int energy_mode,
                               PatchNotes &notes,
                               PatchStats &stats,
                               const char **r_err,
                               const PatchGiven *given,
                               const bool one_trimmed);

}  // namespace blender
