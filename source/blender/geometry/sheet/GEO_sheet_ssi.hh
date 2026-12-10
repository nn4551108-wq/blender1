/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * What editcurve_ssi.cc uses of sheet_ssi.cc: its types, and its functions, which are
 * documented where they are defined.
 */

#include <string>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

#include "GEO_sheet.hh"

using blender::Vector;

namespace blender {

struct Surf {
  Object *ob;
  Nurb *nu;
  float mat[4][4];
  float umin, umax, vmin, vmax;
};

void surf_init(Surf &s, Object *ob, Nurb *nu);
/** Preserve local carrier evaluation, including arbitrary affine input transforms. */
void surf_init(Surf &s, Nurb *nu, const float4x4 &to_world);

bool surf_eval(const Surf &s, float u, float v, float co[3], float Su[3], float Sv[3], float n[3]);

bool project_uv(const Surf &s,
                const float p[3],
                float &u,
                float &v,
                bool global,
                float tol,
                int max_iter = 25);

/* Closest-point projection used to hunt for a crossing. Unlike project_uv it
 * keeps the foot even when the point is not already on the surface. */
bool project_closest(const Surf &s, const float p[3], float &u, float &v, bool global);

float scene_tol(Object *ob_a, Nurb *nu_a, Object *ob_b, Nurb *nu_b);
float scene_tol(const Surf &a, const Surf &b);

bool ed_surf_ssi_trace(const Surf &a, const Surf &b, EdSSIResult *result, const char **r_err);

bool normals_transverse(const float na[3], const float nb[3]);

struct Hit {
  float co[3];
  float ua, va, ub, vb;
  float na[3], nb[3];
};

/* Newton onto the intersection of both surfaces, at the station of `guess`
 * along the curve: project onto each surface, then move to the point of both
 * tangent planes on the plane through `guess` normal to the crossing. The march
 * accepts a single alternating projection a few `tol` off; this converges. */
bool ssi_refine(const Surf &a, const Surf &b, const float guess[3], float tol, Hit &h);

}  // namespace blender
