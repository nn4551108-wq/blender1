/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * Integrators beside the Newton energy. Both take #GEO_GarmentSolveInput and
 * return one position per vertex, so the init / coarse / fine schedule can
 * call them through #GEO_garment_solve without a second pipeline.
 *
 * XPBD constraint sets and the projective iteration live in their own
 * translation units. Legacy and Direct stay in the Newton solver.
 */

#include "GEO_garment_solver.hh"

namespace blender::geometry {

GEO_GarmentSolveReport GEO_garment_solve_xpbd(const GEO_GarmentSolveInput &input,
                                              Vector<double3> &r_position_m);

GEO_GarmentSolveReport GEO_garment_solve_pd(const GEO_GarmentSolveInput &input,
                                            Vector<double3> &r_position_m);

}  // namespace blender::geometry
