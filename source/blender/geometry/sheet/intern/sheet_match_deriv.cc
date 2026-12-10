/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Third-order NURBS surface derivatives for the match and blend constructors: the float instance
 * of #bke::nurbs_deriv::eval_surface, which keeps the bits these constructors always read.
 * #BKE_nurb_eval_surface stops at order 2 and passes `order` where its basis expects the degree,
 * so these jets are not the same series as that one.
 */

#include <cstring>

#include "BLI_math_vector_c.hh"

#include "DNA_curve_types.h"

#include "BKE_nurbs_deriv.hh"

#include "GEO_sheet.hh"

namespace blender {

bool ED_nurb_curve_basis(const float u, const int npts, const int order, const float *knots, float *basis)
{
  return bke::nurbs_deriv::curve_basis<float>(u, npts, order, knots, basis);
}

bool ED_nurb_eval_surface_d3(const Nurb *nu, const float u, const float v, EdNurbDeriv3 *out)
{
  if (out == nullptr) {
    return false;
  }
  memset(out, 0, sizeof(*out));
  bke::nurbs_deriv::Deriv3<float> d;
  if (!bke::nurbs_deriv::eval_surface<float>(nu, u, v, d, true)) {
    return false;
  }
  copy_v3_v3(out->point, d.point);
  copy_v3_v3(out->du, d.du);
  copy_v3_v3(out->dv, d.dv);
  copy_v3_v3(out->duu, d.duu);
  copy_v3_v3(out->duv, d.duv);
  copy_v3_v3(out->dvv, d.dvv);
  copy_v3_v3(out->duuu, d.duuu);
  copy_v3_v3(out->duuv, d.duuv);
  copy_v3_v3(out->duvv, d.duvv);
  copy_v3_v3(out->dvvv, d.dvvv);
  return true;
}

}  // namespace blender
