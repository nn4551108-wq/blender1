/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <cmath>
#include <string>

#include "DNA_ID.h"
#include "DNA_curve_types.h"
#include "DNA_object_types.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"
#include "BLI_utildefines.hh"

#include "BKE_curve.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_quality.hh"

namespace blender::bke::nurbs_quality {

/** Knots closer than this fraction of the domain are one knot. */
constexpr float knot_eps = 1.0e-5f;

static bool direction_report(const float *knots,
                             const int points,
                             const int order,
                             const bool cyclic,
                             KnotDirection &r_dir)
{
  r_dir = KnotDirection();
  if (knots == nullptr || order < 2 || points < order) {
    return false;
  }
  const int p = order - 1;
  /* Basis functions in this direction; a cyclic direction wraps `p` control points. */
  const int n = points + (cyclic ? p : 0);
  const float lo = knots[p];
  const float hi = knots[n];
  const float span = hi - lo;
  if (!(span > 0.0f) || !std::isfinite(span)) {
    return false;
  }
  r_dir.degree = p;
  r_dir.points = points;
  r_dir.cyclic = cyclic;
  r_dir.spans = 1;
  const float eps = span * knot_eps;
  int i = p + 1;
  while (i < n) {
    const float k = knots[i];
    if (k <= lo + eps || k >= hi - eps) {
      i++;
      continue;
    }
    int m = 1;
    while (i + m < n && std::fabs(knots[i + m] - k) <= eps) {
      m++;
    }
    r_dir.interior++;
    r_dir.spans++;
    r_dir.max_multiplicity = std::max(r_dir.max_multiplicity, m);
    r_dir.min_c = std::min(r_dir.min_c, std::max(p - m, -1));
    i += m;
  }
  return true;
}

bool knot_report(const Nurb *nu, KnotReport &r_report)
{
  r_report = KnotReport();
  if (nu == nullptr || nu->type != CU_NURBS || nu->bp == nullptr || nu->pntsu < 2 ||
      nu->pntsv < 2 || nu->orderu < 2 || nu->orderv < 2 || nu->orderu > NURBS_MAX_ORDER ||
      nu->orderv > NURBS_MAX_ORDER)
  {
    return false;
  }
  if (!direction_report(nu->knotsu,
                        nu->pntsu,
                        nu->orderu,
                        (nu->flagu & CU_NURB_CYCLIC) != 0,
                        r_report.u) ||
      !direction_report(nu->knotsv,
                        nu->pntsv,
                        nu->orderv,
                        (nu->flagv & CU_NURB_CYCLIC) != 0,
                        r_report.v))
  {
    r_report = KnotReport();
    return false;
  }
  const int count = nu->pntsu * nu->pntsv;
  const float w0 = nu->bp[0].vec[3];
  for (int i = 1; i < count; i++) {
    if (std::fabs(nu->bp[i].vec[3] - w0) > 1.0e-6f * std::max(std::fabs(w0), 1.0f)) {
      r_report.rational = true;
      break;
    }
  }
  r_report.valid = true;
  return true;
}

int role_required(const int role)
{
  switch (role) {
    case CU_SURF_ROLE_MAIN:
    case CU_SURF_ROLE_BLEND:
      return 2;
    case CU_SURF_ROLE_HIGHLIGHT:
      return 3;
    case CU_SURF_ROLE_FILLET:
      return 1;
    case CU_SURF_ROLE_FLANGE:
      return 0;
    default:
      return -1;
  }
}

const char *role_name(const int role)
{
  switch (role) {
    case CU_SURF_ROLE_MAIN:
      return "Main";
    case CU_SURF_ROLE_BLEND:
      return "Blend";
    case CU_SURF_ROLE_HIGHLIGHT:
      return "Highlight";
    case CU_SURF_ROLE_FILLET:
      return "Fillet";
    case CU_SURF_ROLE_FLANGE:
      return "Flange";
    default:
      return "Unset";
  }
}

float role_ref_length(const int role)
{
  switch (role) {
    case CU_SURF_ROLE_MAIN:
    case CU_SURF_ROLE_BLEND:
      return 100.0f;
    case CU_SURF_ROLE_HIGHLIGHT:
      return 30.0f;
    default:
      return 0.0f;
  }
}

Quality evaluate(const Nurb *nu, const int role, const bool exact)
{
  Quality q;
  q.role = role;
  q.required = role_required(role);
  q.exact = exact;
  if (!knot_report(nu, q.knots)) {
    return q;
  }
  if (q.required >= 0 && !exact && q.knots.min_c() < q.required) {
    q.status = Status::Fail;
  }
  else if (q.knots.has_interior_knots() && !exact) {
    q.status = Status::Warning;
  }
  return q;
}

static void describe_direction(std::string &out, const char axis, const KnotDirection &d)
{
  char buf[96];
  if (d.spans <= 1) {
    BLI_snprintf(buf, sizeof(buf), "%c: %d points, degree %d, 1 span", axis, d.points, d.degree);
  }
  else {
    BLI_snprintf(buf,
                 sizeof(buf),
                 "%c: %d points, degree %d, %d spans, C%d at the knots",
                 axis,
                 d.points,
                 d.degree,
                 d.spans,
                 d.min_c);
  }
  out += buf;
}

void describe(const Quality &q, char *dst, const size_t dst_maxncpy)
{
  if (!q.knots.valid) {
    BLI_strncpy(dst, "not a usable NURBS surface", dst_maxncpy);
    return;
  }
  std::string out;
  describe_direction(out, 'U', q.knots.u);
  out += "; ";
  describe_direction(out, 'V', q.knots.v);
  if (q.knots.single_segment()) {
    out += q.knots.rational ? "; single segment, rational" : "; single segment";
  }
  else if (q.knots.has_interior_knots()) {
    out += "; interior knots";
  }
  if (q.exact) {
    out += "; analytic, knots are its representation";
  }
  char buf[96];
  if (q.required >= 0) {
    BLI_snprintf(buf, sizeof(buf), "; role %s (G%d)", role_name(q.role), q.required);
    out += buf;
  }
  else {
    out += "; no role";
  }
  switch (q.status) {
    case Status::Ok:
      out += ": OK";
      break;
    case Status::Warning:
      out += ": warning";
      break;
    case Status::Fail:
      BLI_snprintf(buf, sizeof(buf), ": FAIL, C%d is less than G%d", q.knots.min_c(), q.required);
      out += buf;
      break;
  }
  BLI_strncpy(dst, out.c_str(), dst_maxncpy);
}

static bool surface_object(const Object *ob)
{
  return ob != nullptr && ob->data != nullptr && ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY);
}

bool surface_is_exact(const Curve *cu, const int nu_index)
{
  if (cu == nullptr) {
    return false;
  }
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index != nu_index || face.carrier_id == 0) {
      continue;
    }
    for (const CurveSheetCarrier &carrier : cu->sheet_carriers) {
      if (carrier.carrier_id == face.carrier_id) {
        return ELEM(carrier.kind,
                    CU_SHEET_CARRIER_PLANE,
                    CU_SHEET_CARRIER_CYLINDER,
                    CU_SHEET_CARRIER_CONE,
                    CU_SHEET_CARRIER_SPHERE,
                    CU_SHEET_CARRIER_TORUS);
      }
    }
  }
  return false;
}

/** The step of \a ob that made surface \a nu_index, the newest with a role when \a with_role. */
static CurveHistStep *owning_step(const Main *bmain,
                                  const Object *ob,
                                  const int nu_index,
                                  const bool with_role)
{
  CurveHistStep *best = nullptr;
  if (bmain == nullptr) {
    return nullptr;
  }
  for (Curve &holder : const_cast<Main *>(bmain)->curves) {
    for (CurveHistStep &step : holder.hist_steps) {
      if (step.out_surf != ob || step.out_nu_index != nu_index) {
        continue;
      }
      if (with_role && step.out_role == CU_SURF_ROLE_UNSET) {
        continue;
      }
      if (best == nullptr || step.step_id >= best->step_id) {
        best = &step;
      }
    }
  }
  return best;
}

int role_get(const Main *bmain, const Object *ob, const int nu_index)
{
  if (!surface_object(ob)) {
    return CU_SURF_ROLE_UNSET;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index && face.role != CU_SURF_ROLE_UNSET) {
      return face.role;
    }
  }
  if (const CurveHistStep *step = owning_step(bmain, ob, nu_index, true)) {
    return step->out_role;
  }
  return cu->surf_role;
}

bool role_set(Main *bmain, Object *ob, const int nu_index, const int role)
{
  if (!surface_object(ob) || role < CU_SURF_ROLE_UNSET || role > CU_SURF_ROLE_FLANGE) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (nu_index < 0 || nu_index >= BLI_listbase_count(&cu->nurb)) {
    return false;
  }
  bool has_face = false;
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index) {
      face.role = char(role);
      has_face = true;
    }
  }
  if (CurveHistStep *step = owning_step(bmain, ob, nu_index, false)) {
    step->out_role = char(role);
  }
  if (!has_face) {
    cu->surf_role = char(role);
  }
  return true;
}

}  // namespace blender::bke::nurbs_quality
