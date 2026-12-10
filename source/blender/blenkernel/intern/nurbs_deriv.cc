/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * The float instance keeps the exact sequence of operations the editors' evaluator had, so the
 * match and blend constructors read the same bits as before; with `legacy_cyclic` that holds on
 * cyclic directions too, which otherwise span their whole domain where the old evaluator
 * stopped `p` spans short of it and extended the last one there.
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <type_traits>

#include "DNA_curve_types.h"

#include "BKE_curve.hh"
#include "BKE_nurbs_deriv.hh"

namespace blender::bke::nurbs_deriv {

/** The smallest knot difference a basis function may divide by. */
template<typename T> static constexpr T tiny()
{
  if constexpr (std::is_same_v<T, float>) {
    return 1.0e-12f;
  }
  else {
    return T(1.0e-12);
  }
}

template<typename T> static int find_span(const int n, const int degree, const T u, const float *U)
{
  if (u >= U[n + 1]) {
    return n;
  }
  if (u <= U[degree]) {
    return degree;
  }
  int low = degree;
  int high = n + 1;
  int mid = (low + high) / 2;
  while (u < U[mid] || u >= U[mid + 1]) {
    if (u < U[mid]) {
      high = mid;
    }
    else {
      low = mid;
    }
    mid = (low + high) / 2;
    if (mid <= low || mid >= high) {
      break;
    }
  }
  return mid;
}

/**
 * `ders[k][j]` is the k-th derivative of the local basis function j, j = 0..degree.
 * Returns false when a knot difference vanishes.
 */
template<typename T>
static bool basis_derivs(const int span,
                         const T u,
                         const int degree,
                         int nd,
                         const float *U,
                         T ders[4][NURBS_MAX_ORDER])
{
  if (degree < 1 || degree >= NURBS_MAX_ORDER || nd < 0 || U == nullptr) {
    return false;
  }
  nd = std::min(nd, degree);
  nd = std::min(nd, 3);

  T ndu[NURBS_MAX_ORDER][NURBS_MAX_ORDER];
  T left[NURBS_MAX_ORDER];
  T right[NURBS_MAX_ORDER];
  T a[2][NURBS_MAX_ORDER];
  memset(ndu, 0, sizeof(ndu));
  memset(ders, 0, sizeof(T) * 4 * NURBS_MAX_ORDER);
  memset(a, 0, sizeof(a));

  ndu[0][0] = T(1);
  for (int j = 1; j <= degree; j++) {
    left[j] = u - U[span + 1 - j];
    right[j] = U[span + j] - u;
    T saved = T(0);
    for (int r = 0; r < j; r++) {
      ndu[j][r] = right[r + 1] + left[j - r];
      if (std::abs(ndu[j][r]) < tiny<T>()) {
        return false;
      }
      const T temp = ndu[r][j - 1] / ndu[j][r];
      ndu[r][j] = saved + right[r + 1] * temp;
      saved = left[j - r] * temp;
    }
    ndu[j][j] = saved;
  }

  for (int j = 0; j <= degree; j++) {
    ders[0][j] = ndu[j][degree];
  }

  for (int r = 0; r <= degree; r++) {
    int s1 = 0;
    int s2 = 1;
    memset(a, 0, sizeof(a));
    a[0][0] = T(1);
    for (int k = 1; k <= nd; k++) {
      T d = T(0);
      const int rk = r - k;
      const int pk = degree - k;
      if (r >= k) {
        const T den = ndu[pk + 1][rk];
        if (std::abs(den) < tiny<T>()) {
          return false;
        }
        a[s2][0] = a[s1][0] / den;
        d = a[s2][0] * ndu[rk][pk];
      }
      const int j1 = (rk >= -1) ? 1 : -rk;
      const int j2 = ((r - 1) <= pk) ? (k - 1) : (degree - r);
      for (int j = j1; j <= j2; j++) {
        const T den = ndu[pk + 1][rk + j];
        if (std::abs(den) < tiny<T>()) {
          return false;
        }
        a[s2][j] = (a[s1][j] - a[s1][j - 1]) / den;
        d += a[s2][j] * ndu[rk + j][pk];
      }
      if (r <= pk) {
        const T den = ndu[pk + 1][r];
        if (std::abs(den) < tiny<T>()) {
          return false;
        }
        a[s2][k] = -a[s1][k - 1] / den;
        d += a[s2][k] * ndu[r][pk];
      }
      ders[k][r] = d;
      std::swap(s1, s2);
    }
  }

  int factor = degree;
  for (int k = 1; k <= nd; k++) {
    for (int j = 0; j <= degree; j++) {
      ders[k][j] *= T(factor);
    }
    factor *= degree - k;
  }
  return true;
}

template<typename T>
bool curve_basis(const T u, const int npts, const int order, const float *knots, T *basis)
{
  if (basis == nullptr || knots == nullptr || npts < 2 || order < 2 || order > npts ||
      order > NURBS_MAX_ORDER)
  {
    return false;
  }
  const int degree = order - 1;
  const int n = npts - 1;
  for (int i = 0; i < npts; i++) {
    basis[i] = T(0);
  }
  const int span = find_span(n, degree, u, knots);
  T ders[4][NURBS_MAX_ORDER];
  if (!basis_derivs(span, u, degree, 0, knots, ders)) {
    return false;
  }
  for (int j = 0; j <= degree; j++) {
    const int idx = span - degree + j;
    if (idx >= 0 && idx < npts) {
      basis[idx] = ders[0][j];
    }
  }
  return true;
}

template<typename T> bool eval_curve(const Nurb *nu, const T u, CurveDeriv3<T> &r)
{
  using vec3 = VecBase<T, 3>;
  if (nu == nullptr || nu->type != CU_NURBS || nu->bp == nullptr || nu->knotsu == nullptr ||
      nu->pntsv > 1 || nu->pntsu < 2 || nu->orderu < 2 || nu->orderu > nu->pntsu ||
      nu->orderu > NURBS_MAX_ORDER || !std::isfinite(u))
  {
    return false;
  }
  const int degree = nu->orderu - 1;
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const int last = nu->pntsu - 1 + (cyclic ? degree : 0);
  if (KNOTSU(nu) <= last + degree + 1) {
    return false;
  }
  int span = find_span(last, degree, u, nu->knotsu);
  /* Periodic rational circles can start/end on repeated knots. Pick a nonempty end span,
   * giving the one-sided endpoint limit instead of dividing by a zero knot interval. */
  while (span < last && nu->knotsu[span + 1] <= u) {
    span++;
  }
  while (span > degree && nu->knotsu[span] == nu->knotsu[span + 1]) {
    span--;
  }
  T basis[4][NURBS_MAX_ORDER];
  if (!basis_derivs(span, u, degree, 3, nu->knotsu, basis)) {
    return false;
  }
  vec3 A[4] = {vec3(0), vec3(0), vec3(0), vec3(0)};
  T w[4] = {0, 0, 0, 0};
  for (int j = 0; j <= degree; j++) {
    const int i = (span - degree + j) % nu->pntsu;
    const BPoint &bp = nu->bp[i];
    for (int k = 0; k < 4; k++) {
      const T b = basis[k][j] * T(bp.vec[3]);
      A[k] += vec3(bp.vec[0], bp.vec[1], bp.vec[2]) * b;
      w[k] += b;
    }
  }
  if (std::abs(w[0]) < tiny<T>()) {
    return false;
  }
  r.point = A[0] / w[0];
  r.d1 = (A[1] - r.point * w[1]) / w[0];
  r.d2 = (A[2] - r.d1 * (T(2) * w[1]) - r.point * w[2]) / w[0];
  r.d3 = (A[3] - r.d2 * (T(3) * w[1]) - r.d1 * (T(3) * w[2]) -
          r.point * w[3]) / w[0];
  for (const vec3 &value : {r.point, r.d1, r.d2, r.d3}) {
    for (int axis = 0; axis < 3; axis++) {
      if (!std::isfinite(value[axis])) {
        return false;
      }
    }
  }
  return true;
}

template bool eval_curve<float>(const Nurb *nu, float u, CurveDeriv3<float> &r);
template bool eval_curve<double>(const Nurb *nu, double u, CurveDeriv3<double> &r);

template<typename T>
bool eval_surface(const Nurb *nu, const T u, const T v, Deriv3<T> &r, const bool legacy_cyclic)
{
  using vec3 = VecBase<T, 3>;
  if (nu == nullptr || nu->bp == nullptr || nu->knotsu == nullptr || nu->knotsv == nullptr ||
      nu->pntsu < 2 || nu->pntsv < 2 || nu->orderu < 2 || nu->orderv < 2 ||
      nu->orderu > NURBS_MAX_ORDER || nu->orderv > NURBS_MAX_ORDER || nu->orderu > nu->pntsu ||
      nu->orderv > nu->pntsv)
  {
    return false;
  }
  if (!std::isfinite(u) || !std::isfinite(v)) {
    return false;
  }

  const int pu = nu->orderu - 1;
  const int pv = nu->orderv - 1;
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  /* A cyclic direction has `p` more basis functions, wrapped onto its first points: its domain
   * runs to the knot #BKE_nurbs_domain names, not to the one after the last point. */
  const int nu_last = nu->pntsu - 1 + (cyc_u && !legacy_cyclic ? pu : 0);
  const int nv_last = nu->pntsv - 1 + (cyc_v && !legacy_cyclic ? pv : 0);
  const int ku = KNOTSU(nu);
  const int kv = KNOTSV(nu);
  if (ku <= nu_last + pu + 1 || kv <= nv_last + pv + 1) {
    return false;
  }

  const int uspan = find_span(nu_last, pu, u, nu->knotsu);
  const int vspan = find_span(nv_last, pv, v, nu->knotsv);
  T Nu[4][NURBS_MAX_ORDER];
  T Nv[4][NURBS_MAX_ORDER];
  if (!basis_derivs(uspan, u, pu, 3, nu->knotsu, Nu) ||
      !basis_derivs(vspan, v, pv, 3, nu->knotsv, Nv))
  {
    return false;
  }

  vec3 A[4][4];
  T w[4][4];
  for (int a = 0; a < 4; a++) {
    for (int b = 0; b < 4; b++) {
      A[a][b] = vec3(T(0));
      w[a][b] = T(0);
    }
  }

  for (int l = 0; l <= pv; l++) {
    for (int k = 0; k <= pu; k++) {
      int iu = uspan - pu + k;
      int iv = vspan - pv + l;
      if (cyc_u) {
        iu = (iu % nu->pntsu + nu->pntsu) % nu->pntsu;
      }
      if (cyc_v) {
        iv = (iv % nu->pntsv + nu->pntsv) % nu->pntsv;
      }
      if (iu < 0 || iv < 0 || iu >= nu->pntsu || iv >= nu->pntsv) {
        return false;
      }
      const BPoint *bp = &nu->bp[iv * nu->pntsu + iu];
      const T weight = bp->vec[3];
      const vec3 co(T(bp->vec[0]), T(bp->vec[1]), T(bp->vec[2]));
      for (int a = 0; a <= 3; a++) {
        for (int b = 0; b <= 3; b++) {
          const T basis = Nu[a][k] * Nv[b][l] * weight;
          w[a][b] += basis;
          A[a][b] += co * basis;
        }
      }
    }
  }

  if (std::abs(w[0][0]) < tiny<T>()) {
    return false;
  }
  const T inv = T(1) / w[0][0];
  /* Each term is added in the order the float evaluator always did, so its bits stay. */
  const vec3 C = A[0][0] * inv;

  vec3 Cu = A[1][0];
  Cu += C * -w[1][0];
  Cu *= inv;

  vec3 Cv = A[0][1];
  Cv += C * -w[0][1];
  Cv *= inv;

  vec3 Cuu = A[2][0];
  Cuu += Cu * (T(-2) * w[1][0]);
  Cuu += C * -w[2][0];
  Cuu *= inv;

  vec3 Cuv = A[1][1];
  Cuv += Cu * -w[0][1];
  Cuv += Cv * -w[1][0];
  Cuv += C * -w[1][1];
  Cuv *= inv;

  vec3 Cvv = A[0][2];
  Cvv += Cv * (T(-2) * w[0][1]);
  Cvv += C * -w[0][2];
  Cvv *= inv;

  vec3 Cuuu = A[3][0];
  Cuuu += Cuu * (T(-3) * w[1][0]);
  Cuuu += Cu * (T(-3) * w[2][0]);
  Cuuu += C * -w[3][0];
  Cuuu *= inv;

  vec3 Cuuv = A[2][1];
  Cuuv += Cuu * -w[0][1];
  Cuuv += Cuv * (T(-2) * w[1][0]);
  Cuuv += Cv * -w[2][0];
  Cuuv += Cu * (T(-2) * w[1][1]);
  Cuuv += C * -w[2][1];
  Cuuv *= inv;

  vec3 Cuvv = A[1][2];
  Cuvv += Cvv * -w[1][0];
  Cuvv += Cuv * (T(-2) * w[0][1]);
  Cuvv += Cu * -w[0][2];
  Cuvv += Cv * (T(-2) * w[1][1]);
  Cuvv += C * -w[1][2];
  Cuvv *= inv;

  vec3 Cvvv = A[0][3];
  Cvvv += Cvv * (T(-3) * w[0][1]);
  Cvvv += Cv * (T(-3) * w[0][2]);
  Cvvv += C * -w[0][3];
  Cvvv *= inv;

  if (!std::isfinite(C[0]) || !std::isfinite(Cu[0]) || !std::isfinite(Cv[0]) ||
      !std::isfinite(Cuuu[0]))
  {
    return false;
  }

  r.point = C;
  r.du = Cu;
  r.dv = Cv;
  r.duu = Cuu;
  r.duv = Cuv;
  r.dvv = Cvv;
  r.duuu = Cuuu;
  r.duuv = Cuuv;
  r.duvv = Cuvv;
  r.dvvv = Cvvv;
  return true;
}

template bool eval_surface<float>(const Nurb *nu, float u, float v, Deriv3<float> &r, bool legacy_cyclic);
template bool eval_surface<double>(const Nurb *nu, double u, double v, Deriv3<double> &r, bool legacy_cyclic);
template bool curve_basis<float>(float u, int npts, int order, const float *knots, float *basis);
template bool curve_basis<double>(double u, int npts, int order, const float *knots, double *basis);

bool end_derivative_weights(const float *knots,
                            const int npts,
                            const int order,
                            const bool cyclic,
                            const bool at_end,
                            double r_w[4][4])
{
  for (int k = 0; k < 4; k++) {
    for (int i = 0; i < 4; i++) {
      r_w[k][i] = 0.0;
    }
  }
  if (knots == nullptr || cyclic || order < 2 || npts < order || order > NURBS_MAX_ORDER) {
    return false;
  }
  const int p = order - 1;
  const int n = npts - 1;
  /* Clamped: the first (last) `order` knots are one. */
  const float lo = knots[0], hi = knots[n + p + 1];
  const float eps = (hi - lo) * 1.0e-6f;
  for (int i = 0; i <= p; i++) {
    if (std::abs((at_end ? knots[n + 1 + i] : knots[i]) - (at_end ? hi : lo)) > eps) {
      return false;
    }
  }
  const double u = at_end ? double(knots[n + 1]) : double(knots[p]);
  const int span = at_end ? n : p;
  double ders[4][NURBS_MAX_ORDER];
  if (!basis_derivs<double>(span, u, p, 3, knots, ders)) {
    return false;
  }
  const int nd = std::min(p, 3);
  for (int k = 0; k <= nd; k++) {
    /* Local basis j is control point span - p + j; from the start that is j, from the end p - j. */
    for (int j = 0; j <= p; j++) {
      const int from_end = at_end ? p - j : j;
      if (from_end <= 3) {
        r_w[k][from_end] = ders[k][j];
      }
    }
  }
  return true;
}

}  // namespace blender::bke::nurbs_deriv
