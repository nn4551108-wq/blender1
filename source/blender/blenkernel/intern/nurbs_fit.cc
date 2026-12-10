/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <optional>

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"

#include "BLI_array.hh"
#include "BLI_math_vector.hh"
#include "BLI_vector.hh"

#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_nurbs_fit.hh"

namespace blender::bke::nurbs_fit {

float tolerance_from_size(const float size)
{
  return std::max(1.0e-4f * size, 1.0e-6f);
}

float tolerance_from_points(const Span<float3> points)
{
  if (points.is_empty()) {
    return tolerance_from_size(0.0f);
  }
  float3 lo = points[0];
  float3 hi = points[0];
  for (const float3 &p : points) {
    lo = math::min(lo, p);
    hi = math::max(hi, p);
  }
  return tolerance_from_size(math::distance(lo, hi));
}

int dense_sample_count(const int spans)
{
  return std::clamp(32 * std::max(spans, 1) + 1, 65, 513);
}

int display_resolution(const FitStats &stats)
{
  const int spans = std::max(stats.spans, 1);
  return std::clamp((stats.samples + spans - 1) / spans, 4, 16);
}

namespace {

/** Control rows in homogeneous form (x w, y w, z w, w), row major: `[(row * len + i) * 4]`. */
struct Rows {
  int len = 0;
  int count = 0;
  Array<double> h;

  void resize(const int new_len, const int new_count)
  {
    len = new_len;
    count = new_count;
    h.reinitialize(size_t(len) * size_t(count) * 4);
    h.fill(0.0);
  }
  const double *at(const int row, const int i) const
  {
    return &h[(size_t(row) * size_t(len) + size_t(i)) * 4];
  }
  double *at(const int row, const int i)
  {
    return &h[(size_t(row) * size_t(len) + size_t(i)) * 4];
  }
  void copy_row(const int dst, const Rows &src, const int src_row)
  {
    std::copy_n(src.at(src_row, 0), size_t(len) * 4, at(dst, 0));
  }
};

float3 cartesian(const double *h)
{
  const double w = std::abs(h[3]) > 1.0e-12 ? h[3] : 1.0;
  return float3(float(h[0] / w), float(h[1] / w), float(h[2] / w));
}

Rows rows_from_nurb(const Nurb &nu)
{
  Rows rows;
  rows.resize(nu.pntsu, nu.pntsv);
  for (int j = 0; j < rows.count; j++) {
    for (int i = 0; i < rows.len; i++) {
      const BPoint &bp = nu.bp[j * nu.pntsu + i];
      const double w = std::abs(bp.vec[3]) > 1.0e-8f ? double(bp.vec[3]) : 1.0;
      double *h = rows.at(j, i);
      h[0] = double(bp.vec[0]) * w;
      h[1] = double(bp.vec[1]) * w;
      h[2] = double(bp.vec[2]) * w;
      h[3] = w;
    }
  }
  return rows;
}

Rows rows_from_points(const Span<float3> points)
{
  Rows rows;
  rows.resize(1, int(points.size()));
  for (const int k : points.index_range()) {
    double *h = rows.at(k, 0);
    h[0] = points[k].x;
    h[1] = points[k].y;
    h[2] = points[k].z;
    h[3] = 1.0;
  }
  return rows;
}

/** Chord length of the row centroids. Cyclic includes the closing step, so the last row is < 1. */
Array<float> chord_params(const Rows &rows, const bool cyclic)
{
  const int m = rows.count;
  Array<float3> centroid(m, float3(0.0f));
  for (int j = 0; j < m; j++) {
    for (int i = 0; i < rows.len; i++) {
      centroid[j] += cartesian(rows.at(j, i));
    }
    centroid[j] /= float(std::max(rows.len, 1));
  }
  Array<double> cum(m + 1, 0.0);
  for (int j = 1; j < m; j++) {
    cum[j] = cum[j - 1] + double(math::distance(centroid[j], centroid[j - 1]));
  }
  cum[m] = cum[m - 1] + (cyclic ? double(math::distance(centroid[0], centroid[m - 1])) : 0.0);
  const double total = cum[cyclic ? m : m - 1];
  Array<float> params(m);
  for (int j = 0; j < m; j++) {
    if (total > 1.0e-12) {
      params[j] = float(cum[j] / total);
    }
    else {
      params[j] = cyclic ? float(j) / float(m) : float(j) / float(std::max(m - 1, 1));
    }
  }
  if (!cyclic) {
    params[m - 1] = 1.0f;
  }
  return params;
}

/**
 * One fitted direction: `count` control rows and the knot vector as Blender
 * stores it in #Nurb::knotsu or #Nurb::knotsv (`count + order` knots, plus
 * `order - 1` when cyclic).
 */
struct Fit {
  int order = 0;
  bool cyclic = false;
  /** The knots are not Blender's uniform ones and need #CU_NURB_CUSTOM. */
  bool custom = false;
  Array<float> knots;
  Rows ctrl;
  float err = 0.0f;
  int corners = 0;
  /** Sample parameter at the start of the domain. Non zero when a cyclic fit was
   * opened at a corner. */
  float param_shift = 0.0f;
};

/** Blender's uniform ENDPOINT or periodic knots for `n` rows. */
Array<float> uniform_knots(const int n, const int order, const bool cyclic)
{
  Nurb tmp;
  tmp.type = CU_NURBS;
  tmp.pntsu = n;
  tmp.pntsv = 1;
  tmp.orderu = short(order);
  tmp.orderv = 1;
  tmp.flagu = eNurbKnotFlag(cyclic ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT);
  BKE_nurb_knot_calc_u(&tmp);
  if (tmp.knotsu == nullptr) {
    return {};
  }
  Array<float> knots(Span<float>(tmp.knotsu, KNOTSU(&tmp)));
  MEM_freeN(tmp.knotsu);
  return knots;
}

/**
 * Open knots averaged over the sample parameters (NURBS Book eq. 9.69), so every
 * knot span holds samples even when they are unevenly spaced. Uniform knots over a
 * dense-then-sparse trace leave spans without samples and the fit swings there.
 */
Array<float> averaged_knots(const Span<float> params, const int n, const int order)
{
  Array<float> knots(n + order);
  const int p = order - 1;
  const int m = int(params.size()) - 1;
  for (int i = 0; i <= p; i++) {
    knots[i] = 0.0f;
    knots[n + i] = 1.0f;
  }
  const double d = double(m + 1) / double(n - p);
  for (int j = 1; j < n - p; j++) {
    const int i = std::clamp(int(j * d), 1, m);
    const double alpha = j * d - double(i);
    knots[p + j] = float((1.0 - alpha) * params[i - 1] + alpha * params[i]);
  }
  /* Keep the knots non decreasing for repeated parameters. */
  for (int k = 1; k < int(knots.size()); k++) {
    knots[k] = std::max(knots[k], knots[k - 1]);
  }
  return knots;
}

/** First and last knot of the evaluated domain. */
float domain_lo(const Fit &f)
{
  return f.knots[f.order - 1];
}
float domain_hi(const Fit &f)
{
  return f.knots[f.knots.size() - f.order];
}

/**
 * Basis values of all `n` control rows at normalized `t`. A cyclic direction is
 * evaluated as the open spline over `n + p` wrapped rows, the same way
 * #BKE_bspline_surf_eval does, and folded back onto `n`.
 */
void basis_row(const Fit &f, const int n, const float t, MutableSpan<double> r_basis)
{
  r_basis.fill(0.0);
  const int p = f.order - 1;
  float *knots = const_cast<float *>(f.knots.data());
  const float lo = domain_lo(f);
  const float hi = domain_hi(f);
  const float u = std::clamp(lo + t * (hi - lo), lo, hi);
  const int npts = f.cyclic ? n + p : n;
  const int span = BKE_bspline_nz_basis_range(u, knots, npts, f.order);
  float b[NURBS_MAX_ORDER][NURBS_MAX_ORDER] = {};
  BKE_bspline_basis_eval(u, span, knots, npts + f.order, f.order, 0, b);
  for (int j = 0; j <= p; j++) {
    int idx = span - p + j;
    if (idx < 0 || idx >= npts) {
      continue;
    }
    if (f.cyclic) {
      idx %= n;
    }
    r_basis[idx] += double(b[0][j]);
  }
}

/** In-place Cholesky solve of the `m x m` SPD system `A X = B` with `cols` right-hand sides. */
bool cholesky_solve(MutableSpan<double> A, const int m, MutableSpan<double> B, const int cols)
{
  for (int j = 0; j < m; j++) {
    double d = A[j * m + j];
    for (int k = 0; k < j; k++) {
      d -= A[j * m + k] * A[j * m + k];
    }
    if (!(d > 1.0e-300)) {
      return false;
    }
    d = std::sqrt(d);
    A[j * m + j] = d;
    for (int i = j + 1; i < m; i++) {
      double s = A[i * m + j];
      for (int k = 0; k < j; k++) {
        s -= A[i * m + k] * A[j * m + k];
      }
      A[i * m + j] = s / d;
    }
  }
  for (int c = 0; c < cols; c++) {
    for (int i = 0; i < m; i++) {
      double s = B[i * cols + c];
      for (int k = 0; k < i; k++) {
        s -= A[i * m + k] * B[k * cols + c];
      }
      B[i * cols + c] = s / A[i * m + i];
    }
    for (int i = m - 1; i >= 0; i--) {
      double s = B[i * cols + c];
      for (int k = i + 1; k < m; k++) {
        s -= A[k * m + i] * B[k * cols + c];
      }
      B[i * cols + c] = s / A[i * m + i];
    }
  }
  return true;
}

/**
 * Least squares control rows for the `n` rows of `f` (NURBS Book 9.4.1). Open: the
 * first and the last row are pinned to the samples. A small second difference term
 * keeps a row that no sample reaches between its neighbors instead of making the
 * system singular.
 */
bool solve_rows(const Rows &samples,
                const Span<float> params,
                const int n,
                Fit &f,
                const bool cancellable = false)
{
  const int m_samples = samples.count;
  const bool cyclic = f.cyclic;
  const int cols = samples.len * 4;
  Rows &ctrl = f.ctrl;
  ctrl.resize(samples.len, n);

  const int first = cyclic ? 0 : 1;
  const int last = cyclic ? n - 1 : n - 2;
  if (!cyclic) {
    ctrl.copy_row(0, samples, 0);
    ctrl.copy_row(n - 1, samples, m_samples - 1);
  }
  const int m = last - first + 1;
  if (m <= 0) {
    return true;
  }

  Array<double> G(size_t(m) * size_t(m), 0.0);
  Array<double> R(size_t(m) * size_t(cols), 0.0);
  Array<double> N(n);
  Array<double> rhs(cols);
  const int k0 = cyclic ? 0 : 1;
  const int k1 = cyclic ? m_samples - 1 : m_samples - 2;
  for (int k = k0; k <= k1; k++) {
    if (cancellable && blender::G.is_break) {
      return false;
    }
    basis_row(f, n, params[k], N);
    for (int c = 0; c < cols; c++) {
      rhs[c] = samples.h[size_t(k) * size_t(cols) + size_t(c)];
    }
    if (!cyclic) {
      for (int c = 0; c < cols; c++) {
        rhs[c] -= N[0] * ctrl.h[size_t(c)] +
                  N[n - 1] * ctrl.h[size_t(n - 1) * size_t(cols) + size_t(c)];
      }
    }
    for (int a = 0; a < m; a++) {
      const double na = N[first + a];
      if (na == 0.0) {
        continue;
      }
      for (int b = 0; b < m; b++) {
        G[a * m + b] += na * N[first + b];
      }
      for (int c = 0; c < cols; c++) {
        R[a * cols + c] += na * rhs[c];
      }
    }
  }

  double trace = 0.0;
  for (int a = 0; a < m; a++) {
    trace += G[a * m + a];
  }
  const double lambda = 1.0e-7 * std::max(trace / double(m), 1.0e-12);
  const double coeff[3] = {1.0, -2.0, 1.0};
  const int j_lo = cyclic ? 0 : 1;
  const int j_hi = cyclic ? n - 1 : n - 2;
  for (int j = j_lo; j <= j_hi; j++) {
    int idx[3] = {j - 1, j, j + 1};
    for (int &x : idx) {
      x = (x + n) % n;
    }
    for (int a = 0; a < 3; a++) {
      const int ia = idx[a] - first;
      if (ia < 0 || ia >= m) {
        continue;
      }
      for (int b = 0; b < 3; b++) {
        const double w = lambda * coeff[a] * coeff[b];
        const int ib = idx[b] - first;
        if (ib >= 0 && ib < m) {
          G[ia * m + ib] += w;
        }
        else {
          for (int c = 0; c < cols; c++) {
            R[ia * cols + c] -= w * ctrl.h[size_t(idx[b]) * size_t(cols) + size_t(c)];
          }
        }
      }
    }
  }

  if (!cholesky_solve(G, m, R, cols)) {
    return false;
  }
  for (int a = 0; a < m; a++) {
    for (int c = 0; c < cols; c++) {
      ctrl.h[size_t(first + a) * size_t(cols) + size_t(c)] = R[a * cols + c];
    }
  }
  return true;
}

/** Largest distance between a sample row and the fitted rows at its parameter. */
float max_error(const Rows &samples, const Span<float> params, const Fit &f)
{
  const int n = f.ctrl.count;
  Array<double> N(n);
  float err = 0.0f;
  for (int k = 0; k < samples.count; k++) {
    basis_row(f, n, params[k], N);
    for (int i = 0; i < samples.len; i++) {
      double h[4] = {0.0, 0.0, 0.0, 0.0};
      for (int j = 0; j < n; j++) {
        if (N[j] == 0.0) {
          continue;
        }
        const double *c = f.ctrl.at(j, i);
        for (int d = 0; d < 4; d++) {
          h[d] += N[j] * c[d];
        }
      }
      err = std::max(err, math::distance(cartesian(h), cartesian(samples.at(k, i))));
    }
  }
  return err;
}

/**
 * Smooth fit of all sample rows with one knot vector of `order`. Returns the
 * closest fit tried, which the caller compares against `tol`.
 */
std::optional<Fit> fit_smooth(const Rows &rows,
                              const Span<float> params,
                              const int order,
                              const bool cyclic,
                              const float tol,
                              const int max_rows)
{
  const int count = rows.count;
  /* At most one row per two samples. Closer to interpolation the error is only
   * small at the samples and the spline is free to swing between them. */
  const int n_max = std::max(std::min(max_rows, count / 2), order);
  int n = order;
  std::optional<Fit> best;
  while (true) {
    /* Uniform knots suit samples taken at uniform parameters, averaged knots suit
     * uneven traces. Keep whichever is closer. */
    for (const bool averaged : {false, true}) {
      if (averaged && cyclic) {
        continue;
      }
      Fit f;
      f.order = order;
      f.cyclic = cyclic;
      f.custom = averaged;
      f.knots = averaged ? averaged_knots(params, n, order) : uniform_knots(n, order, cyclic);
      if (f.knots.is_empty() || !solve_rows(rows, params, n, f)) {
        continue;
      }
      f.err = max_error(rows, params, f);
      if (!best || f.err < best->err) {
        best = std::move(f);
      }
    }
    if ((best && best->err <= tol) || n >= n_max) {
      break;
    }
    n = std::min(n_max, std::max(n + 1, int(std::ceil(float(n) * 1.5f))));
  }
  return best;
}

/**
 * The polyline through the sample rows, written exactly with `order`: every
 * segment is a straight line and every sample a full multiplicity knot at its
 * parameter.
 */
Fit exact_polyline(const Rows &rows, const Span<float> params, const int order)
{
  const int p = order - 1;
  const int segs = rows.count - 1;
  const int n = segs * p + 1;
  Fit f;
  f.order = order;
  f.custom = true;
  f.ctrl.resize(rows.len, n);
  for (int s = 0; s < segs; s++) {
    for (int k = 0; k < p; k++) {
      const double a = double(k) / double(p);
      for (int i = 0; i < rows.len; i++) {
        const double *h0 = rows.at(s, i);
        const double *h1 = rows.at(s + 1, i);
        double *h = f.ctrl.at(s * p + k, i);
        for (int d = 0; d < 4; d++) {
          h[d] = (1.0 - a) * h0[d] + a * h1[d];
        }
      }
    }
  }
  f.ctrl.copy_row(n - 1, rows, segs);
  f.knots.reinitialize(n + order);
  int k = 0;
  for (int i = 0; i < order; i++) {
    f.knots[k++] = params[0];
  }
  for (int s = 1; s < segs; s++) {
    for (int i = 0; i < p; i++) {
      f.knots[k++] = params[s];
    }
  }
  for (int i = 0; i < order; i++) {
    f.knots[k++] = params[segs];
  }
  return f;
}

Rows slice_rows(const Rows &rows, const int a, const int b)
{
  Rows out;
  out.resize(rows.len, b - a + 1);
  for (int k = a; k <= b; k++) {
    out.copy_row(k - a, rows, k);
  }
  return out;
}

/**
 * Sample rows where some column turns by more than `angle`. Steps shorter than a
 * tiny fraction of the row size (poles, repeated samples) never make a corner.
 */
Vector<int> corner_rows(const Rows &rows, const bool cyclic, const float angle)
{
  Vector<int> corners;
  const int m = rows.count;
  if (angle < 0.0f || m < 3) {
    return corners;
  }
  float3 lo(FLT_MAX), hi(-FLT_MAX);
  for (int k = 0; k < m; k++) {
    for (int i = 0; i < rows.len; i++) {
      const float3 co = cartesian(rows.at(k, i));
      lo = math::min(lo, co);
      hi = math::max(hi, co);
    }
  }
  const float eps = std::max(1.0e-6f * math::distance(lo, hi), 1.0e-12f);
  const float cos_limit = std::cos(angle);
  for (int k = cyclic ? 0 : 1; k < (cyclic ? m : m - 1); k++) {
    const int kp = (k + m - 1) % m;
    const int kn = (k + 1) % m;
    for (int i = 0; i < rows.len; i++) {
      const float3 c = cartesian(rows.at(k, i));
      const float3 d0 = c - cartesian(rows.at(kp, i));
      const float3 d1 = cartesian(rows.at(kn, i)) - c;
      const float l0 = math::length(d0);
      const float l1 = math::length(d1);
      if (l0 < eps || l1 < eps) {
        continue;
      }
      if (math::dot(d0, d1) / (l0 * l1) < cos_limit) {
        corners.append(k);
        break;
      }
    }
  }
  return corners;
}

/**
 * Open fit split at `breaks` (sample indices, increasing, inside the open range).
 * Pieces meet on their shared sample row with knots of multiplicity `order - 1`.
 */
std::optional<Fit> fit_pieces(const Rows &rows,
                              const Span<float> params,
                              const Span<int> breaks,
                              const int order,
                              const float tol,
                              const int max_rows)
{
  Vector<int> bounds;
  bounds.append(0);
  bounds.extend(breaks);
  bounds.append(rows.count - 1);

  Vector<Fit> pieces;
  for (int b = 0; b + 1 < bounds.size(); b++) {
    const int a0 = bounds[b];
    const int a1 = bounds[b + 1];
    const float pa = params[a0];
    const float pb = params[a1];
    if (!(pb - pa > 1.0e-7f)) {
      return std::nullopt;
    }
    const Rows piece_rows = slice_rows(rows, a0, a1);
    Array<float> local(a1 - a0 + 1);
    for (int k = a0; k <= a1; k++) {
      local[k - a0] = (params[k] - pa) / (pb - pa);
    }
    local.last() = 1.0f;
    Fit f;
    if (piece_rows.count < order) {
      f = exact_polyline(piece_rows, local, order);
    }
    else {
      std::optional<Fit> smooth = fit_smooth(piece_rows, local, order, false, tol, max_rows);
      if (!smooth || smooth->err > tol) {
        return std::nullopt;
      }
      f = std::move(*smooth);
    }
    /* Knots onto [pa, pb] of the joined parameter. */
    const float lo = domain_lo(f);
    const float hi = domain_hi(f);
    for (float &k : f.knots) {
      k = pa + (k - lo) / (hi - lo) * (pb - pa);
    }
    pieces.append(std::move(f));
  }

  const int p = order - 1;
  int n = 1;
  for (const Fit &f : pieces) {
    n += f.ctrl.count - 1;
  }
  Fit out;
  out.order = order;
  out.custom = true;
  out.corners = int(breaks.size());
  out.ctrl.resize(rows.len, n);
  out.knots.reinitialize(n + order);
  int row = 0;
  int k = 0;
  for (int i = 0; i < order; i++) {
    out.knots[k++] = params[0];
  }
  for (const int pi : pieces.index_range()) {
    const Fit &f = pieces[pi];
    for (int j = (pi == 0) ? 0 : 1; j < f.ctrl.count; j++) {
      out.ctrl.copy_row(row++, f.ctrl, j);
    }
    for (int j = order; j < f.ctrl.count; j++) {
      out.knots[k++] = f.knots[j];
    }
    const int mult = (pi + 1 < pieces.size()) ? p : order;
    for (int i = 0; i < mult; i++) {
      out.knots[k++] = f.knots.last();
    }
    out.err = std::max(out.err, f.err);
  }
  BLI_assert(row == n && k == n + order);
  return out;
}

/**
 * Periodic form of an open fit over a closed sample sequence whose first and last
 * rows are the same corner row. The duplicate last row is dropped and the knots
 * get the corner multiplicity `order - 1` at the seam (`t[1] .. t[p]`), so the
 * cyclic curve interpolates row 0 and has the same shape.
 */
Fit periodic_from_closed(const Fit &open)
{
  const int p = open.order - 1;
  const int n = open.ctrl.count - 1;
  Fit f;
  f.order = open.order;
  f.cyclic = true;
  f.custom = true;
  f.err = open.err;
  f.corners = open.corners;
  f.ctrl = slice_rows(open.ctrl, 0, n - 1);
  f.knots.reinitialize(n + 2 * p + 1);
  for (int i = 1; i <= n + p; i++) {
    f.knots[i] = open.knots[i];
  }
  const float T = f.knots[n + p] - f.knots[p];
  f.knots[0] = f.knots[n] - T;
  for (int j = 1; j <= p; j++) {
    f.knots[n + p + j] = f.knots[p + j] + T;
  }
  return f;
}

/** Fit the sample rows within `tol`, splitting at corners. */
std::optional<Fit> fit_core(const Rows &rows,
                            const Span<float> params,
                            int order,
                            const bool cyclic,
                            const float tol,
                            const int max_rows,
                            const float corner_angle,
                            const Span<int> breaks = {})
{
  const int m = rows.count;
  Vector<int> corners = corner_rows(rows, cyclic, corner_angle);
  for (const int b : breaks) {
    if ((cyclic ? b >= 0 : b > 0) && b < (cyclic ? m : m - 1) && !corners.contains(b)) {
      corners.append(b);
    }
  }
  std::sort(corners.begin(), corners.end());
  if (corners.is_empty()) {
    order = std::clamp(std::min(order, m), 2, NURBS_MAX_ORDER);
    std::optional<Fit> f = fit_smooth(rows, params, order, cyclic, tol, max_rows);
    if (!f || f->err > tol) {
      return std::nullopt;
    }
    return f;
  }
  order = std::clamp(order, 2, NURBS_MAX_ORDER);
  if (!cyclic) {
    return fit_pieces(rows, params, corners, order, tol, max_rows);
  }

  /* Open the loop at its first corner, with that corner row at both ends. */
  const int start = corners[0];
  Rows closed;
  closed.resize(rows.len, m + 1);
  Array<float> closed_params(m + 1);
  for (int k = 0; k <= m; k++) {
    const int src = (start + k) % m;
    closed.copy_row(k, rows, src);
    float t = params[src] - params[start];
    if (t < 0.0f) {
      t += 1.0f;
    }
    closed_params[k] = t;
  }
  closed_params[m] = 1.0f;
  Vector<int> open_breaks;
  for (const int c : corners.as_span().drop_front(1)) {
    open_breaks.append((c - start + m) % m);
  }
  std::optional<Fit> open = fit_pieces(closed, closed_params, open_breaks, order, tol, max_rows);
  if (!open) {
    return std::nullopt;
  }
  open->corners = int(corners.size());
  Fit f = periodic_from_closed(*open);
  f.param_shift = params[start];
  return f;
}

Array<float> params_or_chord(const Rows &rows, const Span<float> params_in, const bool cyclic)
{
  if (int(params_in.size()) == rows.count) {
    return Array<float>(params_in);
  }
  return chord_params(rows, cyclic);
}

/** Polynomial spans of the domain: knot intervals of nonzero length. */
int domain_spans(const Fit &f)
{
  int spans = 0;
  const int lo = f.order - 1;
  const int hi = int(f.knots.size()) - f.order;
  for (int k = lo; k < hi; k++) {
    if (f.knots[k + 1] > f.knots[k]) {
      spans++;
    }
  }
  return std::max(spans, 1);
}

/** Sample row nearest to the Greville abscissa of control row `j`. */
int nearest_sample(const Fit &f, const Span<float> params, const int j)
{
  const int p = f.order - 1;
  double g = 0.0;
  for (int i = 1; i <= p; i++) {
    g += f.knots[j + i];
  }
  g /= double(std::max(p, 1));
  const double lo = domain_lo(f);
  const double hi = domain_hi(f);
  double t = (hi > lo) ? (g - lo) / (hi - lo) : 0.0;
  if (f.cyclic) {
    t += f.param_shift;
    t -= std::floor(t);
  }
  const auto it = std::lower_bound(params.begin(), params.end(), float(t));
  int k = int(it - params.begin());
  if (k >= int(params.size())) {
    k = int(params.size()) - 1;
  }
  else if (k > 0 && std::abs(params[k - 1] - float(t)) < std::abs(params[k] - float(t))) {
    k--;
  }
  return std::clamp(k, 0, int(params.size()) - 1);
}

void fill_stats(FitStats *r_stats, const int samples, const float tol, const Fit *f)
{
  if (r_stats == nullptr) {
    return;
  }
  r_stats->samples = samples;
  r_stats->tolerance = tol;
  r_stats->max_error = f ? f->err : 0.0f;
  if (f != nullptr) {
    r_stats->rows = f->ctrl.count;
    r_stats->spans = domain_spans(*f);
    r_stats->order = f->order;
    r_stats->corners = f->corners;
  }
}

/** Swap U and V of a surface: points, counts, orders, knot flags, knots and resolution. */
Nurb *transposed(const Nurb &nu)
{
  Nurb *t = BKE_nurb_duplicate(&nu);
  if (t == nullptr) {
    return nullptr;
  }
  for (int j = 0; j < nu.pntsv; j++) {
    for (int i = 0; i < nu.pntsu; i++) {
      t->bp[i * nu.pntsv + j] = nu.bp[j * nu.pntsu + i];
    }
  }
  std::swap(t->pntsu, t->pntsv);
  std::swap(t->orderu, t->orderv);
  std::swap(t->flagu, t->flagv);
  std::swap(t->resolu, t->resolv);
  std::swap(t->knotsu, t->knotsv);
  return t;
}

}  // namespace

Nurb *fit_rows_v(const Nurb &samples,
                 const Span<float> params_in,
                 const int order,
                 const float tol,
                 const int max_rows,
                 FitStats *r_stats,
                 const float corner_angle)
{
  if (samples.bp == nullptr || samples.pntsu < 1 || samples.pntsv < 2) {
    return nullptr;
  }
  const bool cyclic = (samples.flagv & CU_NURB_CYCLIC) != 0;
  const int count = samples.pntsv;
  if (cyclic && count < 3) {
    return nullptr;
  }

  const Rows rows = rows_from_nurb(samples);
  const Array<float> params = params_or_chord(rows, params_in, cyclic);

  bool rational = false;
  for (int k = 0; k < samples.pntsu * samples.pntsv; k++) {
    if (samples.bp[k].vec[3] != 1.0f) {
      rational = true;
      break;
    }
  }

  const std::optional<Fit> fit = fit_core(
      rows, params, order, cyclic, tol, max_rows, corner_angle);
  /* A fit that misses the tolerance would be worse than the exact rows the
   * caller already has, so the caller keeps those. */
  fill_stats(r_stats, count, tol, fit ? &*fit : nullptr);
  if (!fit) {
    return nullptr;
  }

  Nurb *nu = BKE_nurb_duplicate(&samples);
  if (nu == nullptr) {
    return nullptr;
  }
  MEM_delete(nu->bp);
  if (nu->knotsv != nullptr) {
    MEM_delete(nu->knotsv);
  }
  const int n = fit->ctrl.count;
  const int len = samples.pntsu;
  nu->pntsv = n;
  nu->orderv = short(fit->order);
  nu->flagv = eNurbKnotFlag((cyclic ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT) |
                            (fit->custom ? CU_NURB_CUSTOM : 0));
  nu->knotsv = MEM_new_array_zeroed<float>(fit->knots.size() + 1, __func__);
  std::copy_n(fit->knots.data(), fit->knots.size(), nu->knotsv);
  nu->bp = MEM_new_array_zeroed<BPoint>(size_t(len) * size_t(n), __func__);
  for (int j = 0; j < n; j++) {
    /* Tilt, radius and selection come from the nearest sample row. */
    const int k = nearest_sample(*fit, params, j);
    for (int i = 0; i < len; i++) {
      BPoint &bp = nu->bp[j * len + i];
      bp = samples.bp[k * len + i];
      const double *h = fit->ctrl.at(j, i);
      const float3 co = cartesian(h);
      bp.vec[0] = co.x;
      bp.vec[1] = co.y;
      bp.vec[2] = co.z;
      bp.vec[3] = rational ? std::max(float(h[3]), 1.0e-4f) : 1.0f;
      bp.hide = 0;
    }
  }
  return nu;
}

Nurb *fit_rows_u(const Nurb &samples,
                 const Span<float> params,
                 const int order,
                 const float tol,
                 const int max_rows,
                 FitStats *r_stats,
                 const float corner_angle)
{
  if (samples.bp == nullptr || samples.pntsu < 2 || samples.pntsv < 1) {
    return nullptr;
  }
  Nurb *t = transposed(samples);
  if (t == nullptr) {
    return nullptr;
  }
  Nurb *fit_t = fit_rows_v(*t, params, order, tol, max_rows, r_stats, corner_angle);
  BKE_nurb_free(t);
  if (fit_t == nullptr) {
    return nullptr;
  }
  Nurb *fit = transposed(*fit_t);
  BKE_nurb_free(fit_t);
  return fit;
}

Nurb *fit_surface(const Nurb &samples,
                  const Span<float> params_u,
                  const Span<float> params_v,
                  const int order,
                  const float tol,
                  const int max_rows,
                  FitStats *r_stats_u,
                  FitStats *r_stats_v,
                  const float corner_angle)
{
  Nurb *fit_v = nullptr;
  if (samples.pntsv >= 2) {
    fit_v = fit_rows_v(samples, params_v, order, 0.5f * tol, max_rows, r_stats_v, corner_angle);
  }
  const Nurb &base = fit_v ? *fit_v : samples;
  Nurb *fit_u = nullptr;
  if (base.pntsu >= 2) {
    fit_u = fit_rows_u(base, params_u, order, 0.5f * tol, max_rows, r_stats_u, corner_angle);
  }
  if (fit_u == nullptr) {
    return fit_v;
  }
  BKE_nurb_free(fit_v);
  return fit_u;
}

static Nurb *new_curve(const int n,
                       const int order,
                       const eNurbKnotFlag flagu,
                       const Span<float> knots,
                       const Rows &ctrl)
{
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->flag = CU_SMOOTH;
  nu->pntsu = n;
  nu->pntsv = 1;
  nu->orderu = short(order);
  nu->orderv = 1;
  nu->flagu = flagu;
  nu->resolu = 12;
  nu->resolv = 1;
  nu->bp = MEM_new_array_zeroed<BPoint>(size_t(n), __func__);
  for (int i = 0; i < n; i++) {
    BPoint &bp = nu->bp[i];
    const float3 co = cartesian(ctrl.at(i, 0));
    bp.vec[0] = co.x;
    bp.vec[1] = co.y;
    bp.vec[2] = co.z;
    bp.vec[3] = 1.0f;
    bp.f1 = SELECT;
    bp.radius = 1.0f;
    bp.weight = 1.0f;
  }
  if (knots.is_empty()) {
    BKE_nurb_knot_calc_u(nu);
  }
  else {
    nu->knotsu = MEM_new_array_zeroed<float>(knots.size() + 1, __func__);
    std::copy_n(knots.data(), knots.size(), nu->knotsu);
  }
  return nu;
}

Nurb *fit_curve(const Span<float3> points,
                const bool cyclic,
                const Span<float> params_in,
                const int order,
                float tol,
                const int max_rows,
                FitStats *r_stats,
                const float corner_angle,
                const Span<int> breaks)
{
  const int count = int(points.size());
  if (count < 2 || (cyclic && count < 3)) {
    return nullptr;
  }
  if (tol <= 0.0f) {
    tol = tolerance_from_points(points);
  }
  const Rows rows = rows_from_points(points);
  const Array<float> params = params_or_chord(rows, params_in, cyclic);
  const std::optional<Fit> fit = fit_core(
      rows, params, order, cyclic, tol, max_rows, corner_angle, breaks);
  fill_stats(r_stats, count, tol, fit ? &*fit : nullptr);
  if (!fit) {
    return nullptr;
  }
  const eNurbKnotFlag flagu = eNurbKnotFlag((cyclic ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT) |
                                            (fit->custom ? CU_NURB_CUSTOM : 0));
  Nurb *nu = new_curve(fit->ctrl.count, fit->order, flagu, fit->knots, fit->ctrl);
  FitStats stats;
  fill_stats(&stats, count, tol, &*fit);
  nu->resolu = short(display_resolution(stats));
  return nu;
}

Nurb *polyline_curve(const Span<float3> points, const bool cyclic)
{
  const int count = int(points.size());
  if (count < 2 || (cyclic && count < 3)) {
    return nullptr;
  }
  Nurb *nu = new_curve(count,
                       2,
                       eNurbKnotFlag(cyclic ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT),
                       {},
                       rows_from_points(points));
  nu->resolu = 2;
  return nu;
}

Nurb *rebuild_curve(const Span<float3> points,
                    const bool cyclic,
                    const Span<float> params,
                    const int order,
                    const int count,
                    FitStats *r_stats)
{
  if (order < 2 || order > NURBS_MAX_ORDER || count < order || count > max_fit_rows ||
      points.size() < 2 * count || params.size() != points.size() || G.is_break)
  {
    return nullptr;
  }
  for (const int i : points.index_range()) {
    if (!std::isfinite(points[i].x) || !std::isfinite(points[i].y) ||
        !std::isfinite(points[i].z) || !std::isfinite(params[i]) || params[i] < 0 ||
        params[i] > 1 || (cyclic && params[i] == 1) || (i > 0 && params[i] <= params[i - 1]))
    {
      return nullptr;
    }
  }
  Fit fit;
  fit.order = order;
  fit.cyclic = cyclic;
  fit.knots = uniform_knots(count, order, cyclic);
  const Rows rows = rows_from_points(points);
  if (fit.knots.is_empty() || !solve_rows(rows, params, count, fit, true) || G.is_break) {
    return nullptr;
  }
  fit.err = max_error(rows, params, fit);
  fill_stats(r_stats, points.size(), 0, &fit);
  return new_curve(count,
                   order,
                   eNurbKnotFlag(cyclic ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT),
                   fit.knots,
                   fit.ctrl);
}

Nurb *fit_curve_or_polyline(const Span<float3> points,
                            const bool cyclic,
                            const float tol,
                            FitStats *r_stats)
{
  Nurb *nu = fit_curve(points, cyclic, {}, default_order, tol, max_fit_rows, r_stats);
  return nu ? nu : polyline_curve(points, cyclic);
}

}  // namespace blender::bke::nurbs_fit
