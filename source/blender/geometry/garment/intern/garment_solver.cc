/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Double-precision quasi-static Newton solver for the grain-frame energy.
 * Face and edge repulsion is part of that energy. Thickness is the fabric profile.
 * One physical profile is used at every mesh size. This is not Cloth and not XPBD.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>
#include <vector>

#include <cstdint>

#include <Eigen/Eigenvalues>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>
#include <Eigen/SparseLU>

#include "BLI_map.hh"
#include "BLI_task.hh"
#include "BLI_time.hh"

#include "GEO_garment_assembly.hh"
#include "GEO_garment_dynamics.hh"
#include "GEO_garment_solver.hh"

namespace blender::geometry {

static double garment_clock_s()
{
  return BLI_time_now_seconds();
}

struct Hinge {
  int v0 = 0;
  int v1 = 0;
  int a = 0;
  int b = 0;
  double rest_rad = 0.0;
  double rest_length_m = 0.0;
  double area_a_m2 = 0.0;
  double area_b_m2 = 0.0;
};

using SparseMatrix = Eigen::SparseMatrix<double>;

/**
 * Newton system in triplets. Repeated entries are summed in the order they
 * were added, when the matrix is compressed.
 */
struct Sparse {
  int n = 0;
  Vector<Eigen::Triplet<double>> entries;
  Array<double> diagonal;

  void init(const int size)
  {
    n = size;
    entries.clear();
    diagonal = Array<double>(size, 0.0);
  }

  void add(const int r, const int c, const double value)
  {
    if (r < 0 || c < 0 || r >= n || c >= n || value == 0.0) {
      return;
    }
    entries.append(Eigen::Triplet<double>(r, c, value));
    if (r == c) {
      diagonal[r] += value;
    }
  }

  double diag(const int i) const
  {
    return diagonal[i];
  }

  void compress(SparseMatrix &r_matrix) const
  {
    r_matrix.resize(n, n);
    r_matrix.setFromTriplets(entries.begin(), entries.end());
  }
};

static double dot_span(const Span<double> a, const Span<double> b)
{
  double sum = 0.0;
  for (int i = 0; i < a.size(); i++) {
    sum += a[i] * b[i];
  }
  return sum;
}

static bool cg_solve(const Sparse &H,
                     const Span<double> rhs,
                     MutableSpan<double> solution,
                     const int iter_limit)
{
  const int n = H.n;
  SparseMatrix matrix;
  H.compress(matrix);
  Array<double> r(n);
  Array<double> z(n);
  Array<double> p(n);
  Array<double> ap(n);
  Array<double> inv_diag(n);
  for (int i = 0; i < n; i++) {
    solution[i] = 0.0;
    r[i] = rhs[i];
    const double d = H.diag(i);
    inv_diag[i] = 1.0 / std::max(std::abs(d), 1.0e-12);
    z[i] = inv_diag[i] * r[i];
    p[i] = z[i];
  }
  double rz = dot_span(r, z);
  const double r0 = std::sqrt(std::max(dot_span(r, r), 0.0));
  if (!(r0 > 0.0)) {
    return true;
  }
  const int limit = std::min(n, std::max(iter_limit, 1));
  for (int iter = 0; iter < limit; iter++) {
    Eigen::Map<Eigen::VectorXd>(ap.data(), n) = matrix *
                                                 Eigen::Map<const Eigen::VectorXd>(p.data(), n);
    const double denom = dot_span(p, ap);
    if (!(denom > 1.0e-20)) {
      break;
    }
    const double alpha = rz / denom;
    for (int i = 0; i < n; i++) {
      solution[i] += alpha * p[i];
      r[i] -= alpha * ap[i];
    }
    const double rn = std::sqrt(std::max(dot_span(r, r), 0.0));
    if (rn <= 1.0e-5 * r0) {
      return true;
    }
    for (int i = 0; i < n; i++) {
      z[i] = inv_diag[i] * r[i];
    }
    const double rz_new = dot_span(r, z);
    const double beta = rz_new / rz;
    for (int i = 0; i < n; i++) {
      p[i] = z[i] + beta * p[i];
    }
    rz = rz_new;
  }
  return std::sqrt(std::max(dot_span(r, r), 0.0)) <= 1.0e-3 * r0;
}

/** Dense solve for the reduced normal system. CG drops the beam mode when a
 *  pivot is indefinite, and the Jacobi fallback only moves microns. */
static bool dense_solve(const Sparse &H, const Span<double> rhs, MutableSpan<double> solution)
{
  const int n = H.n;
  if (n <= 0) {
    return true;
  }
  SparseMatrix matrix;
  H.compress(matrix);
  std::vector<double> a(size_t(n) * size_t(n), 0.0);
  std::vector<double> b(n, 0.0);
  for (int r = 0; r < n; r++) {
    b[r] = rhs[r];
    solution[r] = 0.0;
  }
  for (int col = 0; col < matrix.outerSize(); col++) {
    for (SparseMatrix::InnerIterator it(matrix, col); it; ++it) {
      a[size_t(it.row()) * size_t(n) + size_t(it.col())] += it.value();
    }
  }
  for (int k = 0; k < n; k++) {
    int pivot = k;
    double best = std::abs(a[size_t(k) * size_t(n) + size_t(k)]);
    for (int i = k + 1; i < n; i++) {
      const double value = std::abs(a[size_t(i) * size_t(n) + size_t(k)]);
      if (value > best) {
        best = value;
        pivot = i;
      }
    }
    if (!(best > 1.0e-14)) {
      a[size_t(k) * size_t(n) + size_t(k)] += (a[size_t(k) * size_t(n) + size_t(k)] >= 0.0 ? 1.0e-8 : -1.0e-8);
      best = std::abs(a[size_t(k) * size_t(n) + size_t(k)]);
      if (!(best > 1.0e-18)) {
        return false;
      }
    }
    if (pivot != k) {
      for (int j = k; j < n; j++) {
        std::swap(a[size_t(k) * size_t(n) + size_t(j)], a[size_t(pivot) * size_t(n) + size_t(j)]);
      }
      std::swap(b[k], b[pivot]);
    }
    const double diag = a[size_t(k) * size_t(n) + size_t(k)];
    for (int i = k + 1; i < n; i++) {
      const double factor = a[size_t(i) * size_t(n) + size_t(k)] / diag;
      if (factor == 0.0) {
        continue;
      }
      for (int j = k; j < n; j++) {
        a[size_t(i) * size_t(n) + size_t(j)] -= factor * a[size_t(k) * size_t(n) + size_t(j)];
      }
      b[i] -= factor * b[k];
    }
  }
  for (int i = n - 1; i >= 0; i--) {
    double sum = b[i];
    for (int j = i + 1; j < n; j++) {
      sum -= a[size_t(i) * size_t(n) + size_t(j)] * solution[j];
    }
    const double diag = a[size_t(i) * size_t(n) + size_t(i)];
    if (!(std::abs(diag) > 1.0e-18)) {
      return false;
    }
    solution[i] = sum / diag;
  }
  return true;
}

/**
 * Exact Newton direction. Sparse LDLT when the system is positive definite;
 * without pivoting it is unstable on an indefinite system, such as a
 * compressed membrane, which goes to a pivoted sparse LU instead.
 */
/**
 * Clamp the negative eigenvalues of one symmetric element block to zero. The
 * sum of such blocks goes down the gradient, where the exact Hessian of a
 * compressed membrane would step to the flat saddle instead of buckling.
 */
template<int N> static void project_psd(double *block)
{
  using Matrix = Eigen::Matrix<double, N, N, Eigen::RowMajor>;
  Eigen::Map<Matrix> matrix(block);
  const Eigen::SelfAdjointEigenSolver<Matrix> eigen(matrix);
  if (eigen.info() != Eigen::Success) {
    return;
  }
  if (eigen.eigenvalues().minCoeff() >= 0.0) {
    return;
  }
  const Eigen::Matrix<double, N, 1> clamped = eigen.eigenvalues().cwiseMax(0.0);
  matrix = eigen.eigenvectors() * clamped.asDiagonal() * eigen.eigenvectors().transpose();
  /* Exactly symmetric, as the triplet sum and the LDLT expect. */
  for (int r = 0; r < N; r++) {
    for (int c = 0; c < r; c++) {
      block[r * N + c] = block[c * N + r];
    }
  }
}

static bool newton_direction(const Sparse &H,
                             const Span<double> rhs,
                             MutableSpan<double> r_dir,
                             GEO_GarmentSolveReport &report)
{
  int &r_ldlt = report.ldlt_solves;
  int &r_lu = report.lu_solves;
  double clock = garment_clock_s();
  SparseMatrix matrix;
  H.compress(matrix);
  report.compress_s += garment_clock_s() - clock;
  clock = garment_clock_s();
  const Eigen::Map<const Eigen::VectorXd> b(rhs.data(), rhs.size());
  Eigen::Map<Eigen::VectorXd> x(r_dir.data(), r_dir.size());
  /* The factor reads one triangle. A compressed upper triangle halves what it reads. */
  const SparseMatrix upper = matrix.triangularView<Eigen::Upper>();
  Eigen::SimplicialLDLT<SparseMatrix, Eigen::Upper> ldlt;
  ldlt.analyzePattern(upper);
  report.analyze_s += garment_clock_s() - clock;
  clock = garment_clock_s();
  ldlt.factorize(upper);
  report.factor_s += garment_clock_s() - clock;
  if (ldlt.info() == Eigen::Success && (ldlt.vectorD().array() > 0.0).all()) {
    x = ldlt.solve(b);
    if (ldlt.info() == Eigen::Success && x.allFinite()) {
      r_ldlt++;
      return true;
    }
  }
  matrix.makeCompressed();
  Eigen::SparseLU<SparseMatrix> lu;
  lu.analyzePattern(matrix);
  lu.factorize(matrix);
  if (lu.info() != Eigen::Success) {
    return false;
  }
  x = lu.solve(b);
  r_lu++;
  return lu.info() == Eigen::Success && x.allFinite();
}

/** Central differences of one hinge energy, 12x12 over (corner, axis). */
static void hinge_hessian_from_energy(const Hinge &hinge,
                                      const std::array<double3, 4> &corners,
                                      const double bend_n_m,
                                      const int local_dof[12],
                                      double r_hessian[144])
{
  std::array<double3, 4> p = corners;
  auto hinge_at = [&]() {
    return GEO_garment_hinge_energy(p[0],
                                    p[1],
                                    p[2],
                                    p[3],
                                    hinge.rest_rad,
                                    hinge.rest_length_m,
                                    hinge.area_a_m2,
                                    hinge.area_b_m2,
                                    bend_n_m);
  };
  auto coord = [&](const int k) -> double & {
    double3 &corner = p[k / 3];
    return k % 3 == 0 ? corner.x : (k % 3 == 1 ? corner.y : corner.z);
  };
  const double eps_b = 1.0e-6;
  const double e0 = hinge_at();
  double e_plus[12];
  double e_minus[12];
  for (int k = 0; k < 12; k++) {
    const double saved = coord(k);
    coord(k) = saved + eps_b;
    e_plus[k] = hinge_at();
    coord(k) = saved - eps_b;
    e_minus[k] = hinge_at();
    coord(k) = saved;
  }
  std::fill(r_hessian, r_hessian + 144, 0.0);
  for (int r = 0; r < 12; r++) {
    if (local_dof[r] < 0) {
      continue;
    }
    for (int k = r; k < 12; k++) {
      if (local_dof[k] < 0) {
        continue;
      }
      double h = 0.0;
      if (r == k) {
        h = (e_plus[r] + e_minus[r] - 2.0 * e0) / (eps_b * eps_b);
      }
      else {
        const double sr = coord(r);
        coord(r) = sr + eps_b;
        const double sk = coord(k);
        coord(k) = sk + eps_b;
        const double e11 = hinge_at();
        coord(k) = sk;
        coord(r) = sr;
        h = (e11 - e_plus[r] - e_plus[k] + e0) / (eps_b * eps_b);
      }
      r_hessian[r * 12 + k] = h;
      r_hessian[k * 12 + r] = h;
    }
  }
}

/**
 * Central differences of the analytic hinge gradient, symmetrized. Energy
 * differences leave a residual above the frozen tolerance on the soft modes.
 */
static void hinge_hessian_from_gradient(const Hinge &hinge,
                                        const std::array<double3, 4> &corners,
                                        const double bend_n_m,
                                        const int local_dof[12],
                                        double r_hessian[144])
{
  std::array<double3, 4> p = corners;
  auto hinge_grad = [&](double out[12]) {
    double3 hg[4] = {double3(0.0), double3(0.0), double3(0.0), double3(0.0)};
    GEO_garment_hinge_gradient(p[0],
                               p[1],
                               p[2],
                               p[3],
                               hinge.rest_rad,
                               hinge.rest_length_m,
                               hinge.area_a_m2,
                               hinge.area_b_m2,
                               bend_n_m,
                               hg[0],
                               hg[1],
                               hg[2],
                               hg[3]);
    for (int t = 0; t < 12; t++) {
      const double3 &v = hg[t / 3];
      out[t] = t % 3 == 0 ? v.x : (t % 3 == 1 ? v.y : v.z);
    }
  };
  auto coord = [&](const int k) -> double & {
    double3 &corner = p[k / 3];
    return k % 3 == 0 ? corner.x : (k % 3 == 1 ? corner.y : corner.z);
  };
  const double eps_b = 1.0e-6;
  double raw[144];
  std::fill(raw, raw + 144, 0.0);
  for (int k = 0; k < 12; k++) {
    if (local_dof[k] < 0) {
      continue;
    }
    const double saved = coord(k);
    coord(k) = saved + eps_b;
    double gp[12];
    hinge_grad(gp);
    coord(k) = saved - eps_b;
    double gm[12];
    hinge_grad(gm);
    coord(k) = saved;
    for (int r = 0; r < 12; r++) {
      raw[r * 12 + k] = (gp[r] - gm[r]) / (2.0 * eps_b);
    }
  }
  for (int r = 0; r < 12; r++) {
    for (int k = 0; k < 12; k++) {
      r_hessian[r * 12 + k] = (local_dof[r] < 0 || local_dof[k] < 0) ?
                                  0.0 :
                                  0.5 * (raw[r * 12 + k] + raw[k * 12 + r]);
    }
  }
}

static double3 seam_target_pos(const Span<double3> pos, const GEO_GarmentSeamLink &link)
{
  if (link.target1 < 0 || link.target1 == link.target0) {
    return pos[link.target0];
  }
  const double u = link.target_u;
  const double3 &a = pos[link.target0];
  const double3 &b = pos[link.target1];
  return double3((1.0 - u) * a.x + u * b.x,
                 (1.0 - u) * a.y + u * b.y,
                 (1.0 - u) * a.z + u * b.z);
}

static bool seam_link_ok(const GEO_GarmentSeamLink &link, const int n)
{
  if (link.stiffness_n_per_m <= 0.0 || link.vertex < 0 || link.vertex >= n || link.target0 < 0 ||
      link.target0 >= n)
  {
    return false;
  }
  if (link.target1 >= n) {
    return false;
  }
  return true;
}

static double seam_links_energy(const Span<double3> pos, const Span<GEO_GarmentSeamLink> links)
{
  double energy = 0.0;
  const int n = int(pos.size());
  for (const GEO_GarmentSeamLink &link : links) {
    if (!seam_link_ok(link, n)) {
      continue;
    }
    const double3 d = pos[link.vertex] - seam_target_pos(pos, link);
    const double length = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    const double stretch = length - link.rest_m;
    energy += 0.5 * link.stiffness_n_per_m * stretch * stretch;
  }
  return energy;
}

static void seam_links_gradient(const Span<double3> pos,
                                const Span<GEO_GarmentSeamLink> links,
                                const Span<int> compact,
                                MutableSpan<double> g)
{
  const int n = int(pos.size());
  for (const GEO_GarmentSeamLink &link : links) {
    if (!seam_link_ok(link, n)) {
      continue;
    }
    double3 delta = pos[link.vertex] - seam_target_pos(pos, link);
    const double length = std::sqrt(delta.x * delta.x + delta.y * delta.y + delta.z * delta.z);
    if (length < 1.0e-12) {
      continue;
    }
    const double scale = link.stiffness_n_per_m * (length - link.rest_m) / length;
    delta = double3(delta.x * scale, delta.y * scale, delta.z * scale);
    const double weights_vertex = 1.0;
    const double w0 = (link.target1 < 0) ? 1.0 : (1.0 - link.target_u);
    const double w1 = (link.target1 < 0) ? 0.0 : link.target_u;
    const int ids[3] = {link.vertex, link.target0, link.target1};
    const double sign[3] = {weights_vertex, -w0, -w1};
    for (int endpoint = 0; endpoint < 3; endpoint++) {
      if (ids[endpoint] < 0 || sign[endpoint] == 0.0) {
        continue;
      }
      const double3 contrib(delta.x * sign[endpoint], delta.y * sign[endpoint], delta.z * sign[endpoint]);
      const double comps[3] = {contrib.x, contrib.y, contrib.z};
      for (int axis = 0; axis < 3; axis++) {
        const int dof = compact[ids[endpoint] * 3 + axis];
        if (dof >= 0) {
          g[dof] += comps[axis];
        }
      }
    }
  }
}

/** Diagonal of the seam spring Hessian at rest length 0, for the legacy strategy. */
static void seam_links_hessian_diagonal(const Span<double3> /*pos*/,
                                        const Span<GEO_GarmentSeamLink> links,
                                        const Span<int> compact,
                                        const int n,
                                        Sparse &H)
{
  for (const GEO_GarmentSeamLink &link : links) {
    if (!seam_link_ok(link, n)) {
      continue;
    }
    const double w0 = (link.target1 < 0) ? 1.0 : (1.0 - link.target_u);
    const double w1 = (link.target1 < 0) ? 0.0 : link.target_u;
    const int ids[3] = {link.vertex, link.target0, link.target1};
    const double weight[3] = {1.0, w0, w1};
    for (int endpoint = 0; endpoint < 3; endpoint++) {
      if (ids[endpoint] < 0 || weight[endpoint] == 0.0) {
        continue;
      }
      const double diag = link.stiffness_n_per_m * weight[endpoint] * weight[endpoint];
      for (int axis = 0; axis < 3; axis++) {
        const int dof = compact[ids[endpoint] * 3 + axis];
        if (dof >= 0) {
          H.add(dof, dof, diag);
        }
      }
    }
  }
}

/**
 * Seam spring Hessian. The gap d = x_vertex - sum(w x_target) couples all three
 * endpoints with weights c = (1, -w0, -w1): the block of endpoints a, b is
 * c_a c_b K. K = k (n n^T + max(0, 1 - rest / |d|) (I - n n^T)) drops the
 * negative part of a compressed spring, so the block stays positive semidefinite.
 */
static void seam_links_hessian(const Span<double3> pos,
                               const Span<GEO_GarmentSeamLink> links,
                               const Span<int> compact,
                               const int n,
                               Sparse &H)
{
  for (const GEO_GarmentSeamLink &link : links) {
    if (!seam_link_ok(link, n)) {
      continue;
    }
    const double w0 = (link.target1 < 0) ? 1.0 : (1.0 - link.target_u);
    const double w1 = (link.target1 < 0) ? 0.0 : link.target_u;
    const int ids[3] = {link.vertex, link.target0, link.target1};
    const double coeff[3] = {1.0, -w0, -w1};
    const double k = link.stiffness_n_per_m;
    const double3 d = pos[link.vertex] - seam_target_pos(pos, link);
    const double length = std::sqrt(d.x * d.x + d.y * d.y + d.z * d.z);
    double block[3][3];
    if (length > 1.0e-12) {
      const double nv[3] = {d.x / length, d.y / length, d.z / length};
      const double lateral = std::max(0.0, 1.0 - link.rest_m / length);
      for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
          const double along = nv[i] * nv[j];
          block[i][j] = k * (along + lateral * ((i == j ? 1.0 : 0.0) - along));
        }
      }
    }
    else {
      /* A closed seam with zero rest length is k I in every direction. */
      for (int i = 0; i < 3; i++) {
        for (int j = 0; j < 3; j++) {
          block[i][j] = (i == j && link.rest_m <= 0.0) ? k : 0.0;
        }
      }
    }
    for (int a = 0; a < 3; a++) {
      if (ids[a] < 0 || coeff[a] == 0.0) {
        continue;
      }
      for (int b = 0; b < 3; b++) {
        if (ids[b] < 0 || coeff[b] == 0.0) {
          continue;
        }
        const double scale = coeff[a] * coeff[b];
        for (int i = 0; i < 3; i++) {
          const int row = compact[ids[a] * 3 + i];
          if (row < 0) {
            continue;
          }
          for (int j = 0; j < 3; j++) {
            const int col = compact[ids[b] * 3 + j];
            if (col >= 0) {
              H.add(row, col, scale * block[i][j]);
            }
          }
        }
      }
    }
  }
}

/**
 * Membrane block by central differences of the analytic gradient, over the
 * free columns only, halved into both triangles. The frozen thresholds were
 * measured with it.
 */
static void membrane_block_differenced(const double2 &rest0,
                                       const double2 &rest1,
                                       const double2 &rest2,
                                       const double3 &x0,
                                       const double3 &x1,
                                       const double3 &x2,
                                       const double grain_rad,
                                       const GEO_GarmentMaterial &material,
                                       const int local_dof[9],
                                       double r_block[81])
{
  std::fill(r_block, r_block + 81, 0.0);
  double3 p[3] = {x0, x1, x2};
  auto coord = [&](const int k) -> double & {
    double3 &corner = p[k / 3];
    return k % 3 == 0 ? corner.x : (k % 3 == 1 ? corner.y : corner.z);
  };
  auto local_grad = [&](double out[9]) {
    double3 g[3] = {double3(0.0), double3(0.0), double3(0.0)};
    GEO_garment_membrane_gradient(
        rest0, rest1, rest2, p[0], p[1], p[2], grain_rad, material, g[0], g[1], g[2]);
    for (int k = 0; k < 9; k++) {
      const double3 &v = g[k / 3];
      out[k] = k % 3 == 0 ? v.x : (k % 3 == 1 ? v.y : v.z);
    }
  };
  const double eps_m = 1.0e-7;
  for (int k = 0; k < 9; k++) {
    if (local_dof[k] < 0) {
      continue;
    }
    const double saved = coord(k);
    coord(k) = saved + eps_m;
    double gp[9];
    local_grad(gp);
    coord(k) = saved - eps_m;
    double gm[9];
    local_grad(gm);
    coord(k) = saved;
    for (int r = 0; r < 9; r++) {
      if (local_dof[r] < 0) {
        continue;
      }
      const double h = (gp[r] - gm[r]) / (2.0 * eps_m);
      r_block[r * 9 + k] += 0.5 * h;
      r_block[k * 9 + r] += 0.5 * h;
    }
  }
}

static void membrane_block_analytic(const double2 &rest0,
                                    const double2 &rest1,
                                    const double2 &rest2,
                                    const double3 &x0,
                                    const double3 &x1,
                                    const double3 &x2,
                                    const double grain_rad,
                                    const GEO_GarmentMaterial &material,
                                    const int /*local_dof*/[9],
                                    double r_block[81])
{
  GEO_garment_membrane_hessian(rest0, rest1, rest2, x0, x1, x2, grain_rad, material, r_block);
}

/** What a Newton linear solve may look at besides the system, and what it reports. */
struct NewtonSystemInfo {
  int ndof = 0;
  GEO_GarmentSolveReport *report = nullptr;
  bool bend_transverse = false;
  /** The solve has a body, several pieces, or start positions. */
  bool contact_dofs = false;
};

/**
 * Dense elimination up to a size, then 80 Jacobi-PCG steps. CG drops the beam
 * mode when a pivot is indefinite, so small and transverse systems go dense.
 */
static bool linear_solve_iterative(const Sparse &H,
                                   const Span<double> rhs,
                                   MutableSpan<double> r_dir,
                                   const NewtonSystemInfo &info)
{
  bool solved = false;
  if (info.contact_dofs && !info.bend_transverse && info.ndof > 0 && info.ndof <= 1500) {
    solved = dense_solve(H, rhs, r_dir);
  }
  if (info.bend_transverse && info.ndof > 0 && info.ndof <= 4000) {
    solved = dense_solve(H, rhs, r_dir);
  }
  if (!solved) {
    solved = cg_solve(H, rhs, r_dir, info.bend_transverse ? std::min(info.ndof, 2000) : 80);
  }
  return solved;
}

static bool linear_solve_direct(const Sparse &H,
                                const Span<double> rhs,
                                MutableSpan<double> r_dir,
                                const NewtonSystemInfo &info)
{
  if (info.ndof > 0 && newton_direction(H, rhs, r_dir, *info.report)) {
    return true;
  }
  return linear_solve_iterative(H, rhs, r_dir, info);
}

/**
 * One Newton strategy: how element Hessian blocks are made, how the system is
 * solved, and what a line search step must keep. The energy, and so the
 * equilibrium, is the same for every strategy.
 */
struct NewtonStrategy {
  void (*membrane_block)(const double2 &,
                         const double2 &,
                         const double2 &,
                         const double3 &,
                         const double3 &,
                         const double3 &,
                         double,
                         const GEO_GarmentMaterial &,
                         const int[9],
                         double[81]);
  /** Clamp each membrane and energy-differenced hinge block to positive semidefinite. */
  bool project_blocks;
  void (*seam_hessian)(Span<double3>, Span<GEO_GarmentSeamLink>, Span<int>, int, Sparse &);
  bool (*linear_solve)(const Sparse &, Span<double>, MutableSpan<double>, const NewtonSystemInfo &);
  /** Start each line search at twice the last accepted step instead of the full step. */
  bool adaptive_step;
  /**
   * After each step on a closed seam with compressed edges, try sine waves
   * along the normal. Exact Newton steps buckle the ease themselves.
   */
  bool ease_waves;
};

static const NewtonStrategy &newton_strategy(const GEO_GarmentNewtonStrategy kind)
{
  static const NewtonStrategy legacy = {membrane_block_differenced,
                                        false,
                                        seam_links_hessian_diagonal,
                                        linear_solve_iterative,
                                        false,
                                        true};
  static const NewtonStrategy direct = {
      membrane_block_analytic, true, seam_links_hessian, linear_solve_direct, true, false};
  return kind == GEO_GarmentNewtonStrategy::Direct ? direct : legacy;
}

static double plane_energy(const Span<double3> pos,
                           const Span<double3> anchor,
                           const Span<GEO_GarmentContactPlane> planes)
{
  double energy = 0.0;
  for (int i = 0; i < int(pos.size()); i++) {
    for (const GEO_GarmentContactPlane &plane : planes) {
      const double3 rel(pos[i].x - plane.origin.x, pos[i].y - plane.origin.y, pos[i].z - plane.origin.z);
      const double signed_distance = rel.x * plane.normal.x + rel.y * plane.normal.y +
                                     rel.z * plane.normal.z;
      const double pen = plane.thickness_m - signed_distance;
      if (!(pen > 0.0) || !(plane.stiffness_n_per_m > 0.0)) {
        continue;
      }
      energy += 0.5 * plane.stiffness_n_per_m * pen * pen;
      if (plane.friction > 0.0 && anchor.size() == pos.size()) {
        const double3 slip(pos[i].x - anchor[i].x, pos[i].y - anchor[i].y, pos[i].z - anchor[i].z);
        const double normal_slip = slip.x * plane.normal.x + slip.y * plane.normal.y +
                                   slip.z * plane.normal.z;
        const double3 tang(slip.x - plane.normal.x * normal_slip,
                           slip.y - plane.normal.y * normal_slip,
                           slip.z - plane.normal.z * normal_slip);
        const double kt = plane.friction * plane.stiffness_n_per_m * pen;
        energy += 0.5 * kt * (tang.x * tang.x + tang.y * tang.y + tang.z * tang.z);
      }
    }
  }
  return energy;
}

static void plane_gradient(const Span<double3> pos,
                           const Span<double3> anchor,
                           const Span<GEO_GarmentContactPlane> planes,
                           const Span<int> compact,
                           MutableSpan<double> g)
{
  for (int i = 0; i < int(pos.size()); i++) {
    for (const GEO_GarmentContactPlane &plane : planes) {
      const double3 rel(pos[i].x - plane.origin.x, pos[i].y - plane.origin.y, pos[i].z - plane.origin.z);
      const double signed_distance = rel.x * plane.normal.x + rel.y * plane.normal.y +
                                     rel.z * plane.normal.z;
      const double pen = plane.thickness_m - signed_distance;
      if (!(pen > 0.0) || !(plane.stiffness_n_per_m > 0.0)) {
        continue;
      }
      double3 grad(-plane.stiffness_n_per_m * pen * plane.normal.x,
                   -plane.stiffness_n_per_m * pen * plane.normal.y,
                   -plane.stiffness_n_per_m * pen * plane.normal.z);
      if (plane.friction > 0.0 && anchor.size() == pos.size()) {
        const double3 slip(pos[i].x - anchor[i].x, pos[i].y - anchor[i].y, pos[i].z - anchor[i].z);
        const double normal_slip = slip.x * plane.normal.x + slip.y * plane.normal.y +
                                   slip.z * plane.normal.z;
        const double3 tang(slip.x - plane.normal.x * normal_slip,
                           slip.y - plane.normal.y * normal_slip,
                           slip.z - plane.normal.z * normal_slip);
        const double kt = plane.friction * plane.stiffness_n_per_m * pen;
        grad.x += kt * tang.x;
        grad.y += kt * tang.y;
        grad.z += kt * tang.z;
      }
      const double comps[3] = {grad.x, grad.y, grad.z};
      for (int axis = 0; axis < 3; axis++) {
        const int dof = compact[i * 3 + axis];
        if (dof >= 0) {
          g[dof] += comps[axis];
        }
      }
    }
  }
}

static void enforce_pins(const Span<char> pin_x,
                         const Span<char> pin_y,
                         const Span<char> pin_z,
                         const Span<double3> target,
                         MutableSpan<double3> x)
{
  for (int i = 0; i < x.size(); i++) {
    if (pin_x[i]) {
      x[i].x = target[i].x;
    }
    if (pin_y[i]) {
      x[i].y = target[i].y;
    }
    if (pin_z[i]) {
      x[i].z = target[i].z;
    }
  }
}

static double dot3(const double3 &a, const double3 &b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

static double len3(const double3 &a)
{
  return std::sqrt(dot3(a, a));
}

static double3 cross3(const double3 &a, const double3 &b)
{
  return double3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

static double3 sub3(const double3 &a, const double3 &b)
{
  return double3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static void vertex_normals(const Span<double3> pos,
                           const Span<GEO_GarmentMeshTriangle> triangles,
                           MutableSpan<double3> normals)
{
  for (double3 &normal : normals) {
    normal = double3(0.0, 0.0, 0.0);
  }
  for (const GEO_GarmentMeshTriangle &tri : triangles) {
    const double3 c = cross3(sub3(pos[tri.v1], pos[tri.v0]), sub3(pos[tri.v2], pos[tri.v0]));
    normals[tri.v0] = double3(
        normals[tri.v0].x + c.x, normals[tri.v0].y + c.y, normals[tri.v0].z + c.z);
    normals[tri.v1] = double3(
        normals[tri.v1].x + c.x, normals[tri.v1].y + c.y, normals[tri.v1].z + c.z);
    normals[tri.v2] = double3(
        normals[tri.v2].x + c.x, normals[tri.v2].y + c.y, normals[tri.v2].z + c.z);
  }
  for (double3 &normal : normals) {
    const double length = len3(normal);
    if (length > 1.0e-16) {
      normal = double3(normal.x / length, normal.y / length, normal.z / length);
    }
    else {
      normal = double3(0.0, 0.0, 1.0);
    }
  }
}

/** Shorten or lengthen the in-plane edge so the 3D length matches the net,
 *  leaving the height (normal displacement) in place. */
static void project_edges_keep_height(const Span<GEO_GarmentMeshEdge> edges,
                                      const Span<char> pin_x,
                                      const Span<char> pin_y,
                                      const Span<char> pin_z,
                                      const Span<double3> target,
                                      MutableSpan<double3> x)
{
  auto fully_pinned = [&](const int index) {
    return pin_x[index] && pin_y[index] && pin_z[index];
  };
  for (int iter = 0; iter < 40; iter++) {
    double max_err = 0.0;
    for (const GEO_GarmentMeshEdge &edge : edges) {
      const int i = edge.v0;
      const int j = edge.v1;
      const double rest = GEO_garment_mm_to_m(edge.rest_length_mm);
      if (!(rest > 0.0)) {
        continue;
      }
      const double dx = x[j].x - x[i].x;
      const double dy = x[j].y - x[i].y;
      const double dz = x[j].z - x[i].z;
      const double horiz = std::sqrt(dx * dx + dy * dy);
      const double len = std::sqrt(horiz * horiz + dz * dz);
      max_err = std::max(max_err, std::abs(len - rest));
      const bool free_i = !fully_pinned(i);
      const bool free_j = !fully_pinned(j);
      if (!free_i && !free_j) {
        continue;
      }
      const double target_h2 = rest * rest - dz * dz;
      const double target_h = target_h2 > 0.0 ? std::sqrt(target_h2) : 0.0;
      if (!(horiz > 1.0e-12)) {
        continue;
      }
      const double delta_scale = target_h / horiz - 1.0;
      const double wx = dx * delta_scale;
      const double wy = dy * delta_scale;
      const double wi = (free_i && free_j) ? 0.5 : (free_i ? 1.0 : 0.0);
      const double wj = (free_i && free_j) ? 0.5 : (free_j ? 1.0 : 0.0);
      if (free_i && !pin_x[i]) {
        x[i].x -= wx * wi;
      }
      if (free_i && !pin_y[i]) {
        x[i].y -= wy * wi;
      }
      if (free_j && !pin_x[j]) {
        x[j].x += wx * wj;
      }
      if (free_j && !pin_y[j]) {
        x[j].y += wy * wj;
      }
    }
    if (max_err < 1.0e-12) {
      break;
    }
  }
  enforce_pins(pin_x, pin_y, pin_z, target, x);
}

/** Pull 3D edges toward the 2D net lengths. Bending may leave the plane; this
 *  keeps a fine mesh from paying membrane strain for that motion. */
static void project_edges_to_rest(const Span<GEO_GarmentMeshEdge> edges,
                                  const Span<char> pin_x,
                                  const Span<char> pin_y,
                                  const Span<char> pin_z,
                                  const Span<double3> target,
                                  MutableSpan<double3> x)
{
  auto fully_pinned = [&](const int index) {
    return pin_x[index] && pin_y[index] && pin_z[index];
  };
  for (int iter = 0; iter < 80; iter++) {
    double max_err = 0.0;
    for (const GEO_GarmentMeshEdge &edge : edges) {
      const int i = edge.v0;
      const int j = edge.v1;
      const double rest = GEO_garment_mm_to_m(edge.rest_length_mm);
      if (!(rest > 0.0)) {
        continue;
      }
      const double3 d = sub3(x[j], x[i]);
      const double len = len3(d);
      if (!(len > 1.0e-12)) {
        continue;
      }
      max_err = std::max(max_err, std::abs(len - rest));
      const bool free_i = !fully_pinned(i);
      const bool free_j = !fully_pinned(j);
      if (!free_i && !free_j) {
        continue;
      }
      const double wi = (free_i && free_j) ? 0.5 : (free_i ? 1.0 : 0.0);
      const double wj = (free_i && free_j) ? 0.5 : (free_j ? 1.0 : 0.0);
      const double corr = (len - rest) / len;
      if (free_i) {
        x[i].x += d.x * corr * wi;
        x[i].y += d.y * corr * wi;
        if (!pin_z[i]) {
          x[i].z += d.z * corr * wi;
        }
      }
      if (free_j) {
        x[j].x -= d.x * corr * wj;
        x[j].y -= d.y * corr * wj;
        if (!pin_z[j]) {
          x[j].z -= d.z * corr * wj;
        }
      }
      if (pin_x[i]) {
        x[i].x = target[i].x;
      }
      if (pin_y[i]) {
        x[i].y = target[i].y;
      }
      if (pin_z[i]) {
        x[i].z = target[i].z;
      }
      if (pin_x[j]) {
        x[j].x = target[j].x;
      }
      if (pin_y[j]) {
        x[j].y = target[j].y;
      }
      if (pin_z[j]) {
        x[j].z = target[j].z;
      }
    }
    if (max_err < 1.0e-11) {
      break;
    }
  }
  enforce_pins(pin_x, pin_y, pin_z, target, x);
}

/** Penalty per contacting face or edge, in N/m. Same scale as a body plane. */
constexpr double garment_contact_stiffness = 1.0e5;
/** Body contact matches the closed seam, so the air gap is not pulled through. */
constexpr double garment_body_contact_stiffness = 1.0e6;

static int64_t garment_cell_key(const int x, const int y, const int z)
{
  auto pack = [](const int v) -> int64_t {
    return int64_t(v + (1 << 20)) & int64_t((1 << 21) - 1);
  };
  return (pack(x) << 42) | (pack(y) << 21) | pack(z);
}

static void garment_tri_bounds(const double3 &a,
                               const double3 &b,
                               const double3 &c,
                               const double margin,
                               double3 &lo,
                               double3 &hi)
{
  lo = double3(std::min(a.x, std::min(b.x, c.x)) - margin,
               std::min(a.y, std::min(b.y, c.y)) - margin,
               std::min(a.z, std::min(b.z, c.z)) - margin);
  hi = double3(std::max(a.x, std::max(b.x, c.x)) + margin,
               std::max(a.y, std::max(b.y, c.y)) + margin,
               std::max(a.z, std::max(b.z, c.z)) + margin);
}

static bool garment_bounds_overlap(const double3 &lo0,
                                   const double3 &hi0,
                                   const double3 &lo1,
                                   const double3 &hi1)
{
  return lo0.x <= hi1.x && hi0.x >= lo1.x && lo0.y <= hi1.y && hi0.y >= lo1.y && lo0.z <= hi1.z &&
         hi0.z >= lo1.z;
}

static bool garment_tri_normal(const double3 &a, const double3 &b, const double3 &c, double3 &n)
{
  const double3 cr = cross3(sub3(b, a), sub3(c, a));
  const double len = len3(cr);
  if (!(len > 1.0e-14)) {
    return false;
  }
  n = double3(cr.x / len, cr.y / len, cr.z / len);
  return true;
}

static bool garment_tri_bary(const double3 &p,
                             const double3 &a,
                             const double3 &b,
                             const double3 &c,
                             const double3 &n,
                             double &sd,
                             double &u,
                             double &v,
                             double &w)
{
  sd = dot3(sub3(p, a), n);
  const double3 q(p.x - n.x * sd, p.y - n.y * sd, p.z - n.z * sd);
  const double area = dot3(cross3(sub3(b, a), sub3(c, a)), n);
  if (!(std::abs(area) > 1.0e-16)) {
    return false;
  }
  u = dot3(cross3(sub3(c, b), sub3(q, b)), n) / area;
  v = dot3(cross3(sub3(a, c), sub3(q, c)), n) / area;
  w = dot3(cross3(sub3(b, a), sub3(q, a)), n) / area;
  const double eps = 1.0e-4;
  return u >= -eps && v >= -eps && w >= -eps;
}

static bool garment_tris_share_vertex(const int a0,
                                      const int a1,
                                      const int a2,
                                      const int b0,
                                      const int b1,
                                      const int b2)
{
  return a0 == b0 || a0 == b1 || a0 == b2 || a1 == b0 || a1 == b1 || a1 == b2 || a2 == b0 ||
         a2 == b1 || a2 == b2;
}

/** Edge through a triangle interior. Matches the assembly face/edge query. */
static bool garment_segment_triangle(const double3 &a,
                                     const double3 &b,
                                     const double3 &v0,
                                     const double3 &v1,
                                     const double3 &v2,
                                     double &t,
                                     double &u,
                                     double &v)
{
  const double3 dir = sub3(b, a);
  const double3 e1 = sub3(v1, v0);
  const double3 e2 = sub3(v2, v0);
  const double3 p = cross3(dir, e2);
  const double det = dot3(e1, p);
  if (std::abs(det) < 1.0e-12) {
    return false;
  }
  const double inv = 1.0 / det;
  const double3 tvec = sub3(a, v0);
  u = dot3(tvec, p) * inv;
  if (u < -1.0e-8 || u > 1.0 + 1.0e-8) {
    return false;
  }
  const double3 q = cross3(tvec, e1);
  v = dot3(dir, q) * inv;
  if (v < -1.0e-8 || u + v > 1.0 + 1.0e-8) {
    return false;
  }
  t = dot3(e2, q) * inv;
  return t > 1.0e-6 && t < 1.0 - 1.0e-6;
}

static void garment_add_gap_penalty(const double gap,
                                    const double thickness,
                                    const double stiffness,
                                    const double3 &dir,
                                    const int *ids,
                                    const double *weights,
                                    const int count,
                                    const Span<int> compact,
                                    double &energy,
                                    MutableSpan<double> gradient,
                                    Sparse *hessian)
{
  const double pen = thickness - gap;
  if (!(pen > 0.0) || !(stiffness > 0.0)) {
    return;
  }
  energy += 0.5 * stiffness * pen * pen;
  const bool want_g = !gradient.is_empty();
  if (!want_g && hessian == nullptr) {
    return;
  }
  const double scale = stiffness * pen;
  for (int i = 0; i < count; i++) {
    if (ids[i] < 0 || weights[i] == 0.0) {
      continue;
    }
    const double3 g(-scale * weights[i] * dir.x,
                    -scale * weights[i] * dir.y,
                    -scale * weights[i] * dir.z);
    if (want_g) {
      const double comps[3] = {g.x, g.y, g.z};
      for (int axis = 0; axis < 3; axis++) {
        const int dof = compact[ids[i] * 3 + axis];
        if (dof >= 0) {
          gradient[dof] += comps[axis];
        }
      }
    }
  }
  if (hessian == nullptr) {
    return;
  }
  for (int i = 0; i < count; i++) {
    if (ids[i] < 0 || weights[i] == 0.0) {
      continue;
    }
    for (int j = 0; j < count; j++) {
      if (ids[j] < 0 || weights[j] == 0.0) {
        continue;
      }
      const double wij = stiffness * weights[i] * weights[j];
      for (int a = 0; a < 3; a++) {
        const int di = compact[ids[i] * 3 + a];
        if (di < 0) {
          continue;
        }
        const double da = a == 0 ? dir.x : (a == 1 ? dir.y : dir.z);
        for (int b = 0; b < 3; b++) {
          const int dj = compact[ids[j] * 3 + b];
          if (dj < 0) {
            continue;
          }
          const double db = b == 0 ? dir.x : (b == 1 ? dir.y : dir.z);
          hessian->add(di, dj, wij * da * db);
        }
      }
    }
  }
}

static void garment_add_stick_friction(const Span<double3> pos,
                                       const Span<double3> anchor,
                                       const int vertex,
                                       const double3 &dir,
                                       const double pen,
                                       const double stiffness,
                                       const double friction,
                                       const Span<int> compact,
                                       double &energy,
                                       MutableSpan<double> gradient,
                                       Sparse *hessian)
{
  if (!(friction > 0.0) || !(pen > 0.0) || vertex < 0 || anchor.size() != pos.size()) {
    return;
  }
  const double3 slip = sub3(pos[vertex], anchor[vertex]);
  const double along = dot3(slip, dir);
  const double3 tang(slip.x - dir.x * along, slip.y - dir.y * along, slip.z - dir.z * along);
  const double tlen2 = dot3(tang, tang);
  const double tlen = std::sqrt(std::max(tlen2, 0.0));
  const double fn = stiffness * pen;
  const double kt = friction * stiffness * pen;
  const double ft = kt * tlen;
  if (!GEO_garment_friction_sticks(fn, ft, friction)) {
    return;
  }
  energy += 0.5 * kt * tlen2;
  if (!gradient.is_empty()) {
    const double comps[3] = {kt * tang.x, kt * tang.y, kt * tang.z};
    for (int axis = 0; axis < 3; axis++) {
      const int dof = compact[vertex * 3 + axis];
      if (dof >= 0) {
        gradient[dof] += comps[axis];
      }
    }
  }
  if (hessian != nullptr) {
    for (int axis = 0; axis < 3; axis++) {
      const int dof = compact[vertex * 3 + axis];
      if (dof >= 0) {
        hessian->add(dof, dof, kt);
      }
    }
  }
}

/**
 * Face/edge repulsion. Torso triangles, another piece, and self triangles that
 * share no vertex push along the normal once the gap is inside the fabric
 * thickness. Coplanar same-side panels are not a fold, so a closed seam can
 * stay closer than the thickness. The pass condition is the face/edge query,
 * not a vertex spacing.
 */
static double garment_contact_energy(const Span<double3> pos,
                                     const Span<GEO_GarmentMeshTriangle> triangles,
                                     const Span<GEO_GarmentMeshEdge> edges,
                                     const Span<int> vertex_piece,
                                     const Span<double3> body_pos,
                                     const Span<int3> body_tris,
                                     const Span<double3> anchor,
                                     const double thickness,
                                     const double body_clearance,
                                     const double friction,
                                     const Span<int> compact,
                                     MutableSpan<double> gradient,
                                     Sparse *hessian,
                                     int2 *r_crossings = nullptr)
{
  if (r_crossings != nullptr) {
    *r_crossings = int2(0, 0);
  }
  if (!(thickness > 0.0) || pos.is_empty()) {
    return 0.0;
  }
  const double stiffness = garment_contact_stiffness;
  const double band = std::max(thickness * 8.0, 0.05);
  const double body_limit = thickness + std::max(0.0, body_clearance);
  const bool have_piece = vertex_piece.size() == pos.size();
  auto piece_of = [&](const int v) {
    return have_piece ? vertex_piece[v] : 0;
  };
  double energy = 0.0;

  struct ClothTri {
    int v0 = 0;
    int v1 = 0;
    int v2 = 0;
    int piece = 0;
    double3 a = double3(0.0, 0.0, 0.0);
    double3 b = double3(0.0, 0.0, 0.0);
    double3 c = double3(0.0, 0.0, 0.0);
    double3 n = double3(0.0, 0.0, 1.0);
    double3 lo = double3(0.0, 0.0, 0.0);
    double3 hi = double3(0.0, 0.0, 0.0);
    bool live = false;
  };
  const int ntri = int(triangles.size());
  Array<ClothTri> cloth(ntri);
  for (int i = 0; i < ntri; i++) {
    ClothTri &tri = cloth[i];
    tri.v0 = triangles[i].v0;
    tri.v1 = triangles[i].v1;
    tri.v2 = triangles[i].v2;
    if (tri.v0 < 0 || tri.v1 < 0 || tri.v2 < 0 || tri.v0 >= pos.size() || tri.v1 >= pos.size() ||
        tri.v2 >= pos.size())
    {
      continue;
    }
    tri.a = pos[tri.v0];
    tri.b = pos[tri.v1];
    tri.c = pos[tri.v2];
    tri.piece = piece_of(tri.v0);
    tri.live = garment_tri_normal(tri.a, tri.b, tri.c, tri.n);
    garment_tri_bounds(tri.a, tri.b, tri.c, thickness, tri.lo, tri.hi);
  }

  auto penalize_vertex_face = [&](const int vertex,
                                  const double3 &point,
                                  const double3 &a,
                                  const double3 &b,
                                  const double3 &c,
                                  const double3 &n,
                                  const int i0,
                                  const int i1,
                                  const int i2,
                                  const double limit) {
    double sd = 0.0;
    double u = 0.0;
    double v = 0.0;
    double w = 0.0;
    if (!garment_tri_bary(point, a, b, c, n, sd, u, v, w)) {
      return;
    }
    if (!(sd < limit) || !(sd > -band)) {
      return;
    }
    const int ids[4] = {vertex, i0, i1, i2};
    const double weights[4] = {1.0, -u, -v, -w};
    const double penalty = i0 < 0 ? garment_body_contact_stiffness : stiffness;
    garment_add_gap_penalty(
        sd, limit, penalty, n, ids, weights, 4, compact, energy, gradient, hessian);
    garment_add_stick_friction(pos,
                               anchor,
                               vertex,
                               n,
                               limit - sd,
                               penalty,
                               friction,
                               compact,
                               energy,
                               gradient,
                               hessian);
  };

  auto penalize_crossing = [&](const int e0,
                               const int e1,
                               const double3 &p0,
                               const double3 &p1,
                               const double3 &a,
                               const double3 &b,
                               const double3 &c,
                               const double3 &n,
                               const int i0,
                               const int i1,
                               const int i2,
                               const double limit) {
    double t = 0.0;
    double u = 0.0;
    double v = 0.0;
    if (!garment_segment_triangle(p0, p1, a, b, c, t, u, v)) {
      return;
    }
    if (r_crossings != nullptr) {
      /* A body triangle has no cloth corners. */
      if (i0 < 0) {
        r_crossings->x++;
      }
      else {
        r_crossings->y++;
      }
    }
    const double d0 = dot3(sub3(p0, a), n);
    const double d1 = dot3(sub3(p1, a), n);
    const int neg = d0 <= d1 ? e0 : e1;
    const double gap = d0 <= d1 ? d0 : d1;
    if (!(gap < limit) || !(gap > -band)) {
      return;
    }
    const double w0 = 1.0 - u - v;
    const int ids[5] = {neg, i0, i1, i2, -1};
    const double weights[5] = {1.0, -w0, -u, -v, 0.0};
    const double penalty = i0 < 0 ? garment_body_contact_stiffness : stiffness;
    garment_add_gap_penalty(
        gap, limit, penalty, n, ids, weights, 4, compact, energy, gradient, hessian);
  };

  /* Cloth vertices and edges in a uniform grid, so a body triangle only visits
   * the cells its band covers. The tests and penalties are the same as a full
   * scan; each item is visited once per triangle. */
  if (!body_tris.is_empty()) {
    const double body_cell = std::max(band, 0.02);
    auto body_cell_of = [&](const double value) { return int(std::floor(value / body_cell)); };
    Map<int64_t, Vector<int>> vertex_cells;
    Map<int64_t, Vector<int>> edge_cells;
    for (const int v : pos.index_range()) {
      vertex_cells
          .lookup_or_add_default(garment_cell_key(
              body_cell_of(pos[v].x), body_cell_of(pos[v].y), body_cell_of(pos[v].z)))
          .append(v);
    }
    for (const int e : edges.index_range()) {
      const GEO_GarmentMeshEdge &edge = edges[e];
      if (edge.v0 < 0 || edge.v1 < 0 || edge.v0 >= pos.size() || edge.v1 >= pos.size()) {
        continue;
      }
      const double3 &p0 = pos[edge.v0];
      const double3 &p1 = pos[edge.v1];
      for (int x = body_cell_of(std::min(p0.x, p1.x)); x <= body_cell_of(std::max(p0.x, p1.x)); x++) {
        for (int y = body_cell_of(std::min(p0.y, p1.y)); y <= body_cell_of(std::max(p0.y, p1.y)); y++) {
          for (int z = body_cell_of(std::min(p0.z, p1.z)); z <= body_cell_of(std::max(p0.z, p1.z));
               z++)
          {
            edge_cells.lookup_or_add_default(garment_cell_key(x, y, z)).append(e);
          }
        }
      }
    }
    Array<int> edge_seen(std::max<int64_t>(edges.size(), 1), -1);
    for (int bi = 0; bi < body_tris.size(); bi++) {
      const int3 &tri = body_tris[bi];
      if (tri.x < 0 || tri.y < 0 || tri.z < 0 || tri.x >= body_pos.size() ||
          tri.y >= body_pos.size() || tri.z >= body_pos.size())
      {
        continue;
      }
      const double3 &a = body_pos[tri.x];
      const double3 &b = body_pos[tri.y];
      const double3 &c = body_pos[tri.z];
      double3 n;
      if (!garment_tri_normal(a, b, c, n)) {
        continue;
      }
      double3 lo;
      double3 hi;
      garment_tri_bounds(a, b, c, band, lo, hi);
      for (int x = body_cell_of(lo.x); x <= body_cell_of(hi.x); x++) {
        for (int y = body_cell_of(lo.y); y <= body_cell_of(hi.y); y++) {
          for (int z = body_cell_of(lo.z); z <= body_cell_of(hi.z); z++) {
            const int64_t key = garment_cell_key(x, y, z);
            if (const Vector<int> *cell_vertices = vertex_cells.lookup_ptr(key)) {
              for (const int v : *cell_vertices) {
                const double3 &p = pos[v];
                if (p.x < lo.x || p.x > hi.x || p.y < lo.y || p.y > hi.y || p.z < lo.z ||
                    p.z > hi.z)
                {
                  continue;
                }
                penalize_vertex_face(v, p, a, b, c, n, -1, -1, -1, body_limit);
              }
            }
            if (const Vector<int> *cell_edges = edge_cells.lookup_ptr(key)) {
              for (const int e : *cell_edges) {
                if (edge_seen[e] == bi) {
                  continue;
                }
                edge_seen[e] = bi;
                const GEO_GarmentMeshEdge &edge = edges[e];
                penalize_crossing(
                    edge.v0, edge.v1, pos[edge.v0], pos[edge.v1], a, b, c, n, -1, -1, -1, body_limit);
              }
            }
          }
        }
      }
    }
  }

  const bool brute = ntri <= 400;
  Map<int64_t, Vector<int>> buckets;
  const double cell = std::max(thickness * 4.0, 0.01);
  auto cell_range = [&](const double3 &lo, const double3 &hi, int &x0, int &x1, int &y0, int &y1, int &z0, int &z1) {
    x0 = int(std::floor(lo.x / cell));
    x1 = int(std::floor(hi.x / cell));
    y0 = int(std::floor(lo.y / cell));
    y1 = int(std::floor(hi.y / cell));
    z0 = int(std::floor(lo.z / cell));
    z1 = int(std::floor(hi.z / cell));
  };
  if (!brute) {
    for (int i = 0; i < ntri; i++) {
      if (!cloth[i].live) {
        continue;
      }
      int x0, x1, y0, y1, z0, z1;
      cell_range(cloth[i].lo, cloth[i].hi, x0, x1, y0, y1, z0, z1);
      for (int x = x0; x <= x1; x++) {
        for (int y = y0; y <= y1; y++) {
          for (int z = z0; z <= z1; z++) {
            buckets.lookup_or_add_default(garment_cell_key(x, y, z)).append(i);
          }
        }
      }
    }
  }

  Array<int> seen(std::max(ntri, 1), -1);
  auto consider_pair = [&](const int ia, const int ib) {
    const ClothTri &A = cloth[ia];
    const ClothTri &B = cloth[ib];
    if (!A.live || !B.live) {
      return;
    }
    if (!garment_bounds_overlap(A.lo, A.hi, B.lo, B.hi)) {
      return;
    }
    const bool another = A.piece != B.piece;
    if (!another && garment_tris_share_vertex(A.v0, A.v1, A.v2, B.v0, B.v1, B.v2)) {
      return;
    }
    auto separated = [&](const ClothTri &T, const ClothTri &U) {
      const double d0 = dot3(sub3(T.a, U.a), U.n);
      const double d1 = dot3(sub3(T.b, U.a), U.n);
      const double d2 = dot3(sub3(T.c, U.a), U.n);
      const double nearest = std::min(d0, std::min(d1, d2));
      const double farthest = std::max(d0, std::max(d1, d2));
      return nearest > thickness || farthest < -band;
    };
    if (separated(A, B) && separated(B, A)) {
      return;
    }
    /* Same-side cloth may carry a shallow ease wrinkle. Only a deep stab is
     * repulsion. Opposing normals are a fold and use the full thickness band. */
    const double ndot = dot3(A.n, B.n);
    const bool facing = ndot < -0.05;
    const double deep = 0.008;
    const int av[3] = {A.v0, A.v1, A.v2};
    const double3 ap[3] = {A.a, A.b, A.c};
    const int bv[3] = {B.v0, B.v1, B.v2};
    const double3 bp[3] = {B.a, B.b, B.c};
    auto stabbed = [&](const double3 &p0, const double3 &p1, const double3 &origin, const double3 &n) {
      const double d0 = dot3(sub3(p0, origin), n);
      const double d1 = dot3(sub3(p1, origin), n);
      return std::min(d0, d1) < -deep;
    };
    if (ndot > 0.5) {
      for (int k = 0; k < 3; k++) {
        if (dot3(sub3(ap[k], B.a), B.n) < -deep) {
          penalize_vertex_face(av[k], ap[k], B.a, B.b, B.c, B.n, B.v0, B.v1, B.v2, thickness);
        }
        if (dot3(sub3(bp[k], A.a), A.n) < -deep) {
          penalize_vertex_face(bv[k], bp[k], A.a, A.b, A.c, A.n, A.v0, A.v1, A.v2, thickness);
        }
      }
    }
    else if (facing) {
      for (int k = 0; k < 3; k++) {
        penalize_vertex_face(av[k], ap[k], B.a, B.b, B.c, B.n, B.v0, B.v1, B.v2, thickness);
        penalize_vertex_face(bv[k], bp[k], A.a, A.b, A.c, A.n, A.v0, A.v1, A.v2, thickness);
      }
    }
    const int ae[3][2] = {{0, 1}, {1, 2}, {2, 0}};
    for (int e = 0; e < 3; e++) {
      const int i0 = ae[e][0];
      const int i1 = ae[e][1];
      if (ndot <= 0.5 || stabbed(ap[i0], ap[i1], B.a, B.n)) {
        penalize_crossing(
            av[i0], av[i1], ap[i0], ap[i1], B.a, B.b, B.c, B.n, B.v0, B.v1, B.v2, thickness);
      }
      if (ndot <= 0.5 || stabbed(bp[i0], bp[i1], A.a, A.n)) {
        penalize_crossing(
            bv[i0], bv[i1], bp[i0], bp[i1], A.a, A.b, A.c, A.n, A.v0, A.v1, A.v2, thickness);
      }
    }
  };

  if (brute) {
    for (int ia = 0; ia < ntri; ia++) {
      for (int ib = ia + 1; ib < ntri; ib++) {
        consider_pair(ia, ib);
      }
    }
  }
  else {
    for (int ia = 0; ia < ntri; ia++) {
      if (!cloth[ia].live) {
        continue;
      }
      int x0, x1, y0, y1, z0, z1;
      cell_range(cloth[ia].lo, cloth[ia].hi, x0, x1, y0, y1, z0, z1);
      for (int x = x0; x <= x1; x++) {
        for (int y = y0; y <= y1; y++) {
          for (int z = z0; z <= z1; z++) {
            const Vector<int> *bucket = buckets.lookup_ptr(garment_cell_key(x, y, z));
            if (bucket == nullptr) {
              continue;
            }
            for (const int ib : *bucket) {
              if (ib <= ia || seen[ib] == ia) {
                continue;
              }
              seen[ib] = ia;
              consider_pair(ia, ib);
            }
          }
        }
      }
    }
  }
  return energy;
}

GEO_GarmentSolveReport GEO_garment_solve(const GEO_GarmentSolveInput &input, Vector<double3> &r_position_m)
{
  GEO_GarmentSolveReport report;
  r_position_m.clear();
  if (input.mesh == nullptr || input.mesh->vertices.is_empty() || input.mesh->triangles.is_empty()) {
    return report;
  }
  /* Affine tests stay on the Newton energy. The other two integrators dress a garment. */
  if (!input.affine_boundary && input.settings.strategy == GEO_GarmentNewtonStrategy::XPBD) {
    return GEO_garment_solve_xpbd(input, r_position_m);
  }
  if (!input.affine_boundary && input.settings.strategy == GEO_GarmentNewtonStrategy::Projective) {
    return GEO_garment_solve_pd(input, r_position_m);
  }
  const GEO_GarmentMesh &mesh = *input.mesh;
  const int n = int(mesh.vertices.size());
  /* Warp direction of one triangle, from the net +X axis. */
  auto grain_of = [&](const GEO_GarmentMeshTriangle &tri) {
    if (!input.triangle_grain || (tri.warp_x == 0.0 && tri.warp_y == 0.0)) {
      return input.grain_rad;
    }
    return std::atan2(tri.warp_y, tri.warp_x);
  };
  report.source = input.material.source;
  report.calibration_version = input.material.calibration_version;
  report.profile_warp = input.material.warp_n_per_m;
  report.profile_bend = input.material.bend_n_m;
  report.uncalibrated = input.material.calibration_version == 0;

  Array<double2> rest(n);
  Array<double> mass(n);
  Array<double3> x(n);
  Array<char> pin_x(n, 0);
  Array<char> pin_y(n, 0);
  Array<char> pin_z(n, 0);
  const bool have_initial = input.initial_position_m.size() == n;
  for (int i = 0; i < n; i++) {
    rest[i] = double2(GEO_garment_mm_to_m(mesh.vertices[i].rest_mm_x),
                      GEO_garment_mm_to_m(mesh.vertices[i].rest_mm_y));
    mass[i] = mesh.vertices[i].mass_kg;
    if (have_initial) {
      x[i] = input.initial_position_m[i];
    }
    else {
      x[i] = double3(rest[i].x, rest[i].y, 0.0);
      if (input.affine_boundary) {
        x[i].x = input.affine[0] * rest[i].x + input.affine[1] * rest[i].y;
        x[i].y = input.affine[2] * rest[i].x + input.affine[3] * rest[i].y;
        x[i].z = 0.0;
        if (mesh.vertices[i].loop_index == 0) {
          pin_x[i] = pin_y[i] = pin_z[i] = 1;
        }
      }
    }
  }
  if (!have_initial) {
    double crease_x = 0.0;
    double crease_rad = 0.0;
    bool have_crease = false;
    for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
      if (!edge.crease) {
        continue;
      }
      crease_x = 0.5 * (rest[edge.v0].x + rest[edge.v1].x);
      crease_rad = edge.crease_rest_rad;
      have_crease = std::abs(crease_rad) > 1.0e-8;
      break;
    }
    if (have_crease) {
      const double c = std::cos(crease_rad);
      const double s = std::sin(crease_rad);
      for (int i = 0; i < n; i++) {
        if (pin_x[i] && pin_y[i] && pin_z[i]) {
          continue;
        }
        const double dx = rest[i].x - crease_x;
        if (dx <= 1.0e-8) {
          continue;
        }
        x[i].x = crease_x + dx * c;
        x[i].y = rest[i].y;
        x[i].z = -dx * s;
      }
    }
  }
  for (const int index : input.pin_xyz) {
    if (index >= 0 && index < n) {
      pin_x[index] = pin_y[index] = pin_z[index] = 1;
    }
  }
  for (const int index : input.pin_z) {
    if (index >= 0 && index < n) {
      pin_z[index] = 1;
    }
  }
  /* Transverse load is carried by hinge energy. Positions stay on the net
   * (or the prescribed crease) until the Newton step moves them. */
  bool transverse_load = input.gravity;
  if (input.force_n.size() == n) {
    for (int i = 0; i < n; i++) {
      if (input.force_n[i].z != 0.0) {
        transverse_load = true;
        break;
      }
    }
  }
  const bool bend_transverse = transverse_load && !input.affine_boundary;
  const Array<double3> target(x);

  Vector<Hinge> hinges;
  {
    Map<std::pair<int, int>, int> slot;
    struct Acc {
      int opp[2] = {-1, -1};
      double area[2] = {0.0, 0.0};
      int count = 0;
    };
    Vector<Acc> acc;
    for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
      const int vs[3] = {tri.v0, tri.v1, tri.v2};
      const double area_m2 = GEO_garment_mm2_to_m2(tri.rest_area_mm2);
      for (int e = 0; e < 3; e++) {
        const int a = vs[e];
        const int b = vs[(e + 1) % 3];
        const int opp = vs[(e + 2) % 3];
        const std::pair<int, int> key(std::min(a, b), std::max(a, b));
        int index = -1;
        if (slot.contains(key)) {
          index = slot.lookup(key);
        }
        else {
          index = int(acc.size());
          acc.append(Acc());
          slot.add_new(key, index);
        }
        if (acc[index].count < 2) {
          acc[index].opp[acc[index].count] = opp;
          acc[index].area[acc[index].count] = area_m2;
          acc[index].count++;
        }
      }
    }
    Map<std::pair<int, int>, double> crease_rest;
    for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
      if (!edge.crease) {
        continue;
      }
      crease_rest.add_new({std::min(edge.v0, edge.v1), std::max(edge.v0, edge.v1)}, edge.crease_rest_rad);
    }
    for (auto item : slot.items()) {
      const Acc &side = acc[item.value];
      if (side.count != 2) {
        continue;
      }
      Hinge hinge;
      hinge.v0 = item.key.first;
      hinge.v1 = item.key.second;
      hinge.a = side.opp[0];
      hinge.b = side.opp[1];
      hinge.area_a_m2 = side.area[0];
      hinge.area_b_m2 = side.area[1];
      const double dx = rest[hinge.v1].x - rest[hinge.v0].x;
      const double dy = rest[hinge.v1].y - rest[hinge.v0].y;
      hinge.rest_length_m = std::sqrt(dx * dx + dy * dy);
      if (crease_rest.contains(item.key)) {
        hinge.rest_rad = crease_rest.lookup(item.key);
      }
      hinges.append(hinge);
    }
  }

  Array<int> compact(n * 3, -1);
  Vector<int> dof_vertex;
  Vector<int> dof_axis;
  for (int i = 0; i < n; i++) {
    const char pins[3] = {pin_x[i], pin_y[i], pin_z[i]};
    for (int axis = 0; axis < 3; axis++) {
      if (pins[axis]) {
        continue;
      }
      compact[i * 3 + axis] = int(dof_vertex.size());
      dof_vertex.append(i);
      dof_axis.append(axis);
    }
  }
  const int ndof = int(dof_vertex.size());

  auto component = [](const double3 &p, const int axis) -> double {
    return axis == 0 ? p.x : (axis == 1 ? p.y : p.z);
  };
  auto set_component = [](double3 &p, const int axis, const double value) {
    if (axis == 0) {
      p.x = value;
    }
    else if (axis == 1) {
      p.y = value;
    }
    else {
      p.z = value;
    }
  };

  /* Per-element results. Elements run in parallel and are summed in mesh order,
   * so a solve repeats exactly. */
  const int tri_num = int(mesh.triangles.size());
  const int hinge_num = int(hinges.size());
  Array<double> tri_energy(tri_num);
  Array<double> hinge_energy(hinge_num);
  Array<std::array<double3, 3>> tri_grad(tri_num);
  Array<std::array<double3, 4>> hinge_grad(hinge_num);
  Array<std::array<double, 81>> tri_hessian(tri_num);
  Array<std::array<double, 144>> hinge_hessian(hinge_num);
  constexpr int element_grain = 64;

  const NewtonStrategy &strategy = newton_strategy(input.settings.strategy);
  /* Edge-triangle crossings of the last energy evaluation, and of the accepted positions. */
  int2 evaluated_crossings(0, 0);
  int2 crossings(0, 0);
  auto energy_of = [&](const Span<double3> pos) -> double {
    report.energy_evaluations++;
    threading::parallel_for(IndexRange(tri_num), element_grain, [&](const IndexRange range) {
      for (const int t : range) {
        const GEO_GarmentMeshTriangle &tri = mesh.triangles[t];
        GEO_GarmentStrain strain;
        tri_energy[t] = GEO_garment_triangle_strain(rest[tri.v0],
                                                    rest[tri.v1],
                                                    rest[tri.v2],
                                                    pos[tri.v0],
                                                    pos[tri.v1],
                                                    pos[tri.v2],
                                                    grain_of(tri),
                                                    strain) ?
                            GEO_garment_membrane_energy(strain, input.material) :
                            0.0;
      }
    });
    threading::parallel_for(IndexRange(hinge_num), element_grain, [&](const IndexRange range) {
      for (const int h : range) {
        const Hinge &hinge = hinges[h];
        hinge_energy[h] = GEO_garment_hinge_energy(pos[hinge.v0],
                                                   pos[hinge.v1],
                                                   pos[hinge.a],
                                                   pos[hinge.b],
                                                   hinge.rest_rad,
                                                   hinge.rest_length_m,
                                                   hinge.area_a_m2,
                                                   hinge.area_b_m2,
                                                   input.material.bend_n_m);
      }
    });
    double energy = 0.0;
    for (const double value : tri_energy) {
      energy += value;
    }
    for (const double value : hinge_energy) {
      energy += value;
    }
    for (int i = 0; i < n; i++) {
      if (input.gravity) {
        energy += mass[i] * 9.81 * pos[i].z;
      }
      if (input.force_n.size() == n) {
        energy -= input.force_n[i].x * pos[i].x + input.force_n[i].y * pos[i].y +
                  input.force_n[i].z * pos[i].z;
      }
      energy -= mass[i] * (input.accel_m_s2.x * pos[i].x + input.accel_m_s2.y * pos[i].y +
                           input.accel_m_s2.z * pos[i].z);
    }
    energy += seam_links_energy(pos, input.seam_links);
    energy += plane_energy(pos, input.friction_anchor_m, input.planes);
    energy += garment_contact_energy(pos,
                                     mesh.triangles,
                                     mesh.edges,
                                     input.vertex_piece,
                                     input.body_position_m,
                                     input.body_triangles,
                                     input.friction_anchor_m,
                                     input.material.thickness_m,
                                     input.body_clearance_m,
                                     input.material.friction,
                                     compact,
                                     MutableSpan<double>(),
                                     nullptr,
                                     &evaluated_crossings);
    return energy;
  };
  /* A trial is better when it lowers #reference and, if the strategy asks, adds no crossing. */
  auto improves = [&](const double trial_energy, const double reference) {
    return trial_energy < reference &&
           (!input.settings.keep_body_crossings || evaluated_crossings.x <= crossings.x) &&
           (!input.settings.keep_cloth_crossings || evaluated_crossings.y <= crossings.y);
  };

  auto gradient_of = [&](MutableSpan<double3> pos, MutableSpan<double> g) {
    std::fill(g.begin(), g.end(), 0.0);
    Array<double3> node(n, double3(0.0, 0.0, 0.0));
    threading::parallel_for(IndexRange(tri_num), element_grain, [&](const IndexRange range) {
      for (const int t : range) {
        const GEO_GarmentMeshTriangle &tri = mesh.triangles[t];
        std::array<double3, 3> &out = tri_grad[t];
        out.fill(double3(0.0, 0.0, 0.0));
        GEO_garment_membrane_gradient(rest[tri.v0],
                                      rest[tri.v1],
                                      rest[tri.v2],
                                      pos[tri.v0],
                                      pos[tri.v1],
                                      pos[tri.v2],
                                      grain_of(tri),
                                      input.material,
                                      out[0],
                                      out[1],
                                      out[2]);
      }
    });
    for (const int t : IndexRange(tri_num)) {
      const GEO_GarmentMeshTriangle &tri = mesh.triangles[t];
      const std::array<double3, 3> &tg = tri_grad[t];
      node[tri.v0] = double3(node[tri.v0].x + tg[0].x, node[tri.v0].y + tg[0].y, node[tri.v0].z + tg[0].z);
      node[tri.v1] = double3(node[tri.v1].x + tg[1].x, node[tri.v1].y + tg[1].y, node[tri.v1].z + tg[1].z);
      node[tri.v2] = double3(node[tri.v2].x + tg[2].x, node[tri.v2].y + tg[2].y, node[tri.v2].z + tg[2].z);
    }
    threading::parallel_for(IndexRange(hinge_num), element_grain, [&](const IndexRange range) {
      for (const int h : range) {
        const Hinge &hinge = hinges[h];
        std::array<double3, 4> &out = hinge_grad[h];
        out.fill(double3(0.0, 0.0, 0.0));
        GEO_garment_hinge_gradient(pos[hinge.v0],
                                   pos[hinge.v1],
                                   pos[hinge.a],
                                   pos[hinge.b],
                                   hinge.rest_rad,
                                   hinge.rest_length_m,
                                   hinge.area_a_m2,
                                   hinge.area_b_m2,
                                   input.material.bend_n_m,
                                   out[0],
                                   out[1],
                                   out[2],
                                   out[3]);
      }
    });
    for (const int h : IndexRange(hinge_num)) {
      const Hinge &hinge = hinges[h];
      const int vs[4] = {hinge.v0, hinge.v1, hinge.a, hinge.b};
      const std::array<double3, 4> &hgs = hinge_grad[h];
      for (int k = 0; k < 4; k++) {
        for (int axis = 0; axis < 3; axis++) {
          const int id = compact[vs[k] * 3 + axis];
          if (id >= 0) {
            g[id] += component(hgs[k], axis);
          }
        }
      }
    }
    for (int i = 0; i < n; i++) {
      double3 load(0.0, 0.0, 0.0);
      if (input.gravity) {
        load.z += mass[i] * 9.81;
      }
      if (input.force_n.size() == n) {
        load.x -= input.force_n[i].x;
        load.y -= input.force_n[i].y;
        load.z -= input.force_n[i].z;
      }
      load.x -= mass[i] * input.accel_m_s2.x;
      load.y -= mass[i] * input.accel_m_s2.y;
      load.z -= mass[i] * input.accel_m_s2.z;
      const double extra[3] = {node[i].x + load.x, node[i].y + load.y, node[i].z + load.z};
      for (int axis = 0; axis < 3; axis++) {
        const int id = compact[i * 3 + axis];
        if (id >= 0) {
          g[id] += extra[axis];
        }
      }
    }
    seam_links_gradient(pos, input.seam_links, compact, g);
    plane_gradient(pos, input.friction_anchor_m, input.planes, compact, g);
    garment_contact_energy(pos,
                           mesh.triangles,
                           mesh.edges,
                           input.vertex_piece,
                           input.body_position_m,
                           input.body_triangles,
                           input.friction_anchor_m,
                           input.material.thickness_m,
                           input.body_clearance_m,
                           input.material.friction,
                           compact,
                           g,
                           nullptr);
  };

  auto pack = [&](const Span<double3> pos, MutableSpan<double3> dst) {
    for (int i = 0; i < n; i++) {
      dst[i] = pos[i];
    }
  };

  Array<double> g(ndof, 0.0);
  Array<double3> pos(x);
  double energy = energy_of(pos);
  crossings = evaluated_crossings;
  if (ndof > 0) {
    gradient_of(pos, g);
  }
  double g0 = std::sqrt(std::max(dot_span(g, g), 0.0));
  /* One degree of freedom per vertex, along the surface normal. The hinge
   * Hessian is singular for pure sliding, so the transverse Newton system
   * is built in this reduced coordinate and then edges are projected back
   * to the 2D net length. */
  double last_bend_step = 1.0;
  auto bend_normal_step = [&]() -> bool {
    Array<double3> normals(n);
    vertex_normals(pos, mesh.triangles, normals);
    Array<int> reduced(n, -1);
    Vector<int> red_vertex;
    for (int i = 0; i < n; i++) {
      if (pin_x[i] && pin_y[i] && pin_z[i]) {
        continue;
      }
      if (pin_z[i]) {
        continue;
      }
      reduced[i] = int(red_vertex.size());
      red_vertex.append(i);
    }
    const int m = int(red_vertex.size());
    if (m == 0) {
      return false;
    }
    Array<double> g_mem(ndof, 0.0);
    for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
      double3 g0v(0.0, 0.0, 0.0);
      double3 g1v(0.0, 0.0, 0.0);
      double3 g2v(0.0, 0.0, 0.0);
      GEO_garment_membrane_gradient(rest[tri.v0],
                                    rest[tri.v1],
                                    rest[tri.v2],
                                    pos[tri.v0],
                                    pos[tri.v1],
                                    pos[tri.v2],
                                    grain_of(tri),
                                    input.material,
                                    g0v,
                                    g1v,
                                    g2v);
      const double3 gs[3] = {g0v, g1v, g2v};
      const int vs[3] = {tri.v0, tri.v1, tri.v2};
      for (int k = 0; k < 9; k++) {
        const int dof = compact[vs[k / 3] * 3 + (k % 3)];
        if (dof >= 0) {
          g_mem[dof] += component(gs[k / 3], k % 3);
        }
      }
    }
    Array<double3> bend_g(n, double3(0.0, 0.0, 0.0));
    for (int dof = 0; dof < ndof; dof++) {
      const int vertex = dof_vertex[dof];
      const double value = component(bend_g[vertex], dof_axis[dof]) + (g[dof] - g_mem[dof]);
      set_component(bend_g[vertex], dof_axis[dof], value);
    }
    Array<double> rhs(m, 0.0);
    for (int r = 0; r < m; r++) {
      const int vertex = red_vertex[r];
      rhs[r] = -dot3(bend_g[vertex], normals[vertex]);
    }
    Sparse Hn;
    Hn.init(m);
    const double eps = 1.0e-6;
    for (const Hinge &hinge : hinges) {
      const int vs[4] = {hinge.v0, hinge.v1, hinge.a, hinge.b};
      int local[4];
      int count = 0;
      for (int k = 0; k < 4; k++) {
        local[k] = reduced[vs[k]];
        if (local[k] >= 0) {
          count++;
        }
      }
      if (count == 0) {
        continue;
      }
      auto hinge_at = [&]() {
        return GEO_garment_hinge_energy(pos[hinge.v0],
                                        pos[hinge.v1],
                                        pos[hinge.a],
                                        pos[hinge.b],
                                        hinge.rest_rad,
                                        hinge.rest_length_m,
                                        hinge.area_a_m2,
                                        hinge.area_b_m2,
                                        input.material.bend_n_m);
      };
      const double e0 = hinge_at();
      double e_plus[4];
      double e_minus[4];
      for (int k = 0; k < 4; k++) {
        if (local[k] < 0) {
          continue;
        }
        const int vertex = vs[k];
        const double3 saved = pos[vertex];
        pos[vertex] = double3(saved.x + normals[vertex].x * eps,
                              saved.y + normals[vertex].y * eps,
                              saved.z + normals[vertex].z * eps);
        e_plus[k] = hinge_at();
        pos[vertex] = double3(saved.x - normals[vertex].x * eps,
                              saved.y - normals[vertex].y * eps,
                              saved.z - normals[vertex].z * eps);
        e_minus[k] = hinge_at();
        pos[vertex] = saved;
        const double h = (e_plus[k] + e_minus[k] - 2.0 * e0) / (eps * eps);
        Hn.add(local[k], local[k], h);
      }
      for (int r = 0; r < 4; r++) {
        if (local[r] < 0) {
          continue;
        }
        for (int k = r + 1; k < 4; k++) {
          if (local[k] < 0) {
            continue;
          }
          const int vr = vs[r];
          const int vk = vs[k];
          const double3 sr = pos[vr];
          const double3 sk = pos[vk];
          pos[vr] = double3(sr.x + normals[vr].x * eps, sr.y + normals[vr].y * eps, sr.z + normals[vr].z * eps);
          pos[vk] = double3(sk.x + normals[vk].x * eps, sk.y + normals[vk].y * eps, sk.z + normals[vk].z * eps);
          const double e11 = hinge_at();
          pos[vr] = sr;
          pos[vk] = sk;
          const double h = (e11 - e_plus[r] - e_plus[k] + e0) / (eps * eps);
          Hn.add(local[r], local[k], h);
          Hn.add(local[k], local[r], h);
        }
      }
    }
    for (int i = 0; i < m; i++) {
      const double d = Hn.diag(i);
      Hn.add(i, i, 1.0e-8 * std::max(std::abs(d), 1.0));
    }
    Array<double> step_n(m, 0.0);
    bool solved_n = false;
    if (m <= 1200) {
      solved_n = dense_solve(Hn, rhs, step_n);
    }
    if (!solved_n) {
      solved_n = cg_solve(Hn, rhs, step_n, std::min(m, 400));
    }
    if (!solved_n) {
      for (int i = 0; i < m; i++) {
        step_n[i] = rhs[i] / std::max(std::abs(Hn.diag(i)), 1.0e-8);
      }
    }
    double max_abs = 0.0;
    for (int i = 0; i < m; i++) {
      max_abs = std::max(max_abs, std::abs(step_n[i]));
    }
    if (max_abs > 0.05) {
      const double cap = 0.05 / max_abs;
      for (int i = 0; i < m; i++) {
        step_n[i] *= cap;
      }
      max_abs = 0.05;
    }
    double scale = 1.0;
    for (int ls = 0; ls < 12; ls++) {
      Array<double3> trial(pos);
      for (int r = 0; r < m; r++) {
        const int vertex = red_vertex[r];
        const double along = scale * step_n[r];
        trial[vertex].x += normals[vertex].x * along;
        trial[vertex].y += normals[vertex].y * along;
        trial[vertex].z += normals[vertex].z * along;
      }
      project_edges_keep_height(mesh.edges, pin_x, pin_y, pin_z, target, trial);
      const double trial_energy = energy_of(trial);
      if (trial_energy < energy) {
        pack(trial, pos);
        energy = trial_energy;
        last_bend_step = max_abs * scale;
        return true;
      }
      scale *= 0.5;
    }
    last_bend_step = 1.0;
    return false;
  };
  const double dt = std::max(input.settings.dt_s, 1.0e-6);
  double lambda = 1.0e-6 / (dt * dt);
  double step_hint = 1.0;
  int used = 0;
  bool converged = ndof == 0;
  for (; used < input.settings.max_iterations; used++) {
    if (input.stop != nullptr && *input.stop) {
      report.cancelled = true;
      break;
    }
    const double gn = std::sqrt(std::max(dot_span(g, g), 0.0));
    if (gn <= input.settings.residual_abs || (g0 > 0.0 && gn <= input.settings.residual_rel * g0)) {
      converged = true;
      break;
    }
    /* Settle the large normal motion first, then polish in xyz. A coarse
     * drape can keep taking normal steps for every iteration and never
     * drive the residual down, so leave the second half for that polish. */
    if (bend_transverse && last_bend_step > 1.0e-4 &&
        used < std::max(input.settings.max_iterations / 2, 1))
    {
      if (!bend_normal_step()) {
        last_bend_step = 0.0;
      }
      else {
        gradient_of(pos, g);
        if (last_bend_step > 1.0e-4) {
          continue;
        }
      }
    }
    const double assemble_start = garment_clock_s();
    Sparse H;
    H.init(ndof);
    /* In-plane warp, weft, and shear stay on the membrane Hessian. */
    threading::parallel_for(IndexRange(tri_num), element_grain, [&](const IndexRange range) {
      for (const int t : range) {
        const GEO_GarmentMeshTriangle &tri = mesh.triangles[t];
        const int vs[3] = {tri.v0, tri.v1, tri.v2};
        int local_dof[9];
        for (int k = 0; k < 9; k++) {
          local_dof[k] = compact[vs[k / 3] * 3 + (k % 3)];
        }
        strategy.membrane_block(rest[tri.v0],
                                rest[tri.v1],
                                rest[tri.v2],
                                pos[tri.v0],
                                pos[tri.v1],
                                pos[tri.v2],
                                grain_of(tri),
                                input.material,
                                local_dof,
                                tri_hessian[t].data());
        /* The transverse polish needs the exact curvature of the soft modes. */
        if (strategy.project_blocks && !bend_transverse) {
          project_psd<9>(tri_hessian[t].data());
        }
      }
    });
    for (const int t : IndexRange(tri_num)) {
      const GEO_GarmentMeshTriangle &tri = mesh.triangles[t];
      const int vs[3] = {tri.v0, tri.v1, tri.v2};
      int local_dof[9];
      for (int k = 0; k < 9; k++) {
        local_dof[k] = compact[vs[k / 3] * 3 + (k % 3)];
      }
      const std::array<double, 81> &block = tri_hessian[t];
      for (int r = 0; r < 9; r++) {
        if (local_dof[r] < 0) {
          continue;
        }
        for (int k = 0; k < 9; k++) {
          if (local_dof[k] >= 0) {
            H.add(local_dof[r], local_dof[k], block[r * 9 + k]);
          }
        }
      }
    }
    threading::parallel_for(IndexRange(hinge_num), element_grain, [&](const IndexRange range) {
      for (const int h : range) {
        const Hinge &hinge = hinges[h];
        const int vs[4] = {hinge.v0, hinge.v1, hinge.a, hinge.b};
        int local_dof[12];
        for (int k = 0; k < 12; k++) {
          local_dof[k] = compact[vs[k / 3] * 3 + (k % 3)];
        }
        const std::array<double3, 4> corners = {pos[vs[0]], pos[vs[1]], pos[vs[2]], pos[vs[3]]};
        if (bend_transverse) {
          hinge_hessian_from_gradient(
              hinge, corners, input.material.bend_n_m, local_dof, hinge_hessian[h].data());
        }
        else {
          hinge_hessian_from_energy(
              hinge, corners, input.material.bend_n_m, local_dof, hinge_hessian[h].data());
          if (strategy.project_blocks) {
            project_psd<12>(hinge_hessian[h].data());
          }
        }
      }
    });
    for (const int h : IndexRange(hinge_num)) {
      const Hinge &hinge = hinges[h];
      const int vs[4] = {hinge.v0, hinge.v1, hinge.a, hinge.b};
      int local_dof[12];
      for (int k = 0; k < 12; k++) {
        local_dof[k] = compact[vs[k / 3] * 3 + (k % 3)];
      }
      const std::array<double, 144> &block = hinge_hessian[h];
      for (int r = 0; r < 12; r++) {
        if (local_dof[r] < 0) {
          continue;
        }
        for (int k = 0; k < 12; k++) {
          if (local_dof[k] >= 0) {
            H.add(local_dof[r], local_dof[k], block[r * 12 + k]);
          }
        }
      }
    }
    strategy.seam_hessian(pos, input.seam_links, compact, n, H);
    for (int i = 0; i < n; i++) {
      for (const GEO_GarmentContactPlane &plane : input.planes) {
        const double3 rel(pos[i].x - plane.origin.x, pos[i].y - plane.origin.y, pos[i].z - plane.origin.z);
        const double signed_distance = rel.x * plane.normal.x + rel.y * plane.normal.y +
                                       rel.z * plane.normal.z;
        if (plane.thickness_m - signed_distance > 0.0 && plane.stiffness_n_per_m > 0.0) {
          for (int axis = 0; axis < 3; axis++) {
            const int dof = compact[i * 3 + axis];
            if (dof >= 0) {
              H.add(dof, dof, plane.stiffness_n_per_m);
            }
          }
        }
      }
    }
    garment_contact_energy(pos,
                           mesh.triangles,
                           mesh.edges,
                           input.vertex_piece,
                           input.body_position_m,
                           input.body_triangles,
                           input.friction_anchor_m,
                           input.material.thickness_m,
                           input.body_clearance_m,
                           input.material.friction,
                           compact,
                           MutableSpan<double>(),
                           &H);
    for (int i = 0; i < ndof; i++) {
      const double d = H.diag(i);
      /* Diagonal damping proportional to the membrane diagonal freezes the
       * soft bending modes, so the transverse polish never reaches the
       * residual test. Keep only a tiny floor there. */
      const double reg = bend_transverse ? 1.0e-12 * std::max(std::abs(d), 1.0) :
                                           lambda * std::max(std::abs(d), 1.0e-8);
      H.add(i, i, reg);
    }

    Array<double> dir(ndof, 0.0);
    Array<double> rhs(ndof);
    for (int i = 0; i < ndof; i++) {
      rhs[i] = -g[i];
    }
    const double linear_start = garment_clock_s();
    report.assemble_s += linear_start - assemble_start;
    NewtonSystemInfo info;
    info.ndof = ndof;
    info.report = &report;
    info.bend_transverse = bend_transverse;
    info.contact_dofs = !input.body_triangles.is_empty() || input.vertex_piece.size() == n ||
                        input.initial_position_m.size() == n;
    bool solved = strategy.linear_solve(H, rhs, dir, info);
    const double search_start = garment_clock_s();
    report.linear_s += search_start - linear_start;
    auto bend_coeff = [&](const int dof) {
      return g[dof];
    };
    double slope = 0.0;
    for (int i = 0; i < ndof; i++) {
      slope += bend_coeff(i) * dir[i];
    }
    if (!solved || !(slope < 0.0)) {
      for (int i = 0; i < ndof; i++) {
        dir[i] = -bend_coeff(i) / std::max(std::abs(H.diag(i)), 1.0e-8);
      }
      if (bend_transverse) {
        double max_abs = 0.0;
        for (int d = 0; d < ndof; d++) {
          max_abs = std::max(max_abs, std::abs(dir[d]));
        }
        if (max_abs > 0.02) {
          const double cap = 0.02 / max_abs;
          for (int d = 0; d < ndof; d++) {
            dir[d] *= cap;
          }
        }
      }
      slope = 0.0;
      for (int i = 0; i < ndof; i++) {
        slope += bend_coeff(i) * dir[i];
      }
    }
    bool accepted = false;
    double step = strategy.adaptive_step ? step_hint : 1.0;
    if (input.settings.max_step_m > 0.0) {
      Array<double3> move(n, double3(0.0, 0.0, 0.0));
      for (int d = 0; d < ndof; d++) {
        set_component(move[dof_vertex[d]], dof_axis[d], dir[d]);
      }
      double longest = 0.0;
      for (const double3 &m : move) {
        longest = std::max(longest, len3(m));
      }
      if (longest * step > input.settings.max_step_m) {
        step = input.settings.max_step_m / longest;
      }
    }
    for (int ls = 0; ls < 18 && slope < 0.0; ls++) {
      Array<double3> trial(pos);
      for (int d = 0; d < ndof; d++) {
        const double value = component(trial[dof_vertex[d]], dof_axis[d]) + step * dir[d];
        set_component(trial[dof_vertex[d]], dof_axis[d], value);
      }
      if (bend_transverse && last_bend_step > 1.0e-4) {
        project_edges_to_rest(mesh.edges, pin_x, pin_y, pin_z, target, trial);
      }
      else {
        enforce_pins(pin_x, pin_y, pin_z, target, trial);
      }
      const double trial_energy = energy_of(trial);
      report.newton_trials++;
      if (improves(trial_energy, energy)) {
        pack(trial, pos);
        energy = trial_energy;
        crossings = evaluated_crossings;
        accepted = true;
        step_hint = std::min(1.0, 2.0 * step);
        break;
      }
      step *= 0.5;
    }
    if (!bend_transverse && input.settings.settle_search) {
      double max_z = 0.0;
      for (int d = 0; d < ndof; d++) {
        if (dof_axis[d] == 2) {
          max_z = std::max(max_z, std::abs(g[d]));
        }
      }
      const double cap = 0.008;
      double scale = max_z > 0.0 ? cap / max_z : 0.0;
      for (int ls = 0; ls < 10 && scale > 0.0; ls++) {
        Array<double3> trial(pos);
        for (int d = 0; d < ndof; d++) {
          if (dof_axis[d] != 2) {
            continue;
          }
          trial[dof_vertex[d]].z -= scale * g[d];
        }
        for (int relax = 0; relax < 4; relax++) {
          for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
            const int i = edge.v0;
            const int j = edge.v1;
            const double rest_len = GEO_garment_mm_to_m(edge.rest_length_mm);
            if (!(rest_len > 0.0)) {
              continue;
            }
            const double dx = trial[j].x - trial[i].x;
            const double dy = trial[j].y - trial[i].y;
            const double dz = trial[j].z - trial[i].z;
            const double len = std::sqrt(dx * dx + dy * dy + dz * dz);
            if (!(len > 1.0e-12)) {
              continue;
            }
            const double corr = 0.5 * (len - rest_len) / len;
            const double3 shift(dx * corr, dy * corr, dz * corr);
            if (!(pin_x[i] && pin_y[i] && pin_z[i])) {
              trial[i].x += shift.x;
              trial[i].y += shift.y;
              trial[i].z += shift.z;
            }
            if (!(pin_x[j] && pin_y[j] && pin_z[j])) {
              trial[j].x -= shift.x;
              trial[j].y -= shift.y;
              trial[j].z -= shift.z;
            }
          }
        }
        enforce_pins(pin_x, pin_y, pin_z, target, trial);
        const double trial_energy = energy_of(trial);
        report.settle_trials++;
        if (improves(trial_energy, energy)) {
          pack(trial, pos);
          energy = trial_energy;
          crossings = evaluated_crossings;
          accepted = true;
          report.settle_accepted++;
          break;
        }
        scale *= 0.5;
      }
    }
    report.line_search_s += garment_clock_s() - search_start;
    if (!accepted) {
      lambda *= 10.0;
      if (lambda > 1.0e6) {
        break;
      }
      continue;
    }
    /* Seam ease: once the seam has closed, try a few normal waves so extra
     * pattern length bends out of plane instead of staying as membrane crush.
     * Seam vertices are put back, so the gap does not open. */
    const double wave_start = garment_clock_s();
    if (strategy.ease_waves && !input.seam_links.is_empty() && !input.affine_boundary) {
      double gap = 0.0;
      for (const GEO_GarmentSeamLink &link : input.seam_links) {
        if (!seam_link_ok(link, n)) {
          continue;
        }
        gap = std::max(gap, len3(sub3(pos[link.vertex], seam_target_pos(pos, link))));
      }
      double max_comp = 0.0;
      for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
        const double rest_len = GEO_garment_mm_to_m(edge.rest_length_mm);
        if (!(rest_len > 0.0)) {
          continue;
        }
        const double len = len3(sub3(pos[edge.v1], pos[edge.v0]));
        max_comp = std::max(max_comp, (rest_len - len) / rest_len);
      }
      if (gap < 0.001 && max_comp > 0.02) {
        Array<char> seam_v(n, 0);
        for (const GEO_GarmentSeamLink &link : input.seam_links) {
          if (!seam_link_ok(link, n)) {
            continue;
          }
          seam_v[link.vertex] = 1;
          seam_v[link.target0] = 1;
          if (link.target1 >= 0 && link.target1 < n) {
            seam_v[link.target1] = 1;
          }
        }
        double min_x = rest[0].x;
        double max_x = rest[0].x;
        for (int i = 1; i < n; i++) {
          min_x = std::min(min_x, rest[i].x);
          max_x = std::max(max_x, rest[i].x);
        }
        const double span = std::max(max_x - min_x, 1.0e-9);
        Array<double3> normals(n);
        vertex_normals(pos, mesh.triangles, normals);
        Array<double3> best(pos);
        double best_energy = energy;
        int2 best_crossings = crossings;
        const double pi = 3.14159265358979323846;
        const double amps[3] = {0.002, 0.004, 0.008};
        for (int waves = 1; waves <= 4; waves++) {
          for (const double amp : amps) {
            Array<double3> trial(pos);
            for (int i = 0; i < n; i++) {
              if (seam_v[i] || (pin_x[i] && pin_y[i] && pin_z[i])) {
                continue;
              }
              const double u = (rest[i].x - min_x) / span;
              const double lift = amp * std::sin(double(waves) * pi * u);
              trial[i].x += normals[i].x * lift;
              trial[i].y += normals[i].y * lift;
              trial[i].z += normals[i].z * lift;
            }
            project_edges_to_rest(mesh.edges, pin_x, pin_y, pin_z, target, trial);
            for (int i = 0; i < n; i++) {
              if (seam_v[i]) {
                trial[i] = pos[i];
              }
            }
            enforce_pins(pin_x, pin_y, pin_z, target, trial);
            const double trial_energy = energy_of(trial);
            if (improves(trial_energy, best_energy)) {
              best_energy = trial_energy;
              best_crossings = evaluated_crossings;
              pack(trial, best);
            }
          }
        }
        if (best_energy < energy) {
          pack(best, pos);
          energy = best_energy;
          crossings = best_crossings;
        }
      }
    }
    report.wave_s += garment_clock_s() - wave_start;
    lambda = std::max(1.0e-6 / (dt * dt), lambda * 0.3);
    const double gradient_start = garment_clock_s();
    gradient_of(pos, g);
    report.gradient_s += garment_clock_s() - gradient_start;
  }
  const double residual = std::sqrt(std::max(dot_span(g, g), 0.0));
  if (!converged) {
    converged = residual <= input.settings.residual_abs ||
                (g0 > 0.0 && residual <= input.settings.residual_rel * g0);
  }
  enforce_pins(pin_x, pin_y, pin_z, target, pos);

  double area_sum = 0.0;
  double warp_sum = 0.0;
  double weft_sum = 0.0;
  double shear_sum = 0.0;
  for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
    GEO_GarmentStrain strain;
    if (!GEO_garment_triangle_strain(rest[tri.v0],
                                     rest[tri.v1],
                                     rest[tri.v2],
                                     pos[tri.v0],
                                     pos[tri.v1],
                                     pos[tri.v2],
                                     grain_of(tri),
                                     strain))
    {
      continue;
    }
    area_sum += strain.area_m2;
    warp_sum += strain.warp * strain.area_m2;
    weft_sum += strain.weft * strain.area_m2;
    shear_sum += strain.shear * strain.area_m2;
  }
  report.converged = converged;
  report.iterations = used;
  report.residual = residual;
  report.energy = energy;
  if (area_sum > 0.0) {
    report.warp_strain = warp_sum / area_sum;
    report.weft_strain = weft_sum / area_sum;
    report.shear_strain = shear_sum / area_sum;
  }
  r_position_m.reserve(n);
  for (int i = 0; i < n; i++) {
    r_position_m.append(pos[i]);
  }
  report.float_error_m = GEO_garment_float_roundtrip_error(r_position_m);
  return report;
}

}  // namespace blender::geometry
