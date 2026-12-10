/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Projective dynamics for a garment. Each relaxation step predicts with dt^2 *
 * acceleration, then alternates local projections and contact-constrained global
 * solves with that prediction fixed. Sweeps and endpoint projection guard the body surface.
 * Seam vertices
 * stay free; only user pins are fixed. The projection weights are not Newton's
 * Hessian. The grain-frame distance potentials match small strains but are not Green strain.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <memory>
#include <utility>
#include <vector>

#include <Eigen/Cholesky>
#include <Eigen/Sparse>
#include <Eigen/SparseCholesky>

#include "BLI_array.hh"
#include "BLI_kdopbvh.hh"
#include "BLI_map.hh"
#include "BLI_time.hh"

#include "GEO_garment_assembly.hh"
#include "GEO_garment_dynamics.hh"
#include "GEO_garment_material.hh"

#include "garment_solver_contact.hh"

namespace blender::geometry {
namespace {

using garment_contact::body_push;
using garment_contact::BodySurface;
using garment_contact::build_body_surface;
using garment_contact::nearest_skin;
using garment_contact::SkinHit;
using garment_contact::sweep_body;

struct TriRef {
  int v[3] = {0, 0, 0};
  double a[3] = {0.0, 0.0, 0.0};
  double b[3] = {0.0, 0.0, 0.0};
  double area = 0.0;
  double warp_weight = 0.0;
  double weft_weight = 0.0;
  double shear_weight = 0.0;
  double grain = 0.0;
  bool ok = false;
};

struct HingeRef {
  int v0 = 0;
  int v1 = 0;
  int a = 0;
  int b = 0;
  double rest_rad = 0.0;
  double rest_length_m = 0.0;
  double area_a = 0.0;
  double area_b = 0.0;
  double weight = 0.0;
};

/** Seam whose target lies on an edge, so the global row couples three vertices. */
struct SeamSpan {
  int vertex = 0;
  int target0 = 0;
  int target1 = 0;
  double u = 0.0;
  double weight = 0.0;
  double rest_m = 0.0;
};

static double3 cross3(const double3 &a, const double3 &b)
{
  return double3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
}

static double dot3(const double3 &a, const double3 &b)
{
  return a.x * b.x + a.y * b.y + a.z * b.z;
}

static double len3(const double3 &a)
{
  return std::sqrt(dot3(a, a));
}

static double3 sub3(const double3 &a, const double3 &b)
{
  return double3(a.x - b.x, a.y - b.y, a.z - b.z);
}

static double3 add3(const double3 &a, const double3 &b)
{
  return double3(a.x + b.x, a.y + b.y, a.z + b.z);
}

static double3 mul3(const double3 &a, const double s)
{
  return double3(a.x * s, a.y * s, a.z * s);
}

static double3 normalized(const double3 &a, const double3 &fallback)
{
  const double len = len3(a);
  if (!(len > 1.0e-12)) {
    return fallback;
  }
  return mul3(a, 1.0 / len);
}

static double hinge_coeff(const double rest_length_m, const double area_sum)
{
  const double base = (rest_length_m * rest_length_m) / area_sum;
  const double gap = 1.0 - rest_length_m;
  double stiff = 1.0 + gap * (0.215 + 18.6 * rest_length_m);
  if (rest_length_m > 0.016) {
    const double bump = (rest_length_m - 0.016) * gap;
    stiff /= (1.0 + 31.0 * bump);
  }
  return base * std::max(stiff, 0.0);
}

static TriRef tri_ref(const GEO_GarmentMeshTriangle &tri,
                      const Span<double2> rest,
                      const double grain_rad,
                      const GEO_GarmentMaterial &material)
{
  TriRef out;
  out.v[0] = tri.v0;
  out.v[1] = tri.v1;
  out.v[2] = tri.v2;
  out.grain = grain_rad;
  const double c = std::cos(grain_rad);
  const double s = std::sin(grain_rad);
  auto grain = [&](const double2 &p) { return double2(c * p.x + s * p.y, -s * p.x + c * p.y); };
  const double2 g0 = grain(rest[tri.v0]);
  const double2 g1 = grain(rest[tri.v1]);
  const double2 g2 = grain(rest[tri.v2]);
  const double d1x = g1.x - g0.x;
  const double d1y = g1.y - g0.y;
  const double d2x = g2.x - g0.x;
  const double d2y = g2.y - g0.y;
  const double det = d1x * d2y - d1y * d2x;
  out.area = 0.5 * std::abs(det);
  if (!(out.area > 1.0e-16) || !std::isfinite(det)) {
    return out;
  }
  const double inv_det = 1.0 / det;
  const double inv00 = d2y * inv_det;
  const double inv01 = -d2x * inv_det;
  const double inv10 = -d1y * inv_det;
  const double inv11 = d1x * inv_det;
  out.a[0] = -(inv00 + inv10);
  out.a[1] = inv00;
  out.a[2] = inv10;
  out.b[0] = -(inv01 + inv11);
  out.b[1] = inv01;
  out.b[2] = inv11;
  /* Continuum weights: N/m * m^2. The deformation-gradient rows have units 1/m,
   * so A^T W A has units N/m. Skinny elements must not reduce to three edge springs. */
  out.warp_weight = std::max(0.0, material.warp_n_per_m) * out.area;
  out.weft_weight = std::max(0.0, material.weft_n_per_m) * out.area;
  out.shear_weight = 2.0 * std::max(0.0, material.shear_n_per_m) * out.area;
  out.ok = true;
  return out;
}

static void project_hinge(const HingeRef &hinge, const Span<double3> x, double3 q[4])
{
  double3 p[4] = {x[hinge.v0], x[hinge.v1], x[hinge.a], x[hinge.b]};
  q[0] = p[0];
  q[1] = p[1];
  q[2] = p[2];
  q[3] = p[3];
  const double theta = GEO_garment_dihedral(p[0], p[1], p[2], p[3]);
  const double cvalue = theta - hinge.rest_rad;
  if (!(std::abs(cvalue) > 1.0e-8)) {
    return;
  }
  const double area_sum = hinge.area_a + hinge.area_b;
  const double coeff = hinge_coeff(hinge.rest_length_m, area_sum);
  const double scale = coeff * cvalue;
  if (!(std::abs(scale) > 1.0e-12) || !(area_sum > 0.0)) {
    return;
  }
  /* bend cancels: the energy gradient is bend * coeff * cvalue * d(theta). */
  double3 energy_g[4];
  GEO_garment_hinge_gradient(p[0],
                             p[1],
                             p[2],
                             p[3],
                             hinge.rest_rad,
                             hinge.rest_length_m,
                             hinge.area_a,
                             hinge.area_b,
                             1.0,
                             energy_g[0],
                             energy_g[1],
                             energy_g[2],
                             energy_g[3]);
  double3 grad[4];
  double denom = 0.0;
  for (int k = 0; k < 4; k++) {
    grad[k] = mul3(energy_g[k], 1.0 / scale);
    denom += dot3(grad[k], grad[k]);
  }
  if (!(denom > 1.0e-16)) {
    return;
  }
  for (int k = 0; k < 4; k++) {
    q[k] = sub3(p[k], mul3(grad[k], cvalue / denom));
  }
}

static double3 project_seam(const SeamSpan &span, const Span<double3> x)
{
  /* The matrix contains B^T W B for Bx = xv - (1-u)xa - u xb.
   * Its local target is a vector of length rest_m. Moving three vertices by
   * half the gap leaves u(1-u) of a closed seam in the target itself. */
  const double3 target = add3(mul3(x[span.target0], 1.0 - span.u), mul3(x[span.target1], span.u));
  return mul3(normalized(sub3(x[span.vertex], target), double3(1.0, 0.0, 0.0)),
              std::max(0.0, span.rest_m));
}

static bool index_pinned(const Span<char> pinned, const int index);

struct ContactDiagnostics {
  int features = 0;
  int sweeps = 0;
  int active_mismatch_blocks = 0;
  double force_mismatch_n = 0.0;
  const char *dump_path = nullptr;
  int outer_iteration = 0;
  int local_iteration = 0;
};

/** Solve the global quadratic with frozen, per-vertex contact half-spaces.
 * Each block projects one vertex, then applies Coulomb friction using its normal
 * reaction from the complete quadratic (including membrane, seams and forces).
 * Unlike a push after LDLT, these sweeps transmit contact reactions through the
 * same membrane and seam matrix. Refresh the body planes at the next local step.
 * This is a local contact approximation, not mesh CCD or an ADMM implementation. */
static double solve_contact_global(const Eigen::SparseMatrix<double, Eigen::RowMajor> &system,
                                   const Eigen::VectorXd &rhs_x,
                                   const Eigen::VectorXd &rhs_y,
                                   const Eigen::VectorXd &rhs_z,
                                   const Span<char> pinned,
                                   const Span<double> mass,
                                   const Span<double3> previous,
                                   const Span<double3> warm_start,
                                   const Span<double3> friction_anchor,
                                   const GEO_GarmentMesh &mesh,
                                   const BodySurface &body,
                                   const Span<GEO_GarmentContactPlane> planes,
                                   const double body_limit,
                                   const double friction,
                                   const int max_sweeps,
                                   MutableSpan<double3> x,
                                   ContactDiagnostics *diagnostics)
{
  /* Normal-only penalties on barycentric cloth points. Unlike fixing seam
   * vertices or adding a 3D attachment, they leave both tangential DoFs free.
   * The block solve includes their reaction in the material/seam quadratic.
   * This compliant feature response is separate from the hard nodal planes. */
  /* Linearize contact at the same iterate as the material projections. The
   * unconstrained LDLT pose can remain inside the body even at equilibrium;
   * using it to choose barycentric rows/normals changes the contact problem
   * around a pose which the constrained solver never accepts. */
  const auto features = garment_contact::body_features(
      body, mesh, friction_anchor, warm_start, body_limit);
  constexpr double feature_stiffness = 5.0e4;
  const bool dump = diagnostics != nullptr && diagnostics->dump_path != nullptr;
  Array<double3> unconstrained;
  if (dump) {
    unconstrained = Array<double3>(x.as_span());
  }
  Array<char> selected;
  if (diagnostics != nullptr) {
    diagnostics->features = int(features.size());
    selected = Array<char>(features.size(), 0);
  }
  Array<Vector<int>> feature_rows(x.size());
  for (const int row_i : features.index_range()) {
    for (int k = 0; k < 3; k++) {
      if (features[row_i].bary[k] > 1.0e-8) {
        feature_rows[features[row_i].v[k]].append(row_i);
      }
    }
  }
  Array<SkinHit> contacts(x.size(), SkinHit{});
  for (const int i : x.index_range()) {
    if (index_pinned(pinned, i) || !(mass[i] > 0.0)) {
      continue;
    }
    contacts[i] = nearest_skin(body, previous[i]);
    /* A proposed endpoint may be beyond the other side of a thin limb. Its
     * nearest plane must not replace the first surface crossed by this step. */
    sweep_body(body, previous[i], x[i], body_limit, &contacts[i]);
    if (!contacts[i].hit) {
      const SkinHit endpoint = nearest_skin(body, x[i]);
      if (endpoint.hit && endpoint.sd < body_limit) {
        contacts[i] = endpoint;
      }
    }
  }
  auto export_problem = [&](const double residual) {
    if (!dump) {
      return;
    }
    std::ofstream file(diagnostics->dump_path, std::ios::app);
    if (!file.good()) {
      return;
    }
    file << std::setprecision(17);
    auto point = [&](const double3 &p) { file << '[' << p.x << ',' << p.y << ',' << p.z << ']'; };
    auto positions = [&](const char *name, const Span<double3> values) {
      file << ",\"" << name << "\":[";
      for (const int i : values.index_range()) {
        file << (i ? "," : "");
        point(values[i]);
      }
      file << ']';
    };
    file << "{\"type\":\"frozen_contact\",\"outer\":" << diagnostics->outer_iteration
         << ",\"local\":" << diagnostics->local_iteration << ",\"friction\":" << friction
         << ",\"stiffness\":" << feature_stiffness << ",\"residual_m\":" << residual
         << ",\"sweeps\":" << diagnostics->sweeps << ",\"max_sweeps\":" << max_sweeps;
    positions("unconstrained", unconstrained);
    positions("previous", previous);
    positions("warm", warm_start);
    positions("anchor", friction_anchor);
    positions("result", x);
    file << ",\"rhs\":[";
    for (const int i : x.index_range()) {
      file << (i ? "," : "");
      point(double3(rhs_x[i], rhs_y[i], rhs_z[i]));
    }
    file << "],\"fixed\":[";
    for (const int i : x.index_range()) {
      file << (i ? "," : "") << int(index_pinned(pinned, i) || !(mass[i] > 0.0));
    }
    file << "],\"matrix\":[";
    bool first = true;
    for (int i = 0; i < system.outerSize(); i++) {
      for (Eigen::SparseMatrix<double, Eigen::RowMajor>::InnerIterator entry(system, i); entry;
           ++entry)
      {
        file << (first ? "" : ",") << '[' << i << ',' << entry.col() << ',' << entry.value()
             << ']';
        first = false;
      }
    }
    file << "],\"planes\":[";
    first = true;
    auto plane = [&](const int i, const double3 &normal, const double offset, const double mu) {
      file << (first ? "" : ",") << '[' << i << ',';
      point(normal);
      file << ',' << offset << ',' << mu << ']';
      first = false;
    };
    for (const int i : x.index_range()) {
      if (contacts[i].hit) {
        const SkinHit &hit = contacts[i];
        plane(i, hit.normal, body_limit + dot3(hit.closest, hit.normal), friction);
      }
      for (const auto &p : planes) {
        const double3 normal = normalized(p.normal, double3(0.0, 0.0, 1.0));
        plane(i, normal, p.thickness_m + dot3(p.origin, normal), p.friction);
      }
    }
    file << "],\"features\":[";
    for (const int row_i : features.index_range()) {
      const auto &row = features[row_i];
      file << (row_i ? "," : "") << "[[" << row.v[0] << ',' << row.v[1] << ',' << row.v[2] << "],["
           << row.bary[0] << ',' << row.bary[1] << ',' << row.bary[2] << "],";
      point(row.normal);
      file << ',' << row.clearance + dot3(row.origin, row.normal) << ']';
    }
    file << "]}\n";
  };
  auto project_plane = [&](const int i,
                           double3 p,
                           const double3 &normal,
                           const double depth,
                           const double coefficient) {
    if (!(depth > 0.0)) {
      return p;
    }
    /* Existing overlap is position repair, not a new normal load. It must not
     * create friction on a vertical wall with only tangential acceleration. */
    const double repair_depth = std::max(0.0, depth + dot3(p - friction_anchor[i], normal));
    const double pressure_depth = std::max(0.0, depth - repair_depth);
    p += normal * depth;
    /* With scalar diagonal D, normal force is D * depth. The tangential
     * proximal step has radius mu * normal_force / D = mu * depth.
     * Anchor the displacement to the outer step, not the last local solve. */
    const double3 displacement = p - friction_anchor[i];
    const double3 tangent = displacement - normal * dot3(displacement, normal);
    const double length = len3(tangent);
    if (length > 1.0e-12 && coefficient > 0.0) {
      p -= tangent * std::min(1.0, coefficient * pressure_depth / length);
    }
    return p;
  };
  auto project = [&](const int i, double3 p) {
    /* Repeated projections also cover the intersection with explicit planes.
     * Body-only contact has one plane and is an exact block projection. */
    for (int pass = 0; pass < (planes.is_empty() ? 1 : 8); pass++) {
      if (contacts[i].hit) {
        const SkinHit &hit = contacts[i];
        const double depth = body_limit - dot3(sub3(p, hit.closest), hit.normal);
        p = project_plane(i, p, hit.normal, depth, friction);
      }
      for (const GEO_GarmentContactPlane &plane : planes) {
        const double3 normal = normalized(plane.normal, double3(0.0, 0.0, 1.0));
        const double depth = plane.thickness_m - dot3(sub3(p, plane.origin), normal);
        p = project_plane(i, p, normal, depth, plane.friction);
      }
    }
    return p;
  };
  auto violation = [&](const int i, const double3 &p) {
    double depth = 0.0;
    if (contacts[i].hit) {
      const SkinHit &hit = contacts[i];
      depth = std::max(depth, body_limit - dot3(p - hit.closest, hit.normal));
    }
    for (const GEO_GarmentContactPlane &plane : planes) {
      const double3 normal = normalized(plane.normal, double3(0.0, 0.0, 1.0));
      depth = std::max(depth, plane.thickness_m - dot3(p - plane.origin, normal));
    }
    return depth;
  };
  bool feasible = true;
  for (const int i : x.index_range()) {
    if (!index_pinned(pinned, i) && mass[i] > 0.0 && violation(i, x[i]) > 1.0e-10) {
      feasible = false;
      break;
    }
  }
  if (feasible) {
    for (const auto &row : features) {
      if (garment_contact::feature_depth(row, x) > 1.0e-10) {
        feasible = false;
        break;
      }
    }
  }
  if (feasible) {
    /* A feasible unconstrained minimizer also minimizes the constrained quadratic. */
    export_problem(0.0);
    return 0.0;
  }
  for (const int i : x.index_range()) {
    if (!index_pinned(pinned, i) && mass[i] > 0.0) {
      /* Retain the previous local solve's contact reaction. Restarting from
       * unconstrained LDLT discards it at every iteration, even near equilibrium.
       * The inertial right-hand side already contains the complete load. */
      x[i] = project(i, warm_start[i]);
    }
  }
  double residual = 0.0;
  for (int sweep = 0; sweep < std::max(1, max_sweeps); sweep++) {
    residual = 0.0;
    if (diagnostics != nullptr) {
      diagnostics->sweeps = sweep + 1;
      diagnostics->active_mismatch_blocks = 0;
      diagnostics->force_mismatch_n = 0.0;
    }
    for (const int index : x.index_range()) {
      const int i = sweep % 2 == 0 ? index : int(x.size()) - 1 - index;
      if (index_pinned(pinned, i) || !(mass[i] > 0.0)) {
        continue;
      }
      double diagonal = 0.0;
      double3 rhs(rhs_x[i], rhs_y[i], rhs_z[i]);
      for (Eigen::SparseMatrix<double, Eigen::RowMajor>::InnerIterator entry(system, i); entry;
           ++entry)
      {
        if (entry.col() == i) {
          diagonal = entry.value();
        }
        else {
          rhs -= x[entry.col()] * entry.value();
        }
      }
      if (!(diagonal > 0.0)) {
        continue;
      }
      double3 next = project(i, rhs / diagonal);
      if (!feature_rows[i].is_empty()) {
        Eigen::Matrix3d block;
        /* Refresh the active penalties within this one-vertex minimization. */
        for (int active_pass = 0; active_pass < 4; active_pass++) {
          block = Eigen::Matrix3d::Identity() * diagonal;
          Eigen::Vector3d block_rhs(rhs.x, rhs.y, rhs.z);
          for (const int row_i : feature_rows[i]) {
            const auto &row = features[row_i];
            double bary = 0.0;
            for (int k = 0; k < 3; k++) {
              if (row.v[k] == i) {
                bary += row.bary[k];
              }
            }
            const double3 other = garment_contact::feature_point(row, x) - x[i] * bary;
            if (diagnostics != nullptr && active_pass == 3) {
              selected[row_i] = 0;
            }
            if (dot3(other + next * bary - row.origin, row.normal) >= row.clearance) {
              continue;
            }
            if (diagnostics != nullptr && active_pass == 3) {
              selected[row_i] = 1;
            }
            const Eigen::Vector3d normal(row.normal.x, row.normal.y, row.normal.z);
            block += feature_stiffness * bary * bary * normal * normal.transpose();
            block_rhs += normal * (feature_stiffness * bary *
                                   (row.clearance + dot3(row.origin - other, row.normal)));
          }
          const Eigen::LDLT<Eigen::Matrix3d> factor(block);
          const Eigen::Vector3d solved = factor.solve(block_rhs);
          next = double3(solved.x(), solved.y(), solved.z());
          auto plane_project = [&](const double3 &normal, const double depth, const double mu) {
            if (!(depth > 0.0)) {
              return;
            }
            const Eigen::Vector3d nv(normal.x, normal.y, normal.z);
            const Eigen::Vector3d inverse_n = factor.solve(nv);
            const double compliance = nv.dot(inverse_n);
            const double force = depth / compliance;
            const double repair = std::max(0.0, depth + dot3(next - friction_anchor[i], normal));
            const double pressure = std::max(0.0, depth - repair) / compliance;
            next += double3(inverse_n.x(), inverse_n.y(), inverse_n.z()) * force;
            const double3 displacement = next - friction_anchor[i];
            const double3 tangent = displacement - normal * dot3(displacement, normal);
            const double length = len3(tangent);
            if (length > 1.0e-12 && mu > 0.0 && pressure > 0.0) {
              const double3 direction = tangent / length;
              const Eigen::Vector3d tv(direction.x, direction.y, direction.z);
              const Eigen::Vector3d inverse_t = factor.solve(tv);
              const Eigen::Vector3d tangent_response = inverse_t - inverse_n * (nv.dot(inverse_t) /
                                                                                compliance);
              const double friction_force = std::min(mu * pressure,
                                                     length / tv.dot(tangent_response));
              next -= double3(tangent_response.x(), tangent_response.y(), tangent_response.z()) *
                      friction_force;
            }
          };
          if (contacts[i].hit) {
            const SkinHit &hit = contacts[i];
            plane_project(hit.normal, body_limit - dot3(next - hit.closest, hit.normal), friction);
          }
          for (const auto &plane : planes) {
            const double3 normal = normalized(plane.normal, double3(0.0, 0.0, 1.0));
            plane_project(
                normal, plane.thickness_m - dot3(next - plane.origin, normal), plane.friction);
          }
        }
        if (diagnostics != nullptr) {
          /* Compare the last linearized penalty force with the true unilateral
           * force at this block's returned point. This is a diagnostic of the
           * four-pass active set, not a contact KKT residual. */
          bool mismatch = false;
          double3 force_difference(0.0);
          for (const int row_i : feature_rows[i]) {
            const auto &row = features[row_i];
            double bary = 0.0;
            for (int k = 0; k < 3; k++) {
              if (row.v[k] == i) {
                bary += row.bary[k];
              }
            }
            const double3 point = garment_contact::feature_point(row, x) + (next - x[i]) * bary;
            const double depth = row.clearance - dot3(point - row.origin, row.normal);
            mismatch |= selected[row_i] ? depth < -1.0e-9 : depth > 1.0e-9;
            const double difference = std::max(0.0, depth) - (selected[row_i] ? depth : 0.0);
            force_difference += row.normal * (feature_stiffness * bary * difference);
          }
          diagnostics->active_mismatch_blocks += int(mismatch);
          diagnostics->force_mismatch_n = std::max(diagnostics->force_mismatch_n,
                                                   len3(force_difference));
        }
      }
      residual = std::max(residual, len3(next - x[i]));
      x[i] = next;
    }
    if (residual < 1.0e-7) {
      break;
    }
  }
  for (const int i : x.index_range()) {
    if (index_pinned(pinned, i) || !(mass[i] > 0.0)) {
      continue;
    }
    residual = std::max(residual, violation(i, x[i]));
  }
  export_problem(residual);
  return residual;
}

static double seam_excess(const Span<double3> x, const Span<GEO_GarmentSeamLink> links)
{
  double worst = 0.0;
  for (const GEO_GarmentSeamLink &link : links) {
    if (link.vertex < 0 || link.vertex >= x.size() || link.target0 < 0 || link.target0 >= x.size())
    {
      continue;
    }
    double3 target = x[link.target0];
    if (link.target1 >= 0 && link.target1 < x.size()) {
      const double u = link.target_u;
      target = add3(mul3(x[link.target0], 1.0 - u), mul3(x[link.target1], u));
    }
    worst = std::max(worst, len3(sub3(target, x[link.vertex])) - std::max(0.0, link.rest_m));
  }
  return worst;
}

static bool index_pinned(const Span<char> pinned, const int index)
{
  return index >= 0 && index < pinned.size() && pinned[index];
}

/** Project each free vertex against its own contact surface. */
static bool project_contacts(const Span<char> pinned,
                             const Span<double3> previous,
                             const BodySurface &body,
                             const Span<GEO_GarmentContactPlane> planes,
                             const double body_limit,
                             MutableSpan<double3> x)
{
  const int n = int(x.size());
  Array<double3> delta(n, double3(0.0, 0.0, 0.0));
  Array<double> depth(n, 0.0);
  for (int i = 0; i < n; i++) {
    if (index_pinned(pinned, i)) {
      continue;
    }
    x[i] = sweep_body(body, previous[i], x[i], body_limit);
    double3 pushed;
    double3 normal;
    if (!body.tris.is_empty() && body_push(body, x[i], body_limit, pushed, normal)) {
      delta[i] = sub3(pushed, x[i]);
      depth[i] = len3(delta[i]);
    }
    for (const GEO_GarmentContactPlane &plane : planes) {
      const double sd = dot3(sub3(x[i], plane.origin), plane.normal);
      if (sd < plane.thickness_m) {
        const double3 shift = mul3(plane.normal, plane.thickness_m - sd);
        const double length = len3(shift);
        if (length > depth[i]) {
          delta[i] = shift;
          depth[i] = length;
        }
      }
    }
  }
  for (int i = 0; i < n; i++) {
    if (index_pinned(pinned, i)) {
      continue;
    }
    /* A full snap of several centimetres tears the panel. Walk out over steps. */
    double3 step = delta[i];
    const double step_len = len3(step);
    if (step_len > 0.008) {
      step = mul3(step, 0.008 / step_len);
    }
    x[i] = add3(x[i], step);
    if (!std::isfinite(x[i].x) || !std::isfinite(x[i].y) || !std::isfinite(x[i].z)) {
      return false;
    }
  }
  return true;
}

/** Feasibility at the positions actually accepted after complete-step limiting.
 * This is a nodal check; compliant feature penalties and swept cloth faces
 * require their own residuals and cannot be certified by this value. */
static double nodal_contact_violation(const Span<char> pinned,
                                      const Span<double> mass,
                                      const BodySurface &body,
                                      const Span<GEO_GarmentContactPlane> planes,
                                      const double body_limit,
                                      const Span<double3> x)
{
  double violation = 0.0;
  for (const int i : x.index_range()) {
    if (index_pinned(pinned, i) || !(mass[i] > 0.0)) {
      continue;
    }
    const SkinHit hit = nearest_skin(body, x[i]);
    if (hit.hit) {
      violation = std::max(violation, body_limit - hit.sd);
    }
    for (const auto &plane : planes) {
      const double3 normal = normalized(plane.normal, double3(0.0, 0.0, 1.0));
      violation = std::max(violation, plane.thickness_m - dot3(x[i] - plane.origin, normal));
    }
  }
  return violation;
}

}  // namespace

GEO_GarmentSolveReport GEO_garment_solve_pd(const GEO_GarmentSolveInput &input,
                                            Vector<double3> &r_position_m)
{
  GEO_GarmentSolveReport report;
  r_position_m.clear();
  const GEO_GarmentMesh &mesh = *input.mesh;
  const int n = int(mesh.vertices.size());
  report.source = input.material.source;
  report.calibration_version = input.material.calibration_version;
  report.profile_warp = input.material.warp_n_per_m;
  report.profile_bend = input.material.bend_n_m;
  report.uncalibrated = input.material.calibration_version == 0;

  Array<double2> rest(n);
  Array<double3> x(n);
  Array<char> pinned(n, 0);
  Array<double> mass(n, 0.0);
  const bool have_initial = input.initial_position_m.size() == n;
  for (int i = 0; i < n; i++) {
    rest[i] = double2(GEO_garment_mm_to_m(mesh.vertices[i].rest_mm_x),
                      GEO_garment_mm_to_m(mesh.vertices[i].rest_mm_y));
    x[i] = have_initial ? input.initial_position_m[i] : double3(rest[i].x, rest[i].y, 0.0);
    mass[i] = mesh.vertices[i].mass_kg;
  }
  for (const int index : input.pin_xyz) {
    if (index >= 0 && index < n) {
      pinned[index] = 1;
    }
  }
  for (const int index : input.pin_z) {
    if (index >= 0 && index < n) {
      pinned[index] = 1;
    }
  }

  Vector<TriRef> tris;
  for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
    const double grain = (input.triangle_grain && (tri.warp_x != 0.0 || tri.warp_y != 0.0)) ?
                             std::atan2(tri.warp_y, tri.warp_x) :
                             input.grain_rad;
    tris.append(tri_ref(tri, rest, grain, input.material));
  }
  Vector<HingeRef> hinges;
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
      const double area = GEO_garment_mm2_to_m2(tri.rest_area_mm2);
      for (int e = 0; e < 3; e++) {
        const std::pair<int, int> key(std::min(vs[e], vs[(e + 1) % 3]),
                                      std::max(vs[e], vs[(e + 1) % 3]));
        int index;
        if (slot.contains(key)) {
          index = slot.lookup(key);
        }
        else {
          index = int(acc.size());
          acc.append(Acc());
          slot.add_new(key, index);
        }
        if (acc[index].count < 2) {
          acc[index].opp[acc[index].count] = vs[(e + 2) % 3];
          acc[index].area[acc[index].count] = area;
          acc[index].count++;
        }
      }
    }
    Map<std::pair<int, int>, double> crease;
    for (const GEO_GarmentMeshEdge &edge : mesh.edges) {
      if (edge.crease) {
        crease.add({std::min(edge.v0, edge.v1), std::max(edge.v0, edge.v1)}, edge.crease_rest_rad);
      }
    }
    for (auto item : slot.items()) {
      const Acc &side = acc[item.value];
      if (side.count != 2) {
        continue;
      }
      const double dx = rest[item.key.second].x - rest[item.key.first].x;
      const double dy = rest[item.key.second].y - rest[item.key.first].y;
      const double length = std::sqrt(dx * dx + dy * dy);
      const double area_sum = side.area[0] + side.area[1];
      if (!(length > 0.0) || !(area_sum > 0.0) || !(input.material.bend_n_m > 0.0)) {
        continue;
      }
      HingeRef hinge;
      hinge.v0 = item.key.first;
      hinge.v1 = item.key.second;
      hinge.a = side.opp[0];
      hinge.b = side.opp[1];
      hinge.rest_rad = crease.contains(item.key) ? crease.lookup(item.key) : 0.0;
      hinge.rest_length_m = length;
      hinge.area_a = side.area[0];
      hinge.area_b = side.area[1];
      hinge.weight = input.material.bend_n_m * hinge_coeff(length, area_sum);
      hinges.append(hinge);
    }
  }
  BodySurface body;
  build_body_surface(input.body_position_m, input.body_triangles, body);
  const double body_limit = input.material.thickness_m + std::max(0.0, input.body_clearance_m);
  const double dt = std::max(input.settings.dt_s, 1.0e-4);
  const double max_step = input.settings.max_step_m;
  double3 accel = input.accel_m_s2;
  if (input.gravity) {
    accel.z -= 9.81;
  }

  /* The global matrix depends on connectivity and weights, not on the current
   * pose. One factor serves every iteration; projections only change the right hand side. */
  /* Seam vertices stay free. The raw stitch stiffness is 1e5 to 5e5 N/m, and
   * one edge is a few thousand, so the unscaled coupling snaps the seam and
   * stretches the panel. The stage still sets the rest length; the weight only
   * leads the membrane. */
  const double membrane_lead = std::max({input.material.warp_n_per_m,
                                         input.material.weft_n_per_m,
                                         input.material.shear_n_per_m,
                                         1.0});
  const double seam_cap = 4.0 * membrane_lead;
  Vector<SeamSpan> spans;
  for (const GEO_GarmentSeamLink &link : input.seam_links) {
    if (link.vertex < 0 || link.vertex >= n || link.target0 < 0 || link.target0 >= n ||
        link.target1 >= n)
    {
      continue;
    }
    const double weight = std::min(std::max(0.0, link.stiffness_n_per_m), seam_cap);
    if (!(weight > 0.0)) {
      continue;
    }
    const bool edge = link.target1 >= 0;
    SeamSpan span;
    span.vertex = link.vertex;
    span.target0 = link.target0;
    span.target1 = edge ? link.target1 : link.target0;
    span.u = edge ? std::clamp(link.target_u, 0.0, 1.0) : 0.0;
    span.rest_m = link.rest_m;
    span.weight = weight;
    spans.append(span);
  }
  const double inv_dt2 = 1.0 / (dt * dt);
  std::vector<Eigen::Triplet<double>> triplets;
  triplets.reserve(tris.size() * 9 + spans.size() * 9 + n);
  for (const TriRef &tri : tris) {
    if (!tri.ok) {
      continue;
    }
    for (int i = 0; i < 3; i++) {
      for (int j = 0; j < 3; j++) {
        const double weight = (tri.warp_weight + tri.shear_weight) * tri.a[i] * tri.a[j] +
                              (tri.weft_weight + tri.shear_weight) * tri.b[i] * tri.b[j];
        triplets.emplace_back(tri.v[i], tri.v[j], weight);
      }
    }
  }
  for (const SeamSpan &span : spans) {
    const double u = span.u;
    const double w = span.weight;
    const int v = span.vertex;
    const int a = span.target0;
    const int b = span.target1;
    triplets.emplace_back(v, v, w);
    triplets.emplace_back(a, a, w * (1.0 - u) * (1.0 - u));
    triplets.emplace_back(b, b, w * u * u);
    triplets.emplace_back(v, a, -w * (1.0 - u));
    triplets.emplace_back(a, v, -w * (1.0 - u));
    triplets.emplace_back(v, b, -w * u);
    triplets.emplace_back(b, v, -w * u);
    triplets.emplace_back(a, b, w * (1.0 - u) * u);
    triplets.emplace_back(b, a, w * (1.0 - u) * u);
  }
  for (const HingeRef &hinge : hinges) {
    const int vs[4] = {hinge.v0, hinge.v1, hinge.a, hinge.b};
    for (int k = 0; k < 4; k++) {
      triplets.emplace_back(vs[k], vs[k], hinge.weight);
    }
  }
  for (int i = 0; i < n; i++) {
    const double inertial = pinned[i] ? 1.0e10 : std::max(mass[i], 1.0e-8) * inv_dt2;
    triplets.emplace_back(i, i, inertial);
  }
  for (const GEO_GarmentSoftAnchor &anchor : input.soft_anchors) {
    if (anchor.vertex >= 0 && anchor.vertex < n && anchor.stiffness_n_per_m > 0.0) {
      triplets.emplace_back(anchor.vertex, anchor.vertex, anchor.stiffness_n_per_m);
    }
  }
  Eigen::SparseMatrix<double> system(n, n);
  system.setFromTriplets(triplets.begin(), triplets.end());
  const bool have_contacts = !input.body_triangles.is_empty() || !input.planes.is_empty();
  Eigen::SparseMatrix<double, Eigen::RowMajor> contact_system;
  if (have_contacts) {
    contact_system = system;
  }
  Eigen::SimplicialLDLT<Eigen::SparseMatrix<double>> ldlt;
  const double factor_start = BLI_time_now_seconds();
  ldlt.compute(system);
  report.factor_s = BLI_time_now_seconds() - factor_start;
  const bool factored = ldlt.info() == Eigen::Success;
  if (!factored) {
    std::fprintf(stdout, "garment dynamics projective factor failed\n");
    std::fflush(stdout);
  }

  const double clock = BLI_time_now_seconds();
  const bool trace_contact = std::getenv("BLENDER_GARMENT_PD_CONTACT_DEBUG") != nullptr;
  const char *dump_path = std::getenv("BLENDER_GARMENT_PD_CONTACT_DUMP");
  int used = 0;
  double last_motion = 0.0;
  int motion_vertex = -1;
  double contact_residual = 0.0;
  double local_residual = 0.0;
  constexpr double local_tolerance = 1.0e-6;
  bool settled = false;
  double contact_s = 0.0;
  double projection_s = 0.0;
  double solve_s = 0.0;
  /* A rejected step halves this and is tried again. It is not a converged stop. */
  double step_scale = 1.0;
  Eigen::VectorXd rhs_x(n);
  Eigen::VectorXd rhs_y(n);
  Eigen::VectorXd rhs_z(n);
  for (; used < input.settings.max_iterations && factored; used++) {
    if (input.stop != nullptr && *input.stop) {
      report.cancelled = true;
      break;
    }
    const double gap_before = GEO_garment_seam_gap(x, input.seam_links);
    Array<double3> predicted = x;
    double phase_start = BLI_time_now_seconds();
    for (int i = 0; i < n; i++) {
      if (pinned[i] || !(mass[i] > 0.0)) {
        continue;
      }
      /* Contact reactions belong to the constrained solve. Removing inward
       * gravity here loses that load when membrane or a support lifts the point,
       * and makes the prediction jump as it crosses the clearance threshold. */
      double3 step = mul3(accel, dt * dt);
      if (input.force_n.size() == n) {
        step = add3(step, mul3(input.force_n[i], (dt * dt) / mass[i]));
      }
      /* Limit accepted motion below, not this prediction: shortening it
       * changes the applied load and therefore the normal/friction reaction,
       * even when the constrained solution is inside the motion limit. */
      predicted[i] = add3(x[i], step);
    }
    contact_s += BLI_time_now_seconds() - phase_start;
    Array<double3> local = predicted;
    if (have_contacts) {
      /* Make only the initial guess nodally feasible. Keep the inertial RHS
       * unchanged, so support does not remove the normal load or friction.
       * Free regions retain the prediction which seeds their transverse motion. */
      phase_start = BLI_time_now_seconds();
      const bool valid = project_contacts(pinned, x, body, input.planes, body_limit, local);
      contact_s += BLI_time_now_seconds() - phase_start;
      if (!valid) {
        break;
      }
    }
    Array<double3> current(n);
    bool finite = true;
    contact_residual = 0.0;
    const int local_iterations = std::max(1, input.settings.projective_local_iterations);
    for (int local_iteration = 0; local_iteration < local_iterations; local_iteration++) {
      if (input.stop != nullptr && *input.stop) {
        report.cancelled = true;
        break;
      }
      phase_start = BLI_time_now_seconds();
      for (int i = 0; i < n; i++) {
        const double inertial = pinned[i] ? 1.0e10 : std::max(mass[i], 1.0e-8) * inv_dt2;
        const double3 &src = pinned[i] ? x[i] : predicted[i];
        rhs_x[i] = inertial * src.x;
        rhs_y[i] = inertial * src.y;
        rhs_z[i] = inertial * src.z;
      }
      for (const GEO_GarmentSoftAnchor &anchor : input.soft_anchors) {
        if (anchor.vertex >= 0 && anchor.vertex < n && anchor.stiffness_n_per_m > 0.0) {
          const double3 pull = anchor.target_m * anchor.stiffness_n_per_m;
          rhs_x[anchor.vertex] += pull.x;
          rhs_y[anchor.vertex] += pull.y;
          rhs_z[anchor.vertex] += pull.z;
        }
      }
      for (const TriRef &tri : tris) {
        if (!tri.ok) {
          continue;
        }
        double3 f0(0.0), f1(0.0);
        for (int i = 0; i < 3; i++) {
          f0 += local[tri.v[i]] * tri.a[i];
          f1 += local[tri.v[i]] * tri.b[i];
        }
        const double3 warp = normalized(f0, double3(1.0, 0.0, 0.0));
        const double3 weft = normalized(f1, double3(0.0, 1.0, 0.0));
        /* Orthogonal columns: after a 45-degree change of basis, the constraint
         * is equal column lengths. Their common least-squares length is the mean. */
        const double3 plus = (f0 + f1) * M_SQRT1_2;
        const double3 minus = (f0 - f1) * M_SQRT1_2;
        const double common = 0.5 * (len3(plus) + len3(minus));
        const double3 p_plus = normalized(plus, double3(M_SQRT1_2, M_SQRT1_2, 0.0)) * common;
        const double3 p_minus = normalized(minus, double3(M_SQRT1_2, -M_SQRT1_2, 0.0)) * common;
        const double3 shear0 = (p_plus + p_minus) * M_SQRT1_2;
        const double3 shear1 = (p_plus - p_minus) * M_SQRT1_2;
        for (int i = 0; i < 3; i++) {
          const double3 pull = warp * (tri.warp_weight * tri.a[i]) +
                               weft * (tri.weft_weight * tri.b[i]) +
                               (shear0 * tri.a[i] + shear1 * tri.b[i]) * tri.shear_weight;
          rhs_x[tri.v[i]] += pull.x;
          rhs_y[tri.v[i]] += pull.y;
          rhs_z[tri.v[i]] += pull.z;
        }
      }
      for (const SeamSpan &span : spans) {
        const double u = span.u;
        const double3 pull = mul3(project_seam(span, local), span.weight);
        rhs_x[span.vertex] += pull.x;
        rhs_y[span.vertex] += pull.y;
        rhs_z[span.vertex] += pull.z;
        rhs_x[span.target0] -= (1.0 - u) * pull.x;
        rhs_y[span.target0] -= (1.0 - u) * pull.y;
        rhs_z[span.target0] -= (1.0 - u) * pull.z;
        rhs_x[span.target1] -= u * pull.x;
        rhs_y[span.target1] -= u * pull.y;
        rhs_z[span.target1] -= u * pull.z;
      }
      for (const HingeRef &hinge : hinges) {
        double3 q[4];
        project_hinge(hinge, local, q);
        const int vs[4] = {hinge.v0, hinge.v1, hinge.a, hinge.b};
        for (int k = 0; k < 4; k++) {
          rhs_x[vs[k]] += hinge.weight * q[k].x;
          rhs_y[vs[k]] += hinge.weight * q[k].y;
          rhs_z[vs[k]] += hinge.weight * q[k].z;
        }
      }
      projection_s += BLI_time_now_seconds() - phase_start;
      phase_start = BLI_time_now_seconds();
      const Eigen::VectorXd solved_x = ldlt.solve(rhs_x);
      const Eigen::VectorXd solved_y = ldlt.solve(rhs_y);
      const Eigen::VectorXd solved_z = ldlt.solve(rhs_z);
      solve_s += BLI_time_now_seconds() - phase_start;
      report.ldlt_solves += 3;
      finite = ldlt.info() == Eigen::Success;
      for (int i = 0; i < n; i++) {
        current[i] = pinned[i] || !(mass[i] > 0.0) ?
                         x[i] :
                         double3(solved_x[i], solved_y[i], solved_z[i]);
      }
      if (finite && have_contacts) {
        phase_start = BLI_time_now_seconds();
        ContactDiagnostics diagnostics;
        diagnostics.dump_path = dump_path;
        diagnostics.outer_iteration = used;
        diagnostics.local_iteration = local_iteration;
        const bool inspect = trace_contact &&
                             (used == 0 || used + 1 == input.settings.max_iterations);
        contact_residual = solve_contact_global(
            contact_system,
            rhs_x,
            rhs_y,
            rhs_z,
            pinned,
            mass,
            local_iteration == 0 ? x : local,
            local,
            input.friction_anchor_m.size() == n ? input.friction_anchor_m : x.as_span(),
            mesh,
            body,
            input.planes,
            body_limit,
            input.material.friction,
            input.settings.projective_contact_iterations,
            current,
            inspect || dump_path != nullptr ? &diagnostics : nullptr);
        if (inspect) {
          std::fprintf(stdout,
                       "garment projective contact outer=%d local=%d features=%d sweeps=%d "
                       "active_mismatch_blocks=%d force_mismatch_n=%.9g\n",
                       used,
                       local_iteration,
                       diagnostics.features,
                       diagnostics.sweeps,
                       diagnostics.active_mismatch_blocks,
                       diagnostics.force_mismatch_n);
          std::fflush(stdout);
        }
        solve_s += BLI_time_now_seconds() - phase_start;
      }
      double largest_delta = 0.0;
      for (int i = 0; i < n; i++) {
        if (!pinned[i] && mass[i] > 0.0) {
          largest_delta = std::max(largest_delta, len3(sub3(current[i], local[i])));
        }
      }
      const double global_scale = max_step > 0.0 && largest_delta > max_step ?
                                      max_step / largest_delta :
                                      1.0;
      for (int i = 0; i < n; i++) {
        if (pinned[i] || !(mass[i] > 0.0)) {
          current[i] = x[i];
          continue;
        }
        const double3 delta = mul3(sub3(current[i], local[i]), global_scale);
        current[i] = add3(local[i], delta);
        if (!std::isfinite(current[i].x) || !std::isfinite(current[i].y) ||
            !std::isfinite(current[i].z))
        {
          finite = false;
        }
      }
      if (finite && (!body.tris.is_empty() || !input.planes.is_empty())) {
        phase_start = BLI_time_now_seconds();
        Array<double3> contacted(current);
        if (!project_contacts(pinned,
                              local_iteration == 0 ? x : local,
                              body,
                              input.planes,
                              body_limit,
                              contacted))
        {
          finite = false;
        }
        else {
          current = contacted;
        }
        contact_s += BLI_time_now_seconds() - phase_start;
      }
      double local_motion = 0.0;
      for (int i = 0; i < n; i++) {
        local_motion = std::max(local_motion, len3(sub3(current[i], local[i])));
      }
      local_residual = local_motion;
      if (!finite || local_motion < local_tolerance) {
        break;
      }
      local = current;
    }
    if (report.cancelled) {
      break;
    }
    /* Limit the complete outer step, not the gravity prediction at every local solve. */
    double outer_motion = 0.0;
    for (int i = 0; i < n; i++) {
      outer_motion = std::max(outer_motion, len3(sub3(current[i], x[i])));
    }
    const bool outer_limited = max_step > 0.0 && outer_motion > max_step;
    if (outer_limited) {
      for (int i = 0; i < n; i++) {
        current[i] = add3(x[i], mul3(sub3(current[i], x[i]), max_step / outer_motion));
      }
    }
    /* Backtrack the complete proposed displacement, including contact. A
     * rejected trial must tend to x as its scale tends to zero. Per-vertex
     * clipping and an unscaled 8 mm contact push do not have that property. */
    if (finite && step_scale < 1.0) {
      for (int i = 0; i < n; i++) {
        current[i] = add3(x[i], mul3(sub3(current[i], x[i]), step_scale));
      }
    }
    last_motion = 0.0;
    motion_vertex = -1;
    if (finite) {
      for (int i = 0; i < n; i++) {
        const double motion = len3(sub3(current[i], x[i]));
        if (motion > last_motion) {
          last_motion = motion;
          motion_vertex = i;
        }
        if (!std::isfinite(current[i].x) || !std::isfinite(current[i].y) ||
            !std::isfinite(current[i].z))
        {
          finite = false;
        }
      }
    }
    const double gap_after = finite ? GEO_garment_seam_gap(current, input.seam_links) : gap_before;
    double membrane = 0.0;
    if (finite) {
      for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
        const double grain = (input.triangle_grain && (tri.warp_x != 0.0 || tri.warp_y != 0.0)) ?
                                 std::atan2(tri.warp_y, tri.warp_x) :
                                 input.grain_rad;
        GEO_GarmentStrain strain;
        if (GEO_garment_triangle_strain(rest[tri.v0],
                                        rest[tri.v1],
                                        rest[tri.v2],
                                        current[tri.v0],
                                        current[tri.v1],
                                        current[tri.v2],
                                        grain,
                                        strain))
        {
          membrane += GEO_garment_membrane_energy(strain, input.material);
        }
      }
    }
    /* No-seam drapes stay near a joule. A sewn tee may sit higher while the
     * stitch is still closing; 1e5 J is the cloth torn apart. A few millimetres
     * of gap motion is the seam and the contact trading one step; only an
     * opening of a full 20 mm step is rejected. */
    const double energy_limit = input.seam_links.is_empty() ? 1.0e3 : 1.0e5;
    if (!finite || last_motion > 0.25 || gap_after > gap_before + 0.02 || membrane > energy_limit)
    {
      std::fprintf(stdout,
                   "garment dynamics projective reject finite=%d motion_mm=%.1f gap_mm %.1f -> "
                   "%.1f energy=%.3g\n",
                   finite ? 1 : 0,
                   last_motion * 1000.0,
                   gap_before * 1000.0,
                   gap_after * 1000.0,
                   membrane);
      std::fflush(stdout);
      /* Keep the last accepted pose and try a shorter step. A tiny scale that
       * still fails is a real stop, and it is not reported as converged. */
      step_scale *= 0.5;
      if (!(step_scale > 0.05)) {
        break;
      }
      continue;
    }
    x = current;
    if (have_contacts) {
      phase_start = BLI_time_now_seconds();
      contact_residual = std::max(
          contact_residual,
          nodal_contact_violation(pinned, mass, body, input.planes, body_limit, x));
      contact_s += BLI_time_now_seconds() - phase_start;
    }
    const bool full_step = !outer_limited && step_scale == 1.0;
    step_scale = std::min(1.0, step_scale * 2.0);
    const bool seams_settled = input.seam_links.is_empty() ||
                               seam_excess(x, input.seam_links) <= 1.0e-3;
    /* Small outer motion can hide opposing local updates. Require the fixed
     * prediction's material/contact iteration to finish before declaring rest. */
    if (seams_settled && last_motion < 5.0e-4 && local_residual < local_tolerance &&
        contact_residual < 1.0e-6 && full_step)
    {
      used++;
      settled = true;
      break;
    }
  }

  double energy = 0.0;
  for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
    const double grain = (input.triangle_grain && (tri.warp_x != 0.0 || tri.warp_y != 0.0)) ?
                             std::atan2(tri.warp_y, tri.warp_x) :
                             input.grain_rad;
    GEO_GarmentStrain strain;
    if (GEO_garment_triangle_strain(rest[tri.v0],
                                    rest[tri.v1],
                                    rest[tri.v2],
                                    x[tri.v0],
                                    x[tri.v1],
                                    x[tri.v2],
                                    grain,
                                    strain))
    {
      energy += GEO_garment_membrane_energy(strain, input.material);
    }
  }
  if (have_contacts) {
    const double phase_start = BLI_time_now_seconds();
    contact_residual = std::max(
        contact_residual,
        nodal_contact_violation(pinned, mass, body, input.planes, body_limit, x));
    contact_s += BLI_time_now_seconds() - phase_start;
  }
  report.iterations = used;
  report.linear_s = BLI_time_now_seconds() - clock;
  report.energy = energy;
  report.residual = last_motion;
  report.contact_residual_m = contact_residual;
  report.local_residual_m = local_residual;
  report.converged = settled && !report.cancelled && contact_residual < 1.0e-6;
  r_position_m.extend(x);
  std::fprintf(stdout,
               "garment dynamics projective iterations=%d s=%.4f energy=%.6g motion_mm=%.3f "
               "contact_residual_mm=%.6f local_mm=%.6f converged=%d motion_vertex=%d "
               "contact_s=%.4f projection_s=%.4f "
               "solve_s=%.4f\n",
               used,
               report.linear_s,
               report.energy,
               last_motion * 1000.0,
               contact_residual * 1000.0,
               local_residual * 1000.0,
               report.converged,
               motion_vertex,
               contact_s,
               projection_s,
               solve_s);
  std::fflush(stdout);
  return report;
}

}  // namespace blender::geometry
