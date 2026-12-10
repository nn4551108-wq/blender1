/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Quasi-static XPBD for a garment. Each substep predicts with dt^2 * acceleration,
 * then Gauss-Seidel projects grain strain, dihedral hinges, seam distances, and
 * body or plane contact. Positive-slack point seams call Blender's
 * evaluate_distance_constraint; zero-slack seams retain a vector reaction.
 * Compliance is alpha / dt^2, with alpha = 1/k.
 * This is not the Newton energy, and it does not carry a velocity between substeps.
 */

#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <utility>

#include "BLI_array.hh"
#include "BLI_index_mask.hh"
#include "BLI_linear_allocator.hh"
#include "BLI_map.hh"
#include "BLI_time.hh"

#include "GEO_garment_assembly.hh"
#include "GEO_garment_dynamics.hh"
#include "GEO_garment_material.hh"

#include "garment_solver_contact.hh"

#include "GEO_xpbd_constraint_distance.hh"
#include "GEO_xpbd_constraint_set_params.hh"
#include "GEO_xpbd_updater_gauss_seidel.hh"

namespace blender::geometry {
namespace {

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

static double3 from_float(const float3 &p)
{
  return double3(p.x, p.y, p.z);
}

static float3 to_float(const double3 &p)
{
  return float3(float(p.x), float(p.y), float(p.z));
}

/** Same hinge scale as the Newton energy, so a dihedral constraint uses that stiffness. */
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
                      const double grain_rad)
{
  TriRef out;
  out.v[0] = tri.v0;
  out.v[1] = tri.v1;
  out.v[2] = tri.v2;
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
  out.ok = true;
  return out;
}

static void build_hinges(const GEO_GarmentMesh &mesh,
                         const Span<double2> rest,
                         Vector<HingeRef> &r_hinges)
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
      const int a = vs[e];
      const int b = vs[(e + 1) % 3];
      const int opp = vs[(e + 2) % 3];
      const std::pair<int, int> key(std::min(a, b), std::max(a, b));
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
        acc[index].opp[acc[index].count] = opp;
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
    HingeRef hinge;
    hinge.v0 = item.key.first;
    hinge.v1 = item.key.second;
    hinge.a = side.opp[0];
    hinge.b = side.opp[1];
    hinge.area_a = side.area[0];
    hinge.area_b = side.area[1];
    const double dx = rest[hinge.v1].x - rest[hinge.v0].x;
    const double dy = rest[hinge.v1].y - rest[hinge.v0].y;
    hinge.rest_length_m = std::sqrt(dx * dx + dy * dy);
    if (crease.contains(item.key)) {
      hinge.rest_rad = crease.lookup(item.key);
    }
    r_hinges.append(hinge);
  }
}

class GarmentMembraneConstraintSet
    : public xpbd::TemplatedConstraintSet<GarmentMembraneConstraintSet> {
  Span<TriRef> tris_;
  const GEO_GarmentMaterial *material_;
  MutableSpan<float> lambdas_;
  double max_step_;

 public:
  static constexpr StringRefNull debug_name = "Garment Membrane";

  GarmentMembraneConstraintSet(const Span<TriRef> tris,
                               const GEO_GarmentMaterial &material,
                               MutableSpan<float> lambdas,
                               const double max_step)
      : xpbd::TemplatedConstraintSet<GarmentMembraneConstraintSet>(int(tris.size()), {0}),
        tris_(tris),
        material_(&material),
        lambdas_(lambdas),
        max_step_(max_step)
  {
  }

  void reset_force(const int constraint_i) const
  {
    lambdas_[constraint_i * 3 + 0] = 0.0f;
    lambdas_[constraint_i * 3 + 1] = 0.0f;
    lambdas_[constraint_i * 3 + 2] = 0.0f;
  }

  template<typename UpdaterT>
  void solve_single(const xpbd::ConstraintSetParams &params,
                    UpdaterT &updater,
                    const int constraint_i) const
  {
    const TriRef &tri = tris_[constraint_i];
    if (!tri.ok) {
      return;
    }
    double3 x[3];
    double inv_m[3];
    for (int k = 0; k < 3; k++) {
      x[k] = from_float(params.position(0, tri.v[k]));
      inv_m[k] = params.inv_mass(0, tri.v[k]);
    }
    const double stiffness[3] = {
        material_->warp_n_per_m, material_->weft_n_per_m, material_->shear_n_per_m};
    double alpha[3];
    for (int c = 0; c < 3; c++) {
      alpha[c] = stiffness[c] > 0.0 ?
                     double(params.compliance_term_factor) / (stiffness[c] * tri.area) :
                     0.0;
    }
    auto strain_at = [&](const double3 p[3], double values[3], double3 &f0, double3 &f1) {
      f0 = f1 = double3(0.0);
      for (int k = 0; k < 3; k++) {
        f0 += p[k] * tri.a[k];
        f1 += p[k] * tri.b[k];
      }
      values[0] = 0.5 * (dot3(f0, f0) - 1.0);
      values[1] = 0.5 * (dot3(f1, f1) - 1.0);
      values[2] = dot3(f0, f1);
    };
    double values[3];
    double3 f0, f1;
    strain_at(x, values, f0, f1);
    double3 gradient[3][3];
    for (int k = 0; k < 3; k++) {
      gradient[0][k] = f0 * tri.a[k];
      gradient[1][k] = f1 * tri.b[k];
      gradient[2][k] = f1 * tri.a[k] + f0 * tri.b[k];
    }
    Eigen::Matrix3d system = Eigen::Matrix3d::Zero();
    Eigen::Vector3d rhs = Eigen::Vector3d::Zero();
    double old_error = 0.0;
    for (int c = 0; c < 3; c++) {
      if (!(stiffness[c] > 0.0)) {
        system(c, c) = 1.0;
        continue;
      }
      const double residual = values[c] + alpha[c] * lambdas_[constraint_i * 3 + c];
      old_error += residual * residual;
      rhs[c] = -residual;
      system(c, c) += alpha[c];
      for (int d = 0; d < 3; d++) {
        if (stiffness[d] > 0.0) {
          for (int k = 0; k < 3; k++) {
            system(c, d) += inv_m[k] * dot3(gradient[c][k], gradient[d][k]);
          }
        }
      }
    }
    const Eigen::Vector3d delta = system.ldlt().solve(rhs);
    if (!delta.allFinite()) {
      return;
    }
    double3 offsets[3];
    double largest = 0.0;
    for (int k = 0; k < 3; k++) {
      offsets[k] = (gradient[0][k] * delta[0] + gradient[1][k] * delta[1] +
                    gradient[2][k] * delta[2]) *
                   inv_m[k];
      largest = std::max(largest, len3(offsets[k]));
    }
    double scale = max_step_ > 0.0 && largest > max_step_ ? max_step_ / largest : 1.0;
    /* A coupled Green-strain block is particularly important on skinny seam
     * triangles. Separate scalar projections can undo each other. Backtrack
     * its single multiplier increment so both primal and dual updates agree. */
    bool accepted = false;
    for (int attempt = 0; attempt < 12; attempt++) {
      double3 trial[3];
      for (int k = 0; k < 3; k++) {
        trial[k] = x[k] + offsets[k] * scale;
      }
      double trial_values[3];
      strain_at(trial, trial_values, f0, f1);
      double error = 0.0;
      for (int c = 0; c < 3; c++) {
        if (stiffness[c] > 0.0) {
          const double residual = trial_values[c] +
                                  alpha[c] * (lambdas_[constraint_i * 3 + c] + delta[c] * scale);
          error += residual * residual;
        }
      }
      if (error <= old_error + 1.0e-16) {
        accepted = true;
        break;
      }
      scale *= 0.5;
    }
    if (accepted) {
      for (int c = 0; c < 3; c++) {
        lambdas_[constraint_i * 3 + c] += float(delta[c] * scale);
      }
      for (int k = 0; k < 3; k++) {
        updater.update_position(0, tri.v[k], to_float(offsets[k] * scale));
      }
    }
    updater.add_residual_error(0, float(old_error));
  }

  xpbd::ConstraintColoring color_constraints(LinearAllocator<> & /*memory*/) const override
  {
    xpbd::ConstraintColoring coloring;
    coloring.colors.append(IndexMask(constraints_num_));
    return coloring;
  }
};

class GarmentHingeConstraintSet : public xpbd::TemplatedConstraintSet<GarmentHingeConstraintSet> {
  Span<HingeRef> hinges_;
  double bend_;
  MutableSpan<float> lambdas_;
  double max_step_;

 public:
  static constexpr StringRefNull debug_name = "Garment Hinge";

  GarmentHingeConstraintSet(const Span<HingeRef> hinges,
                            const double bend,
                            MutableSpan<float> lambdas,
                            const double max_step)
      : xpbd::TemplatedConstraintSet<GarmentHingeConstraintSet>(int(hinges.size()), {0}),
        hinges_(hinges),
        bend_(bend),
        lambdas_(lambdas),
        max_step_(max_step)
  {
  }

  void reset_force(const int constraint_i) const
  {
    lambdas_[constraint_i] = 0.0f;
  }

  template<typename UpdaterT>
  void solve_single(const xpbd::ConstraintSetParams &params,
                    UpdaterT &updater,
                    const int constraint_i) const
  {
    const HingeRef &hinge = hinges_[constraint_i];
    const int vs[4] = {hinge.v0, hinge.v1, hinge.a, hinge.b};
    double3 p[4];
    float inv_m[4];
    for (int k = 0; k < 4; k++) {
      p[k] = from_float(params.position(0, vs[k]));
      inv_m[k] = params.inv_mass(0, vs[k]);
    }
    const double area_sum = hinge.area_a + hinge.area_b;
    if (!(hinge.rest_length_m > 0.0) || !(area_sum > 0.0) || !(bend_ > 0.0)) {
      return;
    }
    const double coeff = hinge_coeff(hinge.rest_length_m, area_sum);
    if (!(coeff > 0.0)) {
      return;
    }
    const double theta = GEO_garment_dihedral(p[0], p[1], p[2], p[3]);
    const double cvalue = theta - hinge.rest_rad;
    /* dE = bend * coeff * (theta - rest) * d(theta), so one analytic energy gradient
     * is the dihedral gradient. A centred difference here was most of the tee time. */
    double3 energy_g[4];
    GEO_garment_hinge_gradient(p[0],
                               p[1],
                               p[2],
                               p[3],
                               hinge.rest_rad,
                               hinge.rest_length_m,
                               hinge.area_a,
                               hinge.area_b,
                               bend_,
                               energy_g[0],
                               energy_g[1],
                               energy_g[2],
                               energy_g[3]);
    const double scale = bend_ * coeff * cvalue;
    if (!(std::abs(scale) > 1.0e-12)) {
      return;
    }
    double3 grad[4];
    for (int k = 0; k < 4; k++) {
      grad[k] = mul3(energy_g[k], 1.0 / scale);
    }
    const double alpha = 1.0 / (bend_ * coeff);
    double denom = alpha * double(params.compliance_term_factor);
    for (int k = 0; k < 4; k++) {
      denom += double(inv_m[k]) * dot3(grad[k], grad[k]);
    }
    if (!(denom > 1.0e-16)) {
      return;
    }
    float &lambda = lambdas_[constraint_i];
    double delta = (-cvalue - alpha * double(params.compliance_term_factor) * double(lambda)) /
                   denom;
    double largest_step = 0.0;
    for (int k = 0; k < 4; k++) {
      largest_step = std::max(largest_step, len3(grad[k]) * inv_m[k] * std::abs(delta));
    }
    if (max_step_ > 0.0 && largest_step > max_step_) {
      delta *= max_step_ / largest_step;
    }
    lambda += float(delta);
    for (int k = 0; k < 4; k++) {
      if (!(inv_m[k] > 0.0f)) {
        continue;
      }
      double3 dx = mul3(grad[k], double(inv_m[k]) * delta);
      if (std::isfinite(dx.x) && std::isfinite(dx.y) && std::isfinite(dx.z)) {
        updater.update_position(0, vs[k], to_float(dx));
      }
    }
    updater.add_residual_error(0, float(cvalue * cvalue));
  }

  xpbd::ConstraintColoring color_constraints(LinearAllocator<> & /*memory*/) const override
  {
    xpbd::ConstraintColoring coloring;
    coloring.colors.append(IndexMask(constraints_num_));
    return coloring;
  }
};

class GarmentSeamConstraintSet : public xpbd::TemplatedConstraintSet<GarmentSeamConstraintSet> {
  Span<GEO_GarmentSeamLink> links_;
  MutableSpan<float> lambdas_;
  MutableSpan<float3> weld_lambdas_;
  double max_step_;

 public:
  static constexpr StringRefNull debug_name = "Garment Seam";

  GarmentSeamConstraintSet(const Span<GEO_GarmentSeamLink> links,
                           MutableSpan<float> lambdas,
                           MutableSpan<float3> weld_lambdas,
                           const double max_step)
      : xpbd::TemplatedConstraintSet<GarmentSeamConstraintSet>(int(links.size()), {0}),
        links_(links),
        lambdas_(lambdas),
        weld_lambdas_(weld_lambdas),
        max_step_(max_step)
  {
  }

  void reset_force(const int constraint_i) const
  {
    lambdas_[constraint_i] = 0.0f;
    weld_lambdas_[constraint_i] = float3(0.0f);
  }

  template<typename UpdaterT>
  void solve_single(const xpbd::ConstraintSetParams &params,
                    UpdaterT &updater,
                    const int constraint_i) const
  {
    const GEO_GarmentSeamLink &link = links_[constraint_i];
    if (!(link.stiffness_n_per_m > 0.0) || link.vertex < 0 || link.target0 < 0) {
      return;
    }
    const int count = int(params.positions(0).size());
    if (link.vertex >= count || link.target0 >= count) {
      return;
    }
    const float factor = params.compliance_term_factor;
    const float alpha = float(1.0 / link.stiffness_n_per_m) * factor;
    float &lambda = lambdas_[constraint_i];
    if (link.rest_m <= 1.0e-12) {
      if (link.target1 >= count) {
        return;
      }
      /* E = k/2 |x_v - sum(b_i x_i)|^2 has three linear constraints.
       * Retaining only a scalar multiplier along the current gap loses the
       * previous reaction when another stitch rotates that gap. */
      const bool edge = link.target1 >= 0;
      const double u = edge ? std::clamp(link.target_u, 0.0, 1.0) : 0.0;
      const int vertices[3] = {link.vertex, link.target0, edge ? link.target1 : link.target0};
      double weights[3] = {1.0, -(1.0 - u), -u};
      for (int k = 0; k < 3; k++) {
        for (int j = 0; j < k; j++) {
          if (vertices[k] == vertices[j]) {
            weights[j] += weights[k];
            weights[k] = 0.0;
          }
        }
      }
      double3 gap(0.0);
      double denominator = alpha;
      for (int k = 0; k < 3; k++) {
        gap += from_float(params.position(0, vertices[k])) * weights[k];
        denominator += params.inv_mass(0, vertices[k]) * weights[k] * weights[k];
      }
      if (!(denominator > 1.0e-16)) {
        return;
      }
      float3 &weld_lambda = weld_lambdas_[constraint_i];
      double3 delta = -(gap + from_float(weld_lambda) * alpha) / denominator;
      double largest = 0.0;
      for (int k = 0; k < 3; k++) {
        largest = std::max(largest,
                           len3(delta) * params.inv_mass(0, vertices[k]) * std::abs(weights[k]));
      }
      if (max_step_ > 0.0 && largest > max_step_) {
        delta *= max_step_ / largest;
      }
      weld_lambda += to_float(delta);
      for (int k = 0; k < 3; k++) {
        updater.update_position(
            0, vertices[k], to_float(delta * (params.inv_mass(0, vertices[k]) * weights[k])));
      }
      updater.add_residual_error(0, float(dot3(gap, gap)));
      return;
    }
    if (link.target1 < 0) {
      const xpbd::DistanceConstraintResult result = xpbd::evaluate_distance_constraint(
          params.position(0, link.vertex),
          params.position(0, link.target0),
          params.inv_mass(0, link.vertex),
          params.inv_mass(0, link.target0),
          float(link.rest_m),
          alpha,
          lambda);
      const double largest = std::max(len3(from_float(result.offset0)),
                                      len3(from_float(result.offset1)));
      const float scale = max_step_ > 0.0 && largest > max_step_ ? float(max_step_ / largest) :
                                                                   1.0f;
      lambda += result.delta_lambda * scale;
      updater.update_position(0, link.vertex, result.offset0 * scale);
      updater.update_position(0, link.target0, result.offset1 * scale);
      updater.add_residual_error(0, result.residual_error_squared);
      return;
    }
    if (link.target1 >= count) {
      return;
    }
    const double3 xv = from_float(params.position(0, link.vertex));
    const double3 xa = from_float(params.position(0, link.target0));
    const double3 xb = from_float(params.position(0, link.target1));
    const double u = std::clamp(link.target_u, 0.0, 1.0);
    const double3 target = add3(mul3(xa, 1.0 - u), mul3(xb, u));
    const double3 diff = sub3(xv, target);
    const double length = len3(diff);
    if (!(length > 1.0e-12)) {
      return;
    }
    const double3 dir = mul3(diff, 1.0 / length);
    const double cvalue = length - link.rest_m;
    const double imv = params.inv_mass(0, link.vertex);
    const double ima = params.inv_mass(0, link.target0);
    const double imb = params.inv_mass(0, link.target1);
    const double w = imv + ima * (1.0 - u) * (1.0 - u) + imb * u * u;
    const double denom = w + double(alpha);
    if (!(denom > 1.0e-16)) {
      return;
    }
    double delta = (-cvalue - double(alpha) * double(lambda)) / denom;
    const double largest = std::abs(delta) * std::max({imv, ima * (1.0 - u), imb * u});
    if (max_step_ > 0.0 && largest > max_step_) {
      delta *= max_step_ / largest;
    }
    lambda += float(delta);
    auto push = [&](const int index, const double scale) {
      if (!(params.inv_mass(0, index) > 0.0f)) {
        return;
      }
      double3 dx = mul3(dir, scale * params.inv_mass(0, index) * delta);
      updater.update_position(0, index, to_float(dx));
    };
    push(link.vertex, 1.0);
    push(link.target0, -(1.0 - u));
    push(link.target1, -u);
    updater.add_residual_error(0, float(cvalue * cvalue));
  }

  xpbd::ConstraintColoring color_constraints(LinearAllocator<> & /*memory*/) const override
  {
    xpbd::ConstraintColoring coloring;
    coloring.colors.append(IndexMask(constraints_num_));
    return coloring;
  }
};

static double cloth_energy(const GEO_GarmentMesh &mesh,
                           const Span<double2> rest,
                           const Span<double3> pos,
                           const Span<HingeRef> hinges,
                           const GEO_GarmentMaterial &material,
                           const bool triangle_grain,
                           const double grain_rad)
{
  double energy = 0.0;
  for (const GEO_GarmentMeshTriangle &tri : mesh.triangles) {
    const double grain = triangle_grain ? std::atan2(tri.warp_y, tri.warp_x) : grain_rad;
    GEO_GarmentStrain strain;
    if (GEO_garment_triangle_strain(rest[tri.v0],
                                    rest[tri.v1],
                                    rest[tri.v2],
                                    pos[tri.v0],
                                    pos[tri.v1],
                                    pos[tri.v2],
                                    grain,
                                    strain))
    {
      energy += GEO_garment_membrane_energy(strain, material);
    }
  }
  for (const HingeRef &hinge : hinges) {
    energy += GEO_garment_hinge_energy(pos[hinge.v0],
                                       pos[hinge.v1],
                                       pos[hinge.a],
                                       pos[hinge.b],
                                       hinge.rest_rad,
                                       hinge.rest_length_m,
                                       hinge.area_a,
                                       hinge.area_b,
                                       material.bend_n_m);
  }
  return energy;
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

}  // namespace

namespace {

/** Hard unilateral contacts. Multipliers and friction impulses persist through
 * the sweeps of one fixed prediction and reset with the next outer step. */
static double project_body_contacts(const GEO_GarmentSolveInput &input,
                                    const BodySurface &body,
                                    const Span<double3> start,
                                    const Span<float> inv_mass,
                                    MutableSpan<double> normal_lambda,
                                    MutableSpan<double3> tangent_lambda,
                                    MutableSpan<float3> positions)
{
  const double limit = input.material.thickness_m + std::max(0.0, input.body_clearance_m);
  const int slots = 1 + int(input.planes.size());
  Array<double3> x(positions.size());
  for (const int i : positions.index_range()) {
    x[i] = from_float(positions[i]);
    if (!(inv_mass[i] > 0.0f)) {
      continue;
    }
    SkinHit skin = nearest_skin(body, x[i]);
    sweep_body(body, start[i], x[i], limit, &skin);
    auto apply = [&](const int slot,
                     const double3 &origin,
                     const double3 &normal,
                     const double clearance,
                     const double friction) {
      const int index = i * slots + slot;
      const double weight = inv_mass[i];
      const double value = dot3(x[i] - origin, normal) - clearance;
      const double old_lambda = normal_lambda[index];
      const double next_lambda = std::max(0.0, old_lambda - value / weight);
      x[i] += normal * ((next_lambda - old_lambda) * weight);
      normal_lambda[index] = next_lambda;
      const double3 anchor = input.friction_anchor_m.size() == positions.size() ?
                                 input.friction_anchor_m[i] :
                                 start[i];
      const double repair = std::max(0.0, clearance - dot3(anchor - origin, normal)) / weight;
      const double cone = std::max(0.0, friction) * std::max(0.0, next_lambda - repair);
      const double3 displacement = x[i] - anchor;
      const double3 tangent = displacement - normal * dot3(displacement, normal);
      const double3 old_tangent = tangent_lambda[index];
      double3 next_tangent = old_tangent - tangent / weight;
      next_tangent -= normal * dot3(next_tangent, normal);
      const double length = len3(next_tangent);
      if (length > cone && length > 1.0e-16) {
        next_tangent *= cone / length;
      }
      x[i] += (next_tangent - old_tangent) * weight;
      tangent_lambda[index] = next_tangent;
    };
    if (skin.hit) {
      apply(0, skin.closest, skin.normal, limit, input.material.friction);
    }
    else {
      normal_lambda[i * slots] = 0.0;
      tangent_lambda[i * slots] = double3(0.0);
    }
    for (const int p : input.planes.index_range()) {
      const auto &plane = input.planes[p];
      apply(1 + p,
            plane.origin,
            garment_contact::normalized(plane.normal, double3(0.0, 0.0, 1.0)),
            plane.thickness_m,
            plane.friction);
    }
  }
  /* Body features distribute contact to a barycentric cloth point. They are
   * unilateral constraints, not three pinned cloth corners. */
  const auto features = garment_contact::body_features(body, *input.mesh, start, x, limit);
  for (int pass = 0; pass < 4; pass++) {
    for (const auto &row : features) {
      const double depth = garment_contact::feature_depth(row, x);
      if (!(depth > 0.0)) {
        continue;
      }
      double denominator = 0.0;
      for (int k = 0; k < 3; k++) {
        denominator += inv_mass[row.v[k]] * row.bary[k] * row.bary[k];
      }
      if (!(denominator > 1.0e-16)) {
        continue;
      }
      const double multiplier = depth / denominator;
      for (int k = 0; k < 3; k++) {
        x[row.v[k]] += row.normal * (inv_mass[row.v[k]] * row.bary[k] * multiplier);
      }
    }
  }
  double residual = 0.0;
  for (const int i : positions.index_range()) {
    positions[i] = to_float(x[i]);
    if (!(inv_mass[i] > 0.0f)) {
      continue;
    }
    const SkinHit hit = nearest_skin(body, x[i]);
    if (hit.hit) {
      residual = std::max(residual, limit - hit.sd);
    }
    for (const auto &plane : input.planes) {
      residual = std::max(residual,
                          plane.thickness_m -
                              dot3(x[i] - plane.origin,
                                   garment_contact::normalized(plane.normal, double3(0, 0, 1))));
    }
  }
  for (const auto &row : features) {
    residual = std::max(residual, garment_contact::feature_depth(row, x));
  }
  return residual;
}

}  // namespace

GEO_GarmentSolveReport GEO_garment_solve_xpbd(const GEO_GarmentSolveInput &input,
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
  Array<float3> positions(n), velocities(n, float3(0.0f)), prev(n);
  Array<float> inv_mass(n, 0.0f);
  for (int i = 0; i < n; i++) {
    rest[i] = double2(GEO_garment_mm_to_m(mesh.vertices[i].rest_mm_x),
                      GEO_garment_mm_to_m(mesh.vertices[i].rest_mm_y));
    x[i] = input.initial_position_m.size() == n ? input.initial_position_m[i] :
                                                  double3(rest[i].x, rest[i].y, 0.0);
    positions[i] = prev[i] = to_float(x[i]);
    const double mass = mesh.vertices[i].mass_kg;
    inv_mass[i] = pinned[i] || !(mass > 0.0) ? 0.0f : float(1.0 / mass);
  }
  Vector<TriRef> tris;
  for (const auto &tri : mesh.triangles) {
    const double grain = input.triangle_grain && (tri.warp_x != 0.0 || tri.warp_y != 0.0) ?
                             std::atan2(tri.warp_y, tri.warp_x) :
                             input.grain_rad;
    tris.append(tri_ref(tri, rest, grain));
  }
  Vector<HingeRef> hinges;
  build_hinges(mesh, rest, hinges);
  BodySurface body;
  build_body_surface(input.body_position_m, input.body_triangles, body);
  const bool have_contact = body.tree || !input.planes.is_empty();
  Array<float> membrane_lambda(std::max<int64_t>(1, tris.size() * 3), 0.0f);
  Array<float> hinge_lambda(std::max<int64_t>(1, hinges.size()), 0.0f);
  Array<float> seam_lambda(std::max<int64_t>(1, input.seam_links.size()), 0.0f);
  Array<float3> weld_lambda(std::max<int64_t>(1, input.seam_links.size()), float3(0.0f));
  const double max_step = input.settings.max_step_m;
  GarmentMembraneConstraintSet membrane(tris, input.material, membrane_lambda, max_step);
  GarmentHingeConstraintSet hinge(hinges, input.material.bend_n_m, hinge_lambda, max_step);
  GarmentSeamConstraintSet seams(input.seam_links, seam_lambda, weld_lambda, max_step);
  xpbd::GeometryRef geometry;
  geometry.positions = positions;
  geometry.velocities = velocities;
  geometry.prev_positions = prev;
  geometry.inv_masses = inv_mass;
  const double dt = std::max(input.settings.dt_s, 1.0e-4);
  double3 accel = input.accel_m_s2;
  if (input.gravity) {
    accel.z -= 9.81;
  }
  const int sweeps = std::max(1, input.settings.xpbd_constraint_iterations);
  const int contact_slots = 1 + int(input.planes.size());
  Array<double> normal_lambda(n * contact_slots, 0.0);
  Array<double3> tangent_lambda(n * contact_slots, double3(0.0));
  const double clock = BLI_time_now_seconds();
  const bool trace_phases = std::getenv("BLENDER_GARMENT_XPBD_PHASES") != nullptr;
  double seam_s = 0.0, membrane_s = 0.0, hinge_s = 0.0, contact_s = 0.0;
  int used = 0;
  double last_motion = 0.0, contact_residual = 0.0, local_residual = 0.0;
  bool settled = false;
  double step_scale = 1.0;
  for (; used < input.settings.max_iterations; used++) {
    if (input.stop && *input.stop) {
      report.cancelled = true;
      break;
    }
    const Array<double3> start(x);
    const double gap_before = GEO_garment_seam_gap(start, input.seam_links);
    for (int i = 0; i < n; i++) {
      double3 step(0.0);
      if (inv_mass[i] > 0.0f) {
        step = accel * (dt * dt);
        if (input.force_n.size() == n) {
          step += input.force_n[i] * ((dt * dt) / mesh.vertices[i].mass_kg);
        }
        const double length = len3(step);
        if (max_step > 0.0 && length > max_step) {
          step *= max_step / length;
        }
      }
      prev[i] = to_float(start[i]);
      positions[i] = to_float(start[i] + step);
    }
    membrane.reset_forces();
    hinge.reset_forces();
    seams.reset_forces();
    normal_lambda.fill(0.0);
    tangent_lambda.fill(double3(0.0));
    xpbd::ConstraintSetParams params(Span<xpbd::GeometryRef>(&geometry, 1), float(dt));
    xpbd::GaussSeidelUpdater updater(Span<xpbd::GeometryRef>(&geometry, 1));
    auto trace_phase = [&](const int sweep, const char *phase) {
      if (!trace_phases || used != 0 || (sweep != 0 && sweep != sweeps - 1)) {
        return;
      }
      Array<double3> phase_positions(n);
      for (int i = 0; i < n; i++) {
        phase_positions[i] = from_float(positions[i]);
      }
      const double energy = cloth_energy(mesh,
                                         rest,
                                         phase_positions,
                                         hinges,
                                         input.material,
                                         input.triangle_grain,
                                         input.grain_rad);
      std::fprintf(
          stdout, "garment xpbd phase sweep=%d phase=%s energy=%.9g\n", sweep, phase, energy);
      std::fflush(stdout);
    };
    for (int sweep = 0; sweep < sweeps; sweep++) {
      const Array<float3> local_start(positions);
      double phase_start = BLI_time_now_seconds();
      seams.solve_sequential_all(params, updater);
      seam_s += BLI_time_now_seconds() - phase_start;
      trace_phase(sweep, "seams");
      /* Bending can substantially distort skinny seam triangles in one local
       * projection. Restore their coupled material strain before contact,
       * instead of ending every sweep immediately after that distortion. */
      phase_start = BLI_time_now_seconds();
      hinge.solve_sequential_all(params, updater);
      hinge_s += BLI_time_now_seconds() - phase_start;
      trace_phase(sweep, "hinge");
      phase_start = BLI_time_now_seconds();
      membrane.solve_sequential_all(params, updater);
      membrane_s += BLI_time_now_seconds() - phase_start;
      trace_phase(sweep, "membrane");
      phase_start = BLI_time_now_seconds();
      if (have_contact) {
        contact_residual = project_body_contacts(
            input, body, start, inv_mass, normal_lambda, tangent_lambda, positions);
      }
      contact_s += BLI_time_now_seconds() - phase_start;
      trace_phase(sweep, "contact");
      local_residual = 0.0;
      for (int i = 0; i < n; i++) {
        local_residual = std::max(local_residual, len3(from_float(positions[i] - local_start[i])));
      }
      if (input.stop && *input.stop) {
        report.cancelled = true;
        break;
      }
    }
    if (report.cancelled) {
      break;
    }
    double motion = 0.0;
    bool finite = true;
    for (int i = 0; i < n; i++) {
      x[i] = inv_mass[i] > 0.0f ? from_float(positions[i]) : start[i];
      finite &= std::isfinite(x[i].x) && std::isfinite(x[i].y) && std::isfinite(x[i].z);
      motion = std::max(motion, len3(x[i] - start[i]));
    }
    const double scale = step_scale *
                         (max_step > 0.0 && motion > max_step ? max_step / motion : 1.0);
    last_motion = 0.0;
    for (int i = 0; i < n; i++) {
      x[i] = start[i] + (x[i] - start[i]) * scale;
      last_motion = std::max(last_motion, len3(x[i] - start[i]));
    }
    const double gap = finite ? GEO_garment_seam_gap(x, input.seam_links) : gap_before;
    const double energy =
        finite ?
            cloth_energy(
                mesh, rest, x, hinges, input.material, input.triangle_grain, input.grain_rad) :
            0.0;
    if (!finite || gap > gap_before + 0.02 || last_motion > 0.25 ||
        energy > (input.seam_links.is_empty() ? 1.0e3 : 1.0e5))
    {
      x = start;
      step_scale *= 0.5;
      if (step_scale < 0.05) {
        break;
      }
      continue;
    }
    step_scale = std::min(1.0, 2.0 * step_scale);
    if (seam_excess(x, input.seam_links) <= 0.001 && last_motion < 0.0005 &&
        contact_residual < 1.0e-6 && local_residual < 0.0005 && scale == 1.0)
    {
      settled = true;
      used++;
      break;
    }
  }
  report.iterations = used;
  report.linear_s = BLI_time_now_seconds() - clock;
  report.energy = cloth_energy(
      mesh, rest, x, hinges, input.material, input.triangle_grain, input.grain_rad);
  /* The complete-step guard can interpolate away from the contact-projected
   * trial. Report at least the nodal violation at the returned positions,
   * instead of presenting the unaccepted trial's feasibility as the result. */
  if (have_contact) {
    const double limit = input.material.thickness_m + std::max(0.0, input.body_clearance_m);
    for (int i = 0; i < n; i++) {
      if (!(inv_mass[i] > 0.0f)) {
        continue;
      }
      const SkinHit hit = nearest_skin(body, x[i]);
      if (hit.hit) {
        contact_residual = std::max(contact_residual, limit - hit.sd);
      }
      for (const auto &plane : input.planes) {
        const double3 normal = garment_contact::normalized(plane.normal, double3(0, 0, 1));
        contact_residual = std::max(contact_residual,
                                    plane.thickness_m - dot3(x[i] - plane.origin, normal));
      }
    }
  }
  report.residual = last_motion;
  report.contact_residual_m = contact_residual;
  report.local_residual_m = local_residual;
  report.converged = settled && !report.cancelled && contact_residual < 1.0e-6;
  r_position_m.extend(x);
  std::fprintf(stdout,
               "garment dynamics xpbd iterations=%d s=%.4f energy=%.6g motion_mm=%.3f "
               "contact_mm=%.6f local_mm=%.6f converged=%d seam_s=%.4f membrane_s=%.4f "
               "hinge_s=%.4f contact_s=%.4f\n",
               used,
               report.linear_s,
               report.energy,
               last_motion * 1000.0,
               contact_residual * 1000.0,
               local_residual * 1000.0,
               report.converged,
               seam_s,
               membrane_s,
               hinge_s,
               contact_s);
  std::fflush(stdout);
  return report;
}

}  // namespace blender::geometry
