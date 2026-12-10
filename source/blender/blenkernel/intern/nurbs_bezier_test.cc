/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include "BKE_curve.hh"
#include "BKE_nurbs_bezier.hh"
#include "BKE_nurbs_deriv.hh"

#include "BLI_math_vector.hh"

#include "DNA_curve_types.h"

#include "MEM_guardedalloc.h"

#include "testing/testing.h"

#include <cstring>

namespace blender::bke::nurbs_bezier::tests {

struct OwnedNurb {
  Nurb nu{};
  OwnedNurb() = default;
  OwnedNurb(const OwnedNurb &) = delete;
  OwnedNurb &operator=(const OwnedNurb &) = delete;
  OwnedNurb(OwnedNurb &&other) noexcept
  {
    std::memcpy(&nu, &other.nu, sizeof(Nurb));
    other.nu.bp = nullptr;
    other.nu.knotsu = nullptr;
    other.nu.knotsv = nullptr;
  }
  OwnedNurb &operator=(OwnedNurb &&other) noexcept
  {
    if (this != &other) {
      this->~OwnedNurb();
      std::memcpy(&nu, &other.nu, sizeof(Nurb));
      other.nu.bp = nullptr;
      other.nu.knotsu = nullptr;
      other.nu.knotsv = nullptr;
    }
    return *this;
  }
  ~OwnedNurb()
  {
    if (nu.bp != nullptr) {
      MEM_freeN(nu.bp);
    }
    if (nu.knotsu != nullptr) {
      MEM_freeN(nu.knotsu);
    }
    if (nu.knotsv != nullptr) {
      MEM_freeN(nu.knotsv);
    }
  }
};

static OwnedNurb make_surface(const int pntsu,
                              const int pntsv,
                              const int orderu,
                              const int orderv,
                              const eNurbKnotFlag flagu,
                              const eNurbKnotFlag flagv,
                              const bool rational)
{
  OwnedNurb owned;
  Nurb &nu = owned.nu;
  nu.type = CU_NURBS;
  nu.pntsu = pntsu;
  nu.pntsv = pntsv;
  nu.orderu = short(orderu);
  nu.orderv = short(orderv);
  nu.flagu = flagu;
  nu.flagv = flagv;
  nu.bp = MEM_calloc_arrayN<BPoint>(size_t(pntsu * pntsv), __func__);
  for (int j = 0; j < pntsv; j++) {
    for (int i = 0; i < pntsu; i++) {
      BPoint &bp = nu.bp[j * pntsu + i];
      bp.vec[0] = float(i) * 0.35f;
      bp.vec[1] = float(j) * 0.28f;
      bp.vec[2] = 0.15f * float(i * j) - 0.05f * float(i * i);
      bp.vec[3] = 1.0f;
      if (rational && ((i + j) % 3 == 0)) {
        bp.vec[3] = (i == 0 && j == 0) ? 0.35f : 2.5f;
      }
    }
  }
  BKE_nurb_knot_calc_u(&nu);
  BKE_nurb_knot_calc_v(&nu);
  return owned;
}

static double length3(const double x, const double y, const double z)
{
  return std::sqrt(x * x + y * y + z * z);
}

static void expect_matches(const Nurb &nu, const Surface &surf, const double tol_p, const double tol_d)
{
  ASSERT_TRUE(surf.ok);
  float umin, umax, vmin, vmax;
  BKE_nurbs_domain(const_cast<Nurb *>(&nu), &umin, &umax, &vmin, &vmax);
  double worst_p = 0.0;
  double worst_d1 = 0.0;
  double worst_d2 = 0.0;
  for (int j = 0; j <= 10; j++) {
    for (int i = 0; i <= 10; i++) {
      const double u = double(umin) + (double(umax) - double(umin)) * (double(i) / 10.0);
      const double v = double(vmin) + (double(vmax) - double(vmin)) * (double(j) / 10.0);
      nurbs_deriv::Deriv3<double> ref;
      ASSERT_TRUE(nurbs_deriv::eval_surface<double>(&nu, u, v, ref)) << u << " " << v;
      const Eval got = evaluate(surf, u, v);
      ASSERT_TRUE(got.ok) << u << " " << v;
      worst_p = std::max(worst_p,
                          length3(double(got.p.x) - ref.point.x,
                                  double(got.p.y) - ref.point.y,
                                  double(got.p.z) - ref.point.z));
      worst_d1 = std::max(worst_d1,
                           length3(double(got.du.x) - ref.du.x,
                                   double(got.du.y) - ref.du.y,
                                   double(got.du.z) - ref.du.z));
      worst_d1 = std::max(worst_d1,
                           length3(double(got.dv.x) - ref.dv.x,
                                   double(got.dv.y) - ref.dv.y,
                                   double(got.dv.z) - ref.dv.z));
      worst_d2 = std::max(worst_d2,
                           length3(double(got.duu.x) - ref.duu.x,
                                   double(got.duu.y) - ref.duu.y,
                                   double(got.duu.z) - ref.duu.z));
      worst_d2 = std::max(worst_d2,
                           length3(double(got.duv.x) - ref.duv.x,
                                   double(got.duv.y) - ref.duv.y,
                                   double(got.duv.z) - ref.duv.z));
      worst_d2 = std::max(worst_d2,
                           length3(double(got.dvv.x) - ref.dvv.x,
                                   double(got.dvv.y) - ref.dvv.y,
                                   double(got.dvv.z) - ref.dvv.z));
      const double3 nref = math::cross(ref.du, ref.dv);
      const double nlen = math::length(nref);
      ASSERT_GT(nlen, 1.0e-8);
      const double3 nn = nref / nlen;
      const double nd = length3(double(got.n.x) - nn.x, double(got.n.y) - nn.y, double(got.n.z) - nn.z);
      EXPECT_LT(nd, 1.0e-5) << u << " " << v;
    }
  }
  EXPECT_LT(worst_p, tol_p) << "position";
  EXPECT_LT(worst_d1, tol_d) << "first derivative";
  EXPECT_LT(worst_d2, tol_d) << "second derivative";
}

TEST(nurbs_bezier, SingleSpan)
{
  OwnedNurb owned = make_surface(4, 4, 4, 4, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT, false);
  ASSERT_NE(owned.nu.knotsu, nullptr);
  Surface surf;
  ASSERT_TRUE(build(owned.nu, surf));
  EXPECT_EQ(surf.spans_u, 1);
  EXPECT_EQ(surf.spans_v, 1);
  expect_matches(owned.nu, surf, 1.0e-6, 1.0e-5);
}

TEST(nurbs_bezier, SeveralSpansRational)
{
  OwnedNurb owned = make_surface(6, 5, 4, 3, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT, true);
  ASSERT_NE(owned.nu.knotsu, nullptr);
  Surface surf;
  ASSERT_TRUE(build(owned.nu, surf));
  EXPECT_GT(surf.spans_u, 1);
  expect_matches(owned.nu, surf, 1.0e-6, 1.0e-5);
}

TEST(nurbs_bezier, Cyclic)
{
  OwnedNurb owned = make_surface(6, 4, 4, 4, CU_NURB_CYCLIC, CU_NURB_ENDPOINT, false);
  ASSERT_NE(owned.nu.knotsu, nullptr);
  Surface surf;
  ASSERT_TRUE(build(owned.nu, surf));
  expect_matches(owned.nu, surf, 1.0e-5, 1.0e-4);
}

TEST(nurbs_bezier, BezierKnotsAndCircle)
{
  OwnedNurb bezier = make_surface(
      7, 4, 4, 4, eNurbKnotFlag(CU_NURB_ENDPOINT | CU_NURB_BEZIER), CU_NURB_ENDPOINT, true);
  ASSERT_NE(bezier.nu.knotsu, nullptr);
  Surface surf;
  ASSERT_TRUE(build(bezier.nu, surf));
  EXPECT_GT(surf.spans_u, 1);
  expect_matches(bezier.nu, surf, 1.0e-6, 1.0e-5);

  OwnedNurb circle = make_surface(
      8, 4, 3, 4, eNurbKnotFlag(CU_NURB_CYCLIC | CU_NURB_BEZIER), CU_NURB_ENDPOINT, true);
  ASSERT_NE(circle.nu.knotsu, nullptr);
  Surface ring;
  ASSERT_TRUE(build(circle.nu, ring));
  EXPECT_GE(ring.spans_u, 4);
  expect_matches(circle.nu, ring, 1.0e-5, 1.0e-4);
}

}  // namespace blender::bke::nurbs_bezier::tests
