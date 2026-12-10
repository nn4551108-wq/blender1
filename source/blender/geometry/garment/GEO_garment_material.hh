/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Grain-frame membrane and hinge bending. Stretch, shear, and bend are
 * evaluated in the cloth grain, not along triangulation edges.
 * The document UI is millimetres. This layer converts to metres, kilograms,
 * and seconds. Results are uncalibrated until a measured fabric batch exists.
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

namespace blender::geometry {

/** SI view of a fabric profile. Lengths are metres. Stiffness is N/m and N·m. */
struct GEO_GarmentMaterial {
  double density_kg_m2 = 0.20;
  double thickness_m = 0.0004;
  double warp_n_per_m = 4000.0;
  double weft_n_per_m = 1000.0;
  double shear_n_per_m = 400.0;
  double bend_n_m = 1.0e-3;
  double friction = 0.30;
  int source = 1;
  int calibration_version = 0;
};

struct GEO_GarmentStrain {
  double warp = 0.0;
  double weft = 0.0;
  double shear = 0.0;
  double area_m2 = 0.0;
};

double GEO_garment_mm_to_m(double mm);
double GEO_garment_m_to_mm(double m);
double GEO_garment_mm2_to_m2(double mm2);
double GEO_garment_m2_to_mm2(double m2);
/** Display force is the centinewton, the textile-lab unit. Solver force is the newton. */
double GEO_garment_n_to_cn(double newton);
double GEO_garment_cn_to_n(double centinewton);

/**
 * Green strain of one triangle in the grain frame.
 * Rest positions are metres in the net plane. Current positions are metres.
 * #grain_rad is the warp direction measured from the net +X axis.
 * Shear is the engineering shear, twice the off-diagonal Green component.
 */
bool GEO_garment_triangle_strain(const double2 &rest0,
                                 const double2 &rest1,
                                 const double2 &rest2,
                                 const double3 &x0,
                                 const double3 &x1,
                                 const double3 &x2,
                                 double grain_rad,
                                 GEO_GarmentStrain &r_strain);

double GEO_garment_membrane_energy(const GEO_GarmentStrain &strain,
                                   const GEO_GarmentMaterial &material);

/** Adds the derivative of membrane energy with respect to the current positions. */
void GEO_garment_membrane_gradient(const double2 &rest0,
                                   const double2 &rest1,
                                   const double2 &rest2,
                                   const double3 &x0,
                                   const double3 &x1,
                                   const double3 &x2,
                                   double grain_rad,
                                   const GEO_GarmentMaterial &material,
                                   double3 &g0,
                                   double3 &g1,
                                   double3 &g2);

/**
 * Exact second derivative of the membrane energy, 9x9 row-major over
 * (corner, axis). It is indefinite under compression. False, with zeros, for a
 * degenerate rest triangle.
 */
bool GEO_garment_membrane_hessian(const double2 &rest0,
                                  const double2 &rest1,
                                  const double2 &rest2,
                                  const double3 &x0,
                                  const double3 &x1,
                                  const double3 &x2,
                                  double grain_rad,
                                  const GEO_GarmentMaterial &material,
                                  double r_hessian[81]);

/** Signed dihedral. Zero when the two triangles are coplanar and agree. */
double GEO_garment_dihedral(const double3 &p0, const double3 &p1, const double3 &p2, const double3 &p3);

/**
 * Hinge energy. The coefficient uses rest length and rest areas so a rigid
 * motion and a change of mesh size keep the same flexural rigidity.
 */
double GEO_garment_hinge_energy(const double3 &p0,
                                const double3 &p1,
                                const double3 &p2,
                                const double3 &p3,
                                double rest_rad,
                                double rest_length_m,
                                double rest_area_a_m2,
                                double rest_area_b_m2,
                                double bend_n_m);

/** Derivative of #GEO_garment_hinge_energy for the four hinge vertices. */
void GEO_garment_hinge_gradient(const double3 &p0,
                                const double3 &p1,
                                const double3 &p2,
                                const double3 &p3,
                                double rest_rad,
                                double rest_length_m,
                                double rest_area_a_m2,
                                double rest_area_b_m2,
                                double bend_n_m,
                                double3 &g0,
                                double3 &g1,
                                double3 &g2,
                                double3 &g3);

double GEO_garment_float_roundtrip_error(Span<double3> position_m);

}  // namespace blender::geometry
