/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup edcurve
 *
 * Baked match, blend, variable-radius fillet, and corner-patch constructors.
 * They read boundary derivatives and write a new Nurb plus a NurbTrim.
 * Match and Blend record a construction step.
 */

#include <cstddef>

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

#include "GEO_sheet.hh"

namespace blender {
struct Main;
struct Nurb;
struct Object;
struct wmOperatorType;

void SURFACE_OT_match(wmOperatorType *ot);
void SURFACE_OT_blend(wmOperatorType *ot);
void SURFACE_OT_center_fill(wmOperatorType *ot);
void SURFACE_OT_continuity_check(wmOperatorType *ot);
void SURFACE_OT_match_blend_tweak(wmOperatorType *ot);
void SURFACE_OT_fillet_variable(wmOperatorType *ot);
void SURFACE_OT_corner_patch(wmOperatorType *ot);

/**
 * Where a chip for boundary \a nu of \a ob goes: the middle of a curve, or the middle of the side of
 * a surface nearest to \a near (\a side, or any open side for -1). \a r_curve tells a curve, which
 * has no cross-derivative and so stays at G0.
 */
bool ED_patch_input_anchor(Object *ob, Nurb *nu, int side, const float near[3], float r_co[3], bool *r_curve);

/**
 * The normal angle (radians) over which the faces at a corner disagree: no surface can be G1 to
 * both, and the corner zone is left out of the cross measures (#bke::nurbs_seam::Options).
 */
constexpr float ED_SEAM_ANGLE_TOL = 0.017453292f;

/**
 * How well two surfaces meet along a seam, by #bke::nurbs_seam in double precision: what a view
 * chip shows on hover and a row of the seam table holds. G1 to G3 leave out the zone of a corner
 * whose faces disagree (the angle at the end of the seam is over #ED_SEAM_ANGLE_TOL): from the end
 * until the angle is within it, at most a third of the seam.
 */
struct EdSeamDeviation {
  /** The largest distance between the two sides. */
  float g0 = -1.0f;
  /** The largest angle between their normals (radians), out of the corner zones; -1 for none. */
  float g1 = -1.0f;
  /** The largest difference of their normal curvatures across the seam (1 / length); -1 for none. */
  float g2 = -1.0f;
  /** The largest difference of the rate of that curvature across the seam (1 / length^2). */
  float g3 = -1.0f;
  /** The largest angle in the corner zones (radians); -1 when no corner disagrees. */
  float corner = -1.0f;
  float length = 0.0f;
  /** Where each of g0 to g3 is largest: the fraction along the seam and the world point. */
  float at[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  float3 co[4];
  /**
   * The tolerance of each of g0 to g3 (the distance at least #floor): the seam tolerance of the
   * curves, and the reference length of the roles of the two surfaces.
   */
  float tol[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  /** The float quantisation floor of the distance. */
  float floor = 0.0f;
  /** The highest G^k met within #tol, -1 when not even G0. */
  int level = -1;
  int samples = 0;

  float value(const int k) const
  {
    return k == 0 ? g0 : k == 1 ? g1 : k == 2 ? g2 : g3;
  }
};

/**
 * Measure along \a pts (world space, along the seam) how surface \a nu_b of \a ob_b meets surface
 * \a nu_a of \a ob_a. Without \a nu_a (a curve edge) only the distance of the points is measured.
 */
bool ED_surface_seam_deviation(
    Span<float3> pts, Object *ob_a, const Nurb *nu_a, Object *ob_b, const Nurb *nu_b, EdSeamDeviation &r);

/**
 * As #ED_surface_seam_deviation, along a parameter correspondence: \a uv holds pairs (u_a, v_a,
 * u_b, v_b) of each surface's own parameters, in order along the seam.
 */
bool ED_surface_seam_deviation_uv(Span<float4> uv,
                                  Object *ob_a,
                                  const Nurb *nu_a,
                                  Object *ob_b,
                                  const Nurb *nu_b,
                                  EdSeamDeviation &r);

/** The scene unit in metres, for the default seam tolerance (0.001 mm). */
double ED_seam_unit_scale();

/** One line of \a dev for a report: each measure, where it peaks, its tolerance, the level met. */
void ED_seam_deviation_describe(const EdSeamDeviation &dev, char *dst, size_t dst_maxncpy);

/**
 * #ED_surface_seam_deviation of result \a nu_out of \a ob_out along boundary \a nu of \a ob: the
 * curve, or side \a side of the surface (or for -1 its side nearest \a near, as
 * #ED_patch_input_anchor chooses).
 */
bool ED_patch_input_deviation(Object *ob,
                              Nurb *nu,
                              int side,
                              const float near[3],
                              Object *ob_out,
                              const Nurb *nu_out,
                              EdSeamDeviation &r);

/** A continuity link stored on a surface (`surf_link`): which record, its edge here, its level. */
struct EdSurfLinkEdge {
  int record;
  int side;
  int cont;
  /** This surface follows the other one. */
  bool dependent;
};

/** The continuity links of \a ob, up to \a capacity. \return How many. */
int ED_curve_link_edges(Object *ob, EdSurfLinkEdge *r_edges, int capacity);
/** The first surface of \a ob, the one its links are about. */
Nurb *ED_curve_link_surface(Object *ob);
/**
 * Set link \a record of \a ob, and its other half on the other surface, to continuity \a cont,
 * then rebuild the dependent rows. \return False when the record or the other surface is gone.
 */
bool ED_curve_link_set_continuity(Main *bmain, Object *ob, int record, int cont);
/** #ED_surface_seam_deviation of link \a record of \a ob: along its edge here, to the other surface. */
bool ED_curve_link_deviation(Main *bmain, Object *ob, int record, EdSeamDeviation &r);
/** The other surface of link \a record of \a ob, null when gone. */
Object *ED_curve_link_other(Main *bmain, Object *ob, int record);

/**
 * Point and outward cross derivatives 1 to 3 of side \a side (0 U start .. 3 V end) of \a nu at
 * \a t (0..1 along it), exact on the edge (double evaluator), in world space for \a ob.
 */
bool ED_surface_edge_jet_exact(
    Object *ob, const Nurb *nu, int side, float t, float p[3], float d1[3], float d2[3], float d3[3]);
/** One polynomial span each way and no weights: its rows hold cross derivatives exactly. */
bool ED_surface_exact_rows(const Nurb *nu);

void SURFACE_OT_patch_fill(wmOperatorType *ot);
void SURFACE_OT_continuity_link(wmOperatorType *ot);
}  // namespace blender
