/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * Shared fitting for NURBS tools. A tool builds its exact sections however it
 * needs (sweep frames, rolling ball contacts, blend cross rows, intersection
 * marches, offset points), then hands the dense samples to #fit_rows_v,
 * #fit_rows_u, #fit_surface or #fit_curve. The row count, the degree and the
 * tolerance then follow one rule instead of a constant per tool.
 *
 * Samples that turn by more than a corner angle split the fit. Each piece is
 * fitted on its own and the pieces meet with full multiplicity knots, so the
 * result stays cubic and the corner stays sharp (C0) and exact.
 */


#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

struct Nurb;

namespace blender::bke::nurbs_fit {

/** Cubic along fitted directions. */
constexpr int default_order = 4;
/** Most control rows a fit may add in one direction. */
constexpr int max_fit_rows = 128;
/**
 * Turning angle between two sample steps above which the sample is a corner.
 * Dense samples of a smooth section turn by a few degrees per step.
 */
constexpr float default_corner_angle = 0.52359878f; /* 30 degrees. */

/** Fit tolerance for a model of the given size: 1e-4 of it, never below 1e-6. */
float tolerance_from_size(float size);
/** #tolerance_from_size of the bounding box diagonal of the points. */
float tolerance_from_points(Span<float3> points);

/**
 * Dense sample count for a direction with this many polynomial spans, so the fit
 * has enough rows to pick from: 32 per span, between 65 and 513. A fit uses at
 * most one control row per two samples.
 */
int dense_sample_count(int spans);

struct FitStats {
  int samples = 0;
  int rows = 0;
  int spans = 0;
  int order = 0;
  /** Sharp samples the fit kept as C0 knots. */
  int corners = 0;
  float max_error = 0.0f;
  float tolerance = 0.0f;
};

/**
 * `resolv` for a fitted direction: display about as many rows as there were
 * samples, between 4 and 16 per span.
 */
int display_resolution(const FitStats &stats);

/**
 * Refit the V direction of `samples`, whose V rows are exact sections, as a least
 * squares B-spline of `order`. Open fits keep the first and the last row exactly
 * and use uniform ENDPOINT knots or custom knots averaged over the sample
 * parameters, whichever is closer. Cyclic fits (from the CYCLIC bit of
 * `samples.flagv`) use Blender's uniform periodic knots. Rows are added until
 * every sample row lies within `tol`.
 * Weights are fitted in homogeneous space, so rational sections such as fillet
 * arcs stay rational. The U direction is copied unchanged.
 *
 * Sample rows where any column turns by more than `corner_angle` are kept as
 * C0 rows with custom knots. A piece between two corners with fewer than
 * `order` rows is stored as its exact polyline. Pass a negative `corner_angle`
 * to fit across every row.
 *
 * \param params: one parameter per sample row in [0, 1] ([0, 1) when cyclic).
 * Empty means chord length of the row centroids.
 * \return a new Nurb, or null when there are too few rows or no fit within `tol`
 * fits in `max_rows`. Callers then keep their exact sample rows. `r_stats` holds
 * the sample count and the best error either way.
 */
Nurb *fit_rows_v(const Nurb &samples,
                 Span<float> params,
                 int order,
                 float tol,
                 int max_rows,
                 FitStats *r_stats,
                 float corner_angle = default_corner_angle);

/** #fit_rows_v along U: the U columns are exact sections and V is copied unchanged. */
Nurb *fit_rows_u(const Nurb &samples,
                 Span<float> params,
                 int order,
                 float tol,
                 int max_rows,
                 FitStats *r_stats,
                 float corner_angle = default_corner_angle);

/**
 * Refit both directions of a grid of exact surface points: V with #fit_rows_v,
 * then U with #fit_rows_u, each within half of `tol`. A direction with fewer than
 * two samples, or that does not fit, keeps its sample rows.
 *
 * \return a new Nurb, or null when neither direction fitted.
 */
Nurb *fit_surface(const Nurb &samples,
                  Span<float> params_u,
                  Span<float> params_v,
                  int order,
                  float tol,
                  int max_rows,
                  FitStats *r_stats_u,
                  FitStats *r_stats_v,
                  float corner_angle = default_corner_angle);

/**
 * Fit a NURBS curve (`pntsv == 1`, #CU_NURBS, #CU_SMOOTH) of `order` to exact
 * curve samples, as #fit_rows_v does for rows. A cyclic curve with corners stays
 * cyclic with custom periodic knots and starts at its first corner.
 * `breaks` are sample indices the caller knows to be joints, such as the ends of
 * a cap where only the tangent continues. They are kept like corners.
 * Radius, tilt and weight are 1, the points are selected and `resolu` follows
 * #display_resolution.
 *
 * \param tol: zero or less means #tolerance_from_points.
 * \return a new curve, or null when there are too few samples or no fit within
 * `tol`. Callers then keep their sample polyline.
 */
Nurb *fit_curve(Span<float3> points,
                bool cyclic,
                Span<float> params,
                int order,
                float tol,
                int max_rows,
                FitStats *r_stats,
                float corner_angle = default_corner_angle,
                Span<int> breaks = {});

/**
 * A plain polyline curve (order 2) through `points`, set up like #fit_curve
 * output. Callers use it when #fit_curve gives up.
 */
Nurb *polyline_curve(Span<float3> points, bool cyclic);

/**
 * #fit_curve, or #polyline_curve when the fit fails, so the caller always gets a
 * curve for two or more points (one for three when cyclic).
 */
Nurb *fit_curve_or_polyline(Span<float3> points,
                            bool cyclic,
                            float tol = 0.0f,
                            FitStats *r_stats = nullptr);

/** Least-squares rebuild with exactly `count` control points and uniform knots.
 * Unlike #fit_curve this never chooses a smaller count, changes the degree, splits at
 * corners, or falls back to a polyline. Open endpoints are pinned. `params` must be
 * strictly increasing normalized sample parameters. Error between samples must be
 * checked separately against the source representation. Checks the global break flag. */
Nurb *rebuild_curve(Span<float3> points,
                    bool cyclic,
                    Span<float> params,
                    int order,
                    int count,
                    FitStats *r_stats = nullptr);

}  // namespace blender::bke::nurbs_fit
