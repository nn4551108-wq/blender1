/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

#include <string>

/** \file
 * \ingroup geo
 *
 * Read-only topology and measurements. IDs belong to the queried body and its current version;
 * they are not persistent references to another body or to an operation's future result.
 */

#include "BKE_nurbs_bezier.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_vector.hh"

struct Curve;
struct Nurb;
namespace blender {
struct CurveHistRef;
}

namespace blender::sheet_query {

struct Measure {
  double value = 0.0;
  bool valid = false;
  /** Uses a sampled boundary, rather than the analytic curve or carrier parameter side.
   * False does not imply symbolic integration or an error bound on numerical quadrature. */
  bool sampled = false;
};

struct Edge {
  int id = 0;
  int partner_id = 0;
  int vertex_a = 0, vertex_b = 0;
  int face_a = 0, face_b = 0;
  bool boundary = false;
  bool seam = false;
  Measure length;
};

struct Face {
  int id = 0;
  Measure area;
};

struct Vertex {
  int id = 0;
  double3 position = double3(0.0);
};

struct Topology {
  Vector<Edge> edges;
  Vector<Face> faces;
  Vector<Vertex> vertices;
};

/** Does not sew, rebuild topology, or create caches on the source. Coedge pairs appear once.
 * Unpaired stored coedges are boundary edges, including those on old unsewn data, except
 * collapsed poles under the kernel's closed-body tolerance test. */
Topology topology(const Curve &body,
                  const float4x4 &to_space,
                  bool measure_edges = true,
                  bool measure_faces = true);

struct Mass {
  Measure area;
  Measure volume;
  double3 centroid = double3(0.0);
  bool centroid_valid = false;
  double3 area_centroid = double3(0.0);
  bool area_centroid_valid = false;
  bool closed = false;
};

/** Measurements in `to_space` Blender units. Area/volume currently require a nonsingular
 * similarity transform. Volume and volume centroid are invalid for an open sheet. */
Mass mass(const Curve &body, const float4x4 &to_space);

/** Owned curve in body space. Kind follows ExtractKind; fitted/guessed results are sampled. */
Nurb *edge_curve(const Curve &body, int edge_id, int &r_kind, bool &r_sampled);
/** Owned private subset with the original trim, tags and surviving element IDs. */
Curve *extract_faces(const Curve &body, Span<int> ids, std::string &r_error);
/** Connected open sheets and closed solids, including disconnected cavity shells.
 * Queries a private copy only; each returned body retains the original face IDs. */
Vector<Vector<int>> bodies(const Curve &body);
/** Lightweight capability check before exposing a face tool. Distance-dependent failures
 * still belong to the preview transaction. This never rebuilds or edits the input. */
bool face_edit_supported(const Curve &body, int face_id, bool moving, std::string &r_error);
/** Resolve stored tags on this input, using the same rules as local modeling operations. */
Vector<int> resolve_refs(const Curve &body, Span<CurveHistRef> refs, int &r_lost);

struct SurfaceSample {
  double3 position = double3(0), normal = double3(0);
  double3 du = double3(0), dv = double3(0);
  double3 duu = double3(0), duv = double3(0), dvv = double3(0);
  double3 minimum_direction = double3(0), maximum_direction = double3(0);
  double2 uv = double2(0), domain_min = double2(0), domain_max = double2(0);
  double minimum_curvature = 0, maximum_curvature = 0, gaussian = 0, mean = 0;
  bool valid = false, carrier_valid = false, inside_trim = false;
  bool curvature_valid = false, directions_valid = false;
};

/** Rational surface derivatives in the requested affine space. UV output is normalized;
 * derivatives use normalized or native knot parameters as selected by `normalized`.
 * No extrapolation of open axes. Valid additionally requires membership in the retained face.
 * An umbilic has valid curvatures but no unique principal directions. */
SurfaceSample evaluate_face(
    const Curve &body, int face_id, const float4x4 &to_space, double2 uv, bool normalized = true);

struct ClosestPoint {
  SurfaceSample surface;
  double distance = 0;
  int face_id = 0;
  bool valid = false;
  /** Multistart numerical search; trim boundaries use the stored UV boundary sampling.
   * This is not a certified global distance or a Hausdorff error bound. */
  bool approximate = true;
};

/** Searches retained faces, including their boundaries. face_id=0 searches the whole body.
 * Tolerance is a positive length in to_space, iterations and seed resolution are bounded. */
ClosestPoint closest_point(const Curve &body,
                           const float4x4 &to_space,
                           const double3 &position,
                           double tolerance,
                           int face_id = 0);

struct Containment {
  bool inside = false, on_boundary = false, valid = false;
  bool approximate = true;
};
/** Closed, similarity-transformed bodies only. Boundary uses the requested world tolerance;
 * ray parity uses the kernel's model-scaled tolerances and is reported as approximate. */
Containment contains_point(const Curve &body,
                           const float4x4 &to_space,
                           const double3 &position,
                           double tolerance);

struct CurveSample {
  double3 position = double3(0), tangent = double3(0), derivative = double3(0),
          second_derivative = double3(0);
  double parameter = 0, curvature = 0, angle = 0;
  bool valid = false, tangent_valid = false, sampled = false, angle_valid = false;
};
CurveSample evaluate_curve(const Nurb &curve,
                           const float4x4 &to_space,
                           double parameter,
                           bool normalized = true);
CurveSample evaluate_edge(const Curve &body,
                          int edge_id,
                          const float4x4 &to_space,
                          double parameter,
                          bool normalized = true);
/** Exact rational knot insertion and interval extraction. Cyclic curves are unrolled into an
 * open interval; endpoints must lie in one traversal. Error never changes the source. */
Nurb *curve_interval(
    const Nurb &curve, double start, double end, bool normalized, std::string &error);

/** Immutable positive-weight Bezier spans in the requested affine space. Span parameters
 * are normalized; domain_min/max retain the original knot domain. Bounds refer to this
 * represented curve, not to an unknown analytic source of a sampled intersection. */
struct RationalCurve {
  Vector<bke::nurbs_bezier::CurveSegment> spans;
  double domain_min = 0, domain_max = 1;
  double roundoff = 0;
  bool valid = false;
};
RationalCurve prepare_curve(const Nurb &curve, const float4x4 &to_space);
/** Value at a normalized parameter. Requires a valid prepared curve and factor in [0, 1]. */
double3 evaluate_curve(const RationalCurve &curve, double factor);
/** Control-polygon upper bound on the subarc between two normalized parameters.
 * Includes arithmetic guards; not directed-rounding interval certification. */
double curve_subarc_length_upper(const RationalCurve &curve, double a, double b);

/** Pointwise deviation over the entire common normalized domain. The first curve may
 * be offset by distance along normalize(normal cross tangent). Bounds use positive
 * rational Bernstein products and tangent cones, not just a sample maximum. */
struct CurveMetric;
CurveMetric curve_deviation(const RationalCurve &source,
                            const RationalCurve &candidate,
                            double tolerance,
                            int max_splits,
                            double3 normal = double3(0),
                            double offset = 0);

struct CurveMetric {
  double3 position = double3(0);
  /** Normalized parameter. */
  double factor = 0;
  /** Closest distance, or achieved prefix length. */
  double value = 0, lower = 0, upper = 0, error_bound = 0;
  double total_length = 0, total_lower = 0, total_upper = 0;
  bool valid = false, converged = false;
  /** 0 converged, 1 subdivision budget, 2 invalid source, 3 invalid query,
   * 4 cancelled, 5 numeric resolution. A feasible candidate need not be converged. */
  int status = 2;
};
/** Covers every span using convex-hull bounds and homogeneous subdivision, rather than
 * assuming a multistart local minimum is global. Includes double arithmetic guards and
 * float position/parameter output error; this is not interval-arithmetic certification. */
CurveMetric curve_closest_point(const RationalCurve &curve,
                                const double3 &position,
                                double tolerance,
                                int max_splits);
/** Chord/control-polygon length brackets, valid for positive rational weights, followed
 * by bracketed inversion. Fraction uses the uncertain total length consistently.
 * Out-of-range values are invalid, never clamped. Zero-length curves have no inverse. */
CurveMetric curve_length_parameter(
    const RationalCurve &curve, double length, bool fraction, double tolerance, int max_splits);

enum class CurveApproximationMode { Rebuild, Fit, Offset };
struct CurveApproximationOptions {
  CurveApproximationMode mode = CurveApproximationMode::Fit;
  int degree = 3;
  /** Exact point count for Rebuild, maximum point count otherwise. */
  int points = 32;
  int max_splits = 65536;
  double tolerance = 1e-4;
  double distance = .1;
  double3 normal = double3(0, 0, 1);
};
/** Owned result in the source space, committed only when the full-domain world-space
 * envelope meets tolerance. Offset is the raw planar normal-offset locus: it does
 * not trim loops or add corner joins. Native knots are normalized on the result. */
Nurb *approximate_curve(const Nurb &source,
                        const float4x4 &to_world,
                        const CurveApproximationOptions &options,
                        double &r_error_bound,
                        std::string &r_error);

/** Adaptive positive-weight rational tessellation, including every knot span. The
 * chord/control-hull envelope includes stored float endpoint error. `min_segments`
 * also inserts uniform parameter stations; max_segments is a hard budget. */
bool curve_polyline(const RationalCurve &curve,
                    double tolerance,
                    int min_segments,
                    int max_segments,
                    Vector<float3> &r_points,
                    double &r_error_bound,
                    std::string &r_error);

enum class IntersectionStatus { Success, Empty, Tangent, Coincident, Failed };
struct PointEvent {
  double3 position = double3(0);
  /** Normalized curve parameters; b is unused for Curve-Face, which supplies normalized UV. */
  double a = 0, b = 0;
  double2 uv = double2(0);
  double residual = 0;
  bool tangent = false;
};
struct PointIntersection {
  Vector<PointEvent> events;
  IntersectionStatus status = IntersectionStatus::Failed;
  bool approximate = true;
  std::string error;
};
/** Bounded numerical multistart queries on rational curves. Events are refined against the
 * original carriers, clipped to retained faces, and deduplicated by both parameters. The
 * sample budget is explicit: this is not a certified completeness or overlap-region solver.
 * Coincident intervals are classified separately and do not masquerade as isolated points. */
PointIntersection intersect_curves(const Nurb &a,
                                   const float4x4 &ma,
                                   const Nurb &b,
                                   const float4x4 &mb,
                                   double tolerance,
                                   int samples);
PointIntersection intersect_curve_face(const Nurb &curve,
                                       const float4x4 &mc,
                                       const Curve &body,
                                       int face_id,
                                       const float4x4 &ms,
                                       double tolerance,
                                       int samples);
struct IntersectionCurve {
  Vector<double3> points;
  Vector<double2> uv_a, uv_b;
  bool closed = false;
};
struct Intersection {
  Vector<IntersectionCurve> curves;
  IntersectionStatus status = IntersectionStatus::Failed;
  double maximum_residual = 0;
  bool approximate = true;
  std::string error;
};
/** Numerical carrier tracing followed by clipping to both retained regions. UVs are normalized.
 * Residual measures the sampled points, not a certified bound between samples. A failed seed
 * search is not reported as an empty intersection. Sources are never modified. */
Intersection intersect_faces(const Curve &a,
                             int face_a,
                             const float4x4 &a_to_space,
                             const Curve &b,
                             int face_b,
                             const float4x4 &b_to_space,
                             double tolerance);

/** Returns privately owned, topologically split results. Cuts are sampled in body space and
 * must lie on the selected retained face. The piece containing normalized keep_uv is kept;
 * other pieces of this face go to remainder. Unselected faces stay in kept. On failure neither
 * output is returned. Boundary-coincident sampled cutters are counted and reuse existing
 * coedges; an all-coincident set has no split and is refused. This calls the
 * imprint/topology kernel, not just a carrier UV mask. */
bool split_face(const Curve &body,
                int face_id,
                Span<Vector<float3>> cuts,
                Span<bool> closed,
                double2 keep_uv,
                double tolerance,
                Curve *&kept,
                Curve *&remainder,
                std::string &error,
                int *r_coincident_cutters = nullptr);

}  // namespace blender::sheet_query
