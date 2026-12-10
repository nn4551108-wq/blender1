// Force UTF-8 encoding for MSVC
#if defined(_MSC_VER)
#pragma execution_character_set("utf-8")
#endif

#include "nurbs_debug_log.hh"
#include "surf_gridmesh_hybrid_intersection.h"
#include "surf_gridmesh.h"
#include <cmath>
#include <algorithm>
#include <cstdio>

// ============================================================================
// Original algorithm strategy implementation (compatible with existing code)
// ============================================================================

// Original line_line_intersection function (copied from surf_gridmesh.cpp)
static int line_line_intersection(
    double ax, double ay, double bx, double by,
    double cx, double cy, double dx, double dy,
    double *ix, double *iy, double *alpha1
) {
    double shallow_ang_tol = 1e-6;
    double endpt_frac_tol = 1e-6;

    // CCW test
    auto points_ccw = [](double x1, double y1, double x2, double y2, double x3, double y3) {
        double z = x1*(y2-y3) + x2*(y3-y1) + x3*(y1-y2);
        return z > 0;
    };
    
    bool ccw_acd = points_ccw(ax, ay, cx, cy, dx, dy);
    bool ccw_bcd = points_ccw(bx, by, cx, cy, dx, dy);
    if (ccw_acd == ccw_bcd) return false;
    
    bool ccw_abc = points_ccw(ax, ay, bx, by, cx, cy);
    bool ccw_abd = points_ccw(ax, ay, bx, by, dx, dy);
    if (ccw_abc == ccw_abd) return false;
    
    double a11 = bx - ax;
    double a12 = cx - dx;
    double a21 = by - ay;
    double a22 = cy - dy;
    double ABsq = a11*a11 + a21*a21;
    double CDsq = a12*a12 + a22*a22;
    double det = a11*a22 - a12*a21;
    
    if (fabs(det*det) < shallow_ang_tol*ABsq*CDsq) return false;
    
    double idet = 1.0 / det;
    double b1 = cx - ax;
    double b2 = cy - ay;
    double x1 = (+b1*a22 - b2*a12) * idet;  // alpha1
    double x2 = (-b1*a21 + b2*a11) * idet;  // alpha2
    
    if (x1 < endpt_frac_tol || x1 > (1.0 - endpt_frac_tol)) return false;
    if (x2 < endpt_frac_tol || x2 > (1.0 - endpt_frac_tol)) return false;
    
    *ix = ax + x1 * (bx - ax);
    *iy = ay + x1 * (by - ay);
    *alpha1 = x1;
    
    return true;
}

IntersectionResult OriginalIntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, int edge_vert, int poly
) {
    IntersectionResult result;
    result.algorithm_used = IntersectionAlgorithm::ORIGINAL;
    
    const std::vector<GridMeshVert>& v = gm->v;
    int e1 = edge_vert;
    int e1n = v[e1].next;
    
    if (!e1n) {
        result.status = IntersectionStatus::ALGORITHM_FAILED;
        result.error_message = "Invalid edge: no next vertex";
        return result;
    }
    
    double e1xyz[3], e1nxyz[3];
    gm->vert_get_coord(e1, e1xyz);
    gm->vert_get_coord(e1n, e1nxyz);
    
    double ax = e1xyz[0], ay = e1xyz[1];
    double bx = e1nxyz[0], by = e1nxyz[1];
    
    bool first_iter = true;
    for (int e2 = poly; e2 != poly || first_iter; e2 = v[e2].next) {
        int e2n = v[e2].next;
        if (!e2n) break;
        
        double e2xyz[3], e2nxyz[3];
        gm->vert_get_coord(e2, e2xyz);
        gm->vert_get_coord(e2n, e2nxyz);
        
        double cx = e2xyz[0], cy = e2xyz[1];
        double dx = e2nxyz[0], dy = e2nxyz[1];
        double ix, iy, alpha1;
        
        if (line_line_intersection(ax, ay, bx, by, cx, cy, dx, dy, &ix, &iy, &alpha1)) {
            result.intersections.push_back(IntersectingEdge(ix, iy, alpha1, e2, 0));
        }
        
        first_iter = false;
    }
    
    result.status = IntersectionStatus::SUCCESS;
    return result;
}

IntersectionResult OriginalIntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, double ax, double ay, double bx, double by, int poly
) {
    IntersectionResult result;
    result.algorithm_used = IntersectionAlgorithm::ORIGINAL;

    const std::vector<GridMeshVert>& v = gm->v;

    // Check if poly is valid
    if (poly <= 0 || poly >= (int)v.size()) {
        result.status = IntersectionStatus::ALGORITHM_FAILED;
        result.error_message = "Invalid poly index";
        return result;
    }

    bool first_iter = true;
    int edge_count = 0;
    for (int e2 = poly; e2 != poly || first_iter; e2 = v[e2].next) {
        int e2n = v[e2].next;
        if (!e2n) break;

        double e2xyz[3], e2nxyz[3];
        gm->vert_get_coord(e2, e2xyz);
        gm->vert_get_coord(e2n, e2nxyz);

        double cx = e2xyz[0], cy = e2xyz[1];
        double dx = e2nxyz[0], dy = e2nxyz[1];
        double ix, iy, alpha1;

        if (line_line_intersection(ax, ay, bx, by, cx, cy, dx, dy, &ix, &iy, &alpha1)) {
            result.intersections.push_back(IntersectingEdge(ix, iy, alpha1, e2, 0));
        }

        first_iter = false;
        edge_count++;
        if (edge_count > 10000) break; // Prevent infinite loop
    }

    result.status = IntersectionStatus::SUCCESS;
    return result;
}

// ============================================================================
// Clipper2 strategy implementation
// ============================================================================

#ifdef HAVE_CLIPPER2
#include "clipper2/clipper.h"

bool Clipper2IntersectionStrategy::can_handle(GridMesh* gm, int poly) const {
    // Clipper2 can handle most cases
    int complexity = IntersectionUtils::estimate_polygon_complexity(gm, poly);
    return complexity > 0 && complexity < 10000;
}

// Helper function: Convert GridMesh polygon to Clipper2 format
static Clipper2Lib::PathD convert_poly_to_clipper(GridMesh* gm, int poly) {
    Clipper2Lib::PathD path;
    const std::vector<GridMeshVert>& v = gm->v;

    bool first = true;
    for (int vert = poly; vert != poly || first; vert = v[vert].next) {
        if (!v[vert].next) break;

        double xyz[3];
        gm->vert_get_coord(vert, xyz);
        path.push_back(Clipper2Lib::PointD(xyz[0], xyz[1]));

        first = false;
    }

    return path;
}

// Helper function: Compute intersection between line segment and polygon edge
static bool compute_segment_edge_intersection(
    double ax, double ay, double bx, double by,
    double cx, double cy, double dx, double dy,
    double* ix, double* iy, double* alpha
) {
    // Use parametric equations to find intersection
    // Segment AB: P = A + t*(B-A), t in [0,1]
    // Segment CD: Q = C + s*(D-C), s in [0,1]

    double abx = bx - ax;
    double aby = by - ay;
    double cdx = dx - cx;
    double cdy = dy - cy;
    double acx = cx - ax;
    double acy = cy - ay;

    double denom = abx * cdy - aby * cdx;
    if (fabs(denom) < 1e-10) return false; // Parallel or coincident

    double t = (acx * cdy - acy * cdx) / denom;
    double s = (acx * aby - acy * abx) / denom;

    const double eps = 1e-8;
    if (t < eps || t > 1.0 - eps) return false;
    if (s < eps || s > 1.0 - eps) return false;

    *ix = ax + t * abx;
    *iy = ay + t * aby;
    *alpha = t;

    return true;
}

IntersectionResult Clipper2IntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, int edge_vert, int poly
) {
    const std::vector<GridMeshVert>& v = gm->v;
    int e1n = v[edge_vert].next;

    if (!e1n) {
        IntersectionResult result;
        result.status = IntersectionStatus::ALGORITHM_FAILED;
        result.error_message = "Invalid edge: no next vertex";
        return result;
    }

    double e1xyz[3], e1nxyz[3];
    gm->vert_get_coord(edge_vert, e1xyz);
    gm->vert_get_coord(e1n, e1nxyz);

    return compute_edge_poly_intersections(gm, e1xyz[0], e1xyz[1], e1nxyz[0], e1nxyz[1], poly);
}

IntersectionResult Clipper2IntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, double ax, double ay, double bx, double by, int poly
) {
    IntersectionResult result;
    result.algorithm_used = IntersectionAlgorithm::CLIPPER2;

    try {
        // 1. Convert polygon to Clipper2 format
        Clipper2Lib::PathD poly_path = convert_poly_to_clipper(gm, poly);

        if (poly_path.empty()) {
            result.status = IntersectionStatus::ALGORITHM_FAILED;
            result.error_message = "Empty polygon";
            return result;
        }

        // 2. For line segment intersection, iterate through each edge of the polygon
        //    Use precise parametric equations (Clipper2 is mainly for polygon boolean operations)
        const std::vector<GridMeshVert>& v = gm->v;

        bool first = true;
        int edge_idx = 0;
        for (int e2 = poly; e2 != poly || first; e2 = v[e2].next) {
            int e2n = v[e2].next;
            if (!e2n) break;

            double e2xyz[3], e2nxyz[3];
            gm->vert_get_coord(e2, e2xyz);
            gm->vert_get_coord(e2n, e2nxyz);

            double cx = e2xyz[0], cy = e2xyz[1];
            double dx = e2nxyz[0], dy = e2nxyz[1];

            double ix, iy, alpha;
            if (compute_segment_edge_intersection(ax, ay, bx, by, cx, cy, dx, dy, &ix, &iy, &alpha)) {
                result.intersections.push_back(IntersectingEdge(ix, iy, alpha, e2, 0));
            }

            first = false;
            edge_idx++;
        }

        result.status = IntersectionStatus::SUCCESS;

    } catch (const Clipper2Lib::Clipper2Exception& e) {
        result.status = IntersectionStatus::ALGORITHM_FAILED;
        result.error_message = std::string("Clipper2 error: ") + e.what();
    } catch (const std::exception& e) {
        result.status = IntersectionStatus::ALGORITHM_FAILED;
        result.error_message = std::string("Clipper2 error: ") + e.what();
    }

    return result;
}

#else
// If Clipper2 is not available, return failure
bool Clipper2IntersectionStrategy::can_handle(GridMesh* gm, int poly) const {
    return false;
}

IntersectionResult Clipper2IntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, int edge_vert, int poly
) {
    IntersectionResult result;
    result.algorithm_used = IntersectionAlgorithm::CLIPPER2;
    result.status = IntersectionStatus::ALGORITHM_FAILED;
    result.error_message = "Clipper2 not available (not compiled with HAVE_CLIPPER2)";
    return result;
}

IntersectionResult Clipper2IntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, double ax, double ay, double bx, double by, int poly
) {
    IntersectionResult result;
    result.algorithm_used = IntersectionAlgorithm::CLIPPER2;
    result.status = IntersectionStatus::ALGORITHM_FAILED;
    result.error_message = "Clipper2 not available (not compiled with HAVE_CLIPPER2)";
    return result;
}
#endif

// ============================================================================
// CGAL strategy implementation
// ============================================================================

#ifdef HAVE_CGAL
#include <CGAL/Exact_predicates_inexact_constructions_kernel.h>
#include <CGAL/Polygon_2.h>
#include <CGAL/Segment_2.h>
#include <CGAL/intersections.h>

typedef CGAL::Exact_predicates_inexact_constructions_kernel K;
typedef K::Point_2 Point_2;
typedef K::Segment_2 Segment_2;
typedef CGAL::Polygon_2<K> Polygon_2;

bool CGALIntersectionStrategy::can_handle(GridMesh* gm, int poly) const {
    // CGAL can handle any case
    return true;
}

IntersectionResult CGALIntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, int edge_vert, int poly
) {
    const std::vector<GridMeshVert>& v = gm->v;
    int e1 = edge_vert;
    int e1n = v[e1].next;

    if (!e1n) {
        IntersectionResult result;
        result.algorithm_used = IntersectionAlgorithm::CGAL;
        result.status = IntersectionStatus::ALGORITHM_FAILED;
        result.error_message = "Invalid edge: no next vertex";
        return result;
    }

    double e1xyz[3], e1nxyz[3];
    gm->vert_get_coord(e1, e1xyz);
    gm->vert_get_coord(e1n, e1nxyz);

    return compute_edge_poly_intersections(gm, e1xyz[0], e1xyz[1], e1nxyz[0], e1nxyz[1], poly);
}

IntersectionResult CGALIntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, double ax, double ay, double bx, double by, int poly
) {
    IntersectionResult result;
    result.algorithm_used = IntersectionAlgorithm::CGAL;

    try {
        const std::vector<GridMeshVert>& v = gm->v;

        // Create query segment
        Segment_2 query_seg(Point_2(ax, ay), Point_2(bx, by));

        // Iterate through all edges of the polygon
        bool first_iter = true;
        for (int e2 = poly; e2 != poly || first_iter; e2 = v[e2].next) {
            int e2n = v[e2].next;
            if (!e2n) break;

            double e2xyz[3], e2nxyz[3];
            gm->vert_get_coord(e2, e2xyz);
            gm->vert_get_coord(e2n, e2nxyz);

            Segment_2 poly_seg(Point_2(e2xyz[0], e2xyz[1]), Point_2(e2nxyz[0], e2nxyz[1]));

            // Compute intersection
            auto intersection_result = CGAL::intersection(query_seg, poly_seg);

            if (intersection_result) {
                if (const Point_2* p = boost::get<Point_2>(&*intersection_result)) {
                    // Single point intersection
                    double ix = CGAL::to_double(p->x());
                    double iy = CGAL::to_double(p->y());

                    // Compute alpha1 (parameter along query segment)
                    double dx = bx - ax;
                    double dy = by - ay;
                    double alpha1;
                    if (fabs(dx) > fabs(dy)) {
                        alpha1 = (ix - ax) / dx;
                    } else {
                        alpha1 = (iy - ay) / dy;
                    }

                    // Check if inside segment (not at endpoints)
                    const double endpt_tol = 1e-6;
                    if (alpha1 > endpt_tol && alpha1 < (1.0 - endpt_tol)) {
                        result.intersections.push_back(IntersectingEdge(ix, iy, alpha1, e2, 0));
                    }
                }
                // If it's Segment_2, the segments are coincident, skip this case
            }

            first_iter = false;
        }

        result.status = IntersectionStatus::SUCCESS;
    } catch (const std::exception& e) {
        result.status = IntersectionStatus::ALGORITHM_FAILED;
        result.error_message = std::string("CGAL exception: ") + e.what();
    }

    return result;
}

#else // !HAVE_CGAL

bool CGALIntersectionStrategy::can_handle(GridMesh* gm, int poly) const {
    // CGAL not compiled, cannot handle
    return false;
}

IntersectionResult CGALIntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, int edge_vert, int poly
) {
    IntersectionResult result;
    result.algorithm_used = IntersectionAlgorithm::CGAL;
    result.status = IntersectionStatus::ALGORITHM_FAILED;
    result.error_message = "CGAL not available (not compiled with HAVE_CGAL)";
    return result;
}

IntersectionResult CGALIntersectionStrategy::compute_edge_poly_intersections(
    GridMesh* gm, double ax, double ay, double bx, double by, int poly
) {
    IntersectionResult result;
    result.algorithm_used = IntersectionAlgorithm::CGAL;
    result.status = IntersectionStatus::ALGORITHM_FAILED;
    result.error_message = "CGAL not available (not compiled with HAVE_CGAL)";
    return result;
}

#endif // HAVE_CGAL

// ============================================================================
// Hybrid intersection manager implementation
// ============================================================================

HybridIntersectionManager::HybridIntersectionManager(
    IntersectionAlgorithm preferred,
    bool enable_fallback
) : preferred_algorithm(preferred)
  , enable_fallback(enable_fallback)
{
    original_strategy = std::make_unique<OriginalIntersectionStrategy>();
    clipper2_strategy = std::make_unique<Clipper2IntersectionStrategy>();
    cgal_strategy = std::make_unique<CGALIntersectionStrategy>();
}

IIntersectionStrategy* HybridIntersectionManager::select_strategy(
    GridMesh* gm, int poly, IntersectionAlgorithm hint
) {
    IntersectionAlgorithm algo = (hint == IntersectionAlgorithm::AUTO) ? preferred_algorithm : hint;

    if (algo == IntersectionAlgorithm::AUTO) {
        // Intelligent automatic strategy selection
        int complexity = IntersectionUtils::estimate_polygon_complexity(gm, poly);

        // Threshold configuration (can be adjusted based on actual performance)
        const int SIMPLE_THRESHOLD = 20;      // Simple polygon edge count threshold
        const int COMPLEX_THRESHOLD = 100;    // Complex polygon edge count threshold

        // Strategy 1: Very simple polygons (<20 edges) - use original algorithm
        // Original algorithm is very fast for simple cases, no extra overhead
        if (complexity < SIMPLE_THRESHOLD) {
            return original_strategy.get();
        }

        // Strategy 2: Medium complexity (20-100 edges) - prefer Clipper2
        // Clipper2 has good performance and robustness in this range
        if (complexity < COMPLEX_THRESHOLD) {
#ifdef HAVE_CLIPPER2
            if (clipper2_strategy->can_handle(gm, poly)) {
                return clipper2_strategy.get();
            }
#endif
            // Use original algorithm when Clipper2 is not available
            return original_strategy.get();
        }

        // Strategy 3: High complexity (>=100 edges) - prefer Clipper2, fallback to CGAL
        // For very complex polygons, Clipper2 is usually still the best choice
#ifdef HAVE_CLIPPER2
        if (clipper2_strategy->can_handle(gm, poly)) {
            return clipper2_strategy.get();
        }
#endif

#ifdef HAVE_CGAL
        // If Clipper2 fails or is unavailable, try CGAL
        if (cgal_strategy->can_handle(gm, poly)) {
            return cgal_strategy.get();
        }
#endif

        // Final fallback: original algorithm
        return original_strategy.get();
    }

    // Select based on specified algorithm
    switch (algo) {
        case IntersectionAlgorithm::CLIPPER2:
#ifdef HAVE_CLIPPER2
            if (clipper2_strategy->can_handle(gm, poly))
                return clipper2_strategy.get();
#endif
            break;
        case IntersectionAlgorithm::CGAL:
#ifdef HAVE_CGAL
            if (cgal_strategy->can_handle(gm, poly))
                return cgal_strategy.get();
#endif
            break;
        case IntersectionAlgorithm::ORIGINAL:
        default:
            return original_strategy.get();
    }

    return original_strategy.get();
}

IntersectionResult HybridIntersectionManager::compute_with_fallback(
    GridMesh* gm, int edge_vert, int poly, IntersectionAlgorithm start_algorithm
) {
    stats.total_count++;

    // Try preferred algorithm
    IIntersectionStrategy* strategy = select_strategy(gm, poly, start_algorithm);
    IntersectionResult result = strategy->compute_edge_poly_intersections(gm, edge_vert, poly);

    // Update statistics
    switch (result.algorithm_used) {
        case IntersectionAlgorithm::ORIGINAL: stats.original_count++; break;
        case IntersectionAlgorithm::CLIPPER2: stats.clipper2_count++; break;
        case IntersectionAlgorithm::CGAL: stats.cgal_count++; break;
        default: break;
    }

    if (result.status == IntersectionStatus::SUCCESS || !enable_fallback) {
        return result;
    }

    // Fallback chain: CLIPPER2 -> CGAL -> ORIGINAL
    stats.fallback_count++;

    if (result.algorithm_used != IntersectionAlgorithm::CGAL &&
        cgal_strategy->can_handle(gm, poly)) {
        NURBS_DLOG("[HYBRID] Fallback to CGAL: %s\n", result.error_message.c_str());
        result = cgal_strategy->compute_edge_poly_intersections(gm, edge_vert, poly);
        if (result.status == IntersectionStatus::SUCCESS) {
            stats.cgal_count++;
            return result;
        }
    }

    if (result.algorithm_used != IntersectionAlgorithm::ORIGINAL) {
        NURBS_DLOG("[HYBRID] Fallback to Original: %s\n", result.error_message.c_str());
        result = original_strategy->compute_edge_poly_intersections(gm, edge_vert, poly);
        stats.original_count++;
    }

    return result;
}

IntersectionResult HybridIntersectionManager::compute_with_fallback(
    GridMesh* gm, double ax, double ay, double bx, double by,
    int poly, IntersectionAlgorithm start_algorithm
) {
    stats.total_count++;

    IIntersectionStrategy* strategy = select_strategy(gm, poly, start_algorithm);
    IntersectionResult result = strategy->compute_edge_poly_intersections(gm, ax, ay, bx, by, poly);

    switch (result.algorithm_used) {
        case IntersectionAlgorithm::ORIGINAL: stats.original_count++; break;
        case IntersectionAlgorithm::CLIPPER2: stats.clipper2_count++; break;
        case IntersectionAlgorithm::CGAL: stats.cgal_count++; break;
        default: break;
    }

    if (result.status == IntersectionStatus::SUCCESS || !enable_fallback) {
        return result;
    }

    stats.fallback_count++;

    if (result.algorithm_used != IntersectionAlgorithm::CGAL &&
        cgal_strategy->can_handle(gm, poly)) {
        NURBS_DLOG("[HYBRID] Fallback to CGAL\n");
        result = cgal_strategy->compute_edge_poly_intersections(gm, ax, ay, bx, by, poly);
        if (result.status == IntersectionStatus::SUCCESS) {
            stats.cgal_count++;
            return result;
        }
    }

    if (result.algorithm_used != IntersectionAlgorithm::ORIGINAL) {
        NURBS_DLOG("[HYBRID] Fallback to Original\n");
        result = original_strategy->compute_edge_poly_intersections(gm, ax, ay, bx, by, poly);
        stats.original_count++;
    }

    return result;
}

IntersectionResult HybridIntersectionManager::compute_intersections(
    GridMesh* gm, int edge_vert, int poly
) {
    return compute_with_fallback(gm, edge_vert, poly, preferred_algorithm);
}

IntersectionResult HybridIntersectionManager::compute_intersections(
    GridMesh* gm, double ax, double ay, double bx, double by, int poly
) {
    return compute_with_fallback(gm, ax, ay, bx, by, poly, preferred_algorithm);
}

void HybridIntersectionManager::print_statistics() const {
    NURBS_DLOG("\n=== Hybrid Intersection Statistics ===\n");
    NURBS_DLOG("Total calls:     %d\n", stats.total_count);
    NURBS_DLOG("Original:        %d (%.1f%%)\n", stats.original_count,
           100.0 * stats.original_count / std::max(1, stats.total_count));
    NURBS_DLOG("Clipper2:        %d (%.1f%%)\n", stats.clipper2_count,
           100.0 * stats.clipper2_count / std::max(1, stats.total_count));
    NURBS_DLOG("CGAL:            %d (%.1f%%)\n", stats.cgal_count,
           100.0 * stats.cgal_count / std::max(1, stats.total_count));
    NURBS_DLOG("Fallbacks:       %d (%.1f%%)\n", stats.fallback_count,
           100.0 * stats.fallback_count / std::max(1, stats.total_count));
    NURBS_DLOG("=====================================\n\n");
}

// ============================================================================
// Helper function implementation
// ============================================================================

namespace IntersectionUtils {

bool has_coincident_edges(GridMesh* gm, int poly1, int poly2) {
    const std::vector<GridMeshVert>& v = gm->v;
    const double tolerance = 1e-8;

    // Iterate through all edges of poly1
    bool first1 = true;
    for (int e1 = poly1; e1 != poly1 || first1; e1 = v[e1].next) {
        if (!v[e1].next) break;

        double e1_xyz[3], e1n_xyz[3];
        gm->vert_get_coord(e1, e1_xyz);
        gm->vert_get_coord(v[e1].next, e1n_xyz);

        // Iterate through all edges of poly2
        bool first2 = true;
        for (int e2 = poly2; e2 != poly2 || first2; e2 = v[e2].next) {
            if (!v[e2].next) break;

            double e2_xyz[3], e2n_xyz[3];
            gm->vert_get_coord(e2, e2_xyz);
            gm->vert_get_coord(v[e2].next, e2n_xyz);

            // Check if edges are coincident (forward or reverse)
            double dx1 = fabs(e1_xyz[0] - e2_xyz[0]) + fabs(e1_xyz[1] - e2_xyz[1]);
            double dx2 = fabs(e1n_xyz[0] - e2n_xyz[0]) + fabs(e1n_xyz[1] - e2n_xyz[1]);
            double dx3 = fabs(e1_xyz[0] - e2n_xyz[0]) + fabs(e1_xyz[1] - e2n_xyz[1]);
            double dx4 = fabs(e1n_xyz[0] - e2_xyz[0]) + fabs(e1n_xyz[1] - e2_xyz[1]);

            if ((dx1 < tolerance && dx2 < tolerance) ||
                (dx3 < tolerance && dx4 < tolerance)) {
                return true;
            }

            first2 = false;
        }
        first1 = false;
    }

    return false;
}

bool has_coincident_vertices(GridMesh* gm, int poly1, int poly2) {
    const std::vector<GridMeshVert>& v = gm->v;
    const double tolerance = 1e-8;

    bool first1 = true;
    for (int v1 = poly1; v1 != poly1 || first1; v1 = v[v1].next) {
        if (!v[v1].next) break;

        double v1_xyz[3];
        gm->vert_get_coord(v1, v1_xyz);

        bool first2 = true;
        for (int v2 = poly2; v2 != poly2 || first2; v2 = v[v2].next) {
            if (!v[v2].next) break;

            double v2_xyz[3];
            gm->vert_get_coord(v2, v2_xyz);

            double dist = fabs(v1_xyz[0] - v2_xyz[0]) + fabs(v1_xyz[1] - v2_xyz[1]);
            if (dist < tolerance) {
                return true;
            }

            first2 = false;
        }
        first1 = false;
    }

    return false;
}

int estimate_polygon_complexity(GridMesh* gm, int poly) {
    const std::vector<GridMeshVert>& v = gm->v;
    int edge_count = 0;
    double total_angle_change = 0.0;
    double min_edge_length = 1e100;
    double max_edge_length = 0.0;

    double prev_xyz[3] = {0, 0, 0};
    double prev_dx = 0, prev_dy = 0;
    bool has_prev = false;

    bool first = true;
    for (int vert = poly; vert != poly || first; vert = v[vert].next) {
        if (!v[vert].next) break;

        double curr_xyz[3], next_xyz[3];
        gm->vert_get_coord(vert, curr_xyz);
        gm->vert_get_coord(v[vert].next, next_xyz);

        double dx = next_xyz[0] - curr_xyz[0];
        double dy = next_xyz[1] - curr_xyz[1];
        double edge_len = sqrt(dx*dx + dy*dy);

        // Track edge length range
        if (edge_len > 1e-10) {
            min_edge_length = std::min(min_edge_length, edge_len);
            max_edge_length = std::max(max_edge_length, edge_len);
        }

        // Compute angle change (detect sharp corners)
        if (has_prev && edge_len > 1e-10) {
            double prev_len = sqrt(prev_dx*prev_dx + prev_dy*prev_dy);
            if (prev_len > 1e-10) {
                double cos_angle = (prev_dx*dx + prev_dy*dy) / (prev_len * edge_len);
                cos_angle = std::max(-1.0, std::min(1.0, cos_angle));
                total_angle_change += fabs(acos(cos_angle));
            }
        }

        prev_dx = dx;
        prev_dy = dy;
        has_prev = true;

        edge_count++;
        if (edge_count > 1000) break; // Prevent infinite loop
        first = false;
    }

    // Complexity score: base edge count + additional factors
    int complexity_score = edge_count;

    // Factor 1: Large edge length variation (may have numerical issues)
    if (max_edge_length > 1e-10 && min_edge_length > 1e-10) {
        double length_ratio = max_edge_length / min_edge_length;
        if (length_ratio > 1000.0) {
            complexity_score += 20; // Large edge length variation, increase complexity
        } else if (length_ratio > 100.0) {
            complexity_score += 10;
        }
    }

    // Factor 2: Large average angle change (many sharp corners)
    if (edge_count > 0) {
        double avg_angle_change = total_angle_change / edge_count;
        if (avg_angle_change > 2.0) { // Sharp corners close to 180 degrees
            complexity_score += 15;
        } else if (avg_angle_change > 1.5) {
            complexity_score += 5;
        }
    }

    return complexity_score;
}

bool is_numerically_stable(double x, double y, double tolerance) {
    return fabs(x) < 1e100 && fabs(y) < 1e100 &&
           !std::isnan(x) && !std::isnan(y) &&
           !std::isinf(x) && !std::isinf(y);
}

} // namespace IntersectionUtils

