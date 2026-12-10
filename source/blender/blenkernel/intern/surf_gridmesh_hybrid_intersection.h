#ifndef SURF_GRIDMESH_HYBRID_INTERSECTION_H
#define SURF_GRIDMESH_HYBRID_INTERSECTION_H

#include <vector>
#include <memory>
#include <string>

// Forward declarations
struct GridMeshVert;
struct IntersectingEdge;  // Defined in surf_gridmesh.h
struct GridMesh;  // Use struct to match surf_gridmesh.h

// Intersection algorithm types
enum class IntersectionAlgorithm {
    ORIGINAL,      // Original brute-force algorithm (fallback)
    CLIPPER2,      // Clipper2 (fast, integer coordinates)
    CGAL,          // CGAL (exact, handles degenerate cases)
    AUTO           // Automatic selection (recommended)
};

// Intersection result status
enum class IntersectionStatus {
    SUCCESS,           // Success
    DEGENERATE_CASE,   // Degenerate case (needs fallback)
    NUMERICAL_ERROR,   // Numerical error
    ALGORITHM_FAILED   // Algorithm failed
};

// Intersection result
struct IntersectionResult {
    IntersectionStatus status;
    std::vector<IntersectingEdge> intersections;
    IntersectionAlgorithm algorithm_used;
    std::string error_message;

    IntersectionResult()
        : status(IntersectionStatus::SUCCESS)
        , algorithm_used(IntersectionAlgorithm::ORIGINAL) {}
};

// Hybrid intersection strategy interface
class IIntersectionStrategy {
public:
    virtual ~IIntersectionStrategy() = default;

    // Compute edge-polygon intersections
    virtual IntersectionResult compute_edge_poly_intersections(
        GridMesh* gm,
        int edge_vert,           // Edge start vertex
        int poly                 // Polygon
    ) = 0;

    // Compute line segment-polygon intersections
    virtual IntersectionResult compute_edge_poly_intersections(
        GridMesh* gm,
        double ax, double ay,    // Line segment start point
        double bx, double by,    // Line segment end point
        int poly                 // Polygon
    ) = 0;

    // Get algorithm name
    virtual const char* get_name() const = 0;

    // Check if can handle current case
    virtual bool can_handle(GridMesh* gm, int poly) const = 0;
};

// Original algorithm strategy (fallback)
class OriginalIntersectionStrategy : public IIntersectionStrategy {
public:
    IntersectionResult compute_edge_poly_intersections(
        GridMesh* gm, int edge_vert, int poly) override;

    IntersectionResult compute_edge_poly_intersections(
        GridMesh* gm, double ax, double ay, double bx, double by, int poly) override;

    const char* get_name() const override { return "Original"; }
    bool can_handle(GridMesh* gm, int poly) const override { return true; }
};

// Clipper2 strategy (fast)
class Clipper2IntersectionStrategy : public IIntersectionStrategy {
private:
    double scale_factor = 1e6;  // Float to integer scale factor

public:
    IntersectionResult compute_edge_poly_intersections(
        GridMesh* gm, int edge_vert, int poly) override;

    IntersectionResult compute_edge_poly_intersections(
        GridMesh* gm, double ax, double ay, double bx, double by, int poly) override;

    const char* get_name() const override { return "Clipper2"; }
    bool can_handle(GridMesh* gm, int poly) const override;
};

// CGAL strategy (exact)
class CGALIntersectionStrategy : public IIntersectionStrategy {
public:
    IntersectionResult compute_edge_poly_intersections(
        GridMesh* gm, int edge_vert, int poly) override;

    IntersectionResult compute_edge_poly_intersections(
        GridMesh* gm, double ax, double ay, double bx, double by, int poly) override;

    const char* get_name() const override { return "CGAL"; }
    bool can_handle(GridMesh* gm, int poly) const override;
};

// Hybrid intersection manager
class HybridIntersectionManager {
private:
    std::unique_ptr<OriginalIntersectionStrategy> original_strategy;
    std::unique_ptr<Clipper2IntersectionStrategy> clipper2_strategy;
    std::unique_ptr<CGALIntersectionStrategy> cgal_strategy;

    IntersectionAlgorithm preferred_algorithm;
    bool enable_fallback;

    // Statistics
    struct Statistics {
        int original_count = 0;
        int clipper2_count = 0;
        int cgal_count = 0;
        int fallback_count = 0;
        int total_count = 0;

        void reset() {
            original_count = clipper2_count = cgal_count = 0;
            fallback_count = total_count = 0;
        }
    } stats;

    // Select best strategy
    IIntersectionStrategy* select_strategy(
        GridMesh* gm,
        int poly,
        IntersectionAlgorithm hint = IntersectionAlgorithm::AUTO
    );

    // Execute fallback chain
    IntersectionResult compute_with_fallback(
        GridMesh* gm,
        int edge_vert,
        int poly,
        IntersectionAlgorithm start_algorithm
    );

    IntersectionResult compute_with_fallback(
        GridMesh* gm,
        double ax, double ay, double bx, double by,
        int poly,
        IntersectionAlgorithm start_algorithm
    );

public:
    HybridIntersectionManager(
        IntersectionAlgorithm preferred = IntersectionAlgorithm::AUTO,
        bool enable_fallback = true
    );

    ~HybridIntersectionManager() = default;

    // Main interface: compute intersections (automatic strategy selection)
    IntersectionResult compute_intersections(
        GridMesh* gm,
        int edge_vert,
        int poly
    );

    IntersectionResult compute_intersections(
        GridMesh* gm,
        double ax, double ay, double bx, double by,
        int poly
    );

    // Configuration
    void set_preferred_algorithm(IntersectionAlgorithm algo) {
        preferred_algorithm = algo;
    }

    void set_enable_fallback(bool enable) {
        enable_fallback = enable;
    }

    // Statistics
    const Statistics& get_statistics() const { return stats; }
    void reset_statistics() { stats.reset(); }
    void print_statistics() const;
};

// Utility functions: detect degenerate cases
namespace IntersectionUtils {
    // Detect coincident edges
    bool has_coincident_edges(GridMesh* gm, int poly1, int poly2);

    // Detect coincident vertices
    bool has_coincident_vertices(GridMesh* gm, int poly1, int poly2);

    // Estimate polygon complexity
    int estimate_polygon_complexity(GridMesh* gm, int poly);

    // Check numerical stability
    bool is_numerically_stable(double x, double y, double tolerance = 1e-10);
}

#endif // SURF_GRIDMESH_HYBRID_INTERSECTION_H

