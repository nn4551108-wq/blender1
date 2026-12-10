#ifndef SURF_GRIDMESH_TEST_H
#define SURF_GRIDMESH_TEST_H

#include "surf_gridmesh.h"
#include <vector>
#include <string>

// Test result structure
struct TestResult {
    std::string test_name;
    bool passed;
    int total_checks;
    int failed_checks;
    std::vector<std::string> error_messages;
    
    TestResult(const std::string& name) 
        : test_name(name), passed(true), total_checks(0), failed_checks(0) {}
    
    void add_check(bool condition, const std::string& error_msg = "") {
        total_checks++;
        if (!condition) {
            passed = false;
            failed_checks++;
            if (!error_msg.empty()) {
                error_messages.push_back(error_msg);
            }
        }
    }
    
    void print() const {
        fprintf(stdout, "\n========================================\n");
        fprintf(stdout, "TEST: %s\n", test_name.c_str());
        fprintf(stdout, "========================================\n");
        fprintf(stdout, "Status: %s\n", passed ? "PASSED" : "FAILED");
        fprintf(stdout, "Checks: %d total, %d failed\n", total_checks, failed_checks);
        
        if (!passed && !error_messages.empty()) {
            fprintf(stdout, "\nErrors:\n");
            for (size_t i = 0; i < error_messages.size(); i++) {
                fprintf(stdout, "  [%zu] %s\n", i + 1, error_messages[i].c_str());
            }
        }
        fprintf(stdout, "========================================\n");
    }
};

// GridMesh test suite
class GridMeshTest {
public:
    GridMeshTest(GridMesh* gm) : gm_(gm) {}
    
    // Test 1: Validate vertex interior labels for SUB operation
    TestResult test_vertex_labels_SUB(int poly2, 
                                      double clip_minx, double clip_miny,
                                      double clip_maxx, double clip_maxy);
    
    // Test 2: Validate vertex interior labels for AND operation
    TestResult test_vertex_labels_AND(int poly2,
                                      double clip_minx, double clip_miny,
                                      double clip_maxx, double clip_maxy);
    
    // Test 3: Test each cell independently against Subject
    TestResult test_per_cell_boolean(int poly2,
                                     double clip_minx, double clip_miny,
                                     double clip_maxx, double clip_maxy,
                                     bool is_SUB);
    
    // Test 4: Validate topology consistency
    TestResult test_topology_consistency();
    
    // Test 5: Validate shared vertices have consistent labels
    TestResult test_shared_vertex_consistency();
    
    // Test 6: Validate intersection vertices
    TestResult test_intersection_vertices(int poly2);
    
    // Test 7: Validate entry/exit marks
    TestResult test_entry_exit_marks(int poly2);
    
    // Test 8: Validate cell polygon area
    TestResult test_cell_polygon_areas(int poly2, bool is_SUB);

    // Test 9: Validate vertex coincidence intersection detection
    TestResult test_vertex_coincidence_intersections(int poly2);

    // Run all tests
    void run_all_tests(int poly2,
                      double clip_minx, double clip_miny,
                      double clip_maxx, double clip_maxy,
                      bool is_SUB);

private:
    GridMesh* gm_;
    
    // Helper: Check if a point is in a rectangle
    bool point_in_rect(double x, double y, 
                      double minx, double miny,
                      double maxx, double maxy) {
        return (x >= minx && x <= maxx && y >= miny && y <= maxy);
    }
    
    // Helper: Compute expected interior state for a point
    bool compute_expected_interior(double x, double y, int poly2,
                                  double clip_minx, double clip_miny,
                                  double clip_maxx, double clip_maxy,
                                  bool is_SUB);
    
    // Helper: Get all vertices at a given coordinate
    std::vector<int> get_vertices_at_position(double x, double y, double epsilon = 1e-9);
    
    // Helper: Compute polygon area using shoelace formula
    double compute_polygon_area(int poly);
    
    // Helper: Check if two vertices are neighbors (connected by an edge)
    bool are_neighbors(int v1, int v2);
};

#endif // SURF_GRIDMESH_TEST_H

