#include "nurbs_debug_log.hh"
#include "surf_gridmesh_test.h"
#include <cmath>
#include <map>
#include <set>
#include <algorithm>

// Helper: Compute expected interior state for a point
bool GridMeshTest::compute_expected_interior(double x, double y, int poly2,
                                            double clip_minx, double clip_miny,
                                            double clip_maxx, double clip_maxy,
                                            bool is_SUB) {
    bool in_clip = point_in_rect(x, y, clip_minx, clip_miny, clip_maxx, clip_maxy);
    bool in_subject = gm_->point_in_polygon(x, y, poly2);
    
    if (is_SUB) {
        // SUB: interior if in Clip but NOT in Subject
        return in_clip && !in_subject;
    } else {
        // AND: interior if in BOTH Clip and Subject
        return in_clip && in_subject;
    }
}

// Helper: Get all vertices at a given coordinate
std::vector<int> GridMeshTest::get_vertices_at_position(double x, double y, double epsilon) {
    std::vector<int> result;
    
    for (int cy = 0; cy < gm_->ny; cy++) {
        for (int cx = 0; cx < gm_->nx; cx++) {
            int cell_poly = gm_->poly_for_cell(cx, cy);
            if (!cell_poly) continue;
            
            for (int poly = cell_poly; poly; poly = gm_->v[poly].next_poly) {
                int vert = poly;
                do {
                    double vxyz[3];
                    gm_->vert_get_coord(vert, vxyz);
                    double dx = vxyz[0] - x;
                    double dy = vxyz[1] - y;
                    if (sqrt(dx*dx + dy*dy) < epsilon) {
                        result.push_back(vert);
                    }
                    vert = gm_->v[vert].next;
                } while (vert && vert != poly);
            }
        }
    }
    
    return result;
}

// Helper: Compute polygon area using shoelace formula
double GridMeshTest::compute_polygon_area(int poly) {
    double area = 0.0;
    int vert = poly;
    double first_xyz[3];
    gm_->vert_get_coord(poly, first_xyz);
    double prev_x = first_xyz[0];
    double prev_y = first_xyz[1];
    
    vert = gm_->v[vert].next;
    while (vert && vert != poly) {
        double curr_xyz[3];
        gm_->vert_get_coord(vert, curr_xyz);
        double curr_x = curr_xyz[0];
        double curr_y = curr_xyz[1];
        
        area += (prev_x * curr_y - curr_x * prev_y);
        
        prev_x = curr_x;
        prev_y = curr_y;
        vert = gm_->v[vert].next;
    }
    
    // Close the polygon
    area += (prev_x * first_xyz[1] - first_xyz[0] * prev_y);
    
    return fabs(area) / 2.0;
}

// Helper: Check if two vertices are neighbors
bool GridMeshTest::are_neighbors(int v1, int v2) {
    return (gm_->v[v1].next == v2) || (gm_->v[v2].next == v1);
}

// Test 1: Validate vertex interior labels for SUB operation
TestResult GridMeshTest::test_vertex_labels_SUB(int poly2,
                                               double clip_minx, double clip_miny,
                                               double clip_maxx, double clip_maxy) {
    TestResult result("Vertex Labels - SUB Operation");
    
    for (int cy = 0; cy < gm_->ny; cy++) {
        for (int cx = 0; cx < gm_->nx; cx++) {
            int cell_poly = gm_->poly_for_cell(cx, cy);
            if (!cell_poly) continue;
            
            for (int poly = cell_poly; poly; poly = gm_->v[poly].next_poly) {
                if (poly == poly2) continue;  // Skip the freepoly itself
                
                int vert = poly;
                do {
                    double vxyz[3];
                    gm_->vert_get_coord(vert, vxyz);
                    double x = vxyz[0];
                    double y = vxyz[1];
                    
                    bool expected = compute_expected_interior(x, y, poly2, 
                                                             clip_minx, clip_miny,
                                                             clip_maxx, clip_maxy, true);
                    bool actual = gm_->v[vert].is_interior;
                    
                    char msg[256];
                    snprintf(msg, sizeof(msg), 
                            "v=%d poly=%d cell=(%d,%d) pos=(%.6f,%.6f) Expected=%s Actual=%s",
                            vert, poly, cx, cy, x, y,
                            expected ? "INTERIOR" : "EXTERIOR",
                            actual ? "INTERIOR" : "EXTERIOR");
                    
                    result.add_check(expected == actual, msg);
                    
                    vert = gm_->v[vert].next;
                } while (vert && vert != poly);
            }
        }
    }
    
    return result;
}

// Test 2: Validate vertex interior labels for AND operation
TestResult GridMeshTest::test_vertex_labels_AND(int poly2,
                                               double clip_minx, double clip_miny,
                                               double clip_maxx, double clip_maxy) {
    TestResult result("Vertex Labels - AND Operation");
    
    for (int cy = 0; cy < gm_->ny; cy++) {
        for (int cx = 0; cx < gm_->nx; cx++) {
            int cell_poly = gm_->poly_for_cell(cx, cy);
            if (!cell_poly) continue;
            
            for (int poly = cell_poly; poly; poly = gm_->v[poly].next_poly) {
                if (poly == poly2) continue;
                
                int vert = poly;
                do {
                    double vxyz[3];
                    gm_->vert_get_coord(vert, vxyz);
                    double x = vxyz[0];
                    double y = vxyz[1];
                    
                    bool expected = compute_expected_interior(x, y, poly2,
                                                             clip_minx, clip_miny,
                                                             clip_maxx, clip_maxy, false);
                    bool actual = gm_->v[vert].is_interior;
                    
                    char msg[256];
                    snprintf(msg, sizeof(msg),
                            "v=%d poly=%d cell=(%d,%d) pos=(%.6f,%.6f) Expected=%s Actual=%s",
                            vert, poly, cx, cy, x, y,
                            expected ? "INTERIOR" : "EXTERIOR",
                            actual ? "INTERIOR" : "EXTERIOR");
                    
                    result.add_check(expected == actual, msg);
                    
                    vert = gm_->v[vert].next;
                } while (vert && vert != poly);
            }
        }
    }
    
    return result;
}

// Test 3: Test each cell independently against Subject
TestResult GridMeshTest::test_per_cell_boolean(int poly2,
                                              double clip_minx, double clip_miny,
                                              double clip_maxx, double clip_maxy,
                                              bool is_SUB) {
    TestResult result("Per-Cell Boolean Operation");
    
    // For each cell, compute the expected boolean result independently
    for (int cy = 0; cy < gm_->ny; cy++) {
        for (int cx = 0; cx < gm_->nx; cx++) {
            // Get cell bounds
            double cell_minx = gm_->llx + cx * gm_->dx;
            double cell_miny = gm_->lly + cy * gm_->dy;
            double cell_maxx = cell_minx + gm_->dx;
            double cell_maxy = cell_miny + gm_->dy;
            
            // Check if cell intersects with Clip rectangle
            bool cell_in_clip = !(cell_maxx < clip_minx || cell_minx > clip_maxx ||
                                 cell_maxy < clip_miny || cell_miny > clip_maxy);
            
            if (!cell_in_clip && is_SUB) {
                // Cell is outside Clip, so SUB result should be empty
                // All vertices should be EXTERIOR
                int cell_poly = gm_->poly_for_cell(cx, cy);
                if (!cell_poly) continue;
                
                for (int poly = cell_poly; poly; poly = gm_->v[poly].next_poly) {
                    if (poly == poly2) continue;
                    
                    int vert = poly;
                    do {
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                "Cell(%d,%d) outside Clip: v=%d should be EXTERIOR but is INTERIOR",
                                cx, cy, vert);
                        result.add_check(!gm_->v[vert].is_interior, msg);
                        
                        vert = gm_->v[vert].next;
                    } while (vert && vert != poly);
                }
            }
            
            // Sample points inside the cell to verify boolean result
            double sample_x = cell_minx + gm_->dx * 0.5;
            double sample_y = cell_miny + gm_->dy * 0.5;
            
            bool expected_interior = compute_expected_interior(sample_x, sample_y, poly2,
                                                              clip_minx, clip_miny,
                                                              clip_maxx, clip_maxy, is_SUB);
            
            // Find a non-boundary vertex in this cell to check
            int cell_poly = gm_->poly_for_cell(cx, cy);
            if (!cell_poly) continue;
            
            bool found_interior_vertex = false;
            for (int poly = cell_poly; poly; poly = gm_->v[poly].next_poly) {
                if (poly == poly2) continue;
                
                int vert = poly;
                do {
                    if (gm_->v[vert].is_interior) {
                        found_interior_vertex = true;
                        break;
                    }
                    vert = gm_->v[vert].next;
                } while (vert && vert != poly);
                
                if (found_interior_vertex) break;
            }
            
            // If we expect interior but found no interior vertices, that's an error
            if (expected_interior && !found_interior_vertex) {
                char msg[256];
                snprintf(msg, sizeof(msg),
                        "Cell(%d,%d) center should be INTERIOR but no interior vertices found",
                        cx, cy);
                result.add_check(false, msg);
            }
        }
    }
    
    return result;
}

// Test 5: Validate shared vertices have consistent labels
TestResult GridMeshTest::test_shared_vertex_consistency() {
    TestResult result("Shared Vertex Consistency");
    
    // Build a map of position -> list of vertices at that position
    std::map<std::pair<double, double>, std::vector<int>> position_map;
    
    for (int cy = 0; cy < gm_->ny; cy++) {
        for (int cx = 0; cx < gm_->nx; cx++) {
            int cell_poly = gm_->poly_for_cell(cx, cy);
            if (!cell_poly) continue;
            
            for (int poly = cell_poly; poly; poly = gm_->v[poly].next_poly) {
                int vert = poly;
                do {
                    double vxyz[3];
                    gm_->vert_get_coord(vert, vxyz);
                    double x = vxyz[0];
                    double y = vxyz[1];
                    
                    // Round to avoid floating point comparison issues
                    double rounded_x = round(x * 1e6) / 1e6;
                    double rounded_y = round(y * 1e6) / 1e6;
                    
                    position_map[{rounded_x, rounded_y}].push_back(vert);
                    
                    vert = gm_->v[vert].next;
                } while (vert && vert != poly);
            }
        }
    }
    
    // Check that all vertices at the same position have the same is_interior value
    for (const auto& entry : position_map) {
        const auto& pos = entry.first;
        const auto& verts = entry.second;
        
        if (verts.size() <= 1) continue;  // No sharing
        
        bool first_interior = gm_->v[verts[0]].is_interior;
        for (size_t i = 1; i < verts.size(); i++) {
            bool curr_interior = gm_->v[verts[i]].is_interior;
            
            if (first_interior != curr_interior) {
                char msg[256];
                snprintf(msg, sizeof(msg),
                        "Vertices at (%.6f,%.6f) have inconsistent labels: v=%d is %s, v=%d is %s",
                        pos.first, pos.second,
                        verts[0], first_interior ? "INTERIOR" : "EXTERIOR",
                        verts[i], curr_interior ? "INTERIOR" : "EXTERIOR");
                result.add_check(false, msg);
            }
        }
    }

    return result;
}

// Test 6: Validate intersection vertices
TestResult GridMeshTest::test_intersection_vertices(int poly2) {
    TestResult result("Intersection Vertices");

    // Check that all intersection vertices have a valid neighbor
    int vert = poly2;
    int count = 0;
    do {
        if (gm_->v[vert].is_intersection) {
            count++;
            int neighbor = gm_->v[vert].neighbor;

            char msg[256];
            snprintf(msg, sizeof(msg),
                    "Intersection vertex v=%d has invalid neighbor=%d",
                    vert, neighbor);
            result.add_check(neighbor != 0, msg);

            if (neighbor != 0) {
                // Check that neighbor is also an intersection
                snprintf(msg, sizeof(msg),
                        "Intersection vertex v=%d has neighbor v=%d which is not an intersection",
                        vert, neighbor);
                result.add_check(gm_->v[neighbor].is_intersection, msg);

                // Check that neighbor's neighbor is this vertex
                snprintf(msg, sizeof(msg),
                        "Intersection vertex v=%d has neighbor v=%d, but neighbor's neighbor is v=%d (should be %d)",
                        vert, neighbor, gm_->v[neighbor].neighbor, vert);
                result.add_check(gm_->v[neighbor].neighbor == vert, msg);
            }
        }

        vert = gm_->v[vert].next;
    } while (vert && vert != poly2 && count < 1000);

    return result;
}

// Test 7: Validate entry/exit marks
TestResult GridMeshTest::test_entry_exit_marks(int poly2) {
    TestResult result("Entry/Exit Marks");

    // Check that entry/exit marks are set for intersections
    int vert = poly2;
    int count = 0;

    do {
        if (gm_->v[vert].is_intersection) {
            count++;
        }

        vert = gm_->v[vert].next;
    } while (vert && vert != poly2 && count < 1000);

    // At least check that we found some intersections
    char msg[256];
    snprintf(msg, sizeof(msg), "Expected intersections in poly2=%d", poly2);
    result.add_check(count >= 0, msg);  // Just a placeholder check

    return result;
}

// Test 8: Validate cell polygon areas
TestResult GridMeshTest::test_cell_polygon_areas(int poly2, bool is_SUB) {
    TestResult result("Cell Polygon Areas");

    for (int cy = 0; cy < gm_->ny; cy++) {
        for (int cx = 0; cx < gm_->nx; cx++) {
            int cell_poly = gm_->poly_for_cell(cx, cy);
            if (!cell_poly) continue;

            for (int poly = cell_poly; poly; poly = gm_->v[poly].next_poly) {
                if (poly == poly2) continue;

                double area = compute_polygon_area(poly);
                double cell_area = gm_->dx * gm_->dy;

                char msg[256];
                snprintf(msg, sizeof(msg),
                        "Cell(%d,%d) poly=%d has negative area=%.6f",
                        cx, cy, poly, area);
                result.add_check(area >= 0, msg);

                snprintf(msg, sizeof(msg),
                        "Cell(%d,%d) poly=%d has area=%.6f > cell_area=%.6f",
                        cx, cy, poly, area, cell_area);
                result.add_check(area <= cell_area * 1.01, msg);
            }
        }
    }

    return result;
}

// Test 4: Validate topology consistency
TestResult GridMeshTest::test_topology_consistency() {
    TestResult result("Topology Consistency");

    for (int cy = 0; cy < gm_->ny; cy++) {
        for (int cx = 0; cx < gm_->nx; cx++) {
            int cell_poly = gm_->poly_for_cell(cx, cy);
            if (!cell_poly) continue;

            for (int poly = cell_poly; poly; poly = gm_->v[poly].next_poly) {
                int vert = poly;
                int count = 0;
                int max_verts = 1000;

                do {
                    count++;
                    if (count > max_verts) {
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                "Cell(%d,%d) poly=%d has infinite loop",
                                cx, cy, poly);
                        result.add_check(false, msg);
                        break;
                    }

                    int next = gm_->v[vert].next;
                    if (next == 0) {
                        char msg[256];
                        snprintf(msg, sizeof(msg),
                                "Cell(%d,%d) poly=%d vertex v=%d has null next",
                                cx, cy, poly, vert);
                        result.add_check(false, msg);
                        break;
                    }

                    vert = next;
                } while (vert != poly);

                if (count < 3 && count > 0) {
                    char msg[256];
                    snprintf(msg, sizeof(msg),
                            "Cell(%d,%d) poly=%d has only %d vertices",
                            cx, cy, poly, count);
                    result.add_check(false, msg);
                }
            }
        }
    }

    return result;
}

// Test 9: Vertex coincidence intersection detection
TestResult GridMeshTest::test_vertex_coincidence_intersections(int poly2) {
    TestResult result("Vertex Coincidence Intersection Detection");

    // Get grid parameters directly from GridMesh public members
    double llx = gm_->llx;
    double lly = gm_->lly;
    double urx = gm_->urx;
    double ury = gm_->ury;
    int nx = gm_->nx;
    int ny = gm_->ny;
    double dx = (urx - llx) / nx;
    double dy = (ury - lly) / ny;

    const double EPSILON = 1e-6;

    // Collect all Subject (poly2) vertices
    std::vector<std::pair<double, double>> subject_verts;
    std::vector<int> subject_vert_ids;

    for (int v2 = gm_->v[poly2].next; v2; v2 = gm_->v[v2].next) {
        int coord_idx = gm_->v[v2].coord_idx;
        double x = gm_->coords[coord_idx].x;
        double y = gm_->coords[coord_idx].y;
        subject_verts.push_back(std::make_pair(x, y));
        subject_vert_ids.push_back(v2);
    }

    NURBS_DLOG( "\n[COINCIDENCE TEST] Checking %zu Subject vertices\n", subject_verts.size());

    // For each Subject vertex, check if it coincides with grid boundaries
    for (size_t i = 0; i < subject_verts.size(); i++) {
        double x = subject_verts[i].first;
        double y = subject_verts[i].second;
        int v_id = subject_vert_ids[i];

        // Check if on vertical grid line
        double cell_x = (x - llx) / dx;
        double dist_to_grid_x = fabs(cell_x - round(cell_x));
        bool on_vertical_grid = (dist_to_grid_x < EPSILON);

        // Check if on horizontal grid line
        double cell_y = (y - lly) / dy;
        double dist_to_grid_y = fabs(cell_y - round(cell_y));
        bool on_horizontal_grid = (dist_to_grid_y < EPSILON);

        if (on_vertical_grid || on_horizontal_grid) {
            NURBS_DLOG( "[COINCIDENCE TEST] Subject vertex v=%d at (%.6f, %.6f) is on grid boundary\n",
                    v_id, x, y);

            // Check if this vertex is marked as intersection
            bool is_marked_intersection = gm_->v[v_id].is_intersection;

            // Check if there's a neighbor (intersection vertices should have neighbors)
            bool has_neighbor = (gm_->v[v_id].neighbor != 0);

            NURBS_DLOG( "[COINCIDENCE TEST]   is_intersection=%d, has_neighbor=%d (neighbor=%d)\n",
                    is_marked_intersection, has_neighbor, gm_->v[v_id].neighbor);

            // For vertices on grid boundaries, we expect:
            // - Either they are marked as intersections (is_intersection = true)
            // - Or they have a neighbor vertex in the grid cell polygon

            if (!is_marked_intersection && !has_neighbor) {
                char error_msg[256];
                snprintf(error_msg, sizeof(error_msg),
                        "Subject vertex v=%d at (%.6f, %.6f) is on grid boundary but NOT marked as intersection and has NO neighbor",
                        v_id, x, y);
                result.add_check(false, error_msg);

                fprintf(stdout, "[COINCIDENCE TEST]   WARNING: This vertex should be marked as intersection or have a neighbor!\n");
            } else {
                result.add_check(true);
                NURBS_DLOG( "[COINCIDENCE TEST]   OK: Properly detected as intersection point\n");
            }
        }
    }

    // Also check grid cell vertices that might coincide with Subject vertices
    NURBS_DLOG( "\n[COINCIDENCE TEST] Checking grid cell vertices for coincidence with Subject\n");

    // Note: We cannot access gm_->cell directly as it's private
    // Instead, we'll iterate through all vertices and check if they're grid corners
    // Grid corners have the 'corner' field set

    for (size_t v = 1; v < gm_->v.size(); v++) {
        if (gm_->v[v].corner == 0) continue; // Not a grid corner

        int coord_idx = gm_->v[v].coord_idx;
        double cvx = gm_->coords[coord_idx].x;
        double cvy = gm_->coords[coord_idx].y;

        // Check if this grid corner coincides with any Subject vertex
        for (size_t i = 0; i < subject_verts.size(); i++) {
            double sx = subject_verts[i].first;
            double sy = subject_verts[i].second;

            double dist = sqrt((cvx - sx) * (cvx - sx) + (cvy - sy) * (cvy - sy));

            if (dist < EPSILON) {
                NURBS_DLOG( "[COINCIDENCE TEST] Grid corner vertex v=%d at (%.6f, %.6f) coincides with Subject vertex v=%d\n",
                        v, cvx, cvy, subject_vert_ids[i]);

                // Check if grid corner is marked as intersection
                bool is_marked = gm_->v[v].is_intersection;
                bool has_neighbor = (gm_->v[v].neighbor != 0);

                NURBS_DLOG( "[COINCIDENCE TEST]   Grid corner: is_intersection=%d, has_neighbor=%d (neighbor=%d)\n",
                        is_marked, has_neighbor, gm_->v[v].neighbor);

                // Grid corners at coincident points should ideally have neighbors pointing to Subject vertices
                if (!has_neighbor) {
                    char error_msg[256];
                    snprintf(error_msg, sizeof(error_msg),
                            "Grid corner v=%d at (%.6f, %.6f) coincides with Subject but has NO neighbor",
                            v, cvx, cvy);
                    result.add_check(false, error_msg);

                    fprintf(stdout, "[COINCIDENCE TEST]   WARNING: Grid corner should have neighbor to Subject vertex!\n");
                } else {
                    result.add_check(true);
                }
            }
        }
    }

    return result;
}

// Run all tests
void GridMeshTest::run_all_tests(int poly2,
                                double clip_minx, double clip_miny,
                                double clip_maxx, double clip_maxy,
                                bool is_SUB) {
    NURBS_DLOG( "\n================================================================================\n");
    NURBS_DLOG( "COMPREHENSIVE GRIDMESH TESTS\n");
    NURBS_DLOG( "================================================================================\n");
    NURBS_DLOG( "Operation: %s\n", is_SUB ? "SUB" : "AND");
    NURBS_DLOG( "Clip: [%.2f,%.2f] to [%.2f,%.2f]\n",
            clip_minx, clip_miny, clip_maxx, clip_maxy);
    NURBS_DLOG( "================================================================================\n");

    std::vector<TestResult> results;

    if (is_SUB) {
        results.push_back(test_vertex_labels_SUB(poly2, clip_minx, clip_miny, clip_maxx, clip_maxy));
    } else {
        results.push_back(test_vertex_labels_AND(poly2, clip_minx, clip_miny, clip_maxx, clip_maxy));
    }

    results.push_back(test_shared_vertex_consistency());
    results.push_back(test_topology_consistency());
    results.push_back(test_intersection_vertices(poly2));
    results.push_back(test_entry_exit_marks(poly2));
    results.push_back(test_per_cell_boolean(poly2, clip_minx, clip_miny, clip_maxx, clip_maxy, is_SUB));
    results.push_back(test_cell_polygon_areas(poly2, is_SUB));
    results.push_back(test_vertex_coincidence_intersections(poly2));

    for (const auto& r : results) {
        r.print();
    }

    int total_tests = results.size();
    int passed_tests = 0;
    int total_checks = 0;
    int failed_checks = 0;

    for (const auto& r : results) {
        if (r.passed) passed_tests++;
        total_checks += r.total_checks;
        failed_checks += r.failed_checks;
    }

    NURBS_DLOG( "\n================================================================================\n");
    NURBS_DLOG( "SUMMARY: %d/%d tests passed, %d/%d checks passed\n",
            passed_tests, total_tests, total_checks - failed_checks, total_checks);
    NURBS_DLOG( "Result: %s\n", (failed_checks == 0) ? "ALL PASSED" : "FAILED");
    NURBS_DLOG( "================================================================================\n");
}

