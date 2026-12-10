/*
 * GridMesh Debug Export Utilities - Implementation
 */

#include "gridmesh_debug_export.h"
#include "GridMesh.h"
#include <fstream>
#include <sstream>
#include <iomanip>
#include <cmath>

namespace GridMeshDebug {

// ============================================================================
// 辅助函数
// ============================================================================

std::string escape_json_string(const char *str) {
    std::string result = "\"";
    for (const char *p = str; *p; ++p) {
        switch (*p) {
            case '"': result += "\\\""; break;
            case '\\': result += "\\\\"; break;
            case '\n': result += "\\n"; break;
            case '\r': result += "\\r"; break;
            case '\t': result += "\\t"; break;
            default: result += *p; break;
        }
    }
    result += "\"";
    return result;
}

std::vector<int> get_poly_verts(GridMesh *gm, int poly_idx) {
    std::vector<int> verts;
    if (!poly_idx || !gm->v[poly_idx].next) return verts;

    int start = poly_idx;
    int current = start;
    int max_iter = 10000;  // 防止无限循环

    do {
        verts.push_back(current);
        current = gm->v[current].next;
        if (--max_iter <= 0) {
            printf("Warning: get_poly_verts hit max iterations for poly %d\n", poly_idx);
            break;
        }
    } while (current && current != start);

    return verts;
}

std::vector<int> get_vert_neighbors(GridMesh *gm, int vert_idx) {
    std::vector<int> neighbors;
    if (!vert_idx) return neighbors;

    int neighbor = gm->v[vert_idx].neighbor;
    while (neighbor) {
        neighbors.push_back(neighbor);
        neighbor = gm->v[neighbor].neighbor;
    }

    return neighbors;
}

// ============================================================================
// JSON导出
// ============================================================================

std::string vert_to_json(GridMesh *gm, int vert_idx) {
    if (!vert_idx) return "null";

    GridMeshVert &v = gm->v[vert_idx];
    double xyz[3];
    gm->vert_get_coord(vert_idx, xyz);

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(6);
    oss << "{\n";
    oss << "  \"idx\": " << vert_idx << ",\n";
    oss << "  \"x\": " << xyz[0] << ",\n";
    oss << "  \"y\": " << xyz[1] << ",\n";
    oss << "  \"z\": " << xyz[2] << ",\n";
    oss << "  \"first\": " << v.first << ",\n";
    oss << "  \"prev\": " << v.prev << ",\n";
    oss << "  \"next\": " << v.next << ",\n";
    oss << "  \"next_poly\": " << v.next_poly << ",\n";
    oss << "  \"neighbor\": " << v.neighbor << ",\n";
    oss << "  \"is_intersection\": " << (v.is_intersection ? "true" : "false") << ",\n";
    oss << "  \"is_interior\": " << (v.is_interior ? "true" : "false") << ",\n";
    oss << "  \"is_entry\": " << (v.is_entry ? "true" : "false") << ",\n";
    oss << "  \"is_used\": " << (v.is_used ? "true" : "false") << ",\n";
    oss << "  \"is_pristine\": " << (v.is_pristine ? "true" : "false") << ",\n";
    oss << "  \"corner\": " << int(v.corner) << "\n";
    oss << "}";

    return oss.str();
}

std::string poly_to_json(GridMesh *gm, int poly_idx) {
    if (!poly_idx) return "null";

    std::vector<int> verts = get_poly_verts(gm, poly_idx);

    std::ostringstream oss;
    oss << "{\n";
    oss << "  \"first_vert\": " << poly_idx << ",\n";
    oss << "  \"num_verts\": " << verts.size() << ",\n";
    oss << "  \"verts\": [";
    for (size_t i = 0; i < verts.size(); ++i) {
        if (i > 0) oss << ", ";
        oss << verts[i];
    }
    oss << "],\n";
    oss << "  \"is_cyclic\": " << (gm->poly_is_cyclic(poly_idx) ? "true" : "false") << "\n";
    oss << "}";

    return oss.str();
}

std::string cell_to_json(GridMesh *gm, int cell_x, int cell_y) {
    std::ostringstream oss;
    oss << "{\n";
    oss << "  \"x\": " << cell_x << ",\n";
    oss << "  \"y\": " << cell_y << ",\n";

    int poly = gm->poly_for_cell(cell_x, cell_y);
    oss << "  \"polys\": [";

    bool first = true;
    for (int p = poly; p; p = gm->v[p].next_poly) {
        if (!first) oss << ",\n    ";
        oss << poly_to_json(gm, p);
        first = false;
    }

    oss << "  ]\n";
    oss << "}";

    return oss.str();
}

void export_full_state(GridMesh *gm, const char *filename, const char *stage_name) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        printf("Error: Cannot open file %s for writing\n", filename);
        return;
    }

    file << "{\n";
    file << "  \"stage\": " << escape_json_string(stage_name) << ",\n";
    file << "  \"grid\": {\n";
    file << "    \"nx\": " << gm->nx << ",\n";
    file << "    \"ny\": " << gm->ny << ",\n";
    file << "    \"llx\": " << gm->llx << ",\n";
    file << "    \"lly\": " << gm->lly << ",\n";
    file << "    \"urx\": " << gm->urx << ",\n";
    file << "    \"ury\": " << gm->ury << "\n";
    file << "  },\n";

    // 导出所有顶点
    file << "  \"vertices\": [\n";
    for (size_t i = 1; i < gm->v.size(); ++i) {
        if (i > 1) file << ",\n";
        file << "    " << vert_to_json(gm, i);
    }
    file << "\n  ],\n";

    // 导出所有cells
    file << "  \"cells\": [\n";
    bool first_cell = true;
    for (int j = 0; j < gm->ny; ++j) {
        for (int i = 0; i < gm->nx; ++i) {
            if (!first_cell) file << ",\n";
            file << "    " << cell_to_json(gm, i, j);
            first_cell = false;
        }
    }
    file << "\n  ]\n";

    file << "}\n";
    file.close();

    printf("Exported GridMesh state to %s (stage: %s)\n", filename, stage_name);
}

void export_cell_state(GridMesh *gm, int cell_x, int cell_y, const char *filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        printf("Error: Cannot open file %s for writing\n", filename);
        return;
    }

    file << cell_to_json(gm, cell_x, cell_y) << "\n";
    file.close();

    printf("Exported cell (%d, %d) to %s\n", cell_x, cell_y, filename);
}

void export_intersections(GridMesh *gm, const char *filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        printf("Error: Cannot open file %s for writing\n", filename);
        return;
    }

    file << "{\n";
    file << "  \"intersections\": [\n";

    bool first = true;
    for (size_t i = 1; i < gm->v.size(); ++i) {
        if (gm->v[i].is_intersection) {
            if (!first) file << ",\n";
            file << "    " << vert_to_json(gm, i);
            first = false;
        }
    }

    file << "\n  ]\n";
    file << "}\n";
    file.close();

    printf("Exported intersections to %s\n", filename);
}

void export_interior_labels(GridMesh *gm, const char *filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        printf("Error: Cannot open file %s for writing\n", filename);
        return;
    }

    file << "{\n";
    file << "  \"labels\": [\n";

    bool first = true;
    for (size_t i = 1; i < gm->v.size(); ++i) {
        if (!first) file << ",\n";

        double xyz[3];
        gm->vert_get_coord(i, xyz);

        file << "    {\n";
        file << "      \"idx\": " << i << ",\n";
        file << "      \"x\": " << xyz[0] << ",\n";
        file << "      \"y\": " << xyz[1] << ",\n";
        file << "      \"is_interior\": " << (gm->v[i].is_interior ? "true" : "false") << ",\n";
        file << "      \"is_entry\": " << (gm->v[i].is_entry ? "true" : "false") << ",\n";
        file << "      \"is_intersection\": " << (gm->v[i].is_intersection ? "true" : "false") << "\n";
        file << "    }";

        first = false;
    }

    file << "\n  ]\n";
    file << "}\n";
    file.close();

    printf("Exported interior labels to %s\n", filename);
}

void export_trace_path(GridMesh *gm, const std::vector<int> &trace, const char *filename) {
    std::ofstream file(filename);
    if (!file.is_open()) {
        printf("Error: Cannot open file %s for writing\n", filename);
        return;
    }

    file << "{\n";
    file << "  \"trace\": [\n";

    for (size_t i = 0; i < trace.size(); ++i) {
        if (i > 0) file << ",\n";
        file << "    " << vert_to_json(gm, trace[i]);
    }

    file << "\n  ]\n";
    file << "}\n";
    file.close();

    printf("Exported trace path to %s\n", filename);
}

// ============================================================================
// 统计信息
// ============================================================================

GridMeshStats collect_stats(GridMesh *gm) {
    GridMeshStats stats = {};

    stats.total_verts = gm->v.size() - 1;  // v[0] is invalid

    // 统计顶点类型
    for (size_t i = 1; i < gm->v.size(); ++i) {
        if (gm->v[i].is_intersection) stats.intersection_verts++;
        if (gm->v[i].is_interior) stats.interior_verts++;
        else stats.exterior_verts++;

        // 检查链接完整性
        int next = gm->v[i].next;
        if (next && gm->v[next].prev != (int)i) {
            stats.broken_links++;
        }
    }

    // 统计cells和polygons
    for (int j = 0; j < gm->ny; ++j) {
        for (int i = 0; i < gm->nx; ++i) {
            stats.total_cells++;

            int poly = gm->poly_for_cell(i, j);
            if (!poly) {
                stats.empty_cells++;
                continue;
            }

            bool is_pristine = gm->v[poly].is_pristine;
            if (is_pristine) stats.pristine_cells++;
            else stats.modified_cells++;

            // 统计这个cell的所有polygons
            for (int p = poly; p; p = gm->v[p].next_poly) {
                stats.total_polys++;
            }
        }
    }

    return stats;
}

void GridMeshStats::print() const {
    printf("\n=== GridMesh Statistics ===\n");
    printf("Vertices: %d total\n", total_verts);
    printf("  - Intersections: %d\n", intersection_verts);
    printf("  - Interior: %d\n", interior_verts);
    printf("  - Exterior: %d\n", exterior_verts);
    printf("Polygons: %d total\n", total_polys);
    printf("Cells: %d total\n", total_cells);
    printf("  - Pristine: %d\n", pristine_cells);
    printf("  - Modified: %d\n", modified_cells);
    printf("  - Empty: %d\n", empty_cells);
    printf("Topology Issues:\n");
    printf("  - Broken links: %d\n", broken_links);
    printf("  - Orphan verts: %d\n", orphan_verts);
    printf("  - Duplicate coords: %d\n", duplicate_coords);
    printf("  - Non-cyclic polys: %d\n", non_cyclic_polys);
    printf("===========================\n\n");
}

std::string GridMeshStats::to_json() const {
    std::ostringstream oss;
    oss << "{\n";
    oss << "  \"total_verts\": " << total_verts << ",\n";
    oss << "  \"intersection_verts\": " << intersection_verts << ",\n";
    oss << "  \"interior_verts\": " << interior_verts << ",\n";
    oss << "  \"exterior_verts\": " << exterior_verts << ",\n";
    oss << "  \"total_polys\": " << total_polys << ",\n";
    oss << "  \"total_cells\": " << total_cells << ",\n";
    oss << "  \"pristine_cells\": " << pristine_cells << ",\n";
    oss << "  \"modified_cells\": " << modified_cells << ",\n";
    oss << "  \"empty_cells\": " << empty_cells << ",\n";
    oss << "  \"broken_links\": " << broken_links << ",\n";
    oss << "  \"orphan_verts\": " << orphan_verts << ",\n";
    oss << "  \"duplicate_coords\": " << duplicate_coords << ",\n";
    oss << "  \"non_cyclic_polys\": " << non_cyclic_polys << "\n";
    oss << "}";
    return oss.str();
}

} // namespace GridMeshDebug
