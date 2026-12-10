/*
 * GridMesh Debug Export Utilities
 *
 * 这个文件提供了导出GridMesh内部状态的工具函数，用于调试多边形相交算法。
 * 可以导出：
 * 1. 交点插入后的状态
 * 2. Interior/exterior标记
 * 3. Polygon tracing的中间步骤
 * 4. 最终的polygon chains
 */

#ifndef __GRIDMESH_DEBUG_EXPORT_H__
#define __GRIDMESH_DEBUG_EXPORT_H__

#include <stdio.h>
#include <string>
#include <vector>

// Forward declaration
struct GridMesh;

namespace GridMeshDebug {

/**
 * 导出GridMesh的完整状态到JSON文件
 * 包含所有顶点、边、多边形和标记信息
 */
void export_full_state(GridMesh *gm, const char *filename, const char *stage_name);

/**
 * 导出单个cell的状态
 */
void export_cell_state(GridMesh *gm, int cell_x, int cell_y, const char *filename);

/**
 * 导出所有交点的位置和属性
 */
void export_intersections(GridMesh *gm, const char *filename);

/**
 * 导出interior/exterior标记
 */
void export_interior_labels(GridMesh *gm, const char *filename);

/**
 * 导出polygon tracing的路径
 * 记录trim_to_odd()函数追踪的每一步
 */
void export_trace_path(GridMesh *gm, const std::vector<int> &trace, const char *filename);

/**
 * 创建SVG可视化文件
 * 显示网格、多边形、交点等
 */
void export_svg_visualization(GridMesh *gm, const char *filename,
                              bool show_grid = true,
                              bool show_intersections = true,
                              bool show_labels = true);

/**
 * 导出为Python可读的格式
 * 可以用Python脚本进一步分析
 */
void export_python_dict(GridMesh *gm, const char *filename);

/**
 * 比较两个GridMesh状态的差异
 */
void export_diff(GridMesh *gm1, GridMesh *gm2, const char *filename);

// ============================================================================
// 内部辅助函数
// ============================================================================

/**
 * 将顶点信息转换为JSON字符串
 */
std::string vert_to_json(GridMesh *gm, int vert_idx);

/**
 * 将多边形信息转换为JSON字符串
 */
std::string poly_to_json(GridMesh *gm, int poly_idx);

/**
 * 将cell信息转换为JSON字符串
 */
std::string cell_to_json(GridMesh *gm, int cell_x, int cell_y);

/**
 * 获取顶点的所有邻居
 */
std::vector<int> get_vert_neighbors(GridMesh *gm, int vert_idx);

/**
 * 获取多边形的所有顶点
 */
std::vector<int> get_poly_verts(GridMesh *gm, int poly_idx);

/**
 * 检查多边形的完整性
 */
bool verify_poly_integrity(GridMesh *gm, int poly_idx, std::string &error_msg);

/**
 * 检查整个GridMesh的完整性
 */
bool verify_gridmesh_integrity(GridMesh *gm, std::vector<std::string> &errors);

// ============================================================================
// 实时调试宏
// ============================================================================

#ifdef GRIDMESH_DEBUG_ENABLED

#define GRIDMESH_DEBUG_EXPORT_STATE(gm, stage) \
    GridMeshDebug::export_full_state(gm, "gridmesh_debug_" stage ".json", stage)

#define GRIDMESH_DEBUG_EXPORT_SVG(gm, stage) \
    GridMeshDebug::export_svg_visualization(gm, "gridmesh_debug_" stage ".svg")

#define GRIDMESH_DEBUG_EXPORT_CELL(gm, x, y, stage) \
    GridMeshDebug::export_cell_state(gm, x, y, "gridmesh_cell_" stage ".json")

#define GRIDMESH_DEBUG_VERIFY(gm) \
    do { \
        std::vector<std::string> errors; \
        if (!GridMeshDebug::verify_gridmesh_integrity(gm, errors)) { \
            printf("GridMesh integrity check failed:\n"); \
            for (const auto &err : errors) { \
                printf("  - %s\n", err.c_str()); \
            } \
        } \
    } while(0)

#else

#define GRIDMESH_DEBUG_EXPORT_STATE(gm, stage) ((void)0)
#define GRIDMESH_DEBUG_EXPORT_SVG(gm, stage) ((void)0)
#define GRIDMESH_DEBUG_EXPORT_CELL(gm, x, y, stage) ((void)0)
#define GRIDMESH_DEBUG_VERIFY(gm) ((void)0)

#endif

// ============================================================================
// 统计信息收集
// ============================================================================

struct GridMeshStats {
    int total_verts;
    int total_polys;
    int total_cells;
    int intersection_verts;
    int interior_verts;
    int exterior_verts;
    int pristine_cells;
    int modified_cells;
    int empty_cells;

    // 拓扑问题
    int broken_links;  // prev/next链接断裂
    int orphan_verts;  // 没有连接到任何多边形的顶点
    int duplicate_coords;  // 坐标重复的顶点
    int non_cyclic_polys;  // 非循环多边形（应该是循环的）

    void print() const;
    std::string to_json() const;
};

/**
 * 收集GridMesh的统计信息
 */
GridMeshStats collect_stats(GridMesh *gm);

// ============================================================================
// 可视化辅助类
// ============================================================================

/**
 * SVG生成器
 * 用于创建GridMesh的可视化
 */
class SVGGenerator {
public:
    SVGGenerator(double width, double height);
    ~SVGGenerator();

    void set_viewport(double min_x, double min_y, double max_x, double max_y);

    // 绘制基本形状
    void draw_line(double x1, double y1, double x2, double y2,
                   const char *color = "black", double width = 1.0);
    void draw_circle(double x, double y, double radius,
                     const char *fill = "none", const char *stroke = "black");
    void draw_polygon(const std::vector<std::pair<double, double>> &points,
                      const char *fill = "none", const char *stroke = "black");
    void draw_text(double x, double y, const char *text,
                   const char *color = "black", double size = 12.0);

    // 绘制GridMesh元素
    void draw_grid(GridMesh *gm);
    void draw_poly(GridMesh *gm, int poly_idx, const char *color = "blue");
    void draw_vert(GridMesh *gm, int vert_idx, const char *color = "red");
    void draw_intersection(GridMesh *gm, int vert_idx);
    void draw_cell_label(GridMesh *gm, int cell_x, int cell_y);

    // 保存到文件
    void save(const char *filename);

private:
    std::string svg_content;
    double view_min_x, view_min_y, view_max_x, view_max_y;
    double canvas_width, canvas_height;

    // 坐标转换
    std::pair<double, double> world_to_svg(double x, double y);
};

// ============================================================================
// Python导出格式
// ============================================================================

/**
 * Python字典生成器
 * 生成可以被Python eval()的字典字符串
 */
class PythonDictGenerator {
public:
    PythonDictGenerator();

    void add_int(const char *key, int value);
    void add_float(const char *key, double value);
    void add_bool(const char *key, bool value);
    void add_string(const char *key, const char *value);
    void add_list_start(const char *key);
    void add_list_end();
    void add_dict_start(const char *key);
    void add_dict_end();

    std::string get_string() const;
    void save(const char *filename);

private:
    std::string content;
    int indent_level;
    bool need_comma;

    void add_indent();
};

// ============================================================================
// 交互式调试会话
// ============================================================================

/**
 * 调试会话管理器
 * 记录算法执行的每一步，可以回放
 */
class DebugSession {
public:
    DebugSession(const char *session_name);
    ~DebugSession();

    // 记录状态快照
    void snapshot(GridMesh *gm, const char *stage_name);

    // 记录事件
    void log_event(const char *event_type, const char *description);
    void log_intersection(int vert_idx, double x, double y);
    void log_label(int vert_idx, bool is_interior, bool is_entry);
    void log_trace_step(int from_vert, int to_vert, const char *reason);

    // 保存会话
    void save(const char *directory);

    // 生成HTML报告
    void generate_html_report(const char *filename);

private:
    std::string session_name;
    std::vector<std::string> snapshots;
    std::vector<std::string> events;
    int snapshot_counter;
};

} // namespace GridMeshDebug

#endif // __GRIDMESH_DEBUG_EXPORT_H__
