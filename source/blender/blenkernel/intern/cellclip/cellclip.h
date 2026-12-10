#ifndef CELLCLIP_CELLCLIP_H
#define CELLCLIP_CELLCLIP_H

#include "clipper2/clipper.h"

#include <vector>

namespace cellclip {

enum class Op {
    Intersect,
    Difference
};

// 外框 llx/lly/urx/ury 按 nx、ny 等分。格子 (i,j) 的矩形是
// [llx+i*dx, lly+j*dy] 到 [llx+(i+1)*dx, lly+(j+1)*dy]，
// dx=(urx-llx)/nx，dy=(ury-lly)/ny，放在 cells[j*nx+i]。
struct Grid {
    double llx = 0;
    double lly = 0;
    double urx = 0;
    double ury = 0;
    int nx = 0;
    int ny = 0;

    // 每个格子的结果是一组环，不是一条环。
    std::vector<Clipper2Lib::PathsD> cells;

    Grid() = default;
    Grid(double llx, double lly, double urx, double ury, int nx, int ny);

    void init_rects();

private:
    bool rects_inited = false;
};

// 下一次运算读这组环。
void apply(Grid& grid, Op op, const Clipper2Lib::PathD& polygon);

}

#endif
