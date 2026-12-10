#include "cellclip.h"

#include <utility>

namespace cellclip {

Grid::Grid(double llx_, double lly_, double urx_, double ury_, int nx_, int ny_)
    : llx(llx_), lly(lly_), urx(urx_), ury(ury_), nx(nx_), ny(ny_) {
    init_rects();
}

void Grid::init_rects() {
    if (rects_inited || nx <= 0 || ny <= 0) {
        return;
    }

    const double dx = (urx - llx) / static_cast<double>(nx);
    const double dy = (ury - lly) / static_cast<double>(ny);
    cells.assign(static_cast<size_t>(nx) * static_cast<size_t>(ny), Clipper2Lib::PathsD{});

    for (int j = 0; j < ny; ++j) {
        for (int i = 0; i < nx; ++i) {
            const double x0 = llx + static_cast<double>(i) * dx;
            const double y0 = lly + static_cast<double>(j) * dy;
            const double x1 = llx + static_cast<double>(i + 1) * dx;
            const double y1 = lly + static_cast<double>(j + 1) * dy;

            Clipper2Lib::PathD rect;
            rect.push_back(Clipper2Lib::PointD(x0, y0));
            rect.push_back(Clipper2Lib::PointD(x1, y0));
            rect.push_back(Clipper2Lib::PointD(x1, y1));
            rect.push_back(Clipper2Lib::PointD(x0, y1));
            cells[static_cast<size_t>(j) * static_cast<size_t>(nx) + static_cast<size_t>(i)].push_back(std::move(rect));
        }
    }

    rects_inited = true;
}

void apply(Grid& grid, Op op, const Clipper2Lib::PathD& polygon) {
    const Clipper2Lib::PathsD clip{polygon};
    for (Clipper2Lib::PathsD& rings : grid.cells) {
        if (rings.empty()) {
            continue;
        }

        Clipper2Lib::PathsD solution;
        if (op == Op::Intersect) {
            solution = Clipper2Lib::Intersect(rings, clip, Clipper2Lib::FillRule::EvenOdd, 8);
        } else {
            solution = Clipper2Lib::Difference(rings, clip, Clipper2Lib::FillRule::EvenOdd, 8);
        }
        rings = std::move(solution);
    }
}

}
