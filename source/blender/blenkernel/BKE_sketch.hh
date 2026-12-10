/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 */

#include "BLI_vector.hh"

#include "DNA_ID.h"
#include "DNA_listBase.h"
#include "DNA_sketch_types.h"

namespace blender {

struct Nurb;

struct SketchSolveResult {
  int iterations = 0;
  int dof = 0;
  int equations = 0;
  double max_residual = 0.0;
  bool converged = false;
  int rank = 0;
  int redundant_num = 0;
  int conflict_num = 0;
  int redundant[16] = {};
  int conflict[16] = {};
};

/**
 * Whether #SketchConstraint._pad of \a c names an entity (the mirror line of a symmetry, the
 * center of a point rotation, the step line of a point translation), so it is renumbered and
 * removed with the entities.
 */
inline bool BKE_sketch_constraint_pad_entity(const ::SketchConstraint &c)
{
  return c.type == SKETCH_CONS_SYMMETRIC || c.type == SKETCH_CONS_POINT_ROTATE ||
         c.type == SKETCH_CONS_POINT_TRANSLATE;
}

::Sketch *BKE_sketch_new();
void BKE_sketch_free(::Sketch *sk);
bool BKE_sketch_id_has(const ID *id);

bool BKE_sketch_build_rectangle(::Sketch *sk, float width, float height, int arc_resolution);
bool BKE_sketch_build_circle(::Sketch *sk, float radius, int arc_resolution);
bool BKE_sketch_build_slot(::Sketch *sk,
                           float width,
                           float radius,
                           int arc_resolution,
                           const char **r_err);

/**
 * Replace the sketch geometry from a text definition.
 * See #CURVE_OT_sketch_add for the command language.
 * Keeps #Sketch.basis.
 */
bool BKE_sketch_parse(::Sketch *sk, const char *text, int arc_resolution, const char **r_err);

bool BKE_sketch_solve(::Sketch *sk, SketchSolveResult *result, const char **r_err);

/**
 * #BKE_sketch_solve where point i moves at the cost of 1 / \a point_weight[i]^2 per unit in the
 * minimum-change step (\a weights_num of them; the rest weigh 1): a small weight keeps a dragged
 * point near where it was put, and the rest follow.
 */
bool BKE_sketch_solve_weighted(::Sketch *sk,
                               SketchSolveResult *result,
                               const char **r_err,
                               const double *point_weight,
                               int weights_num);

/**
 * Which points and entities can still move. Does not change coordinates.
 * A byte is 1 when that point or entity is under-constrained.
 * Fixed points stay 0. Buffers are filled up to the sketch size.
 */
void BKE_sketch_measure_freedom(::Sketch *sk,
                                char *r_point_free,
                                int point_free_len,
                                char *r_entity_free,
                                int entity_free_len);

/**
 * Append the curves of the sketch to `nurbs`: one exact NURBS for each chain of curves joined end
 * to end (rational cubic Bezier spans), a circle, an ellipse or a lone curve as it is.
 * Construction geometry is left out. Each curve has the chain number in `charidx`.
 * \return The number of curves, or -1 on failure.
 */
int BKE_sketch_append_nurbs(const ::Sketch *sk,
                            ListBaseT<Nurb> *nurbs,
                            short resolu,
                            const char **r_err);

/** One curve of a chain as #BKE_sketch_append_nurbs writes it. */
struct SketchChainItem {
  int entity = -1;
  /** Written from its end to its start. */
  bool flip = false;
};

struct SketchChain {
  /** From the curve the written chain starts with, the way it runs. */
  Vector<SketchChainItem> items;
  bool closed = false;
  /** Runs against its lowest-numbered curve (#SKETCH_ENT_REVERSED on that curve). */
  bool reversed = false;
};

/**
 * The chains #BKE_sketch_append_nurbs writes, in its order: chain c is written with `charidx`
 * c + 1. With \a r_nurbs, the curves are appended to it as well (at resolution \a resolu).
 */
void BKE_sketch_chains(const ::Sketch *sk,
                       Vector<SketchChain> &r_chains,
                       ListBaseT<Nurb> *r_nurbs = nullptr,
                       short resolu = 12);

/**
 * One NURBS curve for \a pieces joined end to end, in order and each running into the next:
 * rational cubic Bezier spans with Bezier knots, so lines, arcs and cubic curves keep their
 * exact shapes. Display resolution as sketch curves get. \return Null when a piece is above
 * cubic or cyclic.
 */
Nurb *BKE_nurb_chain_cubic(const ListBaseT<Nurb> &pieces, short resolu);

/**
 * One piece of a closed sketch region.
 * Lines use 0..1. Circles and arcs use radians. The span runs from #t0 to #t1,
 * so a clockwise piece has #t1 < #t0. A full circle is 0 .. 2π.
 */
struct SketchRegionSpan {
  int entity = -1;
  float t0 = 0.0f;
  float t1 = 0.0f;
};

/**
 * Bounded faces of the sketch, traced after curves are split where they cross, touch, or are
 * tangent. A lone circle is one region. A closed shape inside another is a hole of the region
 * around it and also a region of its own. Not stored in DNA.
 */
struct SketchRegions {
  int region_num = 0;
  /**
   * #region_num + 1. Loops of region i are `[region_loops[i], region_loops[i + 1])`. The first
   * is the outer boundary and runs counter-clockwise, the others are holes and run clockwise.
   */
  int *region_loops = nullptr;
  int loop_num = 0;
  /** #loop_num + 1. Spans of loop l are `[loop_spans[l], loop_spans[l + 1])`, in order. */
  int *loop_spans = nullptr;
  SketchRegionSpan *spans = nullptr;
  /**
   * One matrix per region. Its XY is that region's plane and its Z the plane normal, in sketch
   * coordinates. Identity when the region lies on the current sketch plane. Not stored in DNA.
   */
  float (*region_basis)[4][4] = nullptr;
};

SketchRegions *BKE_sketch_regions_new(const ::Sketch *sk);
/**
 * One region for every planar closed loop, each on the plane it lies in. Curves that leave a
 * plane stay out of it. The current sketch plane's regions come first.
 */
SketchRegions *BKE_sketch_regions_planar(const ::Sketch *sk);
void BKE_sketch_regions_free(SketchRegions *regions);
/** Sketch-local plane of `region`. Identity when `regions` has no basis stored. */
void BKE_sketch_region_basis(const SketchRegions *regions, int region, float r_mat[4][4]);
/** True when `region` lies on the current sketch plane (height 0, the sketch normal). */
bool BKE_sketch_region_on_sketch_plane(const SketchRegions *regions, int region);
/** True when `a` and `b` are the same plane, within the sketch's region tolerance. */
bool BKE_sketch_region_same_plane(const SketchRegions *regions, int a, int b);
/** Inside the outer loop of `region` and outside all of its holes. */
bool BKE_sketch_region_contains(const ::Sketch *sk,
                                const SketchRegions *regions,
                                int region,
                                float x,
                                float y);
/** The region at `x, y` on the current sketch plane (height 0), or -1. */
int BKE_sketch_region_at(const ::Sketch *sk, const SketchRegions *regions, float x, float y);
/** The region that contains the sketch-local point, or -1. A point off a region's plane misses it. */
int BKE_sketch_region_at_3d(const ::Sketch *sk,
                            const SketchRegions *regions,
                            float x,
                            float y,
                            float z);
/** Area of the outer loop less the holes. */
float BKE_sketch_region_area(const ::Sketch *sk, const SketchRegions *regions, int region);
/** A point well inside `region`, away from its loops. */
bool BKE_sketch_region_inside_point(const ::Sketch *sk,
                                    const SketchRegions *regions,
                                    int region,
                                    float r_xy[2]);
/** Sketch-plane samples of one loop. Returns the count written. */
int BKE_sketch_region_loop_sample(const ::Sketch *sk,
                                  const SketchRegions *regions,
                                  int loop,
                                  float (*xy)[2],
                                  int capacity);
/**
 * Sample a loop without discarding source joints. `r_xy` contains sketch-plane x/y pairs;
 * `r_span_starts` contains one sample index per source span, in loop order. Curved spans
 * contribute interior samples, but those samples are not additional topological edges.
 */
bool BKE_sketch_region_loop_sample_spans(const ::Sketch *sk,
                                         const SketchRegions *regions,
                                         int loop,
                                         Vector<float> &r_xy,
                                         Vector<int> &r_span_starts);
/** Samples of the outer loop of `region`. Returns the count written. */
int BKE_sketch_region_sample(const ::Sketch *sk,
                             const SketchRegions *regions,
                             int region,
                             float (*xy)[2],
                             int capacity);
/**
 * The faces covered by the regions in `picked`, with the curves between two picked regions
 * removed. Each face is one region of the result, with its holes. Spans keep the entities and
 * parameters of `regions`, so they still name the sketch curves.
 */
SketchRegions *BKE_sketch_regions_merge(const ::Sketch *sk,
                                        const SketchRegions *regions,
                                        const int *picked,
                                        int picked_num);

/**
 * Picked regions are stored as points inside them, so the pick follows the region when the
 * sketch is edited and its regions are traced again. #Sketch.region_picks holds the points.
 */
enum eSketchPickMode {
  SKETCH_PICK_SET = 0,
  SKETCH_PICK_ADD = 1,
  SKETCH_PICK_TOGGLE = 2,
  SKETCH_PICK_REMOVE = 3,
};
/** Change the picks by `region`. A negative region with #SKETCH_PICK_SET clears them. */
void BKE_sketch_region_pick(::Sketch *sk, const SketchRegions *regions, int region, int mode);
/** The picked regions, each once, in pick order. Picks outside all regions are skipped. */
int BKE_sketch_region_picked(const ::Sketch *sk,
                             const SketchRegions *regions,
                             int *r_regions,
                             int capacity);
bool BKE_sketch_region_is_picked(const ::Sketch *sk, const SketchRegions *regions, int region);
/** Drop picks that no longer fall in a region, and repeated picks of one region. */
void BKE_sketch_region_picks_clean(::Sketch *sk, const SketchRegions *regions);

/** Exact curve for one span, in the sketch basis. Not a sampled polyline. */
Nurb *BKE_sketch_region_span_nurb(const ::Sketch *sk, const SketchRegionSpan *span, short resolu);

/**
 * Up to \a max_uids #SketchEntity.uid of the curves of chain \a chain (the curves written with
 * `charidx` \a chain + 1 by #BKE_sketch_append_nurbs), smallest first. \return How many.
 */
int BKE_sketch_chain_uids(const ::Sketch *sk, int chain, int *r_uids, int max_uids);
/**
 * Entity uids of `chain` in profile order, one per segment. A segment whose entity has no uid yet
 * is written as 0. Returns how many were written, or 0 when the chain does not exist.
 */
int BKE_sketch_chain_entity_uids(const ::Sketch *sk, int chain, int *r_uids, int max_uids);
/**
 * The chain holding most of the curves \a uids, preferring the one that holds the first on a tie.
 * \return Its index, or -1 when no chain holds any of them.
 */
int BKE_sketch_find_chain(const ::Sketch *sk, const int *uids, int uids_num);

/** Store the sketch on `id` system properties so it survives save. */
bool BKE_sketch_write_id(ID *id, const ::Sketch *sk);
::Sketch *BKE_sketch_read_id(const ID *id, const char **r_err);
/** Read a sketch from a copy of the group #BKE_sketch_write_id stores, such as an undo state. */
::Sketch *BKE_sketch_read_group(const IDProperty *group, const char **r_err);

/** Solver, preset, script, curve, and ID-property checks. */
bool BKE_sketch_selftest(char *err, size_t err_len);

/**
 * The B-spline basis of a sketch spline at \a t in [0, 1]: \a n control points of \a order,
 * clamped, with uniform inner knots, the knots #BKE_nurb_knot_calc_u makes for an end-point NURBS.
 * Fills \a r_basis[0 .. n - 1] and returns false for an invalid spline.
 */
inline bool BKE_sketch_spline_basis(int n, int order, double t, double *r_basis)
{
  if (n < 2 || order < 2 || order > n) {
    return false;
  }
  const int nk = n + order;
  double knots[64 + 8];
  if (nk > 64 + 8) {
    return false;
  }
  for (int i = 0; i < nk; i++) {
    knots[i] = (i < order) ? 0.0 : (i < n) ? double(i - order + 1) : double(n - order + 1);
  }
  const double span_end = double(n - order + 1);
  double u = t * span_end;
  u = (u < 0.0) ? 0.0 : (u > span_end) ? span_end : u;
  /* The span holding u; the last one for the very end. */
  int span = order - 1;
  while (span < n - 1 && u >= knots[span + 1]) {
    span++;
  }
  double tmp[8] = {};
  if (order > 8) {
    return false;
  }
  for (int i = 0; i < n; i++) {
    r_basis[i] = 0.0;
  }
  /* Cox-de Boor for the order nonzero functions of the span. */
  tmp[0] = 1.0;
  for (int d = 1; d < order; d++) {
    double saved = 0.0;
    for (int r = 0; r < d; r++) {
      const double left = knots[span + 1 + r] - u;
      const double right = u - knots[span + 1 - d + r];
      const double den = knots[span + 1 + r] - knots[span + 1 - d + r];
      const double tmpv = (den > 0.0) ? tmp[r] / den : 0.0;
      tmp[r] = saved + left * tmpv;
      saved = right * tmpv;
    }
    tmp[d] = saved;
  }
  for (int r = 0; r < order; r++) {
    r_basis[span - order + 1 + r] = tmp[r];
  }
  return true;
}

}  // namespace blender
