/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 */

#include <optional>
#include <variant>

#include "BLI_array.hh"
#include "BLI_bounds_types.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_sys_types.hh"

#include "DNA_curve_types.h"
#include "DNA_listBase.h"

struct GridMesh;

namespace blender {

struct BezTriple;
struct BevList;
struct BMesh;
struct BPoint;
struct Curve;
struct Depsgraph;
struct DispList;
struct GHash;
struct ListBase;
struct Main;
struct MDeformVert;
struct Nurb;
struct NurbTrim;
struct CurveOnSurf;
struct CurveSheetCurve;
struct CurveHistStep;
struct Object;
struct rctf;
struct TextBox;

enum ObjectType : short;

using eBezTriple_Flag__Alias = int;

struct CurveCache {
  ListBaseT<DispList> disp;
  ListBaseT<BevList> bev;
  ListBaseT<Nurb> deformed_nurbs;
  /* This array contains the accumulative length of the curve segments.
   * So you can see this as a "total distance traveled" along the curve.
   * The first entry is the length between point 0 and 1 while the last is the
   * total length of the curve.
   *
   * Used by #BKE_where_on_path. */
  const float *anim_path_accum_length;
};

/* Definitions needed for shape keys */
struct CVKeyIndex {
  std::variant<BezTriple, BPoint> orig_cv;
  int key_index = 0;
  int nu_index = 0;
  int pt_index = 0;
  int vertex_index = 0;
  bool switched = false;
};

enum eNurbHandleTest_Mode {
  /** Read the selection from each handle. */
  NURB_HANDLE_TEST_EACH = 1,
  /**
   * When the knot (center point) is selected treat the handles as selected too.
   * Otherwise use the same behavior as #NURB_HANDLE_TEST_EACH.
   */
  NURB_HANDLE_TEST_KNOT_OR_EACH = 2,
  /**
   * When the knot is selected, treat all handles as selected, otherwise none.
   * \note Typically used when handles are hidden.
   */
  NURB_HANDLE_TEST_KNOT_ONLY = 3,
};

#define NURBS_MAX_ORDER 10

#define KNOTSU(nu) \
  ((nu)->orderu + (nu)->pntsu + (((nu)->flagu & CU_NURB_CYCLIC) ? ((nu)->orderu - 1) : 0))
#define KNOTSV(nu) \
  ((nu)->orderv + (nu)->pntsv + (((nu)->flagv & CU_NURB_CYCLIC) ? ((nu)->orderv - 1) : 0))

/* Non cyclic nurbs have 1 less segment */
#define SEGMENTSU(nu) (((nu)->flagu & CU_NURB_CYCLIC) ? (nu)->pntsu : (nu)->pntsu - 1)
#define SEGMENTSV(nu) (((nu)->flagv & CU_NURB_CYCLIC) ? (nu)->pntsv : (nu)->pntsv - 1)

#define CU_DO_RADIUS(cu, nu) \
  ((((cu)->flag & (CU_PATH_RADIUS | CU_3D)) || (cu)->bevobj || (cu)->extrude != 0.0f || \
    (cu)->bevel_radius != 0.0f) ? \
       1 : \
       0)

#define CU_IS_2D(cu) (((cu)->flag & CU_3D) == 0)

/* not 3d and not unfilled */
#define CU_DO_2DFILL(cu) (CU_IS_2D(cu) && (((cu)->flag & (CU_FRONT | CU_BACK)) != 0))

/* ** Curve ** */
/**
 * Frees edit-curve entirely.
 */
void BKE_curve_editfont_free(Curve *cu);
void BKE_curve_init(Curve *cu, ObjectType curve_type);
Curve *BKE_curve_add(Main *bmain, const char *name, ObjectType type);
void BKE_curve_type_test(Object *ob, bool dimension_update);
void BKE_curve_dimension_update(Curve *cu);

void BKE_curve_texspace_calc(Curve *cu);
void BKE_curve_texspace_ensure(Curve *cu);

/* Basic vertex data functions. */

std::optional<Bounds<float3>> BKE_curve_minmax(const Curve *cu, bool use_radius);
bool BKE_curve_center_median(Curve *cu, float cent[3]);
void BKE_curve_transform_ex(
    Curve *cu, const float mat[4][4], bool do_keys, bool do_props, float unit_scale);
void BKE_curve_transform(Curve *cu, const float mat[4][4], bool do_keys, bool do_props);
void BKE_curve_translate(Curve *cu, const float offset[3], bool do_keys);
void BKE_curve_material_index_remove(Curve *cu, int index);
bool BKE_curve_material_index_used(const Curve *cu, int index);
void BKE_curve_material_index_clear(Curve *cu);
bool BKE_curve_material_index_validate(Curve *cu);
void BKE_curve_material_remap(Curve *cu, const unsigned int *remap, unsigned int remap_len);

void BKE_curve_smooth_flag_set(Curve *cu, bool use_smooth);

/**
 * \return edit-nurbs or normal nurbs list.
 */
ListBaseT<Nurb> *BKE_curve_nurbs_get(Curve *cu);
const ListBaseT<Nurb> *BKE_curve_nurbs_get_for_read(const Curve *cu);

int BKE_curve_nurb_vert_index_get(const Nurb *nu, const void *vert);
void BKE_curve_nurb_active_set(Curve *cu, const Nurb *nu);
Nurb *BKE_curve_nurb_active_get(Curve *cu);
/**
 * Get active vert for curve.
 */
void *BKE_curve_vert_active_get(Curve *cu);
/**
 * Set active nurb and active vert for curve.
 */
void BKE_curve_nurb_vert_active_set(Curve *cu, const Nurb *nu, const void *vert);
/**
 * Get points to the active nurb and active vert for curve.
 */
bool BKE_curve_nurb_vert_active_get(Curve *cu, Nurb **r_nu, void **r_vert);
void BKE_curve_nurb_vert_active_validate(Curve *cu);

Array<float3> BKE_curve_nurbs_vert_coords_alloc(const ListBaseT<Nurb> *lb);
void BKE_curve_nurbs_vert_coords_get(const ListBaseT<Nurb> *lb, MutableSpan<float3> vert_coords);

void BKE_curve_nurbs_vert_coords_apply_with_mat4(ListBaseT<Nurb> *lb,
                                                 const Span<float3>,
                                                 const float4x4 &transform,
                                                 bool constrain_2d);

void BKE_curve_nurbs_vert_coords_apply(ListBaseT<Nurb> *lb,
                                       const Span<float3> vert_coords,
                                       bool constrain_2d);

Array<float3> BKE_curve_nurbs_key_vert_coords_alloc(const ListBaseT<Nurb> *lb, const float *key);
void BKE_curve_nurbs_key_vert_tilts_apply(ListBaseT<Nurb> *lb, const float *key);

void BKE_curve_editNurb_keyIndex_delCV(CVKeyIndexMap *keyindex, const void *cv);
void BKE_curve_editNurb_keyIndex_free(CVKeyIndexMap **keyindex);
void BKE_curve_editNurb_free(Curve *cu);
/**
 * Get list of nurbs from edit-nurbs structure.
 */
ListBaseT<Nurb> *BKE_curve_editNurbs_get(Curve *cu);
const ListBaseT<Nurb> *BKE_curve_editNurbs_get_for_read(const Curve *cu);

void BKE_curve_bevelList_free(ListBaseT<BevList> *bev);
void BKE_curve_bevelList_make(Object *ob, const ListBaseT<Nurb> *nurbs, bool for_render);
ListBaseT<DispList> BKE_curve_bevel_make(const Curve *curve);

/**
 * Forward differencing method for bezier curve.
 */
void BKE_curve_forward_diff_bezier(
    float q0, float q1, float q2, float q3, float *p, int it, int stride);
/**
 * Forward differencing method for first derivative of cubic bezier curve.
 */
void BKE_curve_forward_diff_tangent_bezier(
    float q0, float q1, float q2, float q3, float *p, int it, int stride);

void BKE_curve_rect_from_textbox(const Curve *cu, const TextBox *tb, rctf *r_rect);

/**
 * This function is almost the same as #BKE_fcurve_correct_bezpart,
 * but doesn't allow as large a tangent.
 */
void BKE_curve_correct_bezpart(const float v1[2], float v2[2], float v3[2], const float v4[2]);

/* ** Nurbs ** */

bool BKE_nurbList_index_get_co(ListBaseT<Nurb> *nurb, int index, float r_co[3]);

int BKE_nurbList_verts_count(const ListBaseT<Nurb> *nurb);
int BKE_nurbList_verts_count_without_handles(const ListBaseT<Nurb> *nurb);

void BKE_nurbList_free(ListBaseT<Nurb> *lb);
void BKE_nurbList_duplicate(ListBaseT<Nurb> *lb1, const ListBaseT<Nurb> *lb2);
/**
 * \param code:
 * - 1 (#HD_AUTO): set auto-handle.
 * - 2 (#HD_VECT): set vector-handle.
 * - 3 (#HD_ALIGN) it toggle, vector-handles become #HD_FREE.
 *
 * - 5: Set align, like 3 but no toggle.
 * - 6: Clear align (setting #HD_FREE), like 3 but no toggle.
 */
void BKE_nurbList_handles_set(ListBaseT<Nurb> *editnurb,
                              eNurbHandleTest_Mode handle_mode,
                              eBezTriple_Handle code);
void BKE_nurbList_handles_recalculate(ListBaseT<Nurb> *editnurb,
                                      bool calc_length,
                                      eBezTriple_Flag flag);

void BKE_nurbList_handles_autocalc(ListBaseT<Nurb> *editnurb, eBezTriple_Flag flag);
void BKE_nurbList_flag_set(ListBaseT<Nurb> *editnurb, eBezTriple_Flag flag, bool set);
void BKE_nurbTrim_free(NurbTrim *nt);
NurbTrim *BKE_nurbTrim_duplicate(NurbTrim *nt);
int BKE_nurbTrim_tess(NurbTrim *nt, float (**uv)[2]); /* Returns: # verts in uv */
void BKE_nurbTrim_update_data(NurbTrim *nt);
/** Split sheet display exteriors crossing a periodic seam into polygons in the UV chart. */
void BKE_nurb_clip_periodic_sheet_exteriors(Nurb *nu);

void BKE_curve_on_surf_free(CurveOnSurf *cos);
/** Free one #CurveSheetCurve and its sample arrays. The caller unlinks it. */
void BKE_curve_sheet_curve_free(CurveSheetCurve *curve);
/**
 * Swap the surfaces, the curves on them and the sheet topology of two curves, so an edit can
 * be undone from a copy made with #BKE_id_copy_ex before it: swap them back and free the copy.
 * Edit data, materials and the draw cache stay where they are.
 */
void BKE_curve_sheet_swap(Curve *a, Curve *b);
/**
 * Give every sheet face a carrier and an orientation, and every sheet vertex its exact
 * position, where the file predates them: an UNKNOWN carrier per surface, the sense from
 * #CU_NURB_FACE_REVERSED, `p` from `co`. Fields already set stay. Nothing is sampled.
 */
void BKE_curve_sheet_fill_types(Curve *cu);
/** Free every sheet list of `cu`: faces, loops, edges, vertices and edge curves. */
void BKE_curve_sheet_clear(Curve *cu);
void BKE_curve_hist_step_free(CurveHistStep *step);
/** Replace the UV NURBS on \a cos with one polyline. XY are normalized surface parameters. */
bool BKE_curve_on_surf_set_points(
    CurveOnSurf *cos, const float *uv_xy, int count, bool cyclic, short resolu);
/** Sample the UV curve. \a r_xy is a flat array of \a count pairs. Caller frees it. */
int BKE_curve_on_surf_sample_uv(const CurveOnSurf *cos, float **r_xy);
/**
 * Fill #CurveOnSurf.disp_co by mapping each UV sample through #BKE_nurb_eval_surface.
 * The cache is runtime only.
 */
void BKE_curve_on_surf_eval_display(const Nurb *host_nu, CurveOnSurf *cos);
/**
 * Set \a flag for every point that already has \a from_flag set.
 */
bool BKE_nurbList_flag_set_from_flag(ListBaseT<Nurb> *editnurb,
                                     eBezTriple_Flag from_flag,
                                     eBezTriple_Flag flag);

void BKE_nurb_free(Nurb *nu);
Nurb *BKE_nurb_duplicate(const Nurb *nu);
/**
 * Copy the nurb but allow for different number of points (to be copied after this).
 */
Nurb *BKE_nurb_copy(Nurb *src, int pntsu, int pntsv);

void BKE_nurb_project_2d(Nurb *nu);
void BKE_nurb_ensure2D(Nurb *nu);
float BKE_nurb_calc_length(const Nurb *nu, int resolution);
void BKE_nurbs_domain(Nurb *nu, float *umin, float *umax, float *vmin, float *vmax);
void BKE_nurbs_uvbounds(Nurb *nu, float *umin, float *umax, float *vmin, float *vmax);
void BKE_nurbs_printknots(Nurb *nu);

/**
 * \param coord_array: has to be `(3 * 4 * resolu * resolv)` in size, and zero-ed.
 */
void BKE_nurb_makeFaces(const Nurb *nu, float *coord_array, int rowstride, int resolu, int resolv);
/**
 * \param coord_array: Has to be `(3 * 4 * pntsu * resolu)` in size and zero-ed
 * \param tilt_array: set when non-NULL
 * \param radius_array: set when non-NULL
 */
/**
 * First parameter of #BKE_nurb_makeCurve.
 * Degree-1 curves start on a knot. Higher-order curves use #CU_TESS_MIDPOINT
 * only when `tess_mode` asks for the half-step shift.
 */
float BKE_nurb_sample_u0(const Nurb *nu, float ustart, float ustep, int tess_mode);

void BKE_nurb_makeCurve(const Nurb *nu,
                        float *coord_array,
                        float *tilt_array,
                        float *radius_array,
                        float *weight_array,
                        int resolu,
                        int stride,
                        int tess_mode = CU_TESS_AUTO);
::GridMesh *BKE_nurb_compute_trimmed_GridMesh(Nurb *nu);
void BKE_nurb_compute_trimmed_UV_mesh(Nurb *nu);
void BKE_nurbs_cached_UV_mesh_clear(Nurb *nu, bool free_mem);
void BKE_nurb_make_displist(Nurb *nurb, DispList *dl);
void BKE_surf_to_mesh(Object *surf);

/**
 * Calculate the length for arrays filled in by #BKE_curve_calc_coords_axis.
 */
unsigned int BKE_curve_calc_coords_axis_len(unsigned int bezt_array_len,
                                            unsigned int resolu,
                                            bool is_cyclic,
                                            bool use_cyclic_duplicate_endpoint);
/**
 * Calculate an array for the entire curve (cyclic or non-cyclic).
 * \note Call for each axis.
 *
 * \param use_cyclic_duplicate_endpoint: Duplicate values at the beginning & end of the array.
 */
void BKE_curve_calc_coords_axis(const BezTriple *bezt_array,
                                unsigned int bezt_array_len,
                                unsigned int resolu,
                                bool is_cyclic,
                                bool use_cyclic_duplicate_endpoint,
                                /* Array parameters. */
                                unsigned int axis,
                                unsigned int stride,
                                float *r_points);
void BKE_nurb_knot_alloc_u(Nurb *nu);
void BKE_nurb_knot_calc_u(Nurb *nu);
void BKE_nurb_knot_calc_v(Nurb *nu);

/* nurb checks if they can be drawn, also clamp order func */
bool BKE_nurb_check_valid_u(const Nurb *nu);
bool BKE_nurb_check_valid_v(const Nurb *nu);
bool BKE_nurb_check_valid_uv(const Nurb *nu);
bool BKE_nurb_valid_message(
    int pnts, short order, short flag, short type, bool is_surf, int dir, MutableCStr message_dst);

bool BKE_nurb_order_clamp_u(Nurb *nu);
bool BKE_nurb_order_clamp_v(Nurb *nu);

void BKE_nurb_direction_switch(Nurb *nu);
/**
 * \note caller must ensure active vertex remains valid.
 */
bool BKE_nurb_type_convert(Nurb *nu, eNurbType type, bool use_handles, const char **r_err_msg);

/**
 * Be sure to call #BKE_nurb_knot_calc_u / #BKE_nurb_knot_calc_v after this.
 */
void BKE_nurb_points_add(Nurb *nu, int number);
void BKE_nurb_bezierPoints_add(Nurb *nu, int number);

int BKE_nurb_index_from_uv(Nurb *nu, int u, int v);
void BKE_nurb_index_to_uv(Nurb *nu, int index, int *r_u, int *r_v);

BezTriple *BKE_nurb_bezt_get_next(Nurb *nu, BezTriple *bezt);
BezTriple *BKE_nurb_bezt_get_prev(Nurb *nu, BezTriple *bezt);
BPoint *BKE_nurb_bpoint_get_next(Nurb *nu, BPoint *bp);
BPoint *BKE_nurb_bpoint_get_prev(Nurb *nu, BPoint *bp);

void BKE_nurb_bezt_calc_normal(Nurb *nu, BezTriple *bezt, float r_normal[3]);
void BKE_nurb_bezt_calc_plane(Nurb *nu, BezTriple *bezt, float r_plane[3]);

void BKE_nurb_bpoint_calc_normal(Nurb *nu, BPoint *bp, float r_normal[3]);
void BKE_nurb_bpoint_calc_plane(Nurb *nu, BPoint *bp, float r_plane[3]);

/**
 * Recalculate the handles of a nurb bezier-triple. Acts based on handle selection with `SELECT`
 * flag. To use a different flag, use #BKE_nurb_handle_calc_ex().
 */
void BKE_nurb_handle_calc(
    BezTriple *bezt, BezTriple *prev, BezTriple *next, bool is_fcurve, char smoothing);
/**
 * Variant of #BKE_nurb_handle_calc() that allows calculating based on a different select flag.
 *
 * \param handle_sel_flag: The flag (bezt.f1/2/3) value to use to determine selection.
 * Usually #SELECT, but may want to use a different one at times
 * (if caller does not operate on selection).
 */
void BKE_nurb_handle_calc_ex(BezTriple *bezt,
                             BezTriple *prev,
                             BezTriple *next,
                             eBezTriple_Flag__Alias handle_sel_flag,
                             bool is_fcurve,
                             char smoothing);
/**
 * Similar to #BKE_nurb_handle_calc but for curves and figures out the previous and next for us.
 */
void BKE_nurb_handle_calc_simple(Nurb *nu, BezTriple *bezt);
void BKE_nurb_handle_calc_simple_auto(Nurb *nu, BezTriple *bezt);

void BKE_nurb_handle_smooth_fcurve(BezTriple *bezt, int total, bool cyclic);

void BKE_nurb_handles_calc(Nurb *nu);
void BKE_nurb_handles_autocalc(Nurb *nu, eBezTriple_Flag flag);

/**
 * Return a flag for the handles to treat as "selected":
 * `1 << 0`, `1 << 1`, `1 << 2` map to handles 1 2 & 3.
 */
short BKE_nurb_bezt_handle_test_calc_flag(const BezTriple *bezt,
                                          const eBezTriple_Flag__Alias sel_flag,
                                          const eNurbHandleTest_Mode handle_mode);

/**
 * Update selected handle types to ensure valid state, e.g. deduce "Auto" types to concrete ones.
 * Thereby \a sel_flag defines what qualifies as selected.
 * Use when something has changed handle positions.
 *
 * The caller needs to recalculate handles.
 *
 * \param sel_flag: The flag (bezt.f1/2/3) value to use to determine selection. Usually `SELECT`,
 * but may want to use a different one at times (if caller does not operate on * selection).
 * \param handle_mode: Interpret the selection base on modes in #eNurbHandleTest_Mode.
 */
void BKE_nurb_bezt_handle_test(BezTriple *bezt,
                               eBezTriple_Flag__Alias sel_flag,
                               const eNurbHandleTest_Mode handle_mode,
                               bool use_around_local);
void BKE_nurb_handles_test(Nurb *nu, eNurbHandleTest_Mode handle_mode, bool use_around_local);

/* **** Depsgraph evaluation **** */

void BKE_curve_eval_geometry(Depsgraph *depsgraph, Curve *curve);

/* Draw Cache */
enum {
  BKE_CURVE_BATCH_DIRTY_ALL = 0,
  BKE_CURVE_BATCH_DIRTY_SELECT,
};
void BKE_curve_batch_cache_dirty_tag(Curve *cu, int mode);
void BKE_curve_batch_cache_free(Curve *cu);

extern void (*BKE_curve_batch_cache_dirty_tag_cb)(Curve *cu, int mode);
extern void (*BKE_curve_batch_cache_free_cb)(Curve *cu);

/* -------------------------------------------------------------------- */
/** \name Decimate Curve (`curve_decimate.cc`)
 *
 * Simplify curve data.
 * \{ */

unsigned int BKE_curve_decimate_bezt_array(BezTriple *bezt_array,
                                           unsigned int bezt_array_len,
                                           unsigned int resolu,
                                           bool is_cyclic,
                                           eBezTriple_Flag flag_test,
                                           eBezTriple_Flag flag_set,
                                           float error_sq_max,
                                           unsigned int error_target_len);

void BKE_curve_decimate_nurb(Nurb *nu,
                             unsigned int resolu,
                             float error_sq_max,
                             unsigned int error_target_len);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Deform 3D Coordinates by Curve (`curve_deform.cc`)
 * \{ */

void BKE_curve_deform_coords(const Object *ob_curve,
                             const Object *ob_target,
                             float (*vert_coords)[3],
                             int vert_coords_len,
                             const MDeformVert *dvert,
                             int defgrp_index,
                             short flag,
                             short defaxis);

void BKE_curve_deform_coords_with_editmesh(const Object *ob_curve,
                                           const Object *ob_target,
                                           float (*vert_coords)[3],
                                           int vert_coords_len,
                                           int defgrp_index,
                                           short flag,
                                           short defaxis,
                                           const BMesh &bm_target);

/**
 * \param orco: Input vec and orco = local coord in curve space
 * orco is original not-animated or deformed reference point.
 *
 * The result written to `vec` and `r_mat`.
 */
void BKE_curve_deform_co(const Object *ob_curve,
                         const Object *ob_target,
                         const float orco[3],
                         float vec[3],
                         int no_rot_axis,
                         float r_mat[3][3]);

/** \} */

/* `curve_convert.cc` */

/* Create a new curve from the given object at its current state. This only works for curve and
 * text objects, otherwise NULL is returned.
 *
 * If apply_modifiers is true and the object is a curve one, then spline deform modifiers are
 * applied on the control points of the splines.
 */
Curve *BKE_curve_new_from_object(Object *object, Depsgraph *depsgraph, bool apply_modifiers);

/* Does not traverse nurb's linked list. Fills dl with a mesh corresponding to
 * the single surface nurb, performing trim if necessary.
 */
struct DispList;
void BKE_nurb_make_displist(Nurb *nurb, DispList *dl);
/* Remove duplicate declaration - now defined above */

/* NURBS evaluation functions */
void BKE_nurb_eval_surface(const Nurb *nu, float u, float v,
                          float point[3], float du[3], float dv[3],
                          float duu[3], float duv[3], float dvv[3]);
int BKE_nurb_find_span(int n, int p, float u, const float *U);
void BKE_nurb_basis_funcs_derivs(int i, float u, int p, int n, const float *U,
                                float *N, float *dN, float *d2N);

/* Caches the value of basis functions evaluated at a given u coordinate
 * so that a surface patch only has to evaluate once per row. We could do
 * this with columns, too, but at a much worse space/time tradeoff.
 */
typedef struct BSplineCacheU {
	float u;
	int iu;
	float Nu[NURBS_MAX_ORDER][NURBS_MAX_ORDER];
} BSplineCacheU;

/* Additional NURBS evaluation functions */
void BKE_bspline_knot_calc(int flags, int pnts, int order, float knots[]);
int BKE_bspline_nz_basis_range(float u, float *knots, int num_pts, int order);
void BKE_bspline_basis_eval(float u, int i, float *U, int num_knots, int order, int nd, float out[][NURBS_MAX_ORDER]);

/* NURBS editing functions */
struct NurbEditKnot* BKE_nurbs_editKnot_get(struct Nurb *nu);
void BKE_nurbs_editKnot_propagate_ek2nurb(struct Nurb *nu);
void BKE_nurbs_editKnot_propagate_nurb2ek(struct Nurb *nu);
void BKE_nurbs_editKnot_destroy(struct Nurb *nu);

/* NURBS UV mesh cache functions */
void BKE_nurbs_cached_UV_mesh_clear(struct Nurb* nu, bool free_mem);
void BKE_bspline_curve_eval(float u, float *U, int num_pts, int order, BPoint *P, int stride, int nd, BPoint *out, bool premultiply_weights = false);
void BKE_nurbs_curve_eval(float u, float *U, int num_pts, int order, BPoint *P, int stride, int nd, BPoint *out);
void BKE_bspline_surf_eval(float u, float v,
                          int pntsu, int orderu, float *U,
                          int pntsv, int orderv, float *V,
                          BPoint *P, int nd, BPoint *out,
                          bool premultiply_weights = false, BSplineCacheU *ucache = nullptr,
                          bool u_cyclic = false, bool v_cyclic = false);
void BKE_nurbs_surf_eval(float u, float v,
                        int pntsu, int orderu, float *U,
                        int pntsv, int orderv, float *V,
                        BPoint *P, int nd, BPoint *out, BSplineCacheU *ucache = nullptr,
                        bool u_cyclic = false, bool v_cyclic = false);
}  // namespace blender
