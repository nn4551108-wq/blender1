/* SPDX-FileCopyrightText: 2008 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_sys_types.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"
#include "DNA_listBase.h"
#include "DNA_windowmanager_enums.h"

#include "GEO_sheet.hh"

/* Sketch DNA is outside the namespace. */
struct Sketch;
struct Object;
struct Main;

namespace blender {

/** Persistent layout settings shared by body-array creation and history recording. */
struct SheetArrayParams {
  int mode = CU_SHEET_ARRAY_LINEAR;
  int count = 2;
  int count_b = 1;
  int flag = 0;
  float spacing[2] = {1.0f, 1.0f};
  float angle = 0.0f;
  float direction[3] = {1.0f, 0.0f, 0.0f};
  float direction_b[3] = {0.0f, 1.0f, 0.0f};
  float axis_point[3] = {};
  float axis[3] = {0.0f, 0.0f, 1.0f};
  float up[3] = {0.0f, 0.0f, 1.0f};
  float margin[2] = {};
  Object *path = nullptr;
  int path_nu_index = -1;
  int path_edge_id = 0;
  Object *direction_source = nullptr;
  int direction_spline_index = 0;
  Object *direction_b_source = nullptr;
  int direction_b_spline_index = 0;
  Object *axis_source = nullptr;
  int axis_spline_index = 0;
};

struct SheetArrayOutput {
  int index = 0;
  Object *object = nullptr;
  bool suppressed = false;
};

/** Capture before the first destructive step; never infer a missing base from the final body. */
void ed_curve_history_base_capture(struct bContext *C,
                                   struct Object *object,
                                   const struct Curve *before = nullptr);
struct Curve *ed_curve_history_base_read(struct Main *bmain, const struct Object *object);

/* internal exports only */
struct BPoint;
struct Base;
struct BezTriple;
struct Curve;
struct EditNurb;
struct Nurb;
struct Object;
struct View3D;
struct ViewContext;
struct Main;
struct SketchRegions;
struct NurbTrim;
struct CurveHistStep;
struct CurveHistRef;
struct CurveOnSurf;
struct EdSeamDeviation;
struct bContext;
struct wmKeyConfig;
struct wmKeyMap;
struct wmOperator;
struct wmOperatorType;

/* `editfont.cc` */

enum {
  DEL_NEXT_CHAR,
  DEL_PREV_CHAR,
  DEL_NEXT_WORD,
  DEL_PREV_WORD,
  DEL_SELECTION,
  DEL_NEXT_SEL,
  DEL_PREV_SEL
};
enum { CASE_LOWER, CASE_UPPER };
enum {
  LINE_BEGIN,
  LINE_END,
  TEXT_BEGIN,
  TEXT_END,
  PREV_CHAR,
  NEXT_CHAR,
  PREV_WORD,
  NEXT_WORD,
  PREV_LINE,
  NEXT_LINE,
  PREV_PAGE,
  NEXT_PAGE
};

enum eVisible_Types {
  HIDDEN = true,
  VISIBLE = false,
};

enum eEndPoint_Types {
  FIRST = true,
  LAST = false,
};

enum eCurveElem_Types {
  CURVE_VERTEX = 0,
  CURVE_SEGMENT,
};

/* internal select utils */
/**
 * Returns 1 in case (de)selection was successful.
 */
bool select_beztriple(BezTriple *bezt,
                      bool selstatus,
                      eBezTriple_Flag flag,
                      eVisible_Types hidden);
/**
 * Returns 1 in case (de)selection was successful.
 */
bool select_bpoint(BPoint *bp, bool selstatus, eBezTriple_Flag flag, bool hidden);

void FONT_OT_text_insert(wmOperatorType *ot);
void FONT_OT_line_break(wmOperatorType *ot);

void FONT_OT_case_toggle(wmOperatorType *ot);
void FONT_OT_case_set(wmOperatorType *ot);
void FONT_OT_style_toggle(wmOperatorType *ot);
void FONT_OT_style_set(wmOperatorType *ot);

void FONT_OT_select_all(wmOperatorType *ot);

void FONT_OT_text_copy(wmOperatorType *ot);
void FONT_OT_text_cut(wmOperatorType *ot);
void FONT_OT_text_paste(wmOperatorType *ot);
void FONT_OT_text_paste_from_file(wmOperatorType *ot);
void FONT_OT_text_insert_unicode(wmOperatorType *ot);

void FONT_OT_selection_set(wmOperatorType *ot);
void FONT_OT_select_word(wmOperatorType *ot);

void FONT_OT_move(wmOperatorType *ot);
void FONT_OT_move_select(wmOperatorType *ot);
void FONT_OT_delete(wmOperatorType *ot);

void FONT_OT_change_character(wmOperatorType *ot);
void FONT_OT_change_spacing(wmOperatorType *ot);

void FONT_OT_open(wmOperatorType *ot);
void FONT_OT_unlink(wmOperatorType *ot);

void FONT_OT_textbox_add(wmOperatorType *ot);
void FONT_OT_textbox_remove(wmOperatorType *ot);

/* `editcurve.cc` */

void CURVE_OT_hide(wmOperatorType *ot);
void CURVE_OT_reveal(wmOperatorType *ot);

void CURVE_OT_separate(wmOperatorType *ot);
void CURVE_OT_split(wmOperatorType *ot);
void CURVE_OT_duplicate(wmOperatorType *ot);
void CURVE_OT_delete(wmOperatorType *ot);
void CURVE_OT_dissolve_verts(wmOperatorType *ot);

void CURVE_OT_spline_type_set(wmOperatorType *ot);
void CURVE_OT_radius_set(wmOperatorType *ot);
void CURVE_OT_spline_weight_set(wmOperatorType *ot);
void CURVE_OT_handle_type_set(wmOperatorType *ot);
void CURVE_OT_normals_make_consistent(wmOperatorType *ot);
void CURVE_OT_decimate(wmOperatorType *ot);
void CURVE_OT_shade_smooth(wmOperatorType *ot);
void CURVE_OT_shade_flat(wmOperatorType *ot);
void CURVE_OT_tilt_clear(wmOperatorType *ot);

void CURVE_OT_smooth(wmOperatorType *ot);
void CURVE_OT_smooth_weight(wmOperatorType *ot);
void CURVE_OT_smooth_radius(wmOperatorType *ot);
void CURVE_OT_smooth_tilt(wmOperatorType *ot);

void CURVE_OT_switch_direction(wmOperatorType *ot);
void CURVE_OT_subdivide(wmOperatorType *ot);
void CURVE_OT_make_segment(wmOperatorType *ot);
void CURVE_OT_spin(wmOperatorType *ot);
void CURVE_OT_vertex_add(wmOperatorType *ot);
void CURVE_OT_extrude(wmOperatorType *ot);
void CURVE_OT_cyclic_toggle(wmOperatorType *ot);

void CURVE_OT_match_texture_space(wmOperatorType *ot);

/* exported for editcurve_undo.cc */

CVKeyIndexMap *ED_curve_keyindex_hash_duplicate(CVKeyIndexMap *keyindex);
void ED_curve_keyindex_update_nurb(EditNurb *editnurb, Nurb *nu, Nurb *newnu);

/* exported for `editcurve_pen.cc` */

int ed_editcurve_addvert(Curve *cu, EditNurb *editnurb, View3D *v3d, const float location_init[3]);
bool curve_toggle_cyclic(View3D *v3d, ListBaseT<Nurb> *editnurb, int direction);
void ed_dissolve_bez_segment(BezTriple *bezt_prev,
                             BezTriple *bezt_next,
                             const Nurb *nu,
                             const Curve *cu,
                             const uint span_len,
                             const uint span_step[2]);

/* helper functions */
void ed_editnurb_translate_flag(ListBaseT<Nurb> *editnurb,
                                eBezTriple_Flag flag,
                                const float vec[3],
                                bool is_2d);
/**
 * Only for #OB_SURF.
 */
bool ed_editnurb_extrude_flag(EditNurb *editnurb, eBezTriple_Flag flag);
/**
 * \param axis: is in world-space.
 * \param cent: is in object-space.
 */
bool ed_editnurb_spin(
    float viewmat[4][4], View3D *v3d, Object *obedit, const float axis[3], const float cent[3]);

/* `editcurve_select.cc` */

void CURVE_OT_de_select_first(wmOperatorType *ot);
void CURVE_OT_de_select_last(wmOperatorType *ot);
void CURVE_OT_select_all(wmOperatorType *ot);
void CURVE_OT_select_linked(wmOperatorType *ot);
void CURVE_OT_select_linked_pick(wmOperatorType *ot);
void CURVE_OT_select_row(wmOperatorType *ot);
void CURVE_OT_select_next(wmOperatorType *ot);
void CURVE_OT_select_previous(wmOperatorType *ot);
void CURVE_OT_select_more(wmOperatorType *ot);
void CURVE_OT_select_less(wmOperatorType *ot);
void CURVE_OT_select_random(wmOperatorType *ot);
void CURVE_OT_select_nth(wmOperatorType *ot);
void CURVE_OT_select_similar(wmOperatorType *ot);
void CURVE_OT_select_loop(wmOperatorType *ot);
void CURVE_OT_shortest_path_pick(wmOperatorType *ot);

/* `editcurve_add.cc` */

void CURVE_OT_primitive_bezier_curve_add(wmOperatorType *ot);
void CURVE_OT_primitive_bezier_circle_add(wmOperatorType *ot);
void CURVE_OT_primitive_nurbs_curve_add(wmOperatorType *ot);
void CURVE_OT_primitive_nurbs_circle_add(wmOperatorType *ot);
void CURVE_OT_primitive_nurbs_path_add(wmOperatorType *ot);
void CURVE_OT_sketch_add(wmOperatorType *ot);
void CURVE_OT_sketch_solve(wmOperatorType *ot);
void CURVE_OT_sketch_edit(wmOperatorType *ot);
void CURVE_OT_sketch_enter(wmOperatorType *ot);
void CURVE_OT_sketch_constrain(wmOperatorType *ot);
void CURVE_OT_sketch_snap_filter(wmOperatorType *ot);
void CURVE_OT_sketch_select_mode(wmOperatorType *ot);
void CURVE_OT_sketch_transform(wmOperatorType *ot);
void CURVE_OT_sketch_surface(wmOperatorType *ot);
void CURVE_OT_sketch_auto_update(wmOperatorType *ot);
void CURVE_OT_sketch_toggle_constraints(wmOperatorType *ot);
void CURVE_OT_sketch_ref_style(wmOperatorType *ot);
void CURVE_OT_sketch_auto_ref(wmOperatorType *ot);
void CURVE_OT_sketch_text(wmOperatorType *ot);
void CURVE_OT_sketch_parameter_edit(wmOperatorType *ot);
void CURVE_OT_sketch_pattern_edit(wmOperatorType *ot);
wmKeyMap *sketch_edit_modal_keymap(wmKeyConfig *keyconf);
void CURVE_OT_sketch_region_pick(wmOperatorType *ot);
void CURVE_OT_sketch_extrude(wmOperatorType *ot);
void CURVE_OT_sketch_plane_from_face(wmOperatorType *ot);
void CURVE_OT_sketch_use_face_edges(wmOperatorType *ot);
void CURVE_OT_sketch_use_sheet_refs(wmOperatorType *ot);
void CURVE_OT_sketch_refresh_links(wmOperatorType *ot);
/**
 * Move every sketch that links to \a sheet or to a face of it to where that sheet is now, the
 * same way Refresh Links does. Called when a pull or a radius change commits, so a face edit
 * does not leave the sketch it was drawn from behind. \return The number of points that moved.
 */
int ed_sketch_follow_sheet(bContext *C, Object *sheet);
void CURVE_OT_sketch_offset(wmOperatorType *ot);
void CURVE_OT_sketch_imprint_on_face(wmOperatorType *ot);
void CURVE_OT_sketch_relief_displace(wmOperatorType *ot);
void CURVE_OT_sketch_selftest(wmOperatorType *ot);
void CURVE_OT_continuity_query(wmOperatorType *ot);

void SURFACE_OT_primitive_nurbs_surface_curve_add(wmOperatorType *ot);
void SURFACE_OT_primitive_nurbs_surface_circle_add(wmOperatorType *ot);
void SURFACE_OT_primitive_nurbs_surface_surface_add(wmOperatorType *ot);
void SURFACE_OT_primitive_nurbs_surface_cylinder_add(wmOperatorType *ot);
void SURFACE_OT_primitive_nurbs_surface_sphere_add(wmOperatorType *ot);
void SURFACE_OT_primitive_nurbs_surface_torus_add(wmOperatorType *ot);
void SURFACE_OT_primitive_nurbs_surface_trim_add(wmOperatorType *ot);

/* Trim curve creation operators */
void SURFACE_OT_trim_add_square(wmOperatorType *ot);
void SURFACE_OT_trim_add_circle(wmOperatorType *ot);

NurbTrim *ed_nurb_trim_begin(Nurb *parent_nu, int trim_type);
void ed_nurb_trim_finish_and_tag(Main *bmain, Curve *cu, Nurb *parent_nu, NurbTrim *nt);
bool ed_nurb_trim_commit_loop(Main *bmain,
                              Curve *cu,
                              Nurb *parent_nu,
                              const float *uv_xy,
                              int count,
                              int trim_type,
                              bool replace_exterior,
                              bool merge_existing,
                              int owner_id,
                              const char **r_err);
bool ed_uv_kept_loop(Nurb *nu,
                     const float *open_xy,
                     int count,
                     const float test_uv[2],
                     bool keep_containing,
                     bool domain_boundary,
                     float **r_xy,
                     int *r_count,
                     const char **r_err);
bool ed_surf_pair_find(bContext *C,
                       Object **r_ob_a,
                       Nurb **r_nu_a,
                       Object **r_ob_b,
                       Nurb **r_nu_b,
                       const char **r_err);

void SURFACE_OT_trim_by_curve(wmOperatorType *ot);
void SURFACE_OT_trim_by_surface(wmOperatorType *ot);
void SURFACE_OT_split_by_intersection(wmOperatorType *ot);
void SURFACE_OT_intersection_curve(wmOperatorType *ot);
void SURFACE_OT_untrim(wmOperatorType *ot);
void SURFACE_OT_split(wmOperatorType *ot);
void SURFACE_OT_fillet(wmOperatorType *ot);
void SURFACE_OT_boolean(wmOperatorType *ot);
void SURFACE_OT_curve_on_surf_project(wmOperatorType *ot);
void SURFACE_OT_curve_on_surf_pull(wmOperatorType *ot);
void SURFACE_OT_curve_on_surf_offset(wmOperatorType *ot);
void SURFACE_OT_curve_on_surf_blend(wmOperatorType *ot);
void SURFACE_OT_shared_edge_add(wmOperatorType *ot);

/**
 * Store \a uv as a curve-on-surface and sample it back into \a r_xy.
 * The caller writes that sample into the trim cache. \a owner_id is left unchanged
 * on any existing trim; this only records it on the curve.
 */
bool ed_curve_on_surf_cache_trim(Object *host,
                                 Curve *cu,
                                 Nurb *host_nu,
                                 const float *uv,
                                 int count,
                                 bool cyclic,
                                 int trim_type,
                                 int owner_id,
                                 const char *name,
                                 float **r_xy,
                                 int *r_count,
                                 int *r_curve_id);
/** Set #NurbTrim.surf_curve_id. Does not write #NurbTrim.owner_id. */
void ed_trim_stamp_surf_curve(Nurb *nu, int owner_id, int trim_type, int curve_id);

wmOperatorStatus ed_surface_fillet_exec(bContext *C, wmOperator *op);
wmOperatorStatus ed_surface_boolean_exec(bContext *C, wmOperator *op);

/* `editcurve_boolean.cc` — mesh boolean, not shown in the surface menu. */

void SURFACE_OT_boolean_mesh(wmOperatorType *ot);

/* `editcurve_skin.cc` */

/**
 * One spline on one object.
 * Object mode fills these from `selected_objects` (view layer base order).
 * Edit mode fills them from the edited spline list, selected splines only.
 */
struct EdSurfPick {
  Object *ob;
  Nurb *nu;
};

bool ED_surface_tool_poll(bContext *C);
bool ed_surface_object_mode(const bContext *C);
void ed_surface_collect(bContext *C,
                        blender::Vector<EdSurfPick> &curves,
                        blender::Vector<EdSurfPick> &surfs);
/** Active surface in edit mode, or the active/first selected surface in object mode. */
bool ed_surface_active(bContext *C, Object **r_ob, Nurb **r_nu, const char **r_err);
/** First surface and first curve. Edit mode still requires both to be selected splines. */
bool ed_surface_curve_and_surface(bContext *C,
                                  EdSurfPick *r_surf,
                                  EdSurfPick *r_curve,
                                  const char **r_err);
Nurb *ed_surface_working_curve(const EdSurfPick &src, bool to_world);
Object *ed_nurb_new_surface_object_world(bContext *C, Nurb *nu, const char *name);
void ed_surface_define_keep_original(wmOperatorType *ot, const char *description);
bool ed_surface_keep_original(const wmOperator *op);
void ed_surface_drop_sources(bContext *C,
                             const blender::Vector<Object *> &objects,
                             const blender::Vector<Nurb *> &edit_splines);
Object *ed_nurb_new_surface_object(bContext *C, Object *src_ob, Nurb *nu, const char *name);

void SURFACE_OT_loft(wmOperatorType *ot);
void SURFACE_OT_sweep_rail(wmOperatorType *ot);
void SURFACE_OT_birail(wmOperatorType *ot);
void SURFACE_OT_trirail(wmOperatorType *ot);
void SURFACE_OT_revolve(wmOperatorType *ot);
void SURFACE_OT_extrude_curve(wmOperatorType *ot);
void SURFACE_OT_offset(wmOperatorType *ot);
void SURFACE_OT_rebuild(wmOperatorType *ot);
void SURFACE_OT_elevate_order(wmOperatorType *ot);
void SURFACE_OT_insert_knot(wmOperatorType *ot);
void SURFACE_OT_smooth_interior(wmOperatorType *ot);
void SURFACE_OT_quality_check(wmOperatorType *ot);
void SURFACE_OT_role_set(wmOperatorType *ot);
void SURFACE_OT_seam_check(wmOperatorType *ot);
/** Measure the seam table again at its next draw, if it is shown: after a commit, not a preview.
 */
void ED_seam_table_tag_dirty();
void SURFACE_OT_select_boundary_row(wmOperatorType *ot);
void SURFACE_OT_row_slide(wmOperatorType *ot);
void SURFACE_OT_row_align(wmOperatorType *ot);
void SURFACE_OT_symmetry_plane_rows(wmOperatorType *ot);
void SURFACE_OT_analysis_light(wmOperatorType *ot);
void SURFACE_OT_differential_geometry(wmOperatorType *ot);
void SURFACE_OT_flange(wmOperatorType *ot);
void SURFACE_OT_hem(wmOperatorType *ot);
void SURFACE_OT_gap(wmOperatorType *ot);
/** The flange, hem and gap steps, also run by the history replay. */
wmOperatorStatus ED_surface_flange_exec(bContext *C, wmOperator *op);
wmOperatorStatus ED_surface_hem_exec(bContext *C, wmOperator *op);
wmOperatorStatus ED_surface_gap_exec(bContext *C, wmOperator *op);
/** Draw the ticks of the gap steps with the shared edges in every 3D view. */
void ED_surface_gap_draw_register();
/** Rows across side \a side (0 U start, 1 U end, 2 V start, 3 V end) of \a nu, and their length.
 */
int ED_surface_row_count(const Nurb *nu, int side);
int ED_surface_row_length(const Nurb *nu, int side);
/** The index in `nu->bp` of point \a j along row \a k from \a side. */
int ED_surface_row_point(const Nurb *nu, int side, int k, int j);
/**
 * The highest row from \a side of surface \a nu of \a ob that a continuity link (on the surface
 * that follows) or a match owns, -1 for none; \a r_owner names which.
 */
int ED_surface_rows_owned(
    Main *bmain, Object *ob, const Nurb *nu, int side, char *r_owner, size_t owner_len);
/**
 * Solve rows 0 to \a level (at most 3) from \a side so the surface meets its mirror image across
 * the plane `m . x = d` (local space; \a e the unit direction square to it in the world) at that
 * level, with \a smooth passes evening row 3 along the edge. \a r_msg says what was done or why
 * not.
 */
bool ED_surface_symmetry_rows(Nurb *nu,
                              int side,
                              const float3 &m,
                              const float3 &e,
                              float d,
                              int level,
                              int smooth,
                              char *r_msg,
                              size_t msg_len);
/** "7×7 单段", or the spans and C^k of each direction: the label a surface shows in edit mode. */
void ED_surface_knot_label(const Nurb *nu, char *dst, size_t dst_maxncpy);
/** Draw the knot labels of the edited surface in every 3D view. */
void ED_surface_rows_draw_register();
/**
 * Report what the knots of \a nu say about it against its role, as a line on \a op: a warning
 * for interior knots or a role the knots cannot meet. With \a only_if_notable nothing is said
 * for a surface that is fine.
 */
void ed_surface_quality_note(
    bContext *C, wmOperator *op, Object *ob, const Nurb *nu, bool only_if_notable);
void SURFACE_OT_history_replay(wmOperatorType *ot);
void SURFACE_OT_history_suppress(wmOperatorType *ot);
void SURFACE_OT_history_rollback(wmOperatorType *ot);
void SURFACE_OT_history_dimension(wmOperatorType *ot);
/* editcurve_history_nodes.cc */
void SURFACE_OT_history_to_node_group(wmOperatorType *ot);

struct EdCurveHistParams {
  float radius;
  float depth;
  float angle;
  int count;
  int profile;
  int operation;
  int reverse;
  int keep_original;
  int edge_id;
  int dim_flag;
  /** Unit world direction for a straight extrude. */
  float dir[3];
  /** Revolve axis and center in builder space. */
  float axis[3];
  float center[3];
  /** Patch fill. Ignored by the other step types. */
  float tension;
  float tol_g0;
  float tol_g1;
  int uv_flow;
  int degree;
  int points_u;
  int points_v;
  int energy;
  int quad_corners;
  int planar;
  /** Parallel to `inputs`. Null keeps continuity at 0. */
  const int *continuity;
  /** Loft and sweep: the end condition at the last profile, -1 for the same as `profile`. */
  int clamp_end;
};

Nurb *ed_curve_nurb_at(Object *ob, int nu_index, bool from_edit);
int ed_curve_nurb_index(Object *ob, const Nurb *nu, bool *r_from_edit);

bool ed_curve_history_replaying();
CurveHistStep *ed_curve_history_replay_step();
void ed_curve_history_note_output(Object *ob);
/**
 * The history step a replay runs now, 0 when none, for the kernel calls the replay makes outside
 * of a sheet operation (`sheet_state.inc`).
 */
void ed_sheet_replay_step_set(int step_id);
/**
 * Whether a sheet commit or rollback was checked on this thread since the last call (outside of
 * any operation, or by an operation that has ended), and clear it: a shown seam table measures
 * again then (#ED_seam_table_tag_dirty).
 */
bool ed_sheet_seam_dirty_take();
bool ed_curve_history_replay_picks(blender::Vector<EdSurfPick> &picks);
bool ed_curve_history_replay_pair(Object **ob_a, Nurb **nu_a, Object **ob_b, Nurb **nu_b);
/** The object and curve a history input reads now, found as replay finds them. */
bool ed_curve_history_input_pick(const CurveHistInput *in, EdSurfPick &r_pick);
bool ed_curve_history_append(bContext *C,
                             int type,
                             const blender::Vector<EdSurfPick> &inputs,
                             const EdCurveHistParams &params);

/** Construct and record an object-mode Surface menu result using the shared geometry kernel. */
Object *ed_surface_construct(bContext *C,
                             wmOperator *op,
                             int type,
                             const Vector<EdSurfPick> &inputs,
                             const EdCurveHistParams &params,
                             const char *name);
Object *ed_curve_history_finish_surface(bContext *C, Object *src_ob, Nurb *surf, const char *name);
void ed_sheet_note_new_object(bContext *C, Object *ob);
/**
 * Replace the shell with one face per extruded boundary curve, two caps, and only those
 * boundary edges. `side_count` is the number of side faces; the next two nurbs are the caps.
 */
void ed_sheet_build_feature(bContext *C, Object *ob, int side_count);
/**
 * #ed_sheet_build_feature for walls of several loops: `loop_sizes` counts the walls of the
 * outer loop and then of each hole, in the order of the walls. The caps get a hole loop each.
 */
void ed_sheet_build_feature_loops(bContext *C, Object *ob, int side_count, Span<int> loop_sizes);
/**
 * The scene's system property `sheet_relief_last`: height, width, rows u and v and the image
 * step of the last relief, for a script to read.
 */
void ed_sheet_relief_report_store(bContext *C, const SheetReliefReport &report);
/** The properties of a relief raise on an operator, and reading them back. */
void ed_sheet_relief_props_define(wmOperatorType *ot, int profile, bool pillow);
void ed_sheet_relief_props_read(wmOperator *op, SheetReliefParams &r);
/** A reference to a face of `ob` that a replay finds again, and the face it names now (0: none).
 */
void ed_sheet_ref_face_make(Object *ob, int face_id, CurveHistRef &r_ref);

/**
 * Extrude the picked regions of the sketch on `sketch_ob` and, for an operation, boolean each
 * body into the sheet `target`, which keeps the result. A new body is left as its own sheet.
 * \return The number of bodies made or applied, or -1 with `r_msg` set.
 */
int ed_sketch_feature(bContext *C,
                      Object *sketch_ob,
                      Object *target,
                      const SketchFeatureParams &params,
                      const char **r_msg);
/** After a feature changed `target`: tagged, and it is the active, selected object. */
void ed_sketch_feature_target_tag(bContext *C, Object *target);
/** What a script reads back on the sketch: how many closed regions it has. */
void ed_sketch_note_region_count(Object *sketch_ob, int count);
/**
 * Sheet body a sketch extrude should join with or cut. A selected sheet wins. Otherwise the
 * body that was current when the sketch was opened, otherwise the visible body the sketch
 * plane sits on, or the only sheet in the view.
 */
Object *ed_sketch_feature_target(bContext *C, const Object *sketch_ob);
/**
 * The middle of edge `edge_id` of `sheet` and the way out of the corner it makes (between the
 * normals of its two faces), in world space: where a fillet handle goes. False without it.
 */
bool ed_sheet_edge_frame(Object *sheet,
                         int edge_id,
                         float r_co[3],
                         float r_dir[3],
                         float parameter = 0.5f,
                         Curve *source = nullptr);
/** Selected edges must all support the local fillet frame. Uses the last picked edge. */
bool ed_sheet_fillet_selection_frame(
    const bContext *C, Object *sheet, int &r_edge, float r_co[3], float r_dir[3]);
/** Shared visible point, guide and value used by the ready gizmo and its modal session. */
void ed_sheet_hover_draw(const bContext *C, const int mval[2]);

void ed_sheet_fillet_handle_draw(const bContext *C,
                                 ARegion *region,
                                 const float co[3],
                                 const float axis[3],
                                 float distance,
                                 bool active,
                                 const char *label);

/** One edge of a sheet face loop, in world space, running the way the loop does. */
struct SheetOutlinePiece {
  enum Kind { SAMPLES = 0, LINE = 1, ARC = 2, CIRCLE = 3 };
  Kind kind = SAMPLES;
  /** Samples from the start to the end; a whole circle does not repeat its first one. */
  Vector<float3> pts;
  /** ARC and CIRCLE: center and unit axis of the circle, and its radius. */
  float3 center = float3(0.0f);
  float3 axis = float3(0.0f, 0.0f, 1.0f);
  float radius = 0.0f;
};
struct SheetOutlineLoop {
  bool hole = false;
  /** A chain that does not come back to its start: the last piece ends on its own point. */
  bool open = false;
  Vector<SheetOutlinePiece> pieces;
};
/** The loops of sheet face `face_id`, outer loop first. False when there is no such face. */
bool ed_sheet_face_outline(Object *sheet, int face_id, Vector<SheetOutlineLoop> &r_loops);
/**
 * The edges `edge_ids` of `sheet` (either coedge of an edge), in world space, joined into chains
 * where they meet end to end; a chain that comes back to its start is closed. False when none of
 * them is there any more.
 */
bool ed_sheet_edges_outline(Object *sheet, Span<int> edge_ids, Vector<SheetOutlineLoop> &r_loops);
/** World positions of the vertices `vert_ids` of `sheet`; false when one is gone. */
bool ed_sheet_verts_world(Object *sheet, Span<int> vert_ids, Vector<float3> &r_co);
/** The selected edges (one coedge each), vertices and faces of `sheet`. */
void ed_sheet_selection(Object *sheet,
                        Vector<int> &r_edges,
                        Vector<int> &r_verts,
                        Vector<int> &r_faces);
/**
 * How the face across coedge `edge_id` of `sheet` meets the coedge's own face, measured along the
 * edge (#ED_surface_seam_deviation). False when the edge is open or gone.
 */
bool ed_sheet_edge_deviation(Object *sheet, int edge_id, EdSeamDeviation &r);

/** A seam inside a sheet: a curve with a coedge on each of two faces. */
struct EdSheetSeam {
  /** The coedge #ed_sheet_edge_deviation measures from. */
  int edge_id = 0;
  /** The surfaces of the two faces. */
  int nu_a = -1, nu_b = -1;
  /** The larger #CurveSheetEdge.continuity of the two coedges. */
  int continuity = 1;
  /** What the edge's marks allow: 0 for non-G1, 1 for non-G2, else 3. */
  int cap = 3;
  /** The curve, in world space. */
  Vector<float3> line;
};
/** Every seam inside \a sheet, one per curve with both coedges. */
void ed_sheet_seams(Object *sheet, Vector<EdSheetSeam> &r_seams);

/** An open (laminar) coedge of a sheet: its surface and its points in world space. */
struct EdSheetOpenEdge {
  int edge_id = 0;
  int nu_index = -1;
  Vector<float3> line;
};
void ed_sheet_open_edges(Object *sheet, Vector<EdSheetOpenEdge> &r_edges);
/**
 * Where the plane through `origin` with unit `normal` (world space) cuts the faces of `sheet`:
 * chains joined across faces, lines, circles and arcs where they are, in world space.
 */
bool ed_sheet_plane_section(Object *sheet,
                            const float3 &origin,
                            const float3 &normal,
                            Vector<SheetOutlineLoop> &r_loops);
/**
 * The sheet edge drawn nearest to `mval` in the region, within `max_px`: its coedge id, or 0.
 * `r_px` is its distance on screen.
 */
int ed_sheet_edge_at_px(
    ARegion *region, Object *sheet, const float mval[2], float max_px, float *r_px);
/**
 * Move the selected faces of `ob` into a new sheet object; what is left is sewn again.
 * \return How many faces moved: 0 when none is selected, -1 with `r_msg` on failure.
 */
int ed_sheet_unjoin_selected_faces(bContext *C, Object *ob, const char **r_msg);
/** Count selected physical sheet edges and return the first selected coedge ID if requested. */
int ed_sheet_selected_physical_edge_count(const Curve *cu, int *r_edge_id);
/** Select only the open edges of `ob`, in edge mode. \return How many coedges. */
int ed_sheet_select_open_edges(bContext *C, Object *ob);
/**
 * Cut closed loops of world-space points into a face of a sheet: the seam a sketch region
 * pressed into the face it was drawn on leaves. Each loop is `counts[l] * 3` floats.
 * \return How many loops went in; on failure restore the original sheet and return 0.
 */
int ed_sheet_imprint_loops(Object *ob,
                           int face_id,
                           const float *const *loops,
                           const int *counts,
                           int loop_num,
                           const char **r_err);
/** The plane of the open sketch, else of a selected one, in world space. False without one. */
bool ed_sketch_context_plane(bContext *C, float r_origin[3], float r_normal[3]);
bool ed_sheet_adopt_world(bContext *C, Object *sheet, Nurb *surf);
int ed_sheet_boolean_objects(bContext *C, Object *sheet, int op_type, const char **r_msg);
bool ed_sheet_boolean_apply(
    Object *shell, Object *ob_b, Nurb *nu_a, Nurb *nu_b, const EdSSIResult *ssi, int trim_type);
/** Triangles that fill `region` of a sketch, holes left out, in sketch XY. */
bool ed_sketch_region_tris(const ::Sketch *sk,
                           const SketchRegions *regions,
                           int region,
                           Vector<float2> &r_tris);
bool ed_sheet_face_is_whole_nurb(Object *ob, const Nurb *nu);
Nurb *ed_sheet_edit_carrier(Object *ob, Nurb *nu);
void ed_sheet_set_boundary_continuity(Object *ob, int level);
bool ed_sheet_patch_wants(bContext *C, wmOperator *op);
/** Build on a private copy, returning only new surfaces in world space. */
bool ed_sheet_patch_preview(bContext *C,
                            wmOperator *op,
                            Span<int> levels,
                            ListBaseT<Nurb> &r_surfaces,
                            Vector<float3> &r_anchors,
                            Vector<int> &r_levels,
                            Vector<int> &r_caps);
wmOperatorStatus ed_sheet_patch_exec(bContext *C, wmOperator *op);
/** Replay of a #CU_HIST_SHEET_PATCH step: take out the faces it made, patch the hole again. */
wmOperatorStatus ed_sheet_patch_history_exec(bContext *C, wmOperator *op);
/**
 * Record a sheet patch as a construction step owned by \a sheet, without running it: the hole
 * by edge ids with each edge's level, the faces it made, and its settings in \a params (profile:
 * smoothness, operation: preference, reverse: faces, count and degree: the non-G1 and non-G2
 * modes, tol_g0: tolerance).
 */
bool ed_curve_history_append_sheet_patch(bContext *C,
                                         Object *sheet,
                                         Span<int> hole_edges,
                                         Span<int> levels,
                                         Span<int> made_faces,
                                         const EdCurveHistParams &params);
/**
 * The id a history step made now gets: that of the step being replayed, else the next one. A
 * sheet Boolean names the faces of its tools by it, so a replay of the step names them the same.
 */
int ed_curve_history_step_id_now(bContext *C);
/** Record a sheet Boolean with `tools` as a step owned by `sheet`, without running it. */
bool ed_curve_history_append_sheet_boolean(bContext *C,
                                           Object *sheet,
                                           Span<Object *> tools,
                                           int op_type,
                                           float tolerance,
                                           Object *inside,
                                           bool keep);
/** Record a sheet fillet of the edges `refs` name as a step owned by `sheet`. */
bool ed_curve_history_append_sheet_fillet(bContext *C,
                                          Object *sheet,
                                          Span<CurveHistRef> refs,
                                          float radius,
                                          bool chamfer,
                                          bool tangent_chain,
                                          bool numeric);
/** Run a recorded sheet Boolean or fillet again on the sheet it was made on. */
wmOperatorStatus ed_sheet_boolean_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_fillet_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_offset_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_pull_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_transform_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_draft_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_delete_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_thicken_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_extend_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_topology_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_feature_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_mirror_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
/**
 * A sketch extrude (new body, or a boolean into `sheet`) as one step. `region` is the face of a
 * new body; -1 is every region of a boolean. The step is recorded, not run.
 */
bool ed_curve_history_append_sheet_feature(bContext *C,
                                           Object *sheet,
                                           Object *sketch,
                                           Object *face_ob,
                                           const float dir[3],
                                           float start,
                                           int operation,
                                           bool through_all,
                                           bool symmetric,
                                           float draft,
                                           int face_id,
                                           float face_from,
                                           float face_to,
                                           int region,
                                           int section = 0,
                                           const SheetReliefParams *pillow = nullptr,
                                           Span<CurveHistRegion> regions = {},
                                           const CurveHistRef *face_ref = nullptr);
/** Write `params` into the relief fields of `step` (from #CurveHistStep.sheet_rise on), and
 * read them back. */
void ed_curve_history_relief_write(CurveHistStep *step, const SheetReliefParams &params);
SheetReliefParams ed_curve_history_relief_read(const CurveHistStep *step);
/** A face raised (#CU_HIST_SHEET_PILLOW): `face` names it on `sheet`. */
bool ed_curve_history_append_sheet_pillow(bContext *C,
                                          Object *sheet,
                                          const CurveHistRef *face,
                                          const SheetReliefParams &params);
/** Regions of `sketch` pressed into the face `face` names on `sheet` and raised
 * (#CU_HIST_SHEET_FADE). */
bool ed_curve_history_append_sheet_fade(bContext *C,
                                        Object *sheet,
                                        Object *sketch,
                                        const CurveHistRef *face,
                                        const SheetReliefParams &params,
                                        Span<CurveHistRegion> regions = {});
/**
 * Whether a replay builds `ob` again: some live step has it as its output, whichever curve the
 * step is kept on (an extrude is kept on the curve it extrudes).
 */
bool ed_curve_history_rebuilds(Main *bmain, const Object *ob);
/** Regions of `sketch` pressed into the face `face` names on `sheet` (#CU_HIST_SHEET_IMPRINT). */
bool ed_curve_history_append_sheet_imprint(bContext *C,
                                           Object *sheet,
                                           Object *sketch,
                                           const CurveHistRef *face,
                                           Span<CurveHistRegion> regions);
wmOperatorStatus ed_sheet_pillow_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_fade_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_imprint_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_imprint_curve_history_exec(bContext *C,
                                                     wmOperator *op,
                                                     CurveHistStep *step);
bool ed_curve_history_append_sheet_imprint_curve(bContext *C,
                                                 Object *sheet,
                                                 Object *curve,
                                                 const float direction[3]);
/** Regions of `sketch`, each a flat face of the open sheet `sheet` (#CU_HIST_SHEET_PLANAR). */
bool ed_curve_history_append_sheet_planar(bContext *C,
                                          Object *sheet,
                                          Object *sketch,
                                          Span<CurveHistRegion> regions);
wmOperatorStatus ed_sheet_planar_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
void CURVE_OT_sketch_planar(wmOperatorType *ot);
/** Stones along `path`: diameter, gap and hole depth. Density turns the sheet volume into a mass.
 */
bool ed_curve_history_append_sheet_stones(bContext *C,
                                          Object *sheet,
                                          Object *path,
                                          int count,
                                          float diameter,
                                          float gap,
                                          float depth,
                                          float density,
                                          const float direction[3],
                                          float angle_start = 0.0f,
                                          float angle_span = 0.0f);
/** Bend `sheet` onto a cylinder of `radius`. The sheet's X becomes arc length. */
bool ed_curve_history_append_sheet_wrap(bContext *C, Object *sheet, float radius);
/** `pattern` carried onto the face `face` names on `target` (memo/relief_plan.md R2). */
bool ed_curve_history_append_sheet_flow(bContext *C,
                                        Object *pattern,
                                        Object *target,
                                        const CurveHistRef *face,
                                        const float anchor[2],
                                        float angle,
                                        float scale,
                                        float height,
                                        int center,
                                        float overlap);
bool ed_curve_history_append_sheet_deform(bContext *C,
                                          Object *body,
                                          Object *reference,
                                          int reference_nu_index,
                                          const CurveHistRef *reference_face,
                                          Object *target,
                                          int target_nu_index,
                                          const CurveHistRef *target_face,
                                          const float scale[3],
                                          const float offset[3],
                                          bool mirror_u,
                                          bool swap_uv,
                                          bool flip_n,
                                          bool reblend,
                                          bool keep_tool);
/** A reflection. `result` owns the step: the copy, or the original when `unite` sews them. */
bool ed_curve_history_append_sheet_mirror(bContext *C,
                                          Object *result,
                                          Object *source,
                                          const float origin[3],
                                          const float normal[3],
                                          bool unite,
                                          bool cut_down,
                                          bool make_instances,
                                          bool world_space);
/** Record one multi-output body array on its seed's history chain. */
bool ed_curve_history_append_sheet_array(bContext *C,
                                         Object *seed,
                                         const SheetArrayParams &params,
                                         Span<SheetArrayOutput> outputs);
/** Keep stale array outputs alive until the global replay has finished visiting its step list. */
void ed_curve_history_defer_delete(Object *object);
/** Whether an output belongs to a suppressed array instance or a suppressed array step. */
bool ed_curve_history_array_output_suppressed(Main *bmain, Object *object);
/** Set visibility of all outputs owned by a suppressed array step. */
void ed_sheet_array_set_step_suppressed(bContext *C, CurveHistStep *step, bool suppressed);
wmOperatorStatus ed_sheet_array_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
void SURFACE_OT_sheet_array(wmOperatorType *ot);
void SURFACE_OT_sheet_array_instance_suppress(wmOperatorType *ot);
void SURFACE_OT_sheet_array_dissolve(wmOperatorType *ot);
/** A copy of the sheet to restore after a replay that does not validate. */
Curve *ed_sheet_snapshot_copy(Object *ob);
/** Release patch scratch buffers that must not be freed from a static destructor. */
void ed_sheet_patch_cache_exit();
/** Forget the log mark stored for a snapshot that is about to be freed. */
void ed_sheet_delta_snapshot_drop(const Curve *snap);
void ed_sheet_snapshot_restore(Object *ob, const Curve *snap);
/** Run the sheet audit even when #CURVESHEET_VALIDATE is off. */
bool ed_sheet_replay_valid(Object *ob);
bool ed_curve_history_append_sheet_faces(bContext *C,
                                         Object *sheet,
                                         int type,
                                         blender::Span<CurveHistRef> refs,
                                         float distance,
                                         float angle,
                                         int operation);
bool ed_curve_history_append_sheet_topology(bContext *C,
                                            Object *sheet,
                                            int operation,
                                            Span<CurveHistRef> refs,
                                            float distance,
                                            float fraction);
void ed_surf_apply_end_clamp(Nurb *surf, int continuity, float tangent_scale);
/** As #ed_surf_apply_end_clamp, with its own condition at each end. */
void ed_surf_apply_end_clamps(Nurb *surf, int start, int end, float tangent_scale);
bool ed_surf_apply_guides(Nurb *surf,
                          const blender::Vector<Nurb *> &guides,
                          float tol,
                          const char **r_err);
bool ed_blend_trim_walls(
    Object *ob_a, Nurb *wall_a, Object *ob_b, Nurb *wall_b, const Nurb *blend, const char **r_err);
void SURFACE_OT_sheet_sew(wmOperatorType *ot);
void SURFACE_OT_sheet_boolean(wmOperatorType *ot);
void SURFACE_OT_sheet_edge_fillet(wmOperatorType *ot);
void SURFACE_OT_sheet_extend(wmOperatorType *ot);
void SURFACE_OT_sheet_check(wmOperatorType *ot);
void SURFACE_OT_sheet_thicken(wmOperatorType *ot);
void SURFACE_OT_sheet_hollow(wmOperatorType *ot);
void SURFACE_OT_sheet_measure(wmOperatorType *ot);
void SURFACE_OT_sheet_edge_set(wmOperatorType *ot);
void SURFACE_OT_sheet_select(wmOperatorType *ot);
void SURFACE_OT_sheet_select_mode(wmOperatorType *ot);
void SURFACE_OT_sheet_select_box(wmOperatorType *ot);
void SURFACE_OT_sheet_transform(wmOperatorType *ot);
void SURFACE_OT_sheet_duplicate(wmOperatorType *ot);
void SURFACE_OT_sheet_duplicate_project(wmOperatorType *ot);
void SURFACE_OT_sheet_pull_face(wmOperatorType *ot);
void SURFACE_OT_sheet_offset_face(wmOperatorType *ot);
void SURFACE_OT_sheet_repatch(wmOperatorType *ot);
void SURFACE_OT_sheet_draft_face(wmOperatorType *ot);
void SURFACE_OT_sheet_delete_face(wmOperatorType *ot);
void SURFACE_OT_sheet_faces_change(wmOperatorType *ot);
void SURFACE_OT_sheet_local_last(wmOperatorType *ot);
void SURFACE_OT_sheet_blend_set(wmOperatorType *ot);
void SURFACE_OT_sheet_blends_fix(wmOperatorType *ot);
void SURFACE_OT_sheet_body_hollow(wmOperatorType *ot);
void SURFACE_OT_sheet_shell(wmOperatorType *ot);
void SURFACE_OT_sheet_stones(wmOperatorType *ot);
void SURFACE_OT_sheet_wrap(wmOperatorType *ot);
void SURFACE_OT_sheet_flow(wmOperatorType *ot);
void SURFACE_OT_sheet_deform(wmOperatorType *ot);
void SURFACE_OT_sheet_relief_raise(wmOperatorType *ot);
void SURFACE_OT_sheet_relief_mesh(wmOperatorType *ot);
void SURFACE_OT_sheet_relief_layer(wmOperatorType *ot);
void SURFACE_OT_sheet_ring(wmOperatorType *ot);
void SURFACE_OT_sheet_ring_size(wmOperatorType *ot);
wmOperatorStatus ed_sheet_stones_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_wrap_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_flow_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_deform_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_ring_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_jewel_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_sheet_tpms_history_exec(bContext *C, wmOperator *op, CurveHistStep *step);
wmOperatorStatus ed_curve_history_replay_owner(bContext *C, wmOperator *op, Object *owner);
void ed_curve_history_cache_invalidate(Object *owner);
void SURFACE_OT_tpms_patch_network_import(wmOperatorType *ot);
void SURFACE_OT_tpms_patch_network_publish(wmOperatorType *ot);
void SURFACE_OT_sheet_prongs(wmOperatorType *ot);
void SURFACE_OT_sheet_bezel(wmOperatorType *ot);
void SURFACE_OT_sheet_gem(wmOperatorType *ot);
void SURFACE_OT_sheet_engrave(wmOperatorType *ot);
bool ed_curve_history_append_sheet_jewel(bContext *C,
                                         Object *owner,
                                         int type,
                                         int count,
                                         float radius,
                                         float depth,
                                         float angle,
                                         int index,
                                         Object *input,
                                         const char *text);
bool ed_curve_history_append_sheet_ring(bContext *C,
                                        Object *sheet,
                                        float inner_radius,
                                        float thickness,
                                        float width,
                                        float shank,
                                        float cavity);
void SURFACE_OT_sheet_mirror(wmOperatorType *ot);
void SURFACE_OT_sheet_mirror_confirm(wmOperatorType *ot);
void SURFACE_OT_sheet_split_plane(wmOperatorType *ot);
void SURFACE_OT_sheet_slice(wmOperatorType *ot);
void SURFACE_OT_sheet_trim(wmOperatorType *ot);
void SURFACE_OT_sheet_imprint_curve(wmOperatorType *ot);
void SURFACE_OT_sheet_split_face(wmOperatorType *ot);
void SURFACE_OT_sheet_topology(wmOperatorType *ot);
void SURFACE_OT_sheet_radius_law(wmOperatorType *ot);
void SURFACE_OT_sheet_move_face(wmOperatorType *ot);
wmOperatorStatus ED_surface_patch_fill_exec(bContext *C, wmOperator *op);
wmOperatorStatus ED_surface_match_exec(bContext *C, wmOperator *op);
wmOperatorStatus ED_surface_blend_exec(bContext *C, wmOperator *op);
void SURFACE_OT_fit_mesh(wmOperatorType *ot);
void ed_curve_history_pop_appended();
void ed_curve_history_clear_appended();
/** Steps the last replay kept as they were because a sketch profile they used is gone. */
int ed_curve_history_lost_inputs();
wmOperatorStatus ed_curve_history_replay(bContext *C, wmOperator *op);
float ed_curve_history_eval_expr(const char *expr,
                                 float fallback,
                                 float frame,
                                 float radius,
                                 float depth,
                                 float angle,
                                 float count);
float ed_curve_history_radius(Main *bmain, const CurveHistStep *step, float frame);
float ed_curve_history_depth(const CurveHistStep *step, float frame);
/** Mark the step just appended as an extrude of these open sketch-entity uids. */
void ed_curve_history_mark_open_extrude(Span<int> uids, bool symmetric);
wmOperatorStatus ed_sketch_open_extrude_replay(bContext *C, wmOperator *op);
float ed_curve_history_angle(const CurveHistStep *step, float frame);
int ed_curve_history_count(const CurveHistStep *step, float frame);

/* `editcurve_query.cc` */

bool ED_curve_pick_vert(ViewContext *vc,
                        short sel,
                        Nurb **r_nurb,
                        BezTriple **r_bezt,
                        BPoint **r_bp,
                        short *r_handle,
                        Base **r_base);
/**
 * Pick the nearest `r_nurb` and `r_bezt` or `r_bp`.
 * \param select: selected vertices have a disadvantage.
 * \param dist_px: The selection distance in pixels.
 * \param r_handle: For bezier triples, set the handle index [0, 1, 2].
 */
bool ED_curve_pick_vert_ex(ViewContext *vc,
                           bool select,
                           int dist_px,
                           Nurb **r_nurb,
                           BezTriple **r_bezt,
                           BPoint **r_bp,
                           short *r_handle,
                           Base **r_base);
void ED_curve_nurb_vert_selected_find(
    Curve *cu, View3D *v3d, Nurb **r_nu, BezTriple **r_bezt, BPoint **r_bp);

/* `editcurve_paint.cc` */

void CURVE_OT_draw(wmOperatorType *ot);

/* `editcurve_pen.cc` */

void CURVE_OT_pen(wmOperatorType *ot);
wmKeyMap *curve_pen_modal_keymap(wmKeyConfig *keyconf);

/* `editcurve_diagnose.cc` */

void CURVE_OT_nurbs_diagnose(wmOperatorType *ot);
void CURVE_OT_math_visualization_fit_nurbs(wmOperatorType *ot);

/* `editcurve_align.cc` — sketch, solid, and placement commands. */

void CURVE_OT_circle_two_point(wmOperatorType *ot);
void CURVE_OT_circle_three_point(wmOperatorType *ot);
void CURVE_OT_circle_tangent(wmOperatorType *ot);
void CURVE_OT_arc_center(wmOperatorType *ot);
void CURVE_OT_arc_three_point(wmOperatorType *ot);
void CURVE_OT_arc_tangent(wmOperatorType *ot);
void CURVE_OT_polygon_regular(wmOperatorType *ot);
void CURVE_OT_ellipse(wmOperatorType *ot);
void CURVE_OT_spiral(wmOperatorType *ot);
void CURVE_OT_rectangle_corner(wmOperatorType *ot);
void CURVE_OT_rectangle_center(wmOperatorType *ot);
void CURVE_OT_rectangle_three_point(wmOperatorType *ot);
void CURVE_OT_bridge_curve(wmOperatorType *ot);
void CURVE_OT_curve_trim(wmOperatorType *ot);
void CURVE_OT_insert_cv(wmOperatorType *ot);
void CURVE_OT_bridge(wmOperatorType *ot);
void CURVE_OT_bridge_edge(wmOperatorType *ot);
void CURVE_OT_bridge_vertex(wmOperatorType *ot);
void CURVE_OT_cut_curve(wmOperatorType *ot);
void CURVE_OT_fillet_curve(wmOperatorType *ot);
void CURVE_OT_extend_curve(wmOperatorType *ot);
void CURVE_OT_offset_curve(wmOperatorType *ot);
void CURVE_OT_offset_region(wmOperatorType *ot);
void CURVE_OT_slot(wmOperatorType *ot);
void CURVE_OT_slide_cv(wmOperatorType *ot);
void CURVE_OT_align_vertex(wmOperatorType *ot);
void CURVE_OT_deform_curve(wmOperatorType *ot);
void CURVE_OT_project_outline(wmOperatorType *ot);
void CURVE_OT_project_curve(wmOperatorType *ot);
void CURVE_OT_copy_with_placement(wmOperatorType *ot);
void CURVE_OT_paste_with_placement(wmOperatorType *ot);
void CURVE_OT_place(wmOperatorType *ot);
void CURVE_OT_dimension(wmOperatorType *ot);
void CURVE_OT_measure_radius(wmOperatorType *ot);

void SURFACE_OT_box_corner(wmOperatorType *ot);
void SURFACE_OT_box_center(wmOperatorType *ot);
void SURFACE_OT_box_three_point(wmOperatorType *ot);
void SURFACE_OT_pipe(wmOperatorType *ot);
void SURFACE_OT_square(wmOperatorType *ot);
void SURFACE_OT_xnurbs(wmOperatorType *ot);
void SURFACE_OT_constrained(wmOperatorType *ot);
void SURFACE_OT_draft_face(wmOperatorType *ot);
void SURFACE_OT_thicken_face(wmOperatorType *ot);
void SURFACE_OT_delete_face(wmOperatorType *ot);
void SURFACE_OT_remove_fillets(wmOperatorType *ot);
void SURFACE_OT_unjoin_faces(wmOperatorType *ot);
void SURFACE_OT_isoparam(wmOperatorType *ot);
void SURFACE_OT_unwrap_face(wmOperatorType *ot);
void SURFACE_OT_find_boundary(wmOperatorType *ot);
void SURFACE_OT_complete_edge(wmOperatorType *ot);

}  // namespace blender
