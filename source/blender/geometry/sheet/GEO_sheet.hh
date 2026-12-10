/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * The sheet kernel as the rest of the curve editor calls it: its types and the functions
 * the editor's files share with it (GN3 of memo/geometry_nodes_port_plan.md). They were
 * declared in curve_intern.hh and editcurve_match.hh, which include this.
 */

#include <cstddef>
#include <string>

#include "BLI_function_ref.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

/* Sketch DNA is outside the namespace. */
struct Sketch;
struct SketchRegions;

namespace blender {

struct BPoint;
struct BezTriple;
struct Curve;
struct CurveHistRef;
struct CurveHistStep;
struct CurveOnSurf;
struct Nurb;
struct NurbTrim;
struct Object;

/* From curve_intern.hh. */

struct EdSSIPoint {
  float co[3];
  float uv_a[2];
  float uv_b[2];
  float n_a[3];
  float n_b[3];
};

struct EdSSIResult {
  EdSSIPoint *points;
  int count;
  bool closed;
  /** Further intersection curves. The tracer keeps every branch. */
  EdSSIResult *next;
};

void ed_ssi_result_free(EdSSIResult *result);

bool ed_surf_ssi_trace(
    Object *ob_a, Nurb *nu_a, Object *ob_b, Nurb *nu_b, EdSSIResult *result, const char **r_err);

void ed_surf_apply_end_clamp(Nurb *surf, int continuity, float tangent_scale);
void ed_surf_apply_end_clamps(Nurb *surf, int start, int end, float tangent_scale);
bool ed_surf_apply_guides(Nurb *surf, const Vector<Nurb *> &guides, float tol, const char **r_err);

void ed_surface_nurb_to_world(Nurb *nu, Object *ob);

Nurb *ed_nurb_new_surface(
    int pntsu, int pntsv, short orderu, short orderv, short flagu, short flagv);

/**
 * Whether a geometry node runs the kernel now: its bodies are curves outside of Main, so the
 * kernel makes no objects in Main, tags nothing and reports nothing.
 */
bool ed_sheet_in_node();

/** A surface object outside of Main, its curve outside of Main too, holding `nu`. */
Object *ed_sheet_node_surface_new(Nurb *nu, const char *name);

/** Free an object #ed_sheet_node_surface_new made, and its curve. */
void ed_sheet_node_surface_free(Object *ob);

/** Free a curve outside of Main the kernel worked on, with its topology epoch. */
void ed_sheet_node_curve_free(Curve *cu);

bool ed_sheet_is_body(const Object *ob);

/** #ed_sheet_build_feature_loops without the tag: for a body outside of Main. */
void ed_sheet_feature_loops(Object *ob, int side_count, Span<int> loop_sizes);

/** Clear every pointer `cu` has to `gone` (an object just freed, never followed). */
void ed_sheet_unlink_object(Curve *cu, const Object *gone);

/** One face of a sketch to extrude: exact curves of its outer loop and then of its holes. */
struct SketchFace {
  Vector<Nurb *> profiles;
  /**
   * Sketch entity uid of each curve in `profiles`, or 0 when that curve has none.
   * The same order as the walls an extrude builds from these curves.
   */
  Vector<int> wall_uids;
  /** Curves of the outer loop, then of each hole. */
  Vector<int> loop_sizes;
  float area = 0.0f;
  /** World-space point inside the face, on the sketch plane, away from its loops. */
  float inside[3] = {0.0f, 0.0f, 0.0f};
  /** World-space normal of the sketch plane. */
  float normal[3] = {0.0f, 0.0f, 1.0f};
  /** The picked sketch regions this face was merged from, as a construction step keeps them. */
  Vector<CurveHistRegion> sources;
  /** Free the curves. */
  void free();
};

/**
 * A face raised along its normal by a height that is zero on its boundary (R3-R5 of
 * memo/relief_plan.md): from the distance to its outline through a profile, or from a grayscale
 * image faded out toward the outline. #ed_sheet_relief_raise.
 */
struct SheetReliefParams {
  /** Full height; negative goes into the body. */
  float rise = 0.0f;
  /** How far in from the outline the profile reaches the full height; zero: as far as the
   * outline reaches (the whole region domes). For an image, the width of its fade. */
  float width = 0.0f;
  /** #CU_RELIEF_ROUND and so on. */
  int profile = 0;
  /** #CU_RELIEF_SOURCE_OUTLINE or #CU_RELIEF_SOURCE_IMAGE. */
  int source = 0;
  /** Grayscale image, its blur in pixels (zero: none), the height where it is black, and
   * whether white is low. */
  char image[1024] = "";
  float blur = 0.0f;
  float base = 0.0f;
  bool invert = false;
  /** World-space direction the image's X runs along; zero takes the face's own. */
  float image_x[3] = {0.0f, 0.0f, 0.0f};
  /**
   * The file a relative #image is relative to: the open file, put here where the parameters are
   * read (the kernel reads no file paths of its own). Not kept in a step.
   */
  char image_base[1024] = "";
};

/** What #ed_sheet_relief_raise did, for the report. */
struct SheetReliefReport {
  /** The highest the face went, and the width the profile was given. */
  float height = 0.0f;
  float width = 0.0f;
  /** Control rows of the raised face. */
  int rows_u = 0;
  int rows_v = 0;
  /** The step between two levels of the image, as a height; zero for no image. */
  float image_step = 0.0f;
};

/**
 * Raise `face_id` of the sheet body `ob` by `params`: the face gets a surface of its own, fitted
 * over its parameters so its trims and edges stay, and the faces around it are not touched. No
 * Boolean. \return 1, or -1 with `r_msg` and the body as it was.
 */
int ed_sheet_relief_raise(Object *ob,
                          int face_id,
                          const SheetReliefParams &params,
                          const char **r_msg,
                          SheetReliefReport *r_report = nullptr);

bool ed_sheet_relief_params_valid(const SheetReliefParams &params, const char **r_msg);

/**
 * The fade (R4): press the closed loops into `face_id` of `ob` (as
 * #ed_sheet_imprint_loops_pressed) and raise the region each loop made where `raise_loop` says so
 * (null: every one; a hole of a region stays down). All of it, or `ob` as it was. \return How many
 * regions rose.
 */
int ed_sheet_relief_fade(Object *ob,
                         int face_id,
                         const float *const *loops,
                         const int *counts,
                         int loop_num,
                         const Vector<int> *loop_breaks,
                         const bool *raise_loop,
                         const SheetReliefParams &params,
                         const char **r_msg,
                         SheetReliefReport *r_report = nullptr);

/**
 * World-space loops (flat, three floats a point) moved onto face `face_id` of `ob`, each point to
 * its nearest on the face: a sketch on the tangent plane of a curved face, projected onto it. A
 * planar face leaves them. False when the face is not on the body.
 */
bool ed_sheet_loops_onto_face(Object *ob, int face_id, Vector<Vector<float>> &loops);

/** The face of the sheet body `ob` whose middle lies furthest along the world direction `dir`. */
int ed_sheet_far_face(Object *ob, const float dir[3]);

/** The world direction of the X axis of the sketch `sketch_ob`; false when it is not a sketch. */
bool ed_sketch_axis_x(Object *sketch_ob, float r_x[3]);

int ed_sheet_ref_face_resolve(Object *ob, const CurveHistRef &ref);

/** How #ed_sketch_feature extrudes a sketch and what it does with the result. */
struct SketchFeatureParams {
  /** World-space extrude vector; its length is the depth. */
  float dir[3] = {0.0f, 0.0f, 1.0f};
  /** Distance along `dir` the extrude starts from the sketch plane. */
  float start = 0.0f;
  /** 0 new body, 1 union, 2 difference, 3 intersect with `target`. */
  int operation = 0;
  /**
   * Span `target` along `dir`. With `symmetric`, both sides of the sketch plane;
   * otherwise only the +`dir` side.
   */
  bool through_all = false;
  /** Blind extrude: half the depth each way. Through all: both sides of the body. */
  bool symmetric = false;
  /**
   * Emboss: the tool is the prism cut to the layer between the face the sketch is on, offset
   * by `face_from` and by `face_to` along its normal out of the body. The prism runs through
   * that layer whatever the depth. Zero `face_id` is a plain extrude.
   */
  Object *face_ob = nullptr;
  int face_id = 0;
  float face_from = 0.0f;
  float face_to = 0.0f;
  /** Draft of the walls in radians: positive narrows the extrude toward its far end. */
  float draft = 0.0f;
  /**
   * Replay of a new body: write that region into this object instead of making another one.
   * Null on a fresh extrude.
   */
  Object *reuse = nullptr;
  /** Which region to build. Negative builds every region. */
  int only_region = -1;
  /**
   * Replay: the regions a step recorded, built from instead of what is picked in the sketch now.
   * Empty on a fresh extrude and for steps from before regions were recorded.
   */
  Span<CurveHistRegion> regions;
  /** The depth when `dir` is zero and the extrude goes along the sketch normal. */
  float normal_depth = 1.0f;
  /**
   * In a node (#ed_sheet_in_node): where a new body's curve goes, outside of Main and in world
   * space. The caller owns it then. Null otherwise.
   */
  Curve **r_node_body = nullptr;
  /**
   * Height section of the extrude. 0 is a flat prism, 1 a dome that is full height at the
   * middle and meets the outline, 2 a ramp from one side of the outline to the other, 3 a flat
   * prism whose far face is raised by `pillow` (R3 of memo/relief_plan.md): walls the depth
   * high, then the pillow on top.
   */
  int section = 0;
  SheetReliefParams pillow;
};

/**
 * Through-all span of `target` along `unit`, measured from the sketch plane through
 * `plane_point`. `both` covers the body on both sides of the plane. One side starts at
 * `start_in` (usually 0) and runs toward +`unit`.
 * `ok` is false when the body cannot be measured, or it does not lie on that side.
 * `reach` is the body's extent along `unit`, or 0 when nothing was measured.
 */
struct SketchFeatureSpan {
  bool ok = false;
  bool measured = false;
  float start = 0.0f;
  float depth = 0.0f;
  float reach = 0.0f;
};

SketchFeatureSpan ed_sketch_feature_through_span(
    Object *target, const float plane_point[3], const float unit[3], float start_in, bool both);

/** What #ed_sketch_feature_run leaves for its caller to report, store or record. */
struct SketchFeatureRunInfo {
  /** It went through every region, rather than stopping before the first. */
  bool ran = false;
  /** A pillow section was raised, as `relief` says. */
  bool raised = false;
  SheetReliefReport relief;
  /** How many closed regions the sketch has, 0 when it was not read. */
  int region_count = 0;
};

/**
 * #ed_sketch_feature as a replay and a node run it (GN2 of memo/geometry_nodes_port_plan.md):
 * a new body goes into `params.reuse` (or `params.r_node_body`), every body it extrudes is made
 * and freed outside of Main, and nothing is tagged, reported or recorded.
 */
int ed_sketch_feature_run(Object *sketch_ob,
                          Object *target,
                          const SketchFeatureParams &params,
                          const char **r_msg,
                          SketchFeatureRunInfo *r_info = nullptr);

/** Sheet boolean of `sheet` with one tool body, as #SURFACE_OT_sheet_boolean does it. */
int ed_sheet_boolean_tool(Object *sheet, Object *tool, int op_type, const char **r_msg);

/** Whether the world-space point `co` lies inside the body of the sheet. */
bool ed_sheet_contains_world(Object *sheet, const float co[3]);

/** Where a ray meets a sheet face. All vectors are in world space. */
struct SheetFaceHit {
  int face_id = 0;
  /** Ray parameter of the hit: `orig + dir * t`. */
  float t = 0.0f;
  /** On the face: on its plane for a planar face, else on the surface at `uv`. */
  float co[3] = {0.0f, 0.0f, 0.0f};
  /** Unit normal out of the body, or toward the ray origin on an open sheet. */
  float normal[3] = {0.0f, 0.0f, 1.0f};
  /** The carrier of the face is a plane, and `co` and `normal` are its exact plane. */
  bool planar = false;
  /** Normalized UV on the carrier of the face. */
  float uv[2] = {0.0f, 0.0f};
  /** Unit direction of the straight edge of the face nearest to `co`, when it has one. */
  bool has_edge_dir = false;
  float edge_dir[3] = {1.0f, 0.0f, 0.0f};
};

/**
 * First face of the sheet `sheet` the world-space ray meets, leaving out trimmed away parts of
 * its carrier. False when the ray misses or the object has no sheet faces.
 */
bool ed_sheet_ray_face(Object *sheet,
                       const float orig[3],
                       const float dir[3],
                       SheetFaceHit *r_hit);

/**
 * A point inside face `face_id` of `sheet` and the normal out of the body there, in world
 * space: where a handle on the face goes and which way a pull moves it. False without the face.
 */
bool ed_sheet_face_frame(Object *sheet, int face_id, float r_co[3], float r_normal[3]);

/**
 * #ed_sheet_imprint_loops, and the face each loop became goes into `r_inner_faces`: the region
 * inside the cut, which is the one a pull raises. When `loop_breaks` is provided, each
 * loop uses exactly those source-span starts; no sampled corners are inferred. A nonzero
 * `step_id` stamps that step on the faces the cuts make (#CU_SHEET_SRC_SKETCH, loop number
 * plus one), so a later step can name them again after a replay.
 */
/**
 * Press one polyline into face `face_id`. Points are world space, `count` of them, xyz packed.
 * A closed ring uses the loop imprint; an open chain must end on the face boundary. New straight
 * spans and circular spans are noted as lines and circles. 0 and `r_err` on failure, and the
 * sheet is unchanged.
 */
int ed_sheet_imprint_polyline(Object *ob,
                              int face_id,
                              const float *pts,
                              int count,
                              bool closed,
                              const char **r_err);

int ed_sheet_imprint_loops_pressed(Object *ob,
                                   int face_id,
                                   const float *const *loops,
                                   const int *counts,
                                   int loop_num,
                                   const char **r_err,
                                   Vector<int> *r_inner_faces,
                                   const Vector<int> *loop_breaks = nullptr,
                                   int step_id = 0);

/**
 * A new closed sheet body between the offsets `lo` and `hi` (along the normal out of the body)
 * of the carrier of `face_id`, over the part of it the world-space points project to, with
 * room around them, outside of Main (#ed_sheet_node_surface_free frees it). Null with `r_msg`
 * set when the face cannot be offset there.
 */
Object *ed_sheet_face_slab(
    Object *sheet, int face_id, Span<float3> world_pts, float lo, float hi, const char **r_msg);

/**
 * Write the kinds of what an extrude made on `ob`: from the surface `first_nu` on,
 * `wall_count` walls (a profile moved along the extrude) and then `cap_count` planar caps,
 * and the edges between them.
 */
void ed_sheet_note_extrusion(
    Object *ob, int first_nu, int wall_count, int cap_count, Span<int> wall_uids = {});

/** The whole sheet of `cu` was dropped at once: the topology log starts from nothing. */
void ed_sheet_delta_reset(Curve *cu);

void ed_sheet_drop_nurb(Object *ob, int nu_index);

/**
 * Keep only the faces `keep` of `ob`, which are sewn again and lose their shares; the rows of
 * what went go, and an edge curve whose other face went keeps a line or circle kind, else is a
 * free curve.
 */
void ed_sheet_keep_faces(Object *ob, Span<int> keep);

/**
 * Of the extrusion #ed_sheet_note_extrusion named on `ob`, `walls` walls and two caps, keep the
 * start cap alone: a planar sheet (GN10a). `number` is its place among the faces of one planar
 * sheet, which its rows tell apart. False when there is no start cap.
 */
bool ed_sheet_planar_cap(Object *ob, int walls, int number);

/**
 * Copy the faces of `src` into `dst`, in the same space, with their rows. False when the
 * topology of `src` cannot be copied as it is; `dst` is then as it was.
 */
bool ed_sheet_take_body(Object *dst, Object *src);

/**
 * #CurveHistInput.role of a #CU_HIST_SHEET_PATCH step. Its inputs are all the sheet itself:
 * #CurveHistInput.nu_index is an edge id of the hole, with its level in
 * #CurveHistInput.continuity, or the id of a face the patch made.
 */
enum {
  ED_HIST_ROLE_SHEET_EDGE = 0,
  ED_HIST_ROLE_SHEET_FACE = 1,
  /** The inside body of a sheet Split. The other inputs are the cutting tools. */
  ED_HIST_ROLE_SHEET_INSIDE = 2,
  /** A face/curve input to a UVN Deform history step. */
  ED_HIST_ROLE_DEFORM_REFERENCE = 3,
  ED_HIST_ROLE_DEFORM_TARGET = 4,
  ED_HIST_ROLE_ARRAY_PATH = 5,
};

/**
 * #CurveHistInput.continuity of a sheet patch hole edge: the level asked for (bits 0-1), and the
 * edge's own non-G1 / non-G2 marks from before the patch, which a run may add to and a re-run
 * puts back first.
 */
enum {
  ED_HIST_SHEET_LEVEL = 3,
  ED_HIST_SHEET_NON_G1 = 1 << 2,
  ED_HIST_SHEET_NON_G2 = 1 << 3,
};

/**
 * Name `region` of `regions` the way a construction step keeps it (#CurveHistRegion): the curves
 * of its loops and a point inside it, in sketch coordinates.
 */
void ed_sketch_region_key(const Sketch *sk,
                          const SketchRegions *regions,
                          int region,
                          CurveHistRegion &r_key);

/** The region of `regions` that `key` names, or -1 when it is gone. */
int ed_sketch_region_find(const Sketch *sk,
                          const SketchRegions *regions,
                          const CurveHistRegion &key);

/* From editcurve_match.hh. */

/**
 * Point and derivatives through order 3 for one NURBS sample.
 * Orders 0-2 are available here so a G3 row can be built, but match/blend
 * still prefer #BKE_nurb_eval_surface for those orders when its span is valid.
 * This evaluator is not #BKE_nurb_eval_surface: degree is `order - 1`.
 */
struct EdNurbDeriv3 {
  float point[3];
  float du[3];
  float dv[3];
  float duu[3];
  float duv[3];
  float dvv[3];
  float duuu[3];
  float duuv[3];
  float duvv[3];
  float dvvv[3];
};

bool ED_nurb_eval_surface_d3(const Nurb *nu, float u, float v, EdNurbDeriv3 *out);

/** Global curve basis at `u`. `basis` has `npts` entries. */
bool ED_nurb_curve_basis(float u, int npts, int order, const float *knots, float *basis);

/** Open boundary sides of a surface. An open exterior trim replaces the parameter edges. */
int ED_patch_list_sides(Nurb *nu, int *sides, int capacity);

/** World-space point and outward cross-derivatives. `d1` and `d2` may be null. */
bool ED_patch_sample_side(
    Object *ob, Nurb *nu, int side, float t, float p[3], float d1[3], float d2[3]);

/**
 * Control rows for one edge, same construction as match and blend.
 * Samples are packed xyz, `na` of them, at the along-edge Greville parameters.
 * `d1_xyz` to `d3_xyz` are already scaled to parametric derivatives; G3 needs `d3_xyz`.
 * `rows_xyz` receives `(continuity + 1) * na` points, row 0 on the boundary.
 */
bool ED_patch_fit_cross_rows(const Nurb *nu,
                             bool cross_u,
                             bool at_end,
                             int continuity,
                             const float *pos_xyz,
                             const float *d1_xyz,
                             const float *d2_xyz,
                             int na,
                             float *rows_xyz,
                             const char **r_err,
                             const float *d3_xyz = nullptr);

/**
 * Thin-plate NURBS over one closed loop of 3 to 16 polylines, tangent to the faces
 * across the loop. `counts[i]` is the number of points of boundary `i`. `pos_xyz[i]` is
 * xyz packed, and `cross_xyz[i]` is a tangent of the face across the seam at each of those
 * points that crosses the boundary. The last point of each boundary meets the first of
 * the next. The surface is parametrized by the projection of the loop onto its mean
 * tangent plane and runs past the loop on every side, so the loop is its trim.
 * `r_dev`, when given, gets the largest distance and the largest normal angle (radians)
 * from the loop. The result is null when the loop cannot be filled.
 */
Nurb *ED_patch_fill_loop(const int *counts,
                         const float *const *pos_xyz,
                         const float *const *cross_xyz,
                         int nbounds,
                         const char **r_err,
                         float r_dev[2] = nullptr);

/**
 * Four-sided patch over a hole of \a ob bounded by whole sides of four of its faces, in the order
 * around the hole: `ends[i]` are the world positions where edge `i` starts and ends, and
 * `levels[i]` its G0 / G1 / G2. The patch's four sides are those edges (the tensor patch of
 * #SURFACE_OT_patch_fill with hard boundary rows), in world space. `r_dev`, when given, gets the
 * largest distance and normal angle (radians) at the edges. Null when it cannot be made.
 */
Nurb *ED_patch_fill_sides(Object *ob,
                          Nurb *const faces[4],
                          const float ends[4][2][3],
                          const int levels[4],
                          const char **r_err,
                          float r_dev[2] = nullptr);

}  // namespace blender
