/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Declarations of every function in the shell fragments, so a fragment may call one defined in another.
 * Included by sheet_kernel.cc.
 */
#pragma once

#include "sheet_shell_types.inc"

static void sheet_orient_faces(Curve *cu);
static void sheet_sense_to_draw(Curve *cu);

/* The kinds of carriers and curves: sheet_kind.inc. */
static void sheet_carriers_ensure(Curve *cu);
static void carrier_translate(CurveSheetCarrier *carrier, const float3 &d);
static void curve_set_line(
    CurveSheetCurve *curve, const float3 &origin, const float3 &dir, float tol, short flag);
static void curve_set_intersection(
    CurveSheetCurve *curve, int support_a, int support_b, float tol, short flag);
/** The exact LINE or CIRCLE where the two supports of `curve` meet; false when they do not. */
static bool curve_from_supports(Curve *cu, CurveSheetCurve *curve);
static void curve_kind_copy(CurveSheetCurve *dst, const CurveSheetCurve *src);
static void curve_kind_clear(CurveSheetCurve *curve);
static void curve_kind_translate(CurveSheetCurve *curve, const float3 &d);
static void curve_kind_join(Curve *cu,
                            CurveSheetCurve *curve,
                            const CurveSheetCurve &a,
                            const CurveSheetCurve &b);

static void sheet_orient_faces(Curve *cu);

static void sheet_sense_to_draw(Curve *cu);

static void sheet_carriers_ensure(Curve *cu);

static void carrier_translate(CurveSheetCarrier *carrier, const float3 &d);

static void curve_set_line( CurveSheetCurve *curve, const float3 &origin, const float3 &dir, float tol, short flag);

static void curve_set_intersection( CurveSheetCurve *curve, int support_a, int support_b, float tol, short flag);

static bool curve_from_supports(Curve *cu, CurveSheetCurve *curve);

static void curve_kind_copy(CurveSheetCurve *dst, const CurveSheetCurve *src);

static void curve_kind_clear(CurveSheetCurve *curve);

static void curve_kind_translate(CurveSheetCurve *curve, const float3 &d);

static void curve_kind_join(Curve *cu, CurveSheetCurve *curve, const CurveSheetCurve &a, const CurveSheetCurve &b);

static int ring_winding_axis(const Nurb *nu, const Vector<float> &uv);

static void drop_end_kinks(Curve *cu, Vector<float> &pts, Vector<int> &breaks, Vector<int> *point_vertex_ids = nullptr);

static void face_inside_point_scan(Curve *cu, int face_id, float co[3]);

static bool sheet_dissolve_vertex(Curve *cu, int vert);

static bool sheet_pull_solid(Object *ob, CurveSheetFace *face, float distance, const char **r_err);

static bool sheet_pull_cylinder(Object *ob, CurveSheetFace *face, float distance, const char **r_err);

/** Move a face of a solid along `dir` by `distance`; a pull is this with `dir` = the normal. */
static bool sheet_pull_solid_dir(Object *ob, CurveSheetFace *face, float3 dir, float distance, const char **r_err);

/** Before and after an edit that changes patches. Defined in sheet_patch_settle.inc. */
static void sheet_patches_as_quads(Curve *cu, Span<int> face_ids);
static void sheet_patches_settle(Object *ob, Curve *before);

static void curve_set_circle(CurveSheetCurve *curve, const float3 &center, const float3 &axis, float radius, float tol, short flag);

static bool face_section(Curve *cu, const CurveSheetFace *face, const FilletSweep &sw, float tol, FilletFaceSection &r_fs);

static bool face_runs_along(Curve *cu, const CurveSheetFace *face, const float3 &dir, float tol);

static bool coedge_line(Curve *cu, const CurveSheetEdge *edge, const float3 &p0, const float3 &p1, float flat, float3 &r_t);

static void carrier_set_fillet(Curve *cu, CurveSheetCarrier *carrier, const FilletSweep &sw, const FilletSection &sec);

static void curve_set_spring( Curve *cu, CurveSheetCurve *curve, const FilletSweep &sw, const FilletSection &sec, float v);

static void curve_set_section( Curve *cu, CurveSheetCurve *curve, const FilletSweep &sw, const FilletSection &sec, float s);

static constexpr float SHEET_EXTEND = 0.537f;

static void clear_sheet_trims(Nurb *nu);

static void write_sheet_trim(Nurb *nu, const Vector<float> &uv, int trim_type);

static void side_uv_at(int side, float t, float &u, float &v);

static int outer_loop_id(Curve *cu, int face_id);

static void append_uv(Vector<float> &uv, float u, float v);

static void edge_to_uv(Curve *cu, Nurb *nu, const CurveSheetEdge *edge, Vector<float> &uv);

static void loop_uv_onto_seam_side(const Nurb *nu, Vector<float> &uv);

static void loop_to_uv(Curve *cu, Nurb *nu, int loop_id, Vector<float> &uv);

static bool pcurve_to_uv(Curve *cu, int curve_id, Vector<float> &uv);

static bool uv_span_small(const Vector<float> &uv);

static float loop_project_quad(Curve *cu, Nurb *nu, int loop_id, Vector<float> &uv);

static bool uv_point_in_loop(const Vector<float> &loop, const float u, const float v);

static float uv_loop_area(const Vector<float> &loop);

static void carrier_outline_bands(const Nurb *nu, Vector<Vector<float>> &loops, Vector<bool> &loop_imprint);

static Vector<Vector<float>> carrier_outline(Curve *cu, Nurb *nu, const Vector<int> &faces, bool *r_whole);

static void write_outline_trims(Nurb *nu, const Vector<Vector<float>> &loops, const Vector<Vector<float>> &holes);

static bool sheet_periodic_band_outlines(Curve *cu, Nurb *nu, const int face_id, Vector<Vector<float>> &r_outlines);

static int split_edge_at_point(Curve *cu, CurveSheetEdge *edge, const float p[3]);

static CurveSheetEdge *make_span_edge(Curve *cu, int loop_id, int face_id, int nu_index, int vert_a, int vert_b, int surf_curve_id);

static int sheet_pcurve(Curve *cu, Object *ob, Nurb *nu, const Vector<float> &uv);

static bool imprint_curve(Curve *cu, Nurb *nu, const Span<float3> co, CurveSheetEdge *fwd, CurveSheetEdge *rev, SheetIntersectionTable *table, const Span<SheetIntersectionUse> uses, const int first, const int last);

static Vector<int> imprint_split_points(const Vector<float> &pts,
                                        const Span<int> breaks,
                                        const bool closed,
                                        const bool infer_corners);

static int ring_winding_axis(const Nurb *nu, const Vector<float> &uv);

static bool coedge_mean_across(Curve *cu, Nurb *nu, const CurveSheetEdge *edge, int other, float &r_at);

static int imprint_belt(Object *ob, CurveSheetFace *src, Nurb *nu, const Vector<float> &pts, const Vector<float> &uv, const Span<int> at, const Span<int> verts, const int pcurve, const int winding, SheetIntersectionTable *table, const Span<SheetIntersectionUse> segment_uses);

static bool imprint_periodic_pair(Object *ob, const int nu_index, const Vector<float> &pts_a, const Vector<float> &pts_b);

static int imprint_closed(Object *ob,
                          int face_id,
                          const Vector<float> &pts,
                          const Span<int> breaks,
                          const Span<int> point_vertex_ids,
                          SheetIntersectionTable *table,
                          const Span<SheetIntersectionUse> segment_uses,
                          const bool source_breaks);

static float cross2(const float2 &a, const float2 &b);

static void extend_cut_end(Curve *cu, const CurveSheetFace *face, const int loop_id, Vector<float> &pts, const bool at_start);

static bool imprint_open(Object *ob, int face_id, const Vector<float> &pts_in, const Span<int> breaks_in, const Span<int> point_vertex_ids, SheetIntersectionTable *table, const Span<SheetIntersectionUse> segment_uses);

static void drop_end_kinks(Curve *cu, Vector<float> &pts, Vector<int> &breaks, Vector<int> *point_vertex_ids);

static int face_cycles(Curve *cu, const int face_id);

static CurveSheetEdge *face_edge_near(Curve *cu, const int face_id, const float3 &p, const float tol);

static bool imprint_loop_cuts_arranged(Object *ob, const int face_id, Vector<LoopCut> &cuts, bool *r_attempted, SheetIntersectionTable *table, bool allow_single_branch = true);

static bool imprint_loop_cuts(Object *ob, const int face_id, Vector<LoopCut> &cuts, bool *r_rejected, SheetIntersectionTable *table, bool allow_single_branch = true);

static int imprint_points(Object *ob,
                          int face_id,
                          const Vector<float> &pts,
                          bool closed,
                          const Span<int> breaks,
                          const Span<int> point_vertex_ids,
                          SheetIntersectionTable *table,
                          const Span<SheetIntersectionUse> segment_uses,
                          const bool source_breaks);

static void face_inside_point_scan(Curve *cu, int face_id, float co[3]);

static bool nu_listed(const Vector<int> &ids, int nu_index);

static bool nurb_bbox_overlap(const Nurb *a, const Nurb *b, float pad);

static NurbRegion nurb_region(Curve *cu, const int nu_index);

static void nurb_ray_hit_times_region(Nurb *nu, const NurbRegion &region, const float orig[3], const float dir[3], Vector<float> &times);

static int merge_seam_vertex(Curve *cu, const int endpoint_vert_id, const float3 &point, const float tolerance);

static int nearest_sample_index(const Span<float3> co, const float3 &p);

static bool sheet_intersections_prepare_segments(Curve *cu, const Vector<SheetCut> &cuts, SheetIntersectionTable &r_segments);

static void reverse_pts(Vector<float> &pts);

static void append_pts(Vector<float> &dst, const Vector<float> &src);

static void weld_corner(Vector<float> &a, const Vector<float> &b, const float weld);

static float cut_end_dist(const Vector<float> &a, bool a_end, const Vector<float> &b, bool b_end);

static int imprint_cuts(Object *ob, Vector<SheetCut> &cuts, SheetIntersectionTable *table);

static bool nu_plane(Curve *cu, const int nu_index, float3 &r_normal, float3 &r_origin);

static Vector<CurveSheetEdge *> nu_coedges(Curve *cu, const int nu_index);

static float coedges_distance(Curve *cu, const Span<CurveSheetEdge *> edges, const float3 &p);

static Vector<CoplanarPair> coplanar_pairs(Curve *cu, const Vector<int> &body_a, const Vector<int> &body_b);

static void coplanar_cuts(Curve *cu, const int from_nu, const int onto_nu, Vector<SheetCut> &cuts);

static Vector<Vector<float>> clip_cut_to_faces(Curve *cu,
                                               const int nu_index,
                                               const Vector<float> &pts,
                                               bool &r_closed,
                                               bool check_domain = false,
                                               bool probe_intervals = false);

static bool cut_on_border(Curve *cu,
                          const int nu_index,
                          const Vector<float> &pts,
                          bool check_spans = false,
                          int other_nu = -1);

static bool coplanar_overlap(Curve *cu, const int face_id, const Span<CoplanarPair> pairs, const Vector<int> &body_a, const Vector<int> &body_b, bool &r_same);

static bool face_within_body(Curve *cu, const int face_id, const Vector<int> &body);

static void heal_kept_rings(Curve *cu, const int first_id);

static bool face_out_plane(Curve *cu, CurveSheetFace *face, float3 &r_normal, float3 &r_origin);

static bool grow_plane_patch(Curve *cu, const int nu_index, const float3 &plane_n, const Span<CurveSheetEdge *> extra);

static void face_rebuild_loops(Curve *cu, CurveSheetFace *face, const float3 &out_n);

static int merge_coplanar_faces(Object *ob,
                                const int selected_edge = 0,
                                const bool same_carrier_only = false);

static bool sheet_mass_volume(Curve *cu, double &r_volume);

static float carrier_loop_area(Curve *cu, const int nu_index);

static double sheet_signed_volume(Curve *cu, const Span<int> sense);

static void sheet_orient_faces(Curve *cu);

static void sheet_sense_to_draw(Curve *cu);

static int copy_body(Object *sheet,
                     Object *src,
                     Vector<int> &new_indices,
                     const bool flip,
                     const bool preserve_topology,
                     const bool finite_sheet = false);

static int sheet_boolean_with(Object *sheet, Object *tool, const Vector<int> &base, const int op_type, const char **r_msg, SheetProfileSources *carry = nullptr);

static void offset_nurb(Nurb *nu, float distance);

static void sheet_detach_shared(Object *ob);

static void reproject_face_edges(Object *ob, int face_id);

void ed_sheet_drop_nurb(Object *ob, int nu_index);

static bool nurb_plane(const Nurb *nu, const float tol, float3 &r_normal);

static bool fillet_face_section(const Nurb *nu, const float3 &t, const float3 &origin, const float tol, FilletFaceSection &r_fs);

static bool line_face_newton(const Nurb *nu, const float3 &orig, const float3 &dir, float &lambda, float2 &uv);

static bool line_face_hit(const Nurb *nu, const float3 &orig, const float3 &dir, const float want, float &r_lambda, float2 &r_uv);

static void curve_insert_sample(Curve *cu, CurveSheetCurve *curve, const float3 &p);

static Vector<CurveSheetEdge *> loop_path(Curve *cu, const int loop_id, const int v_from, const int v_to, const CurveSheetEdge *preferred);

static bool sheet_dissolve_vertex(Curve *cu, const int vert);

static bool fillet_solve_section(const FilletFaceSection &sa, const FilletFaceSection &sb, const float3 &da, const float3 &db, const float radius, const bool chamfer, FilletSection &r_sec, const char **r_err);

static bool sheet_fillet_one(Object *ob, CurveSheetEdge *edge, const float radius, const bool chamfer, const char **r_err);

static bool sheet_pull_solid(Object *ob, CurveSheetFace *face, const float distance, const char **r_err);
