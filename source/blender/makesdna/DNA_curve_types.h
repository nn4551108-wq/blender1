/* SPDX-FileCopyrightText: 2001-2002 NaN Holding BV. All rights reserved.
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup DNA
 */

#pragma once

#include "DNA_ID.h"
#include "DNA_curve_enums.h"
#include "DNA_defs.h"
#include "DNA_listBase.h"
#include "DNA_object_types.h"

#include "BLI_map.hh"

#include <optional>

namespace blender {

struct AnimData;
struct Curves;
struct CurveProfile;
struct EditFont;
struct GHash;
struct Key;
struct Material;
struct Object;
struct VFont;
struct Nurb;

namespace draw {
struct CurveBatchCache;
}

/* These two Lines with # tell `makesdna` this struct can be excluded. */
#
#
struct BevPoint {
  float vec[3], tilt, radius, weight, offset;
  /** 2D Only. */
  float sina, cosa;
  /** 3D Only. */
  float dir[3], tan[3], quat[4];
  short dupe_tag;
};

/* These two Lines with # tell `makesdna` this struct can be excluded. */
#
#
struct BevList {
  struct BevList *next, *prev;
  int nr, dupe_nr;
  /** Cyclic when set to any value besides -1. */
  int poly;
  int hole;
  /** Set when the winding direction is reversed. */
  bool reversed;
  int charidx;
  int *segbevcount;
  float *seglen;
  BevPoint *bevpoints;
};

/**
 * Keyframes on F-Curves (allows code reuse of Bezier eval code) and
 * Points on Bezier Curves/Paths are generally BezTriples.
 *
 * \note #BezTriple.tilt location in struct is abused by Key system.
 *
 * \note vec in BezTriple looks like this:
 * - vec[0][0] = x location of handle 1
 * - vec[0][1] = y location of handle 1
 * - vec[0][2] = z location of handle 1 (not used for FCurve Points(2d))
 * - vec[1][0] = x location of control point
 * - vec[1][1] = y location of control point
 * - vec[1][2] = z location of control point
 * - vec[2][0] = x location of handle 2
 * - vec[2][1] = y location of handle 2
 * - vec[2][2] = z location of handle 2 (not used for FCurve Points(2d))
 */
struct BezTriple {
  float vec[3][3];
  /** Tilt in 3D View. */
  float tilt;
  /** Used for softbody goal weight. */
  float weight;
  /** For bevel tapering & modifiers. */
  float radius;

  /** Ipo: interpolation mode for segment from this BezTriple to the next. */
  eBezTriple_Interpolation ipo;

  /** H1, h2: the handle type of the two handles. */
  eBezTriple_Handle h1, h2;
  /** F1, f2, f3: used for selection status. */
  eBezTriple_Flag f1, f2, f3;

  /**
   * Hide is used to indicate whether BezTriple is hidden (3D).
   *
   * \warning For #FCurve this is used to store the key-type, see #BEZKEYTYPE.
   */
  char hide;

  /** Easing: easing type for interpolation mode. */
  eBezTriple_Easing easing;
  /** BEZT_IPO_BACK. */
  float back;
  /** BEZT_IPO_ELASTIC. */
  float amplitude, period;

  /** Used during auto handle calculation to mark special cases (local extremes). */
  eBezTriple_Auto_Type auto_handle_type;
  char _pad[3];
};

/**
 * Provide access to Keyframe Type info #eBezTriple_KeyframeType in #BezTriple::hide.
 * \note this is so that we can change it to another location.
 */
#define BEZKEYTYPE(bezt) (eBezTriple_KeyframeType((bezt)->hide))
#define BEZKEYTYPE_LVALUE(bezt) ((bezt)->hide)

/**
 * \note #BPoint.tilt location in struct is abused by Key system.
 */
struct BPoint {
  float vec[4];
  /** Tilt in 3D View. */
  float tilt;
  /** Used for softbody goal weight. */
  float weight;
  /** F1: selection status, hide: is point hidden or not. */
  uint8_t f1;
  char _pad1[1];
  short hide;
  /** User-set radius per point for beveling etc. */
  float radius;
  char _pad[4];
};

typedef struct NurbTrim {
  /* Must match #Link: forward pointer first. BLI_addtail writes that layout.
   * `prev, next` made nt->next the back-link, so copies kept only trims.first. */
  struct NurbTrim *next, *prev;
  ListBaseT<Nurb> nurb_list = {
      nullptr, nullptr}; /* A list of Nurb objects that define the trim when concatenated (implicit
                            lines connect discontinuous endpoints) */
  short type; /* CU_TRIM_EXTERIOR (AND), CU_TRIM_INTERIOR (SUB), CU_TRIM_ISLAND (ADD) */
  short flag; /* SELECT */
  short _pad[2];
  void *parent_nurb; /* Pointer to the parent Nurb that owns this trim */
  /**
   * Same value as #Curve.fillet_owner for the fillet or chamfer that wrote this loop.
   * Zero is legacy data, or a trim that no fillet owns.
   */
  int owner_id;
  /**
   * #CurveOnSurf.curve_id this loop was sampled from.
   * Zero means the loop has no curve-on-surface source. Does not replace #owner_id.
   */
  int surf_curve_id;
} NurbTrim;

/**
 * A curve that lives in a host surface's UV domain.
 * Same persistence weight as #NurbTrim: stored on the #Curve, written, copied, and freed with it.
 * 3D positions are a runtime cache filled by sampling these UV points through
 * #BKE_nurb_eval_surface. Trim loops are a sampled cache of this curve, not the editable source.
 */
typedef struct CurveOnSurf {
  struct CurveOnSurf *next, *prev;
  /** Host surface object. Weak link, walked in #curve_foreach_id. */
  struct Object *host;
  /** Index of the host #Nurb. Negative when the host spline is unknown. */
  int host_nu_index;
  /** Stable id. #NurbTrim.surf_curve_id points here. Zero is unset. */
  int curve_id;
  /** Same identity as #NurbTrim.owner_id when a fillet or boolean owns this curve. */
  int owner_id;
  short flag;
  /** #CU_TRIM_EXTERIOR or #CU_TRIM_INTERIOR when this curve feeds a trim cache. Zero otherwise. */
  short trim_type;
  char name[64];
  /** UV-domain NURBS. Point X/Y are normalized surface parameters. */
  ListBaseT<Nurb> nurb_list = {nullptr, nullptr};
  /** Runtime 3D samples, three floats each. Not written. */
  float *disp_co;
  int disp_count;
  char _pad[4];
} CurveOnSurf;

/**
 * One face of a sheet stored on this #Curve.
 * `nu_index` is the surface #Nurb in #Curve.nurb. Curves (`pntsv <= 1`) are not faces.
 */
typedef struct CurveSheetFace {
  struct CurveSheetFace *next, *prev;
  int face_id;
  int nu_index;
  short flag;
  /** #CU_SURF_ROLE_UNSET and so on: what the face is for, which sets the continuity asked of it.
   */
  char role;
  char _pad_role;
  float tolerance;
  /** #CurveSheetCarrier.carrier_id of the surface this face lies on. Zero until assigned. */
  int carrier_id;
  /**
   * +1 when the face points along the normal of its carrier, -1 against it. The normal of a
   * carrier is the one of its #Nurb (dU x dV). Zero until the sheet is oriented.
   */
  short sense;
  short _pad2;
} CurveSheetFace;

/**
 * The surface one or more sheet faces lie on. The analytic description is the source; the
 * #Nurb at `nu_index` evaluates and draws it, also for an analytic kind.
 *
 * PLANE: `origin` on the plane, unit `normal`, pointing the way the normal of the #Nurb does.
 * CYLINDER: `origin` on the axis, unit `axis`, `radius`.
 * CONE: `origin` on the axis, unit `axis`, `radius` at `origin`, half angle `angle`: the
 * radius at `origin + axis * h` is `radius + h * tan(angle)`.
 * SPHERE: `origin` at the center, `radius`.
 * TORUS: `origin` at the center, unit `axis`, major `radius`, minor `radius2`.
 */
typedef struct CurveSheetCarrier {
  struct CurveSheetCarrier *next, *prev;
  int carrier_id;
  /** The #Nurb that evaluates this carrier. Same as #CurveSheetFace.nu_index of its faces. */
  int nu_index;
  /** #CU_SHEET_CARRIER_UNKNOWN and so on. */
  short kind;
  /** #CU_SHEET_CARRIER_GUESSED, #CU_SHEET_CARRIER_UNBOUNDED_U, #CU_SHEET_CARRIER_UNBOUNDED_V. */
  short flag;
  short sense_pad[2];
  double origin[3];
  double axis[3];
  double normal[3];
  double radius;
  double radius2;
  double angle;
  /** How far the #Nurb may lie off the analytic surface. */
  double tol;
} CurveSheetCarrier;

/** Outer boundary or a hole loop of one sheet face. */
typedef struct CurveSheetLoop {
  struct CurveSheetLoop *next, *prev;
  int loop_id;
  int face_id;
  short kind;
  short flag;
  int _pad;
} CurveSheetLoop;

/**
 * One edge of a sheet loop, in the curve object's local space.
 * Parameter sides are 0..3. A negative side is a trim-boundary edge used to
 * attach a patch without treating the rectangular parameter hull as the hole.
 */
typedef struct CurveSheetEdge {
  struct CurveSheetEdge *next, *prev;
  int edge_id;
  int loop_id;
  int face_id;
  int nu_index;
  int partner_edge_id;
  int shared_edge_id;
  short side;
  short flag;
  float tolerance;
  float a[3];
  float b[3];
  char continuity;
  /** Nonzero when this coedge runs from the last sample of its #CurveSheetCurve to the first. */
  char reversed;
  char _pad[6];
  /** #CurveSheetVertex.vert_id. Zero means the edge has not been given vertices yet. */
  int vert_a_id;
  int vert_b_id;
  /** #CurveOnSurf.curve_id of this edge's pcurve. Zero for a pure parameter side. */
  int surf_curve_id;
  /** #CurveSheetCurve.curve_id this coedge lies on. Zero until the sheet is sewn. */
  int curve_id;
  /**
   * Parameter span along #side. (0, 0) means the full side, so old files stay intact.
   * A split stores the two halves here instead of stretching back to the whole side.
   */
  float t0;
  float t1;
  /** Position in the loop walk: `vert_b_id` of one coedge is `vert_a_id` of the next. */
  int loop_order;
  int _pad_order;
  /**
   * A fillet set on this edge and not made yet (A4 of memo/local_ops_api_plan.md): what
   * #SURFACE_OT_sheet_blends_fix makes. `blend_kind` is 0 for none, else one plus the
   * profile (0 fillet, 1 chamfer). `blend_radius` is the radius or the first chamfer distance,
   * `blend_distance_b` the second, `blend_setback` how far it stops short of a corner of three or
   * more fillets (zero: as the corner needs). Both coedges of the edge hold it.
   */
  char blend_kind;
  char _pad_blend[3];
  float blend_radius;
  float blend_distance_b;
  float blend_setback;
} CurveSheetEdge;

/**
 * The 3D curve of one sheet edge. The coedges on either side of the edge both
 * reference it, so the two faces share one boundary instead of two that happen
 * to be close.
 *
 * `co` samples the curve in the object's local space. `uv_a` and `uv_b` are the
 * same samples on the faces of `coedge_a` and `coedge_b`, in normalized UV of each
 * face's surface. Trims and tessellation of both faces go through these samples.
 */
typedef struct CurveSheetCurve {
  struct CurveSheetCurve *next, *prev;
  int curve_id;
  /** #CurveSheetVertex.vert_id at the first and the last sample. Equal for a closed curve. */
  int vert_a_id;
  int vert_b_id;
  /** #CurveSheetEdge.edge_id of the coedges. Zero for an unused slot. */
  int coedge_a;
  int coedge_b;
  int co_num;
  short flag;
  short _pad;
  /** Largest distance between `co` and either face at its UV samples. */
  float tolerance;
  float *co;
  float *uv_a;
  float *uv_b;
  /** Keeps the doubles below 8-byte aligned with 4-byte pointers too. */
  void *_pad_ptr;
  /**
   * The exact curve; `co`, `uv_a` and `uv_b` are its cache. Zero (UNKNOWN) in old files.
   * LINE: `curve_origin + curve_dir * t`. CIRCLE: around `curve_origin` in the plane normal
   * to `curve_dir`, turning positively around it, `t` the angle from `normalize(curve_dir x Z)`,
   * or from `normalize(curve_dir x X)` when `curve_dir` is within 0.1 of Z. INTERSECTION:
   * where the carriers `support_a` and `support_b` meet, the branch through `seed`. The
   * curve runs from `curve_t0` to `curve_t1` the way `co` does.
   */
  /** #CU_SHEET_CURVE_KIND_UNKNOWN and so on. */
  short curve_kind;
  /** #CU_SHEET_CURVE_FLAG_GUESSED, #CU_SHEET_CURVE_FLAG_CLOSED. */
  short curve_flag;
  int _pad_kind;
  double curve_origin[3];
  double curve_dir[3];
  double curve_radius;
  double curve_t0, curve_t1;
  double curve_tol;
  /** #CurveSheetCarrier.carrier_id of the two carriers of an INTERSECTION. */
  int support_a, support_b;
  double seed[3];
  /** Owned exact 3D NURBS in body space. The parameter range is normalized to its domain. */
  ListBaseT<Nurb> geometry = {nullptr, nullptr};
} CurveSheetCurve;

/**
 * Corner shared by sheet edges.
 * Coordinates are in the curve object's local space, same as #CurveSheetEdge.a.
 */
typedef struct CurveSheetVertex {
  struct CurveSheetVertex *next, *prev;
  int vert_id;
  short flag;
  short _pad;
  /** Written from `p`, for drawing and sewing. */
  float co[3];
  float _pad2;
  /** The position. Zero in old files, filled from `co` when they are read. */
  double p[3];
  /** How far the edges at this vertex may miss it. Zero is the tolerance of the sheet. */
  double tol;
} CurveSheetVertex;

/**
 * Where one sheet element came from, one row per source (an element made by merging two keeps a
 * row for each). The row carries the root source itself, not a pointer to the parent's row, so
 * it still says "the side wall of sketch entity 42" after the parent is gone: that is what a
 * history step looks it up by. `sub_path` is the way down from the root: the position of each
 * split among its siblings, along the parent. Written by the editing primitives through the
 * topology log (`editcurve_sheet_delta.inc`), never recomputed from geometry.
 */
typedef struct CurveSheetTag {
  struct CurveSheetTag *next, *prev;
  /** Id of the face, edge or vertex this row names: all of them share #Curve.sheet_next_id. */
  int elem_id;
  /** #CU_SHEET_TAG_FACE and so on. */
  short elem_kind;
  /** #CU_SHEET_ROLE_SIDE and so on. */
  short role;
  /** #CurveHistStep.step_id of the operation that made the root. Zero for an old file. */
  int step_id;
  /** #CU_SHEET_SRC_SKETCH and so on. */
  short source_kind;
  /** How many of #sub_path are used. Deeper splits keep the first four. */
  short sub_depth;
  /** What the source is, by #source_kind: a #SketchEntity.uid, a wall number, an input index. */
  int source_key;
  /** Element id this one had as its parent when it was split off. Zero for a root. */
  int parent_elem;
  short sub_path[4];
} CurveSheetTag;

/**
 * One edge shared by two faces.
 * Both objects may be the same sheet. `face_id_a` and `face_id_b` name the
 * faces inside that sheet. A zero face id means the link is only by spline index.
 * The optional radius stays on the edge.
 */
typedef struct CurveSharedEdge {
  struct CurveSharedEdge *next, *prev;
  int edge_id;
  short flag;
  char _pad0[2];
  struct Object *ob_a;
  struct Object *ob_b;
  int nu_index_a;
  int nu_index_b;
  int trim_index_a;
  int trim_index_b;
  int trim_owner_a;
  int trim_owner_b;
  short from_edit_a;
  short from_edit_b;
  float radius;
  char name[64];
  float tolerance;
  int face_id_a;
  int face_id_b;
  int _pad1;
} CurveSharedEdge;

/**
 * A sheet element a history step works on, named by the tags it had when the step was made, not
 * by an id or a position: faces and edges get new ids when the sheet is rebuilt, tags do not.
 * An edge lies between two faces and so has up to two sources. See #CurveSheetTag.
 */
typedef struct CurveHistRef {
  struct CurveHistRef *next, *prev;
  /** #CU_SHEET_TAG_FACE or #CU_SHEET_TAG_EDGE. */
  short elem_kind;
  short role;
  /** The id the element had then. Used for old data, and nowhere else. */
  int fallback_id;
  /** #CurveSheetTag.source_kind of the sources the element has, 0 for none. */
  short source_kind[2];
  int source_key[2];
  int step_id[2];
  short sub_depth[2];
  short sub_path[2][4];
  /** Where the middle of the element was: to tell candidates apart, never to pick one. */
  float probe[3];
  int _pad;
} CurveHistRef;

/** One input object of a construction-history step. */
typedef struct CurveHistInput {
  struct CurveHistInput *next, *prev;
  struct Object *ob;
  int nu_index;
  short from_edit;
  /** Patch fill: G0..G2 for this input. Free arcs are not inputs. */
  char continuity;
  char role;
  /**
   * A sketch chain by the #SketchEntity.uid of up to four of its curves (0 for none): replay finds
   * the chain again by them when entities were added or removed, #nu_index being its old place.
   */
  int sketch_uids[4];
} CurveHistInput;

/**
 * A sketch region an extrude or a sketch feature was built from, named by the curves around it,
 * so a replay builds from the same region whatever is picked in the sketch by then. The picks
 * themselves are cleared after an extrude and cannot be used.
 */
typedef struct CurveHistRegion {
  struct CurveHistRegion *next, *prev;
  /** How many of #keys are used. */
  int keys_num;
  int _pad0;
  /**
   * A point inside the region, in sketch coordinates (x, y and the height off the sketch plane):
   * tells apart regions bounded by the same curves.
   */
  float inside[3];
  int _pad1;
  /**
   * The #SketchEntity.uid of each curve on the loops of the region, outer loop first, negated
   * where the loop runs against the curve. The first 24 of them.
   */
  int keys[24];
} CurveHistRegion;

/** One independently editable body generated by a #CU_HIST_SHEET_ARRAY step. */
typedef struct CurveHistArrayInstance {
  struct CurveHistArrayInstance *next, *prev;
  /** Stable layout index. Zero is the seed and is never stored as an output. */
  int index;
  int flag;
  /** Weak link; the array step owns and removes this generated object. */
  struct Object *object;
} CurveHistArrayInstance;

/**
 * One construction step.
 * The list cannot be replayed from #BKE_curve_eval_geometry: a step may own a surface
 * and trims on other objects, and depsgraph evaluation must not write those originals.
 */
typedef struct CurveHistStep {
  struct CurveHistStep *next, *prev;
  int type;
  int flag;
  int step_id;
  /** Fillet identity. Same value as #Curve.fillet_owner and #NurbTrim.owner_id. */
  int owner_id;
  ListBaseT<CurveHistInput> inputs = {nullptr, nullptr};
  /** Surface object this step owns. Weak link. */
  struct Object *out_surf;
  /** Trim identity this step owns. Zero when the step owns no trim. */
  int out_trim_owner;
  int out_nu_index;
  /** #CurveSharedEdge.edge_id when the radius lives on that edge. Zero if none. */
  int edge_id;
  int param_count;
  float param_radius;
  float param_depth;
  float param_angle;
  int param_profile;
  int param_operation;
  int param_reverse;
  int param_keep_original;
  float dim_radius;
  float dim_depth;
  float dim_angle;
  int dim_count;
  int dim_flag;
  char name_radius[64];
  char name_depth[64];
  char name_angle[64];
  char name_count[64];
  /** Empty means the stored float is used. `frame` is the scene frame, same evaluator as drivers.
   */
  char expr_radius[128];
  char expr_depth[128];
  char expr_angle[128];
  char expr_count[128];
  /** Unit extrude direction in world space. Depth scales its length on replay. */
  float extrude_dir[3];
  /** Revolve axis and center in the space passed to the revolve builder. */
  float revolve_axis[3];
  float revolve_center[3];
  /** Patch fill. Zero on other step types. */
  float patch_tension;
  float patch_tol_g0;
  float patch_tol_g1;
  int patch_uv_flow;
  int patch_degree;
  short patch_points_u;
  short patch_points_v;
  int patch_energy;
  int patch_quad_corners;
  int patch_planar;
  /** #CU_SURF_ROLE_UNSET and so on: the role of the surface this step owns (#out_nu_index). */
  char out_role;
  char _pad_role[3];
  /** Loft and sweep: the end condition at the last profile plus one; 0 is the same as the first.
   */
  int param_clamp_end;
  /** Sheet Boolean: the tolerance it ran with. */
  float sheet_tol;
  int _pad_sheet;
  /** #CurveHistRef: the sheet elements a sheet step works on (the edges of a fillet). */
  ListBaseT<CurveHistRef> refs = {nullptr, nullptr};
  /**
   * #CurveHistRegion: the sketch regions an extrude or a sketch feature was built from. Empty on
   * other steps and in older files, which build from what is picked in the sketch.
   */
  ListBaseT<CurveHistRegion> regions = {nullptr, nullptr};
  /**
   * What a sheet step needs on top of the fields above, each in a field of its own (A4 of
   * memo/local_ops_api_plan.md); they used to ride on fields meant for other step types.
   * Sheet fillet: the end radius of a radius law (zero: constant), the direction the law runs
   * from its start along the edge, and the setback at corners (zero: as the corner needs).
   * Sheet extend: the side of the face the laminar edge was on, plus one (zero: unknown).
   * Sheet flow: where the middle of the pattern goes, in normalized parameters of the face
   * (negative: the middle of the face), the scale of the pattern, and which point of it is its
   * middle (0 the middle of its bounds, 1 the origin of its object).
   * Sheet flow also: `sheet_height`, its heights alone scaled (zero: as the scale).
   * Sheet pillow and fade, and a sketch feature with the pillow section (memo/relief_plan.md
   * R3-R5): the rise (`sheet_rise`, negative goes in), how far in from the outline it takes to
   * get there (`sheet_width`, zero: as far as the outline reaches), the profile
   * (`sheet_profile`, #CU_RELIEF_ROUND and so on), what the height comes from (`sheet_source`,
   * #CU_RELIEF_SOURCE_OUTLINE or #CU_RELIEF_SOURCE_IMAGE), and for an image its file, its blur in
   * pixels (zero: none), the height under its black (`sheet_base`) and #CU_RELIEF_INVERT in
   * `sheet_relief_flag`.
   */
  float sheet_radius_end;
  float sheet_setback;
  /**
   * Sheet chamfer: how far it cuts into the other face of the edge, from a second distance or
   * from a distance and an angle (zero: #param_radius on both faces).
   */
  float sheet_distance_b;
  int _pad_chamfer;
  float sheet_law_dir[3];
  int sheet_extend_side;
  float sheet_anchor[2];
  float sheet_scale;
  int sheet_center;
  float sheet_height;
  float sheet_blur;
  int sheet_source;
  int sheet_relief_flag;
  float sheet_rise;
  float sheet_width;
  float sheet_base;
  int sheet_profile;
  /** File path of a grayscale image, FILE_MAX long. */
  char sheet_image[1024];
  /** Complete-component transform in the owner's local space (#CU_HIST_SHEET_TRANSFORM). */
  float sheet_transform[4][4];
  /** UVN scale and world-length offset for #CU_HIST_SHEET_DEFORM. */
  float sheet_deform_scale[3] = {1.0f, 1.0f, 1.0f};
  float sheet_deform_offset[3] = {};
  int sheet_deform_flag = 0;
  int _pad_deform = 0;
  /** Parameters and owned outputs of #CU_HIST_SHEET_ARRAY. */
  int sheet_array_mode = 0;
  int sheet_array_count = 1;
  int sheet_array_count_b = 1;
  int sheet_array_flag = 0;
  /** Edge id when the path is a CurveSheet edge; zero means a NURBS spline input. */
  int sheet_array_path_edge_id = 0;
  float sheet_array_spacing[2] = {1.0f, 1.0f};
  float sheet_array_angle = 0.0f;
  float sheet_array_direction[3] = {1.0f, 0.0f, 0.0f};
  float sheet_array_direction_b[3] = {0.0f, 1.0f, 0.0f};
  float sheet_array_axis_point[3] = {};
  float sheet_array_axis[3] = {0.0f, 0.0f, 1.0f};
  float sheet_array_up[3] = {0.0f, 0.0f, 1.0f};
  float sheet_array_margin[2] = {};
  /** Version of the stable instance-index mapping; zero is the legacy bidirectional mapping. */
  int sheet_array_index_version = 0;
  /** Variable-length #CurveHistArrayInstance list; suppression is stored per stable index. */
  ListBaseT<CurveHistArrayInstance> sheet_array_instances = {nullptr, nullptr};
} CurveHistStep;

/* A breakpoint is a unique knot with multiplicity stored explicitly rather
 * than implicitly. This structure should only ever serve as part of a NurbEditKnot.
 * It is transient and should never be written to files.
 */
typedef struct NurbBreakpt {
  float _pad0; /* So the v translation operator can have a ptr to a float[2] */
  float loc;
  float _pad1; /* So the u translation operator can have a ptr to a float[2] */
  short multiplicity; /* Number of times loc is to be repeated in knotsu/knotsv */
  short flag; /* per-break flags: SELECT */
} NurbBreakpt;

/* In situations where knots are to be edited, the knot arrays (Nurb->knots{u,v})
 * are converted into a NurbEditKnot object which conceptually represents them
 * as an array of breakpoints. After editing, the knots are transferred
 * back into Nurb->knots{u,v} and the NurbEditKnot is freed.
 * NurbEditKnot and NurbBreakpt objects should never be written to files. They are
 * strictly runtime transient structures.
 */
typedef struct NurbEditKnot {
  int capu, capv; /* length of breaks{u,v}, multiplicity{u,v}, and flag{u,v} arrays */
  int num_breaksu, num_breaksv; /* the set of breakpoints is the set of unique knots */
  NurbBreakpt *breaksu, *breaksv;
  int *multiplicityu, *multiplicityv;
  int *flagu, *flagv;
} NurbEditKnot;

/**
 * \note Nurb name is misleading, since it can be used for polygons too,
 * also, it should be NURBS (Nurb isn't the singular of Nurbs).
 */
struct Nurb {
  DNA_DEFINE_CXX_METHODS(Nurb)

  /** Multiple nurbs per curve object are allowed. */
  struct Nurb *next = nullptr, *prev = nullptr;
  eNurbType type = CU_POLY;
  /** Index into material list. */
  short mat_nr = 0;
  short hide = 0;
  eNurbFlag flag = eNurbFlag{};
  /** Number of points in the U or V directions. */
  int pntsu = 0, pntsv = 0;
  short flag2 = 0; /* CU_SELECTED2, CU_...2 */
  short resol_trim = 0; /* tessellation res of trim curve (per pt) */
  /** Tessellation resolution in the U or V directions. */
  short resolu = 0, resolv = 0;
  short orderu = 0, orderv = 0;
  eNurbKnotFlag flagu = eNurbKnotFlag{}, flagv = eNurbKnotFlag{};

  float *knotsu = nullptr, *knotsv = nullptr;
  BPoint *bp = nullptr;
  BezTriple *bezt = nullptr;

  /** KEY_LINEAR, KEY_CARDINAL, KEY_BSPLINE. */
  short tilt_interp = 0;
  short radius_interp = 0;
  /* only used for dynamically generated Nurbs created from OB_FONT's */
  int charidx = 0;

  ListBaseT<NurbTrim> trims = {nullptr, nullptr};

  int UV_verts_count = 0; /* UV mesh is cached  */
  int UV_tri_count = 0;
  float *UV_verts = nullptr; /* 2*UV_verts_count floats */
  int *UV_idxs = nullptr; /* 3*UV_tri_count ints */

  NurbEditKnot *editknot = nullptr;
};

struct CharInfo {
  float kern = 0;
  short mat_nr = 0;
  eCharInfoFlag flag = eCharInfoFlag{};
  char _pad[1] = {};
};

struct TextBox {
  float x = 0, y = 0, w = 0, h = 0;
};

using CVKeyIndexMap = Map<const void *, struct CVKeyIndex *>;

/* These two Lines with # tell `makesdna` this struct can be excluded. */
#
#
struct EditNurb {
  DNA_DEFINE_CXX_METHODS(EditNurb)

  /* base of nurbs' list (old Curve->editnurb) */
  ListBaseT<Nurb> nurbs = {nullptr, nullptr};

  /* index data for shape keys */
  CVKeyIndexMap *keyindex = nullptr;

  /* shape key being edited */
  int shapenr = 0;
  char flag = 0; /* EDITNURB_HAS_DRAWN_UV */
  /**
   * ID data is older than edit-mode data.
   * Set #Main.is_memfile_undo_flush_needed when enabling.
   */
  char needs_flush_to_id = 0;
};

struct Curve {
#ifdef __cplusplus
  DNA_DEFINE_CXX_METHODS(Curve)
  /** See #ID_Type comment for why this is here. */
  static constexpr ID_Type id_type = ID_CU_LEGACY;
#endif

  ID id;
  /** Animation data (must be immediately after id for utilities to use it). */
  struct AnimData *adt = nullptr;

  /** Actual data, called splines in rna. */
  ListBaseT<Nurb> nurb = {nullptr, nullptr};

  /** Edited data, not in file, use pointer so we can check for it. */
  EditNurb *editnurb = nullptr;

  struct Object *bevobj = nullptr, *taperobj = nullptr, *textoncurve = nullptr;
  struct Key *key = nullptr;
  struct Material **mat = nullptr;

  struct CurveProfile *bevel_profile = nullptr;

  float texspace_location[3] = {};
  float texspace_size[3] = {1, 1, 1};

  /**
   * Object type of curve data-block.
   * This must be one of:
   * - #OB_CURVES_LEGACY.
   * - #OB_FONT.
   * - #OB_SURF.
   */
  ObjectType ob_type = OB_CURVES_LEGACY;

  char texspace_flag = CU_TEXSPACE_FLAG_AUTO;
  char _pad0[7] = {};
  eCurveTwistMode twist_mode = CU_TWIST_MINIMUM;
  float twist_smooth = 0, smallcaps_scale = 0.75f;

  int pathlen = 100;
  short bevresol = 4, totcol = 0;
  eCurveFlag flag = eCurveFlag(CU_DEFORM_BOUNDS_OFF | CU_PATH_RADIUS);
  float offset = 0.0, extrude = 0, bevel_radius = 0;

  /* default */
  short resolu = 12, resolv = 12;
  short resolu_ren = 0, resolv_ren = 0;

  /* edit, index in nurb list */
  int actnu = 0;
  /* edit, index in active nurb (BPoint or BezTriple) */
  int actvert = 0;

  eCurveOverflow overflow = CU_OVERFLOW_NONE;
  eCurveSpaceMode spacemode = CU_ALIGN_X_LEFT;
  eCurveAlignY align_y = CU_ALIGN_Y_TOP_BASELINE;
  eCurveBevelMode bevel_mode = CU_BEV_MODE_ROUND;
  /**
   * Determine how the effective radius of the bevel point is computed when a taper object is
   * specified. The effective radius is a function of the bevel point radius and the taper radius.
   */
  eCurveTaperRadiusMode taper_radius_mode = CU_TAPER_RADIUS_OVERRIDE;
  /** Triangulation solver for filling 2D curves. */
  CurveFillSolverType fill_solver = CU_FILL_SOLVER_SWEEP_LINE;
  /** Fill rule for CDT fill solver. */
  CurveFillRuleType fill_rule = CU_FILL_RULE_EVEN_ODD;
  char _pad[1] = {};

  /* font part */
  float spacing = 1.0f, linedist = 1.0, shear = 0, fsize = 1.0, wordspace = 1.0, ulpos = 0,
        ulheight = 0.05;
  float xof = 0, yof = 0;
  float linewidth = 0;

  /* copy of EditFont vars (wchar_t aligned),
   * warning! don't use in editmode (storage only) */
  int pos = 0;
  int selstart = 0, selend = 0;

  /* text data */
  /**
   * Number of characters (unicode code-points)
   * This is the length of #Curve.strinfo and the result of `BLI_strlen_utf8(cu->str)`.
   */
  int len_char32 = 0;
  /** Number of bytes: `strlen(Curve.str)`. */
  int len = 0;
  char *str = nullptr;
  struct EditFont *editfont = nullptr;

  char family[64] = "";
  struct VFont *vfont = nullptr;
  struct VFont *vfontb = nullptr;
  struct VFont *vfonti = nullptr;
  struct VFont *vfontbi = nullptr;

  struct TextBox *tb = nullptr;
  int totbox = 0, actbox = 0;

  struct CharInfo *strinfo = nullptr;
  struct CharInfo curinfo;
  /* font part end */

  /** Current evaluation-time, for use by Objects parented to curves. */
  float ctime = 0;
  float bevfac1 = 0.0f, bevfac2 = 1.0f;
  eCurveBevfacMapping bevfac1_mapping = CU_BEVFAC_MAP_RESOLU,
                      bevfac2_mapping = CU_BEVFAC_MAP_RESOLU;

  /**
   * How cyclic higher-order splines place samples.
   * #CU_TESS_AUTO and #CU_TESS_UNIFORM start on the first knot.
   * #CU_TESS_MIDPOINT shifts half a step. Degree-1 curves always hit knots.
   */
  char tess_mode = 0;

  /**
   * If non-zero, the #editfont and #editnurb pointers are not owned by this #Curve. That means
   * this curve is a container for the result of object geometry evaluation. This only works
   * because evaluated object data never outlives original data.
   */
  char edit_data_from_original = 0;

  /**
   * A pointer to curve data from evaluation. Owned by the object's #geometry_set_eval, either as a
   * geometry instance or the data of the evaluated #CurveComponent. The curve may also contain
   * data in the #nurb list, but for evaluated curves this is the proper place to retrieve data,
   * since it also contains the result of geometry nodes evaluation, and isn't just a copy of the
   * original object data.
   */
  const struct Curves *curve_eval = nullptr;

  draw::CurveBatchCache *batch_cache = nullptr;

  /**
   * Identity shared with #NurbTrim.owner_id when this curve is the fillet or chamfer
   * between #fillet_ob_a and #fillet_ob_b. Zero means this curve is not that transition.
   */
  int fillet_owner;
  /**
   * #CU_SURF_ROLE_UNSET and so on: the role of the surfaces of this curve that are in no sheet
   * face and have no construction step of their own. A sheet built over them for the first time
   * starts its faces with it; a surface that joins a sheet with faces does not take it.
   */
  char surf_role;
  char _pad3[3];
  /** Weak links to the two parent surfaces. Either order is the same pair. */
  struct Object *fillet_ob_a;
  struct Object *fillet_ob_b;

  /** #CurveOnSurf list. UV curves on a host surface. */
  ListBaseT<CurveOnSurf> curves_on_surf = {nullptr, nullptr};
  /** #CurveSharedEdge list. Intra-sheet shares use the same object for both ends. */
  ListBaseT<CurveSharedEdge> shared_edges = {nullptr, nullptr};
  /** #CurveHistStep list. Main-thread construction history. */
  ListBaseT<CurveHistStep> hist_steps = {nullptr, nullptr};
  /** Sheet body: faces, loops, and edges of this curve. Empty means no sheet yet. */
  ListBaseT<CurveSheetFace> sheet_faces = {nullptr, nullptr};
  ListBaseT<CurveSheetLoop> sheet_loops = {nullptr, nullptr};
  ListBaseT<CurveSheetEdge> sheet_edges = {nullptr, nullptr};
  float sheet_tol = 0.01f;
  /** #CU_SHEET_KIND_SHEET or #CU_SHEET_KIND_SOLID. Derived from edge pairing. */
  int sheet_kind = 0;
  int sheet_next_id = 1;
  /** Legacy per-curve mode, migrated to #ToolSettings.sheet_select_mode. */
  int sheet_select_mode = 0;
  /** #CurveSheetVertex list. Shared corners of #sheet_edges. */
  ListBaseT<CurveSheetVertex> sheet_verts = {nullptr, nullptr};
  /** #CurveSheetCurve list. The 3D curves that #sheet_edges lie on. */
  ListBaseT<CurveSheetCurve> sheet_curves = {nullptr, nullptr};
  /** #CurveSheetCarrier list. The surfaces #sheet_faces lie on. */
  ListBaseT<CurveSheetCarrier> sheet_carriers = {nullptr, nullptr};
  /** #CurveSheetTag list. Where each face, edge and vertex of the sheet came from. */
  ListBaseT<CurveSheetTag> sheet_tags = {nullptr, nullptr};
  /** #CU_SHEET_OPEN_LOOP and #CU_SHEET_MISORIENTED, derived with #sheet_kind. */
  int sheet_flag = 0;
  /**
   * How far the two sides of a seam of these surfaces may be apart and still meet (scene units),
   * and the angle their normals may differ by (radians). Zero is the default, 0.001 mm in the
   * scene's unit and 0.05 degrees. A seam between two objects takes the stricter of the two.
   * Not #CurveSheetEdge.tolerance, which is how far sewing reaches.
   */
  float seam_tol = 0.0f;
  float seam_tol_angle = 0.0f;
  int _pad_sheet = 0;

#ifdef __cplusplus
  /** Get the largest material index used by the curves or `nullopt` if there are none. */
  std::optional<int> material_index_max() const;
#endif
};

/* **************** CURVE ********************* */

/* checks if the given BezTriple is selected */
#define BEZT_ISSEL_ANY(bezt) \
  (((bezt)->f2 & SELECT) || ((bezt)->f1 & SELECT) || ((bezt)->f3 & SELECT))
#define BEZT_ISSEL_ALL(bezt) \
  (((bezt)->f2 & SELECT) && ((bezt)->f1 & SELECT) && ((bezt)->f3 & SELECT))
#define BEZT_ISSEL_ALL_HIDDENHANDLES(v3d, bezt) \
  ((((v3d) != NULL) && ((v3d)->overlay.handle_display == CURVE_HANDLE_NONE)) ? \
       (bezt)->f2 & SELECT : \
       BEZT_ISSEL_ALL(bezt))
#define BEZT_ISSEL_ANY_HIDDENHANDLES(v3d, bezt) \
  ((((v3d) != NULL) && ((v3d)->overlay.handle_display == CURVE_HANDLE_NONE)) ? \
       (bezt)->f2 & SELECT : \
       BEZT_ISSEL_ANY(bezt))

#define BEZT_ISSEL_IDX(bezt, i) \
  ((i == 0 && (bezt)->f1 & SELECT) || (i == 1 && (bezt)->f2 & SELECT) || \
   (i == 2 && (bezt)->f3 & SELECT))

#define BEZT_SEL_ALL(bezt) \
  { \
    (bezt)->f1 |= BEZT_FLAG_SELECT; \
    (bezt)->f2 |= BEZT_FLAG_SELECT; \
    (bezt)->f3 |= BEZT_FLAG_SELECT; \
  } \
  ((void)0)
#define BEZT_DESEL_ALL(bezt) \
  { \
    (bezt)->f1 &= ~BEZT_FLAG_SELECT; \
    (bezt)->f2 &= ~BEZT_FLAG_SELECT; \
    (bezt)->f3 &= ~BEZT_FLAG_SELECT; \
  } \
  ((void)0)
#define BEZT_SEL_INVERT(bezt) \
  { \
    (bezt)->f1 ^= BEZT_FLAG_SELECT; \
    (bezt)->f2 ^= BEZT_FLAG_SELECT; \
    (bezt)->f3 ^= BEZT_FLAG_SELECT; \
  } \
  ((void)0)

#define BEZT_SEL_IDX(bezt, i) \
  { \
    switch (i) { \
      case 0: \
        (bezt)->f1 |= BEZT_FLAG_SELECT; \
        break; \
      case 1: \
        (bezt)->f2 |= BEZT_FLAG_SELECT; \
        break; \
      case 2: \
        (bezt)->f3 |= BEZT_FLAG_SELECT; \
        break; \
      default: \
        break; \
    } \
  } \
  ((void)0)

#define BEZT_DESEL_IDX(bezt, i) \
  { \
    switch (i) { \
      case 0: \
        (bezt)->f1 &= ~BEZT_FLAG_SELECT; \
        break; \
      case 1: \
        (bezt)->f2 &= ~BEZT_FLAG_SELECT; \
        break; \
      case 2: \
        (bezt)->f3 &= ~BEZT_FLAG_SELECT; \
        break; \
      default: \
        break; \
    } \
  } \
  ((void)0)

#define BEZT_IS_AUTOH(bezt) \
  (ELEM((bezt)->h1, HD_AUTO, HD_AUTO_ANIM) && ELEM((bezt)->h2, HD_AUTO, HD_AUTO_ANIM))

#define EDITNURB_HAS_DRAWN_UV 1

/* trim curve type */
#define CU_TRIM_INTERIOR 1 /* boolean SUB */
#define CU_TRIM_EXTERIOR 2 /* boolean AND */
#define CU_TRIM_ISLAND   3 /* boolean ADD */

/** #NurbTrim.flag. Display cache rebuilt from sheet loops. SELECT stays bit 0. */
#define CU_TRIM_FROM_SHEET (1 << 1)

/** #CurveOnSurf.flag */
#define CU_SURF_CURVE_SELECT (1 << 0)
#define CU_SURF_CURVE_FROM_EDIT (1 << 1)

/** #CurveSharedEdge.flag */
#define CU_SHARED_EDGE_SELECT (1 << 0)
#define CU_SHARED_EDGE_HAS_RADIUS (1 << 1)
/** Created by sheet sewing. Dropped and rebuilt with the sheet. */
#define CU_SHARED_EDGE_SHEET (1 << 2)

/** #CurveSheetFace.flag */
#define CU_SHEET_FACE_SELECT (1 << 0)
/** Fillet ribbon. Sews to the walls before the walls sew to each other. */
#define CU_SHEET_FACE_FILLET (1 << 1)
/**
 * Corner patch, made to close the hole between fillets meeting at a vertex. A face is corner
 * whatever its #CurveSheetCarrier.kind: a patch over a sphere still answers the corner.
 */
#define CU_SHEET_FACE_CORNER (1 << 2)

/**
 * What a surface is for: #CurveSheetFace.role, #CurveHistStep.out_role and #Curve.surf_role.
 * It sets the continuity asked of the surface and of its seams, see #BKE_surf_role_required.
 * Zero is what old files read: such a surface is measured but never judged.
 */
#define CU_SURF_ROLE_UNSET 0
/** A large body panel. */
#define CU_SURF_ROLE_MAIN 1
/** A transition between panels. */
#define CU_SURF_ROLE_BLEND 2
/** A highlight band: the reflection runs across it unbroken. */
#define CU_SURF_ROLE_HIGHLIGHT 3
/** A rolling fillet. */
#define CU_SURF_ROLE_FILLET 4
/** A flange: the fold at its edge is meant. */
#define CU_SURF_ROLE_FLANGE 5

/** #CurveSheetTag.elem_kind */
#define CU_SHEET_TAG_FACE 1
#define CU_SHEET_TAG_EDGE 3
#define CU_SHEET_TAG_VERT 4

/** #CurveSheetTag.source_kind */
#define CU_SHEET_SRC_UNKNOWN 0
/** A #SketchEntity.uid of the sketch the body was made from. */
#define CU_SHEET_SRC_SKETCH 1
/** The position of a wall in the profile it was extruded from: no sketch id was known. */
#define CU_SHEET_SRC_PROFILE 2
/** A tool body of a Boolean: the index of its input. */
#define CU_SHEET_SRC_TOOL 3
/** An element of an imported file, by its number there. */
#define CU_SHEET_SRC_IMPORT 4
/** A body made by one of the primitives, by its kind. */
#define CU_SHEET_SRC_PRIMITIVE 5

/** #CurveSheetTag.role */
#define CU_SHEET_ROLE_UNKNOWN 0
#define CU_SHEET_ROLE_SIDE 1
#define CU_SHEET_ROLE_CAP_START 2
#define CU_SHEET_ROLE_CAP_END 3
#define CU_SHEET_ROLE_LATERAL_EDGE 4
#define CU_SHEET_ROLE_INTERSECTION_EDGE 5
#define CU_SHEET_ROLE_FILLET 6
#define CU_SHEET_ROLE_CHAMFER 7
#define CU_SHEET_ROLE_CORNER 8
#define CU_SHEET_ROLE_OFFSET 9
#define CU_SHEET_ROLE_DRAFT 10
#define CU_SHEET_ROLE_PATCH 11
#define CU_SHEET_ROLE_WALL 12
#define CU_SHEET_ROLE_IMPORTED 13

/** #CurveSheetLoop.kind */
#define CU_SHEET_LOOP_OUTER 0
#define CU_SHEET_LOOP_HOLE 1

/** #CurveSheetVertex.flag */
#define CU_SHEET_VERT_SELECT (1 << 0)
/**
 * The fillets at this vertex keep their faces, but the corner between them was not closed:
 * the vertex stays as the faces left it. Written so the state is drawn and survives a reload,
 * where before the whole group of fillets was rolled back.
 */
#define CU_SHEET_VERT_DEGRADED (1 << 1)

/** #ToolSettings.sheet_select_mode (legacy curve storage remains for file migration). */
#define CU_SHEET_SEL_BODY 0
#define CU_SHEET_SEL_VERT 1
#define CU_SHEET_SEL_EDGE 2
#define CU_SHEET_SEL_FACE 3

/** #CurveSheetEdge.flag */
#define CU_SHEET_EDGE_LAMINAR (1 << 0)
#define CU_SHEET_EDGE_SELECT (1 << 1)
/** Global smoothness is relaxed: this edge stays G0. */
#define CU_SHEET_EDGE_NON_G1 (1 << 2)
/** Global G2 is relaxed: this edge stays G1. */
#define CU_SHEET_EDGE_NON_G2 (1 << 3)

/** #CurveSheetEdge.side. Negative sides are trim-boundary edges. */
#define CU_SHEET_SIDE_V0 0
#define CU_SHEET_SIDE_U1 1
#define CU_SHEET_SIDE_V1 2
#define CU_SHEET_SIDE_U0 3

/** #Curve.sheet_kind */
#define CU_SHEET_KIND_SHEET 1
#define CU_SHEET_KIND_SOLID 2

/** #Curve.sheet_flag */
/** A loop whose coedges do not chain into one closed walk. */
#define CU_SHEET_OPEN_LOOP (1 << 0)
/** An edge whose two coedges run the same way, so the face normals disagree. */
#define CU_SHEET_MISORIENTED (1 << 1)
/** The loops of the solid run so that its faces point into it, not out of it. */
#define CU_SHEET_INVERTED (1 << 2)

/** #CurveSheetCurve.flag */
/** The first and the last sample are the same vertex. */
#define CU_SHEET_CURVE_CLOSED (1 << 0)

/** #CurveSheetCurve.curve_kind */
#define CU_SHEET_CURVE_KIND_UNKNOWN 0
#define CU_SHEET_CURVE_KIND_LINE 1
#define CU_SHEET_CURVE_KIND_CIRCLE 2
#define CU_SHEET_CURVE_KIND_NURBS 3
#define CU_SHEET_CURVE_KIND_INTERSECTION 4

/** #CurveSheetCurve.curve_flag */
/** The kind was recognized from the samples of an old file, not written by the modeling. */
#define CU_SHEET_CURVE_FLAG_GUESSED (1 << 0)
/** The exact curve is closed: a whole circle. */
#define CU_SHEET_CURVE_FLAG_CLOSED (1 << 1)

/** #CurveSheetCarrier.kind */
#define CU_SHEET_CARRIER_UNKNOWN 0
#define CU_SHEET_CARRIER_PLANE 1
#define CU_SHEET_CARRIER_CYLINDER 2
#define CU_SHEET_CARRIER_CONE 3
#define CU_SHEET_CARRIER_SPHERE 4
#define CU_SHEET_CARRIER_TORUS 5
#define CU_SHEET_CARRIER_NURBS 6

/** #CurveSheetCarrier.flag */
/** The kind was recognized from the #Nurb of an old file, not written by the modeling. */
#define CU_SHEET_CARRIER_GUESSED (1 << 0)
/** The surface runs on past its #Nurb in that parameter direction. */
#define CU_SHEET_CARRIER_UNBOUNDED_U (1 << 1)
#define CU_SHEET_CARRIER_UNBOUNDED_V (1 << 2)
/** Corner patch. The drawn normal follows the ribbon, so the face keeps a positive sense. */
#define CU_SHEET_CARRIER_CORNER (1 << 3)

/** #Curve.tess_mode */
#define CU_TESS_AUTO 0
#define CU_TESS_KNOT 1
#define CU_TESS_UNIFORM 2
#define CU_TESS_MIDPOINT 3

/** #CurveHistStep.type */
#define CU_HIST_LOFT 1
#define CU_HIST_SWEEP 2
#define CU_HIST_FILLET 3
#define CU_HIST_BOOLEAN 4
#define CU_HIST_TRIM 5
#define CU_HIST_EXTRUDE 6
#define CU_HIST_REVOLVE 7
#define CU_HIST_PATCH 8
#define CU_HIST_MATCH 9
#define CU_HIST_BLEND 10
#define CU_HIST_SKETCH 11
#define CU_HIST_TRIM_WIRE 12
#define CU_HIST_CURVE_FILLET 13
#define CU_HIST_CURVE_OFFSET 14
/** Patch of a hole of a sheet: the sheet is both input and output, see #ED_HIST_ROLE_SHEET_EDGE.
 */
#define CU_HIST_SHEET_PATCH 15
/** A ruled flange on an open edge: length in `param_radius`, angle in `param_angle`. */
#define CU_HIST_FLANGE 16
/** A flange folded back: thickness in `param_depth`, segments in `param_count`. */
#define CU_HIST_HEM 17
/** The gap between two open edges, measured: no surface; nominal width in `param_radius`. */
#define CU_HIST_GAP 18
/**
 * A Boolean of a sheet with tool bodies, made after the sheet was built. The sheet is the output,
 * its tools are the inputs, in order (a tool body's faces are tagged with its index). Replay runs
 * it again on the rebuilt sheet.
 */
#define CU_HIST_SHEET_BOOLEAN 19
/** Fillet or chamfer of shared edges of a sheet, named by #refs; the sheet is the output. */
#define CU_HIST_SHEET_FILLET 20
/** Offset of sheet faces along their outward normals. Distance in #param_radius, faces in #refs.
 */
#define CU_HIST_SHEET_OFFSET_FACE 21
/** Push or pull of one face. Distance in #param_radius, the face in #refs. */
#define CU_HIST_SHEET_PULL 22
/** Thicken, hollow, or an open shell. Thickness in #param_depth. */
#define CU_HIST_SHEET_THICKEN 23
/** A sketch feature (extrude with a boolean). */
#define CU_HIST_SHEET_FEATURE 24
/**
 * Remove a fillet or boolean feature. #param_count is the step id of the feature that is left
 * out when the history is replayed.
 */
#define CU_HIST_SHEET_DELETE_FACE 25
/** Draft of the faces in #refs about the neutral face, which is the first reference. */
#define CU_HIST_SHEET_DRAFT 26
/** Reflection of the body. */
#define CU_HIST_SHEET_MIRROR 27
/** #CurveHistStep.param_reverse for #CU_HIST_SHEET_MIRROR. */
#define CU_HIST_MIRROR_CUT_DOWN (1 << 0)
/** #CurveHistStep.param_keep_original for #CU_HIST_SHEET_MIRROR. */
#define CU_HIST_MIRROR_INSTANCE (1 << 0)
/** #CurveHistStep.param_reverse for #CU_HIST_SHEET_MIRROR. */
#define CU_HIST_MIRROR_WORLD_SPACE (1 << 1)
/** Extend a laminar edge. */
#define CU_HIST_SHEET_EXTEND 28
/** Stones seated along a curve: diameter in #param_radius, gap in #param_angle, depth in
 * #param_depth. */
#define CU_HIST_SHEET_STONES 29
/** Bend a planar sheet onto a cylinder. Radius in #param_radius. */
#define CU_HIST_SHEET_WRAP 30
/**
 * Annular band. Inner radius in #param_radius, wall thickness in #param_depth,
 * width along the axis in #param_angle.
 */
#define CU_HIST_SHEET_RING 31
/** Prongs around one seated stone. Count in #param_count, height in #param_radius. */
#define CU_HIST_SHEET_PRONG 32
/** A bezel wall around one seated stone. */
#define CU_HIST_SHEET_BEZEL 33
/** A round brilliant at one seated stone. The gem object is the output. */
#define CU_HIST_SHEET_GEM 34
/** A short line of text cut into the inner wall. The words are in #name_count. */
#define CU_HIST_SHEET_ENGRAVE 35
/**
 * A pattern carried onto a face of another body (the first input), the face in #refs. Angle in
 * #param_angle, overlap in #param_depth (zero: picked), the rest in #sheet_anchor,
 * #sheet_scale and #sheet_center.
 */
#define CU_HIST_SHEET_FLOW 36
/**
 * The face in #refs raised along its normal by a height that is zero on its boundary, from its
 * outline or an image (R3-R5 of memo/relief_plan.md); the fields from #sheet_rise on.
 */
#define CU_HIST_SHEET_PILLOW 37
/**
 * The regions of a sketch (the first input) pressed into the face in #refs, then raised as the
 * pillow raises a face (R4, the fade): no Boolean, the faces around keep their surfaces.
 */
#define CU_HIST_SHEET_FADE 38
/** Audited TPMS quad atlas, with a persistent NURBS control archive as input. */
#define CU_HIST_TPMS_RECONSTRUCT 39
/**
 * The regions of a sketch (the first input, the regions in #regions) pressed into the face in
 * #refs: the face is split along their outlines, nothing is raised or cut.
 */
#define CU_HIST_SHEET_IMPRINT 40
/**
 * The regions of a sketch (the first input, the regions in #regions), each a flat face of an open
 * sheet bounded by the curves of the sketch: the planar sheet of GN10a.
 */
#define CU_HIST_SHEET_PLANAR 41
/** Local CurveSheet Euler edits, replayed on the sheet they name. */
#define CU_HIST_SHEET_TOPOLOGY 54

/** #CurveHistStep.param_operation for #CU_HIST_SHEET_TOPOLOGY. */
#define CU_SHEET_TOPOLOGY_SPLIT_EDGE 0
#define CU_SHEET_TOPOLOGY_CONNECT_VERTICES 1
#define CU_SHEET_TOPOLOGY_MERGE_FACES 2
#define CU_SHEET_TOPOLOGY_DISSOLVE_VERTEX 3
#define CU_SHEET_TOPOLOGY_INSET_REGION 4
#define CU_SHEET_TOPOLOGY_OFFSET_LOOP 5

/** Read-only Surface menu constructors (GN10e). */
#define CU_HIST_BIRAIL 42
#define CU_HIST_TRIRAIL 43
#define CU_HIST_PIPE 44
#define CU_HIST_SQUARE 45
#define CU_HIST_XNURBS 46
#define CU_HIST_CONSTRAINED 47
#define CU_HIST_CORNER_PATCH 48
#define CU_HIST_CENTER_FILL 49
#define CU_HIST_OFFSET_SURFACE 50
#define CU_HIST_FIT_MESH 51
#define CU_HIST_PLANAR_CURVES 52
#define CU_HIST_SHEET_TRANSFORM 53
#define CU_HIST_SHEET_DEFORM 55
/** A body array owns multiple independent CurveSheet output objects. */
#define CU_HIST_SHEET_ARRAY 56

/** #CurveHistStep.sheet_array_mode. */
#define CU_SHEET_ARRAY_LINEAR 0
#define CU_SHEET_ARRAY_RECTANGULAR 1
#define CU_SHEET_ARRAY_CIRCULAR 2
#define CU_SHEET_ARRAY_CURVE 3

/** #CurveHistStep.sheet_array_flag. */
#define CU_SHEET_ARRAY_BIDIRECTIONAL (1 << 0)
#define CU_SHEET_ARRAY_TOTAL_LENGTH (1 << 1)
#define CU_SHEET_ARRAY_FOLLOW_TANGENT (1 << 2)
/** #CurveHistInput.role of the Array path reference. */
#define CU_HIST_INPUT_ROLE_ARRAY_PATH 5
#define CU_HIST_INPUT_ROLE_ARRAY_DIRECTION 6
#define CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B 7
#define CU_HIST_INPUT_ROLE_ARRAY_AXIS 8
/** #CurveHistArrayInstance.flag */
#define CU_SHEET_ARRAY_INSTANCE_SUPPRESSED (1 << 0)

/** #CurveHistStep.sheet_deform_flag. */
#define CU_HIST_DEFORM_MIRROR_U (1 << 0)
#define CU_HIST_DEFORM_SWAP_UV (1 << 1)
#define CU_HIST_DEFORM_FLIP_N (1 << 2)
#define CU_HIST_DEFORM_REBLEND (1 << 3)

/** Non-spline construction inputs in #CurveHistInput.role. */
#define CU_HIST_INPUT_POINT 100
#define CU_HIST_INPUT_MESH 101

/** #CurveHistStep.sheet_source */
#define CU_RELIEF_SOURCE_OUTLINE 0
#define CU_RELIEF_SOURCE_IMAGE 1
/** #CurveHistStep.sheet_relief_flag */
#define CU_RELIEF_INVERT (1 << 0)
/** #CurveHistStep.sheet_profile: across the width in from the outline. */
/** An arc of a circle, level where it ends. */
#define CU_RELIEF_ROUND 0
/** A straight slope. */
#define CU_RELIEF_CHAMFER 1
/** Half a cosine wave: level at both ends, so it meets the face around it tangent (G1). */
#define CU_RELIEF_FADE 2

/** #CurveHistStep.flag */
#define CU_HIST_SUPPRESSED (1 << 0)
#define CU_HIST_DIM_RADIUS (1 << 1)
#define CU_HIST_DIM_DEPTH (1 << 2)
#define CU_HIST_DIM_ANGLE (1 << 3)
#define CU_HIST_DIM_COUNT (1 << 4)
/** Replay includes this step and stops. Later steps are left as they are. */
#define CU_HIST_ROLLBACK_STOP (1 << 5)
/** A step that keeps its result through replays unless asked: a changed setting sets this. */
#define CU_HIST_RERUN (1 << 6)
/** The last replay could not run this step: its result is the one before it, and it says so. */
#define CU_HIST_FAILED (1 << 7)
/**
 * A face offset whose distance goes along the outward normal of the solid, so a positive one
 * makes a bore smaller. Without it, an older step: a positive distance grows the radius of a
 * cylinder or a cone whichever way the face points, and replays so.
 */
#define CU_HIST_OFFSET_OUTWARD (1 << 8)
/**
 * Extrude of open sketch chains (#CU_HIST_EXTRUDE). The region's keys are sketch entity uids,
 * not a closed region.
 */
#define CU_HIST_OPEN_EXTRUDE (1 << 9)
/** That open extrude is centered on the profile instead of starting on it. */
#define CU_HIST_OPEN_SYMMETRIC (1 << 10)
/** General curve projection imprint; inputs hold the source curve, extrude_dir the projection. */
#define CU_HIST_IMPRINT_CURVE (1 << 11)

}  // namespace blender
