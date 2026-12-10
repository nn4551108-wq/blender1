/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * What the editor part of the sheet code (editors/curve/editcurve_sheet.cc) uses of the kernel
 * part (sheet_kernel.cc), in the order the kernel defines it: its types, and its functions, which
 * are documented where they are defined. GN3 of memo/geometry_nodes_port_plan.md.
 */

#include <functional>
#include <optional>
#include <string>

#include "BLI_array.hh"
#include "BLI_function_ref.hh"
#include "BLI_map.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_set.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

#include "GEO_sheet_op.hh"
#include "GEO_sheet_solve.hh"

namespace blender {

/* sheet_state.inc */

/**
 * What was tried at one corner hole and what made it: one entry per corner constructor that
 * was considered, in the order they were, as "name: result". The corner constructors are,
 * in order: `octant` (one eighth of the rolling ball, for an equal-radius orthogonal corner),
 * `plate` (one thin-plate patch over the whole hole), `plate-split` (two, split along the
 * crease a sharp edge carries into the hole), and `close` (cut back round an edge that runs
 * into the corner, then patch). A fillet run collects them while the kernel state has
 * `corner_traces` set.
 */
struct CornerTrace {
  int vert = 0;
  float3 co = float3(0.0f);
  Vector<std::string> steps;
  /** The constructor that made the corner face, or empty. */
  std::string built;
};

/* #SheetLocalTrack is in GEO_sheet_op.hh: an operation's result has one too. */

/** The topology logs of the bodies (sheet_delta.inc). */
struct SheetDeltaTables;

struct SheetKernelState {
  /**
   * A geometry node runs the kernel: the body is a curve outside of Main that the depsgraph is
   * evaluating. Nothing is tagged for it.
   */
  bool in_node = false;
  /** A replay checks the body even if #CURVESHEET_VALIDATE is off, and only reads. */
  bool validate_force = false;
  /** The second distance of the chamfer being cut; negative cuts both faces at the radius. */
  float chamfer_distance_b = -1.0f;
  /** While set, a fillet run collects how it built each corner (#corner_trace_begin). */
  Vector<CornerTrace> *corner_traces = nullptr;
  /**
   * The history step a replay runs, 0 outside a replay: the steps from it on were made after
   * the one that runs, and what they read must not change what it does (#profile_sketch).
   */
  int replay_step = 0;
  /** Nonzero while an operation works on a sheet it will put back: its stages are not audited. */
  int delta_quiet = 0;
  /** A commit or a rollback was checked: a shown seam table measures again (#sheet_tag). */
  bool seam_dirty = false;
  /** The most recent #sheet_local_commit that stood, for Python and the operators' reports. */
  bool has_local_last = false;
  SheetLocalTrack local_last;
  /** Edge ids of the hole a construction step patches: #collect_hole takes the loop with most. */
  Vector<int> patch_hole_want;
  /** Levels chosen for single hole edges in the running patch, by edge id (the chips on a hole).
   */
  Map<int, int> patch_edge_levels;
  /**
   * The topology logs the operation keeps its bodies' epochs in; null: the ones its thread shares
   * (#sheet_delta_tables). A node's call has its own, so calls on other threads never meet.
   */
  SheetDeltaTables *delta_tables = nullptr;
};

SheetKernelState &sheet_state();

/* sheet_body_core.inc */

bool sheet_profile_enabled();

float sheet_tol_of(const Curve *cu);

void sheet_hist_clear(Curve *cu);

Nurb *nurb_at(Curve *cu, int index);

int nurb_index(Curve *cu, const Nurb *nu);

bool is_face_nurb(const Nurb *nu);

void side_point(const Nurb *nu, int side, float t, float p[3], float inward[3]);

bool face_exact_ok(const Nurb *nu);

bool face_eval(const Nurb *nu, float s, float t, float p[3], float du[3], float dv[3]);

void clear_sheet_shares(Curve *cu);

CurveSheetFace *face_by_id(Curve *cu, int face_id);

CurveSheetEdge *edge_by_id(Curve *cu, int edge_id);

CurveSheetVertex *vert_by_id(Curve *cu, int vert_id);

/* sheet_delta.inc */

/** How a new element relates to an older one. */
enum SheetRel : char {
  /** Made from `parent`: a fillet face from its edge, an intersection curve from two faces. */
  SREL_GENERATED = 'g',
  /** One of the pieces `parent` was cut into. */
  SREL_SPLIT = 's',
  /** `parent` was merged into `child`, which stays. */
  SREL_MERGED = 'm',
  /** `child` replaces `parent`: the same element with a new body. */
  SREL_MODIFIED = 'x',
};

/** What a new element is for. Zero is not said yet. N1 stores these in the tags. */
enum SheetRole : char {
  SROLE_NONE = 0,
  SROLE_SIDE = 1,
  SROLE_CAP_START = 2,
  SROLE_CAP_END = 3,
  SROLE_LATERAL_EDGE = 4,
  SROLE_INTERSECTION_EDGE = 5,
  SROLE_FILLET = 6,
  SROLE_CHAMFER = 7,
  SROLE_CORNER = 8,
  SROLE_OFFSET = 9,
  SROLE_DRAFT = 10,
  SROLE_PATCH = 11,
  SROLE_WALL = 12,
  SROLE_IMPORTED = 13,
  SROLE_UNKNOWN = 14,
};

void sheet_delta_begin(const Curve *cu);

void sheet_delta_collect(const Curve *cu, Map<int, char> &r_ids);

void sheet_delta_link(
    const Curve *cu, const int parent, const int child, const char rel, const char role = 0);

int sheet_delta_mark(const Curve *cu);

Map<const Curve *, std::pair<int, int>> &sheet_delta_snapshot_marks();

void sheet_delta_snapshot_mark(const Curve *snap, const Curve *cu);

void sheet_delta_snapshot_rewind(const Curve *snap, const Curve *cu);

void sheet_unlink(Curve *cu, ListBaseT<CurveSheetFace> *list, CurveSheetFace *e);
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetLoop> *list, CurveSheetLoop *e);
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetEdge> *list, CurveSheetEdge *e);
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetVertex> *list, CurveSheetVertex *e);
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetCurve> *list, CurveSheetCurve *e);
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetCarrier> *list, CurveSheetCarrier *e);

void sheet_delta_stage(Object *ob, const char *stage);

/* sheet_curve.inc */

float seg_param(const float a[3], const float b[3], const float p[3], float *r_t);

float3 curve_kind_point(const CurveSheetCurve *curve, double t);

CurveSheetCurve *curve_by_id(Curve *cu, const int curve_id);

int curve_slot_of(const CurveSheetCurve *curve, const int edge_id);

float *curve_slot_uv(const CurveSheetCurve *curve, const int slot);

float3 curve_co(const CurveSheetCurve *curve, const int i);

void sheet_face_point(const Nurb *nu, const float s, const float t, float p[3]);

float sheet_sample_tol(Curve *cu);

float project_point(const Nurb *nu,
                    const float p[3],
                    const float2 *seed,
                    const float accept,
                    float2 &r_uv,
                    const bool local_only = false);

float curve_closest(const CurveSheetCurve *curve, const float3 &p, int &r_seg, float &r_t);

float3 curve_sample_point(const CurveSheetCurve *curve, const int seg, const float f);

bool coedge_uv(Curve *cu, const CurveSheetEdge *edge, Vector<float2> &r_uv);

/** \} */

/**
 * The part of a carrier that some faces cover, as UV polygons of their loops, kept
 * per face: the inner face of a closed imprint lies in the hole of the face around
 * it, and is still covered. A carrier with one face on its four sides is whole.
 */
struct NurbRegion {
  struct Face {
    Vector<Vector<float2>> outer;
    Vector<Vector<float2>> holes;
    /** Every closed chain of coedges of every loop, as walked. A loop on the parameter sides
     * is the rectangle in `outer`, and its rails are here. */
    Vector<Vector<float2>> rings;
    /** The carrier is closed in U, in V: its polygons are unwrapped across the seam, and a
     * point is tested a turn either way too. */
    bool cyclic[2] = {false, false};
    /** A region between two loops that wind around one periodic direction. */
    int band_axis = -1;
    float band_outer = 0.0f;
    float band_hole = 0.0f;
  };
  bool whole = true;
  Vector<Face> faces;
};

void region_add_face(Curve *cu, NurbRegion &region, const int face_id);

bool region_contains(const NurbRegion &region, const float2 &uv);

/* sheet_ref.inc */

bool sheet_ref_has_source(const CurveHistRef &ref, const int slot);

void face_inside_point(Curve *cu, int face_id, float co[3]);

void sheet_ref_probe(Curve *cu, const int elem_id, const short kind, float r_co[3]);

void sheet_ref_make(Curve *cu, const int elem_id, const short kind, CurveHistRef &r_ref);

void sheet_refs_of_edges(Curve *cu, const Span<int> edge_ids, Vector<CurveHistRef> &r_refs);

void sheet_refs_of_faces(Curve *cu, const Span<int> face_ids, Vector<CurveHistRef> &r_refs);

/* sheet_body_sew.inc */

int sheet_sew(Object *ob, const Span<int> bound = {});

/* sheet_body_rebuild.inc */

void sheet_assign_kind(Curve *cu);

void sheet_sync_trims(Object *ob, Curve *cu);

bool sheet_validate(Object *ob, const char *stage);

void fillet_chain_collect(Curve *cu,
                          CurveSheetEdge *seed,
                          Vector<CurveSheetEdge *> &r_chain,
                          bool &r_closed,
                          bool over_rounds = false);

bool coedge_points(Curve *cu, const CurveSheetEdge *edge, Vector<float3> &r_pts);

bool face_inward_dir(Curve *cu,
                     const CurveSheetFace *face,
                     const Nurb *nu,
                     const float3 &n,
                     const float3 &t,
                     const float3 &mid,
                     float len,
                     float3 &r_dir);

/**
 * Where a fillet gave up. A chain fails in one of these and says so, so a run that skipped
 * several chains can say which stage each of them stopped at instead of one message for all.
 */
enum FilletStage {
  /** Finding and following the chain along the sheet. */
  FILLET_STAGE_CHAIN = 0,
  /** The rails: where the rolling ball touches the two faces along the edge. */
  FILLET_STAGE_RAIL,
  /** The section carried along the chain. */
  FILLET_STAGE_SECTION,
  /** Where an end of the chain meets the faces beyond it. */
  FILLET_STAGE_END,
  /** The corner between fillets meeting at a vertex. */
  FILLET_STAGE_CORNER,
  /** Cutting the support faces and sewing the fillet in. */
  FILLET_STAGE_COMMIT,
};

/** One chain or group that was skipped, with the stage it stopped at and what it saw there. */
struct FilletSkip {
  /** The chain that was skipped, to show it: pairs of points, one per segment. */
  Vector<float3> pairs;
  FilletStage stage = FILLET_STAGE_CHAIN;
  const char *why = "";
  /** The end vertices of the chain as planned, to put the failure on its corners. */
  int end_vert[2] = {0, 0};
};

void sheet_rebuild(Object *ob);

bool ed_sheet_is_body(const Object *ob);

void object_to_object(Object *src, Object *dst, Nurb *nu);

/* sheet_body_patch_build.inc */

struct ChainLink {
  CurveSheetEdge *edge = nullptr;
  bool rev = false;
};

Vector<int> &patch_hole_want();

void collect_hole(Curve *cu, Vector<ChainLink> &hole);

Map<int, int> &patch_edge_levels();

bool curve_ends(const Nurb *nu, float a[3], float b[3]);

void curve_at(const Nurb *nu, float t, float p[3]);

/* sheet_body_guides.inc */

void write_uv_trim(Nurb *nu, const Vector<float> &uv, int trim_type);

/* sheet_body_patch_ops.inc */

/** What a sheet patch is asked for: the operator's settings, or a construction step's. */
struct SheetPatchSettings {
  int method = 0;
  int topology = 0;
  int preference = 0;
  int smoothness = 1;
  int g1_mode = 0;
  int g2_mode = 0;
  float tol = 0.0f;
  /** Per hole edge in the hole's order, -1 for the overall smoothness. */
  int edges[16];
  /** Hole edges by id, in order, when they are known: their levels instead of #edges. */
  Vector<int> hole_ids;
  Vector<int> hole_levels;
  /** Selected curves and empties shape the patch (not in a construction step). */
  bool use_selection = true;
  /** A private build, without dependency graph or draw notifications. */
  bool preview = false;
};

Set<int> sheet_face_ids(const Curve *cu);

/** What a patch fill says about itself: why it failed, or what it did. */
struct SheetPatchNote {
  const char *err = nullptr;
  std::string info;
};

bool sheet_patch_fill(Object *sheet,
                      const SheetPatchSettings &s,
                      const Span<Object *> selected,
                      Vector<int> *r_hole_ids,
                      Vector<int> *r_hole_levels,
                      SheetPatchNote &r_note);

/* sheet_body_offset.inc */

int sheet_extend_side(Object *ob, CurveSheetEdge *edge, const float distance);

/* sheet_body_ops.inc */

Curve *sheet_snapshot(Object *ob);

void sheet_restore(Object *ob, const Curve *snap);

/* sheet_body_fillet.inc */

/** What one run of the edge fillet does. */
struct FilletOpts {
  float radius = 0.1f;
  /** The other face of a chamfer. Zero cuts both faces at #radius. */
  float distance_b = 0.0f;
  bool chamfer = false;
  bool tangent_chain = true;
  bool numeric = false;
  /** How far chains stop short of a vertex where three or more meet. Zero: as far as the corner
   * needs. */
  float setback = 0.0f;
  Span<std::pair<int, float>> edge_radii;
};

/** How the chains that end at one vertex are joined there. */
enum FilletCornerKind {
  /** One chain ends here: an ordinary end on the faces beyond, not a corner. */
  FILLET_CORNER_END = 0,
  /** Two chains, and the vertex has three shared edges: the third stays sharp. The second
   * fillet ends on the first, along the curve where they meet. */
  FILLET_CORNER_MITER,
  /** Three or more chains, or two at a vertex where more edges meet: the chains stop short
   * and a corner face closes the hole between them. */
  FILLET_CORNER_BLEND,
};

/** One row of the corner table, and what became of the corner. */
struct FilletCorner {
  int vert = 0;
  float3 co = float3(0.0f);
  /** Chains that end here, and shared edges that meet here before any fillet. */
  int ends = 0;
  int valence = 0;
  /** The filleted edges by kind, at this vertex. */
  int convex = 0;
  int concave = 0;
  int unknown = 0;
  FilletCornerKind kind = FILLET_CORNER_END;
  /** Every chain ending here was made. */
  bool made = false;
  /** A corner face was made next to it. */
  bool patched = false;
  /** The corner constructors tried next to it, in order, and the one that made its face. */
  Vector<std::string> steps;
  std::string built;
  /** The chains ending here that were skipped, each as "stage: why". */
  Vector<std::string> fails;
};

/** How a run went. A chain that could not be rounded leaves the sheet as it was. */
struct FilletResult {
  int made = 0;
  int skipped = 0;
  const char *why = "Could not fillet any selected edge";
  /** Set when the failure was at a corner: the vertices whose fillets were left in place. */
  Vector<int> degraded_verts;
  Vector<FilletSkip> skipped_edges;
  /** Every vertex where selected chains end, with its row of the corner table. */
  Vector<FilletCorner> corners;
};

Vector<int> fillet_todo(Curve *cu, const int want);

FilletResult sheet_fillet_apply(Object *ob, const Span<int> todo, const FilletOpts &o);

bool sheet_thicken_body(Object *ob, float thickness, bool hollow, int *r_made, const char **r_err);

/* sheet_local.inc */

bool sheet_validate_forced(Object *ob, const char *stage);

/* #SheetLocalTrack is in GEO_sheet_op.hh: the kernel state keeps the last one. */

/** What one local operation did. */
struct SheetLocalResult {
  enum class Status : char { Ok, Refused, Event, Failed };
  Status status = Status::Ok;
  const char *why = nullptr;
  /** Set by #sheet_local_commit on a call that stood. */
  SheetLocalTrack track;

  static SheetLocalResult done()
  {
    return {};
  }
  static SheetLocalResult refused(const char *why)
  {
    return {Status::Refused, why, {}};
  }
  static SheetLocalResult event(const char *why)
  {
    return {Status::Event, why, {}};
  }
  static SheetLocalResult failed(const char *why)
  {
    return {Status::Failed, why, {}};
  }
  bool ok() const
  {
    return status == Status::Ok;
  }
};

/** What the frame checks once the body is done, before it lets the result stand. The body fills
 * it in, so what it checks can depend on what the body measured before it changed anything. */
struct SheetLocalCheck {
  /** One closed solid, turned the right way, with no open edge. */
  bool solid = false;
  /** The exact volume it has to end at, to `volume_rel` of it (or of 1, if that is larger). */
  bool has_volume = false;
  double volume = 0.0;
  double volume_rel = 1.0e-5;
  /** The reason given when a check above does not hold. */
  const char *why = "The local edit did not close";
  /** A full validation forced at this stage, when set. */
  const char *validate_stage = nullptr;
  const char *validate_why = nullptr;
  /** Whether the edit did what was asked for, against the body before it. */
  std::function<bool(Curve *before, const char **r_why)> intent;
  /** `SHEET_LOCAL_WHY=1` prints the checks that do not hold, with this name. */
  const char *name = "local";
};

SheetLocalResult sheet_local_verify(Object *ob, const SheetLocalCheck &check, Curve *before);
/** Both outputs must be nonempty closed solids and together conserve the input volume. */
bool sheet_split_verify(Object *outer, Object *inner, Curve *before, const char **r_error);

SheetLocalTrack sheet_local_track_since(Curve *cu,
                                        const int mark,
                                        const int faces_before,
                                        const Map<int, char> &start);

template<typename Body> SheetLocalResult sheet_local_commit(Object *ob, Body &&body)
{
  Curve *before = sheet_snapshot(ob);
  if (before == nullptr) {
    return SheetLocalResult::refused("Could not save the sheet before the edit");
  }
  BLI_SCOPED_DEFER([&]() { BKE_id_free(nullptr, before); });
  Curve *cu = id_cast<Curve *>(ob->data);
  const int mark = sheet_delta_mark(cu);
  const int faces_before = BLI_listbase_count(&cu->sheet_faces);
  Map<int, char> start;
  sheet_delta_collect(cu, start);
  SheetLocalCheck check;
  SheetLocalResult result = body(before, check);
  if (result.ok()) {
    result = sheet_local_verify(ob, check, before);
  }
  if (!result.ok()) {
    sheet_restore(ob, before);
    return result;
  }
  result.track = sheet_local_track_since(id_cast<Curve *>(ob->data), mark, faces_before, start);
  /* A frame inside another (the groups of a faces change) is part of that call: the outer one
   * says what the call did when it stands. */
  SheetKernelState &state = sheet_state();
  state.local_last = result.track;
  state.has_local_last = true;
  return result;
}

/* sheet_shell_types.inc */

/**
 * What a face surface was extruded from, as its tags say. Only a hint: a Boolean checks it
 * against the carriers before relying on it.
 */
struct SheetProfileSource {
  /** The sketch of the extrude step. Null when the tags do not name one. */
  const Object *sketch = nullptr;
  /** The #SketchEntity.uid a side wall was swept from. Zero for a cap. */
  int uid = 0;
  bool cap = false;
};

/** Keyed by the surface, not its index: a Boolean drops faceless surfaces and renumbers. */
using SheetProfileSources = Map<const Nurb *, SheetProfileSource>;

/** The exact mass properties of a sheet (sheet_mass.inc). */
struct SheetMass {
  /** Local space of the object. Volume is signed: positive when the faces point outwards. */
  double volume = 0.0;
  double area = 0.0;
  double centroid[3] = {0.0, 0.0, 0.0};
  /** Surface-area centroid, also defined for a measured open sheet. */
  double area_centroid[3] = {0.0, 0.0, 0.0};
  bool area_centroid_valid = false;
  /** Inertia about the centroid for unit density: xx, yy, zz, xy, yz, zx. */
  double inertia[6] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
  bool closed = false;
  int faces = 0;
  /** Faces whose boundary has a curve that is neither a line nor a circle: their error is the
   * chord error of the stored samples. */
  int sampled_faces = 0;
  /** Faces that could not be integrated: the numbers above leave them out. */
  int failed_faces = 0;
  /** Why the first of them failed. */
  const char *failure = nullptr;
};

/* sheet_segments.inc */

struct SheetIntersectionUse {
  int segment = -1;
  int first = 0, last = 0;
  bool reversed = false;
};

struct SheetIntersectionSegment {
  int relation_id = 0, branch_id = 0;
  int nu[2] = {-1, -1};
  int vertex[2] = {0, 0};
  Vector<float3> co;
  Vector<float2> uv[2];
  /** Exact geometry metadata. Its sample/slot pointers are never owned here. */
  CurveSheetCurve geometry{};
  Vector<int> emitted_coedges;
  int result_curve = 0;
  int result_coedges[2] = {0, 0};
  bool result_reversed[2] = {false, false};
};

struct SheetIntersectionTable {
  Vector<SheetIntersectionSegment> segments;
};

/* sheet_shell_fwd.inc */

bool sheet_mass_compute(Curve *cu, SheetMass &r);

CurveSheetCarrier *carrier_new(Curve *cu, int nu_index);

CurveSheetCarrier *face_carrier(Curve *cu, const CurveSheetFace *face);

CurveSheetCarrier *nurb_carrier(Curve *cu, int nu_index);

void carrier_kind_copy(CurveSheetCarrier *dst, const CurveSheetCarrier *src);

void carrier_transform(CurveSheetCarrier *carrier, const float mat[4][4]);

void carrier_flip(CurveSheetCarrier *carrier);

void curve_set_between(Curve *cu, CurveSheetCurve *curve);

void sheet_kind_cut_curves(Curve *cu, int first_id, Span<int> body_a, Span<int> body_b);

bool face_plane(Curve *cu, const CurveSheetFace *face, float tol, float3 &r_normal);

float3 d3f(const double v[3]);

void face_centroid(Curve *cu, int face_id, float co[3]);

bool sheet_move_apply(
    Object *ob, int face_id, const float3 &dir, float distance, const char **r_err);

void carrier_nurb_moved(Curve *cu, int nu_index);

Vector<CurveSheetEdge *> edges_of_loop(Curve *cu, int loop_id);

bool face_has_hole(const Curve *cu, int face_id);

void sheet_kef_face(Curve *cu, int face_id);

void world_points_to_local(Object *ob, const EdSSIResult *ssi, Vector<float> &pts);

int imprint_on_nu(Object *ob,
                  int nu_index,
                  const Vector<float> &pts,
                  bool closed,
                  const Span<int> breaks = {},
                  const Span<int> point_vertex_ids = {},
                  SheetIntersectionTable *table = nullptr,
                  const Span<SheetIntersectionUse> segment_uses = {});

bool ray_triangle_uv(const float orig[3],
                     const float dir[3],
                     const float a[3],
                     const float b[3],
                     const float c[3],
                     float *r_t,
                     float *r_ndot,
                     float *r_wb,
                     float *r_wc);

bool body_contains(Curve *cu, const Vector<int> &nus, const float co[3]);

void drop_faceless_nurbes(Object *ob);

/** The circle the samples lie on, within `tol`: through the first, a middle and a late one. */
bool samples_circle(
    Span<float3> pts, float tol, float3 &r_center, float3 &r_axis, float &r_radius);

/** How a sheet edge came out as a curve (#sheet_edge_curve). */
enum ExtractKind { EXTRACT_LINE, EXTRACT_ARC, EXTRACT_SIDE, EXTRACT_FIT };

/**
 * The curve of a sheet edge in the object's space, running the way `edge` does: a line, a
 * circular arc, the exact piece of a face side, or else a fit through its samples within
 * `sheet_tol`.
 */
Nurb *sheet_edge_curve(Curve *cu, const CurveSheetEdge *edge, ExtractKind *r_kind);
/** Preserve a source curve under its affine projection onto a planar carrier. */
bool sheet_imprint_source_geometry(Object *body,
                                   int face_id,
                                   const Nurb *source_world,
                                   const float3 &direction,
                                   int first_curve_id,
                                   const char **r_error);

/** Turn the open curve around: control points and knots in reverse, the same domain. */
void extract_curve_reverse(Nurb *nu);

/** Drop the vertices no coedge uses any more. */
void sheet_drop_loose_verts(Curve *cu);

/** After faces of `ob` were removed: sew what is left again, kinds, trims. */
void sheet_after_face_removal(Object *ob);

bool carrier_normal_uv(const Nurb *nu, const float2 &uv, float3 &r_n);

int sheet_boolean_bodies(Object *shell,
                         const Vector<int> &body_a,
                         const Vector<int> &body_b,
                         int op_type,
                         const char **r_msg,
                         bool require_closed_result,
                         const SheetProfileSources *profiles = nullptr,
                         bool *r_prisms = nullptr,
                         Object *slice_inside = nullptr);

void flip_face_nurb(Nurb *nu);

Vector<int> sheet_face_nurbs(Curve *cu, const bool with_faces);

int ed_sheet_boolean_tool(Object *sheet, Object *tool, const int op_type, const char **r_msg);
/** Slice by the retained finite sheet, using shared intersection intervals for both caps. */
bool sheet_slice_finite(Object *sheet, Object *tool, Object *inside, const char **r_error);

bool ed_sheet_contains_world(Object *sheet, const float co[3]);

bool face_is_whole(Curve *cu, const CurveSheetFace *face);

Nurb *detach_face(Object *ob, CurveSheetFace *face);

bool sheet_pull_apply(Object *ob, const int face_id, const float distance, const char **r_err);

bool extend_linear_carrier(Curve *cu, const int nu_index, const float a);

/* sheet_patch_map.inc */

/**
 * The old normalized UV of a patch to its new one: `uv' = col_u * u + col_v * v + b`. An affine
 * map moves a NURBS curve in UV by moving its control points, so pcurves and trims stay exact.
 */
struct SheetPatchMap {
  float2 col_u = float2(1.0f, 0.0f);
  float2 col_v = float2(0.0f, 1.0f);
  float2 b = float2(0.0f);

  float2 apply(const float2 &uv) const
  {
    return col_u * uv.x + col_v * uv.y + b;
  }
  float det() const
  {
    return col_u.x * col_v.y - col_v.x * col_u.y;
  }
};

/** What #sheet_patch_remap does with the coedges that were on a parameter side. */
enum class SheetSideRule {
  /** Measure each coedge of the patch again (#sheet_coedge_resync_side). */
  Measure,
  /** Every one becomes a trim: the patch grew past all of them (#extend_linear_carrier). */
  ToTrim,
};

bool sheet_patch_remap(Curve *cu,
                       const int nu_index,
                       const SheetPatchMap &map,
                       const SheetSideRule rule = SheetSideRule::Measure);

void sheet_patch_resync_sides(Curve *cu, const int nu_index);

/* sheet_shell_imprint_loop.inc */

int ed_sheet_imprint_loops_pressed(Object *ob,
                                   int face_id,
                                   const float *const *loops,
                                   const int *counts,
                                   int loop_num,
                                   const char **r_err,
                                   Vector<int> *r_inner_faces,
                                   const Vector<int> *loop_breaks,
                                   const int step_id);

/* sheet_shell_boolean.inc */

int sheet_boolean_run(Object *sheet,
                      const Span<Object *> tools,
                      const int op_type,
                      const int step_id,
                      const char **r_msg);

/* sheet_shell_pull_face.inc */

bool face_neighbors_coplanar(Curve *cu, CurveSheetFace *face, const float flat);

/* sheet_roll.inc */

/* -------------------------------------------------------------------- */
/** \name Surfaces in double
 * \{ */

/** Point, derivatives and unit normal (dU x dV) of a surface at normalized UV. */
struct RollJet {
  double3 p, su, sv, suu, suv, svv;
  double3 n, nu, nv;
  /**
   * How far the point lies past the end of an open direction in which the surface is not
   * linear: there it is extrapolated, not exact. Past the end of a linear direction, as of a
   * plane or along a cylinder, the surface runs on exactly.
   */
  double out = 0.0;
};

float3 f3(const double3 &v);

bool roll_jet(const Nurb *nu, const double2 &uv, RollJet &r);

/* sheet_chain_sweep.inc */

void carrier_set_free(Curve *cu, CurveSheetCarrier *carrier, float tol);

void curve_set_free(CurveSheetCurve *curve, float tol, short flag);

/* sheet_chain_coedge.inc */

CurveSheetEdge *loop_step(Curve *cu, const CurveSheetEdge *edge, const int step);

/* sheet_kind.inc */

bool carrier_is_analytic(const CurveSheetCarrier *carrier);

void carrier_set_plane(
    Curve *cu, CurveSheetCarrier *carrier, const float3 &origin, float3 normal, const short flag);

void carrier_set_cylinder(Curve *cu,
                          CurveSheetCarrier *carrier,
                          const float3 &origin,
                          const float3 &axis,
                          const float radius,
                          const short flag);

/** Recognize a ruled extrusion (a line becomes a plane, a circular arc a cylinder). */
void sheet_note_ruled_carriers(Object *ob);

/**
 * Curves created after `min_id` with no kind yet: a straight span becomes a line and a span that
 * lies on a circle becomes a circle, within the sheet tolerance.
 */
void sheet_note_curves_after(Curve *cu, int min_id);

/**
 * A closed cylindrical solid on `tool` (wall and two caps), axis through `origin`, from `h0` to
 * `h1` along `axis`. The object must already be a surface. False leaves it empty.
 */
bool sheet_build_cylinder_solid(Object *tool,
                                const float3 &origin,
                                const float3 &axis,
                                float radius,
                                float h0,
                                float h1,
                                const char **r_err);
/** The closed positive-radius portion of a conical carrier over [h0, h1]. */
bool sheet_build_cone_solid(Object *tool,
                            const float3 &origin,
                            const float3 &axis,
                            float radius,
                            float slope,
                            float h0,
                            float h1,
                            const char **r_err);

float carrier_distance(const CurveSheetCarrier *carrier, const float3 &p);

/* sheet_body_ray.inc */

bool ed_sheet_ray_face(Object *sheet,
                       const float orig[3],
                       const float dir[3],
                       SheetFaceHit *r_hit);

bool ed_sheet_face_frame(Object *sheet, const int face_id, float r_co[3], float r_normal[3]);

/* sheet_body_feature.inc */

void ed_sheet_feature_loops(Object *ob, int side_count, Span<int> loop_sizes);

/* sheet_offset_types.inc */

/**
 * A carrier the kernel operators can move: a plane through `o` with normal `n`, or, with
 * `cylinder` set, a surface swept by a line turning around `axis` through `o`. That is a
 * cylinder of `radius`, or a cone when `slope` is not zero: then `radius` is taken at `o` and
 * grows by `slope` per unit along the axis. #k_read_plane reads planes and cylinders only, so
 * code written for cylinders never sees a cone; #k_read_law reads cones too.
 */
struct KPlane {
  float3 n;
  float3 o;
  bool cylinder = false;
  float radius = 0.0f;
  float slope = 0.0f;
  float3 axis{0.0f, 0.0f, 1.0f};
  int carrier_id = 0;
  int nu_index = -1;

  /** The radius at `height` along the axis from `o`. */
  float radius_at(const float height) const
  {
    return radius + height * slope;
  }
};

/* sheet_offset_meet.inc */

bool k_read_plane(const CurveSheetCarrier *carrier, KPlane &r);
bool k_read_law(const CurveSheetCarrier *carrier, KPlane &r);

/* sheet_offset_edit.inc */

void k_gather_offset_faces(Curve *cu,
                           const Span<int> seeds,
                           const bool with_tangent,
                           const float tol,
                           Vector<int> &r_faces);

/* sheet_offset_slice.inc */

enum class KSliceState { Ready, NoMeet, Tangent };

/* sheet_offset_state.inc */

bool sheet_heal_between_planes(Object *ob, int face_id, const char **r_err);

/** What a stage of #sheet_offset_faces decided: go on, or the offset is over either way. */
enum class KStage { Next, Done, Failed };

/* sheet_offset_corner.inc */

enum class KCornerState { Ready, TopologyEvent, Failed };

/* sheet_offset_faces.inc */

bool sheet_offset_faces(Object *ob,
                        const Span<int> seeds,
                        const float distance,
                        const bool with_tangent,
                        const char **r_err,
                        const bool radius_grows = false,
                        const Span<std::pair<int, float>> face_distances = {});

/* sheet_kernel.inc */

Nurb *k_quad_nurb(const float3 &a, const float3 &b, const float3 &c, const float3 &d);

bool k_face_has_role(const Curve *cu, const int face_id, const Span<short> roles);

bool sheet_draft_faces(Object *ob,
                       const Span<int> requested,
                       const int neutral_id,
                       const float angle,
                       const char **r_err,
                       Vector<int> *r_rounds = nullptr,
                       Span<std::pair<int, float>> face_angles = {});

bool sheet_heal_faces(Object *ob, const Span<int> face_ids, const char **r_err);

bool sheet_shell_body(Object *ob, const int opening_id, const float thickness, const char **r_err);

void k_reflect_curve(Curve *cu, const float3 &origin, const float3 &normal);
/** Apply an orientation-reversing affine transform to all Sheet control points and rebuild data. */
void k_transform_curve(Curve *cu, const float4x4 &transform);

/* sheet_delete_heal.inc */

bool sheet_heal_planar_face(Object *ob, const int face_id, const char **r_err);

bool sheet_heal_is_planar(Curve *cu, const int face_id);

/* sheet_kernel_shell.inc */

int sheet_shell_planar_faces(Object *ob,
                             const Span<int> openings,
                             const float thickness,
                             const Span<std::pair<int, float>> walls,
                             const char **r_err);

/** Exact full cylinders/frusta with independent wall/cap thicknesses and optional cap openings.
 * Returns zero for other carriers, negative for a recognized but invalid combination. */
int sheet_shell_analytic_faces(Object *ob,
                               Span<int> openings,
                               float thickness,
                               Span<std::pair<int, float>> walls,
                               const char **r_err);

/* sheet_split_planar.inc */

int sheet_split_planar(
    Object *ob, Object *inner, const float3 &origin, const float3 &normal, const char **r_err);

/* sheet_fillet_vary.inc */

bool sheet_fillet_variable(Object *ob,
                           const int edge_id,
                           const float r0_in,
                           const float r1_in,
                           const float3 *along,
                           float3 *r_along,
                           const char **r_err);

/** Preflight all independent straight-edge laws and commit or restore the complete batch. */
bool sheet_fillet_variable_batch(Object *ob,
                                 Span<bke::sheet::FilletEdgeLaw> laws,
                                 const char **r_err);

/* sheet_ring.inc */

void ring_id_float(ID *id, const char *name, const float value);

void ring_id_int(ID *id, const char *name, const int value);

bool ring_id_float_get(ID *id, const char *name, float &r_value);

/**
 * Seat `count` stones along the circle `path` and drill each one. A cutter that does not
 * change the body is a failure; the stones already drilled stay. A gem whose location was
 * moved off the seat it was given keeps that location.
 */
/** A row of stones as #CU_HIST_SHEET_STONES keeps it. */
struct StonesParams {
  int count = 0;
  float diameter = 0.0f;
  float gap = 0.0f;
  float depth = 0.0f;
  float density = 15.0f;
  /** The drill, in world space. */
  float3 direction = float3(0.0f);
  float angle_start = 0.0f;
  float angle_span = 0.0f;
};

/** A stone's Gem empty before the row is drilled again, as far as the drill reads it. */
struct StoneGemIn {
  bool exists = false;
  /** Moved off its seat by hand: it stays where it is. */
  bool manual = false;
  float3 loc = float3(0.0f);
  /** A diameter edited away from the row's, which the stone keeps. */
  bool own_diameter = false;
  float diameter = 0.0f;
};

/** Where a stone went and how its seat was drilled: what its Gem empty is set to. */
struct StoneSeat {
  float3 loc = float3(0.0f);
  bool seated = false;
  /** It kept its place (#StoneGemIn::manual): the empty's own location and seat stay. */
  bool manual = false;
  float diameter = 0.0f;
  /** The stone kept a diameter of its own: the row's is not written. */
  bool own_diameter = false;
  float3 drill = float3(0.0f);
  /** A seat on the cylinder turns the stone to face out of it. */
  bool turn = false;
  float4 quat = float4(1.0f, 0.0f, 0.0f, 0.0f);
};

int jewel_stones(Object *host,
                 Object *path,
                 const StonesParams &p,
                 const Span<StoneGemIn> gems,
                 Vector<StoneSeat> &r_seats,
                 const char **r_msg);

namespace sheet_op {

Result stones(Body &body,
              Object *path,
              const StonesParams &p,
              const Span<StoneGemIn> gems,
              Vector<StoneSeat> &r_seats,
              const Context &ctx);

}  // namespace sheet_op

int sheet_ring_apply(Object *ob,
                     const float inner,
                     const float thickness,
                     const float width,
                     const char **r_msg,
                     const float shank = 0.0f,
                     const float cavity = 0.0f);

/** The stone a setting holds, as its Gem empty has it. */
struct JewelSeat {
  /** Where the stone sits, in the world. */
  float3 at = float3(0.0f);
  float diameter = 0.0f;
  /** Which way its seat was drilled (not unit; zero when not known). */
  float3 drill = float3(0.0f, 0.0f, -1.0f);
};

int jewel_prongs(Object *host,
                 const JewelSeat &seat,
                 int count,
                 const float height,
                 const float thick,
                 const float lean,
                 const char **r_msg);

int jewel_bezel(
    Object *host, const JewelSeat &seat, const float height, const float wall, const char **r_msg);

int sheet_gem_build(Object *gem, const float3 &center, const float diameter);

int jewel_engrave(
    Object *host, const Curve &font_cu, const char *text, const float depth, const char **r_msg);

namespace sheet_op {

/** What a setting step keeps: #CU_HIST_SHEET_PRONG, #CU_HIST_SHEET_BEZEL and so on. */
struct JewelParams {
  int count = 4;
  float height = 0.0f;
  float thickness = 0.0f;
  float lean = 0.0f;
};

Result prongs(Body &body, const JewelSeat &seat, const JewelParams &p, const Context &ctx);

Result bezel(Body &body, const JewelSeat &seat, const JewelParams &p, const Context &ctx);

Result gem(Body &body, const float diameter, const Context &ctx);

Result engrave(
    Body &body, const Curve &font_cu, const char *text, const float depth, const Context &ctx);

}  // namespace sheet_op

/* sheet_relief.inc */

/** Point and derivatives of the target face at normalized parameters, in world space. */
struct ReliefJet {
  double3 p, su, sv, suu, suv, svv;
};

struct ReliefTarget {
  const Nurb *nu = nullptr;
  float4x4 to_world = float4x4::identity();
  bool cyclic[2] = {false, false};
  /** +1 when `Su x Sv` points out of the target body, -1 when it points in. */
  double out = 1.0;
};

void relief_jet(const ReliefTarget &target, const double2 &uv, ReliefJet &r);

/** \} */

/* -------------------------------------------------------------------- */
/** \name The mapping
 * \{ */

struct ReliefFlowParams {
  int face_id = 0;
  /** Where the middle of the pattern goes, normalized on the face; negative: the face's middle. */
  float2 anchor = float2(-1.0f);
  /** The pattern turned on the face, counter-clockwise seen from outside. */
  float angle = 0.0f;
  float scale = 1.0f;
  /** The heights alone scaled by this; zero: as `scale`. */
  float height = 0.0f;
  /** The middle of the pattern: 0 the middle of its bounds, 1 the origin of its object. */
  int center = 0;
  /** How far the side of the pattern on the face goes into the body; zero picks it. */
  float overlap = 0.0f;
};

/**
 * Heights of a pattern pushed into what it goes on by `overlap`: one that stands on z = 0 has its
 * base pushed down, one that hangs below it has its top pushed up; the far side stays.
 */
struct ReliefPush {
  double lo = 0.0, hi = 0.0, overlap = 0.0;
  /** 1 when it stands on z = 0, 2 when it hangs below it, 0 neither (or no overlap). */
  int mode = 0;

  void set(const double z_lo, const double z_hi, const double o)
  {
    lo = z_lo;
    hi = z_hi;
    overlap = o;
    const double e = 1.0e-3 * std::max(hi - lo, 1.0e-9);
    mode = (o <= 0.0) ? 0 : (fabs(lo) <= e && hi > e) ? 1 : (fabs(hi) <= e && lo < -e) ? 2 : 0;
  }
  double at(const double z) const
  {
    if (mode == 1) {
      return z - overlap * (1.0 - z / hi);
    }
    if (mode == 2) {
      return z + overlap * (1.0 - z / lo);
    }
    return z;
  }
};

Vector<float> relief_params(const Nurb *nu, const int axis, const int per_span);

void relief_take_net(Nurb *dst, Nurb *src);

/**
 * Map one face of a body: sample it, carry the samples through `map`, fit them over the same
 * normalized parameters and check the fit between the samples. Denser samples when it does not
 * hold. `map(co, check, r_co, r_why)` carries a point of the body's space; with `check` it also
 * looks at whether the point may be carried there.
 */
template<typename Map>
bool relief_map_face(
    Nurb *nu,
    Map &map,
    const float fit_tol,
    const float accept,
    const char **r_why,
    const bool check_every_sample = false)
{
  namespace fit = bke::nurbs_fit;
  const bool cyclic[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
  for (int per_span = 0, round = 0; round < 3; round++) {
    Vector<float> params[2];
    for (int axis = 0; axis < 2; axis++) {
      const int spans = std::max(int(relief_params(nu, axis, 1).size()) - (cyclic[axis] ? 0 : 1),
                                 1);
      per_span = std::max(8, (64 << round) / spans + 1);
      params[axis] = relief_params(nu, axis, per_span);
    }
    const int nu_n = int(params[0].size()), nv_n = int(params[1].size());
    Nurb *samples = ed_nurb_new_surface(nu_n,
                                        nv_n,
                                        2,
                                        2,
                                        cyclic[0] ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT,
                                        cyclic[1] ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT);
    if (samples == nullptr) {
      *r_why = "Could not sample a face of the pattern";
      return false;
    }
    for (int j = 0; j < nv_n; j++) {
      for (int i = 0; i < nu_n; i++) {
        float co[3];
        sheet_face_point(nu, params[0][i], params[1][j], co);
        float3 mapped;
        if (!map(float3(co), round == 0 || check_every_sample, mapped, r_why)) {
          BKE_nurb_free(samples);
          return false;
        }
        BPoint *bp = &samples->bp[j * nu_n + i];
        copy_v3_v3(bp->vec, mapped);
        bp->vec[3] = 1.0f;
      }
    }
    fit::FitStats stats_u, stats_v;
    Nurb *fitted = fit::fit_surface(*samples,
                                    params[0],
                                    params[1],
                                    fit::default_order,
                                    fit_tol,
                                    fit::max_fit_rows,
                                    &stats_u,
                                    &stats_v);
    BKE_nurb_free(samples);
    if (fitted == nullptr) {
      continue;
    }
    /* Between the samples: where a fit that only holds at them would show. */
    float worst = 0.0f;
    auto mid = [&](const Vector<float> &p, const int i, const bool closed) {
      const float next = (i + 1 < p.size()) ? p[i + 1] : (closed ? 1.0f : p[i]);
      return 0.5f * (p[i] + next);
    };
    const int step_u = std::max(nu_n / 64, 1), step_v = std::max(nv_n / 64, 1);
    for (int j = 0; j < nv_n; j += step_v) {
      for (int i = 0; i < nu_n; i += step_u) {
        const float s = mid(params[0], i, cyclic[0]), t = mid(params[1], j, cyclic[1]);
        float co[3], got[3];
        sheet_face_point(nu, s, t, co);
        float3 want;
        if (!map(float3(co), check_every_sample, want, r_why)) {
          BKE_nurb_free(fitted);
          return false;
        }
        sheet_face_point(fitted, s, t, got);
        worst = std::max(worst, math::distance(want, float3(got)));
      }
    }
    if (std::getenv("SHEET_RELIEF_WHY") != nullptr) {
      fprintf(
          stderr,
          "SHEET_RELIEF_WHY face samples=%dx%d rows=%dx%d err=%.3g/%.3g worst=%.3g accept=%.3g\n",
          nu_n,
          nv_n,
          stats_u.rows,
          stats_v.rows,
          double(stats_u.max_error),
          double(stats_v.max_error),
          double(worst),
          double(accept));
    }
    if (worst > accept) {
      BKE_nurb_free(fitted);
      continue;
    }
    relief_take_net(nu, fitted);
    return true;
  }
  *r_why =
      "A face of the pattern has more detail than a surface can hold within the sheet "
      "tolerance";
  return false;
}

float relief_fit_tol(const Curve *a, const Curve *b);

/** UVN transformation relative to the reference face's normalized parameter center.
 * Offsets are lengths in world units. The editor converts millimetres before calling. */
struct ReliefDeformParams {
  float scale[3] = {1.0f, 1.0f, 1.0f};
  float offset[3] = {0.0f, 0.0f, 0.0f};
  bool mirror_u = false;
  bool swap_uv = false;
  bool flip_n = false;
  double reference_out = 1.0;
  double target_out = 1.0;
};

int sheet_deform_apply(Object *body,
                       const Nurb *reference,
                       const float4x4 &reference_to_world,
                       const Nurb *target,
                       const float4x4 &target_to_world,
                       const ReliefDeformParams &params,
                       float fit_tol,
                       const char **r_message);

int sheet_deform_curve_apply(Object *body,
                             const Nurb *reference,
                             const float4x4 &reference_to_world,
                             const Nurb *target,
                             const float4x4 &target_to_world,
                             const ReliefDeformParams &params,
                             float fit_tol,
                             const char **r_message);

/**
 * Carry every surface of the sheet body `ob` through `map` (see #relief_map_face), all or
 * nothing, fitted within `fit_tol` and checked between the samples to twice that. Nothing of it
 * is a plane or a line after that, unless `kinds(cu)` says what its carriers are again; the
 * curves between two analytic carriers are then found from them.
 */
template<typename Map, typename Kinds>
SheetLocalResult relief_map_body(
    Object *ob,
    Map &&map,
    Kinds &&kinds,
    const char *name,
    const float fit_tol,
    const bool check_every_sample = false)
{
  Curve *cu0 = id_cast<Curve *>(ob->data);
  const bool solid = cu0->sheet_kind == CU_SHEET_KIND_SOLID;
  return sheet_local_commit(ob, [&](Curve * /*before*/, SheetLocalCheck &check) {
    check.solid = solid;
    check.why = "The relief did not stay a closed body";
    check.name = name;
    Curve *cu = id_cast<Curve *>(ob->data);
    Set<int> done;
    for (const CurveSheetFace &it : cu->sheet_faces) {
      Nurb *nu = nurb_at(cu, it.nu_index);
      if (nu == nullptr || !done.add(it.nu_index)) {
        continue;
      }
      const char *why = "A face could not be carried";
      if (!relief_map_face(nu, map, fit_tol, 2.0f * fit_tol, &why, check_every_sample)) {
        return SheetLocalResult::refused(why);
      }
    }
    /* Free before the edges are found again: a kind still read as a plane would draw them
     * straight. */
    for (CurveSheetCarrier &carrier : cu->sheet_carriers) {
      carrier_set_free(cu, &carrier, fit_tol);
    }
    for (CurveSheetCurve &curve : cu->sheet_curves) {
      curve_set_free(&curve, fit_tol, curve.curve_flag);
    }
    sheet_rebuild(ob);
    cu = id_cast<Curve *>(ob->data);
    kinds(cu);
    for (CurveSheetCurve &curve : cu->sheet_curves) {
      const CurveSheetEdge *ea = edge_by_id(cu, curve.coedge_a);
      const CurveSheetEdge *eb = edge_by_id(cu, curve.coedge_b);
      const CurveSheetCarrier *ca = face_carrier(cu, ea ? face_by_id(cu, ea->face_id) : nullptr);
      const CurveSheetCarrier *cb = face_carrier(cu, eb ? face_by_id(cu, eb->face_id) : nullptr);
      if (carrier_is_analytic(ca) && carrier_is_analytic(cb) && ca != cb) {
        curve_set_between(cu, &curve);
      }
      else {
        curve_set_free(&curve, fit_tol, curve.curve_flag);
      }
    }
    sheet_assign_kind(cu);
    return SheetLocalResult::done();
  });
}

float relief_overlap_of(const float unit_scale, const Curve *host);

int sheet_flow_apply(const float unit_scale,
                     Object *pattern,
                     Object *target,
                     const ReliefFlowParams &params,
                     const char **r_msg,
                     float *r_stretch);

namespace sheet_op {

Result flow(Body &pattern,
            const Tool &target,
            const CurveHistRef &face,
            ReliefFlowParams p,
            const Context &ctx);

ReliefFlowParams flow_params_from_step(const CurveHistStep &step);

}  // namespace sheet_op

Map<int, CurveSheetCarrier> relief_carriers_of(const Curve *cu);

int sheet_wrap_apply(Object *ob, const float radius, const float overlap, const char **r_msg);

namespace sheet_op {

Result wrap(Body &body, const float radius, const float overlap, const Context &ctx);

}  // namespace sheet_op

/* sheet_relief_image.inc */

struct ReliefImage {
  int width = 0;
  int height = 0;
  /** Row by row from the bottom, as the image buffer holds them. */
  Vector<float> gray;
  /** Empty when the image is opaque. */
  Vector<float> alpha;
  /** The step between two levels of the file, as a share of white: 1/255, 1/65535, or zero for
   * a float file. */
  double step = 0.0;

  /** The image at `filepath`, relative to the file `base` (empty: as it is). */
  bool load(const char *filepath, const char *base, float blur, bool invert, const char **r_why);

  float gray_at(const double s, const double t) const
  {
    return sample(gray, s, t);
  }
  float alpha_at(const double s, const double t) const
  {
    return alpha.is_empty() ? 1.0f : sample(alpha, s, t);
  }

 private:
  /** Bilinear between pixel centers, held at the border. */
  float sample(const Vector<float> &chan, const double s, const double t) const
  {
    const double x = std::clamp(s * double(width) - 0.5, 0.0, double(width - 1));
    const double y = std::clamp(t * double(height) - 0.5, 0.0, double(height - 1));
    const int x0 = std::min(int(x), width - 1), y0 = std::min(int(y), height - 1);
    const int x1 = std::min(x0 + 1, width - 1), y1 = std::min(y0 + 1, height - 1);
    const double fx = x - double(x0), fy = y - double(y0);
    const double a = chan[size_t(y0) * width + x0] * (1.0 - fx) +
                     chan[size_t(y0) * width + x1] * fx;
    const double b = chan[size_t(y1) * width + x0] * (1.0 - fx) +
                     chan[size_t(y1) * width + x1] * fx;
    return float(a * (1.0 - fy) + b * fy);
  }
};

/* sheet_relief_raise.inc */

/* -------------------------------------------------------------------- */
/** \name The height across the outline
 * \{ */

/**
 * Height at signed distance `d` in from the outline (negative outside it). Inside it rises over
 * the width to the full height and stays level. Outside, where the face is trimmed away, it
 * follows its second order expansion at the outline and is level again half a width out, so the
 * two sides of the outline meet as smoothly as the profile does and a deep notch does not plunge.
 */
struct ReliefProfile {
  int kind = CU_RELIEF_ROUND;
  double rise = 0.0;
  double width = 1.0;
  /** Round: radius of the arc, level at the width. */
  double arc = 0.0;
  /** Chamfer: how far either side of the top of the slope the corner there is rounded. */
  double soften = 0.0;
  /** Slope and second derivative at the outline, from inside. */
  double slope0 = 0.0;
  double curve0 = 0.0;

  /** False when the profile cannot be built, with why. */
  bool set(const int k, const double h, const double w, const char **r_why)
  {
    kind = k;
    rise = h;
    width = w;
    if (!(w > 0.0)) {
      *r_why = "The relief needs a width to rise over";
      return false;
    }
    const double a = fabs(h);
    switch (kind) {
      case CU_RELIEF_ROUND: {
        if (a > 0.95 * w) {
          *r_why =
              "A round profile has to be lower than it is wide: it would stand upright at "
              "the outline";
          return false;
        }
        arc = (w * w + a * a) / (2.0 * std::max(a, 1.0e-30));
        const double q = std::max(arc - a, 1.0e-30);
        slope0 = std::copysign(w / q, h);
        curve0 = -std::copysign(arc * arc / (q * q * q), h);
        break;
      }
      case CU_RELIEF_CHAMFER:
        soften = 0.1 * w;
        slope0 = h / w;
        curve0 = 0.0;
        break;
      default:
        kind = CU_RELIEF_FADE;
        slope0 = 0.0;
        curve0 = h * M_PI * M_PI / (2.0 * w * w);
        break;
    }
    return true;
  }

  /** The rise in [0, 1] of the share `t` of the width. */
  double unit(const double t) const
  {
    switch (kind) {
      case CU_RELIEF_CHAMFER: {
        /* min(t, 1), its corner at 1 rounded by a parabola over [1 - e, 1 + e]. */
        const double e = soften / width;
        if (t <= 1.0 - e) {
          return t;
        }
        if (t >= 1.0 + e) {
          return 1.0;
        }
        const double q = 1.0 + e - t;
        return 1.0 - q * q / (4.0 * e);
      }
      case CU_RELIEF_FADE:
        return (t >= 1.0) ? 1.0 : 0.5 * (1.0 - cos(M_PI * t));
      default:
        return 0.0;
    }
  }

  double at(const double d) const
  {
    if (d < 0.0) {
      /* The parabola matches value, slope and curvature at the outline. A cutoff that is 1
       * there, with zero slope and curvature, and 0 half a width out, with the same, keeps
       * that match and is level beyond: the raw parabola plunges through a notch and the fit
       * then spends every row on a part the trim throws away. */
      const double band = 0.5 * width;
      if (!(d > -band)) {
        return 0.0;
      }
      const double u = -d / band;
      const double fade = 1.0 - u * u * u * (u * (u * 6.0 - 15.0) + 10.0);
      return (slope0 * d + 0.5 * curve0 * d * d) * fade;
    }
    if (kind == CU_RELIEF_ROUND) {
      if (d >= width) {
        return rise;
      }
      const double a = fabs(rise);
      const double x = width - d;
      return std::copysign(a - arc + sqrt(std::max(arc * arc - x * x, 0.0)), rise);
    }
    return rise * unit(d / width);
  }
};

/** \} */

/* -------------------------------------------------------------------- */
/** \name The face and its outline
 * \{ */

struct ReliefOutline {
  /** Samples of the edges of one loop, in the object's space, and on the face. */
  Vector<float3> co;
  Vector<double2> uv;
};

/**
 * A smooth run of an outline, between two of its corners: the segments from sample `start`,
 * `count` of them, the loop closing round.
 */
struct ReliefRun {
  int loop = 0;
  int start = 0;
  int count = 0;
};

/**
 * How sharply the distance to the outline is taken as the least of the distances to its runs.
 * The plain least has a crease along every line two runs are equally far from (the hips of a
 * rectangle, the spine of a stroke), which a surface holds only with as many rows as it has
 * samples; this rounds it, and leaves the distance as it was near one run.
 */
constexpr double relief_run_power = 6.0;

struct ReliefRaise {
  /** The face's surface before it is raised (object space). */
  ReliefTarget surface;
  Nurb *nu = nullptr;
  int face_id = 0;
  Vector<ReliefOutline> loops;
  Vector<ReliefRun> runs;
  /** The window of the old parameters the new surface spans; a closed direction unwrapped. */
  double2 lo = double2(0.0), hi = double2(1.0);
  /** The middle a closed direction is read around. */
  double2 middle = double2(0.5);
  /** The window is all of the old surface: an edge of the face is a side of it. */
  bool whole = false;
  ReliefProfile profile;
  /**
   * The corners of the outline, and the fade the profile turns into near them. A profile with a
   * slope at the outline meets itself at a corner in a point, the tip of a cone, which no surface
   * follows; within `corner_reach` of a corner it starts level, as the fade does, and is itself
   * again past twice that.
   */
  Vector<float3> corners;
  ReliefProfile corner_fade;
  double corner_reach = 0.0;
  double inradius = 0.0;
  /** Image: its samples, the frame it lies in, and the bounds of the outline in that frame. */
  const ReliefImage *image = nullptr;
  double image_base = 0.0;
  double image_rise = 0.0;
  double3 frame_o = double3(0.0), frame_x = double3(1, 0, 0), frame_y = double3(0, 1, 0);
  double2 frame_lo = double2(0.0), frame_hi = double2(1.0);

  double unwrap_axis(const int axis, const double t) const
  {
    return surface.cyclic[axis] ? t - floor(t - middle[axis] + 0.5) : t;
  }
  double2 unwrap(const double2 &uv) const
  {
    return double2(unwrap_axis(0, uv.x), unwrap_axis(1, uv.y));
  }
  /** Old parameters of a point of the window, and back. */
  double2 from_window(const double2 &st) const
  {
    return lo + (hi - lo) * st;
  }
  double2 to_window(const double2 &uv) const
  {
    const double2 u = unwrap(uv);
    return double2((u.x - lo.x) / (hi.x - lo.x), (u.y - lo.y) / (hi.y - lo.y));
  }

  bool inside(const double2 &uv_in) const
  {
    const double2 uv = unwrap(uv_in);
    bool in = false;
    for (const ReliefOutline &loop : loops) {
      const int n = int(loop.uv.size());
      for (int i = 0, j = n - 1; i < n; j = i++) {
        const double2 &a = loop.uv[i], &b = loop.uv[j];
        if ((a.y > uv.y) != (b.y > uv.y) && uv.x < (b.x - a.x) * (uv.y - a.y) / (b.y - a.y) + a.x)
        {
          in = !in;
        }
      }
    }
    return in;
  }

  /**
   * Distance in space from `p` to the outline, positive inside the face: to each run of it the
   * least, between the runs a smooth least (#relief_run_power).
   */
  double distance(const float3 &p, const double2 &uv) const
  {
    const double3 q(p);
    /* The least so far, and the sum of (least / d)^power over the runs so far. */
    double least = 1.0e300;
    double sum = 0.0;
    for (const ReliefRun &run : runs) {
      const ReliefOutline &loop = loops[run.loop];
      const int n = int(loop.co.size());
      double best = 1.0e300;
      for (int k = 0; k < run.count; k++) {
        const int i = (run.start + k) % n;
        const double3 a(loop.co[i]);
        const double3 b(loop.co[(i + 1) % n]);
        const double3 ab = b - a;
        const double len2 = math::length_squared(ab);
        const double t = (len2 > 0.0) ? std::clamp(math::dot(q - a, ab) / len2, 0.0, 1.0) : 0.0;
        best = std::min(best, math::length_squared(q - (a + ab * t)));
      }
      best = sqrt(best);
      if (best <= 0.0) {
        return 0.0;
      }
      if (best < least) {
        sum = (sum > 0.0) ? sum * pow(best / least, relief_run_power) + 1.0 : 1.0;
        least = best;
      }
      else {
        sum += pow(least / best, relief_run_power);
      }
    }
    const double d = least * pow(std::max(sum, 1.0), -1.0 / relief_run_power);
    return inside(uv) ? d : -d;
  }

  /** 1 within the reach of a corner, 0 past twice it, smoothly between. */
  double corner_share(const float3 &p) const
  {
    if (corners.is_empty() || !(corner_reach > 0.0)) {
      return 0.0;
    }
    double best = 1.0e300;
    for (const float3 &c : corners) {
      best = std::min(best, double(math::distance_squared(p, c)));
    }
    const double t = std::clamp(sqrt(best) / corner_reach - 1.0, 0.0, 1.0);
    return 1.0 - t * t * t * (t * (6.0 * t - 15.0) + 10.0);
  }

  double height(const float3 &p, const double d) const
  {
    if (image == nullptr) {
      const double b = corner_share(p);
      return (b <= 0.0) ? profile.at(d) : (1.0 - b) * profile.at(d) + b * corner_fade.at(d);
    }
    if (d <= 0.0) {
      /* An image fades in from the outline with zero slope, and is zero outside it. */
      return 0.0;
    }
    const double3 rel = double3(p) - frame_o;
    const double s = (math::dot(rel, frame_x) - frame_lo.x) /
                     std::max(frame_hi.x - frame_lo.x, 1.0e-30);
    const double t = (math::dot(rel, frame_y) - frame_lo.y) /
                     std::max(frame_hi.y - frame_lo.y, 1.0e-30);
    const double fade = profile.unit(d / profile.width);
    return fade * image->alpha_at(s, t) * (image_base + image_rise * image->gray_at(s, t));
  }

  /** The old surface at old parameters `uv` (unwrapped): its point and unit normal out of the
   * body. Past an open end it goes on along the tangent plane there. */
  void base(const double2 &uv, double3 &r_p, double3 &r_n) const
  {
    ReliefJet jet;
    relief_jet(surface, uv, jet);
    r_p = jet.p;
    r_n = math::normalize(math::cross(jet.su, jet.sv)) * surface.out;
  }

  /** Where the old surface point at `uv` goes, and the height it went up by (zero outside). */
  double3 raised(const double2 &uv, double *r_h = nullptr) const
  {
    double3 p, n;
    base(uv, p, n);
    const double d = distance(float3(p), uv);
    const double h = height(float3(p), d);
    if (r_h != nullptr) {
      *r_h = (d > 0.0) ? h : 0.0;
    }
    return p + n * h;
  }
};

bool ed_sheet_relief_params_valid(const SheetReliefParams &params, const char **r_msg);

bool relief_raise_prepare(Curve *cu,
                          const int face_id,
                          Nurb *nu,
                          const SheetReliefParams &params,
                          const ReliefImage *image,
                          const float3 &image_x,
                          ReliefRaise &r,
                          const char **r_why);

int ed_sheet_relief_raise(Object *ob,
                          const int face_id,
                          const SheetReliefParams &params,
                          const char **r_msg,
                          SheetReliefReport *r_report);

/* sheet_relief_ops.inc */

int ed_sheet_ref_face_resolve(Object *ob, const CurveHistRef &ref);

namespace sheet_op {

Result pillow(Body &body,
              const CurveHistRef &face,
              const SheetReliefParams &p,
              const Context &ctx);

}  // namespace sheet_op

/* sheet_tpms.inc */

bool tpms_patch_network_build(Object *ob,
                              Object *controls,
                              const float tolerance,
                              const bool require_solid,
                              const int step_id,
                              const char **r_error);

namespace sheet_op {

Result tpms(Body &body,
            Object *controls,
            const float tolerance,
            const bool require_solid,
            const Context &ctx);

}  // namespace sheet_op

}  // namespace blender
