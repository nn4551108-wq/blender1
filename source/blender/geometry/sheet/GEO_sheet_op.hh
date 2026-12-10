/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * The sheet operations (GN2 of memo/geometry_nodes_port_plan.md): what each takes, how a replay
 * reads that from its step (`*_params_from_step`), and what it gives back; and a way for the
 * translation units outside of sheet_kernel.cc to run their own kernel calls in an operation's
 * frame (#sheet_op::run). The operations are defined in `sheet_op.inc` and the fragments it
 * names.
 */

#include <string>

#include "BLI_function_ref.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

#include "BKE_sheet_kernel.hh"

namespace blender {

struct Curve;
struct CurveHistStep;
struct Object;
struct SketchFeatureParams;
struct SketchFeatureRunInfo;

/** How the elements of the body changed in one call, read off the topology delta (A3). */
struct SheetLocalTrack {
  /** Elements the call ended with that were split from one, merged into, made (from one, or new
   * with no parent), kept and changed; and faces, edges and vertices the body had before the
   * call that went with nothing they went into (the audit's `dropped`). What the operator records
   * after the frame, as the offset's modified face, is not the frame's to count. */
  int split = 0;
  int merged = 0;
  int generated = 0;
  int modified = 0;
  int removed = 0;
  /** Faces of the body before and after. */
  int faces_before = 0;
  int faces_after = 0;
};

namespace sheet_op {

/** The body an operation changes, where it lies, and the object it belongs to. */
struct Body {
  Curve *cu = nullptr;
  float4x4 to_world = float4x4::identity();
  /**
   * The object `cu` is the data of, null for a body in a node tree. It is only read: the object
   * the kernel gets has its name and transform, and the body's pointers to it are pointers to
   * the body.
   */
  const Object *owner = nullptr;
};

/** A body an operation reads. */
struct Tool {
  const Curve *cu = nullptr;
  float4x4 to_world = float4x4::identity();
  const Object *owner = nullptr;
};

struct Context {
  /** The history step the operation is: what the tags of what it makes name. */
  int step_id = 0;
  /** A replay: the steps from `step_id` on were made after this one. */
  bool replaying = false;
  /** A geometry node: the depsgraph is evaluating the body. */
  bool in_node = false;
  /**
   * The scene's length of a unit when it has a unit system, else 0 (a unit is a millimetre):
   * how long the lengths an operation gives in millimetres are.
   */
  float unit_scale = 0.0f;
};

/** One fillet chain that the operation could not rebuild. */
struct SkippedFillet {
  int start_vertex = 0;
  int end_vertex = 0;
  std::string why;
};

struct Result {
  bool ok = false;
  /** Why not; or what the kernel says it did. */
  std::string why;
  /** References that name nothing any more. */
  int lost_refs = 0;
  /** Fillet chains kept out of the body because they could not be rebuilt. */
  Vector<SkippedFillet> skipped_fillets;
  /** Bodies made besides the body, outside of Main, in the body's space: the caller's. */
  Vector<Curve *> extra;
  /** A commit or a rollback was checked: a shown seam table measures again. */
  bool seam_dirty = false;
  /** What the last local commit of the call did (#sheet_local_commit). */
  bool has_track = false;
  SheetLocalTrack track;

  static Result failed(const char *why)
  {
    Result r;
    r.why = why;
    return r;
  }
};

/** A body of the file for an operation: its own curve and transform. */
Body body_of(Object *ob);
Tool tool_of(const Object *ob);
/** The context of the step `step` a replay runs. */
Context replay_context(const CurveHistStep &step);

/**
 * Run `fn` in an operation's frame: a kernel state of its own, and `body` on an object outside of
 * Main (`host`), as the operations of `sheet_op.inc` run. `fn` sets `r.ok` and `r.why`.
 */
Result run(Body &body, const Context &ctx, FunctionRef<void(Object *host, Result &r)> fn);

/** Complete connected sheets/solids only. Does not edit or sew the input. */
bool transform_components(const Body &body,
                          Span<int> face_ids,
                          Vector<Vector<int>> &r_components,
                          std::string &r_error);
/** Affine transform in body space, preserving topology IDs and UV trims. Positive determinant
 * only; singular transforms and selections requiring adjacent-face repair are rejected. */
Result transform(Body &body, Span<int> face_ids, const float4x4 &matrix, const Context &ctx);

/* The operations, each with the parameters it takes and, for a step type, how a replay
 * reads them from the step (sheet_op.inc and the fragments it names). */
/* -------------------------------------------------------------------- */
/** \name Boolean (#CU_HIST_SHEET_BOOLEAN)
 * \{ */

struct BooleanParams {
  /** 0 union, 1 difference, 2 intersection, 3 split. */
  int operation = 0;
  /** The body's sewing tolerance; zero keeps the one it has. */
  float tolerance = 0.0f;
};

BooleanParams boolean_params_from_step(const CurveHistStep &step);

Result boolean(Body &body, const Span<Tool> tools, const BooleanParams &p, const Context &ctx);

Result split(Body &body, const Span<Tool> tools, const Object *inside, const Context &ctx);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Fillet and chamfer (#CU_HIST_SHEET_FILLET)
 * \{ */

struct FilletParams {
  float radius = 0.1f;
  /** A legacy single-edge variable radius (K5); zero is constant. */
  float radius_end = 0.0f;
  /** Which way the law runs along the edge; zero: the edge's own way. */
  float3 law_dir = float3(0.0f);
  bool chamfer = false;
  /** A chamfer's cut into the other face; zero cuts both at #radius. */
  float distance_b = 0.0f;
  bool tangent_chain = true;
  /** The numeric section solver, not the closed form. */
  bool numeric = false;
  float setback = 0.0f;
  Vector<std::pair<int, float>> edge_radii;
  /** Explicit independent edge laws; cannot be mixed with the legacy scalar law. */
  Vector<bke::sheet::FilletEdgeLaw> edge_laws;
};

FilletParams fillet_params_from_step(const CurveHistStep &step, const float radius);

Result fillet(Body &body,
              const Span<CurveHistRef> refs,
              const Span<int> edge_ids,
              const FilletParams &p,
              const Context &ctx);

Vector<CurveHistRef> step_refs(const CurveHistStep &step);

/* -------------------------------------------------------------------- */
/** \name Offset (#CU_HIST_SHEET_OFFSET_FACE)
 * \{ */

struct OffsetParams {
  float distance = 0.0f;
  /** The faces tangent to them move too. */
  bool with_tangent = false;
  /** A positive distance grows the radius of a round face, rather than moving out of the body. */
  bool radius_grows = false;
  Vector<std::pair<int, float>> face_distances;
};

OffsetParams offset_params_from_step(const CurveHistStep &step, const float distance);

Result offset(Body &body,
              const Span<CurveHistRef> refs,
              const OffsetParams &p,
              const Context &ctx);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Pull and move (#CU_HIST_SHEET_PULL)
 * \{ */

struct PullParams {
  float distance = 0.0f;
  /** A move slides the face within its plane along this; zero pulls along the normal. */
  float3 move_dir = float3(0.0f);
};

PullParams pull_params_from_step(const CurveHistStep &step, const float distance);

Result pull(Body &body,
            const Span<CurveHistRef> refs,
            const int face_id,
            const PullParams &p,
            const Context &ctx);

Result draft(Body &body,
             const Span<CurveHistRef> refs,
             const float angle,
             const Context &ctx,
             Span<std::pair<int, float>> face_angles = {});

/** \} */

/* -------------------------------------------------------------------- */
/** \name Shell and thicken (#CU_HIST_SHEET_THICKEN)
 * \{ */

struct ShellParams {
  /** 0 thicken, 1 shell open at a face, 2 hollow, 3 shell closed. */
  int mode = 0;
  float thickness = 0.0f;
  Vector<std::pair<int, float>> face_thicknesses;
};

Result shell(Body &body, const Span<CurveHistRef> refs, const ShellParams &p, const Context &ctx);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Extend (#CU_HIST_SHEET_EXTEND)
 * \{ */

struct ExtendParams {
  float distance = 0.0f;
  /**
   * The side of its face the laminar edge was on, plus one (0: not known): the edge there is
   * the one extended when the references name none.
   */
  int side_plus_one = 0;
};

ExtendParams extend_params_from_step(const CurveHistStep &step, const float distance);

Result extend(Body &body,
              const Span<CurveHistRef> refs,
              const ExtendParams &p,
              const Context &ctx);

Result heal(Body &body, const Span<CurveHistRef> refs, const Context &ctx);

/** One local Euler edit on a CurveSheet body. References name the input faces, edges or vertices;
 * distance is used by inset/loop offset and fraction by edge split. */
struct TopologyParams {
  int operation = CU_SHEET_TOPOLOGY_SPLIT_EDGE;
  float distance = 0.0f;
  float fraction = 0.5f;
};

Result topology(Body &body,
                const Span<CurveHistRef> refs,
                const TopologyParams &p,
                const Context &ctx);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Mirror (#CU_HIST_SHEET_MIRROR)
 * \{ */

struct MirrorParams {
  /** The plane, in the space the source's data is in. */
  float3 origin = float3(0.0f);
  float3 normal = float3(0.0f, 0.0f, 1.0f);
  /** Unite the mirror image with the body; else the body becomes the image. */
  bool unite = false;
  /** The source was cut to one side before reflecting. The cut is a preceding Boolean history step. */
  bool cut_down = false;
  /** The result object shares its source data and carries the reflection in its object matrix. */
  bool make_instances = false;
  /** Exact affine reflection in the data space, for a plane authored in world space. */
  float4x4 data_transform = float4x4::identity();
  bool use_data_transform = false;
  /** The stored origin and normal are world-space values from the interactive command. */
  bool world_space = false;
};

MirrorParams mirror_params_from_step(const CurveHistStep &step);

Result mirror(Body &body, const Tool &source, const MirrorParams &p, const Context &ctx);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Ring (#CU_HIST_SHEET_RING) and wrap (#CU_HIST_SHEET_WRAP)
 * \{ */

struct RingParams {
  float inner = 0.0f;
  float thickness = 0.0f;
  float width = 0.0f;
  float shank = 0.0f;
  float cavity = 0.0f;
};

/** The parameters of `step`, its inner radius and thickness as the caller evaluated them. */
RingParams ring_params_from_step(const CurveHistStep &step, float inner, float thickness);

Result ring(Body &body, const RingParams &p, const Context &ctx);

/** How far the ends of a wrap may pass each other, as `step` keeps it. */
float wrap_overlap_from_step(const CurveHistStep &step);

/** \} */

/* -------------------------------------------------------------------- */
/** \name Sheet patch (#CU_HIST_SHEET_PATCH)
 * \{ */

struct PatchParams {
  /** As #SheetPatchSettings: the step's smoothness, preference, topology and continuity. */
  int smoothness = 1;
  int preference = 0;
  int topology = 0;
  int g1_mode = 0;
  int g2_mode = 0;
  float tol = 0.0f;
  /**
   * The hole's edges by their tags (each may be the pieces one edge was cut into), else by id,
   * with the level and the non-G1 / non-G2 marks of each (#ED_HIST_SHEET_LEVEL).
   */
  Vector<CurveHistRef> edge_refs;
  Vector<int> edge_ids;
  Vector<int> levels;
  /** The faces it made the time before, by their tags, else by id. */
  Vector<CurveHistRef> face_refs;
  Vector<int> face_ids;
  /** Build it again even while those faces are all there. */
  bool rerun = false;
};

/** What a patch did besides its body. */
struct PatchMade {
  /** Nothing was done: the faces it made the time before are all there. */
  bool stood = false;
  /** The hole's edges as found now, their levels and marks, and the faces it made. */
  Vector<int> hole_ids;
  Vector<int> hole_levels;
  Vector<int> faces;
  /** What the fill says it did. */
  std::string info;
};

PatchParams patch_params_from_step(const CurveHistStep &step);

Result patch(Body &body, const PatchParams &p, const Context &ctx, PatchMade &r_made);

Result feature(Body &body,
               Object *sketch,
               SketchFeatureParams p,
               const Context &ctx,
               SketchFeatureRunInfo *r_info);

}  // namespace sheet_op
}  // namespace blender
