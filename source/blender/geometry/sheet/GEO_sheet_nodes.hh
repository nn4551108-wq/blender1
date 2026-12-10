/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup geo
 *
 * The sheet kernel as geometry nodes call it (GN1 of memo/geometry_nodes_port_plan.md; until
 * GN3 the curve editor registered these in a table in BKE_sheet_kernel.hh). Each function works
 * on `body` in place, in the space of `to_world`, and on failure says why in `r_error`; the body
 * may then be partly changed, so a caller passes a copy it can drop. Calls on other threads at
 * the same time do not meet: each keeps its kernel state and its topology log to itself.
 */

#include <string>

#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"

#include "BKE_sheet_kernel.hh"

namespace blender {

/** Union (0), difference (1) or intersection (2) with the tools, in order. */
bool sheet_node_boolean(Curve &body,
                        const float4x4 &to_world,
                        const Span<bke::sheet::ToolBody> tools,
                        const int operation,
                        const float tolerance,
                        const int step_id,
                        std::string &r_error);

/** The edges `refs` name by their tags, else the edges with the ids `edge_ids`. */
bool sheet_node_fillet(Curve &body,
                       const float4x4 &to_world,
                       const Span<CurveHistRef> refs,
                       const Span<int> edge_ids,
                       const bke::sheet::FilletParams &params,
                       std::string &r_error);

/** The face `refs` names (the first), else the face `face_ids` names, along its normal. */
bool sheet_node_pull(Curve &body,
                     const float4x4 &to_world,
                     const Span<CurveHistRef> refs,
                     const Span<int> face_ids,
                     const float distance,
                     std::string &r_error);

/**
 * The regions `regions` names of the sketch on `sketch` (else what is picked in it),
 * extruded. With an operation, into `body`; a new body (operation 0) goes into `r_new_body`,
 * a curve outside of Main in world space that the caller owns, and `body` may be null.
 */
bool sheet_node_sketch_feature(Curve *body,
                               const float4x4 &body_to_world,
                               const Curve &sketch,
                               const float4x4 &sketch_to_world,
                               const Span<CurveHistRegion> regions,
                               const bke::sheet::FeatureParams &params,
                               Curve **r_new_body,
                               std::string &r_error);

/** The local edits of a body, as their steps run them. */
struct SheetNodeLocal {
  enum class Kind {
    /** Move faces along their normals (#CU_HIST_SHEET_OFFSET_FACE). */
    Offset,
    /** Tilt faces about the first one, the neutral face (#CU_HIST_SHEET_DRAFT). */
    Draft,
    /** Thicken, shell or hollow (#CU_HIST_SHEET_THICKEN): #shell_mode. */
    Shell,
    /** Lengthen the face at open edges (#CU_HIST_SHEET_EXTEND). */
    Extend,
    /** Take faces out and close the opening from the faces around it (#CU_HIST_SHEET_DELETE_FACE).
     */
    DeleteFace,
  };
  Kind kind = Kind::Offset;
  /** The offset, the wall thickness or the length of the extension. */
  float distance = 0.0f;
  /** Of a draft, in radians. */
  float angle = 0.0f;
  /** 0 thicken, 1 shell open at the face, 2 hollow, 3 shell closed. */
  int shell_mode = 0;
  int extend_side = 0;
  bool with_tangent = false;
  bool radius_grows = false;
  Vector<std::pair<int, float>> face_distances;
  Vector<std::pair<int, float>> face_thicknesses;
  Vector<std::pair<int, float>> face_angles;
};

/**
 * A local edit of the faces (of an extension: the edges) `refs` name by their tags, else of the
 * faces or edges with the ids `ids` in the body coming in.
 */
bool sheet_node_local(Curve &body,
                      const float4x4 &to_world,
                      Span<CurveHistRef> refs,
                      Span<int> ids,
                      const SheetNodeLocal &params,
                      int step_id,
                      std::string &r_error);

/**
 * The body mirrored across the plane through `origin` with `normal` (the body's own
 * coordinates); with `unite`, the image joined to the body.
 */
bool sheet_node_mirror(Curve &body,
                       const float4x4 &to_world,
                       const float3 &origin,
                       const float3 &normal,
                       bool unite,
                       int step_id,
                       std::string &r_error);

/**
 * The regions `regions` names of the sketch on `sketch` (else what is picked in it), each a
 * planar face of a new open sheet in `r_body`: a curve outside of Main, in the space of
 * `to_world`. Defined in sheet_planar.cc.
 */
bool sheet_node_planar(const float4x4 &to_world,
                       const Curve &sketch,
                       const float4x4 &sketch_to_world,
                       Span<CurveHistRegion> regions,
                       int step_id,
                       Curve **r_body,
                       std::string &r_error);

/** A new ring around the Z axis of `to_world`, in `r_body`: a curve outside of Main. */
bool sheet_node_ring(const float4x4 &to_world,
                     float inner,
                     float thickness,
                     float width,
                     float shank,
                     float cavity,
                     int step_id,
                     Curve **r_body,
                     std::string &r_error);

/** The body bent round a cylinder of `radius` about the Z axis. */
bool sheet_node_wrap(Curve &body,
                     const float4x4 &to_world,
                     float radius,
                     float overlap,
                     int step_id,
                     std::string &r_error);

/**
 * The regions `regions` names of the sketch on `sketch` (else what is picked in it) pressed into
 * the face `refs` names (the first), else the face `ids` names.
 */
bool sheet_node_imprint(Curve &body,
                        const float4x4 &to_world,
                        const Curve &sketch,
                        const float4x4 &sketch_to_world,
                        Span<CurveHistRef> refs,
                        Span<int> ids,
                        Span<CurveHistRegion> regions,
                        int step_id,
                        std::string &r_error);

}  // namespace blender
