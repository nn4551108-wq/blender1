/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * What geometry nodes pass the sheet kernel (GEO_sheet_nodes.hh), and what they and the curve
 * editor share about a body: its object pointers and its references kept as integers. Nodes
 * call the kernel from many threads at once: each call keeps its state to itself (GN4).
 */

#include <string>

#include "BLI_function_ref.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

#include "DNA_curve_types.h"

namespace blender {
struct Object;
struct SheetReliefParams;
}  // namespace blender

namespace blender::bke::sheet {

/** A body that takes part in an operation without being changed, and where it lies. */
struct ToolBody {
  const Curve *curve = nullptr;
  float4x4 to_world = float4x4::identity();
};

/** A sketch feature (#CU_HIST_SHEET_FEATURE), as its step keeps it. */
struct FeatureParams {
  /** 0 a new body, 1 union, 2 difference, 3 intersection with the body. */
  int operation = 0;
  /** World space; its length does not matter. Zero goes along the sketch normal. */
  float3 direction = float3(0.0f);
  float depth = 1.0f;
  /** How far from the sketch plane the extrude starts, along the direction. */
  float start = 0.0f;
  /** Through the whole body, whatever the depth. */
  bool through_all = false;
  /** Half the depth each way, or both sides of the body when through all. */
  bool symmetric = false;
  /** Of the walls, in radians: positive narrows the extrude toward its far end. */
  float draft = 0.0f;
  int section = 0;
  /** Borrowed for this call; the optional raised cap settings. */
  const SheetReliefParams *pillow = nullptr;
  /** Optional supporting face; without a separate body the input body supplies it. */
  const ToolBody *face_body = nullptr;
  const CurveHistRef *face_ref = nullptr;
  int face_id = 0;
  float face_from = 0.0f;
  float face_to = 0.0f;
  /**
   * The sketch's object as the file has it, and the step id the extrude had: the body notes that
   * it was extruded from this sketch, as the step on a body made by the operator does, so that a
   * later Boolean of two extrudes of one sketch sees they share their walls. Null notes nothing.
   */
  const Object *sketch_object = nullptr;
  int step_id = 0;
};

/** One selected logical edge's linear radius law, evaluated before the body changes. */
struct FilletEdgeLaw {
  int edge_id = 0;
  float radius = 0.1f;
  /** Zero keeps a constant radius. */
  float radius_end = 0.0f;
  float3 direction = float3(0.0f);
};

struct FilletParams {
  float radius = 0.1f;
  float radius_end = 0.0f;
  float3 law_dir = float3(0.0f);
  /** A chamfer's cut into the other face; zero cuts both at #radius. */
  float distance_b = 0.0f;
  bool chamfer = false;
  bool tangent_chain = true;
  float setback = 0.0f;
  /** The numeric solver, not the closed form: the fillet operator's Solver. */
  bool numeric = false;
  Vector<std::pair<int, float>> edge_radii;
  Vector<FilletEdgeLaw> edge_laws;
};

/**
 * Every object pointer of a body (its parents, the hosts of curves on its faces, both sides of
 * its shared edges, the inputs and results of its history steps), not null, set to `map` of it.
 * Pointers are only compared and replaced, never followed: they may name objects already freed.
 * A body in a node tree has no object of its own, and points to itself with null.
 */
void remap_objects(Curve &cu, FunctionRef<Object *(Object *)> map);

/** Bounded deletion journal. Call before any Main ID is freed, including batch deletion. */
void note_main_id_freed(uint32_t session_uid);
uint64_t main_ids_freed();
/** Update cursor and return freed session UIDs. False means the journal overflowed: clear caches.
 * No Main pointers are retained. Main mutation itself follows Blender's depsgraph lifecycle. */
bool main_id_frees_since(uint64_t &cursor, Vector<uint32_t> &freed);

/**
 * A rotation, a move and one scale: how a body may be placed for the kernel, whose analytic
 * carriers (planes, cylinders, spheres) stay theirs only under such a transform.
 */
bool transform_is_similarity(const float4x4 &transform);

struct FaceChartLoop {
  Vector<float2> uv;
  bool hole = false;
};
/** Read-only rectangular charts, including seam cuts and winding rims on periodic carriers. */
Vector<FaceChartLoop> face_chart(const Curve &curve, int face_id);
/** Physical bodies, including disconnected cavity shells, computed at geometry evaluation. */
Vector<Vector<int>> bodies(const Curve &curve);

/** References kept as integers, as a node keeps them in its ID properties. */
Vector<int> refs_to_ints(Span<CurveHistRef> refs);
/** Empty when `ints` is not a whole number of references. */
Vector<CurveHistRef> refs_from_ints(Span<int> ints);
/** Sketch regions as integers, the same way. */
Vector<int> regions_to_ints(Span<CurveHistRegion> regions);
Vector<CurveHistRegion> regions_from_ints(Span<int> ints);

}  // namespace blender::bke::sheet
