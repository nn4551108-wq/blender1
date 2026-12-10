/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup DNA
 *
 * Persisted garment document owned by a Scene. This is not an ID type.
 * Distances are millimetres. Schema version stays at 1.
 *
 * A geometry reference stores the sketch object, the entity UID, and a directed
 * parameter interval. It never stores an array index. Placement is a separate
 * 2D transform and does not rewrite those net coordinates.
 */

#pragma once

#include "DNA_defs.h"
#include "DNA_listBase.h"

namespace blender {

struct Object;

/** Written into #GarmentDocument::schema_version. */
constexpr int GARMENT_SCHEMA_VERSION = 1;

/** #GarmentDocument::unit. Distances in the document are millimetres. */
enum eGarmentUnit : int {
  GARMENT_UNIT_MILLIMETRE = 0,
};

/** #GarmentDiagnostic::severity */
enum eGarmentDiagnosticSeverity : int {
  GARMENT_DIAG_INFO = 0,
  GARMENT_DIAG_WARNING = 1,
  GARMENT_DIAG_ERROR = 2,
};

/** #GarmentDiagnostic::code */
enum eGarmentDiagnosticCode : int {
  GARMENT_DIAG_OK = 0,
  GARMENT_DIAG_MISSING_UID = 1,
  GARMENT_DIAG_MISSING_SKETCH = 2,
  GARMENT_DIAG_INVALID_REFERENCE = 3,
  GARMENT_DIAG_INVALID_DOCUMENT = 4,
  GARMENT_DIAG_INTERVAL = 5,
  GARMENT_DIAG_SELF_INTERSECTION = 6,
  GARMENT_DIAG_OFFSET_TOLERANCE = 7,
  GARMENT_DIAG_DANGLING_REFERENCE = 8,
  GARMENT_DIAG_EXPORT_BLOCKED = 9,
};

/** Parameter direction along a sketch entity. Not an array index. */
constexpr int GARMENT_CURVE_DIRECTION_FORWARD = 1;
constexpr int GARMENT_CURVE_DIRECTION_REVERSE = -1;

/** #GarmentGeometryRef::role. Zero keeps a G0 reference that has no pattern role. */
enum eGarmentRefRole : int {
  GARMENT_REF_CURVE = 0,
  GARMENT_REF_OUTER = 1,
  GARMENT_REF_HOLE = 2,
  GARMENT_REF_INTERNAL = 3,
  GARMENT_REF_GRAIN = 4,
  GARMENT_REF_SYMMETRY = 5,
  GARMENT_REF_CUT = 6,
};

/** #GarmentPiece::side */
enum eGarmentPieceSide : int {
  GARMENT_SIDE_NONE = 0,
  GARMENT_SIDE_LEFT = 1,
  GARMENT_SIDE_RIGHT = 2,
  GARMENT_SIDE_MIRROR = 3,
};

/**
 * #GarmentPiece::body_part: where the piece goes on the body. The pattern board's zones run
 * back, right side, front, left side; the collar zone is above the front and the cuff zones are
 * below the sides.
 */
enum eGarmentBodyPart : int {
  GARMENT_PART_NONE = 0,
  GARMENT_PART_BACK = 1,
  GARMENT_PART_SLEEVE_RIGHT = 2,
  GARMENT_PART_FRONT = 3,
  GARMENT_PART_SLEEVE_LEFT = 4,
  GARMENT_PART_COLLAR = 5,
  GARMENT_PART_CUFF_RIGHT = 6,
  GARMENT_PART_CUFF_LEFT = 7,
};

/** #GarmentPiece::face */
enum eGarmentPieceFace : int {
  GARMENT_FACE_EITHER = 0,
  GARMENT_FACE_FRONT = 1,
  GARMENT_FACE_BACK = 2,
};

/** #GarmentNotch::type */
enum eGarmentNotchType : int {
  GARMENT_NOTCH_SLIT = 0,
  GARMENT_NOTCH_T = 1,
};

/** #GarmentNotch::anchor. The stored rule is not a baked arc length. */
enum eGarmentNotchAnchor : int {
  GARMENT_ANCHOR_DISTANCE = 0,
  GARMENT_ANCHOR_RATIO = 1,
  GARMENT_ANCHOR_FEATURE = 2,
};

/**
 * Corner join used when a cut line is derived from the net, at a convex corner where two
 * allowances meet. Stored on an allowance's end; "self" is the edge that stores it, "other" its
 * neighbour across the corner. Concave corners always join where the two cut lines cross.
 */
enum eGarmentCorner : int {
  /** Both cut lines extended until they meet (延长). */
  GARMENT_CORNER_MITER = 0,
  /** As the miter, but cut straight across where it would reach past a right angle (切角). */
  GARMENT_CORNER_SQUARE = 1,
  /** Older files: the same as #GARMENT_CORNER_MITER. */
  GARMENT_CORNER_CONCAVE = 2,
  /** Self's allowance ends square to its seam line, where the other's cut line crosses that
   * line (直角). */
  GARMENT_CORNER_RIGHT_SELF = 3,
  GARMENT_CORNER_RIGHT_OTHER = 4,
  /** Self's allowance end is the other's cut line folded over self's seam line, so it lies on
   * that cut line once the allowance is turned back, as at a hem (镜像). */
  GARMENT_CORNER_MIRROR_SELF = 5,
  GARMENT_CORNER_MIRROR_OTHER = 6,
};

/**
 * Derived products. NONE means never generated. A driving-dimension edit sets
 * every slot to EXPIRED, including slots that were never generated.
 */
enum eGarmentProductState : int {
  GARMENT_PRODUCT_NONE = 0,
  GARMENT_PRODUCT_CURRENT = 1,
  GARMENT_PRODUCT_EXPIRED = 2,
};

/**
 * Where a physical profile came from. Synthetic profiles are not a fit approval.
 * G2.6 (a measured fabric batch) is not done, so this phase stays uncalibrated.
 */
enum eGarmentFabricSource : int {
  GARMENT_FABRIC_SOURCE_NONE = 0,
  GARMENT_FABRIC_SOURCE_SYNTHETIC_UNCALIBRATED = 1,
};

/**
 * Physical cloth, not a render material.
 * Density is kilograms per square metre. Tensile stiffness is newtons per metre.
 * #bend is flexural rigidity in newton-metres. #thickness_mm is the only length,
 * because the document UI is millimetres. The solver converts it to metres.
 */
struct FabricPhysicalProfile {
  double areal_density = 0.20;
  double thickness_mm = 0.40;
  double warp = 4000.0;
  double weft = 1000.0;
  double shear = 400.0;
  double bend = 1.0e-3;
  double friction = 0.30;
  int source = GARMENT_FABRIC_SOURCE_SYNTHETIC_UNCALIBRATED;
  int calibration_version = 0;
  char applicability[128] = {};
};

/** #GarmentMeasure::key */
enum eGarmentMeasureKey : int {
  GARMENT_MEASURE_CUSTOM = 0,
  GARMENT_MEASURE_HALF_BUST = 1,
  GARMENT_MEASURE_LENGTH = 2,
  GARMENT_MEASURE_SHOULDER = 3,
  GARMENT_MEASURE_NECK = 4,
  GARMENT_MEASURE_ARMHOLE_DEPTH = 5,
  GARMENT_MEASURE_SLEEVE_LENGTH = 6,
  GARMENT_MEASURE_CAP_HEIGHT = 7,
  GARMENT_MEASURE_CAP_EASE = 8,
};

/** Set on seams, intervals, notches, drills, and allowances that lost their edge. */
constexpr int GARMENT_LINK_INVALID = 1;
/**
 * #GarmentSeam.flags: sewn with a length difference over the tool's tolerance and not yet
 * set as designed ease or kept as an error. A pending seam is not solved.
 */
constexpr int GARMENT_SEAM_PENDING = 1 << 1;
/** Set on a measure that expires simulation, marker, consumption, and release. */
constexpr int GARMENT_MEASURE_DRIVING = 1;

/**
 * Free-spline offset is an approximation. A result whose chord or distance
 * error exceeds this tolerance is a failure, not a cut line.
 */
constexpr double GARMENT_SPLINE_OFFSET_TOLERANCE_MM = 0.5;

/**
 * One directed interval on a sketch entity.
 * #entity_uid is the stable sketch UID. #interval_start and #interval_end are
 * fractions of that entity's drawn span, walked in #direction.
 */
struct GarmentGeometryRef {
  GarmentGeometryRef *next = nullptr, *prev = nullptr;
  struct Object *sketch_object = nullptr;
  /** Keeps the doubles 8-byte aligned on 32-bit as well as 64-bit. */
  void *_pad_align = nullptr;
  int entity_uid = 0;
  int piece_id = 0;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
  int role = GARMENT_REF_CURVE;
  double interval_start = 0.0;
  double interval_end = 1.0;
  int flags = 0;
  int _pad2 = 0;
};

/**
 * One pattern piece. #id is stable and is never an array index.
 * Placement moves the piece on the table. It does not rewrite the sketch.
 */
struct GarmentPiece {
  GarmentPiece *next = nullptr, *prev = nullptr;
  int id = 0;
  int quantity = 1;
  char name[64] = {};
  struct Object *sketch_object = nullptr;
  ListBaseT<GarmentGeometryRef> refs = {nullptr, nullptr};
  /** Brings the following doubles back to 8-byte alignment on 32-bit. */
  void *_pad_tail = nullptr;
  int side = GARMENT_SIDE_NONE;
  int face = GARMENT_FACE_EITHER;
  int symmetry_entity_uid = 0;
  int place_flip_x = 0;
  int place_flip_y = 0;
  int body_part = GARMENT_PART_NONE;
  /**
   * The linked symmetric clone of this piece, or the piece this is the clone of: the two share
   * one sketch, and the clone is the mirror image. Each names the other; 0 for none.
   */
  int mirror_piece_id = 0;
  int _pad_mirror = 0;
  double grain_angle_deg = 0.0;
  double place_x = 0.0;
  double place_y = 0.0;
  double place_rotation_deg = 0.0;
};

/** Structured diagnostic. Location is a piece, an entity UID, and an interval. */
struct GarmentDiagnostic {
  GarmentDiagnostic *next = nullptr, *prev = nullptr;
  int code = GARMENT_DIAG_OK;
  int severity = GARMENT_DIAG_INFO;
  int piece_id = 0;
  int entity_uid = 0;
  struct Object *sketch_object = nullptr;
  void *_pad_align = nullptr;
  char message[256] = {};
  int seam_id = 0;
  int notch_id = 0;
  double interval_start = 0.0;
  double interval_end = 0.0;
  double loc_x = 0.0;
  double loc_y = 0.0;
};

/** One directed span of a seam side. Same identity rules as a geometry reference. */
struct GarmentSeamInterval {
  GarmentSeamInterval *next = nullptr, *prev = nullptr;
  struct Object *sketch_object = nullptr;
  void *_pad_align = nullptr;
  int entity_uid = 0;
  int piece_id = 0;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
  int flags = 0;
  double interval_start = 0.0;
  double interval_end = 1.0;
};

/**
 * A seam between two chains. #designed_ease_mm is the prescribed length
 * difference. Walk error is reported separately and is never written back here.
 */
struct GarmentSeam {
  GarmentSeam *next = nullptr, *prev = nullptr;
  int id = 0;
  int flags = 0;
  double designed_ease_mm = 0.0;
  ListBaseT<GarmentSeamInterval> side_a = {nullptr, nullptr};
  ListBaseT<GarmentSeamInterval> side_b = {nullptr, nullptr};
};

/** Notch anchored by distance, arc-length ratio, or a feature-point UID. */
struct GarmentNotch {
  GarmentNotch *next = nullptr, *prev = nullptr;
  struct Object *sketch_object = nullptr;
  void *_pad_align = nullptr;
  int id = 0;
  int piece_id = 0;
  int entity_uid = 0;
  int pair_id = 0;
  int type = GARMENT_NOTCH_SLIT;
  int anchor = GARMENT_ANCHOR_RATIO;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
  int feature_uid = 0;
  int flags = 0;
  int _pad = 0;
  double distance_mm = 0.0;
  double ratio = 0.0;
  double interval_start = 0.0;
  double interval_end = 1.0;
};

/** Drill mark. Stored apart from notches. */
struct GarmentDrill {
  GarmentDrill *next = nullptr, *prev = nullptr;
  int id = 0;
  int piece_id = 0;
  int entity_uid = 0;
  int flags = 0;
  double x = 0.0;
  double y = 0.0;
};

/** Sample of a variable seam allowance. #param is 0 at the interval start. */
struct GarmentAllowanceSample {
  GarmentAllowanceSample *next = nullptr, *prev = nullptr;
  double param = 0.0;
  double width_mm = 0.0;
};

/** Per-edge allowance. Width may change from #width_start to #width_end. */
struct GarmentAllowance {
  GarmentAllowance *next = nullptr, *prev = nullptr;
  struct Object *sketch_object = nullptr;
  void *_pad_align = nullptr;
  int id = 0;
  int piece_id = 0;
  int entity_uid = 0;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
  int corner_start = GARMENT_CORNER_MITER;
  int corner_end = GARMENT_CORNER_MITER;
  int flags = 0;
  int _pad = 0;
  double interval_start = 0.0;
  double interval_end = 1.0;
  double width_start = 0.0;
  double width_end = 0.0;
  ListBaseT<GarmentAllowanceSample> samples = {nullptr, nullptr};
};

/** Hem fold. Separate from seam allowance. The cut line is offset by the fold. */
struct GarmentHem {
  GarmentHem *next = nullptr, *prev = nullptr;
  struct Object *sketch_object = nullptr;
  void *_pad_align = nullptr;
  int id = 0;
  int piece_id = 0;
  int entity_uid = 0;
  int direction = GARMENT_CURVE_DIRECTION_FORWARD;
  int corner_start = GARMENT_CORNER_SQUARE;
  int corner_end = GARMENT_CORNER_SQUARE;
  int flags = 0;
  int _pad = 0;
  double interval_start = 0.0;
  double interval_end = 1.0;
  double fold_depth_mm = 0.0;
};

/** Recorded pattern measurement. Driving keys expire derived products when edited. */
struct GarmentMeasure {
  GarmentMeasure *next = nullptr, *prev = nullptr;
  int key = GARMENT_MEASURE_CUSTOM;
  int flags = 0;
  double value_mm = 0.0;
  char name[64] = {};
};

/**
 * Garment document. Runtime cache hangs off #runtime and is not saved.
 * #runtime is a void pointer so blend I/O does not follow it.
 */
struct GarmentDocument {
  int schema_version = GARMENT_SCHEMA_VERSION;
  int unit = GARMENT_UNIT_MILLIMETRE;
  int revision = 0;
  int next_piece_id = 1;
  int active_piece_id = 0;
  /** Stable document identity. Not an array index and not a Blender ID. */
  int document_id = 0;
  int next_seam_id = 1;
  int next_notch_id = 1;
  int next_drill_id = 1;
  int next_allowance_id = 1;
  int next_hem_id = 1;
  int next_measure_id = 1;
  int simulation_state = GARMENT_PRODUCT_NONE;
  int marker_state = GARMENT_PRODUCT_NONE;
  int consumption_state = GARMENT_PRODUCT_NONE;
  int release_state = GARMENT_PRODUCT_NONE;
  char name[64] = {};
  ListBaseT<GarmentPiece> pieces = {nullptr, nullptr};
  ListBaseT<GarmentDiagnostic> diagnostics = {nullptr, nullptr};
  ListBaseT<GarmentSeam> seams = {nullptr, nullptr};
  ListBaseT<GarmentNotch> notches = {nullptr, nullptr};
  ListBaseT<GarmentDrill> drills = {nullptr, nullptr};
  ListBaseT<GarmentAllowance> allowances = {nullptr, nullptr};
  ListBaseT<GarmentHem> hems = {nullptr, nullptr};
  ListBaseT<GarmentMeasure> measures = {nullptr, nullptr};
  /** One physical profile for this phase. Not a render material. */
  FabricPhysicalProfile fabric = {};
  /**
   * Side-by-side workspace in one 3D View. These are not part of the design
   * revision: transactions, document undo, and the serialized document skip them.
   */
  /** Parent of the flat pieces. Its local XY plane is the upright pattern board. */
  struct Object *board_object = nullptr;
  /** Body used for placement and contact. Placed copies and the preview are its children. */
  struct Object *avatar_object = nullptr;
  void *runtime = nullptr;
  /** Makes the 32-bit struct a multiple of its alignment. */
  void *_pad_document = nullptr;
};

}  // namespace blender
