/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup DNA
 *
 * 2D sketch used by the numeric constraint solver.
 *
 * These structs are intentionally not fields of #Curve, #Nurb, or #NurbTrim.
 * A solved sketch is written as exact NURBS curves, one per chain. The sketch
 * itself is stored in the curve ID's system properties so it survives save
 * without extending the curve DNA.
 */

#pragma once

/** #SketchPoint.flag */
enum {
  SKETCH_POINT_LOCK_X = 1 << 0,
  SKETCH_POINT_LOCK_Y = 1 << 1,
  SKETCH_POINT_FIXED = SKETCH_POINT_LOCK_X | SKETCH_POINT_LOCK_Y,
  /** Created by a mirror or array generator. Dropped and rebuilt before each solve. */
  SKETCH_POINT_DERIVED = 1 << 2,
  /** #_pad stores a local Z lift off the sketch plane, as float bits. */
  SKETCH_POINT_3D = 1 << 3,
  /**
   * The origin, an end of an axis, or a point projected from outside the sketch. Fixed, and
   * not picked, dragged or merged with by the interactive tools.
   */
  SKETCH_POINT_REF = 1 << 4,
  /** Fixed by the user with the Fix command, drawn with a lock. Also #SKETCH_POINT_FIXED. */
  SKETCH_POINT_PINNED = 1 << 5,
};

/**
 * Geometry kind stored in #SketchEntity.type.
 * A full circle is an arc whose start and end point indexes are -1.
 */
enum {
  SKETCH_ENT_POINT = 0,
  SKETCH_ENT_LINE = 1,
  SKETCH_ENT_ARC = 2,
  /**
   * Center #p0, #radius is rx, #sweep is ry, #_pad holds rotation bits. #p1 and #p2 are the start
   * and end of an elliptical arc, which runs counter-clockwise in the ellipse's own axes; -1 for
   * the whole ellipse.
   */
  SKETCH_ENT_ELLIPSE = 3,
  /** #p0 and #p1 are endpoints, #p2 is the inner control, #radius is its weight. */
  SKETCH_ENT_CONIC = 4,
  /**
   * #p0 is the first index in #Sketch.extra_pts, #p1 is the count, #_pad is the order. #p2 is the
   * first index of its knots in #Sketch.knots, or -1 for even knots: #p1 + order values for an open
   * spline, #p1 + 1 (one period) for a #SKETCH_ENT_CYCLIC one.
   */
  SKETCH_ENT_SPLINE = 5,
};

/** #SketchEntity.flag */
enum {
  /** Not written into the result curve. */
  SKETCH_ENT_CONSTRUCTION = 1 << 0,
  /** Radius is not a degree of freedom. */
  SKETCH_ENT_RADIUS_FIXED = 1 << 1,
  /** Created by a mirror or array generator. */
  SKETCH_ENT_DERIVED = 1 << 2,
  /** Ellipse ry is not a degree of freedom. */
  SKETCH_ENT_RY_FIXED = 1 << 3,
  /** Ellipse rotation is not a degree of freedom. */
  SKETCH_ENT_ROT_FIXED = 1 << 4,
  /**
   * Reference geometry a snap made: the origin point, the X or Y axis line, or a point projected
   * from a sheet or mesh. Always also #SKETCH_ENT_CONSTRUCTION. Drawn by the session itself.
   */
  SKETCH_ENT_REFERENCE = 1 << 5,
  /**
   * A spline through points: its control points follow the points it goes through. The first
   * inner control point at each end is a tangent handle, the others are not shown.
   */
  SKETCH_ENT_FIT = 1 << 6,
  /** A closed spline: periodic, its last control point runs back into the first. */
  SKETCH_ENT_CYCLIC = 1 << 7,
  /**
   * A through-point spline whose points sit at chord-length parameters rather than evenly spaced
   * ones. Its knots follow the points and are kept in #Sketch.knots.
   */
  SKETCH_ENT_CHORD = 1 << 8,
  /** Full construction circle that stores a regular polygon's click radius in #SketchEntity.sweep. */
  SKETCH_ENT_POLYGON_RIM = 1 << 9,
  /** The regular polygon uses the rim radius as its apothem. */
  SKETCH_ENT_POLYGON_OUTSIDE = 1 << 10,
  /** A cubic control-point spline whose #radius and #sweep store spiral radius and turns. */
  SKETCH_ENT_SPIRAL = 1 << 11,
  /**
   * Written from its end to its start. A chain runs the way of its lowest-numbered curve, turned
   * when that curve has the flag; the Reverse command sets it on every curve of the chain, so a
   * part broken off keeps its way. The end points stay where they are, so constraints on them
   * do not change.
   */
  SKETCH_ENT_REVERSED = 1 << 12,
  /**
   * A closed chain is written from where this curve starts (the first of a run of them), going
   * the way the chain's lowest-numbered curve runs; reversed, from the same point.
   */
  SKETCH_ENT_SEAM = 1 << 13,
  /**
   * A construction line drawn on across the view and snapped to along its whole length (round 4,
   * C4). For the solver it is the line of its two points, which a line constraint reads as endless.
   */
  SKETCH_ENT_INFINITE = 1 << 14,
  /**
   * Hidden (round 4, C8): not drawn, picked or snapped to in the sketch, and, like construction,
   * not written to the curve nor part of a region. Still solved.
   */
  SKETCH_ENT_HIDDEN = 1 << 15,
};

/** #SketchConstraint.type */
enum {
  SKETCH_CONS_DISTANCE = 0,
  SKETCH_CONS_ANGLE = 1,
  SKETCH_CONS_TANGENT = 2,
  SKETCH_CONS_COINCIDENT = 3,
  SKETCH_CONS_CONCENTRIC = 4,
  SKETCH_CONS_EQUAL = 5,
  SKETCH_CONS_HORIZONTAL = 6,
  SKETCH_CONS_VERTICAL = 7,
  SKETCH_CONS_PARALLEL = 8,
  SKETCH_CONS_PERPENDICULAR = 9,
  SKETCH_CONS_MIDPOINT = 10,
  SKETCH_CONS_SYMMETRIC = 11,
  /** Generator. #entity_a is the seed, #entity_b is the mirror line. */
  SKETCH_CONS_MIRROR = 12,
  /** Generator. #value is spacing, #_pad is the copy count, #entity_b is an optional direction line. */
  SKETCH_CONS_ARRAY_LINEAR = 13,
  /** Generator. #value is the step in radians, #_pad is the copy count, #entity_b is the center. */
  SKETCH_CONS_ARRAY_POLAR = 14,
  /** Spline end curvature. #value is the target, #sub_a selects the start or the end. */
  SKETCH_CONS_CURVATURE = 15,
  /** #value is length(entity_a) / length(entity_b) for two lines. */
  SKETCH_CONS_RATIO = 16,
  /** Line #entity_b lies on the infinite line of #entity_a. */
  SKETCH_CONS_COLLINEAR = 17,
  /**
   * The point entity #entity_b sits at the end of an axis of the ellipse #entity_a: the major
   * axis (rx, along the rotation) for #sub_a 0, the minor axis (ry) for 1.
   */
  SKETCH_CONS_ELLIPSE_AXIS = 18,
  /**
   * #entity_b is #entity_a offset by #value: two lines whose ends keep that signed distance, or
   * two circles or arcs with the same center and radius b = radius a + value.
   */
  SKETCH_CONS_OFFSET = 19,
  /**
   * Curvature continuity (G2) where curve #entity_a ends (#sub_a: #SKETCH_SUB_P0 or
   * #SKETCH_SUB_P1 of a spline or a conic, #SKETCH_SUB_P1 or #SKETCH_SUB_P2 of an arc) on curve
   * #entity_b: at its end #sub_b, or anywhere along it with #SKETCH_SUB_BODY (the contact parameter
   * is kept in #_pad). A spline on a line or an arc has the closed form: #sub_b 0, and #value +1 or
   * -1, the side the arc bends to.
   */
  SKETCH_CONS_SMOOTH = 20,
  /** The point entity #entity_b lies on the spline #entity_a at the parameter #value in [0, 1]. */
  SKETCH_CONS_SPLINE_POINT = 21,
  /**
   * The radius of the circle or arc #entity_a is #value. #entity_b is -1. Shown as a diameter
   * with #SKETCH_CONS_DIAMETER, the value is still the radius.
   */
  SKETCH_CONS_RADIUS = 22,
  /**
   * Point #entity_b / #sub_b is point #entity_a / #sub_a turned by #value radians about the center
   * of entity #_pad (a point, or a circle or arc): what a pattern drawn round a center keeps.
   */
  SKETCH_CONS_POINT_ROTATE = 23,
  /**
   * Point #entity_b / #sub_b less point #entity_a / #sub_a is the line #_pad from its #p0 to its
   * #p1: points repeated along a step that is a line of its own, so its length can be dimensioned.
   */
  SKETCH_CONS_POINT_TRANSLATE = 24,
};

/** #SketchConstraint.flag */
enum {
  /** Circle-circle tangent uses |r1 - r2| instead of r1 + r2. */
  SKETCH_CONS_TANGENT_INTERNAL = 1 << 0,
  /** Emitted by a mirror or array generator. */
  SKETCH_CONS_GENERATED = 1 << 1,
  /** Satisfied, but the Jacobian row does not increase the rank. */
  SKETCH_CONS_REDUNDANT = 1 << 2,
  /** Residual stays above the solver tolerance. */
  SKETCH_CONS_CONFLICT = 1 << 3,
  /** A reference dimension: shown and kept up to date with the geometry, not solved. */
  SKETCH_CONS_REFERENCE = 1 << 4,
  /** Holds a copy of a mirror or a pattern in place. Solved, not drawn. */
  SKETCH_CONS_HIDDEN = 1 << 5,
  /**
   * The contact parameters of a tangent, perpendicular or point-on-curve constraint on a curve
   * other than a line or a circle are kept from the last solve: #SketchConstraint.value holds the
   * first, #SketchConstraint._pad the second as float bits. Without the flag they start at the
   * nearest points.
   */
  SKETCH_CONS_PARAM_SET = 1 << 6,
  /** A #SKETCH_CONS_RADIUS shown and typed as a diameter. */
  SKETCH_CONS_DIAMETER = 1 << 7,
  /**
   * A point to point #SKETCH_CONS_DISTANCE measured along the sketch X axis (horizontal
   * dimension) or Y axis (vertical dimension): #SketchConstraint.value is b - a along it, signed.
   */
  SKETCH_CONS_ALONG_X = 1 << 8,
  SKETCH_CONS_ALONG_Y = 1 << 9,
  /** A two-line angle dimension stores which of the four sectors it measures. */
  SKETCH_CONS_ANGLE_SECTOR_SET = 1 << 10,
  /** The measured ray points from line endpoint #p1 back toward #p0. */
  SKETCH_CONS_ANGLE_RAY_A_REVERSE = 1 << 11,
  /** The measured ray points from line endpoint #p1 back toward #p0. */
  SKETCH_CONS_ANGLE_RAY_B_REVERSE = 1 << 12,
  /**
   * A reference dimension put there when the shape was drawn, see `sketch_auto_ref`. Typing a
   * number on it turns it into a driving size instead of refusing, unlike a dimension the user
   * made a reference with Shift+D.
   */
  SKETCH_CONS_MEASURED = 1 << 13,
  /**
   * A #SKETCH_CONS_OFFSET of a spline made loose: the copy has the source's knots
   * and as many points, each moved #SketchConstraint.value along the normal at its place.
   */
  SKETCH_CONS_OFFSET_LOOSE = 1 << 14,
};

/** #Sketch.flag */
enum {
  /**
   * Radii of drawn circles are #SKETCH_CONS_RADIUS dimensions and no point is fixed but by the
   * user: set on sketches made or opened since phase 23. Older sketches get it when they are
   * opened for editing (#SKETCH_ENT_RADIUS_FIXED circles with a rim point dimension become radius
   * dimensions, the first point drawn, which the sketch fixed by itself, gets #SKETCH_POINT_PINNED).
   */
  SKETCH_FLAG_EXPLICIT = 1 << 0,
};

/**
 * Which part of an entity a constraint refers to.
 * #SKETCH_SUB_BODY is the whole line or the supporting circle of an arc.
 */
enum {
  SKETCH_SUB_P0 = 0,
  SKETCH_SUB_P1 = 1,
  SKETCH_SUB_P2 = 2,
  SKETCH_SUB_RADIUS = 3,
  SKETCH_SUB_BODY = 4,
};

/** #Sketch.preset */
enum {
  SKETCH_PRESET_CUSTOM = 0,
  SKETCH_PRESET_RECTANGLE = 1,
  SKETCH_PRESET_CIRCLE = 2,
  SKETCH_PRESET_SLOT = 3,
};

/**
 * A 2D point. Locked coordinates are not solver variables.
 */
typedef struct SketchPoint {
  float co[2];
  int flag;
  int _pad;
  /**
   * The weight of the point as a control point of a spline (round 4, 35.4): a spline whose points
   * weigh other than 1 is rational. 0 means 1, so points made zeroed weigh 1. Not a solver
   * variable. Use #BKE_sketch_point_weight to read it.
   */
  float weight;
  /** Source point index + 1 for a rigid array instance; remapped when points are compacted. */
  int pattern_source;
  /** One-based instance index in the owning array, zero on ordinary sketch geometry. */
  int pattern_copy;
} SketchPoint;

/**
 * Point, line, or arc/circle.
 *
 * - Point: #p0 is the point. #p1 and #p2 are -1.
 * - Line: #p0 and #p1 are the endpoints.
 * - Arc: #p0 is the center, #p1 the start, #p2 the end. #sweep is the signed
 *   angle in radians from start to end. #radius is a degree of freedom unless
 *   #SKETCH_ENT_RADIUS_FIXED is set.
 * - Circle: same as an arc with #p1 and #p2 equal to -1.
 */
typedef struct SketchEntity {
  int type;
  int flag;
  int p0;
  int p1;
  int p2;
  float radius;
  float sweep;
  int _pad;
  /**
   * Permanent id, kept by copies and given out when the sketch is stored (0 until then): what
   * construction history uses to find a chain again after entities are added or removed.
   */
  int uid;
  /** Seed entity uid and one-based array instance, zero on ordinary sketch geometry. */
  int pattern_source_uid;
  int pattern_copy;
} SketchEntity;

/**
 * One scalar or two-coordinate constraint.
 *
 * #entity_b is -1 for an angle measured from the +X axis.
 * #value is a length, or an angle in radians.
 */
typedef struct SketchConstraint {
  int type;
  int flag;
  int entity_a;
  int entity_b;
  int sub_a;
  int sub_b;
  float value;
  int _pad;
  /** Arithmetic expression that drives this named dimension; empty means a typed value. */
  char expression[64];
} SketchConstraint;

/**
 * A 2D sketch in its own plane.
 * #basis maps sketch XY into the curve's local space (sketch Z is 0).
 */
/** #Sketch.plane_kind: where the sketch plane came from. */
enum {
  /** A world plane, #Sketch.plane_axis says which. */
  SKETCH_PLANE_KIND_WORLD = 0,
  /** The plane of the view a new sketch was started in. */
  SKETCH_PLANE_KIND_VIEW = 1,
  /** The plane of a model face: #Sketch.plane_face is the sheet face, the object is
   * `sketch_host` on the curve ID (see `sketch_note_host`). */
  SKETCH_PLANE_KIND_FACE = 2,
  /** Round 4, C3. The plane moved along its normal; how far is `sketch_plane_offset` on the
   * curve ID, from the plane it started from. */
  SKETCH_PLANE_KIND_OFFSET = 3,
  /** Through a line of the sketch, turned about it. */
  SKETCH_PLANE_KIND_EDGE = 4,
  /** Halfway between the plane and a parallel face. */
  SKETCH_PLANE_KIND_MID = 5,
  /** A named plane of the scene: #Sketch.plane_face is its number. */
  SKETCH_PLANE_KIND_NAMED = 6,
  /** Through two or three points. #Sketch.plane_face is 2 or 3. */
  SKETCH_PLANE_KIND_POINTS = 7,
  /** The axes kept, the origin moved along the normal onto a point. */
  SKETCH_PLANE_KIND_THROUGH = 8,
  /** Perpendicular to a sketch curve at a point of it. */
  SKETCH_PLANE_KIND_ALONG = 9,
};

/** #Sketch.plane_axis */
enum {
  SKETCH_PLANE_AXIS_XY = 1,
  SKETCH_PLANE_AXIS_XZ = 2,
  SKETCH_PLANE_AXIS_YZ = 3,
};

typedef struct Sketch {
  SketchPoint *points;
  SketchEntity *entities;
  SketchConstraint *constraints;
  float basis[4][4];
  /**
   * Where the plane came from, so the UI can say more than "a plane": #plane_kind is a
   * `SKETCH_PLANE_KIND_*` value, #plane_axis a `SKETCH_PLANE_AXIS_*` value for a world plane and
   * zero otherwise, #plane_face the sheet face of a face plane and zero otherwise.
   */
  int plane_kind;
  int plane_axis;
  int plane_face;
  /** Keeps the pointers below 8-byte aligned after the three plane ints. */
  int _pad_plane;
  int points_num;
  int entities_num;
  int constraints_num;
  int arc_resolution;
  int preset;
  int flag;
  float param_width;
  float param_height;
  float param_radius;
  int _pad;
  /**
   * Packed spline control-point indexes. Not a Curve DNA field.
   * Each spline entity reads #SketchEntity.p1 indexes from #extra_pts[#SketchEntity.p0].
   */
  int *extra_pts;
  /** #constraints_num names, 64 bytes each. Empty when unnamed. */
  char *names;
  int extra_pts_num;
  /** #region_picks_num points, three floats each (sketch x, y, z). See #BKE_sketch_region_pick. */
  int region_picks_num;
  /**
   * A point inside each picked region, in sketch coordinates, including its height off the
   * current plane. Not freed with the geometry arrays, so a pick outlives a rebuild of the
   * curves. Files written before version 3 stored x, y only; those load with height 0.
   */
  float *region_picks;
  /** Spline knots, read by spline entities through #SketchEntity.p2. Not a Curve DNA field. */
  float *knots;
  int knots_num;
  /** The next #SketchEntity.uid to give out. */
  int next_uid;
  /**
   * Mirrors and patterns that can be edited later, one record after another, by entity uid:
   * #SketchPatternHeader, then its seeds' uids, then (uid, copy number) of every entity it made.
   * Like #region_picks it is not freed with the geometry arrays, so it outlives a solve.
   */
  int *pattern_data;
  int pattern_data_num;
  int _pad3;
} Sketch;

/** #SketchPatternHeader.type */
enum {
  SKETCH_PATTERN_LINEAR = 1,
  SKETCH_PATTERN_POLAR = 2,
  SKETCH_PATTERN_MIRROR = 3,
  SKETCH_PATTERN_RECT = 4,
  /**
   * Copies along the curve #SketchPatternHeader.axis, placed again after every solve. #value is
   * the spacing (0: spread over the curve), the second value the margin at both ends; the linear
   * options hold #SKETCH_PATTERN_CURVE_FIXED_TURN.
   */
  SKETCH_PATTERN_CURVE = 5,
  /** #SketchPatternHeader.type uses a total sweep angle instead of a per-copy step. */
  SKETCH_PATTERN_HEADER_VERSION_2 = 1 << 30,
  /** Three extra ints follow the header: second axis uid, second count, and second spacing bits. */
  SKETCH_PATTERN_HEADER_VERSION_3 = 1 << 29,
  /** Two extra ints follow the header data: linear options and direction angle bits. */
  SKETCH_PATTERN_HEADER_VERSION_4 = 1 << 28,
  /** A count and that many suppressed copy indexes follow the version 4 options. */
  SKETCH_PATTERN_HEADER_VERSION_5 = 1 << 27,
  /** One extra float follows version 4: the second axis angle for a rectangular pattern. */
  SKETCH_PATTERN_HEADER_VERSION_6 = 1 << 26,
};

/** Extra options of a linear sketch pattern record. */
enum {
  SKETCH_PATTERN_LINEAR_BIDIRECTIONAL = 1 << 0,
  SKETCH_PATTERN_LINEAR_TOTAL_LENGTH = 1 << 1,
  SKETCH_PATTERN_LINEAR_ANGLE_DIRECTION = 1 << 2,
  /** A #SKETCH_PATTERN_CURVE whose copies keep the seed's turn instead of following the curve. */
  SKETCH_PATTERN_CURVE_FIXED_TURN = 1 << 3,
  /** A spaced #SKETCH_PATTERN_CURVE that runs from the seed toward the start of the curve. */
  SKETCH_PATTERN_CURVE_BACKWARD = 1 << 4,
  /** The curve array's chosen direction is stored, even when it runs forward. */
  SKETCH_PATTERN_CURVE_DIRECTION_FIXED = 1 << 5,
};

/**
 * The start of one record in #Sketch.pattern_data, as ints. #value is float bits: the spacing of a
 * linear pattern, or the total sweep angle of a circular pattern when #type has
 * #SKETCH_PATTERN_HEADER_VERSION_2. #axis is the uid of the direction line, center point or
 * circle, or mirror line (0 for a stored direction or the origin). Bit k of #skip leaves out copy
 * k. Version 5 stores indexes above 31; version 6 stores the second rectangular axis angle.
 */
typedef struct SketchPatternHeader {
  int type;
  int count;
  int value;
  int axis;
  int skip;
  int seeds_num;
  int made_num;
} SketchPatternHeader;
