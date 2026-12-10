/* Interactive sketch session. Included inside namespace blender. */

enum {
  SKETCH_TOOL_SELECT = 0,
  SKETCH_TOOL_POINT = 1,
  SKETCH_TOOL_LINE = 2,
  SKETCH_TOOL_CIRCLE = 3,
  SKETCH_TOOL_ARC = 4,
  SKETCH_TOOL_RECT = 5,
  SKETCH_TOOL_TRIM = 6,
  SKETCH_TOOL_FILLET = 7,
  SKETCH_TOOL_OFFSET = 8,
  SKETCH_TOOL_FACE = 9,
  SKETCH_TOOL_ARC3 = 10,
  SKETCH_TOOL_TARC = 11,
  SKETCH_TOOL_ELLIPSE = 12,
  SKETCH_TOOL_POLYGON = 13,
  SKETCH_TOOL_EXTEND = 14,
  SKETCH_TOOL_SPLIT = 15,
  SKETCH_TOOL_CHAMFER = 16,
  SKETCH_TOOL_BRIDGE = 17,
  SKETCH_TOOL_TCIRCLE = 18,
  SKETCH_TOOL_SPIRAL = 19,
  /* Other ways to draw a rectangle or a circle. Only operator, toolbar and key values: the
   * session runs them as #SKETCH_TOOL_RECT or #SKETCH_TOOL_CIRCLE with a #SketchSession.shape. */
  SKETCH_TOOL_RECT_CENTER = 20,
  SKETCH_TOOL_RECT_3POINT = 21,
  SKETCH_TOOL_CIRCLE_2POINT = 22,
  SKETCH_TOOL_CIRCLE_3POINT = 23,
  SKETCH_TOOL_SLOT = 24,
  /** #SKETCH_TOOL_TCIRCLE tangent to three curves. */
  SKETCH_TOOL_CIRCLE_TAN3 = 25,
  /** #SKETCH_TOOL_POLYGON with its sides on the circle the cursor sets. */
  SKETCH_TOOL_POLYGON_OUT = 26,
  /** A spline through the clicked points, with tangent handles at its ends. */
  SKETCH_TOOL_SPLINE = 27,
  /** #SKETCH_TOOL_SPLINE with the clicks as its control points. */
  SKETCH_TOOL_SPLINE_CV = 28,
  /** Start, end, then the shoulder: a conic of rho (0.5 is a parabola), typed before the third click. */
  SKETCH_TOOL_CONIC = 29,
  /** One side, then a corner that defines both the height and slant of the opposite side. */
  SKETCH_TOOL_PARALLELOGRAM = 30,
  /** Center, major axis, minor radius, then the two ends of an elliptical arc. */
  SKETCH_TOOL_ELLIPSE_ARC = 31,
  /** Slot defined by its two outside ends, then its half-width. */
  SKETCH_TOOL_SLOT_OVERALL = 32,
  /** Symmetric slot defined by its center, half-length and half-width. */
  SKETCH_TOOL_SLOT_CENTERED = 33,
  /** Slot whose centerline arc passes through three picked points, then a half-width. */
  SKETCH_TOOL_SLOT_ARC3 = 34,
  /** Slot whose centerline arc uses a center, start, end and half-width. */
  SKETCH_TOOL_SLOT_CENTER_ARC = 35,
  /** Hold the button and draw: the stroke becomes a control-point curve (34). */
  SKETCH_TOOL_FREEHAND = 36,
  /** Round 4, C1: a polygon by an edge, a star, a rectangle with round corners. */
  SKETCH_TOOL_POLYGON_EDGE = 37,
  SKETCH_TOOL_STAR = 38,
  SKETCH_TOOL_RECT_ROUNDED = 39,
  /** Round 4, C2: a parabola, a hyperbola and a catenary. */
  SKETCH_TOOL_PARABOLA = 40,
  SKETCH_TOOL_HYPERBOLA = 41,
  SKETCH_TOOL_CATENARY = 42,
  /** Center, the midpoint of one side, then the height. Turns; no horizontal or vertical. */
  SKETCH_TOOL_RECT_CENTER_3POINT = 43,
  /** Start, end, then the radius. The arc bulges toward the cursor and stays under half a turn. */
  SKETCH_TOOL_ARC_SER = 44,
  /** Two points on the circle, then the radius. Not the diameter circle. */
  SKETCH_TOOL_CIRCLE_RADIUS = 45,
  /** Opposite corners of an axis-aligned box around the ellipse. */
  SKETCH_TOOL_ELLIPSE_CORNER = 46,
};

/** The `sketch_draw_mode` window manager property: how the curve and line tools repeat what is
 * drawn while it is drawn (round 4, 33), see `editcurve_sketch_draw_modes.inc`. */
enum {
  SKETCH_DRAW_PLAIN = 0,
  /** Left and right of the sketch Y axis (or of a picked line). */
  SKETCH_DRAW_MIRROR_X = 1,
  /** Above and below the sketch X axis (or a picked line). */
  SKETCH_DRAW_MIRROR_Y = 2,
  /** Across both sketch axes: four quarters. */
  SKETCH_DRAW_FOUR = 3,
  /** Turned half round the origin (or a picked point or circle). */
  SKETCH_DRAW_HALF_TURN = 4,
 /** Copies one step apart: along X by `sketch_draw_step`, or along a picked line. */
  SKETCH_DRAW_REPEAT = 5,
 /** Copies round the origin (or a picked point or circle), evenly. */
  SKETCH_DRAW_REVOLVE = 6,
};

/** #SketchSession.shape: how the rectangle or the circle tool places its points. */
enum {
  /** Rectangle: two corners. Circle: center, then radius. */
  SKETCH_SHAPE_DEFAULT = 0,
  /** Rectangle: center, then a corner. Circle: the two ends of a diameter. */
  SKETCH_SHAPE_CENTER_OR_2POINT = 1,
  /** Rectangle: one side, then the height. Circle: three points on it. */
  SKETCH_SHAPE_3POINT = 2,
  /** Parallelogram: one side, then the opposite corner. */
  SKETCH_SHAPE_PARALLELOGRAM = 3,
  /** Ellipse arc: center, major axis, minor radius, start, then end. */
  SKETCH_SHAPE_ELLIPSE_ARC = 4,
  SKETCH_SHAPE_SLOT_OVERALL = 5,
  SKETCH_SHAPE_SLOT_CENTERED = 6,
  SKETCH_SHAPE_SLOT_ARC3 = 7,
  SKETCH_SHAPE_SLOT_CENTER_ARC = 8,
  /** Polygon: the two ends of one edge (round 4, C1). */
  SKETCH_SHAPE_EDGE = 9,
  /** Polygon: a star, center, a tip, then the inner radius (C1). */
  SKETCH_SHAPE_STAR = 10,
  /** Rectangle: two corners, then the radius of the round corners (C1). */
  SKETCH_SHAPE_ROUNDED = 11,
  /** Conic tool: parabola by vertex, focus and an end; hyperbola by center, vertex and a point on
   * it; catenary by its ends and how low it hangs (C2). */
  SKETCH_SHAPE_PARABOLA = 12,
  SKETCH_SHAPE_HYPERBOLA = 13,
  SKETCH_SHAPE_CATENARY = 14,
  /** Rectangle: center, midpoint of one side, then the height. Not axis-aligned. */
  SKETCH_SHAPE_CENTER_3POINT = 15,
  /** Arc: start, end, then the radius. Circle: two points on it, then the radius. */
  SKETCH_SHAPE_ARC_SER = 16,
  SKETCH_SHAPE_CIRCLE_RADIUS = 17,
  /** Ellipse: opposite corners of an axis-aligned bounding box. */
  SKETCH_SHAPE_ELLIPSE_CORNER = 18,
};

enum {
  SKETCH_DIM_LENGTH = 0,
  SKETCH_DIM_ANGLE = 1,
  SKETCH_DIM_RADIUS = 2,
  SKETCH_DIM_DIAMETER = 3,
  /** The direction of one line, from the sketch X axis. */
  SKETCH_DIM_ANGLE_X = 4,
};

enum {
  SKETCH_SNAP_NONE = 0,
  SKETCH_SNAP_END = 1,
  SKETCH_SNAP_MID = 2,
  SKETCH_SNAP_CENTER = 3,
  SKETCH_SNAP_ISECT = 4,
  SKETCH_SNAP_PERP = 5,
  SKETCH_SNAP_QUAD = 6,
  SKETCH_SNAP_TAN = 7,
  /** On a line, circle or arc of the sketch; #SketchSession.snap_ent is that curve. */
  SKETCH_SNAP_ON = 8,
  SKETCH_SNAP_ORIGIN = 9,
  /** On the X or Y axis of the sketch, see #SketchSession.snap_axis. */
  SKETCH_SNAP_AXIS = 10,
  /** Only on the inference lines in #SketchSession.snap_guides. */
  SKETCH_SNAP_GUIDE = 11,
  SKETCH_SNAP_GRID = 12,
  /* On a sheet or mesh outside the sketch, projected onto the sketch plane. */
  SKETCH_SNAP_EXT_VERT = 13,
  SKETCH_SNAP_EXT_MID = 14,
  SKETCH_SNAP_EXT_CENTER = 15,
  SKETCH_SNAP_EXT_FACE = 16,
  SKETCH_SNAP_EXT_EDGE = 17,
  /** Where two curves would cross if one or both were extended. #snap_ent and #snap_ent_b, or
   * #snap_ent and the axis #snap_axis. */
  SKETCH_SNAP_VISECT = 18,
  /** Round 4, C4: a control point or a knot of a control-point curve, a point at a typed share
   * or distance along a curve, the middle of the last two points snapped to. */
  SKETCH_SNAP_CV = 19,
  SKETCH_SNAP_KNOT = 20,
  SKETCH_SNAP_ALONG = 21,
  SKETCH_SNAP_BETWEEN = 22,
};

/** #SketchSession.phase values that are not a step count of a drawing tool. */
enum {
  /** The select tool drags the point #SketchSession.anchor. */
  SKETCH_PHASE_DRAG = 9,
  /** G moves #SketchSession.move_pts. */
  SKETCH_PHASE_MOVE = 10,
  /** The select tool drags a rectangle in the view. */
  SKETCH_PHASE_BOX = 11,
  /** G, R or S on the selection, see `editcurve_sketch_xform.inc`. */
  SKETCH_PHASE_XFORM = 12,
  /** Offset tool: the contour is chosen and the distance follows the cursor. Nothing is written. */
  SKETCH_PHASE_OFFSET = 13,
  /** A handle of the blend just made follows the cursor along its end tangent (38.5). */
  SKETCH_PHASE_BLEND_HANDLE = 14,
  /** A plane command is showing its preview: Enter commits it, Esc drops it. */
  SKETCH_PHASE_PLANE = 15,
  /** A temporary construction line is being dragged. It is a guide, not an entity. */
  SKETCH_PHASE_GUIDE = 16,
};

/** Bits of the `sketch_select_mode` window manager property: what a click or a box picks. */
enum {
  SKETCH_SEL_POINT = 1 << 0,
  SKETCH_SEL_CURVE = 1 << 1,
  SKETCH_SEL_REGION = 1 << 2,
  SKETCH_SEL_ALL = SKETCH_SEL_POINT | SKETCH_SEL_CURVE | SKETCH_SEL_REGION,
};

/** #SketchSession.xf_mode */
enum {
  SKETCH_XF_MOVE = 1,
  SKETCH_XF_ROTATE = 2,
  SKETCH_XF_SCALE = 3,
};

/** Values of the "Sketch Edit Modal Map" items, see #sketch_edit_modal_keymap. */
enum {
  SKETCH_KM_CANCEL = 1,
  SKETCH_KM_CONFIRM,
  SKETCH_KM_CONTEXT,
  SKETCH_KM_TAB,
  SKETCH_KM_UNDO,
  SKETCH_KM_REDO,
  SKETCH_KM_DELETE,
  SKETCH_KM_SELECT_ALL,
  SKETCH_KM_DESELECT_ALL,
  SKETCH_KM_MOVE,
  SKETCH_KM_EXTRUDE,
  SKETCH_KM_SNAP_TOGGLE,
  SKETCH_KM_GRID_TOGGLE,
  /** Shift+S: the snap panel, every category, the angle step and the grid in one place. */
  SKETCH_KM_SNAP_PANEL,
  SKETCH_KM_3D_TOGGLE,
  SKETCH_KM_DIMENSION,
  SKETCH_KM_HORIZONTAL,
  SKETCH_KM_VERTICAL,
  SKETCH_KM_PARALLEL,
  SKETCH_KM_PERPENDICULAR,
  SKETCH_KM_EQUAL,
  SKETCH_KM_TANGENT,
  SKETCH_KM_COINCIDENT,
  SKETCH_KM_MIDPOINT,
  SKETCH_KM_RATIO,
  SKETCH_KM_COLLINEAR,
  SKETCH_KM_CONCENTRIC,
  SKETCH_KM_SYMMETRIC,
  SKETCH_KM_FIX,
  SKETCH_KM_REFERENCE,
  SKETCH_KM_MIRROR,
  SKETCH_KM_ARRAY_LINEAR,
  SKETCH_KM_ARRAY_POLAR,
  SKETCH_KM_ARRAY_RECT,
  SKETCH_KM_ARRAY_DIALOG,
  SKETCH_KM_SMOOTH,
  SKETCH_KM_REFRESH_LINKS,
  SKETCH_KM_CONSTRUCTION,
  SKETCH_KM_PROJECT_EDGE,
  SKETCH_KM_FACE_EDGES,
  /** Space: the plane of the face under the cursor, view turned to it. Shift+Space keeps the view. */
  SKETCH_KM_PLANE_FACE,
  SKETCH_KM_PLANE_FACE_KEEP_VIEW,
  /** Ctrl+P: through XY, XZ and YZ, keeping what is drawn. */
  SKETCH_KM_PLANE_CYCLE,
  /** R and S rotate and scale the selection with the select tool; else they pick the rectangle
   * and select tools. */
  SKETCH_KM_ROTATE,
  SKETCH_KM_SCALE,
  /** Alt+1/2/3: pick only points, curves or regions; with Shift add or remove that kind. */
  SKETCH_KM_SELECT_POINT,
  SKETCH_KM_SELECT_CURVE,
  SKETCH_KM_SELECT_REGION,
  /** Ctrl+L: every curve joined end to end with the picked ones, as a double click does. */
  SKETCH_KM_SELECT_LINKED,
  /** Curve editing: a point into the curve under the cursor, through-point and control-point curves
   * into each other, cubic and quintic, a handle at a through point, the curvature comb, and a
   * curve between the ends of two curves. */
  SKETCH_KM_CURVE_INSERT,
  SKETCH_KM_CURVE_CONVERT,
  SKETCH_KM_CURVE_DEGREE,
  SKETCH_KM_CURVE_HANDLE,
  SKETCH_KM_CURVE_COMB,
  SKETCH_KM_BRIDGE_CURVE,
 /** The vertices, edges and faces selected on visible sheets, linked. */
  SKETCH_KM_SHEET_REFS,
 /** Where the sketch plane cuts the visible sheets, linked. */
  SKETCH_KM_SHEET_SECTION,
  /** The picks not in a pattern go into the pattern of the other picks. */
  SKETCH_KM_PATTERN_ADD,
  /** The pattern of the picks becomes plain geometry. */
  SKETCH_KM_PATTERN_DISSOLVE,
  /** Type a total sweep angle for the picked circular pattern. */
  SKETCH_KM_PATTERN_ANGLE,
  SKETCH_KM_PATTERN_ROWS,
  SKETCH_KM_PATTERN_DIRECTION,
  SKETCH_KM_PATTERN_LENGTH,
  SKETCH_KM_PATTERN_BIDIRECTIONAL,
  /** Pick every curve that can still move (Sketch › Constraints › Find Under-Constrained). */
  SKETCH_KM_SELECT_FREE,
  /** Pick the next constraint that conflicts or says something twice, and its curves. */
  SKETCH_KM_SELECT_CONFLICT,
  SKETCH_KM_ANGLE_STEP_45,
  SKETCH_KM_ANGLE_STEP_30,
  SKETCH_KM_ANGLE_STEP_15,
  SKETCH_KM_ANGLE_STEP_10,
  SKETCH_KM_ANGLE_STEP_5,
  /** Ctrl+J: the picked curves end to end; two splines that meet become one (round 4, 30.1). */
  SKETCH_KM_CURVE_JOIN,
  /** A curve or a chain joined into a loop; a closed one opened where the cursor is (30.2). */
  SKETCH_KM_CURVE_CLOSE,
  SKETCH_KM_CURVE_OPEN,
  /** Apart where the cursor is: at a join, or a curve cut there; the picks apart at every corner
   * and join (30.3). */
  SKETCH_KM_CURVE_BREAK,
  SKETCH_KM_CURVE_EXPLODE,
  /** Which way chains run and where closed ones start: reverse, seam at the cursor, match the
   * first pick, show it (30.4). */
  SKETCH_KM_CURVE_REVERSE,
  SKETCH_KM_CURVE_SEAM,
  SKETCH_KM_CURVE_MATCH_DIR,
  SKETCH_KM_CURVE_DIRECTION,
  /** Two picked curves extended or trimmed to meet; every corner of a picked chain filleted (31). */
  SKETCH_KM_CURVE_CONNECT,
  SKETCH_KM_CURVE_FILLET_CORNERS,
  /** The picked regions' outline, and the union, intersection and difference of the picked
   * closed curves, as new curves (32). */
  SKETCH_KM_CURVE_OUTLINE,
  SKETCH_KM_CURVE_UNION,
  SKETCH_KM_CURVE_INTERSECT,
  SKETCH_KM_CURVE_DIFFERENCE,
  /** Alt+M: the next drawing mode of the curve and line tools: plain, left-right, up-down,
   * four-way, half turn (33.2). The others set one mode, repeat and revolve included. */
  SKETCH_KM_DRAW_MODE,
  SKETCH_KM_DRAW_PLAIN,
  SKETCH_KM_DRAW_MIRROR_X,
  SKETCH_KM_DRAW_MIRROR_Y,
  SKETCH_KM_DRAW_FOUR,
  SKETCH_KM_DRAW_HALF_TURN,
  SKETCH_KM_DRAW_REPEAT,
  SKETCH_KM_DRAW_REVOLVE,
  /** Round 4, 35: the picked control point or through point sharp or smooth again; the picked
   * control-point curve one degree up or down (2 to 7); a line, arc, circle, ellipse or conic as a
   * control-point curve. */
  SKETCH_KM_CURVE_KINK,
  SKETCH_KM_CURVE_DEGREE_UP,
  SKETCH_KM_CURVE_DEGREE_DOWN,
  SKETCH_KM_CURVE_TO_SPLINE,
  /** Round 4, phases 36–42. */
  SKETCH_KM_OFFSET_CORNER,
  SKETCH_KM_OFFSET_BOTH,
  SKETCH_KM_OFFSET_THROUGH,
  SKETCH_KM_OFFSET_CAP,
  SKETCH_KM_OFFSET_TOL,
  SKETCH_KM_EXTEND_NATURAL,
  SKETCH_KM_EXTEND_LINE,
  SKETCH_KM_EXTEND_ARC,
  SKETCH_KM_EXTEND_SMOOTH,
  SKETCH_KM_EXTEND_LENGTH,
  SKETCH_KM_EXTEND_TO_POINT,
  SKETCH_KM_EXTEND_TO_CURVE,
  SKETCH_KM_EXTEND_DRAG,
  SKETCH_KM_BRIDGE_BULGE,
  SKETCH_KM_BRIDGE_SYM,
  SKETCH_KM_BRIDGE_JOIN,
  SKETCH_KM_MATCH_EDGE,
  SKETCH_KM_REBUILD,
  SKETCH_KM_FIT_CRV,
  SKETCH_KM_FAIR,
  SKETCH_KM_SIMPLIFY,
  SKETCH_KM_HELIX,
  SKETCH_KM_POINT_ON_FACE,
  SKETCH_KM_ISOCURVE,
  SKETCH_KM_ARRAY_CURVE,
  /** B grade, filled in (2026-11-21): 42.2 settings of the array along a curve. */
  SKETCH_KM_ARRAY_CURVE_SPACING,
  SKETCH_KM_ARRAY_CURVE_MARGIN,
  SKETCH_KM_ARRAY_CURVE_TURN,
  /** 40.2 and 40.3: helix settings, and a helix round the picked curve. */
  SKETCH_KM_HELIX_AROUND,
  SKETCH_KM_HELIX_TURNS,
  SKETCH_KM_HELIX_RADIUS,
  SKETCH_KM_HELIX_END_RADIUS,
  SKETCH_KM_HELIX_PITCH,
  SKETCH_KM_HELIX_POINTS,
  SKETCH_KM_HELIX_DIRECTION,
  /** 39.6: the picked spline rebuilt with its control points in mirror pairs. */
  SKETCH_KM_REBUILD_SYM,
  /** 36.6 and 36.7: loose offsets of splines, and curves between the two picked curves. */
  SKETCH_KM_OFFSET_LOOSE,
  SKETCH_KM_CURVE_TWEEN,
  /** 41.3 to 41.6: freehand on faces, contours, silhouette, which way an isocurve runs. */
  SKETCH_KM_DRAW_ON_FACE,
  SKETCH_KM_CONTOURS,
  SKETCH_KM_SILHOUETTE,
  SKETCH_KM_ISOCURVE_DIR,
  /** 35.4: the weight of the picked control point. */
  SKETCH_KM_CURVE_WEIGHT,
  /** C3: the plane moved, turned about a line, halfway to a face; named planes. */
  SKETCH_KM_PLANE_OFFSET,
  SKETCH_KM_PLANE_EDGE,
  SKETCH_KM_PLANE_MID,
  SKETCH_KM_PLANE_SAVE,
  SKETCH_KM_PLANE_RESTORE,
  SKETCH_KM_PLANE_DELETE,
  /** C4: snaps to control points and knots, between two points, along a curve, from a base;
   * infinite lines. */
  SKETCH_KM_SNAP_CV,
  SKETCH_KM_SNAP_BETWEEN,
  SKETCH_KM_SNAP_PERCENT,
  SKETCH_KM_SNAP_ALONG,
  SKETCH_KM_SNAP_FROM,
  SKETCH_KM_LINE_INFINITE,
  /** C5: bend, taper, skew, flow along a curve. */
  SKETCH_KM_DEFORM_BEND,
  SKETCH_KM_DEFORM_TAPER,
  SKETCH_KM_DEFORM_SKEW,
  SKETCH_KM_DEFORM_FLOW,
  /** C6: the tangent chain of the picked curve; curves lying on other curves. */
  SKETCH_KM_SELECT_TANGENT,
  SKETCH_KM_SELECT_OVERLAP,
  /** C7: deviation of two curves, self-intersection marks, curvature circle. */
  SKETCH_KM_CURVE_DEVIATION,
  SKETCH_KM_SHOW_SELF_ISECT,
  SKETCH_KM_SHOW_CURVATURE_CIRCLE,
  /** C8: the clipboard, with a base point; hidden curves and control points. */
  SKETCH_KM_CLIP_COPY,
  SKETCH_KM_CLIP_CUT,
  SKETCH_KM_CLIP_PASTE,
  SKETCH_KM_HIDE_CURVES,
  SKETCH_KM_SHOW_ALL,
  SKETCH_KM_HIDE_SWAP,
  SKETCH_KM_HIDE_CVS,
  /** Placing the sketch plane: three points, through one point, perpendicular to a curve. */
  SKETCH_KM_PLANE_3PT,
  SKETCH_KM_PLANE_THROUGH,
  SKETCH_KM_PLANE_ALONG,
  /** The selected line becomes the centerline of a center-to-center slot. */
  SKETCH_KM_SLOT_FROM_LINE,
  /** Drag a session-only construction line from the current snap. A typed number is its angle. */
  SKETCH_KM_GUIDE_LINE,
  /** Drop every temporary construction line. Esc and leaving the sketch do this too. */
  SKETCH_KM_GUIDE_CLEAR,
  /** Keep last of the commands. */
  SKETCH_KM_COMMANDS_END,
  /**
   * Plus a #SKETCH_TOOL_SELECT ... value. Above the command enums: it was 160 until C7 ran the
   * commands into it (the Select and Point tool items then had the values of two C7 commands).
   */
  SKETCH_KM_TOOL = 320,
};
static_assert(SKETCH_KM_COMMANDS_END <= SKETCH_KM_TOOL, "sketch commands run into the tool items");

/** #SketchGuide.kind */
enum {
  SKETCH_GUIDE_H = 1,
  SKETCH_GUIDE_V = 2,
  /** Through the anchor, along or across the line #SketchGuide.ent. */
  SKETCH_GUIDE_PARALLEL = 3,
  SKETCH_GUIDE_PERP = 4,
  /** Through a tracked point, horizontal or vertical. Places the point, adds no constraint. */
  SKETCH_GUIDE_TRACK_H = 5,
  SKETCH_GUIDE_TRACK_V = 6,
  /** Through the anchor at a multiple of 45 degrees, or of 15 with Shift. Places the point only. */
  SKETCH_GUIDE_ANGLE = 7,
  /** A construction line the user dragged. Session only: not an entity, not solved. */
  SKETCH_GUIDE_USER = 8,
};

/** An inference line in sketch XY: through #o along the unit direction #d. */
struct SketchGuide {
  int kind = 0;
  int ent = -1;
  float o[2] = {0.0f, 0.0f};
  float d[2] = {1.0f, 0.0f};
};

constexpr int SKETCH_TRACK_MAX = 3;

/** #SketchSession.stroke_typed */
enum {
  /** The first field at the second click: a length, a width, a radius. */
  SKETCH_TYPED_FIRST = 1 << 0,
  /** The second field at the second click: an angle, a height. */
  SKETCH_TYPED_SECOND = 1 << 1,
  /** The field at the third click: the height of a three-point rectangle, a slot's radius. */
  SKETCH_TYPED_THIRD = 1 << 2,
};

struct SketchSession {
  Object *ob = nullptr;
  /** Sheet body that was active or selected when the sketch was opened. Clicking the sketch
   * drops that selection; the extrude still joins with or cuts this body. */
  Object *host = nullptr;
  ARegion *region = nullptr;
  void *draw_view = nullptr;
  void *draw_pixel = nullptr;
  int tool = SKETCH_TOOL_LINE;
  /** #SKETCH_SHAPE_DEFAULT ... for the rectangle and the circle tool. */
  int shape = SKETCH_SHAPE_DEFAULT;
  /** First side of a three-point rectangle, made by its second click. */
  int stroke_line = -1;
  /** Entities before the click that started the shape now being drawn, for its reference sizes. */
  int stroke_ent = 0;
  bool use_3d = false;
  float hover_z = 0.0f;
  int phase = 0;
  int anchor = -1;
  int second = -1;
  int ellipse_arc_ent = -1;
  float hover[2] = {};
  bool hover_ok = false;
  int active_line = -1;
  int prev_line = -1;
  int active_circle = -1;
  int dim_mode = SKETCH_DIM_LENGTH;
  bool number_armed = false;
  NumInput num{};
  SketchSolveResult info{};
  ScrArea *area = nullptr;
  char status[512] = {};
  bool keep_status = false;
  bool dirty = false;
  int snap_kind = 0;
  int snap_ent = -1;
  int snap_ent_b = -1;
  bool trim_hot = false;
  bool trim_whole = false;
  bool trim_arc = false;
  float trim_a[2] = {};
  float trim_b[2] = {};
  float trim_center[2] = {};
  float trim_radius = 0.0f;
  float trim_a0 = 0.0f;
  float trim_sweep = 0.0f;
  float trim_z = 0.0f;
  float fillet_radius = 0.0f;
  /** Where the fillet or chamfer tool's first curve #fillet_pick_ent was clicked: that part of
   * it stays when the two are extended or trimmed to meet (31). */
  float fillet_pick[2] = {0.0f, 0.0f};
  int fillet_pick_ent = -1;
  /* -1 keeps the circle center. Any other index is a point that stays put. */
  int radius_anchor = -1;

  /* Snapping, see `editcurve_sketch_snap.inc`. */
  /** 1 X axis, 2 Y axis, for #SKETCH_SNAP_AXIS. */
  int snap_axis = 0;
  int snap_guide_num = 0;
  SketchGuide snap_guides[2];
  /** Construction lines dragged from a snap. Dropped by Esc, leaving, or the clear command. */
  Vector<SketchGuide> user_guides;
  /** Origin of the guide being dragged, in sketch XY. */
  float guide_o[2] = {};
  /** Fingerprint of linked source objects, so an open sketch reprojects when they move. */
  uint64_t link_stamp = 0;
  bool link_stamp_valid = false;
  double link_stamp_time = 0.0;
  /** Shift+Tab turns snapping off; Ctrl held does the same for one move. */
  bool snap_off = false;
  bool snap_held_off = false;
  /** Shift held while drawing a line: angle guides every 15 degrees instead of 45. */
  bool fine_angle = false;
  /** Configurable angular inference step for the current Blender session. */
  int angle_step = 45;
  /** #SNAP_CAT_END ... bits turned off in the snap menu, read from the window manager. */
  int snap_off_mask = 0;
  /** The curvature comb is drawn on the curves (Alt+K). */
  bool show_comb = false;
  /** Every chain shows which way it runs and where it starts, not only the picked ones (30.4). */
  bool show_dir = false;
  float comb_scale = 1.0f;
  float comb_density = 1.0f;
  /** The last blend curve, its two curves, which ends, and its continuity, for the next G. */
  int bridge_ent = -1;
  int bridge_src[2] = {-1, -1};
  int bridge_level = 1;
  /** The level at the start and at the end of #bridge_ent, set apart by its view chips. */
  int bridge_levels[2] = {1, 1};
  /** Round 4, phase 38: scale of the blend's end tangents, and one scale for both ends. */
  float bridge_bulge[2] = {1.0f, 1.0f};
  bool bridge_sym = false;
  /** 38.5: the blend handle being dragged (0 start, 1 end, -1 none), the end and tangent it
   * slides along, and the bulge per unit of distance; the handle under the cursor. */
  int bridge_drag = -1;
  float bridge_drag_o[2] = {};
  float bridge_drag_dir[2] = {};
  float bridge_drag_k = 0.0f;
  int hover_bridge_handle = -1;
  /** Phase 36: 0 sharp, 1 round, 2 smooth, 3 chamfer. Tolerance 0 uses the default fit. */
  int offset_corner = 0;
  float offset_tol = 0.0f;
  /** 36.6: a spline's offset moves its own control points instead of being fitted. */
  bool offset_loose = false;
  /** 41.3: freehand strokes that start on the model follow it (#free_on_face); the stroke being
   * drawn does (#free_face), with its samples in sketch space, heights included. */
  bool free_on_face = false;
  bool free_face = false;
  Vector<float3> free_pts3;
  /** 41.6: an isocurve runs along U (the typed fraction is V) instead of along V. */
  bool iso_along_u = false;
  /** What the offset tool would take: 0 nothing, 1 a closed chain, 2 a face outline, 3 one curve. */
  int offset_aim = 0;
  int offset_aim_ent = -1;
  /** Region index while the sketch is unchanged. -1 when the aim is not a face. */
  int offset_aim_region = -1;
  float offset_aim_xy[2] = {};
  /** The button is down on a preview, so the release writes it. */
  bool offset_press = false;
  /** A typed number holds the distance; the cursor only picks the side. */
  bool offset_lock = false;
  float offset_dist = 0.0f;
  float offset_side[2] = {};
  float offset_press_xy[2] = {};
  /** Interior points of faces already picked when the tool was entered. */
  Vector<float2> offset_picked;
  /** Source contour under the cursor, then the offset itself, as loops of (start, count). */
  Vector<float2> offset_hover_pts;
  Vector<int> offset_hover_span;
  Vector<float2> offset_result_pts;
  Vector<int> offset_result_span;
  /** Phase 37: 0 the curve's own extension, 1 a line, 2 an arc, 3 a smooth polynomial. */
  int extend_method = 0;
  bool extend_drag = false;
  int extend_ent = -1;
  bool extend_at_end = true;
  float extend_a[2] = {};
  float extend_b[2] = {};
  float extend_sweep = 0.0f;
  /** Phase 38: continuity asked when an end is matched to a sheet edge. */
  int match_level = 0;
  /** 42.2: spacing (0 spreads the copies over the path) and end margin of the next array along a
   * curve, and whether its copies keep the seed's turn. */
  float array_spacing = 0.0f;
  float array_margin = 0.0f;
  bool array_fixed_turn = false;
  /** 40.2: settings of the next helix; a negative end radius is the start radius. */
  float helix_r0 = 0.4f;
  float helix_r1 = -1.0f;
  float helix_pitch = 0.25f;
  int helix_turns = 3;
  int helix_per_turn = 8;
  bool helix_clockwise = false;
  /** The helix setting command whose value the next typed number is, with a helix picked. */
  int helix_edit = 0;
  /** C1: the tip of a star, or the far corner of a rounded rectangle, between its clicks. */
  float star_tip[2] = {};
  /** C2: the first two clicks of a parabola, hyperbola or catenary. */
  float c2_a[2] = {};
  float c2_b[2] = {};
  /** C4: the parameter (0 to 1) of a knot or along snap on a spline; the along snap waiting for
   * the next point (1 percent, 2 distance) and its value; the From base of the next point. */
  float snap_param = 0.0f;
  int along_mode = 0;
  float along_value = 0.0f;
  bool from_on = false;
  float from_base[2] = {};
  /** C5: the last deform, its picks by uid, and the sketch before and after it, so a number typed
   * right after redoes it with that value. */
  int deform_cmd = 0;
  Vector<int> deform_picks;
  IDProperty *deform_before = nullptr;
  IDProperty *deform_after = nullptr;
  /** C7: the deviation marks of two curves (largest from #dev_seg[0] to [1], smallest from [2] to
   * [3]); self-intersection marks; the curvature circle under the cursor. */
  bool dev_on = false;
  int dev_ents[2] = {-1, -1};
  float2 dev_seg[4];
  float dev_max = 0.0f, dev_min = 0.0f;
  bool show_self = false;
  bool show_osc = false;
  bool osc_ok = false;
  float osc_at[2] = {}, osc_center[2] = {};
  float osc_radius = 0.0f;
  /** C8: inner control points of control-point splines are not drawn or picked. */
  bool hide_cvs = false;
  /** 42.2: 1 spacing, 2 margin of the picked array along a curve, for the next typed number. */
  int array_edit = 0;
  /** 35.4: the control point whose weight the next typed number is, or -1. */
  int weight_edit = -1;
  /** Last cursor pixel, so a menu command can pick what is under it. */
  int cursor_mval[2] = {-1, -1};
  /** The bridge chip under the cursor, 0 or 1, or -1. */
  int hover_bridge_chip = -1;
  /** The chip of the picked pattern is under the cursor. */
  bool hover_pattern_chip = false;
  /** The plane chip (top left, #session_draw_plane_chip) is under the cursor, and the list of
   * planes is open; #plane_chip_mval is where the cursor was, for the entry under it. */
  bool hover_plane_chip = false;
  /** A sketch on a sheet face, left alone for a moment: the Press chip beside it. */
  bool imprint_chip_on = false;
  bool hover_imprint_chip = false;
  /** The chip stays hidden after a press, until the drawing changes. */
  bool imprint_suppressed = false;
  bool imprint_fp_valid = false;
  unsigned int imprint_fp = 0;
  unsigned int imprint_done_fp = 0;
  double imprint_idle_at = 0.0;
  wmTimer *imprint_timer = nullptr;
  float imprint_chip_px[2] = {};
  bool plane_menu_open = false;
  /** The face entry of the plane chip was picked: the next click on the view puts the sketch on
   * that face (the click on the chip is not a face pick). */
  bool plane_pick_face = false;
  int plane_chip_mval[2] = {0, 0};
  /**
   * The face the cursor is on while the plane can still be given one: a ghost frame shows where
 * the sketch would go. #plane_hover_ok
   * is false when nothing is under it or the sketch cannot go there, which #plane_hover_refused
   * tells apart. #plane_hover_basis is in the sketch object's local space.
   */
  bool plane_hover_ok = false;
  bool plane_hover_refused = false;
  float plane_hover_basis[4][4] = {};
  /** The cursor pixel the ghost was last worked out for, so a move within a few pixels reuses it. */
  int plane_hover_mval[2] = {-1, -1};
  const Object *plane_hover_ob = nullptr;
  int plane_hover_face = 0;
  /** #SKETCH_PHASE_PLANE. The command, the candidate basis (object-local), and the picks so far. */
  int plane_edit_cmd = 0;
  float plane_edit_basis[4][4] = {};
  bool plane_edit_ok = false;
  bool plane_edit_refused = false;
  bool plane_edit_typed = false;
  float plane_edit_value = 0.0f;
  int plane_edit_ent = -1;
  bool plane_edit_t_ok = false;
  int plane_edit_pts[3] = {-1, -1, -1};
  float plane_edit_co[3][3] = {};
  int plane_edit_n = 0;
  float plane_edit_face[2][4][4] = {};
  int plane_edit_faces = 0;
  char plane_edit_tag[96] = {};
  float plane_edit_mark[3] = {};
  bool plane_edit_mark_ok = false;
  /** Named planes drawn in the chip menu, filled when the menu is drawn or hit-tested. */
  int plane_menu_named[32] = {};
  char plane_menu_label[32][48] = {};
  int plane_menu_named_num = 0;
  bool plane_menu_has_delete = false;
  /** The named plane last clicked in the chip, and when, so a second click turns the view. */
  int plane_named_click = -1;
  double plane_named_time = 0.0;
  bool grid_on = false;
  /** Grid spacing in sketch units, from the zoom at the last move. */
  float grid_step = 0.0f;
  /** Points the cursor snapped to, newest last. Horizontal and vertical guides go through them. */
  int track_num = 0;
  float track[SKETCH_TRACK_MAX][2] = {};
  /** World position of an outside snap before it is projected onto the sketch plane. */
  float ext_world[3] = {0.0f, 0.0f, 0.0f};
  /** The object of an outside snap and its mesh vertex, so the reference point it makes is
   * linked and follows the model. */
  const Object *ext_ob = nullptr;
  int ext_vert = -1;
  /** Vertex count of the evaluated mesh when #ext_vert numbers its vertices, else 0. */
  int ext_vcount = 0;
  /** World polyline of the outside edge or face outline the snap is on, for the highlight. */
  Vector<float3> ext_outline;
  void *snap_context = nullptr;
  /** The sheet face whose outline is in #ext_cache, so a move over the same face reuses it. */
  const Object *ext_cache_ob = nullptr;
  int ext_cache_face = 0;
  Vector<SheetOutlineLoop> ext_cache;
  Vector<SheetOutlineLoop> ext_adj_cache;

  /* Undo inside the session, see `editcurve_sketch_ux.inc`. */
  /** Copies of the stored sketch group, oldest first. The last entry is the state before #base. */
  Vector<IDProperty *> undo;
  Vector<IDProperty *> redo;
  /** The stored sketch after the last finished step. An open stroke is compared against it. */
  IDProperty *base = nullptr;
  /**
   * The stored sketch as the session found it, kept even when #undo drops its oldest state, for
   * #ED_curve_sketch_session_end_listen.
   */
  IDProperty *start = nullptr;
  /** A click finished a step while the tool stays in its stroke, as a line chain does. */
  bool step_done = false;
  /** Entities picked with the select tool, A or Shift+click. */
  Vector<int> sel;
  /** Entity under the cursor with the select tool, drawn highlighted. */
  int hover_ent = -1;
  /** The cursor after snapping and before typed lengths or angles replace it. */
  float cursor_xy[2] = {0.0f, 0.0f};
  /** A typed sketch-plane coordinate, kept separate from NumInput's length and angle fields. */
  bool coord_input = false;
  char coord_text[64] = {};
  /** Snap distance in sketch units at the last move over the view, for commands from the menu. */
  float last_tol = 0.05f;
  /** The last mirror or pattern, so a number typed right after it changes the count. */
  /** Points the spline tool placed so far in this stroke. */
  Vector<int> spline_pts;
  /** The line picked as the mirror line or the step, or the point or circle picked as the center,
   * when the drawing mode was set (by uid); 0 for the sketch's axes and origin. */
  int draw_ref_uid = 0;
  /** A repeat or revolve mode was just set: a number typed now is its count. */
  bool draw_count_armed = false;
  /** The line tool in a drawing mode: the points the chain went through and their images
   * (#draw_src.size() times the image count), and the axes, center or step line it made, with the
   * mode they were made for last. */
  Vector<int> draw_src;
  Vector<int> draw_img;
  int draw_line_refs[4] = {-1, -1, -1, -1};
  /** The sketch after the last count typed for a repeated or revolved curve, and that curve. */
  IDProperty *draw_after = nullptr;
  int draw_recount_uid = 0;
  /** The freehand stroke on the sketch plane, the end point it started on (or -1), and its lift. */
  Vector<float2> free_pts;
  int free_first = -1;
  float free_z = 0.0f;
  /** The curve tool goes on from an end of this open curve (35.1), at its start or its end; -1 when the
   * stroke is a new curve. */
  int reenter_ent = -1;
  /** Its uid, so a command run in the middle of the stroke that renumbers curves cannot point it at
   * another one. */
  int reenter_uid = 0;
  bool reenter_start = false;
  /** Where the curves of a three-tangent circle were clicked. */
  float tan_click[2][2] = {};
  int pattern_cmd = 0;
  Vector<int> pattern_picks;
  IDProperty *pattern_after = nullptr;
  bool pattern_angle_edit = false;
  bool pattern_rows_edit = false;
  bool pattern_direction_edit = false;
  bool pattern_length_edit = false;
  int pattern_angle_index = -1;
  float pattern_angle_before = 0.0f;
  float pattern_parameter_before = 0.0f;
  float pattern_direction_before = 0.0f;
  int pattern_options_before = 0;
  /** Number of typed fields the open stroke takes: length and angle, radius, width and height. */
  int live_fields = 0;
  /**
   * Which sizes of the open stroke were typed (#SKETCH_TYPED_FIRST ...): only those become
 * dimensions when it is placed.
   */
  int stroke_typed = 0;
  /** The select tool started the move with a press: the release ends it, not another click. */
  bool move_by_drag = false;
  /** G: the points being moved, where they started, and where the cursor started. */
  Vector<int> move_pts;
  Vector<float2> move_orig;
  float move_start[2] = {0.0f, 0.0f};
  /** A circle dragged by its rim: the drag sizes it about its center instead of moving it. */
  int move_rim = -1;
  /** The last drag step could not move what it held: its note says why and stays after the release. */
  bool drag_blocked = false;
  /** A point under the button has moved past the click distance: it follows the cursor now. */
  bool drag_started = false;
  /** The last active workspace tool, so picking a sketch tool in the toolbar switches tools. */
  char tool_idname[64] = {};
  /** Filled by #BKE_sketch_measure_freedom. Not written into the sketch. */
  Vector<char> point_free;
  Vector<char> entity_free;
  /** Constraint whose distance, angle or ratio the next typed number changes. */
  int active_cons = -1;
  /**
   * The constraints a typed value could not get past (#session_edit_dimension put the value back):
   * drawn red until the next click or value.
   */
  Vector<int> blocked_cons;
  /** Why #blocked_cons are red: stays in the status line in place of the hint while they are. */
  char blocked_note[256] = "";
  /**
   * The line a length is being typed for and the way it ran before the first key: a negative
   * length turns it against that way, however many keys are typed.
   */
  int len_dir_line = -1;
  float2 len_dir = float2(0.0f);
  /** The dimension whose value box is open (a click on its label opens it), -1 when none. */
  int edit_cons = -1;
  /** Named dimension expression typed into the open value box. */
  bool expression_mode = false;
  char expression_text[64] = {};
  int expression_cursor = 0;
  /** The cursor is on the delete button of #hover_cons: a click deletes that constraint. */
  bool hover_close = false;
  /** D pressed again on this arc or ellipse steps to its next size (#dim_cycle). */
  int dim_cycle_ent = -1;
  int dim_cycle = 0;
  /** The dimension the last D on #dim_cycle_ent added, replaced by the next one. */
  int dim_cycle_added = -1;
  /** The line the last D was pressed on: D again on it, with nothing typed or clicked between, goes on to the next measure. */
  int dim_line_cycle = -1;
  /** The two-line angle sector chosen by the cursor for the next typed dimension. */
  int dim_angle_entity_a = -1;
  int dim_angle_entity_b = -1;
  int dim_angle_sector_flags = 0;
  /** The constraint #SKETCH_KM_SELECT_CONFLICT picked last: the next one goes on from there. */
  int conflict_cycle = -1;
  /** The sketch when that box opened: Esc puts it back. */
  IDProperty *edit_base = nullptr;
  /** Screen rectangle of #SKETCH_PHASE_BOX, and the sketch point where it started. */
  int box_a[2] = {};
  int box_b[2] = {};
  float box_xy[2] = {};
  bool box_extend = false;
  int box_region = -1;
  /** The operator running this session, so a plane picked from the menu can end it. */
  wmOperator *op = nullptr;
  /** Constraint mark under the cursor with the select tool. */
  int hover_cons = -1;

  /* G, R and S on the selection, see `editcurve_sketch_xform.inc`. */
  int xf_mode = 0;
  /** 1 along the sketch X axis, 2 along Y. */
  int xf_axis = 0;
  /** Started by pressing on the gizmo: the release ends it. */
  bool xf_drag = false;
  bool xf_from_gizmo = false;
  /** The gizmo part that started it, drawn highlighted. */
  int xf_part = 0;
  /** The last update could not solve and stayed where it last did. */
  bool xf_blocked = false;
  float xf_pivot[2] = {};
  float xf_start[2] = {};
  float xf_last[2] = {};
  float xf_move[2] = {};
  float xf_angle = 0.0f;
  /** Turned so far by the cursor, unwrapped past half a circle. */
  float xf_angle_raw = 0.0f;
  float xf_scale = 1.0f;
  /** The entities and points it moves, where the points were, and radius, ry and rotation. */
  Vector<int> xf_ents;
  Vector<int> xf_pts;
  Vector<float2> xf_orig;
  Vector<float3> xf_shape;
  /** Sizes that scale and axis angles that turn with it, and their values at the start. */
  Vector<int> xf_cons;
  Vector<float> xf_cons_orig;
  /** Horizontal, vertical and axis angle constraints of turned lines: index and flag. */
  Vector<int2> xf_orient;
  Vector<float2> xf_picks;
  /** Gizmo part under the cursor. */
  int gizmo_hot = 0;
};

static int session_angle_step_get(const wmWindowManager *wm)
{
  IDProperty *props = (wm != nullptr) ? IDP_GetProperties(const_cast<ID *>(&wm->id)) : nullptr;
  const IDProperty *stored = props ? IDP_GetPropertyFromGroup(props, "sketch_angle_step") : nullptr;
  if (stored == nullptr || stored->type != IDP_INT ||
      !ELEM(IDP_int_get(stored), 45, 30, 15, 10, 5))
  {
    return 45;
  }
  return IDP_int_get(stored);
}

static void session_angle_step_set(bContext *C, SketchSession *session, const int step)
{
  session->angle_step = step;
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  IDProperty *props = IDP_EnsureProperties(&wm->id);
  IDProperty *stored = IDP_GetPropertyFromGroup(props, "sketch_angle_step");
  if (stored == nullptr || stored->type != IDP_INT) {
    if (stored != nullptr) {
      IDP_FreeFromGroup(props, stored);
    }
    stored = bke::idprop::create("sketch_angle_step", step).release();
    IDP_AddToGroup(props, stored);
  }
  else {
    IDP_int_set(stored, step);
  }
}

/** Set the tool from an operator, toolbar or key value, which may name a way of drawing. */
static void session_set_tool(SketchSession *session, int value)
{
  switch (value) {
    case SKETCH_TOOL_RECT_CENTER:
      session->tool = SKETCH_TOOL_RECT;
      session->shape = SKETCH_SHAPE_CENTER_OR_2POINT;
      break;
    case SKETCH_TOOL_RECT_3POINT:
      session->tool = SKETCH_TOOL_RECT;
      session->shape = SKETCH_SHAPE_3POINT;
      break;
    case SKETCH_TOOL_RECT_CENTER_3POINT:
      session->tool = SKETCH_TOOL_RECT;
      session->shape = SKETCH_SHAPE_CENTER_3POINT;
      break;
    case SKETCH_TOOL_PARALLELOGRAM:
      session->tool = SKETCH_TOOL_RECT;
      session->shape = SKETCH_SHAPE_PARALLELOGRAM;
      break;
    case SKETCH_TOOL_ELLIPSE_ARC:
      session->tool = SKETCH_TOOL_ELLIPSE;
      session->shape = SKETCH_SHAPE_ELLIPSE_ARC;
      break;
    case SKETCH_TOOL_ELLIPSE_CORNER:
      session->tool = SKETCH_TOOL_ELLIPSE;
      session->shape = SKETCH_SHAPE_ELLIPSE_CORNER;
      break;
    case SKETCH_TOOL_SLOT_OVERALL:
      session->tool = SKETCH_TOOL_SLOT;
      session->shape = SKETCH_SHAPE_SLOT_OVERALL;
      break;
    case SKETCH_TOOL_SLOT_CENTERED:
      session->tool = SKETCH_TOOL_SLOT;
      session->shape = SKETCH_SHAPE_SLOT_CENTERED;
      break;
    case SKETCH_TOOL_SLOT_ARC3:
      session->tool = SKETCH_TOOL_SLOT;
      session->shape = SKETCH_SHAPE_SLOT_ARC3;
      break;
    case SKETCH_TOOL_SLOT_CENTER_ARC:
      session->tool = SKETCH_TOOL_SLOT;
      session->shape = SKETCH_SHAPE_SLOT_CENTER_ARC;
      break;
    case SKETCH_TOOL_CIRCLE_2POINT:
      session->tool = SKETCH_TOOL_CIRCLE;
      session->shape = SKETCH_SHAPE_CENTER_OR_2POINT;
      break;
    case SKETCH_TOOL_CIRCLE_RADIUS:
      session->tool = SKETCH_TOOL_CIRCLE;
      session->shape = SKETCH_SHAPE_CIRCLE_RADIUS;
      break;
    case SKETCH_TOOL_CIRCLE_3POINT:
      session->tool = SKETCH_TOOL_CIRCLE;
      session->shape = SKETCH_SHAPE_3POINT;
      break;
    case SKETCH_TOOL_CIRCLE_TAN3:
      session->tool = SKETCH_TOOL_TCIRCLE;
      session->shape = SKETCH_SHAPE_3POINT;
      break;
    case SKETCH_TOOL_POLYGON_OUT:
      session->tool = SKETCH_TOOL_POLYGON;
      session->shape = SKETCH_SHAPE_CENTER_OR_2POINT;
      break;
    case SKETCH_TOOL_SPLINE_CV:
      session->tool = SKETCH_TOOL_SPLINE;
      session->shape = SKETCH_SHAPE_CENTER_OR_2POINT;
      break;
    case SKETCH_TOOL_POLYGON_EDGE:
      session->tool = SKETCH_TOOL_POLYGON;
      session->shape = SKETCH_SHAPE_EDGE;
      break;
    case SKETCH_TOOL_STAR:
      session->tool = SKETCH_TOOL_POLYGON;
      session->shape = SKETCH_SHAPE_STAR;
      break;
    case SKETCH_TOOL_RECT_ROUNDED:
      session->tool = SKETCH_TOOL_RECT;
      session->shape = SKETCH_SHAPE_ROUNDED;
      break;
    case SKETCH_TOOL_PARABOLA:
      session->tool = SKETCH_TOOL_CONIC;
      session->shape = SKETCH_SHAPE_PARABOLA;
      break;
    case SKETCH_TOOL_HYPERBOLA:
      session->tool = SKETCH_TOOL_CONIC;
      session->shape = SKETCH_SHAPE_HYPERBOLA;
      break;
    case SKETCH_TOOL_CATENARY:
      session->tool = SKETCH_TOOL_CONIC;
      session->shape = SKETCH_SHAPE_CATENARY;
      break;
    case SKETCH_TOOL_ARC_SER:
      session->tool = SKETCH_TOOL_ARC;
      session->shape = SKETCH_SHAPE_ARC_SER;
      break;
    default:
      session->tool = value;
      session->shape = SKETCH_SHAPE_DEFAULT;
      break;
  }
}

/** The operator value of the tool and its way of drawing, the inverse of #session_set_tool. */
static int session_tool_value(const SketchSession *session)
{
  if (session->tool == SKETCH_TOOL_RECT) {
    return session->shape == SKETCH_SHAPE_CENTER_OR_2POINT ? SKETCH_TOOL_RECT_CENTER :
           session->shape == SKETCH_SHAPE_3POINT           ? SKETCH_TOOL_RECT_3POINT :
           session->shape == SKETCH_SHAPE_CENTER_3POINT    ? SKETCH_TOOL_RECT_CENTER_3POINT :
           session->shape == SKETCH_SHAPE_PARALLELOGRAM    ? SKETCH_TOOL_PARALLELOGRAM :
           session->shape == SKETCH_SHAPE_ROUNDED          ? SKETCH_TOOL_RECT_ROUNDED :
                                                             SKETCH_TOOL_RECT;
  }
  if (session->tool == SKETCH_TOOL_POLYGON && session->shape == SKETCH_SHAPE_EDGE) {
    return SKETCH_TOOL_POLYGON_EDGE;
  }
  if (session->tool == SKETCH_TOOL_POLYGON && session->shape == SKETCH_SHAPE_STAR) {
    return SKETCH_TOOL_STAR;
  }
  if (session->tool == SKETCH_TOOL_CONIC) {
    return session->shape == SKETCH_SHAPE_PARABOLA  ? SKETCH_TOOL_PARABOLA :
           session->shape == SKETCH_SHAPE_HYPERBOLA ? SKETCH_TOOL_HYPERBOLA :
           session->shape == SKETCH_SHAPE_CATENARY  ? SKETCH_TOOL_CATENARY :
                                                      SKETCH_TOOL_CONIC;
  }
  if (session->tool == SKETCH_TOOL_ELLIPSE && session->shape == SKETCH_SHAPE_ELLIPSE_ARC) {
    return SKETCH_TOOL_ELLIPSE_ARC;
  }
  if (session->tool == SKETCH_TOOL_ELLIPSE && session->shape == SKETCH_SHAPE_ELLIPSE_CORNER) {
    return SKETCH_TOOL_ELLIPSE_CORNER;
  }
  if (session->tool == SKETCH_TOOL_SLOT && session->shape == SKETCH_SHAPE_SLOT_OVERALL) {
    return SKETCH_TOOL_SLOT_OVERALL;
  }
  if (session->tool == SKETCH_TOOL_SLOT && session->shape == SKETCH_SHAPE_SLOT_CENTERED) {
    return SKETCH_TOOL_SLOT_CENTERED;
  }
  if (session->tool == SKETCH_TOOL_SLOT && session->shape == SKETCH_SHAPE_SLOT_ARC3) {
    return SKETCH_TOOL_SLOT_ARC3;
  }
  if (session->tool == SKETCH_TOOL_SLOT && session->shape == SKETCH_SHAPE_SLOT_CENTER_ARC) {
    return SKETCH_TOOL_SLOT_CENTER_ARC;
  }
  if (session->tool == SKETCH_TOOL_CIRCLE) {
    return session->shape == SKETCH_SHAPE_CENTER_OR_2POINT ? SKETCH_TOOL_CIRCLE_2POINT :
           session->shape == SKETCH_SHAPE_3POINT           ? SKETCH_TOOL_CIRCLE_3POINT :
           session->shape == SKETCH_SHAPE_CIRCLE_RADIUS    ? SKETCH_TOOL_CIRCLE_RADIUS :
                                                             SKETCH_TOOL_CIRCLE;
  }
  if (session->tool == SKETCH_TOOL_ARC && session->shape == SKETCH_SHAPE_ARC_SER) {
    return SKETCH_TOOL_ARC_SER;
  }
  if (session->tool == SKETCH_TOOL_TCIRCLE && session->shape == SKETCH_SHAPE_3POINT) {
    return SKETCH_TOOL_CIRCLE_TAN3;
  }
  if (session->tool == SKETCH_TOOL_POLYGON && session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
    return SKETCH_TOOL_POLYGON_OUT;
  }
  if (session->tool == SKETCH_TOOL_SPLINE && session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
    return SKETCH_TOOL_SPLINE_CV;
  }
  return session->tool;
}

static bool session_is_rect3(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_RECT && session->shape == SKETCH_SHAPE_3POINT;
}

static bool session_is_rect_center3(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_RECT && session->shape == SKETCH_SHAPE_CENTER_3POINT;
}

static bool session_is_arc_ser(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_ARC && session->shape == SKETCH_SHAPE_ARC_SER;
}

static bool session_is_circle_radius(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_CIRCLE && session->shape == SKETCH_SHAPE_CIRCLE_RADIUS;
}

static bool session_is_ellipse_corner(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_ELLIPSE && session->shape == SKETCH_SHAPE_ELLIPSE_CORNER;
}

static bool session_is_parallelogram(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_RECT && session->shape == SKETCH_SHAPE_PARALLELOGRAM;
}

static bool session_is_ellipse_arc(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_ELLIPSE && session->shape == SKETCH_SHAPE_ELLIPSE_ARC;
}

static bool session_is_slot_arc(const SketchSession *session)
{
  return session->tool == SKETCH_TOOL_SLOT &&
         ELEM(session->shape, SKETCH_SHAPE_SLOT_ARC3, SKETCH_SHAPE_SLOT_CENTER_ARC);
}

/* In `editcurve_sketch_ux.inc`. */
static bool session_live_like_line(const SketchSession *session);
static void session_coord_reset(SketchSession *session);

static Sketch *session_sketch(Object *ob)
{
  const char *err = nullptr;
  Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(ob->data), &err);
  if (sk != nullptr) {
    return sk;
  }
  sk = BKE_sketch_new();
  float mat[4][4];
  BKE_object_to_mat4(ob, mat);
  copy_m4_m4(sk->basis, mat);
  return sk;
}

/** `Sketch.basis` is object-local. World placement is the object matrix times that basis. */
static void session_sketch_world_matrix(const Object *ob, const Sketch *sk, float r_mat[4][4])
{
  float basis[4][4];
  if (sk != nullptr) {
    copy_m4_m4(basis, sk->basis);
  }
  else {
    unit_m4(basis);
  }
  if (ob == nullptr) {
    copy_m4_m4(r_mat, basis);
    return;
  }
  mul_m4_m4m4(r_mat, ob->object_to_world().ptr(), basis);
}

static void session_plane(const Sketch *sk, float plane[4])
{
  float placed[4][4];
  session_sketch_world_matrix((session_live != nullptr) ? session_live->ob : nullptr, sk, placed);
  float normal[3] = {placed[2][0], placed[2][1], placed[2][2]};
  float origin[3] = {placed[3][0], placed[3][1], placed[3][2]};
  if (normalize_v3(normal) < 1.0e-8f) {
    normal[0] = normal[1] = 0.0f;
    normal[2] = 1.0f;
  }
  plane_from_point_normal_v3(plane, origin, normal);
}

static bool session_to_xy(const Sketch *sk, const float world[3], float xy[2])
{
  float placed[4][4], inv[4][4];
  float p[3];
  session_sketch_world_matrix((session_live != nullptr) ? session_live->ob : nullptr, sk, placed);
  if (invert_m4_m4(inv, placed) == false) {
    return false;
  }
  copy_v3_v3(p, world);
  mul_m4_v3(inv, p);
  xy[0] = p[0];
  xy[1] = p[1];
  return true;
}

static void session_local_to_world(const Sketch *sk, float x, float y, float z, float out[3])
{
  session_basis_point(sk, x, y, z, out);
  /* The curve object stores the same basis-space points and the viewport multiplies by the
   * object. The overlay has to do that too, or a moved, rotated or parented sketch draws
   * somewhere else than the curve left behind when the session ends. */
  if (session_live != nullptr && session_live->ob != nullptr) {
    mul_m4_v3(session_live->ob->object_to_world().ptr(), out);
  }
}

static float session_point_local_z(const SketchPoint &p)
{
  if ((p.flag & SKETCH_POINT_3D) == 0) {
    return 0.0f;
  }
  float z = 0.0f;
  memcpy(&z, &p._pad, sizeof(z));
  return z;
}

static bool session_object_alive(const bContext *C, const Object *ob)
{
  if (C == nullptr || ob == nullptr) {
    return false;
  }
  Main *bmain = CTX_data_main(C);
  if (bmain == nullptr) {
    return false;
  }
  for (Object *iter = static_cast<Object *>(bmain->objects.first_); iter != nullptr;
       iter = reinterpret_cast<Object *>(iter->id.next))
  {
    if (iter != ob) {
      continue;
    }
    return ob->type == OB_CURVES_LEGACY && ob->data != nullptr;
  }
  return false;
}

static bool session_constraint_is_value(int type);

static void session_ensure_dimension_names(Sketch *sk)
{
  if (sk == nullptr || sk->constraints_num <= 0) {
    return;
  }
  if (sk->names == nullptr) {
    sk->names = MEM_calloc_arrayN<char>(size_t(sk->constraints_num) * 64, __func__);
  }
  auto used_before = [&](const int index, const char *candidate) {
    for (int i = 0; i < index; i++) {
      if (session_constraint_is_value(sk->constraints[i].type) &&
          STREQ(sk->names + size_t(i) * 64, candidate))
      {
        return true;
      }
    }
    return false;
  };
  for (int i = 0; i < sk->constraints_num; i++) {
    if (!session_constraint_is_value(sk->constraints[i].type)) {
      continue;
    }
    char *name = sk->names + size_t(i) * 64;
    if (name[0] != '\0' && !used_before(i, name)) {
      continue;
    }
    char candidate[64];
    int suffix = 1;
    do {
      if (suffix == 1) {
        SNPRINTF(candidate, "d%d", i + 1);
      }
      else {
        SNPRINTF(candidate, "d%d_%d", i + 1, suffix);
      }
      suffix++;
    } while (used_before(i, candidate));
    BLI_strncpy(name, candidate, 64);
  }
}

static bool session_idx_ok(const Sketch *sk, int index)
{
  return sk != nullptr && sk->points != nullptr && index >= 0 && index < sk->points_num;
}

static void session_store(bContext *C, SketchSession *session, const Sketch *sk)
{
  if (session == nullptr || sk == nullptr || !session_object_alive(C, session->ob)) {
    return;
  }
  BKE_sketch_write_id(static_cast<ID *>(session->ob->data), sk);
  DEG_id_tag_update(static_cast<ID *>(session->ob->data), ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, session->ob->data);
}

static bool session_point_world(const Sketch *sk, int index, float out[3])
{
  if (sk == nullptr || sk->points == nullptr || index < 0 || index >= sk->points_num) {
    return false;
  }
  const SketchPoint &p = sk->points[index];
  session_local_to_world(sk, p.co[0], p.co[1], session_point_local_z(p), out);
  return true;
}

/** The order a sketch spline is written with, as #BKE_sketch_append_nurbs reads it. */
static int session_spline_order(const SketchEntity &e)
{
  return std::clamp(e._pad >= 2 ? e._pad : 4, 2, std::max(e.p1, 2));
}

static bool session_spline_ok(const Sketch *sk, const SketchEntity &e)
{
  if (e.type != SKETCH_ENT_SPLINE || e.p1 < 2 || e.p1 > 64 || e.p0 < 0 || sk->extra_pts == nullptr ||
      e.p0 + e.p1 > sk->extra_pts_num)
  {
    return false;
  }
  for (int k = 0; k < e.p1; k++) {
    const int p = sk->extra_pts[e.p0 + k];
    if (p < 0 || p >= sk->points_num) {
      return false;
    }
  }
  return true;
}

/** The point of spline \a e at \a t in [0, 1], the way the result curve has it. */
static void session_spline_eval(const Sketch *sk, const SketchEntity &e, float t, float r_co[2])
{
  double basis[64];
  r_co[0] = r_co[1] = 0.0f;
  if (!BKE_sketch_spline_basis_at(sk, e, double(t), basis, nullptr)) {
    return;
  }
  for (int k = 0; k < e.p1; k++) {
    const float *c = sk->points[sk->extra_pts[e.p0 + k]].co;
    r_co[0] += float(basis[k]) * c[0];
    r_co[1] += float(basis[k]) * c[1];
  }
}

/**
 * A control point of a through-point spline that is neither an end nor a handle: the curve
 * places it, so it is not drawn, picked or dragged.
 */
static bool session_point_is_inner_control(const Sketch *sk, int point)
{
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (!(e.flag & SKETCH_ENT_FIT) || !session_spline_ok(sk, e)) {
      continue;
    }
    /* A closed curve through points has no handles: every control is placed by the curve. */
    const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
    for (int k = closed ? 0 : 2; k < (closed ? e.p1 : e.p1 - 2); k++) {
      if (sk->extra_pts[e.p0 + k] == point) {
        return true;
      }
    }
  }
  return false;
}

/**
 * Points that are not drawn or picked (round 4, C8): every curve they belong to is hidden, or,
 * with \a hide_cvs, they are inner control points of control-point splines and of nothing else.
 */
static Vector<bool> session_points_hidden(const Sketch *sk, const bool hide_cvs)
{
  Vector<bool> hidden(sk->points_num, false);
  bool any = hide_cvs;
  for (int i = 0; i < sk->entities_num && !any; i++) {
    any = (sk->entities[i].flag & SKETCH_ENT_HIDDEN) != 0;
  }
  if (!any) {
    return hidden;
  }
  Vector<int8_t> used(sk->points_num, 0), shown(sk->points_num, 0);
  auto mark = [&](int p, bool show) {
    if (p >= 0 && p < sk->points_num) {
      used[p] = 1;
      shown[p] |= show ? 1 : 0;
    }
  };
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.flag & SKETCH_ENT_REFERENCE) {
      continue;
    }
    const bool show = !(e.flag & SKETCH_ENT_HIDDEN);
    if (e.type != SKETCH_ENT_SPLINE) {
      mark(e.p0, show);
      mark(e.p1, show);
      mark(e.p2, show);
      continue;
    }
    if (!session_spline_ok(sk, e)) {
      continue;
    }
    const bool closed = (e.flag & SKETCH_ENT_CYCLIC) != 0;
    for (int k = 0; k < e.p1; k++) {
      const bool inner = closed || (k > 0 && k < e.p1 - 1);
      mark(sk->extra_pts[e.p0 + k], show && !(hide_cvs && inner && !(e.flag & SKETCH_ENT_FIT)));
    }
  }
  for (int p = 0; p < sk->points_num; p++) {
    hidden[p] = used[p] && !shown[p];
  }
  return hidden;
}

/**
 * The curve of entity \a ent for the shared evaluator and intersector: lines, circles, arcs,
 * ellipses, elliptical arcs, conics and splines. False for points and reference geometry.
 */
static bool session_curve(const Sketch *sk, int ent, SketchCurve &r_curve)
{
  if (ent < 0 || ent >= sk->entities_num || (sk->entities[ent].flag & SKETCH_ENT_REFERENCE)) {
    return false;
  }
  return BKE_sketch_curve_build(sk, ent, r_curve);
}

static float2 session_f2(const double2 &p)
{
  return float2(float(p.x), float(p.y));
}

/** The parameter halfway along the drawn span by length. */
static double session_curve_mid_param(const SketchCurve &c)
{
  if (ELEM(c.type, SKETCH_CURVE_LINE, SKETCH_CURVE_CIRCLE)) {
    return c.at_frac(0.5);
  }
  Vector<double2> pts;
  Vector<double> ts;
  BKE_sketch_curve_sample(c, c.length * 1.0e-4, pts, &ts);
  double total = 0.0;
  for (int i = 1; i < pts.size(); i++) {
    total += math::distance(pts[i - 1], pts[i]);
  }
  double run = 0.0;
  for (int i = 1; i < pts.size(); i++) {
    const double l = math::distance(pts[i - 1], pts[i]);
    if (run + l >= 0.5 * total && l > 0.0) {
      return ts[i - 1] + (ts[i] - ts[i - 1]) * (0.5 * total - run) / l;
    }
    run += l;
  }
  return c.at_frac(0.5);
}

/** The typed rho of the conic tool, 0.5 (a parabola) when nothing is typed. */
static float session_conic_rho(const SketchSession *session)
{
  if (hasNumInput(&session->num)) {
    return std::clamp(float(session->num.val[0]), 0.01f, 0.99f);
  }
  return 0.5f;
}

/** The middle weight of a rational quadratic conic of \a rho: w = rho / (1 - rho). */
static float session_conic_weight(float rho)
{
  return rho / (1.0f - rho);
}

/** The rotation of an ellipse's major axis, stored as float bits in #SketchEntity._pad. */
static float session_ellipse_rot(const SketchEntity &e)
{
  float rot = 0.0f;
  memcpy(&rot, &e._pad, sizeof(rot));
  return std::isfinite(rot) ? rot : 0.0f;
}

static void session_ellipse_set_rot(SketchEntity &e, float rot)
{
  memcpy(&e._pad, &rot, sizeof(rot));
}

/** The point of an ellipse at parameter \a t: rx along the rotated major axis, ry across it. */
static void session_ellipse_at(const float c[2], float rx, float ry, float rot, float t, float r_co[2])
{
  const float x = std::cos(t) * rx;
  const float y = std::sin(t) * ry;
  r_co[0] = c[0] + x * std::cos(rot) - y * std::sin(rot);
  r_co[1] = c[1] + x * std::sin(rot) + y * std::cos(rot);
}

static float session_wrap_tau(float a);

static float session_ellipse_param(const float c[2], float rx, float ry, float rot, const float xy[2])
{
  const float dx = xy[0] - c[0];
  const float dy = xy[1] - c[1];
  const float x = (dx * std::cos(rot) + dy * std::sin(rot)) / std::max(rx, 1.0e-8f);
  const float y = (-dx * std::sin(rot) + dy * std::cos(rot)) / std::max(ry, 1.0e-8f);
  return session_wrap_tau(std::atan2(y, x));
}

static float session_wrap_tau(float a)
{
  constexpr float tau = 6.2831853f;
  while (a < 0.0f) {
    a += tau;
  }
  while (a >= tau) {
    a -= tau;
  }
  return a;
}

static bool session_angle_on_arc(const Sketch *sk, const SketchEntity &e, float ang)
{
  if (e.p1 < 0 || e.p2 < 0) {
    return true;
  }
  const float a0 = std::atan2(sk->points[e.p1].co[1] - sk->points[e.p0].co[1],
                              sk->points[e.p1].co[0] - sk->points[e.p0].co[0]);
  float rel = ang - a0;
  constexpr float tau = 6.2831853f;
  if (e.sweep >= 0.0f) {
    while (rel < -1.0e-4f) {
      rel += tau;
    }
    while (rel >= tau) {
      rel -= tau;
    }
    return rel <= e.sweep + 1.0e-3f;
  }
  while (rel > 1.0e-4f) {
    rel -= tau;
  }
  while (rel <= -tau) {
    rel += tau;
  }
  return rel >= e.sweep - 1.0e-3f;
}

static int session_add_point(Sketch *sk, float x, float y, int flag, float z = 0.0f, bool as_3d = false)
{
  const int n = sk->points_num;
  const size_t capacity = sk->points ? MEM_allocN_len(sk->points) / sizeof(SketchPoint) : 0;
  if (size_t(n) >= capacity) {
    SketchPoint *grown = MEM_calloc_arrayN<SketchPoint>(
        std::max(size_t(n + 1), std::max(capacity * 2, size_t(16))), __func__);
    if (n > 0) {
      memcpy(grown, sk->points, sizeof(SketchPoint) * size_t(n));
    }
    MEM_SAFE_FREE(sk->points);
    sk->points = grown;
  }
  SketchPoint *pts = sk->points;
  pts[n] = {};
  pts[n].co[0] = x;
  pts[n].co[1] = y;
  pts[n].flag = flag;
  if (as_3d) {
    pts[n].flag |= SKETCH_POINT_3D;
    memcpy(&pts[n]._pad, &z, sizeof(z));
  }
  sk->points = pts;
  sk->points_num = n + 1;
  return n;
}

static int session_add_entity(Sketch *sk, int type, int p0, int p1, int p2, float radius, float sweep)
{
  const int n = sk->entities_num;
  const size_t capacity = sk->entities ? MEM_allocN_len(sk->entities) / sizeof(SketchEntity) : 0;
  if (size_t(n) >= capacity) {
    SketchEntity *grown = MEM_calloc_arrayN<SketchEntity>(
        std::max(size_t(n + 1), std::max(capacity * 2, size_t(16))), __func__);
    if (n > 0) {
      memcpy(grown, sk->entities, sizeof(SketchEntity) * size_t(n));
    }
    MEM_SAFE_FREE(sk->entities);
    sk->entities = grown;
  }
  SketchEntity *ents = sk->entities;
  ents[n] = {};
  ents[n].type = type;
  ents[n].p0 = p0;
  ents[n].p1 = p1;
  ents[n].p2 = p2;
  ents[n].radius = radius;
  ents[n].sweep = sweep;
  sk->entities = ents;
  sk->entities_num = n + 1;
  return n;
}

static int session_add_constraint(Sketch *sk,
                                  int type,
                                  int a,
                                  int b,
                                  int sub_a,
                                  int sub_b,
                                  float value,
                                  const char *name)
{
  const int n = sk->constraints_num;
  SketchConstraint *cons = MEM_calloc_arrayN<SketchConstraint>(size_t(n + 1), __func__);
  if (n > 0 && sk->constraints != nullptr) {
    memcpy(cons, sk->constraints, sizeof(SketchConstraint) * size_t(n));
    MEM_freeN(sk->constraints);
  }
  cons[n].type = type;
  cons[n].entity_a = a;
  cons[n].entity_b = b;
  cons[n].sub_a = sub_a;
  cons[n].sub_b = sub_b;
  cons[n].value = value;
  char *names = MEM_calloc_arrayN<char>(size_t(n + 1) * 64, __func__);
  if (n > 0 && sk->names != nullptr) {
    memcpy(names, sk->names, size_t(n) * 64);
    MEM_freeN(sk->names);
  }
  if (name != nullptr) {
    BLI_strncpy(names + size_t(n) * 64, name, 64);
  }
  else if (ELEM(type,
                SKETCH_CONS_DISTANCE,
                SKETCH_CONS_ANGLE,
                SKETCH_CONS_RATIO,
                SKETCH_CONS_CURVATURE,
                SKETCH_CONS_OFFSET,
                SKETCH_CONS_RADIUS))
  {
    char generated[32];
    SNPRINTF(generated, "d%d", n + 1);
    BLI_strncpy(names + size_t(n) * 64, generated, 64);
  }
  sk->constraints = cons;
  sk->names = names;
  sk->constraints_num = n + 1;
  return n;
}

/** Build a constant-width slot around a circular centerline arc. */
static bool session_build_arc_slot(Sketch *sk,
                                   const int centerline,
                                   const float half_width,
                                   int *r_outer_arc,
                                   int *r_inner_arc)
{
  if (!session_idx_ok(sk, centerline) || half_width <= 1.0e-6f) {
    return false;
  }
  const SketchEntity path = sk->entities[centerline];
  if (path.type != SKETCH_ENT_ARC || !session_idx_ok(sk, path.p0) || !session_idx_ok(sk, path.p1) ||
      !session_idx_ok(sk, path.p2) || path.radius <= half_width + 1.0e-6f ||
      std::fabs(path.sweep) <= 1.0e-5f)
  {
    return false;
  }

  const float center[2] = {sk->points[path.p0].co[0], sk->points[path.p0].co[1]};
  const float start[2] = {sk->points[path.p1].co[0], sk->points[path.p1].co[1]};
  const float end[2] = {sk->points[path.p2].co[0], sk->points[path.p2].co[1]};
  const float a0 = std::atan2(start[1] - center[1], start[0] - center[0]);
  const float a1 = a0 + path.sweep;
  const float sign = path.sweep > 0.0f ? 1.0f : -1.0f;
  const float z = session_point_local_z(sk->points[path.p0]);
  const float outer_radius = path.radius + half_width;
  const float inner_radius = path.radius - half_width;
  const auto point_on = [&](float angle, float radius) {
    return session_add_point(sk,
                             center[0] + std::cos(angle) * radius,
                             center[1] + std::sin(angle) * radius,
                             0,
                             z,
                             (sk->points[path.p0].flag & SKETCH_POINT_3D) != 0);
  };

  const int outer_start = point_on(a0, outer_radius);
  const int outer_end = point_on(a1, outer_radius);
  const int inner_end = point_on(a1, inner_radius);
  const int inner_start = point_on(a0, inner_radius);
  const int outer = session_add_entity(
      sk, SKETCH_ENT_ARC, path.p0, outer_start, outer_end, outer_radius, path.sweep);
  session_add_entity(sk, SKETCH_ENT_ARC, path.p2, outer_end, inner_end, half_width, sign * 3.14159265f);
  const int inner = session_add_entity(
      sk, SKETCH_ENT_ARC, path.p0, inner_end, inner_start, inner_radius, -path.sweep);
  session_add_entity(sk, SKETCH_ENT_ARC, path.p1, inner_start, outer_start, half_width, sign * 3.14159265f);

  /* The offset radii share a center point and the endpoints form a closed, tangent loop already.
   * Letting the generic arc-arc tangent equations solve this generated geometry collapses the
   * end caps when the initial constraints are all exactly satisfied. */
  *r_outer_arc = outer;
  *r_inner_arc = inner;
  return true;
}

static int session_nearest_point(const Sketch *sk, const float xy[2], float tol, bool hide_cvs = false)
{
  int best = -1;
  float best_d = tol;
  const Vector<bool> hidden = session_points_hidden(sk, hide_cvs);
  for (int i = 0; i < sk->points_num; i++) {
    if ((sk->points[i].flag & SKETCH_POINT_REF) || hidden[i]) {
      continue;
    }
    /* Controls a through-point curve places are not drawn, so they are not picked either. */
    if (session_point_is_inner_control(sk, i)) {
      continue;
    }
    const float d = len_v2v2(sk->points[i].co, xy);
    if (d <= best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

/**
 * The point a click in the select tool takes: of the points about as near as the nearest, one
 * that can still move comes first, so a free end over a constrained corner is dragged.
 */
static int session_pick_point(const SketchSession *session, const Sketch *sk, const float xy[2], float tol)
{
  const int nearest = session_nearest_point(sk, xy, tol, session->hide_cvs);
  if (nearest < 0 || int(session->point_free.size()) != sk->points_num || session->point_free[nearest]) {
    return nearest;
  }
  int best = nearest;
  float best_d = std::min(len_v2v2(sk->points[nearest].co, xy) + 0.25f * tol, tol);
  const Vector<bool> hidden = session_points_hidden(sk, session->hide_cvs);
  for (int i = 0; i < sk->points_num; i++) {
    if (!session->point_free[i] || (sk->points[i].flag & SKETCH_POINT_REF) || hidden[i] ||
        session_point_is_inner_control(sk, i))
    {
      continue;
    }
    const float d = len_v2v2(sk->points[i].co, xy);
    if (d <= best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

static int session_nearest_line(const Sketch *sk, const float xy[2], float tol)
{
  int best = -1;
  float best_d = tol;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_LINE || e.p0 < 0 || e.p1 < 0 || (e.flag & SKETCH_ENT_CONSTRUCTION)) {
      continue;
    }
    const float *a = sk->points[e.p0].co;
    const float *b = sk->points[e.p1].co;
    float ab[2] = {b[0] - a[0], b[1] - a[1]};
    const float lab = len_v2(ab);
    if (lab < 1.0e-8f) {
      continue;
    }
    float ap[2] = {xy[0] - a[0], xy[1] - a[1]};
    float t = (ap[0] * ab[0] + ap[1] * ab[1]) / (lab * lab);
    t = std::clamp(t, 0.0f, 1.0f);
    float q[2] = {a[0] + ab[0] * t, a[1] + ab[1] * t};
    const float d = len_v2v2(q, xy);
    if (d <= best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

/* Write this sketch onto its curve. Does not walk the file or replay construction history. */
static void session_publish(bContext *C, SketchSession *session, Sketch *sk)
{
  const char *err = nullptr;
  session_ensure_dimension_names(sk);
  if (!sketch_replace_splines(C, session->ob, sk, &err)) {
    bool visible = false;
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if ((e.flag & SKETCH_ENT_CONSTRUCTION) == 0 &&
          ELEM(e.type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE))
      {
        visible = true;
        break;
      }
    }
    if (!visible && session->ob->data != nullptr) {
      Curve *cu = id_cast<Curve *>(session->ob->data);
      if (cu->editnurb != nullptr) {
        BKE_nurbList_free(&cu->editnurb->nurbs);
      }
      else {
        BKE_nurbList_free(&cu->nurb);
      }
      sketch_tag_curve(C, session->ob);
    }
  }
  BKE_sketch_write_id(static_cast<ID *>(session->ob->data), sk);
  session->dirty = true;
}

static void session_take_freedom(SketchSession *session, Sketch *sk);

static void session_round4b_after_solve(bContext *C, SketchSession *session, Sketch *sk);
static void session_face_points_refresh(bContext *C, Object *sketch_ob, Sketch *sk);
static void session_offset_fit_refresh(Sketch *sk);
static void session_solve(bContext *C, SketchSession *session, Sketch *sk, bool /*record_history*/)
{
  const char *err = nullptr;
  if (!BKE_sketch_solve(sk, &session->info, &err)) {
    session->info.converged = false;
    SNPRINTF(session->status,
             "求解没有保持这次修改：%s",
             err != nullptr ? err : "约束互相冲突");
    session->keep_status = true;
  }
  else {
    session_round4b_after_solve(C, session, sk);
  }
  /* One history step is written when the modal ends, not on every click. */
  session_publish(C, session, sk);
  session_take_freedom(session, sk);
}

/**
 * Solve while dragged points are held with #SKETCH_POINT_FIXED. Constraints between held points
 * lose their variables and come back flagged redundant: they keep their flags instead. With
 * weights given, point i moves at a cost of 1 / weights[i] squared (#BKE_sketch_solve_weighted).
 */
static bool session_solve_held(bContext *C, SketchSession *session, Sketch *sk, Span<double> weights = {})
{
  std::vector<int> cflags(size_t(std::max(sk->constraints_num, 0)));
  for (int i = 0; i < sk->constraints_num; i++) {
    cflags[size_t(i)] = sk->constraints[i].flag;
  }
  /* Where everything was. A held point the constraints do not let go of (a corner of a fully
 * constrained rectangle) makes the solve fail half way: then nothing moves. */
  Sketch *before = session_sketch(session->ob);
  const char *err = nullptr;
  bool ok = BKE_sketch_solve_weighted(sk, &session->info, &err, weights.data(), int(weights.size()));
  /* With every point of a constraint held (a turned or scaled selection) nothing is left to
   * remove the float rounding of the placed coordinates: that is not a failure. */
  if (!ok && session->info.equations > 0 && session->info.max_residual < 1.0e-6) {
    ok = true;
    session->info.converged = true;
  }
  if (sk->constraints_num == int(cflags.size())) {
    for (int i = 0; i < sk->constraints_num; i++) {
      sk->constraints[i].flag = cflags[size_t(i)];
    }
  }
  if (!ok && before != nullptr && before->points_num == sk->points_num &&
      before->entities_num == sk->entities_num)
  {
    for (int i = 0; i < sk->points_num; i++) {
      copy_v2_v2(sk->points[i].co, before->points[i].co);
    }
    for (int i = 0; i < sk->entities_num; i++) {
      sk->entities[i].radius = before->entities[i].radius;
      sk->entities[i].sweep = before->entities[i].sweep;
      sk->entities[i]._pad = before->entities[i]._pad;
    }
  }
  if (before != nullptr) {
    BKE_sketch_free(before);
  }
  if (ok) {
    /* Offsets, copies along a curve and points on faces follow a drag as it goes. */
    session_round4b_after_solve(C, session, sk);
  }
  session_publish(C, session, sk);
  return ok;
}

static bool session_sketch_has_pattern(const Sketch *sk)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    const int type = sk->constraints[i].type;
    if (ELEM(type, SKETCH_CONS_MIRROR, SKETCH_CONS_ARRAY_LINEAR, SKETCH_CONS_ARRAY_POLAR)) {
      return true;
    }
  }
  return false;
}

static void session_truncate_constraints(Sketch *sk, int keep)
{
  if (sk == nullptr || keep < 0 || keep >= sk->constraints_num) {
    return;
  }
  if (keep == 0) {
    if (sk->constraints != nullptr) {
      MEM_freeN(sk->constraints);
      sk->constraints = nullptr;
    }
    if (sk->names != nullptr) {
      MEM_freeN(sk->names);
      sk->names = nullptr;
    }
    sk->constraints_num = 0;
    return;
  }
  SketchConstraint *cons = MEM_calloc_arrayN<SketchConstraint>(size_t(keep), __func__);
  memcpy(cons, sk->constraints, sizeof(SketchConstraint) * size_t(keep));
  MEM_freeN(sk->constraints);
  char *names = MEM_calloc_arrayN<char>(size_t(keep) * 64, __func__);
  if (sk->names != nullptr) {
    memcpy(names, sk->names, size_t(keep) * 64);
    MEM_freeN(sk->names);
  }
  sk->constraints = cons;
  sk->names = names;
  sk->constraints_num = keep;
}

/** Solve a new segment without moving points that were already drawn. */
static void session_solve_frozen(bContext *C,
                                 SketchSession *session,
                                 Sketch *sk,
                                 int free_point,
                                 int cons_before)
{
  const int n = sk->points_num;
  const int ent_n = sk->entities_num;
  const int cons_n = sk->constraints_num;
  std::vector<float> xs(size_t(std::max(n, 0)));
  std::vector<float> ys(size_t(std::max(n, 0)));
  std::vector<int> flags(size_t(std::max(n, 0)));
  std::vector<float> radii(size_t(std::max(ent_n, 0)));
  std::vector<float> sweeps(size_t(std::max(ent_n, 0)));
  std::vector<int> pads(size_t(std::max(ent_n, 0)));
  std::vector<int> cflags(size_t(std::max(cons_n, 0)));
  for (int i = 0; i < n; i++) {
    xs[size_t(i)] = sk->points[i].co[0];
    ys[size_t(i)] = sk->points[i].co[1];
    flags[size_t(i)] = sk->points[i].flag;
    if (i != free_point) {
      sk->points[i].flag |= SKETCH_POINT_FIXED;
    }
  }
  for (int i = 0; i < ent_n; i++) {
    radii[size_t(i)] = sk->entities[i].radius;
    sweeps[size_t(i)] = sk->entities[i].sweep;
    pads[size_t(i)] = sk->entities[i]._pad;
  }
  for (int i = 0; i < cons_n; i++) {
    cflags[size_t(i)] = sk->constraints[i].flag;
  }
  const char *err = nullptr;
  bool ok = BKE_sketch_solve(sk, &session->info, &err);
  /* The frozen points come back from float storage, so their old constraints keep a residual
   * of float precision that the solver cannot remove. That is not a reason to drop the new
   * line's constraints. */
  if (!ok && session->info.equations > 0 && session->info.max_residual < 1.0e-6) {
    ok = true;
    err = nullptr;
    session->info.converged = true;
  }
  bool relocated = !ok || sk->points_num != n;
  if (sk->points_num == n) {
    for (int i = 0; i < n; i++) {
      sk->points[i].flag = flags[size_t(i)];
      if (i == free_point) {
        const float dx = sk->points[i].co[0] - xs[size_t(i)];
        const float dy = sk->points[i].co[1] - ys[size_t(i)];
        const float span = std::max(std::fabs(xs[size_t(i)]), std::fabs(ys[size_t(i)]));
        if (std::hypot(dx, dy) > std::max(1.0e-4f, span * 1.0e-4f)) {
          relocated = true;
        }
      }
      else {
        sk->points[i].co[0] = xs[size_t(i)];
        sk->points[i].co[1] = ys[size_t(i)];
      }
    }
  }
  if (sk->entities_num == ent_n) {
    for (int i = 0; i < ent_n; i++) {
      sk->entities[i].radius = radii[size_t(i)];
      sk->entities[i].sweep = sweeps[size_t(i)];
      sk->entities[i]._pad = pads[size_t(i)];
    }
  }
  if (relocated && sk->points_num == n) {
    for (int i = 0; i < n; i++) {
      sk->points[i].co[0] = xs[size_t(i)];
      sk->points[i].co[1] = ys[size_t(i)];
      sk->points[i].flag = flags[size_t(i)];
    }
    const int keep_flags = std::min(cons_before, std::min(cons_n, sk->constraints_num));
    for (int i = 0; i < keep_flags; i++) {
      sk->constraints[i].flag = cflags[size_t(i)];
    }
    if (!session_sketch_has_pattern(sk) && cons_before >= 0 && cons_before <= sk->constraints_num) {
      session_truncate_constraints(sk, cons_before);
    }
    session->info.converged = false;
    SNPRINTF(session->status, "%s", "这条线已留下，没有改动已经画好的线");
    session->keep_status = true;
  }
  else if (!ok) {
    session->info.converged = false;
    SNPRINTF(session->status,
             "求解没有保持这次修改：%s",
             err != nullptr ? err : "约束互相冲突");
    session->keep_status = true;
  }
  if (!relocated && !session_sketch_has_pattern(sk)) {
    /* With every old point frozen the old constraints have no free variable left, and the solve
     * flagged them all redundant. They keep what the last full solve found. */
    const int keep_flags = std::min(cons_before, std::min(cons_n, sk->constraints_num));
    for (int i = 0; i < keep_flags; i++) {
      sk->constraints[i].flag = cflags[size_t(i)];
    }
  }
  session_publish(C, session, sk);
  session_take_freedom(session, sk);
}

static void session_take_freedom(SketchSession *session, Sketch *sk)
{
  if (session == nullptr || sk == nullptr) {
    return;
  }
  session->point_free.resize(std::max(sk->points_num, 0));
  session->entity_free.resize(std::max(sk->entities_num, 0));
  BKE_sketch_measure_freedom(sk,
                             session->point_free.is_empty() ? nullptr : session->point_free.data(),
                             sk->points_num,
                             session->entity_free.is_empty() ? nullptr : session->entity_free.data(),
                             sk->entities_num);
}

/**
 * Whether an end of \a line lies on \a curve with the line along the curve there (\a tangent) or
 * across it: the test before a snapped tangent or perpendicular becomes a constraint.
 */
static bool session_line_meets_curve_at(const Sketch *sk, int line, int curve, bool tangent)
{
  SketchCurve l, c;
  if (!session_curve(sk, line, l) || !session_curve(sk, curve, c) || l.type != SKETCH_CURVE_LINE) {
    return false;
  }
  const double tol = std::max(1.0e-5, c.length * 1.0e-4);
  for (const double2 &end : {l.a, l.b}) {
    double t = 0.0;
    if (BKE_sketch_curve_closest(c, end, false, &t) > tol) {
      continue;
    }
    const double2 d = math::normalize(l.b - l.a);
    const double2 tg = c.tangent(t);
    const double v = tangent ? (d.x * tg.y - d.y * tg.x) : math::dot(d, tg);
    if (std::fabs(v) <= 1.0e-3) {
      return true;
    }
  }
  return false;
}

static bool session_lines_perpendicular(const Sketch *sk, int a, int b)
{
  if (a < 0 || b < 0 || a >= sk->entities_num || b >= sk->entities_num || a == b) {
    return false;
  }
  const SketchEntity &ea = sk->entities[a];
  const SketchEntity &eb = sk->entities[b];
  if (ea.type == SKETCH_ENT_LINE && ELEM(eb.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
    return session_line_meets_curve_at(sk, a, b, false);
  }
  if (ea.type != SKETCH_ENT_LINE || eb.type != SKETCH_ENT_LINE || !session_idx_ok(sk, ea.p0) ||
      !session_idx_ok(sk, ea.p1) || !session_idx_ok(sk, eb.p0) || !session_idx_ok(sk, eb.p1))
  {
    return false;
  }
  const float ax = sk->points[ea.p1].co[0] - sk->points[ea.p0].co[0];
  const float ay = sk->points[ea.p1].co[1] - sk->points[ea.p0].co[1];
  const float bx = sk->points[eb.p1].co[0] - sk->points[eb.p0].co[0];
  const float by = sk->points[eb.p1].co[1] - sk->points[eb.p0].co[1];
  const float la = std::hypot(ax, ay);
  const float lb = std::hypot(bx, by);
  if (la < 1.0e-8f || lb < 1.0e-8f) {
    return false;
  }
  return std::fabs(ax * bx + ay * by) <= 1.0e-3f * la * lb;
}

static bool session_line_is_tangent(const Sketch *sk, int line, int arc)
{
  if (line < 0 || arc < 0 || line >= sk->entities_num || arc >= sk->entities_num) {
    return false;
  }
  const SketchEntity &ln = sk->entities[line];
  const SketchEntity &c = sk->entities[arc];
  if (ln.type == SKETCH_ENT_LINE && ELEM(c.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
    return session_line_meets_curve_at(sk, line, arc, true);
  }
  if (ln.type != SKETCH_ENT_LINE || c.type != SKETCH_ENT_ARC || !session_idx_ok(sk, c.p0) ||
      !session_idx_ok(sk, ln.p0) || !session_idx_ok(sk, ln.p1) || c.radius < 1.0e-8f)
  {
    return false;
  }
  const float *a = sk->points[ln.p0].co;
  const float *b = sk->points[ln.p1].co;
  const float *o = sk->points[c.p0].co;
  const float abx = b[0] - a[0];
  const float aby = b[1] - a[1];
  const float lab = std::hypot(abx, aby);
  if (lab < 1.0e-8f) {
    return false;
  }
  const float dist = std::fabs((o[0] - a[0]) * aby - (o[1] - a[1]) * abx) / lab;
  return std::fabs(dist - c.radius) <= std::max(1.0e-4f, c.radius * 1.0e-3f);
}

static int session_length_constraint(const Sketch *sk, int line)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type == SKETCH_CONS_DISTANCE && c.entity_a == line && c.entity_b == line &&
        c.sub_a == SKETCH_SUB_P0 && c.sub_b == SKETCH_SUB_P1)
    {
      return i;
    }
  }
  return -1;
}

static void session_note(SketchSession *session, const char *text);

/* Fillet shortens a line in place. The original length constraint would pull the corner back. */
static void session_sync_line_length(Sketch *sk, int line)
{
  if (line < 0 || line >= sk->entities_num) {
    return;
  }
  const SketchEntity &e = sk->entities[line];
  if (e.type != SKETCH_ENT_LINE || !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
    return;
  }
  const int found = session_length_constraint(sk, line);
  if (found >= 0) {
    sk->constraints[found].value = len_v2v2(sk->points[e.p0].co, sk->points[e.p1].co);
  }
}

static float session_offset_distance(const Sketch *sk, int ent, const NumInput *num)
{
  if (num != nullptr && hasNumInput(num)) {
    return std::max(float(num->val[0]), 1.0e-4f);
  }
  float span = 1.0f;
  if (ent >= 0 && ent < sk->entities_num) {
    const SketchEntity &e = sk->entities[ent];
    if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
      span = len_v2v2(sk->points[e.p0].co, sk->points[e.p1].co);
    }
    else if (e.type == SKETCH_ENT_ARC && e.radius > 1.0e-6f) {
      span = e.radius * 2.0f;
    }
    else if (ELEM(e.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
      SketchCurve c;
      if (session_curve(sk, ent, c)) {
        double2 lo, hi;
        BKE_sketch_curve_bounds(c, lo, hi);
        span = float(std::max(hi.x - lo.x, hi.y - lo.y));
      }
    }
  }
  return std::max(0.15f * span, 1.0e-3f);
}

/**
 * The dimension that holds the radius of circle or arc \a circle: a #SKETCH_CONS_RADIUS, or for an
 * arc the distance from its center to its start. -1 when there is none.
 */
static int session_radius_constraint(const Sketch *sk, int circle)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.entity_a != circle) {
      continue;
    }
    if (c.type == SKETCH_CONS_RADIUS ||
        (c.type == SKETCH_CONS_DISTANCE && c.entity_b == circle && c.sub_a == SKETCH_SUB_P0 &&
         c.sub_b == SKETCH_SUB_P1))
    {
      return i;
    }
  }
  return -1;
}

/** Give circle or arc \a circle a radius dimension of \a radius, shown as a diameter with \a diameter. */
static int session_add_radius(Sketch *sk, int circle, float radius, bool diameter)
{
  char name[32];
  SNPRINTF(name, "%s%d", diameter ? "diameter" : "radius", circle);
  const int ci = session_add_constraint(sk, SKETCH_CONS_RADIUS, circle, -1, 0, 0, radius, name);
  if (diameter) {
    sk->constraints[ci].flag |= SKETCH_CONS_DIAMETER;
  }
  return ci;
}

/** Set the radius of \a circle and its dimension, adding a diameter (circle) or radius (arc) dimension when it has none. */
static void session_set_radius(Sketch *sk, int circle, float radius)
{
  if (circle < 0 || circle >= sk->entities_num || radius < 1.0e-6f) {
    return;
  }
  SketchEntity &e = sk->entities[circle];
  if (e.type != SKETCH_ENT_ARC || e.p0 < 0) {
    return;
  }
  /* Where the solve starts: it then only has to keep what hangs on the circle. */
  e.radius = radius;
  const int ci = session_radius_constraint(sk, circle);
  if (ci >= 0) {
    sk->constraints[ci].value = radius;
  }
  else {
    session_add_radius(sk, circle, radius, e.p1 < 0);
  }
}

static bool session_point_on_other_curve(const Sketch *sk, int point, int except_ent)
{
  if (!session_idx_ok(sk, point)) {
    return false;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    if (i == except_ent) {
      continue;
    }
    const SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_LINE && (e.p0 == point || e.p1 == point)) {
      return true;
    }
    if ((e.type == SKETCH_ENT_ARC || e.type == SKETCH_ENT_ELLIPSE || e.type == SKETCH_ENT_CONIC) &&
        (e.p0 == point || e.p1 == point || e.p2 == point))
    {
      return true;
    }
  }
  return false;
}

/** A point nothing else holds, so a shape may move it onto its center. */
static bool session_point_is_free(const Sketch *sk, int point)
{
  if (!session_idx_ok(sk, point)) {
    return false;
  }
  if (sk->points[point].flag & (SKETCH_POINT_FIXED | SKETCH_POINT_REF | SKETCH_POINT_PINNED)) {
    return false;
  }
  if (session_point_on_other_curve(sk, point, -1)) {
    return false;
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_POINT || e.p0 != point) {
      continue;
    }
    for (int c = 0; c < sk->constraints_num; c++) {
      if (sk->constraints[c].entity_a == i || sk->constraints[c].entity_b == i) {
        return false;
      }
    }
  }
  return true;
}

static void session_infer_axis(Sketch *sk, int line)
{
  if (line < 0 || line >= sk->entities_num) {
    return;
  }
  const SketchEntity &e = sk->entities[line];
  if (e.type != SKETCH_ENT_LINE || !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
    return;
  }
  const int p0 = e.p0;
  const int p1 = e.p1;
  const float dx = sk->points[p1].co[0] - sk->points[p0].co[0];
  const float dy = sk->points[p1].co[1] - sk->points[p0].co[1];
  const float len = std::hypot(dx, dy);
  if (len < 1.0e-8f) {
    return;
  }
  const float ang = std::atan2(dy, dx);
  constexpr float pi = 3.14159265f;
  int type = -1;
  if (std::fabs(ang) < 0.08f || std::fabs(std::fabs(ang) - pi) < 0.08f) {
    type = SKETCH_CONS_HORIZONTAL;
  }
  else if (std::fabs(std::fabs(ang) - pi * 0.5f) < 0.08f) {
    type = SKETCH_CONS_VERTICAL;
  }
  if (type < 0) {
    return;
  }
  /* Move only the new end onto the axis. The start is usually shared with the
   * previous segment; sliding it is what made earlier lines jump. */
  const bool shared = session_point_on_other_curve(sk, p1, line);
  const float slack = std::max(1.0e-6f, len * 1.0e-5f);
  if (type == SKETCH_CONS_HORIZONTAL) {
    if (std::fabs(dy) > slack) {
      if (shared) {
        return;
      }
      sk->points[p1].co[1] = sk->points[p0].co[1];
      session_sync_line_length(sk, line);
    }
  }
  else if (std::fabs(dx) > slack) {
    if (shared) {
      return;
    }
    sk->points[p1].co[0] = sk->points[p0].co[0];
    session_sync_line_length(sk, line);
  }
  session_add_constraint(sk, type, line, -1, 0, 0, 0.0f, nullptr);
}

/**
 * The point at \a xy, or a new one. Nothing is fixed here: a sketch is held by its constraints
 * and the points the user fixes, as in (see #SKETCH_FLAG_EXPLICIT). \a fix_if_first is
 * what older sketches did with the first point and is no longer used.
 */
static int session_place_point(Sketch *sk,
                               const float xy[2],
                               float tol,
                               bool /*fix_if_first*/,
                               float z = 0.0f,
                               bool as_3d = false)
{
  const int near = session_nearest_point(sk, xy, tol);
  if (near >= 0) {
    return near;
  }
  return session_add_point(sk, xy[0], xy[1], 0, z, as_3d);
}

static int session_nearest_curve(const Sketch *sk, const float xy[2], float tol)
{
  int best = -1;
  float best_d = tol;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_HIDDEN)) {
      continue;
    }
    float d = 1.0e30f;
    if (e.type == SKETCH_ENT_LINE && e.p0 >= 0 && e.p1 >= 0) {
      const float *a = sk->points[e.p0].co;
      const float *b = sk->points[e.p1].co;
      float ab[2] = {b[0] - a[0], b[1] - a[1]};
      const float lab2 = ab[0] * ab[0] + ab[1] * ab[1];
      if (lab2 < 1.0e-12f) {
        continue;
      }
      float t = ((xy[0] - a[0]) * ab[0] + (xy[1] - a[1]) * ab[1]) / lab2;
      t = std::clamp(t, 0.0f, 1.0f);
      const float q[2] = {a[0] + ab[0] * t, a[1] + ab[1] * t};
      d = len_v2v2(q, xy);
    }
    else if (e.type == SKETCH_ENT_ARC && e.p0 >= 0 && e.radius > 1.0e-8f) {
      const float *c = sk->points[e.p0].co;
      const float ang = std::atan2(xy[1] - c[1], xy[0] - c[0]);
      if (session_angle_on_arc(sk, e, ang)) {
        d = std::fabs(len_v2v2(c, xy) - e.radius);
      }
      else if (e.p1 >= 0 && e.p2 >= 0) {
        d = std::min(len_v2v2(sk->points[e.p1].co, xy), len_v2v2(sk->points[e.p2].co, xy));
      }
    }
    else if (session_spline_ok(sk, e)) {
      /* The drawn curve, sampled. */
      const int samples = std::clamp(e.p1 * 16, 32, 512);
      float prev[2];
      session_spline_eval(sk, e, 0.0f, prev);
      for (int s = 1; s <= samples; s++) {
        float q[2];
        session_spline_eval(sk, e, float(s) / float(samples), q);
        const float ab[2] = {q[0] - prev[0], q[1] - prev[1]};
        const float lab2 = ab[0] * ab[0] + ab[1] * ab[1];
        float t = (lab2 > 1.0e-12f) ? ((xy[0] - prev[0]) * ab[0] + (xy[1] - prev[1]) * ab[1]) / lab2 : 0.0f;
        t = std::clamp(t, 0.0f, 1.0f);
        const float f[2] = {prev[0] + ab[0] * t, prev[1] + ab[1] * t};
        d = std::min(d, len_v2v2(f, xy));
        copy_v2_v2(prev, q);
      }
    }
    else if (ELEM(e.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC)) {
      SketchCurve c;
      if (session_curve(sk, i, c)) {
        d = float(BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, nullptr));
      }
    }
    if (d <= best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

/** A line from point \a a to \a b, with a length dimension only when its length was typed. */
/** Whether a shape, once drawn, is measured: a reference dimension on each line, circle, arc and
 * the two sides of a rectangle. Kept in the window manager as `sketch_auto_ref`, on by default;
 * the display menu turns it on and off. A reference dimension reads a size off the geometry and
 * never drives it, so this cannot over-constrain what is drawn. */
static bool session_auto_ref(const bContext *C)
{
  const wmWindowManager *wm = CTX_wm_manager(C);
  const IDProperty *props = (wm != nullptr) ? wm->id.properties : nullptr;
  const IDProperty *on = props ? IDP_GetPropertyFromGroup(props, "sketch_auto_ref") : nullptr;
  if (on == nullptr || on->type != IDP_INT) {
    return true;
  }
  return IDP_int_get(on) != 0;
}

/** A reference dimension on \a ent: the size is read off the geometry and never drives it. */
static int session_add_reference(
    Sketch *sk, int type, int ent, int sub_a, int sub_b, float value, const char *prefix)
{
  char name[32];
  SNPRINTF(name, "%s%d", prefix, ent);
  const int ci = session_add_constraint(sk, type, ent, ent, sub_a, sub_b, value, name);
  sk->constraints[ci].flag |= SKETCH_CONS_REFERENCE | SKETCH_CONS_MEASURED;
  return ci;
}

/** A size the user typed takes over a size measured when the shape was drawn: it becomes driving.
 * A reference the user made with Shift+D stays one and is not changed by typing. */
static bool session_promote_measured(Sketch *sk, int ci)
{
  if (ci < 0 || ci >= sk->constraints_num) {
    return false;
  }
  SketchConstraint &c = sk->constraints[ci];
  if ((c.flag & SKETCH_CONS_MEASURED) == 0) {
    return false;
  }
  c.flag &= ~(SKETCH_CONS_REFERENCE | SKETCH_CONS_MEASURED);
  return true;
}

/** Measure a line just drawn, unless a typed number already made it a driving size. */
static void session_measure_line(Sketch *sk, int line, bool driving_added)
{
  if (driving_added || !session_idx_ok(sk, line)) {
    return;
  }
  const SketchEntity &e = sk->entities[line];
  const float length = len_v2v2(sk->points[e.p0].co, sk->points[e.p1].co);
  session_add_reference(
      sk, SKETCH_CONS_DISTANCE, line, SKETCH_SUB_P0, SKETCH_SUB_P1, length, "refLen");
}

/** Measure a circle (diameter) or an arc (radius) just drawn, unless already driven. */
static void session_measure_round(Sketch *sk, int round, bool driving_added)
{
  if (driving_added || !session_idx_ok(sk, round)) {
    return;
  }
  const SketchEntity &e = sk->entities[round];
  const bool circle = e.p1 < 0;
  char name[32];
  SNPRINTF(name, "ref%s%d", circle ? "Dia" : "Rad", round);
  const int ci = session_add_constraint(sk, SKETCH_CONS_RADIUS, round, -1, 0, 0, e.radius, name);
  sk->constraints[ci].flag |= SKETCH_CONS_REFERENCE;
  if (circle) {
    sk->constraints[ci].flag |= SKETCH_CONS_DIAMETER;
  }
}

/** Measure every line, circle and arc added since \a from that has no size of its own yet: the
 * shape just drawn shows its sizes without any of them driving it. */
static void session_measure_drawn(Sketch *sk, int from)
{
  for (int i = std::max(from, 0); i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE)) {
      continue;
    }
    bool has_size = false;
    for (int c = 0; c < sk->constraints_num && !has_size; c++) {
      const SketchConstraint &con = sk->constraints[c];
      if (con.entity_a != i && con.entity_b != i) {
        continue;
      }
      has_size = ELEM(con.type, SKETCH_CONS_RADIUS, SKETCH_CONS_DISTANCE, SKETCH_CONS_RATIO);
    }
    if (has_size) {
      continue;
    }
    if (e.type == SKETCH_ENT_LINE) {
      session_measure_line(sk, i, false);
    }
    else if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0)) {
      session_measure_round(sk, i, false);
    }
  }
}

static void session_finish_line(Sketch *sk, int a, int b, bool with_length, bool infer_axis = false)
{
  if (!session_idx_ok(sk, a) || !session_idx_ok(sk, b) || a == b) {
    return;
  }
  const int line = session_add_entity(sk, SKETCH_ENT_LINE, a, b, -1, 0.0f, 0.0f);
  if (with_length) {
    const float length = len_v2v2(sk->points[a].co, sk->points[b].co);
    char name[32];
    SNPRINTF(name, "len%d", line);
    session_add_constraint(
        sk, SKETCH_CONS_DISTANCE, line, line, SKETCH_SUB_P0, SKETCH_SUB_P1, length, name);
  }
  if (infer_axis) {
    session_infer_axis(sk, line);
  }
}

#include "editcurve_sketch_tools.inc"

/* In editcurve_sketch_snap.inc. */
static void session_snap_text(const SketchSession *session, char *buf, size_t len);
/* In editcurve_sketch_plane.inc. */
static const char *sketch_plane_label(const Object *ob, const Sketch *sk, char *text, size_t len);
static int sketch_plane_of(const Sketch *sk);
static void session_show_status(bContext *C, SketchSession *session);

static void session_draw_mode_label(const bContext *C, const SketchSession *session, char *buf, size_t len);

static void session_status(bContext *C, SketchSession *session)
{
  const char *tool = "直线";
  const char *hint = (session->phase == 0) ?
                         "左键点起点。画完一条接着画下一条，Esc 或回车结束" :
                         "左键点终点。打数字是长度，Tab 切到角度，回车放下";
  switch (session->tool) {
    case SKETCH_TOOL_SELECT:
      tool = "选择";
      hint = "拖点会捕捉。拖线、圆或弧移动。空白处拖出框选，Shift 加选。点尺寸后打数字修改";
      break;
    case SKETCH_TOOL_POINT:
      tool = "点";
      hint = "左键放一个点";
      break;
    case SKETCH_TOOL_CIRCLE:
      if (session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
        tool = "两点圆";
        hint = (session->phase == 0) ? "左键点直径的一端（C 换画法）" :
                                       "再点直径的另一端，或打数字作为直径，回车放下";
      }
      else if (session->shape == SKETCH_SHAPE_3POINT) {
        tool = "三点圆";
        hint = (session->phase <= 0) ? "第 1 步：圆上第一点（C 换画法）" :
               (session->phase == 1) ? "第 2 步：圆上第二点" :
                                       "第 3 步：圆上第三点";
      }
      else if (session->shape == SKETCH_SHAPE_CIRCLE_RADIUS) {
        tool = "两点半径圆";
        hint = (session->phase <= 0) ? "第 1 步：圆上第一点" :
               (session->phase == 1) ? "第 2 步：圆上第二点" :
                                       "第 3 步：半径。光标选择圆心在弦的哪一侧。打数字是半径";
      }
      else {
        tool = "圆";
        hint = (session->phase == 0) ? "左键点圆心（C 换画法：两点、三点）" :
                                       "再点一下定半径，吸到点或线上时圆经过它。打数字作为半径，回车放下";
      }
      break;
    case SKETCH_TOOL_ARC:
      tool = "圆弧";
      if (session_is_arc_ser(session)) {
        tool = "起终点半径弧";
        hint = (session->phase <= 0) ? "第 1 步：起点" :
               (session->phase == 1) ? "第 2 步：终点" :
                                       "第 3 步：半径。弧朝光标鼓起，且小于半圆。打数字是半径";
        break;
      }
      if (session->phase <= 0) {
        hint = "第 1 步：左键点圆心";
      }
      else if (session->phase == 1) {
        hint = "第 2 步：左键点起点，或打数字作为半径。跟着鼠标的是整圆预览";
      }
      else {
        hint = "第 3 步：左键点终点。弧沿较短方向，从起点收到终点";
      }
      break;
    case SKETCH_TOOL_RECT:
      if (session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
        tool = "中心矩形";
        hint = (session->phase == 0) ? "左键点中心（R 换画法）" :
                                       "再点一个角。打数字是整个宽，Tab 切到高，回车放下";
      }
      else if (session->shape == SKETCH_SHAPE_3POINT) {
        tool = "三点矩形";
        hint = (session->phase <= 0) ? "第 1 步：第一条边的起点（R 换画法）" :
               (session->phase == 1) ? "第 2 步：第一条边的终点。打数字是长度，Tab 切到角度" :
                                       "第 3 步：定高度。打数字是高度，回车放下";
      }
      else if (session->shape == SKETCH_SHAPE_CENTER_3POINT) {
        tool = "三点中心矩形";
        hint = (session->phase <= 0) ? "第 1 步：中心" :
               (session->phase == 1) ? "第 2 步：一条边的中点（定方向和半宽）。打数字是整宽，Tab 切到角度" :
                                       "第 3 步：高度。打数字是高度。可以转动，没有水平竖直";
      }
      else if (session->shape == SKETCH_SHAPE_PARALLELOGRAM) {
        tool = "平行四边形";
        hint = (session->phase <= 0) ? "第 1 步：第一条边的起点" :
               (session->phase == 1) ? "第 2 步：第一条边的终点。打数字是长度，Tab 切到角度" :
                                       "第 3 步：点斜向对角，确定高度和倾斜方向";
      }
      else if (session->shape == SKETCH_SHAPE_ROUNDED) {
        tool = "圆角矩形";
        hint = (session->phase <= 0) ? "第 1 步：第一个角" :
               (session->phase == 1) ? "第 2 步：对角" :
                                       "第 3 步：圆角半径（点到最近一个角的距离），或打数字回车";
      }
      else {
        tool = "矩形";
        hint = (session->phase == 0) ? "左键点第一个角（R 换画法：中心、三点、平行四边形）" :
                                       "再点对角。打数字是宽，Tab 切到高，回车放下";
      }
      break;
    case SKETCH_TOOL_TRIM:
      tool = "修剪";
      hint = "左键点要删掉的那一段。红叉是交点，橙色是将被去掉的一段";
      break;
    case SKETCH_TOOL_FILLET:
      tool = "倒角";
      hint = "点两条曲线（没接上的先延伸或修剪到交点，点的那段留下）。打数字指定半径，不打沿用上一次的；打 0 只接上";
      break;
    case SKETCH_TOOL_OFFSET:
      tool = "偏移";
      hint = (session->phase == SKETCH_PHASE_OFFSET) ?
                 "拖动定距离，打数字锁定。松开或回车落下，Esc 或右键取消" :
                 "悬停看轮廓。按下拖整圈或面的外轮廓，Shift 只拖一条";
      break;
    case SKETCH_TOOL_FACE:
      tool = "贴面";
      hint = "左键点一个可见网格的面，草图平面贴到这个面上";
      break;
    case SKETCH_TOOL_ARC3:
      tool = "三点弧";
      hint = (session->phase <= 0) ? "第 1 步：起点" :
             (session->phase == 1) ? "第 2 步：终点" :
                                     "第 3 步：弧上一点";
      break;
    case SKETCH_TOOL_CONIC:
      if (session->shape == SKETCH_SHAPE_PARABOLA) {
        tool = "抛物线";
        hint = (session->phase <= 0) ? "第 1 步：顶点" :
               (session->phase == 1) ? "第 2 步：焦点（定轴的方向和焦距）" :
                                       "第 3 步：一端（另一端是它对轴的镜像）";
      }
      else if (session->shape == SKETCH_SHAPE_HYPERBOLA) {
        tool = "双曲线";
        hint = (session->phase <= 0) ? "第 1 步：中心" :
               (session->phase == 1) ? "第 2 步：顶点（定轴和实半轴）" :
                                       "第 3 步：曲线经过的一点（在顶点外侧）";
      }
      else if (session->shape == SKETCH_SHAPE_CATENARY) {
        tool = "悬链线";
        hint = (session->phase <= 0) ? "第 1 步：一端" :
               (session->phase == 1) ? "第 2 步：另一端" :
                                       "第 3 步：最低点的高度（点在两端上面就是拱起）。草图 Y 向上";
      }
      else {
        tool = "圆锥曲线";
        hint = (session->phase <= 0) ? "第 1 步：起点" :
               (session->phase == 1) ? "第 2 步：终点" :
                                       "第 3 步：肩点（两端切线的交点）。先打数字是 rho，0.5 是抛物线";
      }
      break;
    case SKETCH_TOOL_TARC:
      tool = "相切弧";
      hint = (session->phase <= 0) ? "点一条线或弧的端点，新弧从这里相切出去" : "再点终点";
      break;
    case SKETCH_TOOL_ELLIPSE:
      if (session_is_ellipse_corner(session)) {
        tool = "对角框椭圆";
        hint = (session->phase <= 0) ? "第 1 步：外接矩形的一个角" :
                                       "第 2 步：对角。宽或高为 0 则不画。轴保持水平和竖直";
        break;
      }
      tool = session_is_ellipse_arc(session) ? "椭圆弧" : "椭圆";
      hint = (session->phase <= 0) ? "第 1 步：中心" :
             (session->phase == 1) ? "第 2 步：长轴端点（定长度和方向）" :
             (session->phase == 2) ? "第 3 步：短轴半径" :
             !session_is_ellipse_arc(session) ? "" :
             (session->phase == 3) ? "第 4 步：椭圆弧起点" :
                                     "第 5 步：椭圆弧终点";
      break;
    case SKETCH_TOOL_POLYGON:
      if (session->shape == SKETCH_SHAPE_EDGE) {
        tool = "按边多边形";
        hint = (session->phase <= 0) ? "点边的一端" : "再点边的另一端：多边形在边的左侧。打数字是边数，默认 6 边";
      }
      else if (session->shape == SKETCH_SHAPE_STAR) {
        tool = "星形";
        hint = (session->phase <= 0) ? "第 1 步：中心" :
               (session->phase == 1) ? "第 2 步：一个尖（定外径和方向）。打数字是角数，默认 5" :
                                       "第 3 步：内径";
      }
      else {
        tool = (session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) ? "外切多边形" : "内接多边形";
        hint = (session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) ?
                   "先点中心，再点一条边的中点（到边的距离是尺寸）。打数字是边数，默认 6 边" :
                   "先点中心，再点一个顶点。打数字是边数，默认 6 边";
      }
      break;
    case SKETCH_TOOL_EXTEND:
      tool = "延伸";
      hint = "点线或曲线要延长的那一头：沿它自身延到最近的交点。Alt+点击：沿端点切线接一段直线。红叉是交点";
      break;
    case SKETCH_TOOL_SPLIT:
      tool = "切开";
      hint = "点一条直线，在每个交点处断开，原来的段都保留";
      break;
    case SKETCH_TOOL_CHAMFER:
      tool = "斜切";
      hint = "点两条曲线（没接上的先延伸或修剪到交点）。数字是切掉的长度；打 0 只接上";
      break;
    case SKETCH_TOOL_BRIDGE:
      tool = "桥接";
      hint = "点两个端点，连成一条直线";
      break;
    case SKETCH_TOOL_TCIRCLE:
      tool = "相切圆";
      if (session->shape == SKETCH_SHAPE_3POINT) {
        tool = "三切圆";
        hint = "依次点三条直线或圆弧，点在圆要落进的那一侧";
        break;
      }
      hint = "依次点两条直线或圆弧。数字是半径，不打则用上次的倒角半径";
      break;
    case SKETCH_TOOL_SPLINE:
      tool = (session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) ? "控制点曲线" : "通过点曲线";
      hint = (session->phase <= 0) ?
                 "左键点第一个点；Shift 点已有曲线的端点接着画，Shift 点曲线中间插点（Alt+C 换画法，Alt+M 对称画）" :
             (session->reenter_ent >= 0) ? "接着画：继续点下一个点，回车结束；点这条曲线的另一端闭合" :
                                           "继续点下一个点。回车、右键或再点最后一个点结束";
      break;
    case SKETCH_TOOL_FREEHAND:
      tool = "手绘";
      hint = (session->phase <= 0) ? "按住左键拖出曲线，松开即成（回到起点附近松开就闭合；Alt+M 对称画）" :
                                     "拖动中，松开结束";
      break;
    case SKETCH_TOOL_SLOT:
      tool = session->shape == SKETCH_SHAPE_SLOT_OVERALL ? "槽（总长）" :
             session->shape == SKETCH_SHAPE_SLOT_CENTERED ? "中心槽" :
             session->shape == SKETCH_SHAPE_SLOT_ARC3 ? "槽（三点弧）" :
             session->shape == SKETCH_SHAPE_SLOT_CENTER_ARC ? "槽（中心弧）" :
                                                            "槽（中心距）";
      if (session->shape == SKETCH_SHAPE_SLOT_ARC3 ||
          session->shape == SKETCH_SHAPE_SLOT_CENTER_ARC)
      {
        const bool center_arc = session->shape == SKETCH_SHAPE_SLOT_CENTER_ARC;
        hint = (session->phase <= 0) ? (center_arc ? "第 1 步：圆弧中心" : "第 1 步：中心线弧的起点") :
               (session->phase == 1) ? (center_arc ? "第 2 步：中心线弧的起点" : "第 2 步：中心线弧的终点") :
               (session->phase == 2) ? (center_arc ? "第 3 步：中心线弧的终点" : "第 3 步：弧上经过点") :
                                       "第 4 步：槽半宽";
      }
      else {
        hint = (session->phase <= 0) ?
                   (session->shape == SKETCH_SHAPE_SLOT_CENTERED ? "第 1 步：槽的整体中心" :
                    session->shape == SKETCH_SHAPE_SLOT_OVERALL ? "第 1 步：一端的最外点" :
                                                                  "第 1 步：第一个圆心") :
               (session->phase == 1) ?
                   (session->shape == SKETCH_SHAPE_SLOT_CENTERED ?
                        "第 2 步：方向和半长（打数字是总长，Tab 切到角度）" :
                    session->shape == SKETCH_SHAPE_SLOT_OVERALL ?
                        "第 2 步：另一端最外点（打数字是总长，Tab 切到角度）" :
                        "第 2 步：第二个圆心（打数字是中心距，Tab 切到角度）") :
                   "第 3 步：宽度（到中心线的距离是半径）";
      }
      break;
    case SKETCH_TOOL_SPIRAL:
      tool = "螺旋线";
      hint = "先点中心再点外圈；打数字设置圈数（默认 2）";
      break;
    default:
      break;
  }
  if (session->phase == SKETCH_PHASE_GUIDE) {
    tool = "临时构造线";
    hint = "移动光标定方向，或打角度（度）后回车。Esc 清除全部临时构造线";
  }
  const char *dim = "";
  if (session->dim_mode == SKETCH_DIM_ANGLE) {
    dim = "  尺寸：角度";
  }
  else if (session->dim_mode == SKETCH_DIM_RADIUS) {
    dim = "  尺寸：半径";
  }
  else if (session->dim_mode == SKETCH_DIM_DIAMETER) {
    dim = "  尺寸：直径";
  }
  else if (session->dim_mode == SKETCH_DIM_ANGLE_X) {
    dim = "  尺寸：对 X 轴的角度";
  }
  char typed[NUM_STR_REP_LEN * 4] = "";
  if (hasNumInput(&session->num) || session->live_fields > 0) {
    /* One string per field, #NUM_STR_REP_LEN apart. */
    char fields[NUM_STR_REP_LEN * 3];
    outputNumInput(&session->num, fields, CTX_data_scene(C)->unit);
    if (session->live_fields == 2) {
      const bool line = session_live_like_line(session);
      SNPRINTF(typed,
               "%s%s %s   %s%s %s",
               session->num.idx == 0 ? "▸" : "",
               line ? "长度" : "宽",
               fields,
               session->num.idx == 1 ? "▸" : "",
               line ? "角度" : "高",
               fields + NUM_STR_REP_LEN);
    }
    else if (session->live_fields == 1) {
      SNPRINTF(typed,
               "%s %s",
               (session_is_rect3(session) || session_is_rect_center3(session))          ? "高" :
               session->tool == SKETCH_TOOL_SLOT                                          ? "半径" :
               (session_is_arc_ser(session) || session_is_circle_radius(session))         ? "半径" :
               (session->tool == SKETCH_TOOL_CIRCLE && session->shape != SKETCH_SHAPE_DEFAULT) ? "直径" :
                                                                                            "半径",
               fields);
    }
    else {
      STRNCPY(typed, fields);
    }
  }
  char snap_text[128];
  session_snap_text(session, snap_text, sizeof(snap_text));
  char snap[192];
  if (session->snap_off) {
    STRNCPY(snap, "  · 捕捉关");
  }
  else if (snap_text[0] != '\0') {
    SNPRINTF(snap, "  · 捕捉 %s", snap_text);
  }
  else {
    snap[0] = '\0';
  }
  /* What the blue curves mean, counted from the last freedom measure. */
  char freedom[192] = "";
  if (Sketch *sk = session_sketch(session->ob)) {
    if (int(session->entity_free.size()) == sk->entities_num) {
      int drawn = 0;
      int free_num = 0;
      for (int i = 0; i < sk->entities_num; i++) {
        const SketchEntity &e = sk->entities[i];
        if (e.flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED | SKETCH_ENT_CONSTRUCTION)) {
          continue;
        }
        drawn++;
        free_num += session->entity_free[size_t(i)] ? 1 : 0;
      }
      if (drawn > 0 && free_num == 0) {
        STRNCPY(freedom, "  · 完全约束");
      }
      else if (free_num > 0) {
        SNPRINTF(freedom, "  · 还有 %d 个对象能动（蓝色），自由度 %d", free_num, session->info.dof);
      }
      int conflicts = 0;
      for (int i = 0; i < sk->constraints_num; i++) {
        conflicts += (sk->constraints[i].flag & SKETCH_CONS_CONFLICT) ? 1 : 0;
      }
      if (conflicts > 0) {
        const size_t len = strlen(freedom);
        BLI_snprintf(freedom + len, sizeof(freedom) - len, "  · %d 处冲突（约束 › 下一个冲突）", conflicts);
      }
    }
    BKE_sketch_free(sk);
  }
  char mode[64];
  session_draw_mode_label(C, session, mode, sizeof(mode));
  SNPRINTF(session->status,
           "草图 · %s%s%s  %s%s%s%s%s%s",
           tool,
           mode,
           session->use_3d ? " · 三维" : "",
           session->phase == SKETCH_PHASE_MOVE ? "移动鼠标，左键或回车放下，Esc 或右键取消" :
           session->blocked_note[0] != '\0'    ? session->blocked_note :
                                                 hint,
           dim,
           freedom,
           snap,
           typed[0] ? "  输入 " : "",
           typed);
  session_show_status(C, session);
}

static void session_note(SketchSession *session, const char *text)
{
  SNPRINTF(session->status, "%s", text);
  session->keep_status = true;
}

static float session_curve_span(const Sketch *sk, int ent)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return 0.0f;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    return len_v2v2(sk->points[e.p0].co, sk->points[e.p1].co);
  }
  if (e.type == SKETCH_ENT_ARC && e.radius > 1.0e-6f) {
    return std::fabs(e.sweep) * e.radius;
  }
  SketchCurve c;
  if (ELEM(e.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC) && session_curve(sk, ent, c)) {
    return float(c.length);
  }
  return 0.0f;
}

static float session_fillet_radius(SketchSession *session, const Sketch *sk, int line_a, int line_b)
{
  if (hasNumInput(&session->num) && session->num.val[0] >= 1.0e-5) {
    session->fillet_radius = float(session->num.val[0]);
    return session->fillet_radius;
  }
  if (session->fillet_radius > 1.0e-5f) {
    return session->fillet_radius;
  }
  const float la = session_curve_span(sk, line_a);
  const float lb = session_curve_span(sk, line_b);
  const float shorter = std::min(la > 1.0e-6f ? la : lb, lb > 1.0e-6f ? lb : la);
  return 0.2f * std::max(shorter, 0.0f);
}

static bool session_lines_share_point(const Sketch *sk, int a, int b)
{
  if (a < 0 || b < 0 || a == b || a >= sk->entities_num || b >= sk->entities_num) {
    return false;
  }
  const SketchEntity &ea = sk->entities[a];
  const SketchEntity &eb = sk->entities[b];
  auto ends = [](const SketchEntity &e, int out[2]) -> bool {
    if (e.type == SKETCH_ENT_LINE && e.p0 >= 0 && e.p1 >= 0) {
      out[0] = e.p0;
      out[1] = e.p1;
      return true;
    }
    if (e.type == SKETCH_ENT_ARC && e.p1 >= 0 && e.p2 >= 0) {
      out[0] = e.p1;
      out[1] = e.p2;
      return true;
    }
    return false;
  };
  int a_ids[2], b_ids[2];
  if (!ends(ea, a_ids) || !ends(eb, b_ids)) {
    return false;
  }
  if (!session_idx_ok(sk, a_ids[0]) || !session_idx_ok(sk, a_ids[1]) || !session_idx_ok(sk, b_ids[0]) ||
      !session_idx_ok(sk, b_ids[1]))
  {
    return false;
  }
  return a_ids[0] == b_ids[0] || a_ids[0] == b_ids[1] || a_ids[1] == b_ids[0] || a_ids[1] == b_ids[1];
}

/* In editcurve_sketch_topology.inc. */
static int session_corner_prepare(
    Sketch *sk, int a, const float *xy_a, int b, const float *xy_b, bool cap, int *r_a, int *r_b, const char **r_why);

/** The fillet or chamfer tool's typed number is 0: the two curves only meet (Connect). */
static bool session_corner_typed_zero(const SketchSession *session)
{
  return hasNumInput(&session->num) && session->num.val[0] < 1.0e-5;
}

/**
 * The fillet tool on curves \a line_a and \a line_b, the second clicked at \a xy_b (null when
 * not clicked). Two that do not share an end are extended or trimmed to meet first, keeping the
 * clicked parts; a typed 0 stops there (Connect); two parallel lines get a half circle.
 * \return Where \a line_b is then.
 */
static int session_do_fillet(
    bContext *C, SketchSession *session, Sketch *sk, int line_a, int line_b, const float *xy_b = nullptr)
{
  const int orig_b = line_b;
  if (line_a < 0 || line_b < 0 || line_a >= sk->entities_num || line_b >= sk->entities_num) {
    return line_b;
  }
  const bool zero = session_corner_typed_zero(session);
  const char *why_not = nullptr;
  const float *xy_a = session->fillet_pick_ent == line_a ? session->fillet_pick : nullptr;
  bool joined = false;
  for (const bool end : {false, true}) {
    const int p = session_curve_end_point(sk, line_a, end);
    joined |= p >= 0 && (p == session_curve_end_point(sk, line_b, false) || p == session_curve_end_point(sk, line_b, true));
  }
  if (zero && joined) {
    session_note(session, "这两条已经接在一起：半径 0 不用倒");
    return line_b;
  }
  const int prep = session_corner_prepare(sk, line_a, xy_a, line_b, xy_b, !zero, &line_a, &line_b, &why_not);
  if (prep == 0) {
    char note[192];
    SNPRINTF(note, "%s没做成：%s", zero ? "接到一起" : "倒角", why_not);
    session_note(session, note);
    return orig_b;
  }
  if (prep == 2) {
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, "两条平行线：在两端之间连了半圆（直径是两线间距，较短的那条先延长到和另一条齐），打的半径不用");
    }
    return line_b;
  }
  if (zero) {
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, "已接到一起：两条都延伸或修剪到交点，点过的那段留下（打 0 是 Connect，不倒圆角）");
    }
    return line_b;
  }
  const bool had_radius = session->fillet_radius > 1.0e-5f;
  const bool typed = hasNumInput(&session->num);
  const float requested = session_fillet_radius(session, sk, line_a, line_b);
  float used = requested;
  bool ok = false;
  int why = 2;
  for (int attempt = 0; attempt < 8 && used > 1.0e-4f; attempt++) {
    if (session_fillet_lines(sk, line_a, line_b, used, &why)) {
      ok = true;
      break;
    }
    if (why == 1) {
      break;
    }
    used *= 0.55f;
  }
  if (ok) {
    if (typed || !had_radius) {
      session->fillet_radius = requested;
    }
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      char msg[192];
      if (used < requested - 1.0e-4f) {
        SNPRINTF(msg,
                 "这一处放不下半径 %.3f，已用 %.3f。下一次仍先试 %.3f，打数字可改",
                 requested,
                 used,
                 session->fillet_radius > 1.0e-5f ? session->fillet_radius : requested);
      }
      else {
        SNPRINTF(msg, "已倒角，半径 %.3f。之后不打数字就用这个半径", used);
      }
      session_note(session, msg);
    }
  }
  else if (why == 1) {
    session_note(session, "倒角没做成：两条线的端点没有接在一起。画第二条时把起点吸到第一条的端点上");
  }
  else {
    session_note(session, "倒角没做成：这个夹角里放不下当前半径。先打一个更小的数字，或把两条边拉长一点");
  }
  /* Not stored: the sketch keeps its numbers. */
  return ok ? line_b : orig_b;
}

#include "editcurve_sketch_snap.inc"
#include "editcurve_sketch_c_snap.inc"
#include "editcurve_sketch_draw_modes.inc"

/* In `editcurve_sketch_cv_edit.inc`. */
static Vector<int> session_cv_reenter_points(const SketchSession *session, const Sketch *sk);

static void session_preview_trim(SketchSession *session, const Sketch *sk, const float xy[2], float tol)
{
  session->trim_hot = false;
  const int ent = session_nearest_curve(sk, xy, tol);
  if (ent < 0) {
    return;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    const float *a = sk->points[e.p0].co;
    const float *b = sk->points[e.p1].co;
    std::vector<float> ts;
    for (int i = 0; i < sk->entities_num; i++) {
      if (i == ent || (sk->entities[i].flag & SKETCH_ENT_CONSTRUCTION)) {
        continue;
      }
      const SketchEntity &o = sk->entities[i];
      if (o.type == SKETCH_ENT_LINE && session_idx_ok(sk, o.p0) && session_idx_ok(sk, o.p1)) {
        float t = 0.0f;
        float p[2];
        if (session_trim_cross_line(a, b, sk->points[o.p0].co, sk->points[o.p1].co, &t, p)) {
          ts.push_back(t);
        }
      }
      else if (o.type == SKETCH_ENT_ARC && session_idx_ok(sk, o.p0)) {
        std::vector<float> raw;
        session_line_circle_isect(a, b, sk->points[o.p0].co, o.radius, raw);
        for (float t : raw) {
          const float p[2] = {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t};
          const float ang = std::atan2(p[1] - sk->points[o.p0].co[1], p[0] - sk->points[o.p0].co[0]);
          if (session_angle_on_arc(sk, o, ang)) {
            ts.push_back(t);
          }
        }
      }
    }
    float left = 0.0f;
    float right = 1.0f;
    session->trim_whole = ts.empty();
    if (!ts.empty()) {
      std::sort(ts.begin(), ts.end());
      const float tc = session_line_t(sk, ent, xy);
      for (float t : ts) {
        if (t < tc) {
          left = t;
        }
        else if (t > tc && right > t) {
          right = t;
        }
      }
    }
    session->trim_hot = true;
    session->trim_arc = false;
    session->trim_a[0] = a[0] + (b[0] - a[0]) * left;
    session->trim_a[1] = a[1] + (b[1] - a[1]) * left;
    session->trim_b[0] = a[0] + (b[0] - a[0]) * right;
    session->trim_b[1] = a[1] + (b[1] - a[1]) * right;
    session->trim_z = session_point_local_z(sk->points[e.p0]);
    return;
  }
  if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0) && e.radius > 1.0e-8f) {
    session->trim_hot = true;
    session->trim_arc = true;
    session->trim_whole = true;
    session->trim_center[0] = sk->points[e.p0].co[0];
    session->trim_center[1] = sk->points[e.p0].co[1];
    session->trim_radius = e.radius;
    session->trim_z = session_point_local_z(sk->points[e.p0]);
    if (e.p1 < 0) {
      session->trim_a0 = 0.0f;
      session->trim_sweep = 6.2831853f;
    }
    else if (session_idx_ok(sk, e.p1)) {
      session->trim_a0 = std::atan2(sk->points[e.p1].co[1] - session->trim_center[1],
                                    sk->points[e.p1].co[0] - session->trim_center[0]);
      session->trim_sweep = e.sweep;
    }
  }
}

struct SessionCross {
  float co[2];
  float t;
};

static void session_collect_crossings(const Sketch *sk, int ent, bool infinite, std::vector<SessionCross> &out)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    const float *a = sk->points[e.p0].co;
    const float *b = sk->points[e.p1].co;
    std::vector<float> ts;
    if (infinite) {
      session_line_hits(sk, ent, ts, true);
    }
    else {
      for (int i = 0; i < sk->entities_num; i++) {
        if (i == ent || (sk->entities[i].flag & SKETCH_ENT_CONSTRUCTION)) {
          continue;
        }
        const SketchEntity &o = sk->entities[i];
        if (o.type == SKETCH_ENT_LINE && session_idx_ok(sk, o.p0) && session_idx_ok(sk, o.p1)) {
          float t = 0.0f;
          float p[2];
          if (session_trim_cross_line(a, b, sk->points[o.p0].co, sk->points[o.p1].co, &t, p)) {
            ts.push_back(t);
          }
        }
        else if (o.type == SKETCH_ENT_ARC && session_idx_ok(sk, o.p0) && o.radius > 1.0e-8f) {
          std::vector<float> raw;
          session_line_circle_isect(a, b, sk->points[o.p0].co, o.radius, raw);
          for (float t : raw) {
            const float p[2] = {a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t};
            const float ang = std::atan2(p[1] - sk->points[o.p0].co[1], p[0] - sk->points[o.p0].co[0]);
            if (session_angle_on_arc(sk, o, ang)) {
              ts.push_back(t);
            }
          }
        }
      }
    }
    for (float t : ts) {
      SessionCross hit;
      hit.co[0] = a[0] + (b[0] - a[0]) * t;
      hit.co[1] = a[1] + (b[1] - a[1]) * t;
      hit.t = t;
      out.push_back(hit);
    }
  }
  else if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0) && e.radius > 1.0e-8f) {
    std::vector<float> angs;
    session_collect_circle_angles(sk, ent, angs);
    const float *c = sk->points[e.p0].co;
    for (float ang : angs) {
      if (!session_angle_on_arc(sk, e, ang)) {
        continue;
      }
      SessionCross hit;
      hit.co[0] = c[0] + std::cos(ang) * e.radius;
      hit.co[1] = c[1] + std::sin(ang) * e.radius;
      hit.t = ang;
      out.push_back(hit);
    }
  }
}

static int session_region_at(const Sketch *sk, float x, float y)
{
  SketchRegions *regions = BKE_sketch_regions_planar(sk);
  const int found = (regions != nullptr) ? BKE_sketch_region_at_3d(sk, regions, x, y, 0.0f) : -1;
  BKE_sketch_regions_free(regions);
  return found;
}

static void session_draw_regions(SketchSession *session, const Sketch *sk)
{
  SketchRegions *regions = BKE_sketch_regions_planar(sk);
  if (regions == nullptr) {
    return;
  }
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_NONE);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  const float normal[3] = {0.0f, 0.0f, 1.0f};
  for (int i = 0; i < regions->region_num; i++) {
    /* Triangulate in the region's own plane, then put the flat face back in the sketch. */
    float frame[4][4];
    BKE_sketch_region_basis(regions, i, frame);
    ScanFillContext sf_ctx;
    BLI_scanfill_begin(&sf_ctx);
    int verts = 0;
    const int loop0 = regions->region_loops[i];
    const int loop1 = regions->region_loops[i + 1];
    for (int loop = loop0; loop < loop1; loop++) {
      float poly[1024][2];
      const int n = BKE_sketch_region_loop_sample(sk, regions, loop, poly, 1024);
      if (n < 3) {
        continue;
      }
      sf_ctx.poly_nr++;
      ScanFillVert *first = nullptr;
      ScanFillVert *last = nullptr;
      for (int s = 0; s < n; s++) {
        const float co[3] = {poly[s][0], poly[s][1], 0.0f};
        ScanFillVert *v = BLI_scanfill_vert_add(&sf_ctx, co);
        if (last != nullptr) {
          BLI_scanfill_edge_add(&sf_ctx, last, v);
        }
        else {
          first = v;
        }
        last = v;
        verts++;
      }
      BLI_scanfill_edge_add(&sf_ctx, last, first);
    }
    const int tris = (verts >= 3) ? int(BLI_scanfill_calc_ex(&sf_ctx, BLI_SCANFILL_CALC_HOLES, normal)) : 0;
    if (tris > 0) {
      const bool hot = BKE_sketch_region_is_picked(sk, regions, i);
      immUniformColor4f(hot ? 1.0f : 0.25f, hot ? 0.55f : 0.62f, hot ? 0.12f : 0.95f, hot ? 0.38f : 0.16f);
      immBegin(GPU_PRIM_TRIS, uint(tris * 3));
      for (const ScanFillFace &face : sf_ctx.fillfacebase) {
        for (ScanFillVert *v : {face.v1, face.v2, face.v3}) {
          float lifted[3] = {v->co[0], v->co[1], v->co[2]};
          mul_m4_v3(frame, lifted);
          float world[3];
          session_local_to_world(sk, lifted[0], lifted[1], lifted[2], world);
          immVertex3fv(pos, world);
        }
      }
      immEnd();
    }
    BLI_scanfill_end(&sf_ctx);
  }
  immUnbindProgram();
  GPU_blend(GPU_BLEND_NONE);
  BKE_sketch_regions_free(regions);
  (void)session;
}

/* In editcurve_sketch_plane.inc. */
static void session_draw_plane_frame(const bContext *C,
                                     const SketchSession *session,
                                     const Sketch *sk,
                                     const RegionView3D *rv3d,
                                     uint pos);
static void session_draw_plane_ghost(const SketchSession *session,
                                     const Sketch *sk,
                                     const RegionView3D *rv3d,
                                     uint pos);
static void session_plane_hover(bContext *C, SketchSession *session, const Sketch *sk,
                                const wmEvent *event);
/* In editcurve_sketch_topology.inc. */
static void session_draw_direction(const SketchSession *session,
                                   const Sketch *sk,
                                   const RegionView3D *rv3d,
                                   uint pos);

#include "editcurve_sketch_offset_ui.inc"

/* In editcurve_sketch_c_analysis.inc. */
static void session_draw_c_analysis(const SketchSession *session, const Sketch *sk, const RegionView3D *rv3d, uint pos);
static void session_c_analysis_hover(SketchSession *session, const Sketch *sk, const float xy[2], float tol);
/* In editcurve_sketch_c_shapes.inc and editcurve_sketch_c_conics.inc. */
static bool session_c_shape_preview(const Sketch *sk, const SketchSession *session, uint pos, float z);
static bool session_c_conic_preview(const Sketch *sk, const SketchSession *session, uint pos);
static bool session_c_conic_click(bContext *C, SketchSession *session, Sketch *sk, const float xy[2], float tol);

/**
 * Rectangle from a center, the midpoint of one side, and a cursor that sets the height.
 * \a r_corner is that side's two ends, then the opposite side's two ends. Width is the distance
 * between those sides; height is the length of the side through the midpoint.
 */
static bool session_rect_center3_geom(const float center[2],
                                      const float mid[2],
                                      const float xy[2],
                                      float r_corner[4][2],
                                      float *r_width,
                                      float *r_height)
{
  float u[2] = {mid[0] - center[0], mid[1] - center[1]};
  const float half_w = normalize_v2(u);
  if (half_w < 1.0e-6f) {
    return false;
  }
  const float n[2] = {-u[1], u[0]};
  const float along = (xy[0] - center[0]) * n[0] + (xy[1] - center[1]) * n[1];
  const float half_h = std::fabs(along);
  if (half_h < 1.0e-6f) {
    return false;
  }
  const float mp[2] = {2.0f * center[0] - mid[0], 2.0f * center[1] - mid[1]};
  r_corner[0][0] = mid[0] - n[0] * half_h;
  r_corner[0][1] = mid[1] - n[1] * half_h;
  r_corner[1][0] = mid[0] + n[0] * half_h;
  r_corner[1][1] = mid[1] + n[1] * half_h;
  r_corner[2][0] = mp[0] + n[0] * half_h;
  r_corner[2][1] = mp[1] + n[1] * half_h;
  r_corner[3][0] = mp[0] - n[0] * half_h;
  r_corner[3][1] = mp[1] - n[1] * half_h;
  if (r_width != nullptr) {
    *r_width = 2.0f * half_w;
  }
  if (r_height != nullptr) {
    *r_height = 2.0f * half_h;
  }
  return true;
}

/**
 * Circle of a given radius through \a a and \a b. The center is on the side of the chord opposite
 * the cursor, so the minor arc bulges toward the cursor. Without a typed radius the cursor's
 * distance off the chord is the sagitta. \a r_sweep is the minor arc from \a a to \a b, or a
 * semicircle when the radius equals half the chord. Too small a radius fails.
 */
static bool session_radius_through(const float a[2],
                                   const float b[2],
                                   const float cursor[2],
                                   float typed_radius,
                                   bool has_typed,
                                   float r_center[2],
                                   float *r_radius,
                                   float *r_sweep)
{
  const float dx = b[0] - a[0];
  const float dy = b[1] - a[1];
  const float chord = std::hypot(dx, dy);
  if (chord < 1.0e-6f) {
    return false;
  }
  const float half = 0.5f * chord;
  const float mx = 0.5f * (a[0] + b[0]);
  const float my = 0.5f * (a[1] + b[1]);
  const float nx = -dy / chord;
  const float ny = dx / chord;
  const float side = (cursor[0] - mx) * nx + (cursor[1] - my) * ny;
  float radius = typed_radius;
  if (!has_typed) {
    radius = std::hypot(half, side);
  }
  /* A typed radius a hair under half the chord is the semicircle; only a real shortfall fails. */
  if (!(radius > 0.0f) || radius + 1.0e-4f * std::max(half, 1.0f) < half) {
    return false;
  }
  if (radius < half) {
    radius = half;
  }
  const float h = std::sqrt(std::max(radius * radius - half * half, 0.0f));
  /* Minor-arc bulge is opposite the center. Put the center away from the cursor. */
  const float sgn = (side >= 0.0f) ? -1.0f : 1.0f;
  r_center[0] = mx + nx * h * sgn;
  r_center[1] = my + ny * h * sgn;
  if (r_radius != nullptr) {
    *r_radius = radius;
  }
  if (r_sweep != nullptr) {
    const float a0 = std::atan2(a[1] - r_center[1], a[0] - r_center[0]);
    const float a1 = std::atan2(b[1] - r_center[1], b[0] - r_center[0]);
    float sweep = a1 - a0;
    const float pi = 3.14159265f;
    while (sweep > pi) {
      sweep -= 2.0f * pi;
    }
    while (sweep < -pi) {
      sweep += 2.0f * pi;
    }
    if (h < 1.0e-4f) {
      sweep = (side >= 0.0f) ? -pi : pi;
    }
    *r_sweep = sweep;
  }
  return true;
}

static void session_draw_view(const bContext *C, ARegion *region, void *custom)
{
  SketchSession *session = static_cast<SketchSession *>(custom);
  if (!session_object_alive(C, session->ob)) {
    return;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return;
  }
  session_draw_regions(session, sk);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_line_width(2.0f);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  const float normal[3] = {0.2f, 0.55f, 0.95f};
  const float hot[3] = {1.0f, 0.75f, 0.15f};
  const float construct[3] = {0.62f, 0.62f, 0.68f};
  const float point_col[3] = {1.0f, 0.86f, 0.2f};
  float locked_col[3] = {0.15f, 0.15f, 0.15f};
  ui::theme::get_color_3fv(TH_TEXT, locked_col);
  /* Under the cursor with the select tool: what a click, Delete or G takes. */
  const float hover_col[3] = {0.65f, 0.9f, 1.0f};
  /* Held by the constraint under the cursor or picked, see `editcurve_sketch_cons.inc`. */
  const float cons_col[3] = {0.35f, 0.85f, 1.0f};
  auto cons_hot = [&](int ent) {
    for (const int cons : {session->hover_cons, session->active_cons}) {
      if (cons >= 0 && cons < sk->constraints_num) {
        const SketchConstraint &c = sk->constraints[cons];
        if (c.entity_a == ent || c.entity_b == ent ||
            (BKE_sketch_constraint_pad_entity(c) && c._pad == ent))
        {
          return true;
        }
      }
    }
    return false;
  };
  RegionView3D *rv3d_draw = static_cast<RegionView3D *>(region->regiondata);
  immUniformColor3fv(normal);
  auto draw_cross = [&](const float world[3], float pixels, const float color[3]) {
    const float px = (rv3d_draw != nullptr) ? ED_view3d_pixel_size(rv3d_draw, world) * pixels : 0.05f;
    float right[3] = {rv3d_draw != nullptr ? rv3d_draw->viewinv[0][0] : 1.0f,
                      rv3d_draw != nullptr ? rv3d_draw->viewinv[0][1] : 0.0f,
                      rv3d_draw != nullptr ? rv3d_draw->viewinv[0][2] : 0.0f};
    float up[3] = {rv3d_draw != nullptr ? rv3d_draw->viewinv[1][0] : 0.0f,
                   rv3d_draw != nullptr ? rv3d_draw->viewinv[1][1] : 1.0f,
                   rv3d_draw != nullptr ? rv3d_draw->viewinv[1][2] : 0.0f};
    normalize_v3(right);
    normalize_v3(up);
    mul_v3_fl(right, px);
    mul_v3_fl(up, px);
    float p0[3], p1[3];
    immUniformColor3fv(color);
    immBegin(GPU_PRIM_LINES, 4);
    add_v3_v3v3(p0, world, right);
    sub_v3_v3v3(p1, world, right);
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
    add_v3_v3v3(p0, world, up);
    sub_v3_v3v3(p1, world, up);
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
    immEnd();
  };
  auto draw_x = [&](const float world[3], float pixels, const float color[3]) {
    const float px = (rv3d_draw != nullptr) ? ED_view3d_pixel_size(rv3d_draw, world) * pixels : 0.05f;
    float right[3] = {rv3d_draw != nullptr ? rv3d_draw->viewinv[0][0] : 1.0f,
                      rv3d_draw != nullptr ? rv3d_draw->viewinv[0][1] : 0.0f,
                      rv3d_draw != nullptr ? rv3d_draw->viewinv[0][2] : 0.0f};
    float up[3] = {rv3d_draw != nullptr ? rv3d_draw->viewinv[1][0] : 0.0f,
                   rv3d_draw != nullptr ? rv3d_draw->viewinv[1][1] : 1.0f,
                   rv3d_draw != nullptr ? rv3d_draw->viewinv[1][2] : 0.0f};
    normalize_v3(right);
    normalize_v3(up);
    mul_v3_fl(right, px);
    mul_v3_fl(up, px);
    float diag0[3], diag1[3], p0[3], p1[3];
    add_v3_v3v3(diag0, right, up);
    sub_v3_v3v3(diag1, right, up);
    immUniformColor3fv(color);
    immBegin(GPU_PRIM_LINES, 4);
    add_v3_v3v3(p0, world, diag0);
    sub_v3_v3v3(p1, world, diag0);
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
    add_v3_v3v3(p0, world, diag1);
    sub_v3_v3v3(p1, world, diag1);
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
    immEnd();
  };
  /* The plane frame is the one soft element of this pass: alpha and smoothed lines on, both off
   * again before the sketch geometry, which draws hard. */
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_line_smooth(true);
  session_draw_plane_ghost(session, sk, rv3d_draw, pos);
  session_draw_plane_frame(C, session, sk, rv3d_draw, pos);
  GPU_line_smooth(false);
  GPU_blend(GPU_BLEND_NONE);
  session_draw_snap_under(session, sk, rv3d_draw, pos);
  {
    /* Infinite lines (C4): on across the view, dashed like construction. */
    float origin[3];
    session_local_to_world(sk, 0.0f, 0.0f, 0.0f, origin);
    const float px_inf = (rv3d_draw != nullptr) ? ED_view3d_pixel_size(rv3d_draw, origin) : 0.005f;
    immUniformColor3fv(construct);
    session_draw_infinite_lines(sk, pos, px_inf * 5000.0f, px_inf);
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    const bool construction = (e.flag & SKETCH_ENT_CONSTRUCTION) != 0;
    if (e.flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_HIDDEN)) {
      continue;
    }
    if (cons_hot(i)) {
      immUniformColor3fv(cons_col);
    }
    else if (i == session->active_line || i == session->active_circle || session->sel.contains(i)) {
      immUniformColor3fv(hot);
    }
    else if (i == session->hover_ent && session->tool == SKETCH_TOOL_SELECT && session->phase == 0) {
      immUniformColor3fv(hover_col);
    }
    else if (construction) {
      immUniformColor3fv(construct);
    }
    else {
      const bool known = int(session->entity_free.size()) == sk->entities_num;
      const bool under = !known || session->entity_free[size_t(i)] != 0;
      immUniformColor3fv(under ? normal : locked_col);
    }
    if (e.type == SKETCH_ENT_POINT) {
      float w[3];
      if (session_point_world(sk, e.p0, w)) {
        const bool fixed = e.p0 >= 0 && e.p0 < sk->points_num &&
                           (sk->points[e.p0].flag & SKETCH_POINT_FIXED) == SKETCH_POINT_FIXED;
        const bool known = int(session->point_free.size()) == sk->points_num;
        const bool under = !known || (e.p0 >= 0 && e.p0 < int(session->point_free.size()) &&
                                      session->point_free[size_t(e.p0)] != 0);
        const float *col = cons_hot(i)              ? cons_col :
                           session->sel.contains(i) ? hot :
                           (i == session->hover_ent && session->tool == SKETCH_TOOL_SELECT) ?
                                                      hover_col :
                           construction             ? construct :
                           fixed                    ? point_col :
                           under                    ? normal :
                                                      locked_col;
        draw_cross(w, (construction && !cons_hot(i)) ? 5.0f : 8.0f, col);
      }
    }
    else if (e.type == SKETCH_ENT_LINE) {
      float a[3], b[3];
      if (!session_point_world(sk, e.p0, a) || !session_point_world(sk, e.p1, b)) {
        continue;
      }
      if (!construction) {
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, a);
        immVertex3fv(pos, b);
        immEnd();
      }
      else {
        immBegin(GPU_PRIM_LINES, 8);
        for (int s = 0; s < 4; s++) {
          const float t0 = float(s) / 4.0f;
          const float t1 = (float(s) + 0.45f) / 4.0f;
          float p0[3], p1[3];
          interp_v3_v3v3(p0, a, b, t0);
          interp_v3_v3v3(p1, a, b, t1);
          immVertex3fv(pos, p0);
          immVertex3fv(pos, p1);
        }
        immEnd();
      }
    }
    else if (e.type == SKETCH_ENT_ARC && e.p0 >= 0 && e.p1 < 0 && sk->points != nullptr &&
             e.p0 < sk->points_num)
    {
      const float z = session_point_local_z(sk->points[e.p0]);
      immBegin(GPU_PRIM_LINE_LOOP, 32);
      for (int s = 0; s < 32; s++) {
        const float ang = float(s) / 32.0f * 6.2831853f;
        float w[3];
        session_local_to_world(sk,
                               sk->points[e.p0].co[0] + std::cos(ang) * e.radius,
                               sk->points[e.p0].co[1] + std::sin(ang) * e.radius,
                               z,
                               w);
        immVertex3fv(pos, w);
      }
      immEnd();
    }
    else if (e.type == SKETCH_ENT_ARC && e.p0 >= 0 && e.p1 >= 0 && e.p2 >= 0 &&
             sk->points != nullptr && e.p0 < sk->points_num && e.p1 < sk->points_num &&
             e.p2 < sk->points_num)
    {
      const float z = session_point_local_z(sk->points[e.p0]);
      const float a0 = std::atan2(sk->points[e.p1].co[1] - sk->points[e.p0].co[1],
                                  sk->points[e.p1].co[0] - sk->points[e.p0].co[0]);
      immBegin(GPU_PRIM_LINE_STRIP, 24);
      for (int s = 0; s < 24; s++) {
        const float ang = a0 + e.sweep * float(s) / 23.0f;
        float w[3];
        session_local_to_world(sk,
                               sk->points[e.p0].co[0] + std::cos(ang) * e.radius,
                               sk->points[e.p0].co[1] + std::sin(ang) * e.radius,
                               z,
                               w);
        immVertex3fv(pos, w);
      }
      immEnd();
    }
    else if (e.type == SKETCH_ENT_ELLIPSE && session_idx_ok(sk, e.p0) && e.radius > 1.0e-6f && e.sweep > 1.0e-6f) {
      const float ez = session_point_local_z(sk->points[e.p0]);
      /* The whole ellipse, or the arc of it. */
      SketchCurve c;
      if (BKE_sketch_curve_build(sk, i, c)) {
        const int steps = c.closed() ? 48 : std::max(4, int(std::ceil(48.0 * std::fabs(c.t1 - c.t0) / 6.2831853)));
        immBegin(c.closed() ? GPU_PRIM_LINE_LOOP : GPU_PRIM_LINE_STRIP, uint(c.closed() ? steps : steps + 1));
        for (int s = 0; s < (c.closed() ? steps : steps + 1); s++) {
          const float2 q = session_f2(c.eval(c.at_frac(double(s) / double(steps))));
          float w[3];
          session_local_to_world(sk, q.x, q.y, ez, w);
          immVertex3fv(pos, w);
        }
        immEnd();
      }
    }
    else if (e.type == SKETCH_ENT_CONIC) {
      SketchCurve c;
      if (BKE_sketch_curve_build(sk, i, c)) {
        const float ez = session_point_local_z(sk->points[e.p0]);
        immBegin(GPU_PRIM_LINE_STRIP, 33);
        for (int s = 0; s <= 32; s++) {
          const float2 q = session_f2(c.eval(double(s) / 32.0));
          float w[3];
          session_local_to_world(sk, q.x, q.y, ez, w);
          immVertex3fv(pos, w);
        }
        immEnd();
      }
    }
    else if (session_spline_ok(sk, e)) {
      /* The curve itself, as the result NURBS will have it. */
      const float ez = session_point_local_z(sk->points[sk->extra_pts[e.p0]]);
      const int samples = std::clamp(e.p1 * 16, 32, 512);
      immBegin(GPU_PRIM_LINE_STRIP, uint(samples + 1));
      for (int s = 0; s <= samples; s++) {
        float q[2], w[3];
        session_spline_eval(sk, e, float(s) / float(samples), q);
        session_local_to_world(sk, q[0], q[1], ez, w);
        immVertex3fv(pos, w);
      }
      immEnd();
    }
  }
  float anchor_w[3];
  const bool anchor_ok = session_point_world(sk, session->anchor, anchor_w);
  /* A parabola or hyperbola has no point at its first click (C2). */
  immUniformColor3fv(hot);
  if (session_c_conic_preview(sk, session, pos)) {
  }
  else if (session->hover_ok && anchor_ok && session->phase != 0) {
    const float z = session->use_3d ? session->hover_z :
                                      session_point_local_z(sk->points[session->anchor]);
    float hover_w[3];
    session_local_to_world(sk, session->hover[0], session->hover[1], z, hover_w);
    immUniformColor3fv(hot);
    if (session_c_shape_preview(sk, session, pos, z)) {
      /* Polygon by edge, star, rounded rectangle (C1). */
    }
    else if (session->tool == SKETCH_TOOL_LINE) {
      immBegin(GPU_PRIM_LINES, 2);
      immVertex3fv(pos, anchor_w);
      immVertex3fv(pos, hover_w);
      immEnd();
      RegionView3D *rv3d_px = static_cast<RegionView3D *>(region->regiondata);
      const float px = (rv3d_px != nullptr) ? ED_view3d_pixel_size(rv3d_px, anchor_w) : 0.005f;
      session_draw_mode_line(
          C, session, sk, pos, float2(sk->points[session->anchor].co), float2(session->hover), z, px);
    }
    else if (session_is_arc_ser(session)) {
      if (session->phase <= 1 || !session_idx_ok(sk, session->second)) {
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, anchor_w);
        immVertex3fv(pos, hover_w);
        immEnd();
      }
      else {
        const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
        float center[2], radius = 0.0f, sweep = 0.0f;
        float typed_r = 0.0f;
        bool has_r = false;
        if (hasNumInput(&session->num)) {
          typed_r = std::fabs(session->num.val[0]);
          has_r = typed_r > 1.0e-8f;
        }
        if (session_radius_through(sk->points[session->anchor].co, b, session->hover, typed_r, has_r,
                                   center, &radius, &sweep) &&
            std::fabs(sweep) > 1.0e-4f)
        {
          const float a0 = std::atan2(sk->points[session->anchor].co[1] - center[1],
                                      sk->points[session->anchor].co[0] - center[0]);
          immBegin(GPU_PRIM_LINE_STRIP, 32);
          for (int s = 0; s < 32; s++) {
            const float ang = a0 + sweep * float(s) / 31.0f;
            float w[3];
            session_local_to_world(sk, center[0] + std::cos(ang) * radius, center[1] + std::sin(ang) * radius, z, w);
            immVertex3fv(pos, w);
          }
          immEnd();
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_ARC && session->phase == 1) {
      const float radius = len_v2v2(sk->points[session->anchor].co, session->hover);
      immBegin(GPU_PRIM_LINES, 2);
      immVertex3fv(pos, anchor_w);
      immVertex3fv(pos, hover_w);
      immEnd();
      if (radius > 1.0e-6f) {
        immBegin(GPU_PRIM_LINE_LOOP, 48);
        for (int s = 0; s < 48; s++) {
          const float ang = float(s) / 48.0f * 6.2831853f;
          float w[3];
          session_local_to_world(sk,
                                 sk->points[session->anchor].co[0] + std::cos(ang) * radius,
                                 sk->points[session->anchor].co[1] + std::sin(ang) * radius,
                                 z,
                                 w);
          immVertex3fv(pos, w);
        }
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_ARC && session->phase >= 2 &&
             session_idx_ok(sk, session->second))
    {
      const float *c = sk->points[session->anchor].co;
      const float *spt = sk->points[session->second].co;
      const float radius = std::max(len_v2v2(c, spt), 1.0e-4f);
      const float a0 = std::atan2(spt[1] - c[1], spt[0] - c[0]);
      float sweep = std::atan2(session->hover[1] - c[1], session->hover[0] - c[0]) - a0;
      if (sweep > 3.14159265f) {
        sweep -= 6.2831853f;
      }
      if (sweep < -3.14159265f) {
        sweep += 6.2831853f;
      }
      float start_w[3], end_w[3];
      session_local_to_world(sk, spt[0], spt[1], z, start_w);
      session_local_to_world(sk,
                             c[0] + std::cos(a0 + sweep) * radius,
                             c[1] + std::sin(a0 + sweep) * radius,
                             z,
                             end_w);
      immBegin(GPU_PRIM_LINES, 4);
      immVertex3fv(pos, anchor_w);
      immVertex3fv(pos, start_w);
      immVertex3fv(pos, anchor_w);
      immVertex3fv(pos, end_w);
      immEnd();
      immBegin(GPU_PRIM_LINE_STRIP, 32);
      for (int s = 0; s < 32; s++) {
        const float ang = a0 + sweep * float(s) / 31.0f;
        float w[3];
        session_local_to_world(sk, c[0] + std::cos(ang) * radius, c[1] + std::sin(ang) * radius, z, w);
        immVertex3fv(pos, w);
      }
      immEnd();
    }
    else if (session->tool == SKETCH_TOOL_CIRCLE) {
      const float *a = sk->points[session->anchor].co;
      float center[2] = {a[0], a[1]};
      float radius = len_v2v2(a, session->hover);
      bool ok = true;
      if (session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
        center[0] = 0.5f * (a[0] + session->hover[0]);
        center[1] = 0.5f * (a[1] + session->hover[1]);
        radius *= 0.5f;
      }
      else if (session->shape == SKETCH_SHAPE_CIRCLE_RADIUS) {
        if (session->phase >= 2 && session_idx_ok(sk, session->second)) {
          const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
          float typed_r = 0.0f;
          bool has_r = false;
          if (hasNumInput(&session->num)) {
            typed_r = std::fabs(session->num.val[0]);
            has_r = typed_r > 1.0e-8f;
          }
          float sweep = 0.0f;
          ok = session_radius_through(a, b, session->hover, typed_r, has_r, center, &radius, &sweep);
        }
        else {
          ok = false;
          immBegin(GPU_PRIM_LINES, 2);
          immVertex3fv(pos, anchor_w);
          immVertex3fv(pos, hover_w);
          immEnd();
        }
      }
      else if (session->shape == SKETCH_SHAPE_3POINT) {
        if (session->phase >= 2 && session_idx_ok(sk, session->second)) {
          const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
          ok = session_circle_through(a, b, session->hover, center, &radius);
        }
        else {
          /* Only the chord so far. */
          ok = false;
          immBegin(GPU_PRIM_LINES, 2);
          immVertex3fv(pos, anchor_w);
          immVertex3fv(pos, hover_w);
          immEnd();
        }
      }
      if (ok && radius > 1.0e-6f) {
        immBegin(GPU_PRIM_LINE_LOOP, 48);
        for (int s = 0; s < 48; s++) {
          const float ang = float(s) / 48.0f * 6.2831853f;
          float w[3];
          session_local_to_world(sk, center[0] + std::cos(ang) * radius, center[1] + std::sin(ang) * radius, z, w);
          immVertex3fv(pos, w);
        }
        immEnd();
      }
    }
    else if (session_is_rect_center3(session)) {
      const float *cxy = sk->points[session->anchor].co;
      if (session->phase >= 2 && session_idx_ok(sk, session->second)) {
        float corner[4][2];
        if (session_rect_center3_geom(cxy, sk->points[session->second].co, session->hover, corner, nullptr, nullptr)) {
          immBegin(GPU_PRIM_LINE_LOOP, 4);
          for (int s = 0; s < 4; s++) {
            float w[3];
            session_local_to_world(sk, corner[s][0], corner[s][1], z, w);
            immVertex3fv(pos, w);
          }
          immEnd();
        }
      }
      else {
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, anchor_w);
        immVertex3fv(pos, hover_w);
        immEnd();
      }
    }
    else if (session_is_rect3(session) || session_is_parallelogram(session)) {
      const float *a = sk->points[session->anchor].co;
      if (session->phase >= 2 && session_idx_ok(sk, session->second)) {
        const float *b = sk->points[session->second].co;
        float c_xy[2] = {session->hover[0], session->hover[1]};
        float d_xy[2];
        if (session_is_rect3(session)) {
          float u[2] = {b[0] - a[0], b[1] - a[1]};
          normalize_v2(u);
          const float n[2] = {-u[1], u[0]};
          const float h = (session->hover[0] - b[0]) * n[0] + (session->hover[1] - b[1]) * n[1];
          c_xy[0] = b[0] + n[0] * h;
          c_xy[1] = b[1] + n[1] * h;
          d_xy[0] = a[0] + n[0] * h;
          d_xy[1] = a[1] + n[1] * h;
        }
        else {
          d_xy[0] = a[0] + c_xy[0] - b[0];
          d_xy[1] = a[1] + c_xy[1] - b[1];
        }
        float c[4][3];
        session_local_to_world(sk, a[0], a[1], z, c[0]);
        session_local_to_world(sk, b[0], b[1], z, c[1]);
        session_local_to_world(sk, c_xy[0], c_xy[1], z, c[2]);
        session_local_to_world(sk, d_xy[0], d_xy[1], z, c[3]);
        immBegin(GPU_PRIM_LINE_LOOP, 4);
        for (int s = 0; s < 4; s++) {
          immVertex3fv(pos, c[s]);
        }
        immEnd();
      }
      else {
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, anchor_w);
        immVertex3fv(pos, hover_w);
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_RECT) {
      const float *a = sk->points[session->anchor].co;
      /* From the center the opposite corner mirrors the cursor. */
      const bool from_center = session->shape == SKETCH_SHAPE_CENTER_OR_2POINT;
      const float lo[2] = {from_center ? 2.0f * a[0] - session->hover[0] : a[0],
                           from_center ? 2.0f * a[1] - session->hover[1] : a[1]};
      float c[4][3];
      session_local_to_world(sk, lo[0], lo[1], z, c[0]);
      session_local_to_world(sk, session->hover[0], lo[1], z, c[1]);
      session_local_to_world(sk, session->hover[0], session->hover[1], z, c[2]);
      session_local_to_world(sk, lo[0], session->hover[1], z, c[3]);
      immBegin(GPU_PRIM_LINE_LOOP, 4);
      for (int s = 0; s < 4; s++) {
        immVertex3fv(pos, c[s]);
      }
      immEnd();
    }
    else if (session->tool == SKETCH_TOOL_SPLINE && session_draw_mode(C) != SKETCH_DRAW_PLAIN) {
      /* A drawing mode: the whole curve with its images, the images dashed (33.2). */
      Vector<float2> pts;
      for (const int p : session->spline_pts) {
        if (session_idx_ok(sk, p)) {
          pts.append(float2(sk->points[p].co));
        }
      }
      if (pts.is_empty() || math::distance(pts.last(), float2(session->hover)) > 1.0e-6f) {
        pts.append(float2(session->hover[0], session->hover[1]));
      }
      RegionView3D *rv3d_px = static_cast<RegionView3D *>(region->regiondata);
      const float px = (rv3d_px != nullptr) ? ED_view3d_pixel_size(rv3d_px, anchor_w) : 0.005f;
      session_draw_mode_curve(C, session, sk, pos, pts, session->shape == SKETCH_SHAPE_CENTER_OR_2POINT, z, px);
    }
    else if (session->tool == SKETCH_TOOL_SPLINE) {
      /* The curve so far with the cursor as its next point; going on from a curve, all of it. */
      Vector<float2> pts;
      const Vector<int> before = session_cv_reenter_points(session, sk);
      for (int k = 0; k + 1 < before.size(); k++) {
        pts.append(float2(sk->points[before[k]].co));
      }
      for (const int p : session->spline_pts) {
        if (session_idx_ok(sk, p)) {
          pts.append(float2(sk->points[p].co));
        }
      }
 /* Back at the first point: the curve closes. */
      const bool closing = pts.size() >= 3 &&
                           len_v2v2(pts.first(), session->hover) <= session->last_tol;
      if (!closing) {
        pts.append(float2(session->hover[0], session->hover[1]));
      }
      const int n = int(pts.size());
      const int samples = std::clamp(n * 16, 16, 512);
      SketchCurve periodic;
      if (closing && session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
        /* An even periodic cubic of the clicked controls. */
        periodic.type = SKETCH_CURVE_SPLINE;
        periodic.degree = std::min(3, n - 1);
        for (int k = 0; k < n + periodic.degree; k++) {
          periodic.cp.append(double2(pts[k % n].x, pts[k % n].y));
        }
        for (int k = 0; k < n + 2 * periodic.degree + 1; k++) {
          periodic.knots.append(double(k - periodic.degree) / double(n));
        }
        periodic.periodic = true;
        periodic.update();
      }
      immBegin(GPU_PRIM_LINE_STRIP, uint(samples + 1));
      for (int s = 0; s <= samples; s++) {
        const float t = float(s) / float(samples);
        float2 q(0.0f);
        if (closing && session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
          q = session_f2(periodic.eval(double(t)));
        }
        else if (session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
          double basis[64];
          if (n <= 64 && BKE_sketch_spline_basis(n, std::min(4, n), double(t), basis)) {
            for (int k = 0; k < n; k++) {
              q += pts[k] * float(basis[k]);
            }
          }
        }
        else if (closing) {
          /* Catmull-Rom round the closed polygon. */
          const float u = t * float(n);
          const int i = std::min(int(u), n - 1);
          const float f = u - float(i);
          const float2 p0 = pts[(i - 1 + n) % n];
          const float2 p1 = pts[i];
          const float2 p2 = pts[(i + 1) % n];
          const float2 p3 = pts[(i + 2) % n];
          q = 0.5f * ((2.0f * p1) + (p2 - p0) * f + (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * f * f +
                      (3.0f * p1 - p0 - 3.0f * p2 + p3) * f * f * f);
        }
        else {
          /* Catmull-Rom through the points; the finished curve is close to it. */
          const float u = t * float(n - 1);
          const int i = std::min(int(u), n - 2);
          const float f = u - float(i);
          const float2 p0 = pts[std::max(i - 1, 0)];
          const float2 p1 = pts[i];
          const float2 p2 = pts[i + 1];
          const float2 p3 = pts[std::min(i + 2, n - 1)];
          q = 0.5f * ((2.0f * p1) + (p2 - p0) * f + (2.0f * p0 - 5.0f * p1 + 4.0f * p2 - p3) * f * f +
                      (3.0f * p1 - p0 - 3.0f * p2 + p3) * f * f * f);
        }
        float w[3];
        session_local_to_world(sk, q.x, q.y, z, w);
        immVertex3fv(pos, w);
      }
      immEnd();
    }
    else if (session->tool == SKETCH_TOOL_SLOT) {
      const float *a = sk->points[session->anchor].co;
      if (session_is_slot_arc(session)) {
        const auto draw_arc = [&](const float center[2], const float radius, const float angle, const float sweep) {
          if (radius <= 1.0e-6f || std::fabs(sweep) <= 1.0e-6f) {
            return;
          }
          immBegin(GPU_PRIM_LINE_STRIP, 25);
          for (int s = 0; s <= 24; s++) {
            const float t = float(s) / 24.0f;
            float w[3];
            session_local_to_world(sk,
                                   center[0] + std::cos(angle + sweep * t) * radius,
                                   center[1] + std::sin(angle + sweep * t) * radius,
                                   z,
                                   w);
            immVertex3fv(pos, w);
          }
          immEnd();
        };
        if (session->phase >= 3 && session_idx_ok(sk, session->ellipse_arc_ent)) {
          const SketchEntity path = sk->entities[session->ellipse_arc_ent];
          const float *center = sk->points[path.p0].co;
          const float *start = sk->points[path.p1].co;
          const float *end = sk->points[path.p2].co;
          const float a0 = std::atan2(start[1] - center[1], start[0] - center[0]);
          const float a1 = a0 + path.sweep;
          const float width = std::fabs(len_v2v2(center, session->hover) - path.radius);
          if (width > 1.0e-5f && width < path.radius) {
            const float sign = path.sweep > 0.0f ? 1.0f : -1.0f;
            draw_arc(center, path.radius + width, a0, path.sweep);
            draw_arc(center, path.radius - width, a1, -path.sweep);
            draw_arc(end, width, a1, sign * 3.14159265f);
            draw_arc(start, width, a0 + 3.14159265f, sign * 3.14159265f);
          }
        }
        else if (session->phase == 2 && session_idx_ok(sk, session->second)) {
          float center[2];
          float radius = 0.0f;
          float sweep = 0.0f;
          const float *start = sk->points[session->shape == SKETCH_SHAPE_SLOT_ARC3 ?
                                               session->anchor :
                                               session->second]
                                   .co;
          if (session->shape == SKETCH_SHAPE_SLOT_ARC3) {
            const float *end = sk->points[session->second].co;
            if (session_circle_through(start, end, session->hover, center, &radius)) {
              sweep = session_sweep_via(center, start, end, session->hover);
              draw_arc(center, radius, std::atan2(start[1] - center[1], start[0] - center[0]), sweep);
            }
          }
          else {
            const float *c = sk->points[session->anchor].co;
            radius = len_v2v2(c, start);
            const float angle = std::atan2(start[1] - c[1], start[0] - c[0]);
            const float end_angle = std::atan2(session->hover[1] - c[1], session->hover[0] - c[0]);
            sweep = session_wrap_tau(end_angle - angle);
            draw_arc(c, radius, angle, sweep);
          }
        }
        else {
          immBegin(GPU_PRIM_LINES, 2);
          immVertex3fv(pos, anchor_w);
          immVertex3fv(pos, hover_w);
          immEnd();
        }
      }
      else if (session->phase >= 2 && session_idx_ok(sk, session->second)) {
        const float *b = sk->points[session->second].co;
        float d[2] = {b[0] - a[0], b[1] - a[1]};
        const float distance = normalize_v2(d);
        const float n[2] = {-d[1], d[0]};
        const float r = std::fabs((session->hover[0] - a[0]) * n[0] + (session->hover[1] - a[1]) * n[1]);
        float outer_a[2], outer_b[2], c1[2], c2[2], half_span;
        if (session->shape == SKETCH_SHAPE_SLOT_OVERALL) {
          copy_v2_v2(outer_a, a);
          copy_v2_v2(outer_b, b);
          half_span = distance * 0.5f;
          c1[0] = a[0] + d[0] * r;
          c1[1] = a[1] + d[1] * r;
          c2[0] = b[0] - d[0] * r;
          c2[1] = b[1] - d[1] * r;
        }
        else if (session->shape == SKETCH_SHAPE_SLOT_CENTERED) {
          half_span = distance;
          outer_a[0] = a[0] - d[0] * half_span;
          outer_a[1] = a[1] - d[1] * half_span;
          outer_b[0] = a[0] + d[0] * half_span;
          outer_b[1] = a[1] + d[1] * half_span;
          c1[0] = a[0] - d[0] * (half_span - r);
          c1[1] = a[1] - d[1] * (half_span - r);
          c2[0] = a[0] + d[0] * (half_span - r);
          c2[1] = a[1] + d[1] * (half_span - r);
        }
        else {
          copy_v2_v2(c1, a);
          copy_v2_v2(c2, b);
          half_span = distance * 0.5f + r;
          outer_a[0] = a[0] - d[0] * r;
          outer_a[1] = a[1] - d[1] * r;
          outer_b[0] = b[0] + d[0] * r;
          outer_b[1] = b[1] + d[1] * r;
        }
        const float start_angle = std::atan2(n[1], n[0]);
        if (r < half_span) {
          immBegin(GPU_PRIM_LINE_LOOP, 64);
          for (int s = 0; s < 64; s++) {
            /* The far half circle round c2, then the near one round c1. */
            const bool far = s < 32;
            const float t = float(far ? s : s - 32) / 31.0f;
            const float ang = start_angle - t * 3.14159265f + (far ? 0.0f : 3.14159265f);
            const float *c = far ? c2 : c1;
            float w[3];
            session_local_to_world(sk, c[0] + std::cos(ang) * r, c[1] + std::sin(ang) * r, z, w);
            immVertex3fv(pos, w);
          }
          immEnd();
        }
        float wa[3], wb[3];
        session_local_to_world(sk, outer_a[0], outer_a[1], z, wa);
        session_local_to_world(sk, outer_b[0], outer_b[1], z, wb);
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, wa);
        immVertex3fv(pos, wb);
        immEnd();
      }
      else if (session->shape == SKETCH_SHAPE_SLOT_CENTERED && session->phase == 1) {
        float d[2] = {session->hover[0] - a[0], session->hover[1] - a[1]};
        const float len = normalize_v2(d);
        float wa[3], wb[3];
        session_local_to_world(sk, a[0] - d[0] * len, a[1] - d[1] * len, z, wa);
        session_local_to_world(sk, a[0] + d[0] * len, a[1] + d[1] * len, z, wb);
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, wa);
        immVertex3fv(pos, wb);
        immEnd();
      }
      else {
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, anchor_w);
        immVertex3fv(pos, hover_w);
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_ELLIPSE) {
      const float *c = sk->points[session->anchor].co;
      if (session_is_ellipse_corner(session)) {
        const float x0 = c[0];
        const float y0 = c[1];
        const float x1 = session->hover[0];
        const float y1 = session->hover[1];
        const float rx = 0.5f * std::fabs(x1 - x0);
        const float ry = 0.5f * std::fabs(y1 - y0);
        const float cx = 0.5f * (x0 + x1);
        const float cy = 0.5f * (y0 + y1);
        float box[4][3];
        session_local_to_world(sk, x0, y0, z, box[0]);
        session_local_to_world(sk, x1, y0, z, box[1]);
        session_local_to_world(sk, x1, y1, z, box[2]);
        session_local_to_world(sk, x0, y1, z, box[3]);
        immBegin(GPU_PRIM_LINE_LOOP, 4);
        for (int s = 0; s < 4; s++) {
          immVertex3fv(pos, box[s]);
        }
        immEnd();
        if (rx > 1.0e-6f && ry > 1.0e-6f) {
          const float midc[2] = {cx, cy};
          immBegin(GPU_PRIM_LINE_LOOP, 48);
          for (int s = 0; s < 48; s++) {
            float q[2], w[3];
            session_ellipse_at(midc, rx, ry, 0.0f, float(s) / 48.0f * 6.2831853f, q);
            session_local_to_world(sk, q[0], q[1], z, w);
            immVertex3fv(pos, w);
          }
          immEnd();
        }
      }
      else if (session_is_ellipse_arc(session) && session->phase >= 3 &&
          session->ellipse_arc_ent >= 0 && session->ellipse_arc_ent < sk->entities_num)
      {
        const SketchEntity &e = sk->entities[session->ellipse_arc_ent];
        const float rot = session_ellipse_rot(e);
        if (session->phase == 4 && session_idx_ok(sk, session->second)) {
          const float *start = sk->points[session->second].co;
          const float t0 = session_ellipse_param(c, e.radius, e.sweep, rot, start);
          const float t1 = session_ellipse_param(c, e.radius, e.sweep, rot, session->hover);
          float sweep = t1 - t0;
          if (sweep <= 1.0e-4f) {
            sweep += 6.2831853f;
          }
          immBegin(GPU_PRIM_LINE_STRIP, 33);
          for (int s = 0; s <= 32; s++) {
            float q[2], w[3];
            session_ellipse_at(c, e.radius, e.sweep, rot, t0 + sweep * float(s) / 32.0f, q);
            session_local_to_world(sk, q[0], q[1], z, w);
            immVertex3fv(pos, w);
          }
          immEnd();
        }
        else {
          immBegin(GPU_PRIM_LINE_LOOP, 48);
          for (int s = 0; s < 48; s++) {
            float q[2], w[3];
            session_ellipse_at(c, e.radius, e.sweep, rot, float(s) / 48.0f * 6.2831853f, q);
            session_local_to_world(sk, q[0], q[1], z, w);
            immVertex3fv(pos, w);
          }
          immEnd();
        }
      }
      else if (session->phase >= 2 && session_idx_ok(sk, session->second)) {
        const float *m = sk->points[session->second].co;
        const float rx = len_v2v2(c, m);
        const float rot = std::atan2(m[1] - c[1], m[0] - c[0]);
        const float ry = std::fabs((session->hover[0] - c[0]) * -std::sin(rot) +
                                   (session->hover[1] - c[1]) * std::cos(rot));
        if (rx > 1.0e-6f && ry > 1.0e-6f) {
          immBegin(GPU_PRIM_LINE_LOOP, 48);
          for (int s = 0; s < 48; s++) {
            float q[2], w[3];
            session_ellipse_at(c, rx, ry, rot, float(s) / 48.0f * 6.2831853f, q);
            session_local_to_world(sk, q[0], q[1], z, w);
            immVertex3fv(pos, w);
          }
          immEnd();
        }
      }
      else {
        /* The major axis so far. */
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, anchor_w);
        immVertex3fv(pos, hover_w);
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_POLYGON) {
      int sides = 6;
      if (hasNumInput(&session->num)) {
        sides = std::clamp(int(session->num.val[0] + 0.5), 3, 24);
      }
      const bool outside = session->shape == SKETCH_SHAPE_CENTER_OR_2POINT;
      const float half = 3.14159265f / float(sides);
      const float radius = len_v2v2(sk->points[session->anchor].co, session->hover) /
                           (outside ? std::cos(half) : 1.0f);
      if (radius > 1.0e-6f) {
        const float a0 = std::atan2(session->hover[1] - sk->points[session->anchor].co[1],
                                    session->hover[0] - sk->points[session->anchor].co[0]) -
                         (outside ? half : 0.0f);
        immBegin(GPU_PRIM_LINE_LOOP, sides);
        for (int s = 0; s < sides; s++) {
          const float ang = a0 + float(s) / float(sides) * 6.2831853f;
          float w[3];
          session_local_to_world(sk,
                                 sk->points[session->anchor].co[0] + std::cos(ang) * radius,
                                 sk->points[session->anchor].co[1] + std::sin(ang) * radius,
                                 z,
                                 w);
          immVertex3fv(pos, w);
        }
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_CONIC && session->phase == 1) {
      immBegin(GPU_PRIM_LINES, 2);
      immVertex3fv(pos, anchor_w);
      immVertex3fv(pos, hover_w);
      immEnd();
    }
    else if (session->tool == SKETCH_TOOL_CONIC && session->phase >= 2 && session_idx_ok(sk, session->second)) {
      /* The conic so far, the cursor as its shoulder, and its control polygon. */
      SketchCurve c;
      c.type = SKETCH_CURVE_SPLINE;
      c.degree = 2;
      c.cp = {double2(sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]),
              double2(session->hover[0], session->hover[1]),
              double2(sk->points[session->second].co[0], sk->points[session->second].co[1])};
      c.w = {1.0, session_conic_weight(session_conic_rho(session)), 1.0};
      c.knots = {0.0, 0.0, 0.0, 1.0, 1.0, 1.0};
      c.update();
      immBegin(GPU_PRIM_LINE_STRIP, 33);
      for (int s = 0; s <= 32; s++) {
        const double2 q = c.eval(double(s) / 32.0);
        float w[3];
        session_local_to_world(sk, float(q.x), float(q.y), z, w);
        immVertex3fv(pos, w);
      }
      immEnd();
      float second_w[3];
      if (session_point_world(sk, session->second, second_w)) {
        immBegin(GPU_PRIM_LINE_STRIP, 3);
        immVertex3fv(pos, anchor_w);
        immVertex3fv(pos, hover_w);
        immVertex3fv(pos, second_w);
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_ARC3 && session->phase == 1) {
      immBegin(GPU_PRIM_LINES, 2);
      immVertex3fv(pos, anchor_w);
      immVertex3fv(pos, hover_w);
      immEnd();
    }
    else if (session->tool == SKETCH_TOOL_ARC3 && session->phase >= 2 && session_idx_ok(sk, session->second)) {
      float center[2];
      float radius = 0.0f;
      const float a[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
      const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
      if (session_circle_through(a, b, session->hover, center, &radius)) {
        const float sweep = session_sweep_via(center, a, b, session->hover);
        const float a0 = std::atan2(a[1] - center[1], a[0] - center[0]);
        immBegin(GPU_PRIM_LINE_STRIP, 32);
        for (int s = 0; s < 32; s++) {
          const float ang = a0 + sweep * float(s) / 31.0f;
          float w[3];
          session_local_to_world(sk, center[0] + std::cos(ang) * radius, center[1] + std::sin(ang) * radius, z, w);
          immVertex3fv(pos, w);
        }
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_TARC && session->phase >= 1 && session->active_line >= 0) {
      float center[2];
      float radius = 0.0f;
      float sweep = 0.0f;
      if (session_tangent_arc_geom(
              sk, session->active_line, session->anchor, session->hover, center, &radius, &sweep))
      {
        const float a0 = std::atan2(sk->points[session->anchor].co[1] - center[1],
                                    sk->points[session->anchor].co[0] - center[0]);
        immBegin(GPU_PRIM_LINE_STRIP, 32);
        for (int s = 0; s < 32; s++) {
          const float ang = a0 + sweep * float(s) / 31.0f;
          float w[3];
          session_local_to_world(sk, center[0] + std::cos(ang) * radius, center[1] + std::sin(ang) * radius, z, w);
          immVertex3fv(pos, w);
        }
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_SPIRAL) {
      const float radius = len_v2v2(sk->points[session->anchor].co, session->hover);
      if (radius > 1.0e-6f) {
        const int turns = hasNumInput(&session->num) ?
                              std::clamp(int(std::lround(session->num.val[0])), 1, 32) :
                              2;
        const int segments = turns * 18;
        immBegin(GPU_PRIM_LINE_STRIP, segments + 1);
        for (int s = 0; s <= segments; s++) {
          const float t = float(s) / float(segments);
          const float ang = t * float(turns) * 6.2831853f;
          const float rad = t * radius;
          float w[3];
          session_local_to_world(sk,
                                 sk->points[session->anchor].co[0] + std::cos(ang) * rad,
                                 sk->points[session->anchor].co[1] + std::sin(ang) * rad,
                                 z,
                                 w);
          immVertex3fv(pos, w);
        }
        immEnd();
      }
    }
    else if (session->tool == SKETCH_TOOL_BRIDGE) {
      immBegin(GPU_PRIM_LINES, 2);
      immVertex3fv(pos, anchor_w);
      immVertex3fv(pos, hover_w);
      immEnd();
    }
  }
  if (anchor_ok) {
    RegionView3D *rv3d = static_cast<RegionView3D *>(region->regiondata);
    const float px = (rv3d != nullptr) ? ED_view3d_pixel_size(rv3d, anchor_w) * 6.0f : 0.04f;
    float right[3] = {rv3d != nullptr ? rv3d->viewinv[0][0] : 1.0f,
                      rv3d != nullptr ? rv3d->viewinv[0][1] : 0.0f,
                      rv3d != nullptr ? rv3d->viewinv[0][2] : 0.0f};
    float up[3] = {rv3d != nullptr ? rv3d->viewinv[1][0] : 0.0f,
                   rv3d != nullptr ? rv3d->viewinv[1][1] : 1.0f,
                   rv3d != nullptr ? rv3d->viewinv[1][2] : 0.0f};
    normalize_v3(right);
    normalize_v3(up);
    mul_v3_fl(right, px);
    mul_v3_fl(up, px);
    float p0[3], p1[3];
    const float mark[3] = {0.2f, 0.9f, 0.45f};
    immUniformColor3fv(mark);
    immBegin(GPU_PRIM_LINES, 4);
    add_v3_v3v3(p0, anchor_w, right);
    sub_v3_v3v3(p1, anchor_w, right);
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
    add_v3_v3v3(p0, anchor_w, up);
    sub_v3_v3v3(p1, anchor_w, up);
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
    immEnd();
  }
  if (session->hover_ok) {
    float w[3];
    session_local_to_world(
        sk, session->hover[0], session->hover[1], session->use_3d ? session->hover_z : 0.0f, w);
    RegionView3D *rv3d = static_cast<RegionView3D *>(region->regiondata);
    const float px = (rv3d != nullptr) ? ED_view3d_pixel_size(rv3d, w) * 8.0f : 0.05f;
    float right[3] = {rv3d != nullptr ? rv3d->viewinv[0][0] : 1.0f,
                      rv3d != nullptr ? rv3d->viewinv[0][1] : 0.0f,
                      rv3d != nullptr ? rv3d->viewinv[0][2] : 0.0f};
    float up[3] = {rv3d != nullptr ? rv3d->viewinv[1][0] : 0.0f,
                   rv3d != nullptr ? rv3d->viewinv[1][1] : 1.0f,
                   rv3d != nullptr ? rv3d->viewinv[1][2] : 0.0f};
    normalize_v3(right);
    normalize_v3(up);
    mul_v3_fl(right, px);
    mul_v3_fl(up, px);
    float p0[3], p1[3];
    immUniformColor3fv(hot);
    immBegin(GPU_PRIM_LINES, 4);
    add_v3_v3v3(p0, w, right);
    sub_v3_v3v3(p1, w, right);
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
    add_v3_v3v3(p0, w, up);
    sub_v3_v3v3(p1, w, up);
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
    immEnd();
  }
  session_draw_snap_over(session, sk, rv3d_draw, pos);
  if (ELEM(session->tool, SKETCH_TOOL_TRIM, SKETCH_TOOL_EXTEND, SKETCH_TOOL_SPLIT)) {
    const float xcol[3] = {1.0f, 0.28f, 0.2f};
    const float span_col[3] = {1.0f, 0.55f, 0.12f};
    const float zdraw = session->use_3d ? session->hover_z : 0.0f;
    std::vector<SessionCross> shown;
    auto already = [&](const float co[2]) {
      for (const SessionCross &old : shown) {
        if (len_v2v2(old.co, co) < 1.0e-4f) {
          return true;
        }
      }
      return false;
    };
    GPU_line_width(1.0f);
    for (int i = 0; i < sk->entities_num; i++) {
      if (sk->entities[i].flag & SKETCH_ENT_CONSTRUCTION) {
        continue;
      }
      std::vector<SessionCross> hits;
      session_collect_crossings(sk, i, false, hits);
      for (const SessionCross &hit : hits) {
        if (already(hit.co)) {
          continue;
        }
        shown.push_back(hit);
        float w[3];
        session_local_to_world(sk, hit.co[0], hit.co[1], zdraw, w);
        draw_x(w, 4.5f, xcol);
      }
    }
    if (session->hover_ok) {
      float hover_w[3];
      session_local_to_world(sk, session->hover[0], session->hover[1], zdraw, hover_w);
      const float tol = (rv3d_draw != nullptr) ?
                            std::max(ED_view3d_pixel_size(rv3d_draw, hover_w) * 22.0f, 1.0e-4f) :
                            0.08f;
      const int ent = session_nearest_curve(sk, session->hover, tol);
      if (ent >= 0 && sk->entities[ent].type == SKETCH_ENT_LINE && session_idx_ok(sk, sk->entities[ent].p0) &&
          session_idx_ok(sk, sk->entities[ent].p1))
      {
        const bool extend = session->tool == SKETCH_TOOL_EXTEND;
        std::vector<SessionCross> hits;
        session_collect_crossings(sk, ent, extend, hits);
        const float *a = sk->points[sk->entities[ent].p0].co;
        const float *b = sk->points[sk->entities[ent].p1].co;
        const float dx = b[0] - a[0];
        const float dy = b[1] - a[1];
        const float len2 = dx * dx + dy * dy;
        const float tclick = (len2 > 1.0e-12f) ?
                                 ((session->hover[0] - a[0]) * dx + (session->hover[1] - a[1]) * dy) / len2 :
                                 0.0f;
        if (extend) {
          const bool forward = tclick >= 0.5f;
          float best_t = tclick;
          float best_abs = 1.0e30f;
          for (const SessionCross &hit : hits) {
            const bool side = forward ? (hit.t > 1.0f + 1.0e-4f) : (hit.t < -1.0e-4f);
            if (!side) {
              continue;
            }
            if (std::fabs(hit.t - tclick) < best_abs) {
              best_t = hit.t;
              best_abs = std::fabs(hit.t - tclick);
            }
            if (!already(hit.co)) {
              shown.push_back(hit);
              float w[3];
              session_local_to_world(sk, hit.co[0], hit.co[1], zdraw, w);
              draw_x(w, 4.5f, xcol);
            }
          }
          if (best_abs < 1.0e29f) {
            float end_w[3], far_w[3];
            session_point_world(sk, forward ? sk->entities[ent].p1 : sk->entities[ent].p0, end_w);
            session_local_to_world(sk, a[0] + dx * best_t, a[1] + dy * best_t, zdraw, far_w);
            immUniformColor3fv(span_col);
            immBegin(GPU_PRIM_LINES, 6);
            for (int s = 0; s < 3; s++) {
              const float t0 = float(s) / 3.0f;
              const float t1 = (float(s) + 0.45f) / 3.0f;
              float p0[3], p1[3];
              interp_v3_v3v3(p0, end_w, far_w, t0);
              interp_v3_v3v3(p1, end_w, far_w, t1);
              immVertex3fv(pos, p0);
              immVertex3fv(pos, p1);
            }
            immEnd();
          }
        }
        else {
          float left = 0.0f;
          float right = 1.0f;
          const float tc = std::clamp(tclick, 0.0f, 1.0f);
          for (const SessionCross &hit : hits) {
            if (hit.t < tc && hit.t > left) {
              left = hit.t;
            }
            else if (hit.t > tc && hit.t < right) {
              right = hit.t;
            }
          }
          float wa[3], wb[3];
          session_local_to_world(sk, a[0] + dx * left, a[1] + dy * left, zdraw, wa);
          session_local_to_world(sk, a[0] + dx * right, a[1] + dy * right, zdraw, wb);
          immUniformColor3fv(span_col);
          GPU_line_width(2.0f);
          immBegin(GPU_PRIM_LINES, 2);
          immVertex3fv(pos, wa);
          immVertex3fv(pos, wb);
          immEnd();
        }
      }
    }
    GPU_line_width(2.0f);
  }
  const Vector<bool> point_hidden = session_points_hidden(sk, session->hide_cvs);
  for (int pi = 0; pi < sk->points_num; pi++) {
    if ((sk->points[pi].flag & SKETCH_POINT_REF) || session_point_is_inner_control(sk, pi) || point_hidden[pi]) {
      continue;
    }
    float w[3];
    if (!session_point_world(sk, pi, w)) {
      continue;
    }
    const bool fixed = (sk->points[pi].flag & SKETCH_POINT_FIXED) == SKETCH_POINT_FIXED;
    const bool known = int(session->point_free.size()) == sk->points_num;
    const bool under = !known || session->point_free[size_t(pi)] != 0;
    draw_cross(w, 4.0f, fixed ? point_col : (under ? normal : locked_col));
  }
  if (session->show_comb) {
    session_draw_comb(C, session, sk, pos);
  }
  session_draw_c_analysis(session, sk, rv3d_draw, pos);
  session_draw_direction(session, sk, rv3d_draw, pos);
  {
    float origin_w[3];
    session_local_to_world(sk, 0.0f, 0.0f, 0.0f, origin_w);
    const float px = (rv3d_draw != nullptr) ? ED_view3d_pixel_size(rv3d_draw, origin_w) : 0.005f;
    session_draw_mode_guides(C, session, sk, pos, px);
    session_draw_freehand(C, session, sk, pos, px);
  }
  session_offset_ui_draw(session, sk, pos);
  immUnbindProgram();
  GPU_line_width(1.0f);
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
  BKE_sketch_free(sk);
  (void)C;
}

static bool session_constraint_is_value(int type)
{
  return ELEM(type,
              SKETCH_CONS_DISTANCE,
              SKETCH_CONS_ANGLE,
              SKETCH_CONS_RATIO,
              SKETCH_CONS_CURVATURE,
              SKETCH_CONS_OFFSET,
              SKETCH_CONS_RADIUS);
}

static bool session_constraint_anchor(const Sketch *sk, int ent, float xy[2])
{
  if (sk == nullptr || ent < 0 || ent >= sk->entities_num) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    xy[0] = 0.5f * (sk->points[e.p0].co[0] + sk->points[e.p1].co[0]);
    xy[1] = 0.5f * (sk->points[e.p0].co[1] + sk->points[e.p1].co[1]);
    return true;
  }
  if ((e.type == SKETCH_ENT_ARC || e.type == SKETCH_ENT_ELLIPSE) && session_idx_ok(sk, e.p0)) {
    xy[0] = sk->points[e.p0].co[0] + std::max(e.radius, 0.0f);
    xy[1] = sk->points[e.p0].co[1];
    return true;
  }
  if (e.type == SKETCH_ENT_POINT && session_idx_ok(sk, e.p0)) {
    xy[0] = sk->points[e.p0].co[0];
    xy[1] = sk->points[e.p0].co[1];
    return true;
  }
  if (ELEM(e.type, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE)) {
    /* The middle of the curve. */
    SketchCurve sc;
    if (!BKE_sketch_curve_build(sk, ent, sc)) {
      return false;
    }
    const double2 m = sc.eval(sc.at_frac(0.5));
    xy[0] = float(m.x);
    xy[1] = float(m.y);
    return true;
  }
  return false;
}

static float session_wrap_angle(float angle)
{
  const float pi = float(M_PI);
  while (angle > pi) {
    angle -= 2.0f * pi;
  }
  while (angle < -pi) {
    angle += 2.0f * pi;
  }
  return angle;
}

/** The signed angle shown by a two-line dimension, accounting for its selected rays. */
static float session_angle_sector_value(const SketchConstraint &c)
{
  if (!(c.flag & SKETCH_CONS_ANGLE_SECTOR_SET)) {
    return c.value;
  }
  const float offset = ((c.flag & SKETCH_CONS_ANGLE_RAY_A_REVERSE) ? float(M_PI) : 0.0f) -
                       ((c.flag & SKETCH_CONS_ANGLE_RAY_B_REVERSE) ? float(M_PI) : 0.0f);
  return session_wrap_angle(c.value - offset);
}

static void session_constraint_text(const bContext *C, const Sketch *sk, int index, char *buf, size_t len)
{
  buf[0] = '\0';
  if (sk == nullptr || index < 0 || index >= sk->constraints_num || len == 0) {
    return;
  }
  const SketchConstraint &c = sk->constraints[index];
  const Scene *scene = (C != nullptr) ? CTX_data_scene(C) : nullptr;
  switch (c.type) {
    case SKETCH_CONS_HORIZONTAL:
      BLI_strncpy(buf, "H", len);
      break;
    case SKETCH_CONS_VERTICAL:
      BLI_strncpy(buf, "V", len);
      break;
    case SKETCH_CONS_PARALLEL:
      BLI_strncpy(buf, "//", len);
      break;
    case SKETCH_CONS_PERPENDICULAR:
      BLI_strncpy(buf, "垂直", len);
      break;
    case SKETCH_CONS_EQUAL:
      BLI_strncpy(buf, "=", len);
      break;
    case SKETCH_CONS_TANGENT:
      BLI_strncpy(buf, "相切", len);
      break;
    case SKETCH_CONS_COINCIDENT:
      BLI_strncpy(buf, "重合", len);
      break;
    case SKETCH_CONS_MIDPOINT:
      BLI_strncpy(buf, "中点", len);
      break;
    case SKETCH_CONS_COLLINEAR:
      BLI_strncpy(buf, "共线", len);
      break;
    case SKETCH_CONS_DISTANCE:
    case SKETCH_CONS_OFFSET:
    case SKETCH_CONS_CURVATURE:
    case SKETCH_CONS_RADIUS: {
      /* A distance to a curve keeps its side in the sign; it reads as a size. */
      float v = (c.type == SKETCH_CONS_DISTANCE && (c.sub_a == SKETCH_SUB_BODY || c.sub_b == SKETCH_SUB_BODY ||
                                                    (c.flag & (SKETCH_CONS_ALONG_X | SKETCH_CONS_ALONG_Y)))) ?
                    std::fabs(c.value) :
                    c.value;
      if (c.type == SKETCH_CONS_RADIUS && (c.flag & SKETCH_CONS_DIAMETER)) {
        v *= 2.0f;
      }
      if (scene != nullptr) {
        BKE_unit_value_as_string_scaled({buf, int(len)}, double(v), 4, B_UNIT_LENGTH, scene->unit, false, true);
      }
      else {
        BLI_snprintf(buf, len, "%.4g", v);
      }
      break;
    }
    case SKETCH_CONS_ANGLE: {
      const float angle = session_angle_sector_value(c);
      const bool sector = (c.flag & SKETCH_CONS_ANGLE_SECTOR_SET) != 0;
      BLI_snprintf(buf, len, "%.1f°", RAD2DEGF(sector ? std::fabs(angle) : angle));
      break;
    }
    case SKETCH_CONS_RATIO:
      BLI_snprintf(buf, len, "%.3g", c.value);
      break;
    default:
      break;
  }
  /* An arc's own length and sweep read apart from its radius. */
  if (buf[0] != '\0' && c.entity_a >= 0 && c.entity_a < sk->entities_num &&
      sk->entities[c.entity_a].type == SKETCH_ENT_ARC &&
      ((c.type == SKETCH_CONS_DISTANCE && c.entity_b == c.entity_a && c.sub_a == SKETCH_SUB_BODY) ||
       (c.type == SKETCH_CONS_ANGLE && c.entity_b < 0)))
  {
    char inner[64];
    STRNCPY(inner, buf);
    BLI_snprintf(buf, len, "%s %s", (c.type == SKETCH_CONS_ANGLE) ? "圆心角" : "弧长", inner);
  }
  /* A spline's end direction and a conic's rho. */
  if (buf[0] != '\0' && c.entity_a >= 0 && c.entity_a < sk->entities_num) {
    const int type_a = sk->entities[c.entity_a].type;
    char inner[64];
    STRNCPY(inner, buf);
    if (c.type == SKETCH_CONS_ANGLE && c.entity_b < 0 && type_a == SKETCH_ENT_SPLINE) {
      BLI_snprintf(buf, len, "切向角 %s", inner);
    }
    else if (c.type == SKETCH_CONS_RATIO && type_a == SKETCH_ENT_CONIC && c.entity_b == c.entity_a) {
      BLI_snprintf(buf, len, "rho %.3f", c.value);
    }
  }
  if ((c.flag & SKETCH_CONS_REFERENCE) && buf[0] != '\0') {
 /* Reference dimensions in parentheses. */
    char inner[64];
    STRNCPY(inner, buf);
    BLI_snprintf(buf, len, "(%s)", inner);
  }
  else if (c.expression[0] != '\0' && buf[0] != '\0') {
    char inner[64];
    STRNCPY(inner, buf);
    BLI_snprintf(buf, len, "fx: %s", inner);
  }
}

#include "editcurve_sketch_cons.inc"

static void session_draw_box(ARegion *region, const SketchSession *session)
{
  if (session->phase != SKETCH_PHASE_BOX || region == nullptr) {
    return;
  }
  const int x0 = std::min(session->box_a[0], session->box_b[0]);
  const int y0 = std::min(session->box_a[1], session->box_b[1]);
  const int x1 = std::max(session->box_a[0], session->box_b[0]);
  const int y1 = std::max(session->box_a[1], session->box_b[1]);
  if (x1 - x0 < 2 && y1 - y0 < 2) {
    return;
  }
  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  GPU_blend(GPU_BLEND_ALPHA);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
 /* Dragged right to left picks what the box touches: green and dashed. */
  const bool crossing = session->box_b[0] < session->box_a[0];
  const float col[3] = {crossing ? 0.3f : 0.2f, crossing ? 0.8f : 0.55f, crossing ? 0.4f : 0.95f};
  immUniformColor4f(col[0], col[1], col[2], 0.15f);
  immBegin(GPU_PRIM_TRIS, 6);
  immVertex2f(pos, float(x0), float(y0));
  immVertex2f(pos, float(x1), float(y0));
  immVertex2f(pos, float(x1), float(y1));
  immVertex2f(pos, float(x0), float(y0));
  immVertex2f(pos, float(x1), float(y1));
  immVertex2f(pos, float(x0), float(y1));
  immEnd();
  immUniformColor4f(col[0], col[1], col[2], 0.9f);
  const float corners[5][2] = {{float(x0), float(y0)}, {float(x1), float(y0)}, {float(x1), float(y1)}, {float(x0), float(y1)}, {float(x0), float(y0)}};
  const float dash = crossing ? 6.0f : 1.0e6f;
  for (int s = 0; s < 4; s++) {
    const float *a = corners[s];
    const float *b = corners[s + 1];
    const float len = len_v2v2(a, b);
    if (len < 1.0f) {
      continue;
    }
    const int dashes = std::max(1, int(std::ceil(len / (2.0f * dash))));
    immBegin(GPU_PRIM_LINES, uint(dashes * 2));
    for (int k = 0; k < dashes; k++) {
      const float t = float(k) * 2.0f * dash;
      const float t1 = std::min(t + dash, len);
      immVertex2f(pos, a[0] + (b[0] - a[0]) * t / len, a[1] + (b[1] - a[1]) * t / len);
      immVertex2f(pos, a[0] + (b[0] - a[0]) * t1 / len, a[1] + (b[1] - a[1]) * t1 / len);
    }
    immEnd();
  }
  immUnbindProgram();
  GPU_blend(GPU_BLEND_NONE);
  GPU_matrix_pop_projection();
}

/* In editcurve_sketch_xform.inc. */
static void session_draw_gizmo(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk);
static void session_draw_bridge_chips(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk);
static void session_draw_pattern_chip(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk);
/* In editcurve_sketch_plane.inc. */
static void session_draw_plane_chip(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk);
static void session_plane_edit_draw_tag(const SketchSession *session, ARegion *region);
static float2 session_plane_chip_at(const ARegion *region);
static int session_plane_menu_at(const ARegion *region, const SketchSession *session, const int mval[2]);
static int session_plane_entry_of(int i);
static const char *session_plane_entry_text(int i);
static bool session_plane_command(
    bContext *C, SketchSession *session, int plane, bool align_view, const wmEvent *event);

#include "editcurve_sketch_imprint_chip.inc"

static void session_draw_pixel(const bContext *C, ARegion *region, void *custom)
{
  SketchSession *session = static_cast<SketchSession *>(custom);
  if (!session_object_alive(C, session->ob)) {
    return;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return;
  }
  session_draw_box(region, session);
  session_draw_constraints(C, region, session, sk);
  session_draw_bridge_chips(C, region, session, sk);
  session_draw_pattern_chip(C, region, session, sk);
  session_draw_plane_chip(C, region, session, sk);
  session_plane_edit_draw_tag(session, region);
  session_imprint_chip_draw(C, session, sk);
  session_draw_pins(region, sk);
  session_draw_snap_text(C, region, session, sk);
  session_offset_ui_draw_label(session);
  session_draw_gizmo(C, region, session, sk);
  BKE_sketch_free(sk);
}

#include "editcurve_sketch_ux.inc"

static void sketch_auto_update(bContext *C, wmOperator *op, Object *sketch);

static void session_exit(bContext *C, wmOperator *op, bool finished)
{
  SketchSession *session = static_cast<SketchSession *>(op->customdata);
  /* A sketch the session changed, for its surfaces to follow once the session is gone (D4). */
  Object *changed = nullptr;
  if (session != nullptr) {
    if (session->region != nullptr && session->draw_view != nullptr) {
      ED_region_draw_cb_exit(session->region->runtime->type, session->draw_view);
    }
    if (session->region != nullptr && session->draw_pixel != nullptr) {
      ED_region_draw_cb_exit(session->region->runtime->type, session->draw_pixel);
    }
    if (session->area != nullptr) {
      ED_area_status_text(session->area, nullptr);
    }
    if (finished && session_object_alive(C, session->ob)) {
      /* A point placed for a stroke that never got its second click is not kept. */
      session_cancel_stroke(C, session);
      if (session->dirty) {
        sketch_note_history(C, session->ob);
        changed = session->ob;
      }
    }
    if (session_object_alive(C, session->ob)) {
      /* Even when cancelled: what the session kept in the sketch is there. */
      session_history_sync(session);
      session_end_notify(C, session);
    }
    session_undo_free(session);
    if (session_live == session) {
      session_live = nullptr;
    }
    if (session->snap_context != nullptr) {
      ed::transform::snap_object_context_destroy(
          static_cast<ed::transform::SnapObjectContext *>(session->snap_context));
    }
    /* Modal exit only tags the status bar. The window region keeps the last sketch
     * overlay until the next mouse event unless the view is tagged here. */
    ScrArea *area = session->area;
    View3D *v3d = nullptr;
    if (area != nullptr && area->spacetype == SPACE_VIEW3D) {
      v3d = area->spacedata.first_as<View3D>();
    }
    if (area != nullptr) {
      ED_area_tag_redraw(area);
    }
    WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, v3d);
    session_imprint_chip_stop(C, session);
    MEM_delete(session);
    ED_workspace_status_text(C, nullptr);
    op->customdata = nullptr;
  }
  /* Without a session this operator only drops its handler; a newer session owns the status bar. */
  (void)finished;
  if (changed != nullptr) {
    sketch_auto_update(C, op, changed);
  }
}

static bool session_mouse_xy(bContext *C, SketchSession *session, Sketch *sk, const wmEvent *event, float xy[2], float *tol)
{
  if (session == nullptr || sk == nullptr || session->region == nullptr) {
    return false;
  }
  ARegion *region = session->region;
  float world[3];
  const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
  if (session->use_3d) {
    View3D *v3d = CTX_wm_view3d(C);
    if (v3d == nullptr) {
      return false;
    }
    float depth[3];
    if (session->anchor >= 0 && session->anchor < sk->points_num) {
      session_point_world(sk, session->anchor, depth);
    }
    else {
      float placed[4][4];
      session_sketch_world_matrix(session->ob, sk, placed);
      copy_v3_v3(depth, placed[3]);
    }
    ED_view3d_win_to_3d(v3d, region, depth, mval, world);
  }
  else {
    float plane[4];
    session_plane(sk, plane);
    if (!ED_view3d_win_to_3d_on_plane(region, plane, mval, false, world)) {
      return false;
    }
  }
  float placed[4][4], inv[4][4];
  float local[3];
  session_sketch_world_matrix(session->ob, sk, placed);
  if (!invert_m4_m4(inv, placed)) {
    return false;
  }
  copy_v3_v3(local, world);
  mul_m4_v3(inv, local);
  xy[0] = local[0];
  xy[1] = local[1];
  session->hover_z = session->use_3d ? local[2] : 0.0f;
  RegionView3D *rv3d = static_cast<RegionView3D *>(region->regiondata);
  /* Measured at the sketch origin, not at the point under the cursor: in a view nearly along the
   * plane the cursor lands a long way out, and the pixel size there makes the snap radius — and
   * with it the grid spacing — grow with the distance, so the cursor would stick to a node far
   * away. */
  *tol = std::max(ED_view3d_pixel_size(rv3d, placed[3]) * 18.0f, 1.0e-4f);
  return true;
}

static bool session_is_live_arc(const Sketch *sk, int ent)
{
  return sk != nullptr && ent >= 0 && ent < sk->entities_num &&
         sk->entities[ent].type == SKETCH_ENT_ARC &&
         (sk->entities[ent].flag & SKETCH_ENT_CONSTRUCTION) == 0;
}

static void session_solve_arc_ends(bContext *C, SketchSession *session, Sketch *sk, int /*arc*/)
{
  const int n = sk->points_num;
  std::vector<float> xs(size_t(std::max(n, 0)));
  std::vector<float> ys(size_t(std::max(n, 0)));
  std::vector<int> flags(size_t(std::max(n, 0)));
  for (int i = 0; i < n; i++) {
    xs[size_t(i)] = sk->points[i].co[0];
    ys[size_t(i)] = sk->points[i].co[1];
    flags[size_t(i)] = sk->points[i].flag;
    sk->points[i].flag |= SKETCH_POINT_FIXED;
  }
  /* Every point is frozen: the solve would flag every constraint redundant. Keep the old flags. */
  std::vector<int> cflags(size_t(std::max(sk->constraints_num, 0)));
  for (int i = 0; i < sk->constraints_num; i++) {
    cflags[size_t(i)] = sk->constraints[i].flag;
  }
  const char *err = nullptr;
  BKE_sketch_solve(sk, &session->info, &err);
  if (sk->points_num == n) {
    for (int i = 0; i < n; i++) {
      sk->points[i].flag = flags[size_t(i)];
      sk->points[i].co[0] = xs[size_t(i)];
      sk->points[i].co[1] = ys[size_t(i)];
    }
  }
  if (sk->constraints_num == int(cflags.size())) {
    for (int i = 0; i < sk->constraints_num; i++) {
      sk->constraints[i].flag = cflags[size_t(i)];
    }
  }
  session_publish(C, session, sk);
  session_take_freedom(session, sk);
  (void)err;
}

/** Whether a piece of the circle \a arc is on was trimmed by a cutter. */
static bool session_arc_family_trimmed(const Sketch *sk, int arc)
{
  const int center = sk->entities[arc].p0;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &other = sk->entities[i];
    if (other.type == SKETCH_ENT_ARC && (other.flag & SKETCH_ENT_CONSTRUCTION) == 0 &&
        other.p0 == center && session_arc_has_cutter(sk, i))
    {
      return true;
    }
  }
  return false;
}

static bool session_edit_new_dimension(
    bContext *C, SketchSession *session, Sketch *sk, int ci, int cons_before, float value, int own_line = -1);
static bool session_dimension_settle(bContext *C, SketchSession *session, Sketch *sk, int ci);

/** A radius typed after D on a circle or an arc. */
static void session_type_radius(bContext *C, SketchSession *session, Sketch *sk, float radius)
{
  const int arc = session->active_circle;
  if (arc < 0 || arc >= sk->entities_num || sk->entities[arc].type != SKETCH_ENT_ARC ||
      !session_idx_ok(sk, sk->entities[arc].p0) || radius < 1.0e-6f)
  {
    return;
  }
  if (session_is_live_arc(sk, arc) && session_arc_family_trimmed(sk, arc)) {
    /* A trimmed circle is rebuilt about the datum its cuts give (#session_refit_arc_radius): the
     * ends slide along their cutters, which a solve from the old ends does not find. */
    if (!session_refit_arc_radius(sk, arc, radius, session->radius_anchor)) {
      session_note(session, "这个半径放不下：圆和切割线没有交点");
      return;
    }
    session_solve_arc_ends(C, session, sk, arc);
    return;
  }
  const int before = sk->constraints_num;
  /* The other untrimmed pieces of the same circle keep its radius. */
  session_link_arc_family(sk, arc);
  int ci = session_radius_constraint(sk, arc);
  session_promote_measured(sk, ci);
  if (ci >= 0 && (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE)) {
    session_note(session, "这个半径是参考尺寸。Shift+D 改回驱动尺寸后再改数值");
    return;
  }
  if (ci < 0) {
    ci = session_add_radius(sk, arc, sk->entities[arc].radius, sk->entities[arc].p1 < 0);
  }
  session_edit_new_dimension(C, session, sk, ci, before, radius);
}

static void session_run_pattern(bContext *C, SketchSession *session, Sketch *sk, int cmd, int count);
static bool session_recount_picked_pattern(bContext *C, SketchSession *session, Sketch *sk, float value);
static void session_run_pattern_edit(bContext *C, SketchSession *session, Sketch *sk, bool dissolve);
static bool session_pattern_chip_at(ARegion *region, const SketchSession *session, const Sketch *sk, const int mval[2]);
static void session_pattern_chip_click(
    bContext *C, SketchSession *session, Sketch *sk, const wmEvent *event);

/** A number typed right after a pattern, with nothing changed since: run it again with that many
 * copies, in place of the last step. */
static bool session_recount_pattern(bContext *C, SketchSession *session, float value)
{
  if (session->pattern_cmd == 0 || session->pattern_cmd == SKETCH_KM_MIRROR ||
      session->pattern_after == nullptr || session->undo.is_empty())
  {
    return false;
  }
  if (!session_state_equals_current(session->ob, session->pattern_after)) {
    session->pattern_cmd = 0;
    return false;
  }
  if (!std::isfinite(value) || value < 2.0f ||
      value > float(bke::sketch_pattern::pattern_max_instances))
  {
    session_note(session, "阵列份数必须在 2 到 100000 之间；实际副本还受草图资源预算限制");
    session->keep_status = true;
    return true;
  }
  IDProperty *before = session->undo.pop_last();
  session_group_restore(C, session, before);
  IDP_FreeProperty(before);
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return true;
  }
  session->sel = session->pattern_picks;
  session->prev_line = session->active_line = -1;
  /* The base is the state before the pattern again: the new run is the same one step. */
  session_run_pattern(C, session, sk, session->pattern_cmd, int(value + 0.5f));
  BKE_sketch_free(sk);
  return true;
}

/**
 * Turn the control point next to an end of open spline \a ent about that end to \a angle, keeping
 * its distance: the solve for a new end direction then starts where it ends.
 */
static void session_turn_spline_end(Sketch *sk, int ent, bool at_end, float angle)
{
  const SketchEntity &e = sk->entities[ent];
  if (!session_spline_ok(sk, e) || (e.flag & SKETCH_ENT_CYCLIC) || e.p1 < 2) {
    return;
  }
  const int end = sk->extra_pts[e.p0 + (at_end ? e.p1 - 1 : 0)];
  const int next = sk->extra_pts[e.p0 + (at_end ? e.p1 - 2 : 1)];
  SketchPoint &q = sk->points[next];
  if (q.flag & SKETCH_POINT_FIXED) {
    return;
  }
  const float *o = sk->points[end].co;
  const float len = std::hypot(q.co[0] - o[0], q.co[1] - o[1]);
  /* The tangent runs from the start into the curve, and out of the curve at the end. */
  const float s = at_end ? -1.0f : 1.0f;
  q.co[0] = o[0] + s * len * std::cos(angle);
  q.co[1] = o[1] + s * len * std::sin(angle);
}

/** Where the geometry is and what the constraints hold, to put back when a value does not fit. */
struct SessionSolved {
  Vector<float2> co;
  Vector<float> radius;
  Vector<float> sweep;
  Vector<int> ent_pad;
  Vector<float> value;
  Vector<int> cons_flag;
  Vector<int> cons_pad;
  Vector<float> knots;

  void take(const Sketch *sk)
  {
    co.clear();
    radius.clear();
    sweep.clear();
    ent_pad.clear();
    value.clear();
    cons_flag.clear();
    cons_pad.clear();
    knots.clear();
    for (int i = 0; i < sk->points_num; i++) {
      co.append(float2(sk->points[i].co));
    }
    for (int i = 0; i < sk->entities_num; i++) {
      radius.append(sk->entities[i].radius);
      sweep.append(sk->entities[i].sweep);
      ent_pad.append(sk->entities[i]._pad);
    }
    for (int i = 0; i < sk->constraints_num; i++) {
      value.append(sk->constraints[i].value);
      cons_flag.append(sk->constraints[i].flag);
      cons_pad.append(sk->constraints[i]._pad);
    }
    for (int i = 0; i < sk->knots_num; i++) {
      knots.append(sk->knots[i]);
    }
  }

  void put(Sketch *sk) const
  {
    for (int i = 0; i < sk->points_num && i < co.size(); i++) {
      copy_v2_v2(sk->points[i].co, co[i]);
    }
    for (int i = 0; i < sk->entities_num && i < radius.size(); i++) {
      sk->entities[i].radius = radius[i];
      sk->entities[i].sweep = sweep[i];
      sk->entities[i]._pad = ent_pad[i];
    }
    for (int i = 0; i < sk->constraints_num && i < value.size(); i++) {
      sk->constraints[i].value = value[i];
      sk->constraints[i].flag = cons_flag[i];
      sk->constraints[i]._pad = cons_pad[i];
    }
    for (int i = 0; i < sk->knots_num && i < knots.size(); i++) {
      sk->knots[i] = knots[i];
    }
  }
};

/**
 * Whether the solve went to another branch than the one \a was is on: a line now runs the other
 * way, or an arc turns the other way round. A typed value does not do that; and
 * keep the side with a sign. \a own_line may reverse (a negative length was typed for it).
 */
static bool session_flipped(const Sketch *sk, const SessionSolved &was, int own_line)
{
  for (int i = 0; i < sk->entities_num && i < was.radius.size(); i++) {
    const SketchEntity &e = sk->entities[i];
    if (i == own_line || (e.flag & SKETCH_ENT_REFERENCE)) {
      continue;
    }
    if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1) &&
        e.p0 < was.co.size() && e.p1 < was.co.size())
    {
      const float2 before = was.co[e.p1] - was.co[e.p0];
      const float2 now = float2(sk->points[e.p1].co) - float2(sk->points[e.p0].co);
      const float lb = math::length(before), ln = math::length(now);
      if (lb > 1.0e-6f && ln > 1.0e-6f && math::dot(before, now) < -0.5f * lb * ln) {
        return true;
      }
    }
    if (e.type == SKETCH_ENT_ARC && e.p1 >= 0 && std::fabs(was.sweep[i]) > 1.0e-6f &&
        std::fabs(e.sweep) > 1.0e-6f && (was.sweep[i] > 0.0f) != (e.sweep > 0.0f))
    {
      return true;
    }
  }
  return false;
}

/**
 * The one way a dimension value changes, from its label, from D and a typed number, or after a
 * reference dimension is made driving again: set \a value on constraint \a ci and solve with the
 * minimum change. When that does not fit, the value is reached in small steps; when that does not
 * fit either, or the shape would flip, the value and the geometry go back to what they were, and the
 * constraints in the way are named and drawn red.
 * \a own_line is a line whose length was typed negative: its far end was turned over, it may run
 * the other way. \a prepare changes the start after the old state is kept (made driving again, a
 * spline end turned to the new angle); \a followers take the same size, each on its own side (the
 * other pieces of an offset loop). \return True when the value holds.
 */
static bool session_edit_dimension(bContext *C,
                                   SketchSession *session,
                                   Sketch *sk,
                                   int ci,
                                   float value,
                                   int own_line = -1,
                                   const std::function<void(Sketch *)> &prepare = {},
                                   Span<int> followers = {})
{
  session->blocked_cons.clear();
  session->blocked_note[0] = '\0';
  if (ci < 0 || ci >= sk->constraints_num) {
    return false;
  }
  SessionSolved was;
  was.take(sk);
  /* A fillet radius is cut again on the two lines. The minimum-change solve would instead
   * translate both lines, which keeps them tangent at the new radius without staying on the
   * lines the fillet was made from. */
  const int fillet_arc = session_line_fillet_radius_arc(sk, ci);
  char old_expression[64];
  STRNCPY(old_expression, sk->constraints[ci].expression);
  sk->constraints[ci].expression[0] = '\0';
  /* The start for the solve: a negative length turns its line over first. */
  if (own_line >= 0 && own_line < sk->entities_num) {
    const SketchEntity &e = sk->entities[own_line];
    float *a = sk->points[e.p0].co;
    float *b = sk->points[e.p1].co;
    b[0] = 2.0f * a[0] - b[0];
    b[1] = 2.0f * a[1] - b[1];
  }
  if (prepare) {
    prepare(sk);
  }
  SessionSolved start;
  start.take(sk);
  const float old_value = was.value[ci];
  Vector<int> in_way;
  /* Each try is held against where it starts: a turn by a typed angle is fine in steps. */
  SessionSolved from;
  auto attempt = [&](float v) {
    if (fillet_arc >= 0) {
      was.put(sk);
      if (session_place_fillet_radius(sk, fillet_arc, std::fabs(v)) != FILLET_PLACE_OK) {
        return false;
      }
    }
    from.take(sk);
    sk->constraints[ci].value = v;
    for (const int f : followers) {
      if (f >= 0 && f < sk->constraints_num && f != ci) {
        sk->constraints[f].value = (sk->constraints[f].value < 0.0f) ? -std::fabs(v) : std::fabs(v);
      }
    }
    const char *err = nullptr;
    const bool solved = BKE_sketch_solve(sk, &session->info, &err);
    if (!solved) {
      for (int k = 0; k < session->info.conflict_num; k++) {
        in_way.append_non_duplicates(session->info.conflict[k]);
      }
    }
    return solved && !session_flipped(sk, from, own_line);
  };
  bool ok = attempt(value);
  if (!ok) {
    /* A long way at once can land on another branch or nowhere: walk there. */
    start.put(sk);
    ok = true;
    for (int k = 1; k <= 4 && ok; k++) {
      ok = attempt(old_value + (value - old_value) * float(k) / 4.0f);
    }
  }
  if (ok) {
    session_publish(C, session, sk);
    session_take_freedom(session, sk);
    return true;
  }
  was.put(sk);
  STRNCPY(sk->constraints[ci].expression, old_expression);
  session_publish(C, session, sk);
  session_take_freedom(session, sk);
  in_way.remove_first_occurrence_and_reorder(ci);
  session->blocked_cons = in_way;
  session->blocked_cons.append(ci);
  char names[160] = "";
  for (int k = 0; k < std::min(int(in_way.size()), 4); k++) {
    const int other = in_way[k];
    if (other < 0 || other >= sk->constraints_num) {
      continue;
    }
    const size_t len = strlen(names);
    BLI_snprintf(names + len, sizeof(names) - len, "%s%s", len > 0 ? "、" : "", session_cons_name(sk->constraints[other].type));
  }
  char note[256];
  if (names[0] != '\0') {
    SNPRINTF(note, "这个值放不下，已恢复原值：和%s冲突（标红）。删掉其中一个，或把这个尺寸改成参考尺寸（Shift+D）", names);
  }
  else if (fillet_arc >= 0) {
    STRNCPY(note, "这个半径放不下：要从交点沿两条边各退这么远，边不够长，已恢复原值");
  }
  else {
    STRNCPY(note, "这个值放不下，已恢复原值：其余的约束解不出这个形状");
  }
  session_note(session, note);
  STRNCPY(session->blocked_note, note);
  return false;
}

static bool session_edit_dimension_expression(
    bContext *C, SketchSession *session, Sketch *sk, int ci, const char *expression)
{
  if (ci < 0 || ci >= sk->constraints_num || !session_constraint_is_value(sk->constraints[ci].type) ||
      (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE))
  {
    return false;
  }
  size_t len = strlen(expression);
  while (len > 0 && (expression[len - 1] == ' ' || expression[len - 1] == '\t')) {
    len--;
  }
  size_t start = 0;
  while (start < len && (expression[start] == ' ' || expression[start] == '\t')) {
    start++;
  }
  if (len == start || len - start >= sizeof(sk->constraints[ci].expression)) {
    session_note(session, "表达式不能为空，且最多 63 个字符");
    return false;
  }
  Vector<SketchConstraint> before;
  for (int i = 0; i < sk->constraints_num; i++) {
    before.append(sk->constraints[i]);
  }
  SessionSolved geometry_before;
  geometry_before.take(sk);
  memset(sk->constraints[ci].expression, 0, sizeof(sk->constraints[ci].expression));
  memcpy(sk->constraints[ci].expression, expression + start, len - start);
  const char *err = nullptr;
  if (!BKE_sketch_solve(sk, &session->info, &err)) {
    geometry_before.put(sk);
    memcpy(sk->constraints, before.data(), sizeof(SketchConstraint) * before.size());
    session_publish(C, session, sk);
    session_note(session, err != nullptr ? err : "表达式不能用于这个草图");
    return false;
  }
  session_publish(C, session, sk);
  session_take_freedom(session, sk);
  session_note(session, "已应用尺寸表达式");
  return true;
}

static bool session_expression_name_prefix(const Sketch *sk, const char *text, const size_t len)
{
  if (sk == nullptr || sk->names == nullptr || len == 0) {
    return false;
  }
  for (int i = 0; i < sk->constraints_num; i++) {
    if (!session_constraint_is_value(sk->constraints[i].type)) {
      continue;
    }
    const char *name = sk->names + size_t(i) * 64;
    if (strlen(name) >= len && memcmp(name, text, len) == 0) {
      return true;
    }
  }
  return false;
}

static bool session_expression_operator(const char c)
{
  return ELEM(c, '+', '-', '*', '/', '(', '^');
}

static bool session_expression_start(bContext *C,
                                     SketchSession *session,
                                     const Sketch *sk,
                                     const char input_char)
{
  if (session->edit_cons < 0 || input_char == '\0' || static_cast<unsigned char>(input_char) >= 0x80) {
    return false;
  }
  const char *typed = session->num.str;
  const size_t typed_len = strlen(typed);
  const bool starts_expression = session_expression_operator(input_char) && typed_len > 0;
  const bool named_prefix = typed_len == 0 && !session_expression_operator(input_char) &&
                            session_expression_name_prefix(sk, &input_char, 1);
  if (!starts_expression && !named_prefix) {
    return false;
  }

  STRNCPY(session->expression_text, typed);
  session->expression_cursor = int(strlen(session->expression_text));
  const size_t size = strlen(session->expression_text);
  if (size + 1 >= sizeof(session->expression_text)) {
    return false;
  }
  memmove(session->expression_text + session->expression_cursor + 1,
          session->expression_text + session->expression_cursor,
          size_t(size - session->expression_cursor + 1));
  session->expression_text[session->expression_cursor++] = input_char;
  session->expression_mode = true;
  session_num_reset(session);
  if (session->edit_base != nullptr) {
    session_group_restore(C, session, session->edit_base);
  }
  session_note(session, "输入尺寸表达式，回车应用");
  return true;
}

static bool session_expression_edit_event(SketchSession *session, const wmEvent *event)
{
  const wmEventType type = (event->type == EVT_MODAL_MAP) ? event->prev_type : event->type;
  const short value = (event->type == EVT_MODAL_MAP) ? event->prev_val : event->val;
  if (!session->expression_mode || value != KM_PRESS) {
    return false;
  }
  const int len = int(strlen(session->expression_text));
  if (type == EVT_BACKSPACEKEY || type == EVT_DELKEY) {
    if ((type == EVT_BACKSPACEKEY && session->expression_cursor > 0) ||
        (type == EVT_DELKEY && session->expression_cursor < len))
    {
      const int from = (type == EVT_BACKSPACEKEY) ? session->expression_cursor - 1 :
                                                    session->expression_cursor;
      memmove(session->expression_text + from,
              session->expression_text + from + 1,
              size_t(len - from));
      session->expression_cursor = from;
    }
    return true;
  }
  if (type == EVT_LEFTARROWKEY || type == EVT_RIGHTARROWKEY) {
    session->expression_cursor = std::clamp(
        session->expression_cursor + ((type == EVT_LEFTARROWKEY) ? -1 : 1), 0, len);
    return true;
  }
  if (type == EVT_HOMEKEY || type == EVT_ENDKEY) {
    session->expression_cursor = (type == EVT_HOMEKEY) ? 0 : len;
    return true;
  }
  if (event->utf8_buf[0] == '\0' || (event->modifier & (KM_CTRL | KM_ALT | KM_OSKEY))) {
    return false;
  }
  const char input_char = event->utf8_buf[0];
  const unsigned char byte = static_cast<unsigned char>(input_char);
  const bool alphanumeric = (byte >= 'a' && byte <= 'z') || (byte >= 'A' && byte <= 'Z') ||
                            (byte >= '0' && byte <= '9');
  if (byte >= 0x80 ||
      !(alphanumeric || input_char == '_' || input_char == ' ' ||
        session_expression_operator(input_char) || input_char == '.'))
  {
    return false;
  }
  const int input_len = BLI_str_utf8_size_or_error(event->utf8_buf);
  if (input_len <= 0) {
    return true;
  }
  if (len + input_len >= int(sizeof(session->expression_text))) {
    return true;
  }
  memmove(session->expression_text + session->expression_cursor + input_len,
          session->expression_text + session->expression_cursor,
          size_t(len - session->expression_cursor + 1));
  memcpy(session->expression_text + session->expression_cursor, event->utf8_buf, size_t(input_len));
  session->expression_cursor += input_len;
  return true;
}

static bool session_coord_parse(const SketchSession *session,
                                const Sketch *sk,
                                float r_xy[2])
{
  const char *text = session->coord_text;
  const bool relative = text[0] == '@';
  const char *x_text = text + (relative ? 1 : 0);
  char *end = nullptr;
  const float x = std::strtof(x_text, &end);
  if (end == x_text || *end != ',') {
    return false;
  }
  const char *y_text = end + 1;
  const float y = std::strtof(y_text, &end);
  if (end == y_text || *end != '\0' || !std::isfinite(x) || !std::isfinite(y)) {
    return false;
  }
  r_xy[0] = x;
  r_xy[1] = y;
  if (relative && session->from_on) {
    /* From a base set with From (C4). */
    r_xy[0] += session->from_base[0];
    r_xy[1] += session->from_base[1];
  }
  else if (relative && session_idx_ok(sk, session->anchor)) {
    r_xy[0] += sk->points[session->anchor].co[0];
    r_xy[1] += sk->points[session->anchor].co[1];
  }
  return true;
}

static void session_coord_preview(SketchSession *session, const Sketch *sk)
{
  float xy[2];
  if (session_coord_parse(session, sk, xy)) {
    copy_v2_v2(session->hover, xy);
    copy_v2_v2(session->cursor_xy, xy);
    session->hover_ok = true;
    session_snap_clear(session);
  }
  else {
    session->hover_ok = false;
  }
}

/** Read `x,y` or `@x,y` before NumInput consumes its digits as a length or angle. */
static bool session_coord_input_event(SketchSession *session,
                                      const Sketch *sk,
                                      const wmEvent *event)
{
  const int event_type = (event->type == EVT_MODAL_MAP) ? event->prev_type : event->type;
  const short event_value = (event->type == EVT_MODAL_MAP) ? event->prev_val : event->val;
  if (event_value != KM_PRESS || (event->modifier & (KM_CTRL | KM_ALT | KM_OSKEY))) {
    return false;
  }
  if (!session->coord_input) {
    const bool drawing_tool = ELEM(session->tool,
                                   SKETCH_TOOL_POINT,
                                   SKETCH_TOOL_LINE,
                                   SKETCH_TOOL_CIRCLE,
                                   SKETCH_TOOL_ARC,
                                   SKETCH_TOOL_RECT,
                                   SKETCH_TOOL_ARC3,
                                   SKETCH_TOOL_TARC,
                                   SKETCH_TOOL_ELLIPSE,
                                   SKETCH_TOOL_POLYGON,
                                   SKETCH_TOOL_SPIRAL,
                                   SKETCH_TOOL_SLOT,
                                   SKETCH_TOOL_SPLINE,
                                   SKETCH_TOOL_CONIC,
                                   SKETCH_TOOL_PARALLELOGRAM);
    if (!drawing_tool) {
      return false;
    }
    const bool relative_prefix = event->utf8_buf[0] == '@' ||
                                 (event_type == EVT_TWOKEY && (event->modifier & KM_SHIFT));
    if (relative_prefix && session->edit_cons < 0 && !session->pattern_angle_edit) {
      session->coord_input = true;
      STRNCPY(session->coord_text, "@");
      session_num_reset(session);
      session_note(session, "相对坐标：输入 @x,y，回车放点；Esc 清除");
      session_coord_preview(session, sk);
      return true;
    }
    if (event->utf8_buf[0] != ',' || session->num.str[0] == '\0' || session->edit_cons >= 0 ||
        session->pattern_angle_edit)
    {
      return false;
    }
    const size_t len = strlen(session->num.str);
    if (len + 2 >= sizeof(session->coord_text)) {
      return true;
    }
    memcpy(session->coord_text, session->num.str, len);
    session->coord_text[len] = ',';
    session->coord_text[len + 1] = '\0';
    session->coord_input = true;
    session_num_reset(session);
    session_note(session, "绝对坐标：输入 x,y，回车放点；Esc 清除");
    session_coord_preview(session, sk);
    return true;
  }

  const int len = int(strlen(session->coord_text));
  if (event_type == EVT_BACKSPACEKEY || event_type == EVT_DELKEY) {
    if (len > 0) {
      session->coord_text[len - 1] = '\0';
    }
    session_coord_preview(session, sk);
    return true;
  }
  if (event->utf8_buf[0] == '\0') {
    return false;
  }
  const int input_len = BLI_str_utf8_size_or_error(event->utf8_buf);
  if (input_len <= 0 || len + input_len >= int(sizeof(session->coord_text))) {
    return true;
  }
  for (int i = 0; i < input_len; i++) {
    const char ch = event->utf8_buf[i];
    const bool allowed = (ch >= '0' && ch <= '9') || ELEM(ch, '+', '-', '.', ',', 'e', 'E');
    if (!allowed || (ch == ',' && strchr(session->coord_text, ',') != nullptr)) {
      return true;
    }
  }
  memcpy(session->coord_text + len, event->utf8_buf, size_t(input_len));
  session->coord_text[len + input_len] = '\0';
  session_coord_preview(session, sk);
  return true;
}

static void session_coord_reset(SketchSession *session)
{
  session->coord_input = false;
  session->coord_text[0] = '\0';
}

/**
 * #session_edit_dimension for dimension \a ci, which D may just have made (at what the geometry
 * measures, so making it changed nothing): a value that does not fit takes the new one away again,
 * with what was added for it after \a cons_before.
 */
static bool session_edit_new_dimension(
    bContext *C, SketchSession *session, Sketch *sk, int ci, int cons_before, float value, int own_line)
{
  if (ci >= cons_before && session_dimension_settle(C, session, sk, ci)) {
 /* The others already hold what it measures: it stays, as a reference. */
    session_note(session, "这个尺寸已经由别的约束定了，加成参考尺寸（只显示）。要改它，先删掉定住它的约束");
    return false;
  }
  if (session_edit_dimension(C, session, sk, ci, value, own_line)) {
    return true;
  }
  if (sk->constraints_num > cons_before) {
    Vector<int> blocked;
    for (const int b : session->blocked_cons) {
      if (b < cons_before) {
        blocked.append(b);
      }
    }
    session_truncate_constraints(sk, cons_before);
    session->blocked_cons = blocked;
    session_publish(C, session, sk);
  }
  return false;
}

/**
 * A length typed for the picked line. A negative one turns the line against the way it ran when
 * the number was begun; an H or V line stays on its axis.
 */
static void session_type_length(bContext *C, SketchSession *session, Sketch *sk, float value)
{
  const int line = session->active_line;
  if (line < 0 || line >= sk->entities_num || sk->entities[line].type != SKETCH_ENT_LINE) {
    return;
  }
  const SketchEntity &e = sk->entities[line];
  if (!session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
    return;
  }
  if (std::fabs(value) < 1.0e-6f) {
    session_note(session, "长度需要一个不是零的数字");
    return;
  }
  const float2 now = float2(sk->points[e.p1].co) - float2(sk->points[e.p0].co);
  if (session->len_dir_line != line) {
    session->len_dir_line = line;
    session->len_dir = now;
  }
  const bool against = math::dot(now, session->len_dir) < 0.0f;
  const bool turn = (value < 0.0f) != against;
  const int before = sk->constraints_num;
  int ci = session_length_constraint(sk, line);
  session_promote_measured(sk, ci);
  if (ci >= 0 && (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE)) {
    session_note(session, "这条线的长度是参考尺寸。Shift+D 改回驱动尺寸后再改数值");
    return;
  }
  if (ci < 0) {
    char name[32];
    SNPRINTF(name, "len%d", line);
    ci = session_add_constraint(
        sk, SKETCH_CONS_DISTANCE, line, line, SKETCH_SUB_P0, SKETCH_SUB_P1, math::length(now), name);
  }
  session_edit_new_dimension(C, session, sk, ci, before, std::fabs(value), turn ? line : -1);
}

/** An angle in degrees typed for the line picked before and the picked line, on the side they are. */
static void session_type_angle(bContext *C, SketchSession *session, Sketch *sk, float degrees)
{
  const int a = session->prev_line;
  const int b = session->active_line;
  if (a < 0 || b < 0 || a == b || a >= sk->entities_num || b >= sk->entities_num) {
    return;
  }
  const SketchEntity &ea = sk->entities[a];
  const SketchEntity &eb = sk->entities[b];
  if (ea.type != SKETCH_ENT_LINE || eb.type != SKETCH_ENT_LINE) {
    return;
  }
  const float2 da = float2(sk->points[ea.p1].co) - float2(sk->points[ea.p0].co);
  const float2 db = float2(sk->points[eb.p1].co) - float2(sk->points[eb.p0].co);
  const float now = std::atan2(da.x * db.y - da.y * db.x, math::dot(da, db));
  const float side = (now < 0.0f) ? -1.0f : 1.0f;
  const bool picked_sector = session->dim_angle_entity_a == a && session->dim_angle_entity_b == b &&
                             (session->dim_angle_sector_flags & SKETCH_CONS_ANGLE_SECTOR_SET);
  if (picked_sector && !(std::fabs(degrees) > 1.0e-5f && std::fabs(degrees) < 180.0f)) {
    session_note(session, "两线角度的绝对值要大于 0° 且小于 180°");
    return;
  }
  float target = side * DEG2RADF(std::fabs(degrees));
  if (picked_sector) {
    const bool reverse_a = session->dim_angle_sector_flags & SKETCH_CONS_ANGLE_RAY_A_REVERSE;
    const bool reverse_b = session->dim_angle_sector_flags & SKETCH_CONS_ANGLE_RAY_B_REVERSE;
    const float2 ray_a = reverse_a ? -da : da;
    const float2 ray_b = reverse_b ? -db : db;
    float sector = std::atan2(ray_a.x * ray_b.y - ray_a.y * ray_b.x, math::dot(ray_a, ray_b));
    if (std::fabs(sector) < 1.0e-6f) {
      sector = side;
    }
    float desired = (sector < 0.0f ? -1.0f : 1.0f) * DEG2RADF(std::fabs(degrees));
    if (degrees < 0.0f) {
      desired = -desired;
    }
    const float offset = (reverse_a ? float(M_PI) : 0.0f) - (reverse_b ? float(M_PI) : 0.0f);
    target = session_wrap_angle(desired + offset);
  }
  int ci = -1;
  float order = 1.0f;
  for (int i = 0; i < sk->constraints_num && ci < 0; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type == SKETCH_CONS_ANGLE && c.entity_a == a && c.entity_b == b) {
      ci = i;
    }
    else if (c.type == SKETCH_CONS_ANGLE && c.entity_a == b && c.entity_b == a) {
      ci = i;
      order = -1.0f;
    }
  }
  if (ci >= 0 && (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE)) {
    session_promote_measured(sk, ci);
  }
  if (ci >= 0 && (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE)) {
    session_note(session, "这个角度是参考尺寸。Shift+D 改回驱动尺寸后再改数值");
    return;
  }
  const int before = sk->constraints_num;
  if (ci < 0) {
    char name[32];
    SNPRINTF(name, "ang%d", b);
    ci = session_add_constraint(sk, SKETCH_CONS_ANGLE, a, b, 0, 0, now, name);
  }
  if (picked_sector) {
    int stored_flags = session->dim_angle_sector_flags;
    if (order < 0.0f) {
      const bool reverse_a = stored_flags & SKETCH_CONS_ANGLE_RAY_A_REVERSE;
      const bool reverse_b = stored_flags & SKETCH_CONS_ANGLE_RAY_B_REVERSE;
      stored_flags &= ~(SKETCH_CONS_ANGLE_RAY_A_REVERSE | SKETCH_CONS_ANGLE_RAY_B_REVERSE);
      stored_flags |= reverse_a ? SKETCH_CONS_ANGLE_RAY_B_REVERSE : 0;
      stored_flags |= reverse_b ? SKETCH_CONS_ANGLE_RAY_A_REVERSE : 0;
    }
    const int sector_mask = SKETCH_CONS_ANGLE_SECTOR_SET | SKETCH_CONS_ANGLE_RAY_A_REVERSE |
                            SKETCH_CONS_ANGLE_RAY_B_REVERSE;
    sk->constraints[ci].flag = (sk->constraints[ci].flag & ~sector_mask) | stored_flags;
  }
  session_edit_new_dimension(C, session, sk, ci, before, order * target);
}

/** Return the cursor-selected ray directions for two non-parallel lines, or -1 on a boundary. */
static int session_angle_sector_flags(const Sketch *sk, int a, int b, const float xy[2])
{
  if (a < 0 || b < 0 || a >= sk->entities_num || b >= sk->entities_num || a == b ||
      sk->entities[a].type != SKETCH_ENT_LINE || sk->entities[b].type != SKETCH_ENT_LINE)
  {
    return -1;
  }
  const SketchEntity &ea = sk->entities[a];
  const SketchEntity &eb = sk->entities[b];
  if (!session_idx_ok(sk, ea.p0) || !session_idx_ok(sk, ea.p1) || !session_idx_ok(sk, eb.p0) ||
      !session_idx_ok(sk, eb.p1))
  {
    return -1;
  }
  const float2 a0(sk->points[ea.p0].co), b0(sk->points[eb.p0].co);
  const float2 da = float2(sk->points[ea.p1].co) - a0;
  const float2 db = float2(sk->points[eb.p1].co) - b0;
  const float den = da.x * db.y - da.y * db.x;
  const float scale = math::length(da) * math::length(db);
  if (scale < 1.0e-10f || std::fabs(den) < 1.0e-7f * scale) {
    return -1;
  }
  const float2 between = b0 - a0;
  const float t = (between.x * db.y - between.y * db.x) / den;
  const float2 from_corner = float2(xy[0], xy[1]) - (a0 + da * t);
  const float along_a = math::dot(from_corner, da);
  const float along_b = math::dot(from_corner, db);
  const float cursor_scale = std::max(math::length(from_corner), 1.0e-4f);
  if (std::fabs(along_a) < 1.0e-7f * math::length(da) * cursor_scale ||
      std::fabs(along_b) < 1.0e-7f * math::length(db) * cursor_scale)
  {
    return -1;
  }
  return SKETCH_CONS_ANGLE_SECTOR_SET |
         (along_a < 0.0f ? SKETCH_CONS_ANGLE_RAY_A_REVERSE : 0) |
         (along_b < 0.0f ? SKETCH_CONS_ANGLE_RAY_B_REVERSE : 0);
}

/** The direction of the picked line from the sketch X axis, in degrees as typed (signed). */
static void session_type_angle_x(bContext *C, SketchSession *session, Sketch *sk, float degrees)
{
  const int line = session->active_line;
  if (line < 0 || line >= sk->entities_num || sk->entities[line].type != SKETCH_ENT_LINE) {
    return;
  }
  const SketchEntity &e = sk->entities[line];
  const float2 d = float2(sk->points[e.p1].co) - float2(sk->points[e.p0].co);
  int ci = -1;
  for (int i = 0; i < sk->constraints_num && ci < 0; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type == SKETCH_CONS_ANGLE && c.entity_a == line && c.entity_b < 0) {
      ci = i;
    }
  }
  if (ci >= 0 && (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE)) {
    session_promote_measured(sk, ci);
  }
  if (ci >= 0 && (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE)) {
    session_note(session, "这条线的角度是参考尺寸。Shift+D 改回驱动尺寸后再改数值");
    return;
  }
  const int before = sk->constraints_num;
  if (ci < 0) {
    char name[32];
    SNPRINTF(name, "dir%d", line);
    ci = session_add_constraint(sk, SKETCH_CONS_ANGLE, line, -1, 0, 0, std::atan2(d.y, d.x), name);
  }
  session_edit_new_dimension(C, session, sk, ci, before, DEG2RADF(degrees));
}

/* A setting picked from the menu that waits for its number: of the picked helix, in
 * editcurve_sketch_b_helix.inc, and of the picked array along a curve, in
 * editcurve_sketch_b_array.inc. */
static bool session_helix_take_number(bContext *C, SketchSession *session, Sketch *sk, float value);
static bool session_curve_pattern_take_number(bContext *C, SketchSession *session, Sketch *sk, float value);
/* The count of picked curves between two curves, in editcurve_sketch_b_offset.inc. */
static bool session_tween_take_number(bContext *C, SketchSession *session, Sketch *sk, float value);
/* The weight of a control point, in editcurve_sketch_cv_weight.inc. */
static bool session_weight_take_number(bContext *C, SketchSession *session, Sketch *sk, float value);
/* The value of the last deform, in editcurve_sketch_c_deform.inc. */
static bool session_deform_take_number(bContext *C, SketchSession *session, Sketch *sk, float value);

static void session_apply_number(bContext *C, SketchSession *session, Sketch *sk, float value)
{
  /* A typed value ends a D cycle on a line: the next D starts at its length again. */
  session->dim_line_cycle = -1;
  if (session_weight_take_number(C, session, sk, value) || session_deform_take_number(C, session, sk, value) ||
      session_helix_take_number(C, session, sk, value) ||
      session_curve_pattern_take_number(C, session, sk, value) ||
      session_tween_take_number(C, session, sk, value))
  {
    return;
  }
  if (session_recount_pattern(C, session, value)) {
    return;
  }
  if (session_recount_picked_pattern(C, session, sk, value)) {
    return;
  }
  if (session_draw_count_number(C, session, value) || session_draw_recount_picked(C, session, sk, value)) {
    return;
  }
  if (session->active_cons >= 0 && session->active_cons < sk->constraints_num) {
    const int ci = session->active_cons;
    const SketchConstraint &c = sk->constraints[ci];
    const float keep_side = (c.value < 0.0f) ? -1.0f : 1.0f;
    float to = value;
    std::function<void(Sketch *)> prepare;
    Vector<int> followers;
    if (c.type == SKETCH_CONS_ANGLE) {
      to = DEG2RADF(value);
      if (c.entity_b >= 0 && (c.flag & SKETCH_CONS_ANGLE_SECTOR_SET)) {
        if (!(std::fabs(value) > 1.0e-5f && std::fabs(value) < 180.0f)) {
          session_note(session, "两线角度的绝对值要大于 0° 且小于 180°");
          return;
        }
        const float sector = session_angle_sector_value(c);
        const float direction = (sector < 0.0f ? -1.0f : 1.0f) * (value < 0.0f ? -1.0f : 1.0f);
        const float desired = direction * DEG2RADF(std::fabs(value));
        const float offset = ((c.flag & SKETCH_CONS_ANGLE_RAY_A_REVERSE) ? float(M_PI) : 0.0f) -
                             ((c.flag & SKETCH_CONS_ANGLE_RAY_B_REVERSE) ? float(M_PI) : 0.0f);
        to = session_wrap_angle(desired + offset);
      }
      else if (c.entity_b >= 0 || sk->entities[c.entity_a].type == SKETCH_ENT_ARC) {
        /* Between two lines and the sweep of an arc, the sign is the side: it stays. */
        to = keep_side * std::fabs(to);
      }
      if (c.entity_b < 0 && sk->entities[c.entity_a].type == SKETCH_ENT_SPLINE && !(c.flag & SKETCH_CONS_REFERENCE)) {
        const int ent = c.entity_a;
        const bool at_end = c.sub_a == SKETCH_SUB_P1;
        prepare = [ent, at_end, to](Sketch *s) { session_turn_spline_end(s, ent, at_end, to); };
      }
    }
    else if (c.type == SKETCH_CONS_OFFSET ||
             (c.type == SKETCH_CONS_DISTANCE && (c.sub_a == SKETCH_SUB_BODY || c.sub_b == SKETCH_SUB_BODY ||
                                                  (c.flag & (SKETCH_CONS_ALONG_X | SKETCH_CONS_ALONG_Y)))))
    {
      /* A signed distance keeps its side. */
      to = keep_side * std::fabs(value);
    }
    else if (c.type == SKETCH_CONS_RATIO && sk->entities[c.entity_a].type == SKETCH_ENT_CONIC) {
      /* rho: an ellipse below 0.5, a hyperbola above, never the line or the corner. */
      if (!(value > 0.0f && value < 1.0f)) {
        session_note(session, "rho 要在 0 和 1 之间");
        return;
      }
    }
    else if (ELEM(c.type, SKETCH_CONS_DISTANCE, SKETCH_CONS_RATIO, SKETCH_CONS_CURVATURE)) {
    }
    else if (c.type == SKETCH_CONS_RADIUS) {
      /* A diameter is typed as a diameter and kept as a radius. */
      to = (c.flag & SKETCH_CONS_DIAMETER) ? 0.5f * value : value;
    }
    else {
      return;
    }
    if (c.flag & SKETCH_CONS_REFERENCE) {
      /* A size measured when the shape was drawn gives way to what is typed; one the user made a
       * reference with Shift+D keeps its meaning. */
      if (!session_promote_measured(sk, ci)) {
        session_note(session, "这是参考尺寸，只显示不驱动。Shift+D 改回驱动尺寸后再改数值");
        return;
      }
    }
    if (c.type == SKETCH_CONS_OFFSET && sk->names != nullptr) {
      /* The other pieces of an offset loop share the name and follow, each on its own side. */
      const char *name = sk->names + size_t(ci) * 64;
      for (int i = 0; name[0] != '\0' && i < sk->constraints_num; i++) {
        if (i != ci && sk->constraints[i].type == SKETCH_CONS_OFFSET && STREQ(sk->names + size_t(i) * 64, name)) {
          followers.append(i);
        }
      }
    }
    if (session_edit_dimension(C, session, sk, ci, to, -1, prepare, followers)) {
      session_note(session, "已改这个尺寸。再打数字可以继续改");
    }
    return;
  }
  if (session->dim_mode == SKETCH_DIM_ANGLE) {
    session_type_angle(C, session, sk, value);
    return;
  }
  if (session->dim_mode == SKETCH_DIM_ANGLE_X) {
    session_type_angle_x(C, session, sk, value);
    return;
  }
  if (ELEM(session->dim_mode, SKETCH_DIM_RADIUS, SKETCH_DIM_DIAMETER)) {
    session_type_radius(C, session, sk, session->dim_mode == SKETCH_DIM_DIAMETER ? 0.5f * value : value);
    return;
  }
  if (session->active_line >= 0 && session->active_line < sk->entities_num &&
      sk->entities[session->active_line].type == SKETCH_ENT_POINT)
  {
    for (int i = sk->constraints_num - 1; i >= 0; i--) {
      const SketchConstraint &c = sk->constraints[i];
      if (c.type == SKETCH_CONS_DISTANCE && c.entity_a == session->active_line &&
          c.sub_b == SKETCH_SUB_BODY)
      {
        /* Signed: a point inside a circle stays inside. */
        session_edit_dimension(C, session, sk, i, ((c.value < 0.0f) ? -1.0f : 1.0f) * std::fabs(value));
        return;
      }
    }
    return;
  }
  if (session->active_line >= 0) {
    session_type_length(C, session, sk, value);
    return;
  }
  if (session->tool == SKETCH_TOOL_LINE && session_idx_ok(sk, session->anchor) && session->hover_ok) {
    float dx = session->hover[0] - sk->points[session->anchor].co[0];
    float dy = session->hover[1] - sk->points[session->anchor].co[1];
    const float len = std::hypot(dx, dy);
    if (len > 1.0e-8f) {
      session->hover[0] = sk->points[session->anchor].co[0] + dx / len * value;
      session->hover[1] = sk->points[session->anchor].co[1] + dy / len * value;
    }
    return;
  }
  session_solve(C, session, sk, true);
}

/** What #sketch_use_sheet_refs took in. */
struct SheetRefCounts {
  int edges = 0;
  int verts = 0;
  int faces = 0;
  int sections = 0;
  int curves = 0;
};

/* In editcurve_sketch_feature.inc. */
static bool sketch_use_sheet_refs(bContext *C, Object *ob, Sketch *sk, bool section, SheetRefCounts &r_counts);
static void sketch_sheet_refs_note(const SheetRefCounts &n, bool section, char *r_text, size_t len);
static int sketch_project_sheet_edge(Object *ob, Sketch *sk, Object *sheet, int edge_id);
static int sketch_use_face_edges(bContext *C,
                                 Object *ob,
                                 Sketch *sk,
                                 const float *orig,
                                 const float *dir,
                                 bool holes,
                                 int *r_face,
                                 int *r_loops,
                                 bool fallback = true);

static bool session_project_edge(bContext *C, SketchSession *session, Sketch *sk, const wmEvent *event)
{
  ARegion *region = session->region;
  if (region == nullptr) {
    return false;
  }
  const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
  float best = 22.0f * 22.0f;
  float best_a[3] = {};
  float best_b[3] = {};
  bool found = false;
  Object *best_ob = nullptr;
  int best_v[2] = {-1, -1};
  int best_vcount = 0;
  const Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
    if (ob == nullptr || ob == session->ob || ob->type != OB_MESH || ob->data == nullptr) {
      continue;
    }
    /* With modifiers, the edges the view shows: those of the evaluated mesh. */
    float4x4 world = ob->object_to_world();
    const Mesh *eval_mesh = session_eval_mesh(depsgraph, ob, &world);
    const Mesh *mesh = (eval_mesh != nullptr) ? eval_mesh : id_cast<Mesh *>(ob->data);
    const Span<float3> verts = mesh->vert_positions();
    const Span<int2> edges = mesh->edges();
    for (const int2 &edge : edges) {
      if (edge[0] < 0 || edge[1] < 0 || edge[0] >= verts.size() || edge[1] >= verts.size()) {
        continue;
      }
      const float3 w0 = math::transform_point(world, verts[edge[0]]);
      const float3 w1 = math::transform_point(world, verts[edge[1]]);
      const float p0[3] = {w0.x, w0.y, w0.z};
      const float p1[3] = {w1.x, w1.y, w1.z};
      float s0[2], s1[2];
      if (ED_view3d_project_float_global(region, p0, s0, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK ||
          ED_view3d_project_float_global(region, p1, s1, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK)
      {
        continue;
      }
      const float dx = s1[0] - s0[0];
      const float dy = s1[1] - s0[1];
      const float lab2 = dx * dx + dy * dy;
      float t = 0.0f;
      if (lab2 > 1.0e-6f) {
        t = std::clamp(((mval[0] - s0[0]) * dx + (mval[1] - s0[1]) * dy) / lab2, 0.0f, 1.0f);
      }
      const float qx = s0[0] + dx * t;
      const float qy = s0[1] + dy * t;
      const float d2 = (qx - mval[0]) * (qx - mval[0]) + (qy - mval[1]) * (qy - mval[1]);
      if (d2 < best) {
        best = d2;
        copy_v3_v3(best_a, p0);
        copy_v3_v3(best_b, p1);
        found = true;
        best_ob = ob;
        best_v[0] = edge[0];
        best_v[1] = edge[1];
        best_vcount = (eval_mesh != nullptr) ? eval_mesh->verts_num : 0;
      }
    }
  }
  CTX_DATA_END;
  /* A sheet edge nearer on screen than any mesh edge: its exact curve, linked to the sheet. */
  Object *best_sheet = nullptr;
  int best_edge = 0;
  float best_px = std::sqrt(best);
  CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
    if (ob == session->ob || ob->type != OB_SURF || !ed_sheet_is_body(ob)) {
      continue;
    }
    float px = 0.0f;
    const int edge_id = ed_sheet_edge_at_px(region, ob, mval, best_px, &px);
    if (edge_id != 0 && px < best_px) {
      best_px = px;
      best_sheet = ob;
      best_edge = edge_id;
    }
  }
  CTX_DATA_END;
  if (best_sheet != nullptr) {
    return sketch_project_sheet_edge(session->ob, sk, best_sheet, best_edge) > 0;
  }
  if (!found) {
    return false;
  }
  float xy0[2], xy1[2];
  if (!session_to_xy(sk, best_a, xy0) || !session_to_xy(sk, best_b, xy1)) {
    return false;
  }
  const int p0 = session_place_point(sk, xy0, 1.0e-4f, false, 0.0f, false);
  const int p1 = session_place_point(sk, xy1, 1.0e-4f, false, 0.0f, false);
  if (p0 == p1) {
    return false;
  }
  /* No length or direction of its own: the model drives it through its linked ends. */
  session_add_entity(sk, SKETCH_ENT_LINE, p0, p1, -1, 0.0f, 0.0f);
  /* Each end on a linked reference point, so the line follows the edge when the model changes.
   * With modifiers the ends are vertices of the evaluated mesh, kept with its vertex count. */
  const float *world[2] = {best_a, best_b};
  const int ends[2] = {p0, p1};
  for (int k = 0; k < 2; k++) {
    const float co[2] = {sk->points[ends[k]].co[0], sk->points[ends[k]].co[1]};
    const int ref = session_ref_point(sk, co);
    const int pent = session_point_entity(sk, ends[k]);
    session_add_constraint(sk, SKETCH_CONS_COINCIDENT, pent, ref, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, nullptr);
    session_link_add(session->ob, best_ob, best_v[k], best_vcount, world[k], co);
  }
  return true;
}

/**
 * Shift+J on a mesh: the edge loop of the face the ray meets first, projected onto the sketch
 * plane. Every corner sits on a reference point linked to its vertex (of the evaluated mesh when
 * there are modifiers), so the loop follows edits of the mesh as J projections do.
 * \return The number of lines added, or -1 when the ray meets no mesh face.
 */
static int session_project_mesh_face(bContext *C, SketchSession *session, Sketch *sk, const float orig[3], const float dir[3])
{
  const Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  float best_t = 1.0e30f;
  Object *best_ob = nullptr;
  int best_face = -1;
  CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
    if (ob == nullptr || ob == session->ob || ob->type != OB_MESH || ob->data == nullptr) {
      continue;
    }
    float4x4 world = ob->object_to_world();
    const Mesh *eval_mesh = session_eval_mesh(depsgraph, ob, &world);
    const Mesh *mesh = (eval_mesh != nullptr) ? eval_mesh : id_cast<Mesh *>(ob->data);
    const Span<float3> verts = mesh->vert_positions();
    const Span<int> corners = mesh->corner_verts();
    const Span<int3> tris = mesh->corner_tris();
    const Span<int> tri_faces = mesh->corner_tri_faces();
    for (const int t : tris.index_range()) {
      const int3 &tri = tris[t];
      const float3 w0 = math::transform_point(world, verts[corners[tri[0]]]);
      const float3 w1 = math::transform_point(world, verts[corners[tri[1]]]);
      const float3 w2 = math::transform_point(world, verts[corners[tri[2]]]);
      float lambda = 0.0f;
      if (isect_ray_tri_v3(orig, dir, w0, w1, w2, &lambda, nullptr) && lambda > 0.0f && lambda < best_t) {
        best_t = lambda;
        best_ob = ob;
        best_face = tri_faces[t];
      }
    }
  }
  CTX_DATA_END;
  if (best_ob == nullptr) {
    return -1;
  }
  float4x4 world = best_ob->object_to_world();
  const Mesh *eval_mesh = session_eval_mesh(depsgraph, best_ob, &world);
  const Mesh *mesh = (eval_mesh != nullptr) ? eval_mesh : id_cast<Mesh *>(best_ob->data);
  const int vcount = (eval_mesh != nullptr) ? eval_mesh->verts_num : 0;
  const Span<float3> verts = mesh->vert_positions();
  const Span<int> corners = mesh->corner_verts();
  const IndexRange face = mesh->faces()[best_face];
  Vector<int> pts;
  for (const int corner : face) {
    const int v = corners[corner];
    const float3 w = math::transform_point(world, verts[v]);
    float xy[2];
    if (!session_to_xy(sk, w, xy)) {
      return -1;
    }
    const int p = session_place_point(sk, xy, 1.0e-4f, false, 0.0f, false);
    if (!pts.is_empty() && pts.last() == p) {
      continue;
    }
    pts.append(p);
    const float co[2] = {sk->points[p].co[0], sk->points[p].co[1]};
    const int ref = session_ref_point(sk, co);
    const int pent = session_point_entity(sk, p);
    session_add_constraint(sk, SKETCH_CONS_COINCIDENT, pent, ref, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, nullptr);
    session_link_add(session->ob, best_ob, v, vcount, w, co);
  }
  if (pts.size() > 2 && pts.first() == pts.last()) {
    pts.pop_last();
  }
  if (pts.size() < 2) {
    return -1;
  }
  int added = 0;
  for (int i = 0; i < int(pts.size()); i++) {
    const int a = pts[i];
    const int b = pts[(i + 1) % pts.size()];
    if (a != b && (pts.size() > 2 || i == 0)) {
      session_add_entity(sk, SKETCH_ENT_LINE, a, b, -1, 0.0f, 0.0f);
      added++;
    }
  }
  return added;
}

/** Tools that read a typed number as their own setting (sides, radius, distance) when clicking. */
static bool session_tool_takes_number(const SketchSession *session)
{
  return ELEM(session->tool,
              SKETCH_TOOL_POLYGON,
              SKETCH_TOOL_SPIRAL,
              SKETCH_TOOL_CONIC,
              SKETCH_TOOL_FILLET,
              SKETCH_TOOL_CHAMFER,
              SKETCH_TOOL_OFFSET,
              SKETCH_TOOL_TCIRCLE);
}

/** Create a regular polygon and retain the radius the user clicked, including for an outside one. */
static int session_polygon_build(Sketch *sk,
                                 const int center_point,
                                 const float center[2],
                                 const float click_radius,
                                 const int sides,
                                 const float orientation,
                                 const bool outside,
                                 const float z,
                                 const bool as_3d)
{
  const int count = std::clamp(sides, 3, 24);
  const float half = 3.14159265f / float(count);
  const float radius = click_radius / (outside ? std::cos(half) : 1.0f);
  const float a0 = orientation - (outside ? half : 0.0f);
  const int rim = session_add_entity(sk, SKETCH_ENT_ARC, center_point, -1, -1, radius, click_radius);
  sk->entities[rim].flag |= SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_POLYGON_RIM;
  if (outside) {
    sk->entities[rim].flag |= SKETCH_ENT_POLYGON_OUTSIDE;
  }
  int ids[24];
  for (int side = 0; side < count; side++) {
    const float angle = a0 + float(side) / float(count) * 6.2831853f;
    ids[side] = session_add_point(
        sk, center[0] + std::cos(angle) * radius, center[1] + std::sin(angle) * radius, 0, z, as_3d);
    const int point_ent = session_point_entity(sk, ids[side]);
    session_add_constraint(
        sk, SKETCH_CONS_COINCIDENT, point_ent, rim, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
  }
  int first = -1;
  for (int side = 0; side < count; side++) {
    const int line = session_add_entity(sk, SKETCH_ENT_LINE, ids[side], ids[(side + 1) % count], -1, 0.0f, 0.0f);
    if (side == 0) {
      first = line;
    }
    else {
      session_add_constraint(sk, SKETCH_CONS_EQUAL, first, line, 0, 0, 0.0f, nullptr);
    }
  }
  return first;
}

/* Round 4, C1: polygon by edge, star, rounded rectangle. */
#include "editcurve_sketch_c_shapes.inc"

/** Rebuild the regular polygon containing #SketchSession.active_line with a new side count. */
static bool session_polygon_edit_sides(
    bContext *C, SketchSession *session, Sketch *sk, const int requested_sides)
{
  const int seed = session->active_line;
  if (seed < 0 || seed >= sk->entities_num || sk->entities[seed].type != SKETCH_ENT_LINE) {
    return false;
  }
  Vector<int> sides = {seed};
  bool changed = true;
  while (changed) {
    changed = false;
    for (int con_i = 0; con_i < sk->constraints_num; con_i++) {
      const SketchConstraint &con = sk->constraints[con_i];
      if (con.type != SKETCH_CONS_EQUAL) {
        continue;
      }
      for (const int side : Vector<int>(sides)) {
        const int other = con.entity_a == side ? con.entity_b : con.entity_b == side ? con.entity_a : -1;
        if (other < 0 || other >= sk->entities_num || sk->entities[other].type != SKETCH_ENT_LINE ||
            sides.contains(other))
        {
          continue;
        }
        sides.append(other);
        changed = true;
      }
    }
  }
  if (sides.size() < 3) {
    return false;
  }
  const SketchEntity first_side = sk->entities[seed];
  const float *v0 = sk->points[first_side.p0].co;
  const float *v1 = sk->points[first_side.p1].co;
  int rim = -1;
  int rim_matches = 0;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &candidate = sk->entities[i];
    if (candidate.type != SKETCH_ENT_ARC || !(candidate.flag & SKETCH_ENT_POLYGON_RIM) ||
        !session_idx_ok(sk, candidate.p0))
    {
      continue;
    }
    const float *center = sk->points[candidate.p0].co;
    int matches = 0;
    Set<int> vertices;
    for (const int side : sides) {
      vertices.add(sk->entities[side].p0);
      vertices.add(sk->entities[side].p1);
    }
    for (const int point : vertices) {
      if (std::fabs(len_v2v2(center, sk->points[point].co) - candidate.radius) < 1.0e-3f) {
        matches++;
      }
    }
    if (matches > rim_matches) {
      rim = i;
      rim_matches = matches;
    }
  }
  if (rim < 0 || rim_matches < sides.size()) {
    return false;
  }
  if (rim_matches != sides.size()) {
    return false;
  }
  const SketchEntity rim_entity = sk->entities[rim];
  const float center[2] = {sk->points[rim_entity.p0].co[0], sk->points[rim_entity.p0].co[1]};
  const float click_radius = rim_entity.sweep;
  const bool outside = (rim_entity.flag & SKETCH_ENT_POLYGON_OUTSIDE) != 0;
  const float angle = outside ?
                          std::atan2(0.5f * (v0[1] + v1[1]) - center[1],
                                     0.5f * (v0[0] + v1[0]) - center[0]) :
                          std::atan2(v0[1] - center[1], v0[0] - center[0]);
  const float z = session_point_local_z(sk->points[first_side.p0]);
  const bool as_3d = (sk->points[first_side.p0].flag & SKETCH_POINT_3D) != 0;
  const int count = std::clamp(requested_sides, 3, 24);
  if (count == sides.size()) {
    return true;
  }
  sides.append(rim);
  session_delete_entities(sk, sides);
  const int center_point = session_add_point(sk, center[0], center[1], 0, z, as_3d);
  session->active_line = session_polygon_build(
      sk, center_point, center, click_radius, count, angle, outside, z, as_3d);
  session_solve(C, session, sk, true);
  session_note(session, "已修改正多边形边数");
  return session->active_line >= 0;
}

/** Create a sampled Archimedean spiral and keep its editable radius and turn count on the spline. */
static int session_spiral_build(
    Sketch *sk, const float center[2], const float radius, const int turns, const float z, const bool as_3d)
{
  const int count = std::clamp(turns, 1, 32) * 18 + 1;
  Vector<int> ids;
  ids.reserve(count);
  for (int i = 0; i < count; i++) {
    const float t = float(i) / float(count - 1);
    const float angle = t * float(turns) * 6.2831853f;
    const float r = t * radius;
    ids.append(session_add_point(sk, center[0] + std::cos(angle) * r, center[1] + std::sin(angle) * r, 0, z, as_3d));
  }
  const int spiral = session_push_spline(sk, ids.data(), count, 3);
  sk->entities[spiral].flag |= SKETCH_ENT_SPIRAL;
  sk->entities[spiral].radius = radius;
  sk->entities[spiral].sweep = float(turns);
  return spiral;
}

static bool session_spiral_edit_turns(
    bContext *C, SketchSession *session, Sketch *sk, const int requested_turns)
{
  const int ent = session->active_line;
  if (!session_idx_ok(sk, ent) || sk->entities[ent].type != SKETCH_ENT_SPLINE ||
      !(sk->entities[ent].flag & SKETCH_ENT_SPIRAL))
  {
    return false;
  }
  const SketchEntity spiral = sk->entities[ent];
  const int turns = std::clamp(requested_turns, 1, 32);
  if (int(spiral.sweep + 0.5f) == turns) {
    return true;
  }
  if (spiral.p1 < 2 || spiral.p0 < 0 || spiral.p0 + spiral.p1 > sk->extra_pts_num) {
    return false;
  }
  const int first = sk->extra_pts[spiral.p0];
  const int last = sk->extra_pts[spiral.p0 + spiral.p1 - 1];
  if (!session_idx_ok(sk, first) || !session_idx_ok(sk, last)) {
    return false;
  }
  const float center[2] = {sk->points[first].co[0], sk->points[first].co[1]};
  const float radius = spiral.radius;
  const float z = session_point_local_z(sk->points[first]);
  const bool as_3d = (sk->points[first].flag & SKETCH_POINT_3D) != 0;
  const Vector<int> remove = {ent};
  session_delete_entities(sk, remove);
  session->active_line = session_spiral_build(sk, center, radius, turns, z, as_3d);
  session_solve(C, session, sk, true);
  session_note(session, "已修改螺旋线圈数");
  return session->active_line >= 0;
}

/** Move the rubber band of the open stroke to the typed sizes. */
static void session_live_refresh(SketchSession *session)
{
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return;
  }
  float xy[2] = {session->cursor_xy[0], session->cursor_xy[1]};
  session_live_apply(session, sk, xy);
  session->hover[0] = xy[0];
  session->hover[1] = xy[1];
  BKE_sketch_free(sk);
}

/**
 * Before a command changes the sketch in the middle of a stroke. A line chain whose last point
 * is already part of a line stays open and the command becomes a step of its own. A stroke that
 * has only placed its first point is dropped.
 * \return True when the sketch was restored and has to be read again.
 */
static bool session_settle_stroke(bContext *C, SketchSession *session)
{
  if (session->phase == 0) {
    return false;
  }
  const bool pending = session->base != nullptr &&
                       !session_state_equals_current(session->ob, session->base);
  if (pending || session->phase == SKETCH_PHASE_MOVE || session->phase == SKETCH_PHASE_DRAG) {
    session_cancel_stroke(C, session);
    return true;
  }
  session->step_done = true;
  return false;
}

static void session_basis_from_viewquat(Sketch *sk, const float viewquat[4])
{
  float origin[3];
  copy_v3_v3(origin, sk->basis[3]);
  const float iviewquat[4] = {-viewquat[0], viewquat[1], viewquat[2], viewquat[3]};
  float mat[4][4];
  quat_to_mat4(mat, iviewquat);
  copy_v3_v3(sk->basis[0], mat[0]);
  copy_v3_v3(sk->basis[1], mat[1]);
  copy_v3_v3(sk->basis[2], mat[2]);
  normalize_v3(sk->basis[0]);
  normalize_v3(sk->basis[1]);
  normalize_v3(sk->basis[2]);
  copy_v3_v3(sk->basis[3], origin);
  sk->basis[3][3] = 1.0f;
}

static void session_set_viewquat(bContext *C, const float quat[4], const float origin[3])
{
  ARegion *region = CTX_wm_region(C);
  if (region == nullptr || region->regiondata == nullptr) {
    return;
  }
  RegionView3D *rv3d = static_cast<RegionView3D *>(region->regiondata);
  copy_qt_qt(rv3d->viewquat, quat);
  rv3d->view = RV3D_VIEW_USER;
  rv3d->persp = RV3D_ORTHO;
  negate_v3_v3(rv3d->ofs, origin);
  ED_region_tag_redraw(region);
}

/** Turn the view to \a axis, easing over the user's smooth-view time rather than snapping: a jump
 * leaves no trace of how the view got there, and the plane it is now on is hard to read. */
static void session_call_view_axis(bContext *C, const char *axis)
{
  wmOperatorType *ot = WM_operatortype_find("VIEW3D_OT_view_axis", false);
  if (ot == nullptr) {
    return;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  RNA_enum_set_identifier(C, &ptr, "type", axis);
  /* Invoke reads U.smooth_viewtx; exec has none, so it would always snap. */
  WM_operator_name_call_ptr(C, ot, wm::OpCallContext::InvokeRegionWin, &ptr, nullptr);
  WM_operator_properties_free(&ptr);
}

static void session_align_view_to_basis(bContext *C, const Sketch *sk)
{
  float placed[4][4];
  session_sketch_world_matrix((session_live != nullptr) ? session_live->ob : nullptr, sk, placed);
  float mat[3][3];
  copy_v3_v3(mat[0], placed[0]);
  copy_v3_v3(mat[1], placed[1]);
  copy_v3_v3(mat[2], placed[2]);
  float iviewquat[4];
  mat3_to_quat(iviewquat, mat);
  const float viewquat[4] = {-iviewquat[0], iviewquat[1], iviewquat[2], iviewquat[3]};
  session_set_viewquat(C, viewquat, placed[3]);
}

#include "editcurve_sketch_plane.inc"

/**
 * What a constraint command acts on, in the order it was picked: the selection, else the previous
 * and the current line (the last two drawn or picked).
 */
static Vector<int> session_picks(const SketchSession *session, const Sketch *sk)
{
  Vector<int> out;
  auto ok = [&](int e) {
    return e >= 0 && e < sk->entities_num &&
           !(sk->entities[e].flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED));
  };
  for (const int e : session->sel) {
    if (ok(e)) {
      out.append_non_duplicates(e);
    }
  }
  if (!out.is_empty()) {
    return out;
  }
  for (const int e : {session->prev_line, session->active_line}) {
    if (ok(e)) {
      out.append_non_duplicates(e);
    }
  }
  return out;
}

static bool session_lines_parallel_now(const Sketch *sk, int a, int b)
{
  const SketchEntity &ea = sk->entities[a];
  const SketchEntity &eb = sk->entities[b];
  const float ax = sk->points[ea.p1].co[0] - sk->points[ea.p0].co[0];
  const float ay = sk->points[ea.p1].co[1] - sk->points[ea.p0].co[1];
  const float bx = sk->points[eb.p1].co[0] - sk->points[eb.p0].co[0];
  const float by = sk->points[eb.p1].co[1] - sk->points[eb.p0].co[1];
  return std::fabs(ax * by - ay * bx) < 0.02f * std::hypot(ax, ay) * std::hypot(bx, by);
}

static bool session_is_full_circle(const SketchEntity &e)
{
  return e.type == SKETCH_ENT_ARC && e.p1 < 0 && e.p2 < 0;
}

static bool session_has_pair_constraint(const Sketch *sk, int type, int a, int b)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type == type && ((c.entity_a == a && c.entity_b == b) || (c.entity_a == b && c.entity_b == a))) {
      return true;
    }
  }
  return false;
}

/** Two lines already held parallel: both horizontal, both vertical, or a parallel constraint. */
static bool session_lines_held_parallel(const Sketch *sk, int a, int b)
{
  for (const int axis : {SKETCH_CONS_HORIZONTAL, SKETCH_CONS_VERTICAL}) {
    bool ha = false, hb = false;
    for (int i = 0; i < sk->constraints_num; i++) {
      const SketchConstraint &c = sk->constraints[i];
      ha |= c.type == axis && c.entity_a == a;
      hb |= c.type == axis && c.entity_a == b;
    }
    if (ha && hb) {
      return true;
    }
  }
  return session_has_pair_constraint(sk, SKETCH_CONS_PARALLEL, a, b) ||
         session_has_pair_constraint(sk, SKETCH_CONS_COLLINEAR, a, b) ||
         session_has_pair_constraint(sk, SKETCH_CONS_OFFSET, a, b);
}

/* -------------------------------------------------------------------- */
/** \name Mirror and patterns
 *
 * Real copies held by constraints, not the generators of the solver: the generators rebuild their
 * copies before every solve and move entity indexes under the session's selection. The copies
 * follow the picked curves when those change. Shared ends stay shared, an arc keeps its sweep,
 * and the end of an arc is left to the arc (its center, start and sweep place it already).
 * \{ */

/** How a pattern places one copy of a point, and holds it there. */
struct SessionCopier {
  /** Where the copy of a point goes; false when the point maps onto itself. */
  std::function<bool(const float p[2], float r_q[2])> place;
  /** Constrain copy \a q of seed point \a p. */
  std::function<void(int p, int q)> hold;
  bool reverses = false;
  bool rigid_pattern = false;
  int copy_index = 0;
};

/** Rigid array geometry is cloned in seed space; the kernel solver applies its single placement. */
static bool session_pattern_identity_place(const float p[2], float r_q[2])
{
  copy_v2_v2(r_q, p);
  return true;
}

static bool session_pattern_geometry_fits(const Sketch *sk,
                                          const Span<int> seeds,
                                          const int instances)
{
  if (instances < 2 || instances > bke::sketch_pattern::pattern_max_instances) {
    return false;
  }
  Set<int> points;
  int64_t entities_per_copy = 0;
  int64_t extra_points_per_copy = 0;
  for (const int ent : seeds) {
    if (ent < 0 || ent >= sk->entities_num) {
      return false;
    }
    Vector<int> entity_points;
    session_ent_points(sk, sk->entities[ent], entity_points);
    points.add_multiple(entity_points);
    entities_per_copy++;
    if (sk->entities[ent].type == SKETCH_ENT_SPLINE &&
        !session_spline_ok(sk, sk->entities[ent]))
    {
      return false;
    }
    if (sk->entities[ent].type == SKETCH_ENT_SPLINE) {
      extra_points_per_copy += sk->entities[ent].p1;
    }
  }
  const int64_t copies = int64_t(instances) - 1;
  const int64_t points_total = int64_t(sk->points_num) + copies * int64_t(points.size());
  const int64_t entities_total = int64_t(sk->entities_num) + copies * entities_per_copy;
  const int64_t extra_points_total =
      int64_t(sk->extra_pts_num) + copies * extra_points_per_copy;
  return points_total <= bke::sketch_pattern::pattern_max_geometry &&
         entities_total <= bke::sketch_pattern::pattern_max_geometry &&
         extra_points_total <= int64_t(bke::sketch_pattern::pattern_max_geometry) * 4;
}

static int session_uid(Sketch *sk, int ent);
static Sketch *sketch_pattern_duplicate(const Sketch *source);

static int session_hidden_constraint(
    Sketch *sk, int type, int a, int b, int sub_a, int sub_b, float value, const char *name = nullptr)
{
  const int id = session_add_constraint(sk, type, a, b, sub_a, sub_b, value, name);
  sk->constraints[id].flag |= SKETCH_CONS_HIDDEN;
  return id;
}

/** Copy \a seeds once with \a copier. \return The new entities. */
static Vector<int> session_copy_curves(Sketch *sk, Span<int> seeds, const SessionCopier &copier, int *r_skipped)
{
  Set<int> implied;
  for (const int s : seeds) {
    const SketchEntity &e = sk->entities[s];
    if (e.type == SKETCH_ENT_ARC && e.p2 >= 0) {
      implied.add(e.p2);
    }
  }
  Map<int, int> mapped;
  Vector<int> out;
  auto add_copy = [&](const int seed, const int copy) {
    if (copier.rigid_pattern) {
      sk->entities[copy].pattern_source_uid = session_uid(sk, seed);
      sk->entities[copy].pattern_copy = copier.copy_index;
    }
    out.append(copy);
  };
  auto map_pt = [&](int p) -> int {
    if (const int *q = mapped.lookup_ptr(p)) {
      return *q;
    }
    float q_co[2];
    if (!copier.place(sk->points[p].co, q_co)) {
      mapped.add(p, p);
      return p;
    }
    const SketchPoint src = sk->points[p];
    const int q = session_add_point(sk, q_co[0], q_co[1], 0, session_point_local_z(src), (src.flag & SKETCH_POINT_3D) != 0);
    sk->points[q].weight = src.weight;
    if (copier.rigid_pattern) {
      sk->points[q].pattern_source = p + 1;
      sk->points[q].pattern_copy = copier.copy_index;
    }
    mapped.add(p, q);
    if (!copier.rigid_pattern && !implied.contains(p)) {
      copier.hold(p, q);
    }
    return q;
  };
  int skipped = 0;
  for (const int s : seeds) {
    const SketchEntity e = sk->entities[s];
    const int keep_flag = e.flag & SKETCH_ENT_CONSTRUCTION;
    if (e.type == SKETCH_ENT_POINT) {
      const int q = map_pt(e.p0);
      if (q == e.p0) {
        skipped++;
        continue;
      }
      add_copy(s, session_add_entity(sk, SKETCH_ENT_POINT, q, -1, -1, 0.0f, 0.0f));
    }
    else if (e.type == SKETCH_ENT_LINE) {
      const int a = map_pt(e.p0);
      const int b = map_pt(e.p1);
      if (a == e.p0 && b == e.p1) {
        skipped++;
        continue;
      }
      add_copy(s, session_add_entity(sk, SKETCH_ENT_LINE, a, b, -1, 0.0f, 0.0f));
    }
    else if (e.type == SKETCH_ENT_ARC && e.p1 < 0) {
      const int c = map_pt(e.p0);
      if (c == e.p0) {
        skipped++;
        continue;
      }
      const int copy = session_add_entity(sk, SKETCH_ENT_ARC, c, -1, -1, e.radius, 0.0f);
      if (!copier.rigid_pattern) {
        session_hidden_constraint(sk, SKETCH_CONS_EQUAL, s, copy, 0, 0, 0.0f);
      }
      add_copy(s, copy);
    }
    else if (e.type == SKETCH_ENT_ARC) {
      const int c = map_pt(e.p0);
      const int a = map_pt(e.p1);
      const int b = map_pt(e.p2);
      add_copy(s,
               session_add_entity(
                   sk, SKETCH_ENT_ARC, c, a, b, e.radius, copier.reverses ? -e.sweep : e.sweep));
    }
    else if (e.type == SKETCH_ENT_ELLIPSE) {
      /* The center, the arc ends and the axis ends are copied and held; the copy's axis ends are
       * pinned to it as the seed's are, so its radii and its turn follow the seed's. */
      const float2 c0(sk->points[e.p0].co);
      const float rot = session_ellipse_rot(e);
      const int c = map_pt(e.p0);
      if (c == e.p0) {
        skipped++;
        continue;
      }
      int a = -1, b = -1;
      if (e.p1 >= 0 && e.p2 >= 0) {
        a = map_pt(e.p1);
        b = map_pt(e.p2);
        if (copier.reverses) {
          /* A mirrored arc runs the other way round: its ends swap. */
          std::swap(a, b);
        }
      }
      /* The copy's turn: where the seed's major axis goes. */
      const float tip[2] = {c0.x + std::cos(rot), c0.y + std::sin(rot)};
      float tip_q[2];
      float rot_q = rot;
      if (copier.place(tip, tip_q)) {
        rot_q = std::atan2(tip_q[1] - sk->points[c].co[1], tip_q[0] - sk->points[c].co[0]);
      }
      const int copy = session_add_entity(sk, SKETCH_ENT_ELLIPSE, c, a, b, e.radius, e.sweep);
      session_ellipse_set_rot(sk->entities[copy], rot_q);
      sk->entities[copy].flag |= e.flag & (SKETCH_ENT_RY_FIXED | SKETCH_ENT_ROT_FIXED | SKETCH_ENT_RADIUS_FIXED);
      bool axes = false;
      const int cons_num = sk->constraints_num;
      for (int k = 0; !copier.rigid_pattern && k < cons_num; k++) {
        const SketchConstraint con = sk->constraints[k];
        if (con.type != SKETCH_CONS_ELLIPSE_AXIS || con.entity_a != s) {
          continue;
        }
        int pt = -1;
        const SketchEntity &pe = sk->entities[con.entity_b];
        pt = (con.sub_b == SKETCH_SUB_P1) ? pe.p1 : (con.sub_b == SKETCH_SUB_P2) ? pe.p2 : pe.p0;
        if (!session_idx_ok(sk, pt)) {
          continue;
        }
        const int q = map_pt(pt);
        const int qe = session_point_entity(sk, q);
        const int which = (copier.reverses && con.sub_a != 0) ? 3 - con.sub_a : con.sub_a;
        session_hidden_constraint(sk, SKETCH_CONS_ELLIPSE_AXIS, copy, qe, which, SKETCH_SUB_P0, con.value);
        axes = true;
      }
      if (!copier.rigid_pattern && !axes) {
        session_hidden_constraint(sk, SKETCH_CONS_EQUAL, s, copy, 0, 0, 0.0f);
      }
      add_copy(s, copy);
    }
    else if (e.type == SKETCH_ENT_CONIC) {
      const int a = map_pt(e.p0);
      const int b = map_pt(e.p1);
      const int m = map_pt(e.p2);
      if (a == e.p0 && b == e.p1 && m == e.p2) {
        skipped++;
        continue;
      }
      const int copy = session_add_entity(sk, SKETCH_ENT_CONIC, a, b, m, e.radius, 0.0f);
      sk->entities[copy].flag |= SKETCH_ENT_RADIUS_FIXED;
      add_copy(s, copy);
    }
    else if (e.type == SKETCH_ENT_SPLINE && session_spline_ok(sk, e)) {
      /* Every control point copied and held: a spline under a mirror, a move or a turn is the
       * spline of the moved controls. A through-point curve's copy shares its knots and leaves
       * the knots to the seed, whose points place them. */
      Vector<int> ctrl;
      for (int k = 0; k < e.p1; k++) {
        ctrl.append(sk->extra_pts[e.p0 + k]);
      }
      Vector<int> ids;
      bool moved = false;
      for (const int p : ctrl) {
        const int q = map_pt(p);
        moved |= q != p;
        ids.append(q);
      }
      if (!moved) {
        skipped++;
        continue;
      }
      const int copy = session_push_spline(sk, ids.data(), int(ids.size()), session_spline_order(e));
      sk->entities[copy].flag |= e.flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC);
      sk->entities[copy].p2 = e.p2;
      add_copy(s, copy);
    }
    else {
      skipped++;
      continue;
    }
    sk->entities[out.last()].flag |= keep_flag;
  }
  if (r_skipped != nullptr) {
    *r_skipped = skipped;
  }
  return out;
}

/* -------------------------------------------------------------------- */
/** \name Patterns that can be changed later
 *
 * Each mirror or pattern is kept in #Sketch.pattern_data by entity uid: what kind, how many, the
 * spacing, the axis, the seeds and everything it made, with the copy each piece belongs to. A
 * change of count, a seed added or deleted, removes what the pattern made and makes it again from
 * the seeds, in one step. A copy that is deleted is left out from then on.
 * \{ */

/** One mirror or pattern of #Sketch.pattern_data. */
struct SessionPatternRec {
  int type = 0;
  int count = 0;
  float value = 0.0f;
  /** Uid of the mirror line, direction line or center; 0 for the X axis or the origin. */
  int axis = 0;
  int count_b = 0;
  float value_b = 0.0f;
  int axis_b = 0;
  int options = 0;
  float direction_angle = 0.0f;
  float direction_angle_b = 0.0f;
  uint32_t skip = 0;
  Vector<int> skip_more;
  Vector<int> seeds;
  /**
   * Every entity the pattern made: its uid and the copy it belongs to (1 and up), negative for
   * the construction that holds the copy (links, rays, point carriers) rather than the copy.
   */
  Vector<int2> made;
};

static constexpr int SESSION_PATTERN_HEADER = int(sizeof(SketchPatternHeader) / sizeof(int));

static bool session_pattern_skips(const SessionPatternRec &rec, int copy)
{
  return copy > 0 && (copy < 32 ? ((rec.skip >> copy) & 1) != 0 : rec.skip_more.contains(copy));
}

static Vector<SessionPatternRec> session_patterns_get(const Sketch *sk)
{
  Vector<SessionPatternRec> recs;
  for (const bke::sketch_pattern::PatternRecord &record :
       bke::sketch_pattern::sketch_pattern_records(sk))
  {
    SessionPatternRec r;
    r.type = record.type;
    r.count = record.count;
    r.count_b = record.count_b;
    r.axis = record.axis_uid;
    r.axis_b = record.axis_b_uid;
    r.options = record.options;
    r.skip = record.skip;
    r.value = float(record.value);
    r.value_b = float(record.value_b);
    r.direction_angle = float(record.angle);
    r.direction_angle_b = float(record.angle_b);
    for (const int copy : record.skip_more) {
      r.skip_more.append(copy);
    }
    for (const int uid : record.seeds) {
      r.seeds.append(uid);
    }
    for (const auto &made : record.made) {
      r.made.append(int2(made.first, made.second));
    }
    recs.append(std::move(r));
  }
  return recs;
}

static void session_patterns_set(Sketch *sk, const Span<SessionPatternRec> recs)
{
  Vector<int> d;
  for (const SessionPatternRec &r : recs) {
    SketchPatternHeader h;
    h.type = r.type | SKETCH_PATTERN_HEADER_VERSION_2 | SKETCH_PATTERN_HEADER_VERSION_3 |
             SKETCH_PATTERN_HEADER_VERSION_4 | SKETCH_PATTERN_HEADER_VERSION_6;
    if (!r.skip_more.is_empty()) {
      h.type |= SKETCH_PATTERN_HEADER_VERSION_5;
    }
    h.count = r.count;
    memcpy(&h.value, &r.value, sizeof(float));
    h.axis = r.axis;
    h.skip = int(r.skip);
    h.seeds_num = int(r.seeds.size());
    h.made_num = int(r.made.size());
    d.extend(Span<int>(reinterpret_cast<const int *>(&h), SESSION_PATTERN_HEADER));
    d.append(r.axis_b);
    d.append(r.count_b);
    d.append(0);
    memcpy(&d.last(), &r.value_b, sizeof(float));
    d.append(r.options);
    d.append(0);
    memcpy(&d.last(), &r.direction_angle, sizeof(float));
    d.append(0);
    memcpy(&d.last(), &r.direction_angle_b, sizeof(float));
    if (!r.skip_more.is_empty()) {
      d.append(int(r.skip_more.size()));
      d.extend(r.skip_more);
    }
    d.extend(r.seeds);
    for (const int2 &m : r.made) {
      d.extend({m.x, m.y});
    }
  }
  MEM_SAFE_FREE(sk->pattern_data);
  sk->pattern_data_num = int(d.size());
  if (!d.is_empty()) {
    sk->pattern_data = MEM_calloc_arrayN<int>(size_t(d.size()), __func__);
    memcpy(sk->pattern_data, d.data(), sizeof(int) * size_t(d.size()));
  }
}

/** The uid of entity \a ent, given one now when it has none. */
static int session_uid(Sketch *sk, const int ent)
{
  if (sk->entities[ent].uid <= 0) {
    int next = std::max(sk->next_uid, 1);
    if (sk->next_uid <= 0) {
      for (int i = 0; i < sk->entities_num; i++) {
        next = std::max(next, sk->entities[i].uid + 1);
      }
    }
    sk->entities[ent].uid = next;
    sk->next_uid = next + 1;
  }
  return sk->entities[ent].uid;
}

static int session_ent_of_uid(const Sketch *sk, const int uid)
{
  for (int i = 0; uid > 0 && i < sk->entities_num; i++) {
    if (sk->entities[i].uid == uid) {
      return i;
    }
  }
  return -1;
}

/** The pattern that entity \a ent is a seed or a copy of, or -1. */
static int session_pattern_of(const Sketch *sk, const Span<SessionPatternRec> recs, const int ent, bool *r_seed = nullptr)
{
  const int uid = (ent >= 0 && ent < sk->entities_num) ? sk->entities[ent].uid : 0;
  for (int i = 0; uid > 0 && i < recs.size(); i++) {
    if (recs[i].seeds.contains(uid)) {
      if (r_seed != nullptr) {
        *r_seed = true;
      }
      return i;
    }
    for (const int2 &m : recs[i].made) {
      if (m.x == uid && m.y > 0) {
        if (r_seed != nullptr) {
          *r_seed = false;
        }
        return i;
      }
    }
  }
  return -1;
}

/** The copies (not their construction) of pattern \a rec, as entity indexes. */
static Vector<int> session_pattern_copies(const Sketch *sk, const SessionPatternRec &rec)
{
  Vector<int> out;
  for (const int2 &m : rec.made) {
    const int ent = (m.y > 0) ? session_ent_of_uid(sk, m.x) : -1;
    if (ent >= 0) {
      out.append(ent);
    }
  }
  return out;
}

static Vector<int> session_pattern_seeds(const Sketch *sk, const SessionPatternRec &rec)
{
  Vector<int> out;
  for (const int uid : rec.seeds) {
    const int ent = session_ent_of_uid(sk, uid);
    if (ent >= 0) {
      out.append(ent);
    }
  }
  return out;
}

/* Copies along a curve, in editcurve_sketch_b_array.inc. */
static int session_curve_pattern_build(Sketch *sk,
                                       Span<int> seeds_in,
                                       int path,
                                       int count,
                                       float spacing,
                                       float margin,
                                       int &r_options,
                                       Vector<int2> &r_made,
                                       int *r_skipped);

static float session_pattern_extent_spacing(const Sketch *sk,
                                            const Span<int> seeds,
                                            const float direction[2],
                                            const float min_spacing)
{
  float lo = 1.0e30f, hi = -1.0e30f;
  for (const int ent : seeds) {
    const SketchEntity &entity = sk->entities[ent];
    if (entity.type == SKETCH_ENT_ARC && session_is_full_circle(entity)) {
      const float center = sk->points[entity.p0].co[0] * direction[0] +
                           sk->points[entity.p0].co[1] * direction[1];
      lo = std::min(lo, center - entity.radius);
      hi = std::max(hi, center + entity.radius);
      continue;
    }
    SketchCurve curve;
    if (session_curve(sk, ent, curve)) {
      Vector<double2> samples;
      BKE_sketch_curve_sample(curve, curve.length * 1.0e-3, samples);
      for (const double2 &point : samples) {
        const float projection = float(point.x) * direction[0] + float(point.y) * direction[1];
        lo = std::min(lo, projection);
        hi = std::max(hi, projection);
      }
    }
    else {
      Vector<int> points;
      session_ent_points(sk, entity, points);
      for (const int point : points) {
        const float projection = sk->points[point].co[0] * direction[0] +
                                 sk->points[point].co[1] * direction[1];
        lo = std::min(lo, projection);
        hi = std::max(hi, projection);
      }
    }
  }
  return (hi > lo) ? std::max((hi - lo) * 1.2f, min_spacing) : std::max(min_spacing, 1.0e-3f);
}

/**
 * Make the copies of \a seeds_in for a pattern of \a type: \a axis is the mirror line, the
 * direction line or the center point or circle (-1 for the X axis or the origin), \a count the
 * number of instances with the seeds, \a value the spacing of a linear pattern (0: from the extent
 * of the seeds, at least \a min_spacing). Copies in \a skip are made and removed again, so the
 * ones after them stay where they are. \return The record; its #made is empty when no seed could
 * be copied.
 */
static SessionPatternRec session_build_pattern(Sketch *sk,
                                               const int type,
                                               const Span<int> seeds_in,
                                               int axis,
                                               const int count,
                                               const float value,
                                               const uint32_t skip,
                                               const float min_spacing,
                                               int *r_skipped,
                                               const int axis_b = -1,
                                               const int count_b = 3,
                                               const float value_b = 0.0f,
                                               const int options = 0,
                                               const float direction_angle = 0.0f,
                                               const Span<int> skip_more = {},
                                               const float direction_angle_b = 0.0f,
                                               const bool preserve_angles = false)
{
  SessionPatternRec rec;
  rec.type = type;
  rec.skip = skip;
  rec.skip_more.extend(skip_more);
  rec.options = options;
  rec.direction_angle = direction_angle;
  rec.direction_angle_b = direction_angle_b;
  const Vector<int> seeds(seeds_in);
  Vector<int2> made;
  int skipped = 0;
  /* Everything added since \a before belongs to copy \a k: the copies themselves, \a curves, and
   * the construction that holds them. */
  auto note_made = [&](const int before, const Span<int> curves, const int k) {
    for (int i = before; i < sk->entities_num; i++) {
      made.append(int2(i, curves.contains(i) ? k : -k));
    }
  };
  if (type == SKETCH_PATTERN_MIRROR) {
    if (axis < 0 || sk->entities[axis].type != SKETCH_ENT_LINE) {
      return rec;
    }
    const float o[2] = {sk->points[sk->entities[axis].p0].co[0], sk->points[sk->entities[axis].p0].co[1]};
    float d[2] = {sk->points[sk->entities[axis].p1].co[0] - o[0], sk->points[sk->entities[axis].p1].co[1] - o[1]};
    normalize_v2(d);
    SessionCopier copier;
    copier.reverses = true;
    copier.place = [&](const float p[2], float r_q[2]) {
      const float t = (p[0] - o[0]) * d[0] + (p[1] - o[1]) * d[1];
      const float f[2] = {o[0] + d[0] * t, o[1] + d[1] * t};
      if (len_v2v2(f, p) < 1.0e-6f) {
        return false;
      }
      r_q[0] = 2.0f * f[0] - p[0];
      r_q[1] = 2.0f * f[1] - p[1];
      return true;
    };
    copier.hold = [&](int p, int q) {
      const int pe = session_point_entity(sk, p);
      const int qe = session_point_entity(sk, q);
      const int id = session_hidden_constraint(sk, SKETCH_CONS_SYMMETRIC, pe, qe, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f);
      sk->constraints[id]._pad = axis;
    };
    const int before = sk->entities_num;
    const Vector<int> out = session_copy_curves(sk, seeds, copier, &skipped);
    note_made(before, out, 1);
    rec.count = 2;
  }
  else if (type == SKETCH_PATTERN_CURVE) {
    /* \a axis is the path, \a value the spacing, \a value_b the margin at both ends. */
    if (axis < 0) {
      return rec;
    }
    if (count < 2 || count > bke::sketch_pattern::pattern_max_instances) {
      return rec;
    }
    rec.count = session_curve_pattern_build(
        sk, seeds, axis, count, value, value_b, rec.options, made, &skipped);
    rec.value = value;
    rec.value_b = value_b;
  }
  else if (ELEM(type, SKETCH_PATTERN_LINEAR, SKETCH_PATTERN_RECT)) {
    const bool linear_angle = type == SKETCH_PATTERN_LINEAR &&
                              (options & SKETCH_PATTERN_LINEAR_ANGLE_DIRECTION);
    if (linear_angle) {
      axis = -1;
    }
    else if (!(type == SKETCH_PATTERN_RECT && preserve_angles && axis < 0) &&
             (axis < 0 || sk->entities[axis].type != SKETCH_ENT_LINE))
    {
      axis = session_ref_axis(sk, 1);
    }
    const int dir_line = axis;
    if (type == SKETCH_PATTERN_LINEAR &&
        (count < ((options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) ? 1 : 2) ||
         count > bke::sketch_pattern::pattern_max_instances))
    {
      return rec;
    }
    if (type == SKETCH_PATTERN_RECT &&
        (count < 2 || count_b < 2 ||
         int64_t(count) * int64_t(count_b) > bke::sketch_pattern::pattern_max_instances))
    {
      return rec;
    }
    const int instances = type == SKETCH_PATTERN_RECT ?
                              int(int64_t(count) * count_b) :
                              ((options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) ? 2 * count + 1 :
                                                                                 count);
    if (!session_pattern_geometry_fits(sk, seeds, instances)) {
      return rec;
    }
    float d[2];
    if (linear_angle || (type == SKETCH_PATTERN_RECT && preserve_angles && axis < 0)) {
      d[0] = std::cos(direction_angle);
      d[1] = std::sin(direction_angle);
    }
    else {
      d[0] = sk->points[sk->entities[dir_line].p1].co[0] - sk->points[sk->entities[dir_line].p0].co[0];
      d[1] = sk->points[sk->entities[dir_line].p1].co[1] - sk->points[sk->entities[dir_line].p0].co[1];
      normalize_v2(d);
    }
    rec.direction_angle = std::atan2(d[1], d[0]);
    auto extent_spacing = [&](const float direction[2]) {
      return session_pattern_extent_spacing(sk, seeds, direction, min_spacing);
    };
    auto make_copy = [&](const int copy_index) {
      SessionCopier copier;
      copier.rigid_pattern = true;
      copier.copy_index = copy_index;
      copier.place = session_pattern_identity_place;
      copier.hold = [](int, int) {};
      const int before = sk->entities_num;
      const Vector<int> copies = session_copy_curves(sk, seeds, copier, &skipped);
      note_made(before, copies, copy_index);
    };
    if (type == SKETCH_PATTERN_RECT) {
      int second_axis = axis_b;
      float d_b[2] = {std::cos(direction_angle_b), std::sin(direction_angle_b)};
      if (!(preserve_angles && second_axis < 0)) {
        if (second_axis < 0 || second_axis >= sk->entities_num ||
            sk->entities[second_axis].type != SKETCH_ENT_LINE)
        {
          second_axis = session_ref_axis(sk, 2);
        }
        const int dir_line_b = second_axis;
        d_b[0] = sk->points[sk->entities[dir_line_b].p1].co[0] -
                 sk->points[sk->entities[dir_line_b].p0].co[0];
        d_b[1] = sk->points[sk->entities[dir_line_b].p1].co[1] -
                 sk->points[sk->entities[dir_line_b].p0].co[1];
        normalize_v2(d_b);
      }
      rec.direction_angle_b = std::atan2(d_b[1], d_b[0]);
      const int cols = count;
      const int rows = count_b;
      const float spacing_x = (value > 0.0f) ? value : extent_spacing(d);
      const float spacing_y = (value_b > 0.0f) ? value_b : extent_spacing(d_b);
      for (int row = 0; row < rows; row++) {
        for (int col = 0; col < cols; col++) {
          const int copy_index = row * cols + col;
          if (copy_index == 0) {
            continue;
          }
          make_copy(copy_index);
        }
      }
      rec.count = cols;
      rec.count_b = rows;
      rec.value = spacing_x;
      rec.value_b = spacing_y;
      rec.axis_b = (second_axis >= 0 && !(sk->entities[second_axis].flag & SKETCH_ENT_REFERENCE)) ?
                       session_uid(sk, second_axis) :
                       0;
    }
    else {
      const bool bidirectional = (options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) != 0;
      const bool total_length = (options & SKETCH_PATTERN_LINEAR_TOTAL_LENGTH) != 0;
      const int copies = count;
      const int intervals = bidirectional ? 2 * copies : copies - 1;
      const float spacing = total_length && value > 0.0f ? value / float(intervals) :
                                                            (value > 0.0f ? value : extent_spacing(d));
      const float total = total_length ? (value > 0.0f ? value : spacing * float(intervals)) : spacing;
      const int positive_steps = bidirectional ? copies : copies - 1;
      for (int k = 1; k <= positive_steps; k++) {
        make_copy(k);
      }
      if (bidirectional) {
        for (int k = 1; k <= copies; k++) {
          make_copy(copies + k);
        }
      }
      rec.count = copies;
      rec.value = total;
    }
  }
  else if (type == SKETCH_PATTERN_POLAR) {
    if (count < 2 || count > bke::sketch_pattern::pattern_max_instances ||
        !session_pattern_geometry_fits(sk, seeds, count))
    {
      return rec;
    }
    int center = -1;
    if (axis >= 0) {
      const SketchEntity &a = sk->entities[axis];
      if (a.type == SKETCH_ENT_POINT || session_is_full_circle(a)) {
        center = a.p0;
      }
    }
    if (center < 0) {
      const float zero[2] = {0.0f, 0.0f};
      /* Two statements: the call grows the entity array that an index expression would read. */
      axis = session_ref_point(sk, zero);
      center = sk->entities[axis].p0;
    }
    const int copies = count;
    if (copies < 2 || copies > bke::sketch_pattern::pattern_max_instances ||
        !session_pattern_geometry_fits(sk, seeds, copies))
    {
      return rec;
    }
    for (int k = 1; k < copies; k++) {
      SessionCopier copier;
      copier.rigid_pattern = true;
      copier.copy_index = k;
      copier.place = session_pattern_identity_place;
      copier.hold = [](int, int) {};
      const int before = sk->entities_num;
      const Vector<int> made_curves = session_copy_curves(sk, seeds, copier, &skipped);
      note_made(before, made_curves, k);
    }
    rec.count = copies;
    rec.value = value;
  }
  if (r_skipped != nullptr) {
    *r_skipped = skipped;
  }
  bool any_copy = false;
  for (const int2 &m : made) {
    any_copy |= m.y > 0;
    rec.made.append(int2(session_uid(sk, m.x), m.y));
  }
  if (!any_copy) {
    rec.made.clear();
    return rec;
  }
  for (const int s : seeds) {
    rec.seeds.append(session_uid(sk, s));
  }
  /* A path is kept even when it is a projected edge: the copies have nothing else to follow. */
  /* A polar center is explicit layout data even when it is reference geometry. Keeping its UID
   * distinguishes a user-edited center from the implicit origin used by older/default patterns. */
  rec.axis = (axis >= 0 &&
              (type == SKETCH_PATTERN_CURVE || type == SKETCH_PATTERN_POLAR ||
               !(sk->entities[axis].flag & SKETCH_ENT_REFERENCE))) ?
                 session_uid(sk, axis) :
                 0;
  /* Left-out copies: made, so the ones after them are placed, and taken away again. */
  if (skip != 0 || !rec.skip_more.is_empty()) {
    Vector<int> gone;
    for (const int2 &m : rec.made) {
      if (session_pattern_skips(rec, m.y)) {
        gone.append(session_ent_of_uid(sk, m.x));
      }
    }
    if (!gone.is_empty()) {
      session_delete_entities(sk, gone);
      rec.made.remove_if([&](const int2 &m) { return session_ent_of_uid(sk, m.x) < 0; });
    }
  }
  return rec;
}

/**
 * Make pattern \a index again from its seeds and \a extra_seeds: \a count instances (0 keeps the
 * count), the spacing as its dimension now says. A pattern without seeds left goes with its copies.
 * \return False when there is no such pattern.
 */
static bool session_pattern_rebuild_in_place(Sketch *sk,
                                             const int index,
                                             const int count,
                                             const Span<int> extra_seeds,
                                             const float min_spacing,
                                             const bool keep_value,
                                             const char **r_error = nullptr)
{
  if (r_error != nullptr) {
    *r_error = nullptr;
  }
  Vector<SessionPatternRec> recs = session_patterns_get(sk);
  if (index < 0 || index >= recs.size()) {
    return false;
  }
  const SessionPatternRec rec = recs[index];
  float value = rec.value;
  float value_b = rec.value_b;
  (void)keep_value;
  struct OldCopy {
    int uid;
    int source_uid;
    int copy;
    int type;
  };
  struct SavedConstraint {
    SketchConstraint constraint;
    int uid_a;
    int uid_b;
    int uid_pad;
    char name[64];
  };
  Vector<OldCopy> old_copies;
  Set<int> old_copy_uids;
  for (const int2 &made : rec.made) {
    const int ent = made.y > 0 ? session_ent_of_uid(sk, made.x) : -1;
    if (ent < 0 || sk->entities[ent].pattern_source_uid <= 0) {
      continue;
    }
    const SketchEntity &entity = sk->entities[ent];
    old_copies.append({entity.uid, entity.pattern_source_uid, entity.pattern_copy, entity.type});
    old_copy_uids.add(entity.uid);
  }
  Vector<SavedConstraint> saved_constraints;
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &constraint = sk->constraints[i];
    const bool has_pad = BKE_sketch_constraint_pad_entity(constraint);
    const int uid_a = sk->entities[constraint.entity_a].uid;
    const int uid_b = constraint.entity_b >= 0 ? sk->entities[constraint.entity_b].uid : 0;
    const int uid_pad = has_pad ? sk->entities[constraint._pad].uid : 0;
    if (!old_copy_uids.contains(uid_a) && !old_copy_uids.contains(uid_b) &&
        !old_copy_uids.contains(uid_pad))
    {
      continue;
    }
    SavedConstraint saved{};
    saved.constraint = constraint;
    saved.uid_a = uid_a;
    saved.uid_b = uid_b;
    saved.uid_pad = uid_pad;
    if (sk->names != nullptr) {
      memcpy(saved.name, sk->names + size_t(i) * 64, sizeof(saved.name));
    }
    saved_constraints.append(saved);
  }
  Vector<int> seed_uids = rec.seeds;
  for (const int e : extra_seeds) {
    seed_uids.append_non_duplicates(session_uid(sk, e));
  }
  Vector<int> gone;
  for (const int2 &m : rec.made) {
    const int ent = session_ent_of_uid(sk, m.x);
    if (ent >= 0) {
      gone.append(ent);
    }
  }
  session_delete_entities(sk, gone);
  Vector<int> seeds;
  for (const int uid : seed_uids) {
    const int ent = session_ent_of_uid(sk, uid);
    if (ent >= 0) {
      seeds.append_non_duplicates(ent);
    }
  }
  recs.remove(index);
  const int axis = session_ent_of_uid(sk, rec.axis);
  if (seeds.is_empty()) {
    if (r_error != nullptr) {
      *r_error = "Array seed is missing";
    }
    return false;
  }
  if (rec.axis != 0 && axis < 0) {
    if (r_error != nullptr) {
      *r_error = "Array center or direction reference is missing";
    }
    return false;
  }
  {
    SessionPatternRec fresh = session_build_pattern(
        sk, rec.type, seeds, axis, (count > 0) ? count : rec.count, value, rec.skip, min_spacing, nullptr,
        session_ent_of_uid(sk, rec.axis_b), rec.count_b, value_b, rec.options, rec.direction_angle,
        rec.skip_more, rec.direction_angle_b, true);
    if (!fresh.made.is_empty()) {
      for (int i = 0; i < fresh.made.size(); i++) {
        const int ent = session_ent_of_uid(sk, fresh.made[i].x);
        if (ent < 0 || fresh.made[i].y <= 0) {
          continue;
        }
        SketchEntity &entity = sk->entities[ent];
        for (const OldCopy &old : old_copies) {
          if (old.source_uid == entity.pattern_source_uid &&
              old.copy == entity.pattern_copy && old.type == entity.type)
          {
            entity.uid = old.uid;
            fresh.made[i].x = old.uid;
            break;
          }
        }
      }
      recs.insert(index, std::move(fresh));
      for (const SavedConstraint &saved : saved_constraints) {
        const int entity_a = session_ent_of_uid(sk, saved.uid_a);
        const int entity_b = saved.uid_b > 0 ? session_ent_of_uid(sk, saved.uid_b) : -1;
        const int entity_pad = saved.uid_pad > 0 ? session_ent_of_uid(sk, saved.uid_pad) : -1;
        if (entity_a < 0 || (saved.uid_b > 0 && entity_b < 0) ||
            (saved.uid_pad > 0 && entity_pad < 0))
        {
          continue;
        }
        const SketchConstraint &old = saved.constraint;
        const int ci = session_add_constraint(
            sk, old.type, entity_a, entity_b, old.sub_a, old.sub_b, old.value, nullptr);
        sk->constraints[ci] = old;
        sk->constraints[ci].entity_a = entity_a;
        sk->constraints[ci].entity_b = entity_b;
        if (saved.uid_pad > 0) {
          sk->constraints[ci]._pad = entity_pad;
        }
        if (sk->names != nullptr) {
          memcpy(sk->names + size_t(ci) * 64, saved.name, sizeof(saved.name));
        }
      }
    }
    else {
      if (r_error != nullptr) {
        *r_error = "Array produced no copies; check the center, seed, count and resource budget";
      }
      return false;
    }
  }
  session_patterns_set(sk, recs);
  return true;
}

/** Rebuild and solve on a private copy so an invalid path/count never erases the current feature. */
static bool session_pattern_rebuild(Sketch *sk,
                                    const int index,
                                    const int count,
                                    const Span<int> extra_seeds,
                                    const float min_spacing,
                                    const bool keep_value = false,
                                    const char **r_error = nullptr)
{
  if (r_error != nullptr) {
    *r_error = nullptr;
  }
  auto restore_stored_parameters = [&]() {
    if (session_live == nullptr || session_live->ob == nullptr) {
      return;
    }
    Sketch *stored = session_sketch(session_live->ob);
    if (stored == nullptr) {
      return;
    }
    const Vector<SessionPatternRec> stored_records = session_patterns_get(stored);
    Vector<SessionPatternRec> current_records = session_patterns_get(sk);
    if (index >= 0 && index < stored_records.size() && index < current_records.size()) {
      current_records[index] = stored_records[index];
      session_patterns_set(sk, current_records);
    }
    BKE_sketch_free(stored);
  };
  Sketch *staged = sketch_pattern_duplicate(sk);
  const char *geometry_error = nullptr;
  if (staged == nullptr ||
      !session_pattern_rebuild_in_place(
          staged, index, count, extra_seeds, min_spacing, keep_value, &geometry_error))
  {
    if (r_error != nullptr) {
      *r_error = geometry_error != nullptr ? geometry_error :
                                              "Array geometry could not be regenerated from its seed";
    }
    BKE_sketch_free(staged);
    restore_stored_parameters();
    return false;
  }
  const Vector<SessionPatternRec> recs = session_patterns_get(staged);
  if (index >= recs.size()) {
    if (r_error != nullptr) {
      *r_error = "Array record was lost during regeneration";
    }
    BKE_sketch_free(staged);
    restore_stored_parameters();
    return false;
  }
  SketchSolveResult info;
  const char *err = nullptr;
  if (!BKE_sketch_solve(staged, &info, &err)) {
    if (r_error != nullptr) {
      *r_error = err != nullptr ? err : "Array constraints could not be solved";
    }
    BKE_sketch_free(staged);
    restore_stored_parameters();
    return false;
  }
  MEM_SAFE_FREE(sk->points);
  MEM_SAFE_FREE(sk->entities);
  MEM_SAFE_FREE(sk->constraints);
  MEM_SAFE_FREE(sk->extra_pts);
  MEM_SAFE_FREE(sk->names);
  MEM_SAFE_FREE(sk->region_picks);
  MEM_SAFE_FREE(sk->knots);
  MEM_SAFE_FREE(sk->pattern_data);
  *sk = *staged;
  staged->points = nullptr;
  staged->entities = nullptr;
  staged->constraints = nullptr;
  staged->extra_pts = nullptr;
  staged->names = nullptr;
  staged->region_picks = nullptr;
  staged->knots = nullptr;
  staged->pattern_data = nullptr;
  BKE_sketch_free(staged);
  return true;
}

/**
 * Pattern \a index becomes plain geometry: the construction that held its copies and the hidden
 * constraints that tied them to the seeds go, the record goes. The copies stay where they are.
 */
static void session_pattern_dissolve(Sketch *sk, const int index)
{
  Vector<SessionPatternRec> recs = session_patterns_get(sk);
  if (index < 0 || index >= recs.size()) {
    return;
  }
  const SessionPatternRec rec = recs[index];
  recs.remove(index);
  session_patterns_set(sk, recs);
  if (rec.type == SKETCH_PATTERN_MIRROR) {
    Vector<int> helpers;
    for (const int2 &m : rec.made) {
      const int ent = (m.y < 0) ? session_ent_of_uid(sk, m.x) : -1;
      if (ent >= 0) {
        helpers.append(ent);
      }
    }
    session_delete_entities(sk, helpers);
  }
  if (rec.type != SKETCH_PATTERN_MIRROR) {
    Vector<int> copy_entities = session_pattern_copies(sk, rec);
    for (const int ent : copy_entities) {
      sk->entities[ent].pattern_source_uid = 0;
      sk->entities[ent].pattern_copy = 0;
      Vector<int> points;
      session_ent_points(sk, sk->entities[ent], points);
      for (const int point : points) {
        sk->points[point].pattern_source = 0;
        sk->points[point].pattern_copy = 0;
      }
    }
  }
  /* What is left: equal radii and sizes between a copy and its seed. Indexes move as constraints
   * go, so the copies are found again each time. */
  for (bool again = true; again;) {
    again = false;
    const Vector<int> copies = session_pattern_copies(sk, rec);
    for (int c = 0; c < sk->constraints_num; c++) {
      const SketchConstraint &con = sk->constraints[c];
      if ((con.flag & SKETCH_CONS_HIDDEN) && ELEM(con.type, SKETCH_CONS_EQUAL, SKETCH_CONS_SYMMETRIC) &&
          (copies.contains(con.entity_a) || copies.contains(con.entity_b)))
      {
        session_delete_constraint(sk, c);
        again = true;
        break;
      }
    }
  }
}

/**
 * After entities were deleted: a pattern that lost a seed is made again from the seeds left (it
 * goes with its copies when none is left); a deleted copy is left out from now on, with the rest
 * of that copy; a pattern whose axis is gone becomes plain geometry.
 */
static void session_patterns_after_delete(Sketch *sk, const float min_spacing)
{
  for (int i = 0; i < int(session_patterns_get(sk).size()); i++) {
    Vector<SessionPatternRec> recs = session_patterns_get(sk);
    SessionPatternRec &r = recs[i];
    if ((r.axis != 0 && session_ent_of_uid(sk, r.axis) < 0) ||
        (r.axis_b != 0 && session_ent_of_uid(sk, r.axis_b) < 0))
    {
      session_pattern_dissolve(sk, i);
      i--;
      continue;
    }
    bool lost_seed = false;
    for (const int uid : r.seeds) {
      lost_seed |= session_ent_of_uid(sk, uid) < 0;
    }
    if (lost_seed) {
      const int before = int(recs.size());
      session_pattern_rebuild(sk, i, 0, {}, min_spacing);
      if (int(session_patterns_get(sk).size()) < before) {
        i--;
      }
      continue;
    }
    uint32_t skip = r.skip;
    bool changed = false;
    for (const int2 &m : r.made) {
      if (m.y > 0 && session_ent_of_uid(sk, m.x) < 0 && !session_pattern_skips(r, m.y)) {
        if (m.y < 32) {
          skip |= uint32_t(1) << m.y;
        }
        else {
          r.skip_more.append_non_duplicates(m.y);
        }
        changed = true;
      }
    }
    if (!changed) {
      continue;
    }
    r.skip = skip;
    Vector<int> rest;
    for (const int2 &m : r.made) {
      const int ent = session_pattern_skips(r, m.y) ? session_ent_of_uid(sk, m.x) : -1;
      if (ent >= 0) {
        rest.append(ent);
      }
    }
    session_patterns_set(sk, recs);
    if (!rest.is_empty()) {
      session_delete_entities(sk, rest);
    }
    recs = session_patterns_get(sk);
    recs[i].made.remove_if([&](const int2 &m) { return session_ent_of_uid(sk, m.x) < 0; });
    session_patterns_set(sk, recs);
  }
}

/** The pattern of the picks (or the hovered curve), or -1. */
static int session_picked_pattern(const SketchSession *session, const Sketch *sk, const Span<SessionPatternRec> recs)
{
  for (const int ent : session->sel) {
    const int p = session_pattern_of(sk, recs, ent);
    if (p >= 0) {
      return p;
    }
  }
  return -1;
}

static const char *session_pattern_name(const int type)
{
  return (type == SKETCH_PATTERN_MIRROR) ? "镜像" :
         (type == SKETCH_PATTERN_POLAR)  ? "环形阵列" :
         (type == SKETCH_PATTERN_CURVE)  ? "沿曲线阵列" :
                                           "阵列";
}

/** What the status bar and the chip say about pattern \a rec. */
static void session_pattern_text(const SessionPatternRec &rec, char *r_text, const size_t len)
{
  int left_out = 0;
  const int copies = rec.type == SKETCH_PATTERN_RECT ?
                         rec.count * rec.count_b - 1 :
                         ((rec.options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) ? 2 * rec.count :
                                                                             rec.count - 1);
  for (int k = 1; k <= copies; k++) {
    left_out += session_pattern_skips(rec, k);
  }
  if (rec.type == SKETCH_PATTERN_MIRROR) {
    BLI_strncpy(r_text, "镜像", len);
  }
  else if (rec.type == SKETCH_PATTERN_POLAR) {
    BLI_snprintf(r_text, len, "环形阵列 %d 份，总角度 %.4g°", rec.count, RAD2DEGF(rec.value));
  }
  else if (rec.type == SKETCH_PATTERN_RECT) {
    BLI_snprintf(r_text, len, "矩形阵列 %d × %d，间距 %.4g / %.4g",
                 rec.count, rec.count_b, rec.value, rec.value_b);
  }
  else if (rec.type == SKETCH_PATTERN_CURVE) {
    const char *turn = (rec.options & SKETCH_PATTERN_CURVE_FIXED_TURN) ? "，不转" : "";
    if (rec.value > 0.0f) {
      BLI_snprintf(r_text, len, "沿曲线阵列 %d 份，间距 %.4g，留白 %.4g%s", rec.count, rec.value, rec.value_b, turn);
    }
    else {
      BLI_snprintf(r_text, len, "沿曲线阵列 %d 份，铺满，留白 %.4g%s", rec.count, rec.value_b, turn);
    }
  }
  else {
    if (rec.options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) {
      BLI_snprintf(r_text,
                   len,
                   (rec.options & SKETCH_PATTERN_LINEAR_TOTAL_LENGTH) ?
                       "双向阵列：每侧 %d 份，总长 %.4g" : "双向阵列：每侧 %d 份，间距 %.4g",
                   rec.count,
                   rec.value);
    }
    else {
      BLI_snprintf(r_text,
                   len,
                   (rec.options & SKETCH_PATTERN_LINEAR_TOTAL_LENGTH) ?
                       "阵列 %d 份，总长 %.4g" : "阵列 %d 份，间距 %.4g",
                   rec.count,
                   rec.value);
    }
  }
  if (left_out > 0) {
    const size_t used = strlen(r_text);
    BLI_snprintf(r_text + used, len - used, "（跳过 %d 份）", left_out);
  }
}

static void session_run_pattern(bContext *C, SketchSession *session, Sketch *sk, int cmd, int count)
{
  Vector<int> picks = session_picks(session, sk);
  const Vector<int> picked = picks;
  int type = SKETCH_PATTERN_LINEAR;
  int axis = -1;
  int axis_b = -1;
  if (cmd == SKETCH_KM_MIRROR) {
    type = SKETCH_PATTERN_MIRROR;
    if (!picks.is_empty() && sk->entities[picks.last()].type == SKETCH_ENT_LINE && picks.size() >= 2) {
      axis = picks.pop_last();
    }
    if (axis < 0 || picks.is_empty()) {
      session_note(session, "镜像：先选要镜像的线、圆或点，最后选镜像线（Shift 加选）");
      return;
    }
  }
  else if (ELEM(cmd, SKETCH_KM_ARRAY_LINEAR, SKETCH_KM_ARRAY_RECT)) {
    if (cmd == SKETCH_KM_ARRAY_RECT) {
      type = SKETCH_PATTERN_RECT;
      if (picks.size() >= 3 && sk->entities[picks.last()].type == SKETCH_ENT_LINE &&
          sk->entities[picks[picks.size() - 2]].type == SKETCH_ENT_LINE)
      {
        axis_b = picks.pop_last();
      }
    }
    /* Along the last picked line when there are other picks, else along X. */
    if (picks.size() >= 2 && sk->entities[picks.last()].type == SKETCH_ENT_LINE) {
      axis = picks.pop_last();
    }
    if (picks.is_empty()) {
      session_note(session, "线性阵列：先选要阵列的线、圆或点。最后再选一条线作方向（默认 X 方向）。先打数字是个数");
      return;
    }
  }
  else {
    type = SKETCH_PATTERN_POLAR;
    /* Around the last picked point, or the center of the last picked circle; else the origin. */
    if (picks.size() >= 2) {
      const SketchEntity &last = sk->entities[picks.last()];
      if (last.type == SKETCH_ENT_POINT || session_is_full_circle(last)) {
        axis = picks.pop_last();
      }
    }
    if (picks.is_empty()) {
      session_note(session, "环形阵列：先选要阵列的线、圆或点，最后再选中心点或圆（默认原点）。先打数字是个数");
      return;
    }
  }
  const int want = (count > 0) ? count : (type == SKETCH_PATTERN_POLAR ? 6 : 3);
  int skipped = 0;
  SessionPatternRec rec = session_build_pattern(sk,
                                                type,
                                                picks,
                                                axis,
                                                want,
                                                (type == SKETCH_PATTERN_POLAR) ? 2.0f * float(M_PI) :
                                                                                 0.0f,
                                                0,
                                                session->last_tol * 4.0f,
                                                &skipped, axis_b);
  const Vector<int> made = session_pattern_copies(sk, rec);
  if (made.is_empty()) {
    session_note(session, "没有可以复制的对象：支持点、直线、圆和圆弧；落在镜像线或中心上的会跳过");
    return;
  }
  Vector<SessionPatternRec> recs = session_patterns_get(sk);
  recs.append(rec);
  session_patterns_set(sk, recs);
  char note[160];
  if (type == SKETCH_PATTERN_MIRROR) {
    SNPRINTF(note, "已镜像 %d 个，跟着原图形变", int(made.size()));
  }
  else if (type == SKETCH_PATTERN_LINEAR) {
    SNPRINTF(note, "已阵列 %d 份，共 %d 个。点间距尺寸打数字可改间距", rec.count, int(made.size()));
  }
  else {
    SNPRINTF(note, "已环形阵列 %d 份，共 %d 个，跟着原图形变", rec.count, int(made.size()));
  }
  session->sel = made;
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    session_note(session, note);
  }
  session->pattern_cmd = cmd;
  session->pattern_picks = picked;
  if (session->pattern_after != nullptr) {
    IDP_FreeProperty(session->pattern_after);
  }
  session->pattern_after = session_group_copy(session->ob);
  if (cmd != SKETCH_KM_MIRROR && !session->keep_status) {
    char more[200];
    SNPRINTF(more, "%s。现在打数字改份数；以后选中阵列里的任何一个再打数字也能改", note);
    session_note(session, more);
  }
}

/**
 * A number typed with a copy or a seed of a pattern picked: that many instances. \return False
 * when no pattern is picked.
 */
static bool session_recount_picked_pattern(bContext *C, SketchSession *session, Sketch *sk, const float value)
{
  if (session->phase != 0 || session->tool != SKETCH_TOOL_SELECT || session->active_cons >= 0) {
    return false;
  }
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  const int index = session->pattern_angle_edit ? session->pattern_angle_index :
                                                   session_picked_pattern(session, sk, recs);
  if (session->pattern_angle_edit) {
    const bool direction = session->pattern_direction_edit;
    const bool length = session->pattern_length_edit;
    const int expected_type = session->pattern_rows_edit ? SKETCH_PATTERN_RECT :
                              (direction || length) ? SKETCH_PATTERN_LINEAR :
                                                      SKETCH_PATTERN_POLAR;
    if (index < 0 || index >= recs.size() || recs[index].type != expected_type) {
      session_note(session, "选中的阵列类型与当前参数不匹配");
      session->keep_status = true;
      return true;
    }
    const float sweep = DEG2RADF(value);
    const float full_turn = 2.0f * float(M_PI);
    const bool invalid_rows = session->pattern_rows_edit &&
                              (value < 2 ||
                               (index >= 0 && index < recs.size() &&
                                double(value) * std::max(recs[index].count, 1) >
                                    bke::sketch_pattern::pattern_max_instances));
    const bool invalid_angle = !direction && !length &&
                               (std::fabs(sweep) < 1.0e-5f || std::fabs(sweep) > full_turn + 1.0e-5f);
    const bool invalid_direction = direction && std::fabs(value) > 1.0e6f;
    const bool invalid_length = length && value <= 1.0e-6f;
    if (!std::isfinite(value) || invalid_rows || invalid_angle || invalid_direction || invalid_length) {
      session_note(session,
                   session->pattern_rows_edit ? "矩形阵列总份数超出 100000 的资源预算" :
                   direction ? "线性阵列角度必须是有限值" :
                   length ? "阵列总长度必须大于零" :
                            "环形阵列总角度范围为 −360° 到 360°，不能为 0°");
      session->keep_status = true;
      return true;
    }
    Vector<SessionPatternRec> changed = recs;
    if (session->pattern_rows_edit) {
      changed[index].count_b = int(value + 0.5f);
    }
    else if (direction) {
      changed[index].options |= SKETCH_PATTERN_LINEAR_ANGLE_DIRECTION;
      changed[index].direction_angle = std::remainder(sweep, full_turn);
    }
    else if (length) {
      changed[index].options |= SKETCH_PATTERN_LINEAR_TOTAL_LENGTH;
      changed[index].value = value;
    }
    else {
      changed[index].value = sweep;
    }
    session_patterns_set(sk, changed);
    session_pattern_rebuild(
        sk, index, changed[index].count, {}, session->last_tol * 4.0f, direction || length);
    const Vector<SessionPatternRec> rebuilt = session_patterns_get(sk);
    session_forget_picks(session);
    session->sel = (index < rebuilt.size()) ? session_pattern_seeds(sk, rebuilt[index]) : Vector<int>();
    session_solve(C, session, sk, true);
    char note[128];
    if (session->pattern_rows_edit) {
      SNPRINTF(note, "矩形阵列第二方向 %d 份", int(value + 0.5f));
    }
    else if (direction) {
      SNPRINTF(note, "线性阵列方向 %.4g°", value);
    }
    else if (length) {
      SNPRINTF(note, "线性阵列总长度 %.4g，按间隔均分", value);
    }
    else {
      SNPRINTF(note, "环形阵列总角度 %.4g°", value);
    }
    session_note(session, note);
    return true;
  }
  if (index < 0 || recs[index].type == SKETCH_PATTERN_MIRROR) {
    return false;
  }
  if (!std::isfinite(value) || value < 2.0f ||
      value > float(bke::sketch_pattern::pattern_max_instances))
  {
    session_note(session, "阵列份数必须在 2 到 100000 之间");
    session->keep_status = true;
    return true;
  }
  const int n = int(value + 0.5f);
  if ((recs[index].type == SKETCH_PATTERN_RECT &&
       int64_t(n) * recs[index].count_b > bke::sketch_pattern::pattern_max_instances) ||
      (recs[index].type == SKETCH_PATTERN_LINEAR &&
       (recs[index].options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) &&
       int64_t(n) * 2 + 1 > bke::sketch_pattern::pattern_max_instances))
  {
    session_note(session, "阵列总份数超出 100000 的资源预算");
    session->keep_status = true;
    return true;
  }
  if (n < 2) {
    session_note(session, "阵列至少 2 份（连同原图形）");
    return true;
  }
  session_pattern_rebuild(sk, index, n, {}, session->last_tol * 4.0f);
  const Vector<SessionPatternRec> now = session_patterns_get(sk);
  session_forget_picks(session);
  session->sel = (index < now.size()) ? session_pattern_seeds(sk, now[index]) : Vector<int>();
  session_solve(C, session, sk, true);
  char note[160];
  if (index < now.size()) {
    session_pattern_text(now[index], note, sizeof(note));
    session_note(session, note);
  }
  return true;
}

static void session_run_pattern_angle(SketchSession *session, Sketch *sk, const int cmd)
{
  const bool rows = cmd == SKETCH_KM_PATTERN_ROWS;
  const bool direction = cmd == SKETCH_KM_PATTERN_DIRECTION;
  const bool length = cmd == SKETCH_KM_PATTERN_LENGTH;
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  const int index = session_picked_pattern(session, sk, recs);
  const int expected_type = rows ? SKETCH_PATTERN_RECT :
                            (direction || length) ? SKETCH_PATTERN_LINEAR :
                                                    SKETCH_PATTERN_POLAR;
  if (index < 0 || recs[index].type != expected_type) {
    session_note(session,
                 rows ? "改矩形阵列第二方向份数：先选中矩形阵列里的种子或副本" :
                 direction ? "改线性阵列方向角：先选中线性阵列里的种子或副本" :
                 length ? "改线性阵列总长：先选中线性阵列里的种子或副本" :
                          "改环形阵列总角度：先选中环形阵列里的种子或副本");
    return;
  }
  session->pattern_cmd = 0;
  if (session->pattern_after != nullptr) {
    IDP_FreeProperty(session->pattern_after);
    session->pattern_after = nullptr;
  }
  session_num_reset(session);
  session->num.val_flag[0] = 0;
  session->pattern_angle_edit = true;
  session->pattern_rows_edit = rows;
  session->pattern_direction_edit = direction;
  session->pattern_length_edit = length;
  session->pattern_angle_index = index;
  session->pattern_options_before = recs[index].options;
  session->pattern_parameter_before = recs[index].value;
  session->pattern_direction_before = recs[index].direction_angle;
  if (rows) {
    session->pattern_angle_before = float(recs[index].count_b);
  }
  else if (direction) {
    session->pattern_angle_before = RAD2DEGF(recs[index].direction_angle);
  }
  else if (length) {
    const int intervals = (recs[index].options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) ?
                              2 * recs[index].count :
                              recs[index].count - 1;
    session->pattern_angle_before = (recs[index].options & SKETCH_PATTERN_LINEAR_TOTAL_LENGTH) ?
                                        recs[index].value :
                                        recs[index].value * float(std::max(intervals, 1));
  }
  else {
    session->pattern_angle_before = RAD2DEGF(recs[index].value);
  }
  session_note(session,
               rows ? "输入矩形阵列第二方向份数，回车确认" :
               direction ? "输入线性阵列方向角（度），回车确认" :
               length ? "输入线性阵列总长度，回车按间隔均分" :
                        "输入环形阵列总角度（度，完整圆为 360°），回车确认");
}

static void session_cancel_pattern_angle(bContext *C, SketchSession *session, Sketch *sk)
{
  const int index = session->pattern_angle_index;
  Vector<SessionPatternRec> recs = session_patterns_get(sk);
  if (index >= 0 && index < recs.size())
  {
    if (session->pattern_rows_edit) {
      recs[index].count_b = int(session->pattern_angle_before);
    }
    else if (session->pattern_direction_edit) {
      recs[index].options = session->pattern_options_before;
      recs[index].direction_angle = session->pattern_direction_before;
    }
    else if (session->pattern_length_edit) {
      recs[index].options = session->pattern_options_before;
      recs[index].value = session->pattern_parameter_before;
    }
    else {
      recs[index].value = session->pattern_parameter_before;
    }
    session_patterns_set(sk, recs);
    session_pattern_rebuild(sk,
                            index,
                            recs[index].count,
                            {},
                            session->last_tol * 4.0f,
                            session->pattern_direction_edit || session->pattern_length_edit);
    const Vector<SessionPatternRec> rebuilt = session_patterns_get(sk);
    session_forget_picks(session);
    session->sel = (index < rebuilt.size()) ? session_pattern_seeds(sk, rebuilt[index]) : Vector<int>();
    session_solve(C, session, sk, true);
  }
  session->pattern_angle_edit = false;
  session->pattern_rows_edit = false;
  session->pattern_direction_edit = false;
  session->pattern_length_edit = false;
  session->pattern_angle_index = -1;
  session_num_reset(session);
}

static void session_toggle_pattern_bidirectional(bContext *C, SketchSession *session, Sketch *sk)
{
  Vector<SessionPatternRec> recs = session_patterns_get(sk);
  const int index = session_picked_pattern(session, sk, recs);
  if (index < 0 || recs[index].type != SKETCH_PATTERN_LINEAR) {
    session_note(session, "双向阵列：先选中线性阵列里的种子或副本");
    return;
  }
  recs[index].options ^= SKETCH_PATTERN_LINEAR_BIDIRECTIONAL;
  session_patterns_set(sk, recs);
  session_pattern_rebuild(sk, index, recs[index].count, {}, session->last_tol * 4.0f, true);
  const Vector<SessionPatternRec> rebuilt = session_patterns_get(sk);
  session_forget_picks(session);
  session->sel = (index < rebuilt.size()) ? session_pattern_seeds(sk, rebuilt[index]) : Vector<int>();
  session_solve(C, session, sk, true);
  if (index < rebuilt.size()) {
    char note[160];
    session_pattern_text(rebuilt[index], note, sizeof(note));
    session_note(session, note);
  }
}

/** Add to pattern (the picks not in a pattern, to the pattern of the other picks), or dissolve it. */
static void session_run_pattern_edit(bContext *C, SketchSession *session, Sketch *sk, const bool dissolve)
{
  const Vector<int> picks = session_picks(session, sk);
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  int index = -1;
  Vector<int> extra;
  for (const int ent : picks) {
    const int p = session_pattern_of(sk, recs, ent);
    if (p >= 0) {
      index = (index < 0) ? p : index;
    }
    else if (!(sk->entities[ent].flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED))) {
      extra.append(ent);
    }
  }
  if (index < 0) {
    session_note(session, dissolve ? "解散阵列：选中阵列里的任何一个（原图形或副本）" :
                                     "往阵列里加：选要加的曲线，再加选阵列里的任何一个（Shift）");
    return;
  }
  const char *name = session_pattern_name(recs[index].type);
  char note[160];
  if (dissolve) {
    session_pattern_dissolve(sk, index);
    session->sel.clear();
    SNPRINTF(note, "已解散%s：副本留下，成了普通的线和圆，不再跟着原图形", name);
  }
  else {
    if (extra.is_empty()) {
      session_note(session, "往阵列里加：还要选上不在阵列里的曲线");
      return;
    }
    session_pattern_rebuild(sk, index, 0, extra, session->last_tol * 4.0f);
    const Vector<SessionPatternRec> now = session_patterns_get(sk);
    session->sel = (index < now.size()) ? session_pattern_seeds(sk, now[index]) : Vector<int>();
    SNPRINTF(note, "已把 %d 个加进%s，副本跟着出来", int(extra.size()), name);
  }
  session_forget_picks(session);
  session_solve(C, session, sk, true);
  session_note(session, note);
}

/** Where the chip of the picked pattern sits, and which pattern; false without one. */
static bool session_pattern_chip(ARegion *region, const SketchSession *session, const Sketch *sk, int *r_index, float2 &r_px, char *r_text, const size_t len)
{
  if (region == nullptr || session->sel.is_empty()) {
    return false;
  }
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  const int index = session_picked_pattern(session, sk, recs);
  if (index < 0) {
    return false;
  }
  /* Above the seeds and copies. */
  float lo[2] = {1.0e30f, 1.0e30f}, hi[2] = {-1.0e30f, -1.0e30f};
  Vector<int> ents = session_pattern_seeds(sk, recs[index]);
  ents.extend(session_pattern_copies(sk, recs[index]));
  Vector<int> pts;
  for (const int e : ents) {
    const SketchEntity &en = sk->entities[e];
    session_ent_points(sk, en, pts);
    for (const int p : pts) {
      minmax_v2v2_v2(lo, hi, sk->points[p].co);
    }
    if (en.type == SKETCH_ENT_ARC && session_idx_ok(sk, en.p0)) {
      const float *c = sk->points[en.p0].co;
      const float a[2] = {c[0] - en.radius, c[1] - en.radius}, b[2] = {c[0] + en.radius, c[1] + en.radius};
      minmax_v2v2_v2(lo, hi, a);
      minmax_v2v2_v2(lo, hi, b);
    }
  }
  if (lo[0] > hi[0]) {
    return false;
  }
  const float size = std::max(hi[0] - lo[0], hi[1] - lo[1]);
  float w[3], s[2];
  session_local_to_world(sk, 0.5f * (lo[0] + hi[0]), hi[1] + 0.08f * std::max(size, 1.0e-6f), 0.0f, w);
  if (ED_view3d_project_float_global(region, w, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
    return false;
  }
  r_px = float2(s[0], s[1]);
  *r_index = index;
  session_pattern_text(recs[index], r_text, len);
  return true;
}

static bool session_pattern_chip_at(ARegion *region, const SketchSession *session, const Sketch *sk, const int mval[2])
{
  int index = -1;
  float2 c;
  char text[96];
  return session_pattern_chip(region, session, sk, &index, c, text, sizeof(text)) &&
         ED_view_chip_hit(c, text, float2(mval[0], mval[1]));
}

static bool session_call_pattern_dialog(bContext *C,
                                        const int index,
                                        const wmEvent *event = nullptr,
                                        const int mode = 0)
{
  wmOperatorType *ot = WM_operatortype_find("CURVE_OT_sketch_pattern_edit", false);
  if (ot == nullptr) {
    return false;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  RNA_int_set(&ptr, "index", index);
  RNA_enum_set(&ptr, "mode", mode);
  wmEvent invoke_event{};
  const wmOperatorStatus status = WM_operator_name_call_ptr(
      C, ot, wm::OpCallContext::InvokeRegionWin, &ptr, event != nullptr ? event : &invoke_event);
  WM_operator_properties_free(&ptr);
  return (status & (OPERATOR_RUNNING_MODAL | OPERATOR_FINISHED)) != 0;
}

/** The chip is the feature's direct entry point: click it to edit its actual parameters. */
static void session_pattern_chip_click(bContext *C,
                                       SketchSession *session,
                                       Sketch *sk,
                                       const wmEvent *event)
{
  const int index = session_picked_pattern(session, sk, session_patterns_get(sk));
  if (index < 0) {
    return;
  }
  const bool opened = session_call_pattern_dialog(C, index, event);
  if (wmWindowManager *wm = CTX_wm_manager(C)) {
    IDProperty *props = wm->id.properties;
    const IDProperty *report = props ? IDP_GetPropertyFromGroup(props, "sketch_marks_report") : nullptr;
    if (report != nullptr && report->type == IDP_INT && IDP_int_get(report) != 0) {
      IDProperty *value = IDP_GetPropertyFromGroup(props, "sketch_pattern_dialog_opened");
      if (value != nullptr) {
        IDP_int_set(value, opened ? 1 : 0);
      }
      else {
        IDPropertyTemplate item{};
        item.i = opened ? 1 : 0;
        IDP_AddToGroup(props, IDP_New(IDP_INT, &item, "sketch_pattern_dialog_opened"));
      }
    }
  }
  if (!opened) {
    session_note(session, "无法打开阵列参数");
  }
}

static void session_draw_pattern_chip(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk)
{
  int index = -1;
  float2 c;
  char text[96];
  const bool ok = session_pattern_chip(region, session, sk, &index, c, text, sizeof(text));
  /* For tests: x, y in window pixels and the pattern index; a single -1 when there is none. */
  if (wmWindowManager *wm = CTX_wm_manager(C)) {
    IDProperty *props = wm->id.properties;
    const IDProperty *on = props ? IDP_GetPropertyFromGroup(props, "sketch_marks_report") : nullptr;
    if (on != nullptr && on->type == IDP_INT && IDP_int_get(on) != 0) {
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_pattern_chip")) {
        IDP_FreeFromGroup(props, old);
      }
      IDPropertyTemplate val{};
      val.array.len = ok ? 4 : 1;
      val.array.type = IDP_FLOAT;
      IDProperty *arr = IDP_New(IDP_ARRAY, &val, "sketch_pattern_chip");
      float *data = static_cast<float *>(IDP_array_voidp_get(arr));
      data[0] = -1.0f;
      if (ok) {
        data[0] = float(region->winrct.xmin) + c.x;
        data[1] = float(region->winrct.ymin) + c.y;
        data[2] = float(index);
        data[3] = session->hover_pattern_chip ? 1.0f : 0.0f;
      }
      IDP_AddToGroup(props, arr);
    }
  }
  if (!ok) {
    return;
  }
  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  ED_view_chip_draw(c, text, 1, true, session->hover_pattern_chip, false);
  GPU_matrix_pop_projection();
}

static void session_pattern_status(SketchSession *session, char *r_text, const size_t len)
{
  r_text[0] = '\0';
  if (session->sel.is_empty()) {
    return;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return;
  }
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  const int index = session_picked_pattern(session, sk, recs);
  if (index >= 0) {
    session_pattern_text(recs[index], r_text, len);
  }
  BKE_sketch_free(sk);
}

/** \} */

/** The sub-entity naming the start or the end of curve \a e, as the contact constraints read it. */
static int session_end_sub(const SketchEntity &e, bool at_end)
{
  if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE)) {
    return at_end ? SKETCH_SUB_P2 : SKETCH_SUB_P1;
  }
  return at_end ? SKETCH_SUB_P1 : SKETCH_SUB_P0;
}

/** Where the end of curve #a meets curve #b: at an end of #b, or somewhere along it. */
struct SessionMeet {
  int a = -1;
  int b = -1;
  bool a_end = false;
  /** The end of #b, or -1 for a point along it (at parameter #tb). */
  int b_end = -1;
  double tb = 0.0;
  float dist = 1.0e30f;
};

/**
 * How curves \a c0 and \a c1 meet for Smooth: ends that touch (within \a tol) first, the spline's end
 * then; else the end nearest the other curve.
 */
static SessionMeet session_smooth_meet(const Sketch *sk, int c0, int c1, float tol)
{
  auto rank = [&](int ent) {
    const int type = sk->entities[ent].type;
    return type == SKETCH_ENT_SPLINE ? 0 : (type == SKETCH_ENT_CONIC ? 1 : 2);
  };
  SessionMeet ends, body;
  for (const int pass : {0, 1}) {
    const int x = pass == 0 ? c0 : c1;
    const int y = pass == 0 ? c1 : c0;
    SketchCurve cy;
    if (!session_curve(sk, y, cy)) {
      continue;
    }
    for (const bool xe : {false, true}) {
      const int px = session_curve_end_point(sk, x, xe);
      if (px < 0) {
        continue;
      }
      const float2 at(sk->points[px].co);
      for (const bool ye : {false, true}) {
        const int py = session_curve_end_point(sk, y, ye);
        if (py < 0) {
          continue;
        }
        const float d = math::distance(at, float2(sk->points[py].co));
        /* Ends that touch: the curve with free curvature is the one whose end is matched. */
        const bool better = d < ends.dist - 1.0e-7f ||
                            (d < ends.dist + 1.0e-7f && rank(x) < rank(ends.a));
        if (better) {
          ends = {x, y, xe, ye ? 1 : 0, 0.0, d};
        }
      }
      double t = 0.0;
      const float d = float(BKE_sketch_curve_closest(cy, double2(at.x, at.y), false, &t));
      if (d < body.dist - 1.0e-7f || (d < body.dist + 1.0e-7f && rank(x) < rank(body.a))) {
        body = {x, y, xe, -1, t, d};
      }
    }
  }
  return (ends.a >= 0 && ends.dist <= tol) ? ends : body;
}

/**
 * Turn the second control from the end of spline \a ent onto direction \a dir, keeping its
 * distance and its side, so a tangent solve starts close and does not pull the handle in.
 */
static void session_spline_end_turn(Sketch *sk, int ent, bool at_end, float2 dir)
{
  const SketchEntity &e = sk->entities[ent];
  if (e.type != SKETCH_ENT_SPLINE || e.p1 < 2 || !session_spline_ok(sk, e)) {
    return;
  }
  const int tip = sk->extra_pts[e.p0 + (at_end ? e.p1 - 1 : 0)];
  const int next = sk->extra_pts[e.p0 + (at_end ? e.p1 - 2 : 1)];
  if (session_point_held(sk->points[next])) {
    return;
  }
  const float2 t(sk->points[tip].co);
  const float2 a = float2(sk->points[next].co) - t;
  const float la = math::length(a);
  const float ld = math::length(dir);
  if (ld < 1.0e-8f || la < 1.0e-8f) {
    return;
  }
  dir /= ld;
  if (math::dot(dir, a) < 0.0f) {
    dir = -dir;
  }
  copy_v2_v2(sk->points[next].co, t + dir * la);
}

/**
 * Move the third control from the end of control-point spline \a ent across the end tangent so its
 * curvature there is \a want (in the spline's own direction). The curvature is linear in that
 * offset, so two readings place it. Through-point curves are left to the solver.
 */
static void session_spline_end_bend(Sketch *sk, int ent, bool at_end, double want)
{
  const SketchEntity &e = sk->entities[ent];
  if (e.type != SKETCH_ENT_SPLINE || (e.flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC)) || e.p1 < 4 ||
      !session_spline_ok(sk, e) || !std::isfinite(want))
  {
    return;
  }
  const int n = e.p1;
  const int p0 = sk->extra_pts[e.p0 + (at_end ? n - 1 : 0)];
  const int p1 = sk->extra_pts[e.p0 + (at_end ? n - 2 : 1)];
  const int p2 = sk->extra_pts[e.p0 + (at_end ? n - 3 : 2)];
  if (session_point_held(sk->points[p2])) {
    return;
  }
  const float2 u = float2(sk->points[p1].co) - float2(sk->points[p0].co);
  const float l = math::length(u);
  if (l < 1.0e-8f) {
    return;
  }
  const float2 nrm(-u.y / l, u.x / l);
  auto bend = [&]() {
    SketchCurve c;
    return BKE_sketch_curve_build(sk, ent, c) ? c.curvature(at_end ? c.t1 : c.t0) : NAN;
  };
  const float2 keep(sk->points[p2].co);
  const double k0 = bend();
  const float step = 0.1f * l;
  copy_v2_v2(sk->points[p2].co, keep + nrm * step);
  const double k1 = bend();
  copy_v2_v2(sk->points[p2].co, keep);
  if (!std::isfinite(k0) || !std::isfinite(k1) || std::fabs(k1 - k0) < 1.0e-12) {
    return;
  }
  const double h = (want - k0) / ((k1 - k0) / double(step));
  copy_v2_v2(sk->points[p2].co, keep + nrm * float(h));
}

/**
 * Smooth (G2): the curves meet,
 * the tangents line up and the curvatures are equal. The end of one curve meets the other at an
 * end or anywhere along it: a spline and a line, an arc, an ellipse or another spline, an arc's
 * end on a spline, a conic's end. One of the two has to be a spline or a conic, whose curvature
 * can change.
 */
static void session_run_smooth(bContext *C, SketchSession *session, Sketch *sk)
{
  const Vector<int> picks = session_picks(session, sk);
  Vector<int> curves;
  for (const int e : picks) {
    if (ELEM(sk->entities[e].type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE) &&
        curves.size() < 2)
    {
      curves.append_non_duplicates(e);
    }
  }
  const auto bends = [&](int e) { return ELEM(sk->entities[e].type, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC); };
  if (curves.size() < 2 || !(bends(curves[0]) || bends(curves[1]))) {
    session_note(session, "光滑（G2）：选两条相接的曲线，其中一条是样条或圆锥曲线");
    return;
  }
  const SessionMeet meet = session_smooth_meet(sk, curves[0], curves[1], std::max(session->last_tol, 1.0e-4f));
  if (meet.a < 0) {
    session_note(session, "光滑：要有一条曲线的端点接在另一条上（或者靠近它）");
    return;
  }
  const int a = meet.a, b = meet.b;
  const SketchEntity ea = sk->entities[a];
  const SketchEntity eb = sk->entities[b];
  const int a_tip = session_curve_end_point(sk, a, meet.a_end);
  const int b_tip = meet.b_end >= 0 ? session_curve_end_point(sk, b, meet.b_end == 1) : -1;
  const int sub_a = session_end_sub(ea, meet.a_end);
  const int sub_b = meet.b_end >= 0 ? session_end_sub(eb, meet.b_end == 1) : SKETCH_SUB_BODY;
  SketchCurve cb;
  if (a_tip < 0 || !session_curve(sk, b, cb)) {
    session_note(session, "光滑：这两条曲线没有可以相接的端点");
    return;
  }
  /* G0: the end on the other curve. */
  if (b_tip >= 0) {
    if (a_tip != b_tip) {
      const int pa = session_point_entity(sk, a_tip);
      const int pb = session_point_entity(sk, b_tip);
      session_add_constraint(sk, SKETCH_CONS_COINCIDENT, pa, pb, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, nullptr);
    }
  }
  else {
    const double2 q = cb.eval(meet.tb);
    if (!session_point_held(sk->points[a_tip])) {
      sk->points[a_tip].co[0] = float(q.x);
      sk->points[a_tip].co[1] = float(q.y);
    }
    const int pa = session_point_entity(sk, a_tip);
    session_add_constraint(sk, SKETCH_CONS_COINCIDENT, pa, b, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
  }
  const double tb = b_tip >= 0 ? (meet.b_end == 1 ? cb.t1 : cb.t0) : meet.tb;
  const bool spline_a = ea.type == SKETCH_ENT_SPLINE;
  /* The closed form, a spline end on a line or a circle, keeps its own form of the constraints. */
  const bool closed_form = spline_a && ELEM(eb.type, SKETCH_ENT_LINE, SKETCH_ENT_ARC);
  if (spline_a) {
    session_spline_end_turn(sk, a, meet.a_end, session_f2(cb.tangent(tb)));
  }
  session_add_constraint(sk,
                         SKETCH_CONS_TANGENT,
                         a,
                         b,
                         sub_a,
                         closed_form ? 0 : (spline_a && b_tip < 0 ? SKETCH_SUB_BODY : sub_b),
                         0.0f,
                         nullptr);
  const bool g2 = !(spline_a && ea.p1 < 3);
  if (g2) {
    /* Start with the curvature it is to have, read the way the spline runs. */
    SketchCurve ca;
    if (spline_a && session_curve(sk, a, ca)) {
      const double2 da = ca.tangent(meet.a_end ? ca.t1 : ca.t0);
      const double sense = math::dot(da, cb.tangent(tb)) < 0.0 ? -1.0 : 1.0;
      session_spline_end_bend(sk, a, meet.a_end, sense * cb.curvature(tb));
    }
    float sign = 1.0f;
    if (closed_form && eb.type == SKETCH_ENT_ARC) {
      /* The arc bends to the left of the spline's forward tangent when its center is there. */
      const int next = sk->extra_pts[ea.p0 + (meet.a_end ? ea.p1 - 2 : 1)];
      float t[2] = {sk->points[next].co[0] - sk->points[a_tip].co[0], sk->points[next].co[1] - sk->points[a_tip].co[1]};
      if (meet.a_end) {
        negate_v2(t);
      }
      const float *c = sk->points[eb.p0].co;
      const float cr = t[0] * (c[1] - sk->points[a_tip].co[1]) - t[1] * (c[0] - sk->points[a_tip].co[0]);
      sign = (cr < 0.0f) ? -1.0f : 1.0f;
    }
    session_add_constraint(sk, SKETCH_CONS_SMOOTH, a, b, sub_a, closed_form ? 0 : sub_b, sign, nullptr);
  }
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    session_note(session, g2 ? "已加上光滑（G2）：相接、相切、曲率相等" : "样条只有两个点，只加了相切（G1）");
  }
}

/** \} */

/** Collinear, concentric, symmetric, fix and reference dimensions. \return True when \a cmd is
 * one of them. */
/**
 * Turn the radius dimensions of ellipse \a ell (the lengths of its axis lines) into reference
 * dimensions: its sizes are about to follow another ellipse, and would conflict otherwise.
 */
static void session_ellipse_sizes_follow(Sketch *sk, int ell)
{
  const int center = sk->entities[ell].p0;
  Vector<int> axis_pts;
  for (int c = 0; c < sk->constraints_num; c++) {
    const SketchConstraint &con = sk->constraints[c];
    if (con.type == SKETCH_CONS_ELLIPSE_AXIS && con.entity_a == ell && con.entity_b >= 0) {
      axis_pts.append(sk->entities[con.entity_b].p0);
    }
  }
  for (int c = 0; c < sk->constraints_num; c++) {
    SketchConstraint &con = sk->constraints[c];
    if (con.type != SKETCH_CONS_DISTANCE || con.entity_a != con.entity_b || con.entity_a < 0) {
      continue;
    }
    const SketchEntity &line = sk->entities[con.entity_a];
    if (line.type == SKETCH_ENT_LINE && line.p0 == center && axis_pts.contains(line.p1)) {
      con.flag |= SKETCH_CONS_REFERENCE;
    }
  }
}

/**
 * The points of spline \a ent a symmetry pairs, in the solver's order (`symmetric_spline_points`):
 * its control points, or its through points and then (open) its two end handles.
 */
static Vector<int> session_symmetric_points(const Sketch *sk, int ent, int *r_handles)
{
  const SketchEntity &e = sk->entities[ent];
  *r_handles = 0;
  if (!(e.flag & SKETCH_ENT_FIT)) {
    Vector<int> out;
    for (int k = 0; k < e.p1; k++) {
      out.append(sk->extra_pts[e.p0 + k]);
    }
    return out;
  }
  Vector<int> out = session_fit_points(sk, ent);
  if (!(e.flag & SKETCH_ENT_CYCLIC) && e.p1 >= 4) {
    int h0 = -1, h1 = -1;
    session_fit_handles(sk, ent, h0, h1);
    out.append(h0);
    out.append(h1);
    *r_handles = 2;
  }
  return out;
}

/**
 * Hold splines \a a and \a b symmetric about line \a axis point by point: the control points of
 * control-point curves, the through points and end handles of through-point curves. The pairing
 * (which way round, and on a closed curve from which point) is the one the second curve is nearest
 * to already; the second then starts at the mirror image of the first, and a control-point curve
 * takes the first one's knots (reversed when it runs the other way), so the mirror is exact.
 * \return Why not, or null.
 */
static const char *session_symmetric_splines(Sketch *sk, int a, int b, int axis)
{
  const SketchEntity ea = sk->entities[a];
  const SketchEntity eb = sk->entities[b];
  if (!session_spline_ok(sk, ea) || !session_spline_ok(sk, eb) ||
      (ea.flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC)) != (eb.flag & (SKETCH_ENT_FIT | SKETCH_ENT_CYCLIC)))
  {
    return "对称：两条曲线要是同一种（都是通过点曲线或都是控制点曲线，都开或都闭合）";
  }
  const bool fit = (ea.flag & SKETCH_ENT_FIT) != 0;
  const bool closed = (ea.flag & SKETCH_ENT_CYCLIC) != 0;
  if (!fit && BKE_sketch_spline_order(ea) != BKE_sketch_spline_order(eb)) {
    return "对称：两条控制点曲线的阶数不同";
  }
  int ha = 0, hb = 0;
  const Vector<int> pa = session_symmetric_points(sk, a, &ha);
  const Vector<int> pb = session_symmetric_points(sk, b, &hb);
  if (pa.size() != pb.size() || ha != hb || pa.size() < 2) {
    return fit ? "对称：两条曲线的通过点个数不同" : "对称：两条曲线的控制点个数不同";
  }
  const SketchEntity &ax = sk->entities[axis];
  const float2 o(sk->points[ax.p0].co);
  float2 d = float2(sk->points[ax.p1].co) - o;
  if (math::length(d) < 1.0e-8f) {
    return "对称：对称线太短";
  }
  d = math::normalize(d);
  auto mirror = [&](const float2 &p) { return 2.0f * (o + d * math::dot(p - o, d)) - p; };
  const int m = int(pa.size()) - ha;
  /* value k: point i with point i + k; -(k + 1): with point k - i, as the solver reads it. */
  auto partner = [&](int code, int i) {
    if (i >= m) {
      return code < 0 ? (i == m ? m + 1 : m) : i;
    }
    const bool rev = code < 0;
    const int k = rev ? -code - 1 : code;
    return (((rev ? k - i : k + i) % m) + m) % m;
  };
  int best_code = 0;
  float best = FLT_MAX;
  for (const bool rev : {false, true}) {
    for (int k = 0; k < (closed ? m : 1); k++) {
      const int code = rev ? -((closed ? k : m - 1) + 1) : k;
      float cost = 0.0f;
      for (int i = 0; i < int(pa.size()); i++) {
        cost += math::distance_squared(mirror(float2(sk->points[pa[i]].co)), float2(sk->points[pb[partner(code, i)]].co));
      }
      if (cost < best) {
        best = cost;
        best_code = code;
      }
    }
  }
  for (int i = 0; i < int(pa.size()); i++) {
    const int q = pb[partner(best_code, i)];
    if (!session_point_held(sk->points[q])) {
      copy_v2_v2(sk->points[q].co, mirror(float2(sk->points[pa[i]].co)));
    }
  }
  if (!fit && !closed && ea.p2 >= 0 && sk->knots != nullptr) {
    /* The first one's knots, read backwards for a curve that runs the other way. */
    const int len = ea.p1 + BKE_sketch_spline_order(ea);
    if (best_code >= 0) {
      sk->entities[b].p2 = ea.p2;
    }
    else {
      Vector<float> rev;
      const float u0 = sk->knots[ea.p2], u1 = sk->knots[ea.p2 + len - 1];
      for (int j = len - 1; j >= 0; j--) {
        rev.append(u0 + u1 - sk->knots[ea.p2 + j]);
      }
      sk->entities[b].p2 = session_push_knots(sk, len, rev.data());
    }
  }
  else if (!fit && !closed && ea.p2 < 0) {
    sk->entities[b].p2 = -1;
  }
  const int id = session_add_constraint(
      sk, SKETCH_CONS_SYMMETRIC, a, b, SKETCH_SUB_BODY, SKETCH_SUB_BODY, float(best_code), nullptr);
  sk->constraints[id]._pad = axis;
  return nullptr;
}

static bool session_run_relation(bContext *C, SketchSession *session, Sketch *sk, int cmd)
{
  const Vector<int> picks = session_picks(session, sk);
  auto of_type = [&](Span<int> types) {
    Vector<int> out;
    for (const int e : picks) {
      if (types.contains(sk->entities[e].type)) {
        out.append(e);
      }
    }
    return out;
  };
  auto done_note = [&](const char *text) {
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, text);
    }
  };
  if (ELEM(cmd, SKETCH_KM_TANGENT, SKETCH_KM_PERPENDICULAR)) {
    /* Two picked curves where one is an ellipse, a conic or a spline: they touch, or cross at a
     * right angle, wherever is nearest. Lines and circles keep the commands below. */
    const Vector<int> curves = of_type(
        {SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE});
    const auto general = [&](int e) {
      return ELEM(sk->entities[e].type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE);
    };
    if (curves.size() == 2 && (general(curves[0]) || general(curves[1]))) {
      const bool tan = cmd == SKETCH_KM_TANGENT;
      /* A spline along its body, not at an end: that is what Smooth and end tangents do. */
      const int sub_a = sk->entities[curves[0]].type == SKETCH_ENT_SPLINE ? SKETCH_SUB_BODY : 0;
      const int sub_b = sk->entities[curves[1]].type == SKETCH_ENT_SPLINE ? SKETCH_SUB_BODY : 0;
      session_add_constraint(sk,
                             tan ? SKETCH_CONS_TANGENT : SKETCH_CONS_PERPENDICULAR,
                             curves[0],
                             curves[1],
                             sub_a,
                             sub_b,
                             0.0f,
                             nullptr);
      done_note(tan ? "已加上相切：两条曲线在最近处相切" : "已加上垂直：两条曲线在相交处垂直");
      return true;
    }
  }
  if (cmd == SKETCH_KM_COLLINEAR) {
    const Vector<int> lines = of_type({SKETCH_ENT_LINE});
    if (lines.size() < 2) {
      session_note(session, "共线：先选两条直线（点一条，再点另一条，或 Shift 加选）");
    }
    else {
      session_add_constraint(sk, SKETCH_CONS_COLLINEAR, lines[0], lines[1], 0, 0, 0.0f, nullptr);
      done_note("已加上共线：第二条线落在第一条线的延长线上");
    }
    return true;
  }
  if (cmd == SKETCH_KM_CONCENTRIC) {
    const Vector<int> rounds = of_type({SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE});
    if (rounds.size() < 2) {
      session_note(session, "同心：先选两个圆、圆弧或椭圆");
    }
    else {
      session_add_constraint(sk, SKETCH_CONS_CONCENTRIC, rounds[0], rounds[1], 0, 0, 0.0f, nullptr);
      done_note("已加上同心");
    }
    return true;
  }
  if (cmd == SKETCH_KM_SYMMETRIC) {
    /* The last picked line is the line of symmetry; the two picks before it are mirrored. */
    int axis = -1;
    for (int k = int(picks.size()) - 1; k >= 0 && axis < 0; k--) {
      if (sk->entities[picks[k]].type == SKETCH_ENT_LINE) {
        axis = picks[k];
      }
    }
    Vector<int> pair;
    for (const int e : picks) {
      if (e != axis && pair.size() < 2) {
        pair.append(e);
      }
    }
    if (axis < 0 || pair.size() < 2 || sk->entities[pair[0]].type != sk->entities[pair[1]].type) {
      session_note(session, "对称：依次选两个点、两条线或两个圆，最后选对称线（Shift 加选）");
      return true;
    }
    const SketchEntity &a = sk->entities[pair[0]];
    const SketchEntity &b = sk->entities[pair[1]];
    auto sym = [&](int sub_a, int sub_b) {
      const int id = session_add_constraint(sk, SKETCH_CONS_SYMMETRIC, pair[0], pair[1], sub_a, sub_b, 0.0f, nullptr);
      sk->constraints[id]._pad = axis;
    };
    if (a.type == SKETCH_ENT_POINT) {
      sym(SKETCH_SUB_P0, SKETCH_SUB_P0);
    }
    else if (a.type == SKETCH_ENT_LINE) {
      /* Pair each end with the end of the other line nearest to its mirror image. */
      const SketchEntity &ax = sk->entities[axis];
      const float *o = sk->points[ax.p0].co;
      float d[2] = {sk->points[ax.p1].co[0] - o[0], sk->points[ax.p1].co[1] - o[1]};
      normalize_v2(d);
      auto mirror = [&](const float *p, float r[2]) {
        const float t = (p[0] - o[0]) * d[0] + (p[1] - o[1]) * d[1];
        r[0] = 2.0f * (o[0] + d[0] * t) - p[0];
        r[1] = 2.0f * (o[1] + d[1] * t) - p[1];
      };
      float m0[2];
      mirror(sk->points[a.p0].co, m0);
      const bool swap = len_v2v2(m0, sk->points[b.p1].co) < len_v2v2(m0, sk->points[b.p0].co);
      sym(SKETCH_SUB_P0, swap ? SKETCH_SUB_P1 : SKETCH_SUB_P0);
      sym(SKETCH_SUB_P1, swap ? SKETCH_SUB_P0 : SKETCH_SUB_P1);
    }
    else if (session_is_full_circle(a) && session_is_full_circle(b)) {
      sym(SKETCH_SUB_P0, SKETCH_SUB_P0);
      session_add_constraint(sk, SKETCH_CONS_EQUAL, pair[0], pair[1], 0, 0, 0.0f, nullptr);
    }
    else if (a.type == SKETCH_ENT_ELLIPSE) {
      /* Centers mirrored, equal radii, and the ends of the major axes mirrored, which turns one
       * the mirrored way of the other. The second one's sizes now follow the first. */
      session_ellipse_sizes_follow(sk, pair[1]);
      sym(SKETCH_SUB_P0, SKETCH_SUB_P0);
      session_add_constraint(sk, SKETCH_CONS_EQUAL, pair[0], pair[1], 0, 0, 0.0f, nullptr);
      auto major = [&](int ell) {
        for (int c = 0; c < sk->constraints_num; c++) {
          const SketchConstraint &con = sk->constraints[c];
          if (con.type == SKETCH_CONS_ELLIPSE_AXIS && con.entity_a == ell && con.sub_a == 0) {
            return con.entity_b;
          }
        }
        return -1;
      };
      const int ma = major(pair[0]), mb = major(pair[1]);
      /* Start the second at the mirror image of the first: reaching a mirrored axis end that is
       * turned far round, the smallest change shrinks the ellipse through nothing instead. */
      {
        const SketchEntity &ax = sk->entities[axis];
        const float2 o(sk->points[ax.p0].co);
        const float2 d = math::normalize(float2(sk->points[ax.p1].co) - o);
        auto mirror_pt = [&](const float2 &p) { return 2.0f * (o + d * math::dot(p - o, d)) - p; };
        SketchEntity &ea = sk->entities[pair[0]];
        SketchEntity &eb = sk->entities[pair[1]];
        float rot_a = 0.0f;
        memcpy(&rot_a, &ea._pad, sizeof(float));
        const float2 ua(std::cos(rot_a), std::sin(rot_a));
        const float2 ub = 2.0f * d * math::dot(ua, d) - ua;
        const float rot_b = std::atan2(ub.y, ub.x);
        const float2 cb = mirror_pt(float2(sk->points[ea.p0].co));
        if (!session_point_held(sk->points[eb.p0])) {
          copy_v2_v2(sk->points[eb.p0].co, cb);
          eb.radius = ea.radius;
          eb.sweep = ea.sweep;
          memcpy(&eb._pad, &rot_b, sizeof(float));
          for (int c = 0; c < sk->constraints_num; c++) {
            const SketchConstraint &con = sk->constraints[c];
            if (con.type != SKETCH_CONS_ELLIPSE_AXIS || con.entity_a != pair[1] || con.entity_b < 0) {
              continue;
            }
            const int pt = sk->entities[con.entity_b].p0;
            const float2 dir = (con.sub_a == 0) ? ub : float2(-ub.y, ub.x);
            const float len = (con.sub_a == 0) ? eb.radius : std::fabs(eb.sweep);
            if (session_idx_ok(sk, pt) && !session_point_held(sk->points[pt])) {
              copy_v2_v2(sk->points[pt].co, cb + dir * len);
            }
          }
        }
      }
      if (ma >= 0 && mb >= 0) {
        const int id = session_add_constraint(sk, SKETCH_CONS_SYMMETRIC, ma, mb, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, nullptr);
        sk->constraints[id]._pad = axis;
      }
    }
    else if (a.type == SKETCH_ENT_SPLINE) {
      const char *why = session_symmetric_splines(sk, pair[0], pair[1], axis);
      if (why != nullptr) {
        session_note(session, why);
        return true;
      }
      done_note((a.flag & SKETCH_ENT_FIT) ? "已加上对称：两条曲线的通过点和手柄两两对称" :
                                             "已加上对称：两条曲线的控制点两两对称");
      return true;
    }
    else {
      session_note(session, "对称：支持两个点、两条直线、两个整圆、两个椭圆或两条曲线");
      return true;
    }
    done_note("已加上对称");
    return true;
  }
  if (cmd == SKETCH_KM_FIX) {
    Vector<int> targets = picks;
    if (targets.is_empty() && session->hover_ent >= 0) {
      targets.append(session->hover_ent);
    }
    Vector<int> pts;
    Vector<int> all;
    for (const int e : targets) {
      session_ent_points(sk, sk->entities[e], pts);
      for (const int p : pts) {
        if (!(sk->points[p].flag & SKETCH_POINT_REF)) {
          all.append_non_duplicates(p);
        }
      }
    }
    if (all.is_empty()) {
      session_note(session, "固定：先选中要钉住的点、线或圆");
      return true;
    }
    /* Points that were fixed without the command (the first point of the sketch) are left as
     * they are both ways: only #SKETCH_POINT_PINNED is the user's. */
    bool every = true;
    for (const int p : all) {
      every &= (sk->points[p].flag & SKETCH_POINT_FIXED) == SKETCH_POINT_FIXED;
    }
    for (const int p : all) {
      SketchPoint &pt = sk->points[p];
      if (every && (pt.flag & SKETCH_POINT_PINNED)) {
        pt.flag &= ~(SKETCH_POINT_PINNED | SKETCH_POINT_FIXED);
      }
      else if (!every && (pt.flag & SKETCH_POINT_FIXED) != SKETCH_POINT_FIXED) {
        pt.flag |= SKETCH_POINT_PINNED | SKETCH_POINT_FIXED;
      }
    }
    done_note(every ? "已解除固定" : "已固定：拖别的地方时这些点不动。再按一次解除");
    return true;
  }
  if (cmd == SKETCH_KM_REFERENCE) {
    const int ci = session->active_cons;
    if (ci < 0 || ci >= sk->constraints_num || !session_constraint_is_value(sk->constraints[ci].type)) {
      session_note(session, "参考尺寸：先用选择工具点一个尺寸");
      return true;
    }
    if (!(sk->constraints[ci].flag & SKETCH_CONS_REFERENCE)) {
      sk->constraints[ci].flag |= SKETCH_CONS_REFERENCE;
      done_note("已改成参考尺寸：只显示，跟着图形变，不驱动");
      return true;
    }
    /* Driving again at the value it shows: when the other constraints already hold that, it stays
     * a reference dimension and the ones in the way turn red. */
    const auto drive = [ci](Sketch *s) { s->constraints[ci].flag &= ~SKETCH_CONS_REFERENCE; };
    if (session_edit_dimension(C, session, sk, ci, sk->constraints[ci].value, -1, drive) && !session->keep_status) {
      session_note(session, "已改回驱动尺寸");
    }
    return true;
  }
  return false;
}

/** Constraint and dimension commands: keys while sketching, and `curve.sketch_constrain` from the
 * menu. \a xy is the cursor on the sketch plane, \a tol the snap distance there. */
/** The point picked or under the cursor: a point entity's point, or the point nearest \a xy. */
static int session_picked_point(const SketchSession *session, const Sketch *sk, const float xy[2], float tol)
{
  for (const int ent : session_picks(const_cast<SketchSession *>(session), const_cast<Sketch *>(sk))) {
    if (sk->entities[ent].type == SKETCH_ENT_POINT && session_idx_ok(sk, sk->entities[ent].p0)) {
      return sk->entities[ent].p0;
    }
  }
  return session_nearest_point(sk, xy, tol);
}

#include "editcurve_sketch_topology.inc"
#include "editcurve_sketch_curve_boolean.inc"
#include "editcurve_sketch_cv_edit.inc"

static bool session_bridge_remake(bContext *C, SketchSession *session, Sketch *sk, int level_a, int level_b);

#include "editcurve_sketch_round4b.inc"

/** Curve editing commands. \return False when \a cmd is not one of them. */
static bool session_bridge_remake(bContext *C, SketchSession *session, Sketch *sk, int level_a, int level_b);

static bool session_run_curve_edit(bContext *C, SketchSession *session, Sketch *sk, int cmd, const float xy[2], float tol)
{
  auto done = [&](const char *text, int active) {
    session_forget_picks(session);
    session->active_line = active;
    session_publish(C, session, sk);
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, text);
    }
  };
  auto picked_spline = [&]() {
    for (const int e : session_picks(session, sk)) {
      if (sk->entities[e].type == SKETCH_ENT_SPLINE) {
        return e;
      }
    }
    const int near = session_nearest_curve(sk, xy, tol);
    return (near >= 0 && sk->entities[near].type == SKETCH_ENT_SPLINE) ? near : -1;
  };
  switch (cmd) {
    case SKETCH_KM_CURVE_INSERT: {
      const int ent = session_nearest_curve(sk, xy, tol);
      if (ent < 0 || sk->entities[ent].type != SKETCH_ENT_SPLINE) {
        session_note(session, "插入点：把光标放到曲线上再按 Alt+I");
        return true;
      }
      const bool fit = (sk->entities[ent].flag & SKETCH_ENT_FIT) != 0;
      if (session_draw_paired_curve(sk, ent)) {
        /* Drawn in a mode: the images of the span get a point too (33.5). */
        const int count = session_draw_insert_paired(sk, ent, xy);
        if (count <= 0) {
          session_note(session, "插入点没有做成（点太多，或找不到这一段）");
          return true;
        }
        char note[96];
        SNPRINTF(note, "已插入 %d 个点（对应的位置各一个）", count);
        done(note, -1);
        return true;
      }
      const int made = session_curve_insert_point(sk, ent, xy);
      if (made < 0) {
        session_note(session, "插入点没有做成（太靠近端点，或闭合控制点曲线的控制点太少）");
        return true;
      }
      done(fit ? "已插入通过点，曲线基本不变" : "已插入控制点（节点插入），曲线形状完全不变", made);
      return true;
    }
    case SKETCH_KM_CURVE_CONVERT: {
      const int ent = picked_spline();
      if (ent < 0) {
        session_note(session, "转换：先选一条曲线");
        return true;
      }
      bool exact = false;
      const int made = session_curve_convert(sk, ent, &exact);
      if (made < 0) {
        session_note(session, "这条曲线没有转换");
        return true;
      }
      done(exact ? "已改成控制点曲线，形状不变" : "已改成通过点曲线：通过点取在原曲线上，形状接近原来，不完全相同", made);
      return true;
    }
    case SKETCH_KM_CURVE_DEGREE: {
      const int ent = picked_spline();
      int order = 0;
      double err = 0.0;
      const int made = (ent >= 0) ? session_curve_toggle_degree(sk, ent, &order, &err) : -1;
      if (made < 0) {
        session_note(session, "阶数：先选一条控制点曲线（控制点太多时做不了）");
        return true;
      }
      char note[160];
      if (order == 6) {
        SNPRINTF(note, "已升成五次曲线：形状不变，控制点 %d 个", sk->entities[made].p1);
      }
      else if (err == 0.0) {
        SNPRINTF(note, "已改回三次曲线：形状不变，控制点 %d 个", sk->entities[made].p1);
      }
      else {
        SNPRINTF(note, "已改成三次曲线：五次曲线不能完全用三次表示，最大偏差 %.4g", err);
      }
      done(note, made);
      return true;
    }
    case SKETCH_KM_CURVE_HANDLE: {
      const int point = session_picked_point(session, sk, xy, tol);
      if (point < 0 || !session_curve_show_handle(sk, point)) {
        session_note(session, "显示手柄：选通过点曲线中间的一个通过点（不是端点）再按 Alt+H");
        return true;
      }
      done("已在这一点显示手柄：拖手柄改这一点的切线，曲线在这里保持光滑", -1);
      return true;
    }
    case SKETCH_KM_CURVE_JOIN:
      return session_run_join(C, session, sk, tol);
    case SKETCH_KM_CURVE_CLOSE:
      return session_run_close(C, session, sk, xy, tol);
    case SKETCH_KM_CURVE_OPEN:
      return session_run_open(C, session, sk, xy, tol);
    case SKETCH_KM_CURVE_BREAK:
      return session_run_break(C, session, sk, xy, tol);
    case SKETCH_KM_CURVE_EXPLODE:
      return session_run_explode(C, session, sk);
    case SKETCH_KM_CURVE_REVERSE:
      return session_run_reverse(C, session, sk, xy, tol);
    case SKETCH_KM_CURVE_SEAM:
      return session_run_seam(C, session, sk, xy, tol);
    case SKETCH_KM_CURVE_MATCH_DIR:
      return session_run_match_dir(C, session, sk);
    case SKETCH_KM_CURVE_CONNECT:
      return session_run_connect(C, session, sk);
    case SKETCH_KM_CURVE_FILLET_CORNERS:
      return session_run_fillet_corners(C, session, sk);
    case SKETCH_KM_CURVE_OUTLINE:
      return session_run_outline(C, session, sk);
    case SKETCH_KM_CURVE_UNION:
      return session_run_curve_boolean(C, session, sk, SESSION_BOOL_UNION);
    case SKETCH_KM_CURVE_INTERSECT:
      return session_run_curve_boolean(C, session, sk, SESSION_BOOL_INTERSECT);
    case SKETCH_KM_CURVE_DIFFERENCE:
      return session_run_curve_boolean(C, session, sk, SESSION_BOOL_DIFFERENCE);
    case SKETCH_KM_CURVE_DIRECTION:
      session->show_dir = !session->show_dir;
      session_note(session,
                   session->show_dir ? "方向：开（每条都画箭头，起点画小圈；闭合的起点就是接缝）" :
                                       "方向：关（只画选中曲线的方向）");
      return true;
    case SKETCH_KM_CURVE_COMB:
      session->show_comb = !session->show_comb;
      session_note(session, session->show_comb ? "曲率梳：开（选中曲线时只画选中的）" : "曲率梳：关");
      return true;
    case SKETCH_KM_BRIDGE_CURVE: {
      Vector<int> curves;
      for (const int e : session_picks(session, sk)) {
        if (sk->entities[e].type != SKETCH_ENT_POINT && e != session->bridge_ent) {
          curves.append_non_duplicates(e);
        }
      }
      /* Again on the same two curves, or with nothing new picked: the next continuity. */
      const bool again = session->bridge_ent >= 0 && session->bridge_ent < sk->entities_num &&
                         (curves.is_empty() ||
                          (curves.size() == 2 && curves[0] == session->bridge_src[0] &&
                           curves[1] == session->bridge_src[1]));
      if (again) {
        const int level = (session->bridge_level + 1) % 5;
        if (session_bridge_remake(C, session, sk, level, level)) {
          static const char *notes[5] = {
              "过渡曲线 G0：两端只相接。再按 Alt+B 切换连续性，或点两端的小标签单独切",
              "过渡曲线 G1：两端相切。再按 Alt+B 切换到 G2，或点两端的小标签单独切",
              "过渡曲线 G2：两端曲率连续（五次）。再按 Alt+B 切换到 G3，或点两端的小标签单独切",
              "过渡曲线 G3：两端曲率变化也连续（七次）。再按 Alt+B 切换到 G4，或点两端的小标签单独切",
              "过渡曲线 G4：两端再高一阶也连续（九次）。再按 Alt+B 回到 G0，或点两端的小标签单独切"};
          if (!session->keep_status) {
            session_note(session, notes[level]);
          }
        }
        return true;
      }
      if (curves.size() != 2) {
        session_note(session, "过渡曲线：选两条曲线（Shift 加选），在它们相近的两端之间连一条");
        return true;
      }
      session->bridge_ent = -1;
      session->bridge_src[0] = curves[0];
      session->bridge_src[1] = curves[1];
      if (session_bridge_remake(C, session, sk, 1, 1) && !session->keep_status) {
        session_note(session, "过渡曲线 G1：两端相切。再按 Alt+B 切换到 G2，或点两端的小标签单独切");
      }
      return true;
    }
    default:
      return false;
  }
}

/**
 * Solve after adding dimension \a ci. One the sketch already holds becomes a reference dimension,
 *. \return True when it did.
 */
static bool session_dimension_settle(bContext *C, SketchSession *session, Sketch *sk, int ci)
{
  const int bad = SKETCH_CONS_REDUNDANT | SKETCH_CONS_CONFLICT;
  /* Which constraints were already off: the new one makes one of them off when it over-holds,
   * which of them depends on the solver's pivot order. */
  Vector<bool> was_bad(sk->constraints_num, false);
  for (int i = 0; i < sk->constraints_num; i++) {
    was_bad[i] = i != ci && (sk->constraints[i].flag & bad);
  }
  session_solve(C, session, sk, true);
  bool over = false;
  for (int i = 0; i < sk->constraints_num && i < int(was_bad.size()); i++) {
    over |= (sk->constraints[i].flag & bad) && !was_bad[i];
  }
  if (!over) {
    return false;
  }
  sk->constraints[ci].flag &= ~bad;
  sk->constraints[ci].flag |= SKETCH_CONS_REFERENCE;
  session_solve(C, session, sk, true);
  return true;
}

/** Pick dimension \a ci and open its value box. */
static void session_dimension_pick(SketchSession *session, Sketch *sk, int ci)
{
  session->active_cons = ci;
  session_num_reset(session);
  /* The angle between lines has a side; sizes and an arc's sweep do not. */
  const SketchConstraint &c = sk->constraints[ci];
  const bool line_angle = c.type == SKETCH_CONS_ANGLE &&
                          ELEM(sk->entities[c.entity_a].type, SKETCH_ENT_LINE, SKETCH_ENT_SPLINE);
  session->num.val_flag[0] = line_angle ? 0 : (NUM_NO_NEGATIVE | NUM_NO_ZERO);
  if (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE) {
    session_dim_edit_close(session);
  }
  else {
    session_dim_edit_open(session, ci);
  }
}

/**
 * D on two points: the distance between them, which way by where the cursor is: above
 * or below both, the horizontal distance; left or right of both, the vertical one; elsewhere,
 * aligned. Over-held, it is a reference dimension.
 */
static void session_dimension_points(bContext *C, SketchSession *session, Sketch *sk, int ea, int eb, const float xy[2])
{
  const int pa = sk->entities[ea].p0;
  const int pb = sk->entities[eb].p0;
  if (!session_idx_ok(sk, pa) || !session_idx_ok(sk, pb) || pa == pb) {
    session_note(session, "两点距离：选两个不同的点");
    return;
  }
  const float *a = sk->points[pa].co;
  const float *b = sk->points[pb].co;
  const bool beside_x = xy[0] < std::min(a[0], b[0]) || xy[0] > std::max(a[0], b[0]);
  const bool beside_y = xy[1] < std::min(a[1], b[1]) || xy[1] > std::max(a[1], b[1]);
  int flag = 0;
  float value = len_v2v2(a, b);
  const char *what = "两点距离";
  if (beside_y && !beside_x) {
    flag = SKETCH_CONS_ALONG_X;
    value = b[0] - a[0];
    what = "两点水平距离";
  }
  else if (beside_x && !beside_y) {
    flag = SKETCH_CONS_ALONG_Y;
    value = b[1] - a[1];
    what = "两点竖直距离";
  }
  const int ci = session_add_constraint(sk, SKETCH_CONS_DISTANCE, ea, eb, SKETCH_SUB_P0, SKETCH_SUB_P0, value, "dist");
  sk->constraints[ci].flag |= flag;
  session->dim_mode = SKETCH_DIM_LENGTH;
  const bool reference = session_dimension_settle(C, session, sk, ci);
  session_dimension_pick(session, sk, ci);
  if (!session->keep_status) {
    char note[160];
    SNPRINTF(note,
             reference ? "%s已经由别的约束定了，加成参考尺寸" : "已加上%s。打数字改它（光标在两点上下是水平、左右是竖直）",
             what);
    session_note(session, note);
  }
}

/** Sweep of arc \a arc now, counter-clockwise from its start to its end, in (0, 2 pi]. */
static float session_arc_sweep(const Sketch *sk, const SketchEntity &arc)
{
  const float *c = sk->points[arc.p0].co;
  const float *s = sk->points[arc.p1].co;
  const float *e = sk->points[arc.p2].co;
  const float ux = s[0] - c[0], uy = s[1] - c[1], vx = e[0] - c[0], vy = e[1] - c[1];
  float ang = std::atan2(ux * vy - uy * vx, ux * vx + uy * vy);
  if (ang <= 1.0e-7f) {
    ang += 2.0f * float(M_PI);
  }
  return ang;
}

/**
 * D again on arc \a arc: radius, then arc length, then sweep angle. Each
 * one takes the place of the dimension the last press added, so the arc is never over-held.
 */
static void session_dimension_arc_next(bContext *C, SketchSession *session, Sketch *sk, int arc)
{
  session_dim_edit_close(session);
  if (session->dim_cycle_added >= 0 && session->dim_cycle_added < sk->constraints_num) {
    session_delete_constraint(sk, session->dim_cycle_added);
  }
  session->dim_cycle_added = -1;
  session->dim_cycle = (session->dim_cycle + 1) % 3;
  if (session->dim_cycle == 0) {
    session->active_cons = -1;
    session->dim_mode = SKETCH_DIM_RADIUS;
    session_num_reset(session);
    session_solve(C, session, sk, true);
    session_note(session, "尺寸改回半径。再按 D：弧长，再按：圆心角");
    return;
  }
  const bool length = session->dim_cycle == 1;
  int ci = -1;
  for (int i = 0; i < sk->constraints_num && ci < 0; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.entity_a == arc &&
        (length ? (c.type == SKETCH_CONS_DISTANCE && c.entity_b == arc && c.sub_a == SKETCH_SUB_BODY) :
                  (c.type == SKETCH_CONS_ANGLE && c.entity_b < 0)))
    {
      ci = i;
    }
  }
  if (ci < 0) {
    const SketchEntity &e = sk->entities[arc];
    const float sweep = session_arc_sweep(sk, e);
    const float r = std::hypot(sk->points[e.p1].co[0] - sk->points[e.p0].co[0],
                               sk->points[e.p1].co[1] - sk->points[e.p0].co[1]);
    ci = length ? session_add_constraint(sk, SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_BODY, SKETCH_SUB_BODY,
                                         r * sweep, "arc_length") :
                  session_add_constraint(sk, SKETCH_CONS_ANGLE, arc, -1, 0, 0, sweep, "arc_angle");
    session->dim_cycle_added = ci;
  }
  bool reference = false;
  if (session->dim_cycle_added == ci) {
    reference = session_dimension_settle(C, session, sk, ci);
  }
  else {
    session_solve(C, session, sk, true);
  }
  session_dimension_pick(session, sk, ci);
  if (reference || (sk->constraints[ci].flag & SKETCH_CONS_REFERENCE)) {
    session_note(session, length ? "弧长：半径和圆心角已经定了，作参考尺寸。再按 D 换圆心角" :
                                   "圆心角：半径和弧长已经定了，作参考尺寸。再按 D 回到半径");
  }
  else {
    session_note(session, length ? "弧长：打数字改它（半径不变时圆心角跟着变）。再按 D 换圆心角" :
                                   "圆心角（度）：打数字改它。再按 D 回到半径");
  }
}

/** D on ellipse \a ell: its major semi-axis, then (D again) the minor one. */
static void session_dimension_ellipse(bContext *C, SketchSession *session, Sketch *sk, int ell)
{
  const int which = (session->dim_cycle_ent == ell) ? 1 - session->dim_cycle : 0;
  session->dim_cycle_ent = ell;
  session->dim_cycle = which;
  session->dim_cycle_added = -1;
  session_dim_edit_close(session);
  int tip_ent = -1;
  for (int i = 0; i < sk->constraints_num && tip_ent < 0; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type == SKETCH_CONS_ELLIPSE_AXIS && c.entity_a == ell && c.sub_a == which && c.entity_b >= 0) {
      tip_ent = c.entity_b;
    }
  }
  const int center = sk->entities[ell].p0;
  const int tip = (tip_ent >= 0) ? sk->entities[tip_ent].p0 : -1;
  int line = -1;
  for (int i = 0; i < sk->entities_num && tip >= 0 && line < 0; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_LINE && ((e.p0 == center && e.p1 == tip) || (e.p1 == center && e.p0 == tip))) {
      line = i;
    }
  }
  if (line < 0) {
    session_note(session, "这个椭圆没有轴线，量不了半轴");
    return;
  }
  int ci = -1;
  for (int i = 0; i < sk->constraints_num && ci < 0; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type == SKETCH_CONS_DISTANCE && c.entity_a == line && c.entity_b == line &&
        c.sub_a != SKETCH_SUB_BODY && c.sub_b != SKETCH_SUB_BODY)
    {
      ci = i;
    }
  }
  if (ci < 0) {
    const float *a = sk->points[center].co;
    const float *b = sk->points[tip].co;
    ci = session_add_constraint(sk, SKETCH_CONS_DISTANCE, line, line, SKETCH_SUB_P0, SKETCH_SUB_P1,
                                std::hypot(b[0] - a[0], b[1] - a[1]), which ? "ry" : "rx");
    session_dimension_settle(C, session, sk, ci);
  }
  session_dimension_pick(session, sk, ci);
  session_note(session, which ? "椭圆短半轴：打数字改它。再按 D 换长半轴" : "椭圆长半轴：打数字改它。再按 D 换短半轴");
}

/**
 * (Re)build the bridge curve between #SketchSession.bridge_src with level \a level_a at its start
 * and \a level_b at its end, in place of the last one. \return False when it could not be made.
 */
static bool session_bridge_remake(bContext *C, SketchSession *session, Sketch *sk, int level_a, int level_b)
{
  int a = session->bridge_src[0], b = session->bridge_src[1];
  if (session->bridge_ent >= 0 && session->bridge_ent < sk->entities_num) {
    const Vector<int> keep = {a, b};
    const Vector<int> gone = {session->bridge_ent};
    const Vector<int> now = session_delete_keeping(sk, gone, keep);
    session->bridge_ent = -1;
    if (now.size() != 2) {
      return false;
    }
    a = now[0];
    b = now[1];
  }
  if (a < 0 || b < 0 || a >= sk->entities_num || b >= sk->entities_num) {
    return false;
  }
  bool end_a = true, end_b = true;
  session_near_ends(sk, a, b, end_a, end_b);
  const float bulge_b = session->bridge_sym ? session->bridge_bulge[0] : session->bridge_bulge[1];
  const int made = session_bridge_curves(
      sk, a, end_a, b, end_b, level_a, level_b, session->bridge_bulge[0], bulge_b);
  if (made < 0) {
    session_note(session, "过渡曲线：两条曲线要各有一个自由端（闭合曲线没有端点）");
    return false;
  }
  session->bridge_ent = made;
  session->bridge_src[0] = a;
  session->bridge_src[1] = b;
  session->bridge_level = std::max(level_a, level_b);
  session->bridge_levels[0] = level_a;
  session->bridge_levels[1] = level_b;
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  session->active_line = made;
  return true;
}

/** Where the chip of end \a which of the bridge curve sits, in region pixels. */
static bool session_bridge_chip_px(ARegion *region, const SketchSession *session, const Sketch *sk, int which, float2 &r_px)
{
  if (region == nullptr || session->bridge_ent < 0 || session->bridge_ent >= sk->entities_num ||
      sk->entities[session->bridge_ent].type != SKETCH_ENT_SPLINE)
  {
    return false;
  }
  SketchCurve sc;
  if (!BKE_sketch_curve_build(sk, session->bridge_ent, sc)) {
    return false;
  }
  const double2 q = sc.eval(sc.at_frac(which == 0 ? 0.2 : 0.8));
  const double2 d = math::normalize(sc.tangent(sc.at_frac(which == 0 ? 0.2 : 0.8)));
  /* Off the curve to its left, so the chip does not cover it. */
  const double off = 0.06 * std::max(sc.length, 1.0e-6);
  const float xy[2] = {float(q.x - d.y * off), float(q.y + d.x * off)};
  float w[3], s[2];
  session_local_to_world(sk, xy[0], xy[1], 0.0f, w);
  if (ED_view3d_project_float_global(region, w, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
    return false;
  }
  r_px = float2(s[0], s[1]);
  return true;
}

/** The bridge chip at region pixel \a mval: 0, 1, or -1. */
static int session_bridge_chip_at(ARegion *region, const SketchSession *session, const Sketch *sk, const int mval[2])
{
  for (int which = 0; which < 2; which++) {
    float2 c;
    if (session_bridge_chip_px(region, session, sk, which, c) &&
        ED_view_chip_hit(c, ED_view_chip_level_text(session->bridge_levels[which]), float2(mval[0], mval[1])))
    {
      return which;
    }
  }
  return -1;
}

/** A click on bridge chip \a which: that end to its next level, Shift the one before. */
static void session_bridge_chip_click(bContext *C, SketchSession *session, Sketch *sk, int which, bool back)
{
  int levels[2] = {session->bridge_levels[0], session->bridge_levels[1]};
  levels[which] = (levels[which] + (back ? 4 : 1)) % 5;
  if (session_bridge_remake(C, session, sk, levels[0], levels[1])) {
    char note[128];
    SNPRINTF(note, "过渡曲线：起点 %s，终点 %s", ED_view_chip_level_text(levels[0]), ED_view_chip_level_text(levels[1]));
    session_note(session, note);
  }
}

static void session_draw_bridge_chips(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk)
{
  session_draw_bridge_handles(region, session, sk);
  float2 c[2];
  bool ok[2] = {false, false};
  for (int which = 0; which < 2; which++) {
    ok[which] = session_bridge_chip_px(region, session, sk, which, c[which]);
  }
  /* For tests: x, y in window pixels and the level of each end; a single -1 when there is none. */
  if (wmWindowManager *wm = CTX_wm_manager(C)) {
    IDProperty *props = wm->id.properties;
    const IDProperty *on = props ? IDP_GetPropertyFromGroup(props, "sketch_marks_report") : nullptr;
    if (on != nullptr && on->type == IDP_INT && IDP_int_get(on) != 0) {
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_bridge_chips")) {
        IDP_FreeFromGroup(props, old);
      }
      Vector<float> rows;
      for (int which = 0; which < 2; which++) {
        if (ok[which]) {
          rows.extend({float(region->winrct.xmin) + c[which].x, float(region->winrct.ymin) + c[which].y,
                       float(session->bridge_levels[which])});
        }
      }
      IDPropertyTemplate val{};
      val.array.len = std::max(int(rows.size()), 1);
      val.array.type = IDP_FLOAT;
      IDProperty *arr = IDP_New(IDP_ARRAY, &val, "sketch_bridge_chips");
      float *data = static_cast<float *>(IDP_array_voidp_get(arr));
      data[0] = -1.0f;
      std::copy(rows.begin(), rows.end(), data);
      IDP_AddToGroup(props, arr);
    }
  }
  if (!ok[0] && !ok[1]) {
    return;
  }
  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  for (int which = 0; which < 2; which++) {
    if (ok[which]) {
      const int level = session->bridge_levels[which];
      /* G4 has no color of its own: G3's. */
      ED_view_chip_draw(c[which],
                        ED_view_chip_level_text(level),
                        std::min(level, int(VIEW_CHIP_G3)),
                        true,
                        session->hover_bridge_chip == which,
                        false);
    }
  }
  GPU_matrix_pop_projection();
}

/** The dimension of type \a type on entity \a a alone (#SKETCH_CONS_ANGLE: also at end \a sub). */
static int session_find_own_dimension(const Sketch *sk, int type, int a, int b, int sub)
{
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type == type && c.entity_a == a && c.entity_b == b && (sub < 0 || c.sub_a == sub)) {
      return i;
    }
  }
  return -1;
}

/** D on a conic: its rho, from 0 to 1 (0.5 is a parabola). */
static void session_dimension_conic(bContext *C, SketchSession *session, Sketch *sk, int conic)
{
  session_dim_edit_close(session);
  int ci = session_find_own_dimension(sk, SKETCH_CONS_RATIO, conic, conic, -1);
  bool reference = false;
  if (ci < 0) {
    const float w = sk->entities[conic].radius;
    ci = session_add_constraint(sk, SKETCH_CONS_RATIO, conic, conic, 0, 0, w / (1.0f + w), "rho");
    reference = session_dimension_settle(C, session, sk, ci);
  }
  session_dimension_pick(session, sk, ci);
  session_note(session, reference ? "rho 已经定了，作参考尺寸" :
                                    "rho：打 0 到 1 之间的数改它（0.5 是抛物线，小于 0.5 是椭圆，大于是双曲线）");
}

/** D on a spline: the direction it runs at the end nearer the cursor, from the sketch X axis. */
static void session_dimension_spline_end(bContext *C, SketchSession *session, Sketch *sk, int spline, const float xy[2])
{
  session_dim_edit_close(session);
  SketchCurve sc;
  if (!BKE_sketch_curve_build(sk, spline, sc) || sc.closed()) {
    session_note(session, "闭合曲线没有端点，量不了切向角");
    return;
  }
  const double2 p(xy[0], xy[1]);
  const bool at_end = math::distance(p, sc.end()) < math::distance(p, sc.start());
  const int sub = at_end ? SKETCH_SUB_P1 : SKETCH_SUB_P0;
  int ci = session_find_own_dimension(sk, SKETCH_CONS_ANGLE, spline, -1, sub);
  bool reference = false;
  if (ci < 0) {
    const double2 d = sc.tangent(at_end ? sc.t1 : sc.t0);
    ci = session_add_constraint(sk, SKETCH_CONS_ANGLE, spline, -1, sub, 0, float(std::atan2(d.y, d.x)), "end_angle");
    reference = session_dimension_settle(C, session, sk, ci);
  }
  session_dimension_pick(session, sk, ci);
  session_note(session, reference ? "这一端的方向已经定了，作参考尺寸" :
                                    (at_end ? "终点切向角（度，从 X 轴量）：打数字改它。光标靠近起点再按 D 量起点" :
                                              "起点切向角（度，从 X 轴量）：打数字改它。光标靠近终点再按 D 量终点"));
}

/**
 * D with point entity \a pent picked and the cursor on ellipse, conic or spline \a curve: the
 * distance from the point to the curve along its perpendicular, signed so the point keeps its side.
 */
static void session_dimension_point_curve(bContext *C, SketchSession *session, Sketch *sk, int pent, int curve)
{
  SketchCurve sc;
  if (!BKE_sketch_curve_build(sk, curve, sc)) {
    return;
  }
  const float *co = sk->points[sk->entities[pent].p0].co;
  const double2 p(co[0], co[1]);
  double t = 0.0;
  const double dist = BKE_sketch_curve_closest(sc, p, false, &t);
  const double2 q = sc.eval(t), d = sc.tangent(t);
  const double side = (p.x - q.x) * d.y - (p.y - q.y) * d.x;
  const int ci = session_add_constraint(sk,
                                        SKETCH_CONS_DISTANCE,
                                        pent,
                                        curve,
                                        SKETCH_SUB_P0,
                                        SKETCH_SUB_BODY,
                                        float(side < 0.0 ? -dist : dist),
                                        "dist");
  session->dim_mode = SKETCH_DIM_LENGTH;
  const bool reference = session_dimension_settle(C, session, sk, ci);
  session_dimension_pick(session, sk, ci);
  if (!session->keep_status) {
    session_note(session, reference ? "点到曲线的距离已经定了，作参考尺寸" : "已加上点到曲线的距离（沿垂线量）。打数字改它");
  }
}

/** Pick every drawn curve that can still move, and say how many. */
static void session_select_free(bContext *C, SketchSession *session, Sketch *sk)
{
  session_solve(C, session, sk, true);
  session_forget_picks(session);
  int free_num = 0;
  for (int i = 0; i < sk->entities_num && i < int(session->entity_free.size()); i++) {
    const SketchEntity &e = sk->entities[i];
    if ((e.flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_DERIVED | SKETCH_ENT_CONSTRUCTION)) || !session->entity_free[i]) {
      continue;
    }
    session->sel.append(i);
    free_num++;
  }
  char note[192];
  if (free_num == 0) {
    STRNCPY(note, "完全约束：没有还能动的对象");
  }
  else {
    SNPRINTF(note, "已选中 %d 个还能动的对象，自由度 %d。给它们加尺寸或约束，直到变黑", free_num, session->info.dof);
  }
  session_note(session, note);
}

/**
 * Pick the next constraint that conflicts or says what others hold, so X deletes
 * it: one at a time, in order, from the one picked last.
 */
static void session_select_conflict(bContext *C, SketchSession *session, Sketch *sk)
{
  session_solve(C, session, sk, true);
  const int bad = SKETCH_CONS_CONFLICT | SKETCH_CONS_REDUNDANT;
  Vector<int> all;
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if ((c.flag & bad) && !(c.flag & (SKETCH_CONS_GENERATED | SKETCH_CONS_HIDDEN))) {
      all.append(i);
    }
  }
  const int last = session->conflict_cycle;
  session_forget_picks(session);
  if (all.is_empty()) {
    session->conflict_cycle = -1;
    session_note(session, "没有冲突或重复的约束");
    return;
  }
  int pick = all[0];
  for (const int i : all) {
    if (i > last) {
      pick = i;
      break;
    }
  }
  session->conflict_cycle = pick;
  /* Picked as a click on its mark picks it, with nothing else, so X deletes only it; drawn red and
   * shown even where marks are hidden. */
  session->active_cons = pick;
  session->blocked_cons = {pick};
  const SketchConstraint &c = sk->constraints[pick];
  char note[256];
  SNPRINTF(note,
           "%s（第 %d 个，共 %d 个%s）：已选中，X 删掉它，再执行一次看下一个",
           session_cons_name(c.type),
           int(all.first_index_of(pick)) + 1,
           int(all.size()),
           (c.flag & SKETCH_CONS_CONFLICT) ? "，冲突" : "，重复");
  session_note(session, note);
}

/** An endpoint of \a line is also an endpoint of some other curve. */
static bool session_line_end_shared(const Sketch *sk, int line)
{
  if (line < 0 || line >= sk->entities_num || sk->entities[line].type != SKETCH_ENT_LINE) {
    return true;
  }
  const SketchEntity &ln = sk->entities[line];
  auto shared = [&](int point) {
    if (!session_idx_ok(sk, point)) {
      return true;
    }
    if (session_point_on_other_curve(sk, point, line)) {
      return true;
    }
    if (sk->extra_pts == nullptr) {
      return false;
    }
    for (int i = 0; i < sk->entities_num; i++) {
      if (i == line) {
        continue;
      }
      const SketchEntity &e = sk->entities[i];
      if (e.type != SKETCH_ENT_SPLINE || e.p0 < 0 || e.p1 <= 0) {
        continue;
      }
      for (int k = 0; k < e.p1; k++) {
        const int at = e.p0 + k;
        if (at >= 0 && at < sk->extra_pts_num && sk->extra_pts[at] == point) {
          return true;
        }
      }
    }
    return false;
  };
  return shared(ln.p0) || shared(ln.p1);
}

/**
 * The picked line becomes the construction centerline of a center-to-center slot. Same tangency
 * and equal radii as drawing one. A typed number is the radius; otherwise the radius is only
 * geometry. A shared endpoint or a pattern member is left untouched.
 */
static void session_slot_from_line(bContext *C, SketchSession *session, Sketch *sk)
{
  int line = -1;
  for (const int e : session_picks(session, sk)) {
    if (e >= 0 && e < sk->entities_num && sk->entities[e].type == SKETCH_ENT_LINE &&
        (sk->entities[e].flag & SKETCH_ENT_REFERENCE) == 0)
    {
      line = e;
    }
  }
  if (line < 0 && session->active_line >= 0 && session->active_line < sk->entities_num &&
      sk->entities[session->active_line].type == SKETCH_ENT_LINE)
  {
    line = session->active_line;
  }
  if (line < 0) {
    session_note(session, "直线转槽：请先选中一条直线");
    return;
  }
  const Vector<SessionPatternRec> recs = session_patterns_get(sk);
  if (session_pattern_of(sk, recs, line) >= 0) {
    session_note(session, "直线转槽：这条线在阵列里（种子或副本），没有改");
    return;
  }
  if (session_line_end_shared(sk, line)) {
    session_note(session, "直线转槽：端点还连着别的曲线，没有改");
    return;
  }
  SketchEntity &axis = sk->entities[line];
  if (!session_idx_ok(sk, axis.p0) || !session_idx_ok(sk, axis.p1) || axis.p0 == axis.p1) {
    session_note(session, "直线转槽：这条线的两端不能重合");
    return;
  }
  const float a[2] = {sk->points[axis.p0].co[0], sk->points[axis.p0].co[1]};
  const float b[2] = {sk->points[axis.p1].co[0], sk->points[axis.p1].co[1]};
  float d[2] = {b[0] - a[0], b[1] - a[1]};
  const float distance = normalize_v2(d);
  if (distance < 1.0e-6f) {
    session_note(session, "直线转槽：这条线的两端不能重合");
    return;
  }
  float radius = 0.25f * distance;
  bool typed_radius = false;
  if (hasNumInput(&session->num)) {
    float value = 0.0f;
    applyNumInput(&session->num, &value);
    radius = std::fabs(value);
    typed_radius = true;
    session_num_reset(session);
  }
  if (radius < 1.0e-5f) {
    session_note(session, "直线转槽：半径要大于 0");
    return;
  }
  const float n[2] = {-d[1], d[0]};
  const float z = session_point_local_z(sk->points[axis.p0]);
  const bool as_3d = session->use_3d;
  axis.flag |= SKETCH_ENT_CONSTRUCTION;
  const int cap_a = axis.p0;
  const int cap_b = axis.p1;
  const int a1 = session_add_point(sk, a[0] + n[0] * radius, a[1] + n[1] * radius, 0, z, as_3d);
  const int b1 = session_add_point(sk, b[0] + n[0] * radius, b[1] + n[1] * radius, 0, z, as_3d);
  const int b2 = session_add_point(sk, b[0] - n[0] * radius, b[1] - n[1] * radius, 0, z, as_3d);
  const int a2 = session_add_point(sk, a[0] - n[0] * radius, a[1] - n[1] * radius, 0, z, as_3d);
  const int top = session_add_entity(sk, SKETCH_ENT_LINE, a1, b1, -1, 0.0f, 0.0f);
  const int bottom = session_add_entity(sk, SKETCH_ENT_LINE, b2, a2, -1, 0.0f, 0.0f);
  const int end_b = session_add_entity(sk, SKETCH_ENT_ARC, cap_b, b1, b2, radius, -3.14159265f);
  const int end_a = session_add_entity(sk, SKETCH_ENT_ARC, cap_a, a2, a1, radius, -3.14159265f);
  session_add_constraint(sk, SKETCH_CONS_TANGENT, top, end_b, 0, 0, 0.0f, nullptr);
  session_add_constraint(sk, SKETCH_CONS_TANGENT, top, end_a, 0, 0, 0.0f, nullptr);
  session_add_constraint(sk, SKETCH_CONS_EQUAL, end_a, end_b, 0, 0, 0.0f, nullptr);
  if (typed_radius) {
    char name[32];
    SNPRINTF(name, "radius%d", end_b);
    session_add_constraint(sk, SKETCH_CONS_DISTANCE, end_b, end_b, SKETCH_SUB_P0, SKETCH_SUB_P1, radius, name);
  }
  session->active_circle = end_b;
  session->active_line = top;
  session->prev_line = bottom;
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    session_note(session, "已把这条直线转成槽的中心线");
  }
}

static void session_guide_commit(SketchSession *session)
{
  float d[2] = {session->hover[0] - session->guide_o[0], session->hover[1] - session->guide_o[1]};
  if (normalize_v2(d) < 1.0e-8f) {
    session_note(session, "临时构造线：方向太短");
    return;
  }
  SketchGuide g;
  g.kind = SKETCH_GUIDE_USER;
  g.ent = -1;
  copy_v2_v2(g.o, session->guide_o);
  copy_v2_v2(g.d, d);
  session->user_guides.append(g);
  session->phase = 0;
  session_num_reset(session);
  session->live_fields = 0;
  char note[96];
  SNPRINTF(note, "已加临时构造线（%d 条）。Esc 或清除命令丢掉，不会进草图", int(session->user_guides.size()));
  session_note(session, note);
}

static void session_guide_clear(SketchSession *session)
{
  session->user_guides.clear();
  if (session->phase == SKETCH_PHASE_GUIDE) {
    session->phase = 0;
    session_num_reset(session);
    session->live_fields = 0;
  }
  session_note(session, "已清除临时构造线");
}

static void session_run_command(bContext *C, SketchSession *session, Sketch *sk, int cmd, const float xy[2], float tol)
{
  if (cmd == SKETCH_KM_SLOT_FROM_LINE) {
    session_slot_from_line(C, session, sk);
    return;
  }
  if (cmd == SKETCH_KM_GUIDE_CLEAR) {
    session_guide_clear(session);
    return;
  }
  if (cmd == SKETCH_KM_GUIDE_LINE) {
    const float *origin = session->hover_ok ? session->hover : xy;
    copy_v2_v2(session->guide_o, origin);
    session->phase = SKETCH_PHASE_GUIDE;
    session_num_reset(session);
    session->live_fields = 0;
    session_note(session, "临时构造线：移动光标定方向，或打角度后回车");
    return;
  }
  const int angle_step = cmd == SKETCH_KM_ANGLE_STEP_45 ? 45 :
                         cmd == SKETCH_KM_ANGLE_STEP_30 ? 30 :
                         cmd == SKETCH_KM_ANGLE_STEP_15 ? 15 :
                         cmd == SKETCH_KM_ANGLE_STEP_10 ? 10 :
                         cmd == SKETCH_KM_ANGLE_STEP_5  ? 5 :
                                                          0;
  if (angle_step != 0) {
    session_angle_step_set(C, session, angle_step);
    char note[128];
    SNPRINTF(note, "角度分档已设为 %d°，按住 Shift 使用 %d°", angle_step, std::max(angle_step / 3, 1));
    session_note(session, note);
    return;
  }
  if (cmd == SKETCH_KM_SELECT_FREE) {
    session_select_free(C, session, sk);
    return;
  }
  if (cmd == SKETCH_KM_SELECT_CONFLICT) {
    session_select_conflict(C, session, sk);
    return;
  }
  if (session_run_round4b(C, session, sk, cmd, xy, tol)) {
    return;
  }
  if (session_run_curve_edit(C, session, sk, cmd, xy, tol)) {
    return;
  }
  if (session_run_draw_mode(C, session, sk, cmd)) {
    return;
  }
  if (session_run_cv_edit(C, session, sk, cmd, xy, tol)) {
    return;
  }
  if (cmd >= SKETCH_KM_MIRROR && cmd <= SKETCH_KM_ARRAY_RECT) {
    session_run_pattern(C, session, sk, cmd, 0);
    return;
  }
  if (cmd == SKETCH_KM_SMOOTH) {
    session_run_smooth(C, session, sk);
    return;
  }
  if (session_run_relation(C, session, sk, cmd)) {
    return;
  }
  if (ELEM(cmd, SKETCH_KM_PATTERN_ADD, SKETCH_KM_PATTERN_DISSOLVE)) {
    session_run_pattern_edit(C, session, sk, cmd == SKETCH_KM_PATTERN_DISSOLVE);
    return;
  }
  if (ELEM(cmd,
           SKETCH_KM_PATTERN_ANGLE,
           SKETCH_KM_PATTERN_ROWS,
           SKETCH_KM_PATTERN_DIRECTION,
           SKETCH_KM_PATTERN_LENGTH))
  {
    session_run_pattern_angle(session, sk, cmd);
    return;
  }
  if (cmd == SKETCH_KM_PATTERN_BIDIRECTIONAL) {
    session_toggle_pattern_bidirectional(C, session, sk);
    return;
  }
  if (ELEM(cmd, SKETCH_KM_SHEET_REFS, SKETCH_KM_SHEET_SECTION)) {
    const bool section = cmd == SKETCH_KM_SHEET_SECTION;
    SheetRefCounts counts;
    if (!sketch_use_sheet_refs(C, session->ob, sk, section, counts)) {
      session_note(session, section ? "草图平面和看得见的 sheet 或网格不相交" :
                                      "看得见的 sheet 上没有选中的点、边或面（物体模式下 Alt+1/2/3 再点选）");
      return;
    }
    session_solve(C, session, sk, true);
    char note[256];
    sketch_sheet_refs_note(counts, section, note, sizeof(note));
    session_note(session, note);
    return;
  }
  if (cmd == SKETCH_KM_REFRESH_LINKS) {
    int lost = 0;
    const int moved = session_links_refresh(C, session->ob, sk, &lost);
    if (moved < 0) {
      session_note(session, "这张草图没有关联到模型的投影");
    }
    else {
      session_solve(C, session, sk, true);
      char note[256];
      SNPRINTF(note, lost > 0 ? "已按模型更新投影：%d 个点移动；%d 处模型引用丢失或拓扑变了，保持原样" : "已按模型更新投影：%d 个点移动", moved, lost);
      session_note(session, note);
    }
    return;
  }
  Sketch *mutable_sk = sk;
  auto constrain_pair = [&](int type) {
    if (session->active_line >= 0 && session->prev_line >= 0) {
      session_add_constraint(mutable_sk, type, session->prev_line, session->active_line, 0, 0, 0.0f, nullptr);
      session_solve(C, session, mutable_sk, true);
    }
  };
  if (ELEM(cmd, SKETCH_KM_HORIZONTAL, SKETCH_KM_VERTICAL)) {
    /* Two points picked: level with each other (H), or one above the other (V). */
    const Vector<int> picks = session_picks(session, sk);
    if (picks.size() == 2 && sk->entities[picks[0]].type == SKETCH_ENT_POINT &&
        sk->entities[picks[1]].type == SKETCH_ENT_POINT)
    {
      const bool h = cmd == SKETCH_KM_HORIZONTAL;
      session_add_constraint(sk, h ? SKETCH_CONS_HORIZONTAL : SKETCH_CONS_VERTICAL, picks[0], picks[1], 0, 0, 0.0f, nullptr);
      session_solve(C, session, sk, true);
      if (!session->keep_status) {
        session_note(session, h ? "已让两个点水平对齐" : "已让两个点竖直对齐");
      }
      return;
    }
  }
  if (cmd == SKETCH_KM_HORIZONTAL && session->active_line >= 0 &&
      sk->entities[session->active_line].type == SKETCH_ENT_LINE)
  {
    session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, session->active_line, -1, 0, 0, 0.0f, nullptr);
    session_solve(C, session, sk, true);
  }
  else if (cmd == SKETCH_KM_VERTICAL && session->active_line >= 0 &&
           sk->entities[session->active_line].type == SKETCH_ENT_LINE)
  {
    session_add_constraint(sk, SKETCH_CONS_VERTICAL, session->active_line, -1, 0, 0, 0.0f, nullptr);
    session_solve(C, session, sk, true);
  }
  else if (cmd == SKETCH_KM_PARALLEL) {
    constrain_pair(SKETCH_CONS_PARALLEL);
  }
  else if (cmd == SKETCH_KM_PERPENDICULAR) {
    constrain_pair(SKETCH_CONS_PERPENDICULAR);
  }
  else if (cmd == SKETCH_KM_EQUAL) {
    /* Two ellipses: the second one's sizes follow the first, its own dimensions become reference. */
    if (session->active_line >= 0 && session->prev_line >= 0 &&
        sk->entities[session->active_line].type == SKETCH_ENT_ELLIPSE &&
        sk->entities[session->prev_line].type == SKETCH_ENT_ELLIPSE)
    {
      session_ellipse_sizes_follow(sk, session->active_line);
    }
    constrain_pair(SKETCH_CONS_EQUAL);
  }
  else if (cmd == SKETCH_KM_RATIO && session->active_line >= 0 &&
           session->prev_line >= 0 && sk->entities[session->active_line].type == SKETCH_ENT_LINE &&
           sk->entities[session->prev_line].type == SKETCH_ENT_LINE)
  {
    const SketchEntity &ea = sk->entities[session->active_line];
    const SketchEntity &eb = sk->entities[session->prev_line];
    const float la = len_v2v2(sk->points[ea.p0].co, sk->points[ea.p1].co);
    const float lb = std::max(len_v2v2(sk->points[eb.p0].co, sk->points[eb.p1].co), 1.0e-6f);
    const float ratio = hasNumInput(&session->num) ? float(session->num.val[0]) : la / lb;
    if (ratio > 1.0e-5f) {
      session_add_constraint(sk, SKETCH_CONS_RATIO, session->active_line, session->prev_line, 0, 0, ratio, "ratio");
      session_solve(C, session, sk, true);
      if (!session->keep_status) {
        session_note(session, "已加上长度比例：当前线 / 上一条线");
      }
    }
  }
  else if (cmd == SKETCH_KM_TANGENT && session->active_line >= 0 && session->active_circle >= 0) {
    session_add_constraint(
        sk, SKETCH_CONS_TANGENT, session->active_line, session->active_circle, 0, 0, 0.0f, nullptr);
    session_solve(C, session, sk, true);
  }
  else if (cmd == SKETCH_KM_COINCIDENT) {
    const int other = session_nearest_curve(sk, xy, tol);
    const int self = session->active_line;
    if (self < 0 || other < 0 || self == other) {
      session_note(session, "重合：先选中一个点或一条边，再把光标放到另一条边上按 I");
    }
    else if (sk->entities[self].type == SKETCH_ENT_POINT) {
      session_add_constraint(sk, SKETCH_CONS_COINCIDENT, self, other, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
      session_solve(C, session, sk, true);
      if (!session->keep_status) {
        session_note(session, "已把这个点约束到那条边上");
      }
    }
    else {
      auto tip = [&](const SketchEntity &e, int *out) -> int {
        if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
          out[0] = e.p0;
          out[1] = e.p1;
          return 2;
        }
        if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p1) && session_idx_ok(sk, e.p2)) {
          out[0] = e.p1;
          out[1] = e.p2;
          return 2;
        }
        if (e.type == SKETCH_ENT_POINT && session_idx_ok(sk, e.p0)) {
          out[0] = e.p0;
          return 1;
        }
        return 0;
      };
      int as[2], bs[2];
      const int na = tip(sk->entities[self], as);
      const int nb = tip(sk->entities[other], bs);
      if (na == 0 || nb == 0) {
        session_note(session, "重合：这两条边没有可以重合的端点");
      }
      else {
        int pa = as[0];
        int pb = bs[0];
        float best = 1.0e30f;
        for (int i = 0; i < na; i++) {
          for (int j = 0; j < nb; j++) {
            const float d = len_v2v2(sk->points[as[i]].co, sk->points[bs[j]].co);
            if (d < best) {
              best = d;
              pa = as[i];
              pb = bs[j];
            }
          }
        }
        const int ea = session_add_entity(sk, SKETCH_ENT_POINT, pa, -1, -1, 0.0f, 0.0f);
        const int eb = session_add_entity(sk, SKETCH_ENT_POINT, pb, -1, -1, 0.0f, 0.0f);
        sk->entities[ea].flag |= SKETCH_ENT_CONSTRUCTION;
        sk->entities[eb].flag |= SKETCH_ENT_CONSTRUCTION;
        session_add_constraint(sk, SKETCH_CONS_COINCIDENT, ea, eb, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, nullptr);
        session_solve(C, session, sk, true);
        if (!session->keep_status) {
          session_note(session, "已把最近的两个端点重合");
        }
      }
    }
  }
  else if (cmd == SKETCH_KM_MIDPOINT) {
    const int curve = session_nearest_curve(sk, xy, tol * 2.0f);
    const bool arc_like = curve >= 0 && ELEM(sk->entities[curve].type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE) &&
                          sk->entities[curve].p1 >= 0 && sk->entities[curve].p2 >= 0;
    if (curve < 0 || (sk->entities[curve].type != SKETCH_ENT_LINE && !arc_like)) {
      session_note(session, "中点：把光标放到一条直线、圆弧或椭圆弧上再按 M");
    }
    else {
      int pent = -1;
      if (session->active_line >= 0 && sk->entities[session->active_line].type == SKETCH_ENT_POINT) {
        pent = session->active_line;
      }
      else {
        SketchCurve c;
        session_curve(sk, curve, c);
        const float2 m = session_f2(c.eval(c.at_frac(0.5)));
        const int zp = sk->entities[curve].type == SKETCH_ENT_LINE ? sk->entities[curve].p0 : sk->entities[curve].p1;
        const int mid = session_add_point(sk, m.x, m.y, 0, session_point_local_z(sk->points[zp]), session->use_3d);
        pent = session_add_entity(sk, SKETCH_ENT_POINT, mid, -1, -1, 0.0f, 0.0f);
        session->active_line = pent;
      }
      session_add_constraint(sk, SKETCH_CONS_MIDPOINT, pent, curve, SKETCH_SUB_P0, 0, 0.0f, nullptr);
      session_solve(C, session, sk, true);
      if (!session->keep_status) {
        session_note(session, arc_like ? "已把点约束到这段弧的中点" : "已把点约束到这条直线的中点");
      }
    }
  }
  else if (cmd == SKETCH_KM_CONSTRUCTION) {
    int ent = session->active_line;
    if (ent < 0) {
      ent = session_nearest_curve(sk, xy, tol);
    }
    if (ent < 0 || ent >= sk->entities_num) {
      session_note(session, "构造线：先选中一条边，再按 K 切换");
    }
    else {
      sk->entities[ent].flag ^= SKETCH_ENT_CONSTRUCTION;
      session_publish(C, session, sk);
      session_note(session,
                   (sk->entities[ent].flag & SKETCH_ENT_CONSTRUCTION) ? "这条边已改成构造线，不参与成面" :
                                                                       "这条边已改回普通草图线");
    }
  }
  else if (cmd == SKETCH_KM_DIMENSION) {
    /* What D measures comes from the picked set (Shift+click), then the last two clicks. */
    const Vector<int> picks = session_picks(session, sk);
    if (picks.size() == 2 && sk->entities[picks[0]].type == SKETCH_ENT_POINT &&
        sk->entities[picks[1]].type == SKETCH_ENT_POINT)
    {
      session_dimension_points(C, session, sk, picks[0], picks[1], xy);
      return;
    }
    if (session->sel.size() == 2 && picks.size() == 2 && sk->entities[picks[0]].type == SKETCH_ENT_LINE &&
        sk->entities[picks[1]].type == SKETCH_ENT_LINE)
    {
      session->prev_line = picks[0];
      session->active_line = picks[1];
    }
    int arc = -1;
    if (session_is_live_arc(sk, session->active_line)) {
      arc = session->active_line;
    }
    else if (session_is_live_arc(sk, session->active_circle)) {
      arc = session->active_circle;
    }
    int ell = -1;
    for (const int e : {session->active_line, session->active_circle}) {
      if (ell < 0 && e >= 0 && e < sk->entities_num && sk->entities[e].type == SKETCH_ENT_ELLIPSE) {
        ell = e;
      }
    }
    if (arc < 0 && session->sel.size() == 1 && session->sel[0] >= 0 && session->sel[0] < sk->entities_num &&
        sk->entities[session->sel[0]].type == SKETCH_ENT_ELLIPSE)
    {
      ell = session->sel[0];
    }
    /* A conic or a spline picked: its rho, or the direction at an end. */
    int free_curve = -1;
    for (const int e : {session->active_line, session->sel.size() == 1 ? session->sel[0] : -1}) {
      if (free_curve < 0 && e >= 0 && e < sk->entities_num &&
          ELEM(sk->entities[e].type, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE))
      {
        free_curve = e;
      }
    }
    if (ell >= 0 && arc < 0) {
      session_dimension_ellipse(C, session, sk, ell);
    }
    else if (arc < 0 && free_curve >= 0) {
      if (sk->entities[free_curve].type == SKETCH_ENT_CONIC) {
        session_dimension_conic(C, session, sk, free_curve);
      }
      else {
        session_dimension_spline_end(C, session, sk, free_curve, xy);
      }
    }
    else if (arc >= 0 && sk->entities[arc].p1 >= 0 && session->dim_cycle_ent == arc) {
      session_dimension_arc_next(C, session, sk, arc);
    }
    else if (arc >= 0) {
      session->dim_cycle_ent = (sk->entities[arc].p1 >= 0) ? arc : -1;
      session->dim_cycle = 0;
      session->dim_cycle_added = -1;
      session->active_circle = arc;
      session->active_line = arc;
      if (sk->entities[arc].p1 >= 0) {
        session->dim_mode = SKETCH_DIM_RADIUS;
        if (session_radius_datum_is_end(sk, arc, session->radius_anchor)) {
          session_note(session, "半径按选中的交点重算。这个点不动，圆心沿半径线移动，其余交点再落到切割线上。再按 D 换弧长");
        }
        else {
          session_note(session, "半径按裁剪前的圆心重画。交点沿切割线滑动，同一圆上的其他弧一起变。再按 D 换弧长");
        }
      }
      else {
        session->dim_mode = SKETCH_DIM_DIAMETER;
        session_note(session, "尺寸改为直径。输入的数字会写成半径的两倍");
      }
    }
    else if (session->active_line >= 0 && sk->entities[session->active_line].type == SKETCH_ENT_POINT) {
      const int curve = session_nearest_curve(sk, xy, tol * 2.0f);
      if (curve >= 0 && sk->entities[curve].type == SKETCH_ENT_ARC) {
        /* To the rim of a circle or arc, along the line through its center; signed, so a point
         * inside stays inside. */
        const SketchEntity &ce = sk->entities[curve];
        const float *p = sk->points[sk->entities[session->active_line].p0].co;
        const float *c = sk->points[ce.p0].co;
        const float dist = std::hypot(p[0] - c[0], p[1] - c[1]) - ce.radius;
        const int ci = session_add_constraint(
            sk, SKETCH_CONS_DISTANCE, session->active_line, curve, SKETCH_SUB_P0, SKETCH_SUB_BODY, dist, "dist");
        session->dim_mode = SKETCH_DIM_LENGTH;
        const bool reference = session_dimension_settle(C, session, sk, ci);
        session_dimension_pick(session, sk, ci);
        if (!session->keep_status) {
          session_note(session, reference ? "点到圆周的距离已经定了，作参考尺寸" : "已加上点到圆周的距离。打数字改它");
        }
      }
      else if (curve >= 0 && ELEM(sk->entities[curve].type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC, SKETCH_ENT_SPLINE)) {
        session_dimension_point_curve(C, session, sk, session->active_line, curve);
      }
      else if (curve < 0 || sk->entities[curve].type != SKETCH_ENT_LINE) {
        session_note(session, "点到线的距离：把光标放到直线、圆、椭圆或曲线上再按 D");
      }
      else {
        const int pt = sk->entities[session->active_line].p0;
        const SketchEntity &ln = sk->entities[curve];
        const float *a = sk->points[ln.p0].co;
        const float *b = sk->points[ln.p1].co;
        const float abx = b[0] - a[0];
        const float aby = b[1] - a[1];
        const float lab = std::max(std::hypot(abx, aby), 1.0e-6f);
        const float dist = std::fabs((sk->points[pt].co[0] - a[0]) * aby - (sk->points[pt].co[1] - a[1]) * abx) / lab;
        session_add_constraint(
            sk, SKETCH_CONS_DISTANCE, session->active_line, curve, SKETCH_SUB_P0, SKETCH_SUB_BODY, dist, "dist");
        session->dim_mode = SKETCH_DIM_LENGTH;
        session_solve(C, session, sk, true);
        if (!session->keep_status) {
          session_note(session, "已加上点到直线的距离。再输入数字可以改这个距离");
        }
      }
    }
    else if (session->active_line >= 0 && session->prev_line >= 0 &&
             session->prev_line < sk->entities_num && session->prev_line != session->active_line &&
             sk->entities[session->active_line].type == SKETCH_ENT_LINE &&
             sk->entities[session->prev_line].type == SKETCH_ENT_LINE &&
             session_lines_parallel_now(sk, session->prev_line, session->active_line))
    {
 /* Two parallel lines: the distance between them. */
      const int a = session->active_line;
      const int b = session->prev_line;
      const SketchEntity &lb = sk->entities[b];
      const float *o = sk->points[lb.p0].co;
      const float dx = sk->points[lb.p1].co[0] - o[0];
      const float dy = sk->points[lb.p1].co[1] - o[1];
      const float *p = sk->points[sk->entities[a].p0].co;
      const float dist = (dx * (p[1] - o[1]) - dy * (p[0] - o[0])) / std::max(std::hypot(dx, dy), 1.0e-8f);
      if (!session_lines_held_parallel(sk, a, b)) {
        session_add_constraint(sk, SKETCH_CONS_PARALLEL, a, b, 0, 0, 0.0f, nullptr);
      }
      const int ci = session_add_constraint(
          sk, SKETCH_CONS_DISTANCE, a, b, SKETCH_SUB_BODY, SKETCH_SUB_BODY, dist, "gap");
      session->active_cons = ci;
      session->num.val_flag[0] = NUM_NO_NEGATIVE | NUM_NO_ZERO;
      session_solve(C, session, sk, true);
      if (!session->keep_status) {
        session_note(session, "已加上两条平行线之间的距离。接着打数字可以改它");
      }
    }
    else if (session->active_line >= 0 && sk->entities[session->active_line].type == SKETCH_ENT_LINE) {
      /* Pressed again with a second line picked: the angle between the two. */
      /* The same line picked twice (it was the active one after it was drawn) is one line. */
      const bool two = session->prev_line >= 0 && session->prev_line < sk->entities_num &&
                       session->prev_line != session->active_line &&
                       sk->entities[session->prev_line].type == SKETCH_ENT_LINE;
      const bool again = session->dim_line_cycle == session->active_line;
      session->dim_line_cycle = session->active_line;
      /* D cycles: one line goes length, angle to the X axis; two lines go angle, length. */
      if (two) {
        session->dim_mode = (session->dim_mode == SKETCH_DIM_LENGTH) ? SKETCH_DIM_ANGLE : SKETCH_DIM_LENGTH;
      }
      else {
        session->dim_mode = (again && session->dim_mode == SKETCH_DIM_LENGTH) ? SKETCH_DIM_ANGLE_X :
                                                                                SKETCH_DIM_LENGTH;
      }
      const bool angle = ELEM(session->dim_mode, SKETCH_DIM_ANGLE, SKETCH_DIM_ANGLE_X);
      if (two && session->dim_mode == SKETCH_DIM_ANGLE) {
        const int sector_flags = session_angle_sector_flags(
            sk, session->prev_line, session->active_line, xy);
        session->dim_angle_entity_a = sector_flags >= 0 ? session->prev_line : -1;
        session->dim_angle_entity_b = sector_flags >= 0 ? session->active_line : -1;
        session->dim_angle_sector_flags = std::max(sector_flags, 0);
      }
      else {
        session->dim_angle_entity_a = -1;
        session->dim_angle_entity_b = -1;
        session->dim_angle_sector_flags = 0;
      }
      session->num.val_flag[0] = angle ? 0 : NUM_NO_ZERO;
      session_note(session,
                   session->dim_mode == SKETCH_DIM_ANGLE   ? "尺寸改为上一条线到这条线的角度（度）。再按一次 D 回到长度" :
                   session->dim_mode == SKETCH_DIM_ANGLE_X ? "尺寸改为这条线对 X 轴的角度（度，逆时针为正）。再按一次 D 回到长度" :
                                                             "尺寸改为这条线的长度。正数沿当前方向，负数反向，水平或垂直保持不变。再按一次 D 是对 X 轴的角度");
    }
    else {
      session_note(session, "尺寸：先选中线、圆或点");
    }
  }
}

/**
 * End the spline stroke: a curve through #SketchSession.spline_pts, or with them as its control
 * points. \return False when there are too few points; the stroke is then left open.
 *
 * Through points: a cubic with uniform knots has one control point more than the points at each
 * end. Its ends are the first and last clicked points, its second and second-to-last controls are
 * tangent handles (shown with a construction line from the end), and each inner clicked point
 * lies on the curve at its knot. The handles are what stays free,: drag them or
 * constrain the handle lines to set the end tangents.
 */
static bool session_finish_spline(bContext *C, SketchSession *session, Sketch *sk, bool closed = false)
{
  Vector<int> fit;
  for (const int p : session->spline_pts) {
    if (session_idx_ok(sk, p) && (fit.is_empty() || p != fit.last())) {
      fit.append(p);
    }
  }
  if (session->reenter_ent >= 0) {
    /* Going on from an end of a curve (35.1). */
    return session_cv_reenter_finish(C, session, sk, fit, closed);
  }
  if (closed && fit.size() > 1 && fit.last() == fit.first()) {
    fit.pop_last();
  }
  closed = closed && fit.size() >= 3;
  const int n = int(fit.size());
  const bool control = session->shape == SKETCH_SHAPE_CENTER_OR_2POINT;
  if (n < 2 || (control || closed ? n : n + 2) > 64) {
    session_note(session, n < 2 ? "曲线至少要两个点" : "曲线的点太多（最多 62 个）");
    return false;
  }
  const float z = session_point_local_z(sk->points[fit[0]]);
  SessionDrawGeom draw;
  if (session_draw_geom(C, session, sk, draw)) {
    /* A drawing mode: the points and their images make one curve (33). Back at the first point
     * only ends it; the mode says whether the curve closes. */
    bool too_many = false;
    const int made = session_draw_build(sk, draw, fit, !control, session->last_tol, &too_many);
    if (made < 0) {
      session_note(session, too_many ? "曲线的点太多（连同对称、重复或旋转出来的点最多 62 个）" : "曲线至少要两个点");
      return false;
    }
    session->active_line = made;
    session->spline_pts.clear();
    session->phase = 0;
    session->anchor = -1;
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      char note[160];
      SNPRINTF(note,
               "已按%s画出%s。拖任何一个点，对应的点一起动",
               session_draw_mode_name(draw.mode),
               control ? "控制点曲线" : "通过点曲线");
      session_note(session, note);
    }
    return true;
  }
  if (control) {
    session->active_line = session_push_spline(sk, fit.data(), n, std::min(4, n));
    if (closed) {
      sk->entities[session->active_line].flag |= SKETCH_ENT_CYCLIC;
    }
  }
  else {
    session->active_line = session_build_fit(sk, fit, closed, -1, -1, z, session->use_3d);
  }
  session->spline_pts.clear();
  session->phase = 0;
  session->anchor = -1;
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    session_note(session,
                 session->shape == SKETCH_SHAPE_CENTER_OR_2POINT ?
                     "已画出控制点曲线。拖控制点改形状" :
                     "已画出通过点曲线。拖两端的手柄改端点切线，选曲线和相接的线按 Alt+T 光滑");
  }
  return true;
}

/** Enter or a right click in the spline tool. \return True when the curve was made. */
static bool session_end_spline_stroke(bContext *C, SketchSession *session)
{
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return false;
  }
  const bool made = session_finish_spline(C, session, sk);
  BKE_sketch_free(sk);
  if (made) {
    /* A finished curve is one step for undo. */
    session->step_done = true;
  }
  return made;
}

/** Drag the point #SketchSession.anchor of the select tool to \a xy and solve the rest. */
static void session_drag_point(bContext *C, SketchSession *session, Sketch *sk, const float xy[2])
{
  if (session->anchor < 0 || session->anchor >= sk->points_num) {
    return;
  }
  const int saved = sk->points[session->anchor].flag;
 /* An axis end of an ellipse turns and sizes the ellipse about its center first; the center goes along only when that cannot work. */
  int center = -1;
  for (int c = 0; c < sk->constraints_num && center < 0; c++) {
    const SketchConstraint &con = sk->constraints[c];
    if (con.type == SKETCH_CONS_ELLIPSE_AXIS && con.entity_b >= 0 && con.entity_b < sk->entities_num &&
        sk->entities[con.entity_b].p0 == session->anchor && session_idx_ok(sk, sk->entities[con.entity_a].p0) &&
        !session_point_held(sk->points[sk->entities[con.entity_a].p0]))
    {
      center = sk->entities[con.entity_a].p0;
    }
  }
  const Array<int> pts = {session->anchor};
  if (session_point_held(sk->points[session->anchor])) {
    session_note_holders(session, sk, pts);
    return;
  }
  const float2 frame = float2(sk->points[session->anchor].co);
  /* Exactly at the cursor when the rest can follow. */
  auto exact = [&]() {
    sk->points[session->anchor].co[0] = xy[0];
    sk->points[session->anchor].co[1] = xy[1];
    sk->points[session->anchor].flag |= SKETCH_POINT_FIXED;
    const bool done = session_solve_held(C, session, sk);
    sk->points[session->anchor].flag = saved;
    return done;
  };
  bool ok = false;
  if (center >= 0) {
    const int center_flag = sk->points[center].flag;
    sk->points[center].flag |= SKETCH_POINT_FIXED;
    ok = exact();
    sk->points[center].flag = center_flag;
  }
  if (!ok) {
    ok = exact();
  }
  if (!ok) {
    /* Out of reach (the end of a line of fixed length whose other end is fixed): the point is a
     * soft target at the cursor and ends as near as the constraints let it, the line swinging
 * toward the cursor. An ellipse keeps its center softly. */
    Vector<double> weights(sk->points_num, 1.0);
    weights[session->anchor] = SESSION_DRAG_WEIGHT;
    if (center >= 0) {
      weights[center] = SESSION_DRAG_WEIGHT;
    }
    sk->points[session->anchor].co[0] = xy[0];
    sk->points[session->anchor].co[1] = xy[1];
    ok = session_solve_held(C, session, sk, weights);
    if (ok && len_v2v2(sk->points[session->anchor].co, frame) < 1.0e-6f) {
      ok = false;
    }
  }
  if (!ok) {
    session_note_holders(session, sk, pts);
  }
  sk->points[session->anchor].flag = saved;
  BKE_sketch_write_id(static_cast<ID *>(session->ob->data), sk);
}

/** True when \a ent's geometry already contains \a point, so binding the snap would use it twice. */
static bool session_snap_entity_uses_point(const Sketch *sk, int ent, int point)
{
  if (ent < 0 || ent >= sk->entities_num || !session_idx_ok(sk, point)) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_SPLINE && sk->extra_pts != nullptr && e.p0 >= 0) {
    for (int k = 0; k < e.p1; k++) {
      const int at = e.p0 + k;
      if (at >= 0 && at < sk->extra_pts_num && sk->extra_pts[at] == point) {
        return true;
      }
    }
    return false;
  }
  return e.p0 == point || e.p1 == point || e.p2 == point;
}

static bool session_point_entities_coincident(const Sketch *sk, int a, int b)
{
  if (a == b) {
    return true;
  }
  auto is_pt = [&](int ent, int p) {
    return ent >= 0 && ent < sk->entities_num && sk->entities[ent].type == SKETCH_ENT_POINT &&
           sk->entities[ent].p0 == p;
  };
  for (int i = 0; i < sk->constraints_num; i++) {
    const SketchConstraint &c = sk->constraints[i];
    if (c.type != SKETCH_CONS_COINCIDENT) {
      continue;
    }
    if ((is_pt(c.entity_a, a) && is_pt(c.entity_b, b)) || (is_pt(c.entity_a, b) && is_pt(c.entity_b, a))) {
      return true;
    }
  }
  return false;
}

/** The snap would add a constraint this point already has. */
static bool session_drag_snap_exists(const Sketch *sk, const SketchSession *session, int point)
{
  const int ent = session->snap_ent;
  const int kind = session->snap_kind;
  if (kind == SKETCH_SNAP_END && ent >= 0 && ent < sk->entities_num) {
    const SketchEntity &e = sk->entities[ent];
    int tip = -1;
    float best = 1.0e30f;
    auto consider = [&](int p) {
      if (!session_idx_ok(sk, p)) {
        return;
      }
      const float d = len_v2v2(sk->points[p].co, sk->points[point].co);
      if (d < best) {
        best = d;
        tip = p;
      }
    };
    if (ELEM(e.type, SKETCH_ENT_LINE, SKETCH_ENT_ARC)) {
      for (const int p : {e.p0, e.p1, e.p2}) {
        consider(p);
      }
    }
    return tip >= 0 && session_point_entities_coincident(sk, point, tip);
  }
  if (kind == SKETCH_SNAP_MID && ent >= 0 && ent < sk->entities_num) {
    for (int i = 0; i < sk->constraints_num; i++) {
      const SketchConstraint &c = sk->constraints[i];
      if (c.type == SKETCH_CONS_MIDPOINT && c.entity_b == ent && c.entity_a >= 0 &&
          c.entity_a < sk->entities_num && sk->entities[c.entity_a].type == SKETCH_ENT_POINT &&
          sk->entities[c.entity_a].p0 == point)
      {
        return true;
      }
    }
  }
  if (ELEM(kind, SKETCH_SNAP_ON, SKETCH_SNAP_ISECT, SKETCH_SNAP_VISECT, SKETCH_SNAP_PERP) && ent >= 0) {
    for (int i = 0; i < sk->constraints_num; i++) {
      const SketchConstraint &c = sk->constraints[i];
      if (c.type != SKETCH_CONS_COINCIDENT || c.sub_b != SKETCH_SUB_BODY) {
        continue;
      }
      const bool on = (c.entity_b == ent && c.entity_a >= 0 && c.entity_a < sk->entities_num &&
                       sk->entities[c.entity_a].type == SKETCH_ENT_POINT &&
                       sk->entities[c.entity_a].p0 == point);
      if (on) {
        return true;
      }
    }
  }
  return false;
}

/**
 * Select-tool drag release: bind the existing point the way a new point is bound. A snap that
 * already uses the point, or a constraint that is already there, is skipped. If the solve cannot
 * keep the point on the snap, the new constraints are removed and the point stays where the
 * solver allows. Ctrl writes nothing. The soft drag of a fixed-length line is unchanged.
 */
static void session_drag_release_bind(bContext *C, SketchSession *session, Sketch *sk)
{
  if (session->snap_held_off || !session_snap_enabled(session)) {
    return;
  }
  if (!session_idx_ok(sk, session->anchor)) {
    return;
  }
  if (ELEM(session->snap_kind, SKETCH_SNAP_NONE, SKETCH_SNAP_GRID)) {
    return;
  }
  const int point = session->anchor;
  const int before = sk->constraints_num;
  const bool skip = session_snap_entity_uses_point(sk, session->snap_ent, point) ||
                    session_snap_entity_uses_point(sk, session->snap_ent_b, point) ||
                    session_drag_snap_exists(sk, session, point);
  if (!skip) {
    session_bind_snap(sk, session, point);
  }
  session_bind_tracking(sk, session, point);
  session_drop_redundant_inferred(sk, before);
  if (sk->constraints_num == before) {
    return;
  }
  const float target[2] = {session->hover[0], session->hover[1]};
  session_solve(C, session, sk, true);
  bool bad = false;
  for (int i = before; i < sk->constraints_num; i++) {
    if (sk->constraints[i].flag & SKETCH_CONS_CONFLICT) {
      bad = true;
    }
  }
  const float tol_on = std::max(1.0e-4f, session->last_tol * 0.2f);
  if (len_v2v2(sk->points[point].co, target) > tol_on) {
    bad = true;
  }
  if (bad) {
    session_truncate_constraints(sk, before);
    session->keep_status = false;
    session_solve(C, session, sk, true);
  }
}

#include "editcurve_sketch_xform.inc"

static wmOperatorStatus sketch_edit_modal_impl(bContext *C, wmOperator *op, const wmEvent *event)
{
  SketchSession *session = static_cast<SketchSession *>(op->customdata);
  if (session != nullptr) {
    session->cursor_mval[0] = event->mval[0];
    session->cursor_mval[1] = event->mval[1];
  }
  if (session == nullptr || !session_object_alive(C, session->ob)) {
    session_exit(C, op, false);
    return OPERATOR_CANCELLED;
  }
  if (event->type == MOUSEMOVE) {
    session->imprint_idle_at = BLI_time_now_seconds();
    if (session->imprint_chip_on) {
      Sketch *chip_sk = session_sketch(session->ob);
      float2 px;
      if (chip_sk != nullptr && session_imprint_chip_place(session, chip_sk, px)) {
        session->imprint_chip_px[0] = px.x;
        session->imprint_chip_px[1] = px.y;
        session->hover_imprint_chip = ED_view_chip_hit(
            px, session_imprint_chip_text(), float2(float(event->mval[0]), float(event->mval[1])));
      }
      else {
        session->hover_imprint_chip = false;
      }
      BKE_sketch_free(chip_sk);
    }
  }
  if (event->type == TIMER && session->imprint_timer != nullptr &&
      event->customdata == session->imprint_timer)
  {
    Sketch *chip_sk = session_sketch(session->ob);
    session_imprint_chip_tick(C, session, chip_sk);
    BKE_sketch_free(chip_sk);
    return OPERATOR_RUNNING_MODAL;
  }
  /* Menus, headers, the toolbar, the sidebar and other areas keep working while sketching: only
   * what happens over the view itself belongs to the sketch. The modal handler sits on the
   * window, so the context region is always the sketch's own and cannot tell. */
  if (!session_event_in_view(C, session, event)) {
    if (event->type == MOUSEMOVE && session->hover_ok) {
      session->hover_ok = false;
      session->hover_ent = -1;
      session->hover_cons = -1;
      session_snap_clear(session);
      ED_region_tag_redraw(session->region);
    }
    return OPERATOR_PASS_THROUGH;
  }
  if (session->show_comb && ELEM(event->type, WHEELUPMOUSE, WHEELDOWNMOUSE) &&
      (event->modifier & (KM_CTRL | KM_ALT | KM_OSKEY)) == 0)
  {
    const float factor = event->type == WHEELUPMOUSE ? 1.2f : 1.0f / 1.2f;
    if (event->modifier & KM_SHIFT) {
      session->comb_density = std::clamp(session->comb_density * factor, 0.125f, 8.0f);
    }
    else {
      session->comb_scale = std::clamp(session->comb_scale * factor, 0.05f, 20.0f);
    }
    char note[128];
    SNPRINTF(note, "曲率梳：长度 %.3g 倍，密度 %.3g 倍", session->comb_scale, session->comb_density);
    session_note(session, note);
    session_show_status(C, session);
    session->keep_status = false;
    ED_region_tag_redraw(session->region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (session_event_passes(session, event)) {
    return OPERATOR_PASS_THROUGH;
  }
  int cmd = (event->type == EVT_MODAL_MAP) ? event->val : 0;
  const short input_value = (event->type == EVT_MODAL_MAP) ? event->prev_val : event->val;
  if (session->expression_mode && session_expression_edit_event(session, event)) {
    session_status(C, session);
    ED_region_tag_redraw(session->region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (session->expression_mode && input_value == KM_RELEASE) {
    return OPERATOR_RUNNING_MODAL;
  }
  if (!session->expression_mode && input_value == KM_PRESS) {
    Sketch *coord_sk = session_sketch(session->ob);
    const bool coord_handled = session_coord_input_event(session, coord_sk, event);
    BKE_sketch_free(coord_sk);
    if (coord_handled) {
      session_status(C, session);
      ED_region_tag_redraw(session->region);
      return OPERATOR_RUNNING_MODAL;
    }
  }
  if (session->expression_mode && !ELEM(cmd, SKETCH_KM_CONFIRM, SKETCH_KM_CANCEL) &&
      event->type != EVT_RETKEY && event->type != EVT_ESCKEY && event->type != MOUSEMOVE)
  {
    return OPERATOR_RUNNING_MODAL;
  }
  if (!session->expression_mode && session->edit_cons >= 0 && input_value == KM_PRESS &&
      event->utf8_buf[0] != '\0' && static_cast<unsigned char>(event->utf8_buf[0]) < 0x80)
  {
    Sketch *expression_sk = session_sketch(session->ob);
    const bool started = session_expression_start(C, session, expression_sk, event->utf8_buf[0]);
    BKE_sketch_free(expression_sk);
    if (started) {
      session_status(C, session);
      ED_region_tag_redraw(session->region);
      return OPERATOR_RUNNING_MODAL;
    }
    /* Text in an open dimension box belongs to that field, even when its key is also a modal
     * shortcut (D, X, and the like). Remaining letters can still be unit suffixes. */
    if ((event->modifier & (KM_CTRL | KM_ALT | KM_OSKEY)) == 0) {
      cmd = 0;
    }
  }
  if (ELEM(cmd, SKETCH_KM_ROTATE, SKETCH_KM_SCALE) && session->phase != SKETCH_PHASE_XFORM) {
    /* Nothing to turn or scale: R and S pick the rectangle and select tools. */
    Sketch *probe = session_sketch(session->ob);
    if (!session_xform_can_start(session, probe)) {
      cmd = SKETCH_KM_TOOL + ((cmd == SKETCH_KM_ROTATE) ? SKETCH_TOOL_RECT : SKETCH_TOOL_SELECT);
    }
    BKE_sketch_free(probe);
  }
  /* A handle of the blend just made is smaller than the turn and move gizmo of the selection and
   * sits inside it: the handle takes the press (38.5). */
  if (cmd == 0 && event->type == LEFTMOUSE && event->val == KM_PRESS && session->phase == 0 &&
      session->bridge_ent >= 0 && session->region != nullptr)
  {
    Sketch *probe = session_sketch(session->ob);
    const int which = (probe != nullptr) ?
                          session_bridge_handle_at(session->region, session, probe, event->mval) :
                          -1;
    if (which >= 0) {
      session_bridge_handle_press(session, probe, which);
    }
    BKE_sketch_free(probe);
    if (which >= 0) {
      session_show_status(C, session);
      session->keep_status = false;
      ED_region_tag_redraw(session->region);
      return OPERATOR_RUNNING_MODAL;
    }
  }
  if (session_xform_modal(C, session, event, cmd)) {
    if (event->type != MOUSEMOVE || session->phase == SKETCH_PHASE_XFORM) {
      session_show_status(C, session);
    }
    session->keep_status = session->phase == SKETCH_PHASE_XFORM;
    ED_region_tag_redraw(session->region);
    return OPERATOR_RUNNING_MODAL;
  }
  /* Ctrl+3 toggles 3D points. A bare 3 is always a digit: it starts or continues a number. */
  if (cmd == 0 && event->val == KM_PRESS && event->type == EVT_THREEKEY &&
      (event->modifier & (KM_CTRL | KM_ALT | KM_SHIFT | KM_OSKEY)) == KM_CTRL)
  {
    session->use_3d = !session->use_3d;
    session_note(session, session->use_3d ? "三维点：开" : "三维点：关");
    session_show_status(C, session);
    session->keep_status = false;
    ED_region_tag_redraw(session->region);
    return OPERATOR_RUNNING_MODAL;
  }
  if (cmd == 0 && event->val == KM_PRESS && !hasNumInput(&session->num)) {
    /* A new number: a negative length turns the line against the way it runs now. */
    session->len_dir_line = -1;
  }
  if (cmd == 0 && event->val == KM_PRESS && handleNumInput(C, &session->num, event)) {
    if (session->phase == SKETCH_PHASE_PLANE) {
      /* The number belongs to the plane command, not to a selected line's length. */
      session_plane_edit_on_number(C, session);
    }
    else if (session->weight_edit >= 0 && session->phase == 0) {
      /* The weight of the control point the weight command picked (35.4), whatever else the
       * picked point would take a number for. */
      float value = session->num.val[0];
      if (applyNumInput(&session->num, &value) && hasNumInput(&session->num)) {
        Sketch *sk = session_sketch(session->ob);
        if (sk != nullptr) {
          session_weight_take_number(C, session, sk, value);
          BKE_sketch_free(sk);
        }
      }
    }
    else if (session->live_fields > 0) {
      session_live_refresh(session);
    }
    else if (session->phase == 0 && session->tool == SKETCH_TOOL_POLYGON) {
      float value = session->num.val[0];
      if (applyNumInput(&session->num, &value) && hasNumInput(&session->num)) {
        Sketch *sk = session_sketch(session->ob);
        if (sk != nullptr) {
          session_polygon_edit_sides(C, session, sk, int(std::lround(value)));
          BKE_sketch_free(sk);
        }
      }
    }
    else if (session->phase == 0 && session->tool == SKETCH_TOOL_SPIRAL) {
      float value = session->num.val[0];
      if (applyNumInput(&session->num, &value) && hasNumInput(&session->num)) {
        Sketch *sk = session_sketch(session->ob);
        if (sk != nullptr) {
          session_spiral_edit_turns(C, session, sk, int(std::lround(value)));
          BKE_sketch_free(sk);
        }
      }
    }
    else if (session->edit_cons >= 0 || !session_tool_takes_number(session)) {
      float value = session->num.val[0];
      if (applyNumInput(&session->num, &value) && hasNumInput(&session->num)) {
        Sketch *sk = session_sketch(session->ob);
        if (session->active_cons >= 0 && session->active_cons < sk->constraints_num) {
          const SketchConstraint &c = sk->constraints[session->active_cons];
          if (c.type == SKETCH_CONS_ANGLE && c.entity_b >= 0 &&
              (c.flag & SKETCH_CONS_ANGLE_SECTOR_SET) &&
              !(std::fabs(value) > 1.0e-5f && std::fabs(value) < 180.0f))
          {
            session_note(session, "两线角度的绝对值要大于 0° 且小于 180°");
          }
          else {
            session_apply_number(C, session, sk, value);
          }
        }
        else {
          session_apply_number(C, session, sk, value);
        }
        BKE_sketch_free(sk);
      }
    }
    if (session->keep_status) {
      session_show_status(C, session);
      session->keep_status = false;
    }
    else {
      session_status(C, session);
    }
    ED_region_tag_redraw(session->region);
    return OPERATOR_RUNNING_MODAL;
  }
  auto done = [&]() {
    if (session->keep_status) {
      session_show_status(C, session);
      session->keep_status = false;
    }
    else {
      session_status(C, session);
    }
    ED_region_tag_redraw(session->region);
    return OPERATOR_RUNNING_MODAL;
  };
  if (cmd == 0 && event->type == EVT_DELKEY && event->val == KM_PRESS) {
    cmd = SKETCH_KM_DELETE;
  }
  /* Set by Enter with typed sizes: place the point as a click at the cursor would. */
  bool confirm_click = false;
  switch (cmd) {
    case SKETCH_KM_CANCEL:
      if (session->phase == SKETCH_PHASE_PLANE) {
        session_plane_edit_cancel(session);
        return done();
      }
      if (session->phase == SKETCH_PHASE_OFFSET) {
        session_offset_ui_clear(session);
        session_note(session, "已取消偏移预览");
        return done();
      }
      if (session->plane_menu_open || session->plane_pick_face) {
        session->plane_menu_open = false;
        session->plane_pick_face = false;
        return done();
      }
      if (session->coord_input) {
        session_coord_reset(session);
        session_note(session, "已清除坐标输入");
        return done();
      }
      if (session->pattern_angle_edit) {
        Sketch *sk = session_sketch(session->ob);
        if (sk != nullptr) {
          session_cancel_pattern_angle(C, session, sk);
          BKE_sketch_free(sk);
        }
        return done();
      }
      if (session_dim_edit_cancel(C, session)) {
        session_num_reset(session);
        session->active_cons = -1;
        session_note(session, "尺寸恢复原值");
        return done();
      }
      if (session->phase == SKETCH_PHASE_GUIDE) {
        session_guide_clear(session);
        return done();
      }
      if (session_cancel_stroke(C, session)) {
        return done();
      }
      if (!session->user_guides.is_empty()) {
        session_guide_clear(session);
        return done();
      }
      session_exit(C, op, true);
      return OPERATOR_FINISHED;
    case SKETCH_KM_CONTEXT:
      if (session->phase == SKETCH_PHASE_PLANE) {
        session_plane_edit_cancel(session);
        return done();
      }
      if (session->phase == SKETCH_PHASE_OFFSET) {
        session_offset_ui_clear(session);
        session_note(session, "已取消偏移预览");
        return done();
      }
      if (session->tool == SKETCH_TOOL_SPLINE && session->phase > 0 && session_end_spline_stroke(C, session)) {
        return done();
      }
      if (session_cancel_stroke(C, session)) {
        return done();
      }
      if (session->phase == 0 && session->hover_cons >= 0) {
        /* On a constraint mark: what can be done with that one constraint. */
        session_dim_edit_close(session);
        session->active_cons = session->hover_cons;
        session->sel.clear();
        WM_menu_name_call(C, "VIEW3D_MT_sketch_constraint_mark", wm::OpCallContext::InvokeRegionWin);
        return OPERATOR_RUNNING_MODAL;
      }
      WM_menu_name_call(C, "VIEW3D_MT_sketch", wm::OpCallContext::InvokeRegionWin);
      return OPERATOR_RUNNING_MODAL;
    case SKETCH_KM_TAB:
      if (session->live_fields == 2) {
        session_live_next_field(session);
        session_live_refresh(session);
        return done();
      }
      if (session->phase != 0) {
        return OPERATOR_RUNNING_MODAL;
      }
      session_exit(C, op, true);
      return OPERATOR_FINISHED;
    case SKETCH_KM_CONFIRM:
      if (session->phase == SKETCH_PHASE_PLANE) {
        session_plane_edit_confirm(C, session);
        return done();
      }
      if (session->phase == SKETCH_PHASE_OFFSET) {
        Sketch *offset_sk = session_sketch(session->ob);
        session_offset_ui_commit(C, session, offset_sk);
        BKE_sketch_free(offset_sk);
        return done();
      }
      if (session->pattern_angle_edit) {
        session->pattern_angle_edit = false;
        session->pattern_rows_edit = false;
        session->pattern_direction_edit = false;
        session->pattern_length_edit = false;
        session->pattern_angle_index = -1;
        session_num_reset(session);
        session_note(session, "已确认阵列参数");
        return done();
      }
      if (session->phase == 0 && session->expression_mode && session->edit_cons >= 0) {
        Sketch *expression_sk = session_sketch(session->ob);
        const bool applied = session->edit_cons < expression_sk->constraints_num &&
                             session_edit_dimension_expression(
                                 C, session, expression_sk, session->edit_cons, session->expression_text);
        BKE_sketch_free(expression_sk);
        if (applied) {
          session_num_reset(session);
          session_dim_edit_close(session);
          session->dim_cycle_added = -1;
          session_note(session, "已确认尺寸表达式");
        }
        else {
          session->keep_status = true;
        }
        return done();
      }
      if (session->phase == SKETCH_PHASE_MOVE) {
        session_reset_stroke_state(session);
        session_moved_note(session);
        return done();
      }
      if (session->tool == SKETCH_TOOL_SPLINE && session->phase > 0 && session_end_spline_stroke(C, session)) {
        return done();
      }
      if (session->coord_input) {
        Sketch *coord_sk = session_sketch(session->ob);
        float coord_xy[2];
        const bool valid = session_coord_parse(session, coord_sk, coord_xy);
        BKE_sketch_free(coord_sk);
        if (!valid) {
          session_note(session, "坐标格式：x,y 或 @x,y");
          return done();
        }
        confirm_click = true;
        break;
      }
      if (session->phase == 0 && (hasNumInput(&session->num) || session->edit_cons >= 0)) {
        /* Enter after typing a dimension keeps it; it does not also leave the sketch. */
        session_num_reset(session);
        session_dim_edit_close(session);
        /* A dimension D added and given a value stays: the next D adds the next one beside it. */
        session->dim_cycle_added = -1;
        session_note(session, "已确认这个数值");
        return done();
      }
      if (session->phase == 0) {
        session_exit(C, op, true);
        return OPERATOR_FINISHED;
      }
      /* Without typed sizes, Enter ends a line chain; other strokes take the cursor. */
      if (!session_live_typed(session) && session->tool == SKETCH_TOOL_LINE) {
        session_cancel_stroke(C, session);
        return done();
      }
      confirm_click = true;
      break;
    case SKETCH_KM_UNDO:
    case SKETCH_KM_REDO:
      session_undo_step(C, session, cmd == SKETCH_KM_REDO);
      return done();
    case SKETCH_KM_DRAW_MODE:
    case SKETCH_KM_DRAW_PLAIN:
    case SKETCH_KM_DRAW_MIRROR_X:
    case SKETCH_KM_DRAW_MIRROR_Y:
    case SKETCH_KM_DRAW_FOUR:
    case SKETCH_KM_DRAW_HALF_TURN:
    case SKETCH_KM_DRAW_REPEAT:
    case SKETCH_KM_DRAW_REVOLVE: {
      /* While drawing too: the open stroke stays and its preview takes the new mode. */
      Sketch *mode_sk = session_sketch(session->ob);
      if (mode_sk != nullptr) {
        session_run_draw_mode(C, session, mode_sk, cmd);
        BKE_sketch_free(mode_sk);
      }
      return done();
    }
    case SKETCH_KM_PLANE_FACE:
    case SKETCH_KM_PLANE_FACE_KEEP_VIEW:
      session_cancel_stroke(C, session);
      session_plane_command(C, session, SKETCH_PLANE_FACE, cmd == SKETCH_KM_PLANE_FACE, event);
      session_history_sync(session);
      return done();
    case SKETCH_KM_PLANE_CYCLE: {
      /* On to the next of XY, XZ and YZ; off a face or a view plane, that is XY. */
      session_cancel_stroke(C, session);
      Sketch *plane_sk = session_sketch(session->ob);
      const int now = sketch_plane_of(plane_sk);
      BKE_sketch_free(plane_sk);
      const int next = (now == SKETCH_PLANE_XY) ? SKETCH_PLANE_XZ :
                       (now == SKETCH_PLANE_XZ) ? SKETCH_PLANE_YZ :
                                                  SKETCH_PLANE_XY;
      /* The view stays where it is: turning the view is what Space and the menu do, and a key
       * that silently re-aims the camera makes "where am I drawing" hard to follow. */
      if (session_plane_command(C, session, next, false, event)) {
        session_history_sync(session);
      }
      return done();
    }
    case SKETCH_KM_SNAP_TOGGLE:
      session->snap_off = !session->snap_off;
      session_snap_clear(session);
      session_note(session, session->snap_off ? "捕捉已关闭。Shift+Tab 再打开；按住 Ctrl 时临时打开" :
                                                "捕捉已打开。按住 Ctrl 临时关闭");
      return done();
    case SKETCH_KM_GRID_TOGGLE: {
      session->grid_on = !session->grid_on;
      session_grid_save(C, session->grid_on);
      char step[64] = "";
      if (const Scene *scene = CTX_data_scene(C)) {
        BKE_unit_value_as_string_scaled({step, sizeof(step)}, double(session->grid_step), 4, B_UNIT_LENGTH, scene->unit, false, true);
      }
      char note[192];
      if (!session->grid_on) {
        STRNCPY(note, "网格捕捉已关闭");
      }
      else if (session->snap_off) {
        /* The grid is drawn faint then: say why nothing lands on it. */
        SNPRINTF(note, "网格已打开（间距 %s），但捕捉总开关关着：Shift+Tab 打开后才吸附", step);
      }
      else {
        SNPRINTF(note, "网格捕捉已打开，间距 %s（Shift+S 捕捉面板里选间距方式）。Shift+G 关闭", step);
      }
      session_note(session, note);
      return done();
    }
    case SKETCH_KM_SNAP_PANEL:
      /* The same menu the sketch menu reaches, opened where the cursor is: every snap category,
       * the angle step and the grid, one key away, as Shift+S is a snap menu elsewhere in Blender. */
      session_cancel_stroke(C, session);
      WM_menu_name_call(C, "VIEW3D_MT_sketch_snap", wm::OpCallContext::InvokeRegionWin);
      return OPERATOR_RUNNING_MODAL;
    case SKETCH_KM_3D_TOGGLE:
      session->use_3d = !session->use_3d;
      return done();
    case SKETCH_KM_EXTRUDE: {
      session_cancel_stroke(C, session);
      /* Extrude the picked regions as a sheet body: drag or type the depth. Tab, handled by that
       * modal, cycles join, cut, and intersect. Its handler goes in front of this one. */
      wmOperatorType *ot = WM_operatortype_find("CURVE_OT_sketch_extrude", false);
      PointerRNA ptr = WM_operator_properties_create_ptr(ot);
      if (hasNumInput(&session->num)) {
        float value = session->num.val[0];
        applyNumInput(&session->num, &value);
        RNA_float_set(&ptr, "depth", value);
        session_num_reset(session);
      }
      const wmOperatorStatus st = WM_operator_name_call_ptr(
          C, ot, wm::OpCallContext::InvokeDefault, &ptr, event);
      WM_operator_properties_free(&ptr);
      if ((st & OPERATOR_RUNNING_MODAL) == 0) {
        session_note(session, "挤出失败：选中开口的线，或至少一个闭合区域");
      }
      return done();
    }
    default:
      break;
  }
  if (cmd >= SKETCH_KM_TOOL) {
    session_cancel_stroke(C, session);
    const int value = cmd - SKETCH_KM_TOOL;
    if (ELEM(value, SKETCH_TOOL_RECT, SKETCH_TOOL_CIRCLE) && session->tool == value &&
        session->shape <= SKETCH_SHAPE_3POINT)
    {
      /* R again in the rectangle tool, C again in the circle tool: the next way of drawing.
       * Only the original three. A center rectangle, a radius arc and the rest stay themselves
       * until their own tool is picked. */
      session->shape = (session->shape + 1) % 3;
    }
    else if (value == SKETCH_TOOL_SPLINE && session->tool == value) {
      /* Through points and control points take turns. */
      session->shape = (session->shape == SKETCH_SHAPE_DEFAULT) ? SKETCH_SHAPE_CENTER_OR_2POINT : SKETCH_SHAPE_DEFAULT;
    }
    else {
      session_set_tool(session, value);
      if (session->tool == SKETCH_TOOL_OFFSET) {
        Sketch *arm_sk = session_sketch(session->ob);
        session_offset_arm_picks(C, session, arm_sk);
        BKE_sketch_free(arm_sk);
      }
    }
    return done();
  }
  Sketch *sk = session_sketch(session->ob);
  session_links_catchup(C, session, sk);
  float xy[2];
  float tol = 0.05f;
  const bool hit = session_mouse_xy(C, session, sk, event, xy, &tol);
  if (hit) {
    session->last_tol = tol;
  }
  if (session->coord_input && event->type == LEFTMOUSE && event->val == KM_PRESS) {
    float coord_xy[2];
    if (!session_coord_parse(session, sk, coord_xy)) {
      session_note(session, "坐标格式：x,y 或 @x,y");
      BKE_sketch_free(sk);
      return done();
    }
  }
  /* The cursor on the sketch plane before snapping. */
  const float mouse_xy[2] = {xy[0], xy[1]};
  session->snap_held_off = (event->modifier & KM_CTRL) != 0;
  session->fine_angle = (event->modifier & KM_SHIFT) != 0;
  if (hit) {
    /* The last snap stays on the session until #session_apply_snap replaces it: it is what
     * keeps the cursor from flickering between two snaps that are about as close. */
    const bool drag_snap = session->tool == SKETCH_TOOL_SELECT && session->phase == SKETCH_PHASE_DRAG;
    const bool plane_edit = session->phase == SKETCH_PHASE_PLANE;
    const bool guide_drag = session->phase == SKETCH_PHASE_GUIDE;
    if (!drag_snap && !plane_edit && !guide_drag &&
        !ELEM(session->tool,
              SKETCH_TOOL_POINT,
              SKETCH_TOOL_LINE,
              SKETCH_TOOL_CIRCLE,
              SKETCH_TOOL_ARC,
              SKETCH_TOOL_RECT,
              SKETCH_TOOL_ARC3,
              SKETCH_TOOL_TARC,
              SKETCH_TOOL_ELLIPSE,
              SKETCH_TOOL_POLYGON,
              SKETCH_TOOL_BRIDGE,
              SKETCH_TOOL_SPIRAL,
              SKETCH_TOOL_SLOT,
              SKETCH_TOOL_SPLINE,
              SKETCH_TOOL_FREEHAND,
              SKETCH_TOOL_CONIC,
              SKETCH_TOOL_TCIRCLE))
    {
      session_snap_clear(session);
    }
    if (drag_snap || plane_edit || guide_drag ||
        ELEM(session->tool,
             SKETCH_TOOL_POINT,
             SKETCH_TOOL_LINE,
             SKETCH_TOOL_CIRCLE,
             SKETCH_TOOL_ARC,
             SKETCH_TOOL_RECT,
             SKETCH_TOOL_ARC3,
             SKETCH_TOOL_TARC,
             SKETCH_TOOL_ELLIPSE,
             SKETCH_TOOL_POLYGON,
             SKETCH_TOOL_BRIDGE,
             SKETCH_TOOL_SPIRAL,
             SKETCH_TOOL_SLOT,
             SKETCH_TOOL_SPLINE,
             SKETCH_TOOL_FREEHAND,
             SKETCH_TOOL_CONIC,
             SKETCH_TOOL_TCIRCLE))
    {
      const float raw_xy[2] = {xy[0], xy[1]};
      const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
      session_apply_snap(C, sk, session, mval, xy, tol);
      if (session->tool == SKETCH_TOOL_ARC && session->phase >= 2 &&
          session_idx_ok(sk, session->anchor) && session_idx_ok(sk, session->second))
      {
        const float *center = sk->points[session->anchor].co;
        const float *start = sk->points[session->second].co;
        const float radius = std::max(len_v2v2(center, start), 1.0e-4f);
        float aim[2] = {xy[0], xy[1]};
        const float off = std::fabs(len_v2v2(xy, center) - radius);
        if (session->snap_kind != SKETCH_SNAP_NONE && off > 1.0e-5f * std::max(radius, 1.0f)) {
          /* The end can only lie on the arc's circle. Where that circle crosses another curve
           * near the cursor, it lands and is bound there; a snap a little off the circle is
           * pushed onto it, one further off is dropped. */
          float on[2];
          const int ent = session_circle_meets_curve(sk, center, radius, raw_xy, tol, on);
          if (ent >= 0) {
            session_snap_clear(session);
            copy_v2_v2(aim, on);
            session->snap_kind = SKETCH_SNAP_ON;
            session->snap_ent = ent;
          }
          else if (off > std::max(tol * 0.35f, radius * 0.02f)) {
            copy_v2_v2(aim, raw_xy);
            session_snap_clear(session);
          }
        }
        const float ang = std::atan2(aim[1] - center[1], aim[0] - center[0]);
        xy[0] = center[0] + std::cos(ang) * radius;
        xy[1] = center[1] + std::sin(ang) * radius;
      }
    }
    if (session->coord_input) {
      float coord_xy[2];
      if (session_coord_parse(session, sk, coord_xy)) {
        copy_v2_v2(xy, coord_xy);
        session_snap_clear(session);
      }
    }
    session_live_apply(session, sk, xy);
    session->hover[0] = xy[0];
    session->hover[1] = xy[1];
    session->hover_ok = true;
    if (session->tool == SKETCH_TOOL_OFFSET) {
      session_offset_ui_track(C, session, sk, event, xy, tol);
    }
    session_c_analysis_hover(session, sk, mouse_xy, tol);
  }
  else {
    session_snap_clear(session);
  }
  if (session->tool == SKETCH_TOOL_OFFSET && event->type == LEFTMOUSE && event->val == KM_RELEASE &&
      session->phase == SKETCH_PHASE_OFFSET && session->offset_press)
  {
    float at[2];
    if (hit) {
      copy_v2_v2(at, xy);
    }
    else {
      copy_v2_v2(at, session->offset_side);
    }
    session_offset_ui_release(C, session, sk, at);
  }
  {
    const bool picking = hit && session->phase == 0 && session->tool == SKETCH_TOOL_SELECT;
    const int was = session->hover_cons;
    session->hover_close = false;
    session->hover_bridge_handle = (hit && session->phase == 0) ?
                                       session_bridge_handle_at(session->region, session, sk, event->mval) :
                                       -1;
    session->hover_bridge_chip = (hit && session->phase == 0 && session->hover_bridge_handle < 0) ?
                                     session_bridge_chip_at(session->region, session, sk, event->mval) :
                                     -1;
    session->hover_pattern_chip = picking && session->hover_bridge_chip < 0 &&
                                  session_pattern_chip_at(session->region, session, sk, event->mval);
    /* The face under the cursor, as a ghost plane: where Space or the chip's face entry would
     * put the sketch. Worked out at most every few pixels, see #session_plane_hover. */
    session_plane_hover(C, session, sk, event);
    /* The plane chip and its open list: they belong to the whole sketch, not the select tool. */
    copy_v2_v2_int(session->plane_chip_mval, event->mval);
    char plane_text[96];
    sketch_plane_label(session->ob, sk, plane_text, sizeof(plane_text));
    session->hover_plane_chip = session->region != nullptr &&
                                ED_view_chip_hit(session_plane_chip_at(session->region),
                                                 plane_text,
                                                 float2(float(event->mval[0]), float(event->mval[1])));
    session->hover_cons = (picking && session->hover_bridge_chip < 0 && !session->hover_pattern_chip) ?
                              session_constraint_at_pixel(C, session->region, sk, event->mval) :
                              -1;
    /* Off the mark onto its delete button: the mark stays hovered, so the button stays. */
    if (picking && session->hover_cons < 0) {
      for (const int cons : {was, session->active_cons}) {
        if (cons >= 0 && cons < sk->constraints_num && cons != session->edit_cons &&
            session_constraint_close_at_pixel(C, session->region, sk, cons, event->mval))
        {
          session->hover_cons = cons;
          session->hover_close = true;
          break;
        }
      }
    }
  }
  /* A constraint mark sits over the curve it holds: the mark wins. */
  session->hover_ent = (hit && session->phase == 0 && session->hover_cons < 0) ?
                           session_pick_drawn(session->region, sk, mouse_xy, tol, event->mval) :
                           -1;

  if (session->phase == SKETCH_PHASE_MOVE) {
    if (event->type == MOUSEMOVE && hit) {
      session_move_update(C, session, sk, mouse_xy);
    }
    else if (event->type == LEFTMOUSE && event->val == KM_RELEASE && session->move_by_drag) {
      /* A click without a drag only picked the curve. */
      if (len_v2v2(mouse_xy, session->move_start) > tol * 0.25f) {
        if (hit) {
          session_move_update(C, session, sk, mouse_xy);
        }
        session_reset_stroke_state(session);
        session_moved_note(session);
      }
      else {
        session_cancel_stroke(C, session);
      }
    }
    else if (event->type == LEFTMOUSE && event->val == KM_PRESS) {
      session_reset_stroke_state(session);
      session_moved_note(session);
    }
    BKE_sketch_free(sk);
    if (event->type == MOUSEMOVE) {
      ED_region_tag_redraw(session->region);
      return OPERATOR_RUNNING_MODAL;
    }
    return done();
  }
  if (ELEM(cmd, SKETCH_KM_DELETE, SKETCH_KM_MOVE) && session->phase != 0) {
    session_cancel_stroke(C, session);
    BKE_sketch_free(sk);
    sk = session_sketch(session->ob);
    if (sk == nullptr) {
      return done();
    }
  }
  if (cmd == SKETCH_KM_DELETE) {
    /* Shift+Delete takes the whole curve of a picked point, Delete only the point. */
    session_delete(C, session, sk, event->type == EVT_DELKEY && (event->modifier & KM_SHIFT) != 0);
  }
  else if (cmd == SKETCH_KM_MOVE) {
    if (!hit || !session_move_begin(session, sk, mouse_xy)) {
      session_note(session, "移动：先选中，或者把光标放到要移动的线、圆或点上");
    }
  }
  else if (cmd == SKETCH_KM_SELECT_ALL) {
    session_select_all(session, sk);
    char note[64];
    SNPRINTF(note, "已全选 %d 个。Alt+A 取消", int(session->sel.size()));
    session_note(session, note);
  }
  else if (cmd == SKETCH_KM_DESELECT_ALL) {
    session->sel.clear();
  }
  else if (cmd != 0 && cmd != SKETCH_KM_CONFIRM && session_settle_stroke(C, session)) {
    BKE_sketch_free(sk);
    sk = session_sketch(session->ob);
    if (sk == nullptr) {
      return done();
    }
  }
  if (cmd != 0 && hit && !hasNumInput(&session->num)) {
    if (cmd == SKETCH_KM_FACE_EDGES) {
      float orig[3], dir[3];
      const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
      /* From the near clip: in an ortho view the plain ray starts at the view center and misses
       * faces in front of it. */
      ED_view3d_win_to_ray_clipped(CTX_data_ensure_evaluated_depsgraph(C),
                                   session->region,
                                   reinterpret_cast<const View3D *>(session->area->spacedata.first()),
                                   mval,
                                   orig,
                                   dir,
                                   false);
      int face_id = 0, loops_num = 0;
      /* A sheet face under the cursor, else a mesh face there, else the face the sketch is on. */
      int added = sketch_use_face_edges(C, session->ob, sk, orig, dir, true, &face_id, &loops_num, false);
      bool mesh = false;
      if (added <= 0) {
        added = session_project_mesh_face(C, session, sk, orig, dir);
        mesh = added > 0;
      }
      if (added <= 0) {
        added = sketch_use_face_edges(C, session->ob, sk, nullptr, nullptr, true, &face_id, &loops_num);
      }
      if (added > 0) {
        session_solve(C, session, sk, true);
        if (!session->keep_status) {
          session_note(session,
                       mesh ? "已把这个网格面的边引用进草图，关联到它的顶点：网格改了会跟着更新" :
                              "已把这个 sheet 面的边界引用进草图（固定，关联到面：面改了会跟着更新），可以偏移后再挤出");
        }
      }
      else {
        session_note(session, "引用面边界：光标下没有 sheet 面或网格面，草图也没有贴在 sheet 面上");
      }
    }
    else if (cmd == SKETCH_KM_PROJECT_EDGE) {
      if (session_project_edge(C, session, sk, event)) {
        session->active_line = sk->entities_num - 1;
        session_solve(C, session, sk, true);
        if (!session->keep_status) {
          session_note(session, "已把光标下的边投影到草图平面（关联：模型改了会跟着更新）");
        }
      }
      else {
        session_note(session, "投影：光标下没有足够近的网格边或 sheet 边");
      }
    }
    else {
      session_run_command(C, session, sk, cmd, xy, tol);
    }
  }
  const bool press = (event->type == LEFTMOUSE && event->val == KM_PRESS) || confirm_click;
  if (press && session->phase == 0 && session_imprint_chip_click(C, session, sk, event->mval)) {
    BKE_sketch_free(sk);
    return done();
  }
  if (press && session->phase == 0) {
    /* A click that is not the chip is the user going back to drawing. */
    session->imprint_chip_on = false;
    session->hover_imprint_chip = false;
    session->imprint_idle_at = BLI_time_now_seconds();
    /* The count of a drawing mode was typed before this click: it is not a size of the stroke. */
    if (session->draw_count_armed) {
      session->draw_count_armed = false;
      session_num_reset(session);
    }
  }
  const bool face_click = press && session->tool == SKETCH_TOOL_FACE;
  /* The typed sizes are used up by this click. */
  const bool was_live = session_live_typed(session);
  const bool was_coord = session->coord_input;
  if (press) {
    float live_val[2];
    bool live_typed[2];
    session_live_values(session, live_val, live_typed);
    if (session->phase == 1) {
      session->stroke_typed = (live_typed[0] ? SKETCH_TYPED_FIRST : 0) | (live_typed[1] ? SKETCH_TYPED_SECOND : 0);
    }
    else if (session->phase == 2 || (session->phase == 3 && session_is_slot_arc(session))) {
      session->stroke_typed |= live_typed[0] ? SKETCH_TYPED_THIRD : 0;
    }
    else if (session->phase == 0) {
      session->stroke_typed = 0;
    }
  }
  /* A click that starts a shape remembers what was there, so the shape can be measured when it
   * is done. */
  if (press && session->phase == 0 && session_auto_ref(C)) {
    session->stroke_ent = sk->entities_num;
  }
  const int typed_now = session->stroke_typed;  /* A typed size lands exactly, not on a point that happens to be close. */
  const float place_tol = (was_live || was_coord) ? 0.0f : tol;
  const int bridge_handle = (press && hit && session->phase == 0 && !confirm_click) ?
                                session_bridge_handle_at(session->region, session, sk, event->mval) :
                                -1;
  const int bridge_chip = (press && hit && session->phase == 0 && bridge_handle < 0) ?
                              session_bridge_chip_at(session->region, session, sk, event->mval) :
                              -1;
  const bool pattern_chip = bridge_chip < 0 && press && hit && session->phase == 0 &&
                            session->tool == SKETCH_TOOL_SELECT &&
                            session_pattern_chip_at(session->region, session, sk, event->mval);
  /* The plane chip: a click on it opens the list of planes, a click on an entry puts the sketch
   * there. It takes the click before any tool does. */
  int plane_entry = -1;
  bool plane_chip_click = false;
  if (press && session->region != nullptr) {
    session_plane_menu_fill(C, session);
    plane_entry = session_plane_menu_at(session->region, session, event->mval);
    char plane_text[96];
    if (session->phase == SKETCH_PHASE_PLANE && session->plane_edit_tag[0] != '\0') {
      BLI_strncpy(plane_text, session->plane_edit_tag, sizeof(plane_text));
    }
    else {
      sketch_plane_label(session->ob, sk, plane_text, sizeof(plane_text));
    }
    plane_chip_click = plane_entry < 0 &&
                       ED_view_chip_hit(session_plane_chip_at(session->region),
                                        plane_text,
                                        float2(float(event->mval[0]), float(event->mval[1])));
  }
  if (bridge_handle >= 0) {
    session_bridge_handle_press(session, sk, bridge_handle);
  }
  else if (bridge_chip >= 0) {
    session_bridge_chip_click(C, session, sk, bridge_chip, (event->modifier & KM_SHIFT) != 0);
  }
  else if (pattern_chip) {
    session_pattern_chip_click(C, session, sk, event);
  }
  else if (plane_entry >= 4) {
    session_cancel_stroke(C, session);
    session_plane_menu_extra_click(C, session, plane_entry);
    BKE_sketch_free(sk);
    return done();
  }
  else if (plane_entry >= 0) {
    session_cancel_stroke(C, session);
    session->plane_menu_open = false;
    const int plane_now = session_plane_entry_of(plane_entry);
    if (plane_now == SKETCH_PLANE_FACE) {
      /* The cursor is on the chip, not on the face to use: the next click on the view picks it. */
      session->plane_pick_face = true;
      session_note(session, "点一下要贴上去的面");
    }
    else if (session_plane_command(C, session, plane_now, true, event)) {
      session_history_sync(session);
    }
    BKE_sketch_free(sk);
    return done();
  }
  else if (plane_chip_click) {
    session->plane_menu_open = !session->plane_menu_open;
  }
  else if (press && session->plane_pick_face) {
    /* The click after picking the face entry of the plane chip puts the sketch on that face. */
    session->plane_pick_face = false;
    if (session_plane_command(C, session, SKETCH_PLANE_FACE, true, event)) {
      session_history_sync(session);
    }
  }
  else if (session->phase == SKETCH_PHASE_PLANE && press) {
    session_plane_edit_click(C, session, sk, event, xy, tol);
    BKE_sketch_free(sk);
    return done();
  }
  else if (press && hit && session->phase == SKETCH_PHASE_GUIDE) {
    session_guide_commit(session);
  }
  else if (press && (hit || face_click)) {
    /* A dimension's value box is part of the drawing, not of the select tool: a click on it edits
     * that size whatever tool is running. Without this, clicking a size while the line tool was
     * live started another line, and the number typed went to the new line instead. */
    const int dim_hit = (session->phase == 0 && session->tool != SKETCH_TOOL_SELECT) ?
                            session_constraint_at_pixel(C, session->region, sk, event->mval) :
                            -1;
    const bool dim_is_value = dim_hit >= 0 && dim_hit < sk->constraints_num &&
                              session_constraint_is_value(sk->constraints[dim_hit].type);
    if (dim_is_value) {
      session_cancel_stroke(C, session);
      session->active_cons = dim_hit;
      session->sel.clear();
      session->dim_cycle_ent = -1;
      session->dim_line_cycle = -1;
      session->dim_cycle_added = -1;
      /* A size measured when the shape was drawn gives way to what is typed; one the user made a
       * reference with Shift+D keeps its meaning. */
      session_promote_measured(sk, dim_hit);
      const int ctype = sk->constraints[dim_hit].type;
      char note[128];
      session_num_reset(session);
      session->num.val_flag[0] = (ctype == SKETCH_CONS_ANGLE) ? 0 : (NUM_NO_NEGATIVE | NUM_NO_ZERO);
      if (sk->constraints[dim_hit].flag & SKETCH_CONS_REFERENCE) {
        session_dim_edit_close(session);
        SNPRINTF(note, "这是参考%s，只显示。Shift+D 改成驱动尺寸后才能改数值", session_cons_name(ctype));
      }
      else {
        session_dim_edit_open(session, dim_hit);
        SNPRINTF(note, "%s：打数字（可带单位或算式），回车确定，Esc 恢复原值", session_cons_name(ctype));
      }
      session_note(session, note);
      session_show_status(C, session);
      session->keep_status = false;
      ED_region_tag_redraw(session->region);
      return OPERATOR_RUNNING_MODAL;
    }
    if (session->tool == SKETCH_TOOL_SELECT) {
      const int cons_hit = session_constraint_at_pixel(C, session->region, sk, event->mval);
      if (session->hover_close && session->hover_cons >= 0 && session->hover_cons < sk->constraints_num) {
        /* The delete button of the hovered mark. */
        session_dim_edit_close(session);
        session->active_cons = session->hover_cons;
        session->sel.clear();
        session_delete(C, session, sk);
        session->hover_close = false;
      }
      else if (cons_hit >= 0) {
        session->active_cons = cons_hit;
        session->sel.clear();
        /* Any click ends a D cycle. */
        session->dim_cycle_ent = -1;
        session->dim_line_cycle = -1;
        session->dim_cycle_added = -1;
        const int ctype = sk->constraints[cons_hit].type;
        char note[128];
        session_num_reset(session);
        session->num.val_flag[0] = (ctype == SKETCH_CONS_ANGLE) ? 0 : (NUM_NO_NEGATIVE | NUM_NO_ZERO);
        if (session_constraint_is_value(ctype) && (sk->constraints[cons_hit].flag & SKETCH_CONS_REFERENCE)) {
          session_dim_edit_close(session);
          SNPRINTF(note, "这是参考%s，只显示。Shift+D 改成驱动尺寸后才能改数值", session_cons_name(ctype));
        }
        else if (session_constraint_is_value(ctype)) {
          session_dim_edit_open(session, cons_hit);
          SNPRINTF(note, "%s：打数字（可带单位或算式），回车确定，Esc 恢复原值", session_cons_name(ctype));
        }
        else {
          session_dim_edit_close(session);
          SNPRINTF(note, "已选中%s约束。X 或 Delete 删掉它", session_cons_name(ctype));
        }
        session_note(session, note);
      }
      else if ((event->modifier & (KM_CTRL | KM_ALT | KM_SHIFT | KM_OSKEY)) == KM_CTRL &&
               session_pick_point(session, sk, xy, tol) < 0 && session_nearest_curve(sk, xy, tol) >= 0 &&
               sk->entities[session_nearest_curve(sk, xy, tol)].type == SKETCH_ENT_SPLINE)
      {
 /* Ctrl+click on a curve puts a point into it there: the same as
         * Alt+I with the cursor there. */
        session->active_cons = -1;
        session_dim_edit_close(session);
        session_run_curve_edit(C, session, sk, SKETCH_KM_CURVE_INSERT, xy, tol);
      }
      else {
        session->active_cons = -1;
        /* A click elsewhere keeps what was typed in an open value box, and ends a D cycle. */
        session_dim_edit_close(session);
        session->dim_cycle_ent = -1;
        session->dim_line_cycle = -1;
        session->dim_cycle_added = -1;
 /* The bridge chips are the options of the bridge just made. */
        session->bridge_ent = -1;
        /* A weight being typed belongs to the control point picked for it: picking again ends it,
         * number and all, so the next command does not take the old weight. */
        if (session->weight_edit >= 0) {
          session->weight_edit = -1;
          session_num_reset(session);
        }
        const int sel_mode = session_select_mode(C);
        const int curve = (sel_mode & SKETCH_SEL_CURVE) ? session_nearest_curve(sk, xy, tol) : -1;
        const int pt = (sel_mode & SKETCH_SEL_POINT) ? session_pick_point(session, sk, xy, tol) : -1;
        const int region_hit = (curve < 0 && pt < 0 && (sel_mode & SKETCH_SEL_REGION)) ?
                                   session_region_at(sk, xy[0], xy[1]) :
                                   -1;
        const bool shift = (event->modifier & KM_SHIFT) != 0;
        auto remember = [&](int ent) {
          if (ent < 0) {
            return;
          }
          if (shift) {
            if (!session->sel.contains(ent)) {
              session->sel.append(ent);
            }
          }
          else {
            session->sel = {ent};
          }
        };
        if (session_is_live_arc(sk, session->active_circle) && pt >= 0 &&
            session_arc_family_has_point(sk, session->active_circle, pt))
        {
          session->radius_anchor = pt;
          if (pt == sk->entities[session->active_circle].p0) {
            session_note(session, "半径基准改为裁剪前的圆心。输入数字后，圆绕这个圆心重画");
          }
          else {
            session_note(session, "半径基准改为这个交点。改半径时它不动，圆心沿原来的半径方向移动");
          }
        }
        else if (pt >= 0) {
          int pent = -1;
          for (int i = 0; i < sk->entities_num && pent < 0; i++) {
            if (sk->entities[i].type == SKETCH_ENT_POINT && sk->entities[i].p0 == pt) {
              pent = i;
            }
          }
          if (pent < 0) {
            /* A corner of a line or an arc has no point entity of its own: make one, so the point
             * can be picked for symmetric, fix, coincident and dimensions. */
            pent = session_point_entity(sk, pt);
            session_store(C, session, sk);
          }
          remember(pent);
          if (pent != session->active_line) {
            session->prev_line = session->active_line;
            session->active_line = pent;
          }
          session->anchor = pt;
          session->active_circle = -1;
          session->phase = SKETCH_PHASE_DRAG;
          copy_v2_v2(session->move_start, xy);
          session->drag_started = false;
        }
        else {
          int movable = curve;
          if (movable < 0 && (sel_mode & SKETCH_SEL_CURVE)) {
            float best = tol;
            for (int i = 0; i < sk->entities_num; i++) {
              const SketchEntity &e = sk->entities[i];
              if (e.type != SKETCH_ENT_ELLIPSE || (e.flag & SKETCH_ENT_CONSTRUCTION) ||
                  !session_idx_ok(sk, e.p0))
              {
                continue;
              }
              const float rx = std::max(e.radius, 1.0e-6f);
              const float ry = std::max(std::fabs(e.sweep), rx);
              const float dx = (xy[0] - sk->points[e.p0].co[0]) / rx;
              const float dy = (xy[1] - sk->points[e.p0].co[1]) / ry;
              const float gap = std::fabs(std::hypot(dx, dy) - 1.0f) * std::min(rx, ry);
              if (gap <= best) {
                best = gap;
                movable = i;
              }
            }
          }
          if (movable < 0 && (sel_mode & SKETCH_SEL_CURVE)) {
            const int picked = session_pick_drawn(session->region, sk, xy, tol, event->mval);
            if (picked >= 0 &&
                ELEM(sk->entities[picked].type, SKETCH_ENT_LINE, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE))
            {
              movable = picked;
            }
          }
          if (movable >= 0) {
            remember(movable);
            session->prev_line = session->active_line;
            session->active_line = movable;
            if (sk->entities[movable].type == SKETCH_ENT_ARC) {
              session->active_circle = movable;
              session->radius_anchor = -1;
              session->dim_mode = (sk->entities[movable].p1 >= 0) ? SKETCH_DIM_RADIUS : SKETCH_DIM_DIAMETER;
              session->num.val_flag[0] = NUM_NO_NEGATIVE | NUM_NO_ZERO;
            }
            else if (sk->entities[movable].type == SKETCH_ENT_LINE) {
              session->active_circle = -1;
              session->dim_mode = SKETCH_DIM_LENGTH;
              session->num.val_flag[0] = NUM_NO_ZERO;
            }
            const SketchEntity &me = sk->entities[movable];
            if (me.type == SKETCH_ENT_ARC && me.p1 < 0 && !(me.flag & SKETCH_ENT_CONSTRUCTION)) {
 /* A circle held by its rim sizes about its center; its center
               * point moves it. */
              session_move_begin(session, sk, mouse_xy);
              session->move_rim = movable;
              copy_v2_v2(session->move_start, mouse_xy);
              session->phase = SKETCH_PHASE_MOVE;
              session->move_by_drag = true;
            }
            else if (!session_move_begin(session, sk, mouse_xy)) {
              session_note(session, "这条线没有可以移动的点");
            }
            else {
              /* Moved while the button is held; the release puts it down. */
              session->move_by_drag = true;
            }
          }
          else {
            session->phase = SKETCH_PHASE_BOX;
            session->box_a[0] = event->mval[0];
            session->box_a[1] = event->mval[1];
            session->box_b[0] = event->mval[0];
            session->box_b[1] = event->mval[1];
            session->box_xy[0] = xy[0];
            session->box_xy[1] = xy[1];
            session->box_extend = shift;
            session->box_region = region_hit;
          }
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_POINT) {
      const int p = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
      session->active_line = session_add_entity(sk, SKETCH_ENT_POINT, p, -1, -1, 0.0f, 0.0f);
      session_solve(C, session, sk, true);
    }
    else if (session->tool == SKETCH_TOOL_LINE) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->phase = 1;
        session_store(C, session, sk);
      }
      else {
        const int points_before = sk->points_num;
        const int end = session_place_snapped(sk, session, session->hover, place_tol, false, session->hover_z, session->use_3d);
        if (end != session->anchor && session_idx_ok(sk, end)) {
          const int cons_before = sk->constraints_num;
          const int snap_kind = session->snap_kind;
          const int snap_ent = session->snap_ent;
          /* Horizontal, vertical, parallel and perpendicular come from the guides the cursor was
           * on. Nothing is guessed after the click. */
          session_finish_line(sk, session->anchor, end, (typed_now & SKETCH_TYPED_FIRST) != 0);
          if (session_auto_ref(C)) {
            session_measure_line(sk, sk->entities_num - 1, (typed_now & SKETCH_TYPED_FIRST) != 0);
          }
          session->prev_line = session->active_line;
          session->active_line = sk->entities_num - 1;
          session_apply_guide_constraints(sk, session, session->active_line);
          session_live_constrain_line(session, sk, session->active_line);
          if (snap_kind == SKETCH_SNAP_PERP &&
              session_lines_perpendicular(sk, session->active_line, snap_ent))
          {
            session_add_constraint(sk,
                                   SKETCH_CONS_PERPENDICULAR,
                                   session->active_line,
                                   snap_ent,
                                   0,
                                   0,
                                   0.0f,
                                   nullptr);
          }
          else if (snap_kind == SKETCH_SNAP_TAN &&
                   session_line_is_tangent(sk, session->active_line, snap_ent))
          {
            session_add_constraint(
                sk, SKETCH_CONS_TANGENT, session->active_line, snap_ent, 0, 0, 0.0f, nullptr);
          }
          session_drop_redundant_inferred(sk, cons_before);
          session->dim_mode = SKETCH_DIM_LENGTH;
          session->anchor = end;
          if (session_draw_mode(C) != SKETCH_DRAW_PLAIN) {
            /* The images of the line, held to it; the whole sketch solves, the images being
             * placed already (33.2). */
            session_draw_line(C, session, sk, session->active_line);
            session_solve(C, session, sk, true);
          }
          else {
            session_solve_frozen(
                C, session, sk, end >= points_before ? end : -1, cons_before);
          }
          /* The chain goes on from this end, but the line is a step Ctrl+Z can take back. */
          session->step_done = true;
        }
      }
    }
    else if (session_is_circle_radius(session)) {
      /* Two points on the circle, then the radius. Both points stay on the body. The center is
       * not locked to the chord's midpoint, or the radius would be the chord. */
      const float z = session->use_3d ? session->hover_z : 0.0f;
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->phase = 1;
        session->dim_mode = SKETCH_DIM_RADIUS;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        const int p = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
        if (p == session->anchor || len_v2v2(sk->points[p].co, sk->points[session->anchor].co) < 1.0e-6f) {
          session_note(session, "两点半径圆：两个点不能重合");
        }
        else {
          session->second = p;
          session->phase = 2;
          session_store(C, session, sk);
        }
      }
      else if (session_idx_ok(sk, session->anchor) && session_idx_ok(sk, session->second)) {
        float typed_r = 0.0f;
        bool has_r = false;
        if (typed_now & SKETCH_TYPED_THIRD) {
          float val[2];
          bool typed[2];
          session_live_values(session, val, typed);
          if (typed[0]) {
            typed_r = std::fabs(val[0]);
            has_r = typed_r > 1.0e-8f;
          }
        }
        const float a[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
        float center[2], radius = 0.0f, sweep = 0.0f;
        if (!session_radius_through(a, b, xy, typed_r, has_r, center, &radius, &sweep)) {
          session_note(session, "半径小于两点间距的一半，画不出圆");
        }
        else {
          const int cpt = session_add_point(sk, center[0], center[1], 0, z, session->use_3d);
          const int circle = session_add_entity(sk, SKETCH_ENT_ARC, cpt, -1, -1, radius, 0.0f);
          auto on_circle = [&](int point) {
            const int pent = session_point_entity(sk, point);
            session_add_constraint(
                sk, SKETCH_CONS_COINCIDENT, pent, circle, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
          };
          on_circle(session->anchor);
          on_circle(session->second);
          if (has_r) {
            session_add_radius(sk, circle, radius, false);
          }
          session->active_circle = circle;
          session->active_line = -1;
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_CIRCLE && session->shape != SKETCH_SHAPE_DEFAULT) {
      /* Two ends of a diameter, or three points on the circle. The clicked points snap and bind
       * as usual; the circle goes through them, its center and radius follow. */
      const bool three = session->shape == SKETCH_SHAPE_3POINT;
      const float z = session->use_3d ? session->hover_z : 0.0f;
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->phase = 1;
        session->dim_mode = SKETCH_DIM_DIAMETER;
        session_store(C, session, sk);
      }
      else if (three && session->phase == 1) {
        session->second = session_place_snapped(sk, session, xy, place_tol, false, session->hover_z, session->use_3d);
        if (session->second == session->anchor) {
          session->second = -1;
          session_note(session, "三点圆：第二点不能和第一点重合");
        }
        else {
          session->phase = 2;
        }
        session_store(C, session, sk);
      }
      else if (!three || session_idx_ok(sk, session->second)) {
        const float a[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        float center[2];
        float radius = 0.0f;
        bool ok = false;
        if (three) {
          const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
          ok = session_circle_through(a, b, xy, center, &radius) && radius > 1.0e-5f;
        }
        else {
          center[0] = 0.5f * (a[0] + xy[0]);
          center[1] = 0.5f * (a[1] + xy[1]);
          radius = 0.5f * len_v2v2(a, xy);
          ok = radius > 1.0e-5f;
        }
        const int last = ok ? session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d) : -1;
        if (ok && (last == session->anchor || last == session->second)) {
          ok = false;
        }
        if (ok) {
          /* The snapped point may sit a little off the cursor: rebuild from the placed points. */
          const float *p = sk->points[last].co;
          if (three) {
            const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
            ok = session_circle_through(a, b, p, center, &radius) && radius > 1.0e-5f;
          }
          else {
            center[0] = 0.5f * (a[0] + p[0]);
            center[1] = 0.5f * (a[1] + p[1]);
            radius = 0.5f * len_v2v2(a, p);
          }
        }
        if (!ok) {
          /* Nothing is stored: the point placed for the try is dropped with this copy. */
          session_note(session, three ? "这三点几乎在一条直线上，画不出圆" : "两点圆：两端不能重合");
        }
        else {
          const int cpt = session_add_point(sk, center[0], center[1], 0, z, session->use_3d);
          /* The radius is free: the points on the circle set it. */
          const int circle = session_add_entity(sk, SKETCH_ENT_ARC, cpt, -1, -1, radius, 0.0f);
          auto on_circle = [&](int point) {
            const int pent = session_point_entity(sk, point);
            session_add_constraint(
                sk, SKETCH_CONS_COINCIDENT, pent, circle, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
          };
          if (three) {
            on_circle(session->anchor);
            on_circle(session->second);
            on_circle(last);
          }
          else {
            /* Center on the middle of the diameter and one end on the circle. The other end on the
             * circle as well would say the same again and be flagged redundant. */
            const int diameter = session_add_entity(sk, SKETCH_ENT_LINE, session->anchor, last, -1, 0.0f, 0.0f);
            sk->entities[diameter].flag |= SKETCH_ENT_CONSTRUCTION;
            const int cent = session_point_entity(sk, cpt);
            session_add_constraint(sk, SKETCH_CONS_MIDPOINT, cent, diameter, SKETCH_SUB_P0, 0, 0.0f, nullptr);
            on_circle(session->anchor);
            if (was_live) {
              char name[32];
              SNPRINTF(name, "diameter%d", circle);
              session_add_constraint(
                  sk, SKETCH_CONS_DISTANCE, diameter, diameter, SKETCH_SUB_P0, SKETCH_SUB_P1, 2.0f * radius, name);
            }
          }
          session->active_circle = circle;
          session->active_line = -1;
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
      else {
        session->phase = 0;
        session->anchor = -1;
        session->second = -1;
      }
    }
    else if (session->tool == SKETCH_TOOL_CIRCLE) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->phase = 1;
        session->dim_mode = SKETCH_DIM_RADIUS;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor) && session_snap_enabled(session) &&
               !ELEM(session->snap_kind, SKETCH_SNAP_NONE, SKETCH_SNAP_GRID, SKETCH_SNAP_GUIDE) &&
               len_v2v2(sk->points[session->anchor].co, xy) > 1.0e-5f)
      {
        /* The radius point snapped to a point or onto a curve: the circle goes through it and is
         * bound there, instead of copying the radius as a number. */
        const float z = session_point_local_z(sk->points[session->anchor]);
        const int rim = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
        const float radius = std::max(len_v2v2(sk->points[session->anchor].co, sk->points[rim].co), 1.0e-4f);
        const int circle = session_add_entity(sk, SKETCH_ENT_ARC, session->anchor, -1, -1, radius, 0.0f);
        const int rim_ent = session_point_entity(sk, rim);
        session_add_constraint(
            sk, SKETCH_CONS_COINCIDENT, rim_ent, circle, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
        session->active_circle = circle;
        session->phase = 0;
        session->anchor = -1;
        if (session_auto_ref(C)) {
          session_measure_drawn(sk, session->stroke_ent);
        }
        session_solve(C, session, sk, true);
      }
      else if (session_idx_ok(sk, session->anchor)) {
        const float radius = std::max(len_v2v2(sk->points[session->anchor].co, xy), 1.0e-4f);
        const int circle = session_add_entity(
            sk, SKETCH_ENT_ARC, session->anchor, -1, -1, radius, 0.0f);
        if (typed_now & SKETCH_TYPED_FIRST) {
          session_add_radius(sk, circle, radius, false);
        }
        session->active_circle = circle;
        session->phase = 0;
        session->anchor = -1;
        if (session_auto_ref(C)) {
          session_measure_drawn(sk, session->stroke_ent);
        }
        session_solve(C, session, sk, true);
      }
    }
    else if (session_is_arc_ser(session)) {
      /* Start, end, then the radius. The minor arc bulges toward the cursor. */
      const float z = (session->use_3d && session_idx_ok(sk, session->anchor)) ?
                          session_point_local_z(sk->points[session->anchor]) :
                          session->hover_z;
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        const int p = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
        if (p == session->anchor || len_v2v2(sk->points[p].co, sk->points[session->anchor].co) < 1.0e-6f) {
          session_note(session, "起终点半径弧：起点和终点不能重合");
        }
        else {
          session->second = p;
          session->phase = 2;
          session->dim_mode = SKETCH_DIM_RADIUS;
          session_store(C, session, sk);
        }
      }
      else if (session_idx_ok(sk, session->anchor) && session_idx_ok(sk, session->second)) {
        float typed_r = 0.0f;
        bool has_r = false;
        if (typed_now & SKETCH_TYPED_THIRD) {
          float val[2];
          bool typed[2];
          session_live_values(session, val, typed);
          if (typed[0]) {
            typed_r = std::fabs(val[0]);
            has_r = typed_r > 1.0e-8f;
          }
        }
        const float a[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
        float center[2], radius = 0.0f, sweep = 0.0f;
        if (!session_radius_through(a, b, xy, typed_r, has_r, center, &radius, &sweep)) {
          session_note(session, "半径小于两点间距的一半，画不出圆弧");
        }
        else {
          const int cpt = session_add_point(sk, center[0], center[1], 0, z, session->use_3d);
          const int arc = session_add_entity(
              sk, SKETCH_ENT_ARC, cpt, session->anchor, session->second, radius, sweep);
          if (has_r) {
            char name[32];
            SNPRINTF(name, "radius%d", arc);
            session_add_constraint(
                sk, SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_P0, SKETCH_SUB_P1, radius, name);
          }
          session->active_circle = arc;
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_ARC) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        session->second = session_place_snapped(sk, session, xy, place_tol, false, session->hover_z, session->use_3d);
        session->phase = 2;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor) && session_idx_ok(sk, session->second)) {
        const float *c = sk->points[session->anchor].co;
        const float *s = sk->points[session->second].co;
        const float radius = std::max(len_v2v2(c, s), 1.0e-4f);
        const float a0 = std::atan2(s[1] - c[1], s[0] - c[0]);
        const float a1 = std::atan2(xy[1] - c[1], xy[0] - c[0]);
        const float end_xy[2] = {c[0] + std::cos(a1) * radius, c[1] + std::sin(a1) * radius};
        const float place_tol = (session->snap_kind == SKETCH_SNAP_NONE) ?
                                    std::min(tol * 0.2f, radius * 0.05f) :
                                    tol;
        const int end = session_place_snapped(
            sk, session, end_xy, place_tol, false, session->hover_z, session->use_3d);
        if (!session_idx_ok(sk, end) || !session_idx_ok(sk, session->anchor) ||
            !session_idx_ok(sk, session->second))
        {
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
        }
        else {
        float sweep = a1 - a0;
        if (sweep > 3.14159265f) {
          sweep -= 6.2831853f;
        }
        if (sweep < -3.14159265f) {
          sweep += 6.2831853f;
        }
        const int arc = session_add_entity(sk, SKETCH_ENT_ARC, session->anchor, session->second, end, radius, sweep);
        if (typed_now & SKETCH_TYPED_FIRST) {
          char name[32];
          SNPRINTF(name, "radius%d", arc);
          session_add_constraint(sk, SKETCH_CONS_DISTANCE, arc, arc, SKETCH_SUB_P0, SKETCH_SUB_P1, radius, name);
        }
        if (session->active_line >= 0 && session->active_line < sk->entities_num &&
            sk->entities[session->active_line].type == SKETCH_ENT_LINE)
        {
          const SketchEntity &ln = sk->entities[session->active_line];
          if (ln.p0 == session->second || ln.p1 == session->second) {
            session_add_constraint(sk, SKETCH_CONS_TANGENT, session->active_line, arc, 0, 0, 0.0f, nullptr);
          }
        }
        session->active_circle = arc;
        session->phase = 0;
        session->anchor = -1;
        session->second = -1;
        session_solve(C, session, sk, true);
        }
      }
      else {
        session->phase = 0;
        session->anchor = -1;
        session->second = -1;
      }
    }
    else if (session_is_rect_center3(session)) {
      /* Center, the midpoint of one side, then the height. Opposite sides parallel, one right
       * angle, and the center on a construction diagonal. No horizontal or vertical, so it turns. */
      const float z = (session->use_3d && session_idx_ok(sk, session->anchor)) ?
                          session_point_local_z(sk->points[session->anchor]) :
                          0.0f;
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        const int mid = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
        if (mid == session->anchor ||
            len_v2v2(sk->points[mid].co, sk->points[session->anchor].co) < 1.0e-6f)
        {
          session_note(session, "三点中心矩形：边的中点不能和中心重合");
        }
        else {
          session->second = mid;
          session->phase = 2;
          session_store(C, session, sk);
        }
      }
      else if (session_idx_ok(sk, session->anchor) && session_idx_ok(sk, session->second)) {
        const float center_co[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float mid_co[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
        float corner[4][2];
        float width = 0.0f, height = 0.0f;
        if (!session_rect_center3_geom(center_co, mid_co, xy, corner, &width, &height)) {
          session_note(session, "三点中心矩形：第三点离中心和边中点的连线太近，高度为 0");
        }
        else {
          const int p0 = session_add_point(sk, corner[0][0], corner[0][1], 0, z, session->use_3d);
          const int p1 = session_add_point(sk, corner[1][0], corner[1][1], 0, z, session->use_3d);
          const int p2 = session_add_point(sk, corner[2][0], corner[2][1], 0, z, session->use_3d);
          const int p3 = session_add_point(sk, corner[3][0], corner[3][1], 0, z, session->use_3d);
          /* The side through the clicked midpoint, then the three others. */
          const int side = session_add_entity(sk, SKETCH_ENT_LINE, p0, p1, -1, 0.0f, 0.0f);
          const int right = session_add_entity(sk, SKETCH_ENT_LINE, p1, p2, -1, 0.0f, 0.0f);
          const int opposite = session_add_entity(sk, SKETCH_ENT_LINE, p2, p3, -1, 0.0f, 0.0f);
          const int left = session_add_entity(sk, SKETCH_ENT_LINE, p3, p0, -1, 0.0f, 0.0f);
          session_add_constraint(sk, SKETCH_CONS_PARALLEL, side, opposite, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_PARALLEL, right, left, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_PERPENDICULAR, side, right, 0, 0, 0.0f, nullptr);
          if ((typed_now & SKETCH_TYPED_FIRST) && session_length_constraint(sk, right) < 0) {
            session_add_constraint(
                sk, SKETCH_CONS_DISTANCE, right, right, SKETCH_SUB_P0, SKETCH_SUB_P1, width, "width");
          }
          if (typed_now & SKETCH_TYPED_THIRD) {
            session_add_constraint(
                sk, SKETCH_CONS_DISTANCE, side, side, SKETCH_SUB_P0, SKETCH_SUB_P1, height, "height");
          }
          const int diagonal = session_add_entity(sk, SKETCH_ENT_LINE, p0, p2, -1, 0.0f, 0.0f);
          sk->entities[diagonal].flag |= SKETCH_ENT_CONSTRUCTION;
          const int cent = session_point_entity(sk, session->anchor);
          session_add_constraint(sk, SKETCH_CONS_MIDPOINT, cent, diagonal, SKETCH_SUB_P0, 0, 0.0f, nullptr);
          session->active_line = side;
          session->prev_line = right;
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
          session->dim_mode = SKETCH_DIM_LENGTH;
          session->num.val_flag[0] = NUM_NO_ZERO;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
      else {
        session->phase = 0;
        session->anchor = -1;
        session->second = -1;
      }
    }
    else if (session_is_rect3(session) || session_is_parallelogram(session)) {
      /* A third point sets the rectangle height or both dimensions of a parallelogram. */
      const float z = (session->use_3d && session_idx_ok(sk, session->anchor)) ?
                          session_point_local_z(sk->points[session->anchor]) :
                          0.0f;
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->stroke_line = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        const int p1 = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
        if (p1 == session->anchor || len_v2v2(sk->points[p1].co, sk->points[session->anchor].co) < 1.0e-6f) {
          session_note(session, "三点矩形：第一条边的两端不能重合");
        }
        else {
          const int side = session_add_entity(sk, SKETCH_ENT_LINE, session->anchor, p1, -1, 0.0f, 0.0f);
          session_apply_guide_constraints(sk, session, side);
          session_live_constrain_line(session, sk, side);
          session->stroke_line = side;
          session->second = p1;
          session->phase = 2;
          session_store(C, session, sk);
        }
      }
      else if (session->stroke_line >= 0 && session->stroke_line < sk->entities_num &&
               session_idx_ok(sk, session->second))
      {
        /* Copies: adding the corners below grows the point array. */
        const float a[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
        float u[2] = {b[0] - a[0], b[1] - a[1]};
        const float width = normalize_v2(u);
        const float n[2] = {-u[1], u[0]};
        const float h = (xy[0] - b[0]) * n[0] + (xy[1] - b[1]) * n[1];
        if (std::fabs(h) < 1.0e-6f) {
          session_note(session,
                       session_is_parallelogram(session) ? "平行四边形：第三点必须离第一条边有距离" :
                                                           "三点矩形：第三点离第一条边太近，高度为 0");
        }
        else {
          const bool parallelogram = session_is_parallelogram(session);
          const int p2 = parallelogram ?
                             session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d) :
                             session_add_point(
                                 sk, b[0] + n[0] * h, b[1] + n[1] * h, 0, z, session->use_3d);
          const float offset[2] = {sk->points[p2].co[0] - b[0], sk->points[p2].co[1] - b[1]};
          const int p3 = session_add_point(
              sk,
              a[0] + (parallelogram ? offset[0] : n[0] * h),
              a[1] + (parallelogram ? offset[1] : n[1] * h),
              0,
              z,
              session->use_3d);
          const int bottom = session->stroke_line;
          const int right = session_add_entity(sk, SKETCH_ENT_LINE, session->second, p2, -1, 0.0f, 0.0f);
          const int top = session_add_entity(sk, SKETCH_ENT_LINE, p2, p3, -1, 0.0f, 0.0f);
          const int left = session_add_entity(sk, SKETCH_ENT_LINE, p3, session->anchor, -1, 0.0f, 0.0f);
          /* Both shapes keep opposite sides parallel; only the rectangle fixes a right angle. */
          session_add_constraint(sk, SKETCH_CONS_PARALLEL, bottom, top, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_PARALLEL, right, left, 0, 0, 0.0f, nullptr);
          if (!parallelogram) {
            session_add_constraint(sk, SKETCH_CONS_PERPENDICULAR, bottom, right, 0, 0, 0.0f, nullptr);
          }
          if ((typed_now & SKETCH_TYPED_FIRST) && session_length_constraint(sk, bottom) < 0) {
            session_add_constraint(
                sk, SKETCH_CONS_DISTANCE, bottom, bottom, SKETCH_SUB_P0, SKETCH_SUB_P1, width, "width");
          }
          if (!parallelogram && (typed_now & SKETCH_TYPED_THIRD)) {
            session_add_constraint(
                sk, SKETCH_CONS_DISTANCE, right, right, SKETCH_SUB_P0, SKETCH_SUB_P1, std::fabs(h), "height");
          }
          session->active_line = bottom;
          session->prev_line = right;
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
          session->stroke_line = -1;
          session->dim_mode = SKETCH_DIM_LENGTH;
          session->num.val_flag[0] = NUM_NO_ZERO;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
      else {
        session->phase = 0;
        session->anchor = -1;
        session->second = -1;
        session->stroke_line = -1;
      }
    }
    else if (session_c_shape_click(C, session, sk, xy, tol, place_tol)) {
      /* Polygon by edge, star, rounded rectangle (C1). */
    }
    else if (session_c_conic_click(C, session, sk, xy, tol)) {
      /* Parabola, hyperbola, catenary (C2). */
    }
    else if (session->tool == SKETCH_TOOL_RECT && session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor)) {
        const float cx = sk->points[session->anchor].co[0];
        const float cy = sk->points[session->anchor].co[1];
        const float dx = xy[0] - cx;
        const float dy = xy[1] - cy;
        const float z = session->use_3d ? session_point_local_z(sk->points[session->anchor]) : 0.0f;
        if (std::fabs(dx) < 1.0e-6f || std::fabs(dy) < 1.0e-6f) {
          session_note(session, "中心矩形：角不能和中心在同一条水平线或竖直线上");
        }
        else {
          const int center = session->anchor;
          /* The clicked corner snaps and binds; the other three mirror it through the center. */
          const int p2 = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
          const int p0 = session_add_point(sk, cx - dx, cy - dy, 0, z, session->use_3d);
          const int p1 = session_add_point(sk, cx + dx, cy - dy, 0, z, session->use_3d);
          const int p3 = session_add_point(sk, cx - dx, cy + dy, 0, z, session->use_3d);
          const int bottom = session_add_entity(sk, SKETCH_ENT_LINE, p0, p1, -1, 0.0f, 0.0f);
          const int right = session_add_entity(sk, SKETCH_ENT_LINE, p1, p2, -1, 0.0f, 0.0f);
          const int top = session_add_entity(sk, SKETCH_ENT_LINE, p2, p3, -1, 0.0f, 0.0f);
          const int left = session_add_entity(sk, SKETCH_ENT_LINE, p3, p0, -1, 0.0f, 0.0f);
          session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, bottom, -1, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, top, -1, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_VERTICAL, right, -1, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_VERTICAL, left, -1, 0, 0, 0.0f, nullptr);
          if (typed_now & SKETCH_TYPED_FIRST) {
            session_add_constraint(sk, SKETCH_CONS_DISTANCE, bottom, bottom, SKETCH_SUB_P0, SKETCH_SUB_P1, 2.0f * std::fabs(dx), "width");
          }
          if (typed_now & SKETCH_TYPED_SECOND) {
            session_add_constraint(sk, SKETCH_CONS_DISTANCE, right, right, SKETCH_SUB_P0, SKETCH_SUB_P1, 2.0f * std::fabs(dy), "height");
          }
 /* The center sits on the middle of a construction diagonal. */
          const int diagonal = session_add_entity(sk, SKETCH_ENT_LINE, p0, p2, -1, 0.0f, 0.0f);
          sk->entities[diagonal].flag |= SKETCH_ENT_CONSTRUCTION;
          const int cent = session_point_entity(sk, center);
          session_add_constraint(sk, SKETCH_CONS_MIDPOINT, cent, diagonal, SKETCH_SUB_P0, 0, 0.0f, nullptr);
          session->active_line = bottom;
          session->prev_line = right;
          session->phase = 0;
          session->anchor = -1;
          session->dim_mode = SKETCH_DIM_LENGTH;
          session->num.val_flag[0] = NUM_NO_ZERO;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_RECT) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor)) {
        const float ax = sk->points[session->anchor].co[0];
        const float ay = sk->points[session->anchor].co[1];
        const float x1 = xy[0];
        const float y1 = xy[1];
        const float z = session->use_3d ? session_point_local_z(sk->points[session->anchor]) : 0.0f;
        /* The far corner is the one the cursor placed: it snaps and binds like any point. */
        const int p2 = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
        if (p2 == session->anchor || std::fabs(x1 - ax) < 1.0e-6f || std::fabs(y1 - ay) < 1.0e-6f) {
          session_note(session, "矩形的两个角不能在同一条水平线或竖直线上");
          session->phase = 0;
          session->anchor = -1;
          BKE_sketch_free(sk);
          session_show_status(C, session);
          session->keep_status = false;
          return OPERATOR_RUNNING_MODAL;
        }
        const int p1 = session_add_point(sk, x1, ay, 0, z, session->use_3d);
        const int p3 = session_add_point(sk, ax, y1, 0, z, session->use_3d);
        const int bottom = session_add_entity(sk, SKETCH_ENT_LINE, session->anchor, p1, -1, 0.0f, 0.0f);
        const int right = session_add_entity(sk, SKETCH_ENT_LINE, p1, p2, -1, 0.0f, 0.0f);
        const int top = session_add_entity(sk, SKETCH_ENT_LINE, p2, p3, -1, 0.0f, 0.0f);
        const int left = session_add_entity(sk, SKETCH_ENT_LINE, p3, session->anchor, -1, 0.0f, 0.0f);
        /* All four sides: with only the bottom and the right held, the third corner was free and
         * the rectangle sheared when dragged. */
        session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, bottom, -1, 0, 0, 0.0f, nullptr);
        session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, top, -1, 0, 0, 0.0f, nullptr);
        session_add_constraint(sk, SKETCH_CONS_VERTICAL, right, -1, 0, 0, 0.0f, nullptr);
        session_add_constraint(sk, SKETCH_CONS_VERTICAL, left, -1, 0, 0, 0.0f, nullptr);
        if (typed_now & SKETCH_TYPED_FIRST) {
          session_add_constraint(sk, SKETCH_CONS_DISTANCE, bottom, bottom, SKETCH_SUB_P0, SKETCH_SUB_P1, std::fabs(x1 - ax), "width");
        }
        if (typed_now & SKETCH_TYPED_SECOND) {
          session_add_constraint(sk, SKETCH_CONS_DISTANCE, right, right, SKETCH_SUB_P0, SKETCH_SUB_P1, std::fabs(y1 - ay), "height");
        }
        session->active_line = bottom;
        session->prev_line = right;
        session->phase = 0;
        session->anchor = -1;
        session->dim_mode = SKETCH_DIM_LENGTH;
        session->num.val_flag[0] = NUM_NO_ZERO;
        if (session_auto_ref(C)) {
          session_measure_drawn(sk, session->stroke_ent);
        }
        session_solve(C, session, sk, true);
      }
    }
    else if (session->tool == SKETCH_TOOL_CONIC) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        session->second = session_place_snapped(sk, session, xy, tol, false, session->hover_z, session->use_3d);
        session->phase = (session->second == session->anchor) ? 1 : 2;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor) && session_idx_ok(sk, session->second)) {
        const float rho = session_conic_rho(session);
        const int shoulder = session_place_snapped(sk, session, xy, place_tol, false, session->hover_z, session->use_3d);
        if (shoulder == session->anchor || shoulder == session->second) {
          session_note(session, "圆锥曲线：肩点不能和端点重合");
        }
        else {
          const int conic = session_add_entity(
              sk, SKETCH_ENT_CONIC, session->anchor, session->second, shoulder, session_conic_weight(rho), 0.0f);
          /* Rho is a shape value, not something the solver moves. */
          sk->entities[conic].flag |= SKETCH_ENT_RADIUS_FIXED;
          session->active_line = conic;
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
          session_solve(C, session, sk, true);
          char note[128];
          SNPRINTF(note, "已画出圆锥曲线，rho = %.3f。拖肩点改形状", rho);
          session_note(session, note);
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_ARC3) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        session->second = session_place_snapped(sk, session, xy, tol, false, session->hover_z, session->use_3d);
        session->phase = 2;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor) && session_idx_ok(sk, session->second)) {
        const float a[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
        float center[2];
        float radius = 0.0f;
        if (!session_circle_through(a, b, xy, center, &radius)) {
          session_note(session, "这三点几乎在一条直线上，画不出圆弧");
        }
        else {
          const float sweep = session_sweep_via(center, a, b, xy);
          const float z = session->use_3d ? session->hover_z : 0.0f;
          const int cpt = session_add_point(sk, center[0], center[1], 0, z, session->use_3d);
          const int arc = session_add_entity(sk, SKETCH_ENT_ARC, cpt, session->anchor, session->second, radius, sweep);
          session->active_circle = arc;
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_TARC) {
      if (session->phase == 0) {
        const int curve = session_nearest_curve(sk, xy, tol);
        int end_pt = -1;
        float best = tol * 1.6f;
        if (curve >= 0) {
          const SketchEntity &e = sk->entities[curve];
          const int tips[2] = {(e.type == SKETCH_ENT_LINE) ? e.p0 : e.p1, (e.type == SKETCH_ENT_LINE) ? e.p1 : e.p2};
          for (int tip : tips) {
            if (!session_idx_ok(sk, tip)) {
              continue;
            }
            const float d = len_v2v2(sk->points[tip].co, xy);
            if (d < best) {
              best = d;
              end_pt = tip;
            }
          }
        }
        if (end_pt < 0) {
          session_note(session, "相切弧：请点在一条直线或圆弧的端点上");
        }
        else {
          session->active_line = curve;
          session->anchor = end_pt;
          session->phase = 1;
          session_note(session, "已抓住端点。再点终点，弧会沿这条边的切线出去");
        }
      }
      else if (session_idx_ok(sk, session->anchor) && session->active_line >= 0) {
        float center[2];
        float radius = 0.0f;
        float sweep = 0.0f;
        if (!session_tangent_arc_geom(sk, session->active_line, session->anchor, xy, center, &radius, &sweep)) {
          session_note(session, "这个终点和切线几乎共线，放不下圆弧");
        }
        else {
          const float z = session->use_3d ? session->hover_z : session_point_local_z(sk->points[session->anchor]);
          const int cpt = session_add_point(sk, center[0], center[1], 0, z, session->use_3d);
          const float a0 = std::atan2(sk->points[session->anchor].co[1] - center[1],
                                      sk->points[session->anchor].co[0] - center[0]);
          const float end_xy[2] = {center[0] + std::cos(a0 + sweep) * radius,
                                   center[1] + std::sin(a0 + sweep) * radius};
          const int end = session_place_snapped(sk, session, end_xy, tol * 0.25f, false, z, session->use_3d);
          const int from = session->active_line;
          const int arc = session_add_entity(sk, SKETCH_ENT_ARC, cpt, session->anchor, end, radius, sweep);
          session_add_constraint(sk, SKETCH_CONS_TANGENT, from, arc, 0, 0, 0.0f, nullptr);
          session->active_circle = arc;
          session->active_line = arc;
          session->phase = 0;
          session->anchor = -1;
          session_solve(C, session, sk, true);
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_ELLIPSE && session_is_ellipse_arc(session) &&
             session->phase == 3 && session_idx_ok(sk, session->anchor) &&
             session->ellipse_arc_ent >= 0 && session->ellipse_arc_ent < sk->entities_num)
    {
      const SketchEntity &e = sk->entities[session->ellipse_arc_ent];
      const float rot = session_ellipse_rot(e);
      const float t = session_ellipse_param(sk->points[session->anchor].co, e.radius, e.sweep, rot, xy);
      float point[2];
      session_ellipse_at(sk->points[session->anchor].co, e.radius, e.sweep, rot, t, point);
      session->second = session_add_point(
          sk, point[0], point[1], 0, session_point_local_z(sk->points[session->anchor]), session->use_3d);
      session->phase = 4;
      session_store(C, session, sk);
    }
    else if (session->tool == SKETCH_TOOL_ELLIPSE && session_is_ellipse_arc(session) &&
             session->phase == 4 && session_idx_ok(sk, session->anchor) &&
             session_idx_ok(sk, session->second) && session->ellipse_arc_ent >= 0 &&
             session->ellipse_arc_ent < sk->entities_num)
    {
      SketchEntity &e = sk->entities[session->ellipse_arc_ent];
      const float rot = session_ellipse_rot(e);
      const float t0 = session_ellipse_param(
          sk->points[session->anchor].co, e.radius, e.sweep, rot, sk->points[session->second].co);
      const float t1 = session_ellipse_param(sk->points[session->anchor].co, e.radius, e.sweep, rot, xy);
      float sweep = t1 - t0;
      if (sweep <= 1.0e-4f) {
        sweep += 6.2831853f;
      }
      if (sweep >= 6.2830853f) {
        session_note(session, "椭圆弧的起点和终点不能重合");
      }
      else {
        float end[2];
        session_ellipse_at(sk->points[session->anchor].co, e.radius, e.sweep, rot, t1, end);
        e.p1 = session->second;
        e.p2 = session_add_point(
            sk, end[0], end[1], 0, session_point_local_z(sk->points[session->anchor]), session->use_3d);
        session->active_circle = session->ellipse_arc_ent;
        session->active_line = session->ellipse_arc_ent;
        session->ellipse_arc_ent = -1;
        session->phase = 0;
        session->anchor = -1;
        session->second = -1;
        session_solve(C, session, sk, true);
      }
    }
    else if (session_is_ellipse_corner(session)) {
      /* Opposite corners of an axis-aligned box. The center ellipse, which turns, is unchanged. */
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor)) {
        const float ax = sk->points[session->anchor].co[0];
        const float ay = sk->points[session->anchor].co[1];
        const float dx = xy[0] - ax;
        const float dy = xy[1] - ay;
        if (std::fabs(dx) < 1.0e-6f || std::fabs(dy) < 1.0e-6f) {
          session_note(session, "对角框椭圆：外接矩形的宽和高都不能为 0");
        }
        else {
          const float z = session_point_local_z(sk->points[session->anchor]);
          const float cx = ax + 0.5f * dx;
          const float cy = ay + 0.5f * dy;
          const float rx = 0.5f * std::fabs(dx);
          const float ry = 0.5f * std::fabs(dy);
          int center = session->anchor;
          if (session_point_is_free(sk, session->anchor)) {
            sk->points[center].co[0] = cx;
            sk->points[center].co[1] = cy;
          }
          else {
            center = session_add_point(sk, cx, cy, 0, z, session->use_3d);
          }
          const int major = session_add_point(sk, cx + rx, cy, 0, z, session->use_3d);
          const int minor = session_add_point(sk, cx, cy + ry, 0, z, session->use_3d);
          const int ell = session_add_entity(sk, SKETCH_ENT_ELLIPSE, center, -1, -1, rx, ry);
          session_ellipse_set_rot(sk->entities[ell], 0.0f);
          const int major_axis = session_add_entity(sk, SKETCH_ENT_LINE, center, major, -1, 0.0f, 0.0f);
          const int minor_axis = session_add_entity(sk, SKETCH_ENT_LINE, center, minor, -1, 0.0f, 0.0f);
          sk->entities[major_axis].flag |= SKETCH_ENT_CONSTRUCTION;
          sk->entities[minor_axis].flag |= SKETCH_ENT_CONSTRUCTION;
          const int major_pt = session_point_entity(sk, major);
          const int minor_pt = session_point_entity(sk, minor);
          session_hidden_constraint(sk, SKETCH_CONS_ELLIPSE_AXIS, ell, major_pt, 0, SKETCH_SUB_P0, 0.0f);
          session_hidden_constraint(sk, SKETCH_CONS_ELLIPSE_AXIS, ell, minor_pt, 1, SKETCH_SUB_P0, 0.0f);
          session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, major_axis, -1, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_VERTICAL, minor_axis, -1, 0, 0, 0.0f, nullptr);
          if (typed_now & SKETCH_TYPED_FIRST) {
            session_add_constraint(
                sk, SKETCH_CONS_DISTANCE, major_axis, major_axis, SKETCH_SUB_P0, SKETCH_SUB_P1, rx, "width");
          }
          if (typed_now & SKETCH_TYPED_SECOND) {
            session_add_constraint(
                sk, SKETCH_CONS_DISTANCE, minor_axis, minor_axis, SKETCH_SUB_P0, SKETCH_SUB_P1, ry, "height");
          }
          session->active_circle = ell;
          session->active_line = major_axis;
          session->phase = 0;
          session->anchor = -1;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_ELLIPSE) {
      /* Center, then the end of the major axis (its length and direction), then the minor
       * radius across it. Both radii and the turn stay free, held by two construction axes
 * whose lengths are the dimensions. */
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        if (len_v2v2(xy, sk->points[session->anchor].co) < 1.0e-5f) {
          session_note(session, "椭圆：长轴端点不能和中心重合");
        }
        else {
          session->second = session_place_snapped(sk, session, xy, place_tol, false, session->hover_z, session->use_3d);
          session->phase = 2;
          session_store(C, session, sk);
        }
      }
      else if (session_idx_ok(sk, session->anchor) && session_idx_ok(sk, session->second)) {
        const float c[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float m[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
        const float rx = len_v2v2(c, m);
        const float rot = std::atan2(m[1] - c[1], m[0] - c[0]);
        const float ry = std::fabs((xy[0] - c[0]) * -std::sin(rot) + (xy[1] - c[1]) * std::cos(rot));
        if (rx < 1.0e-5f || ry < 1.0e-5f) {
          session_note(session, "椭圆的两个半径都要大于 0");
        }
        else {
          const float z = session_point_local_z(sk->points[session->anchor]);
          const int ell = session_add_entity(sk, SKETCH_ENT_ELLIPSE, session->anchor, -1, -1, rx, ry);
          session_ellipse_set_rot(sk->entities[ell], rot);
          const int minor = session_add_point(sk,
                                              c[0] - std::sin(rot) * ry,
                                              c[1] + std::cos(rot) * ry,
                                              0,
                                              z,
                                              session->use_3d);
          const int major_axis = session_add_entity(sk, SKETCH_ENT_LINE, session->anchor, session->second, -1, 0.0f, 0.0f);
          const int minor_axis = session_add_entity(sk, SKETCH_ENT_LINE, session->anchor, minor, -1, 0.0f, 0.0f);
          sk->entities[major_axis].flag |= SKETCH_ENT_CONSTRUCTION;
          sk->entities[minor_axis].flag |= SKETCH_ENT_CONSTRUCTION;
          const int major_pt = session_point_entity(sk, session->second);
          const int minor_pt = session_point_entity(sk, minor);
          session_hidden_constraint(sk, SKETCH_CONS_ELLIPSE_AXIS, ell, major_pt, 0, SKETCH_SUB_P0, 0.0f);
          session_hidden_constraint(sk, SKETCH_CONS_ELLIPSE_AXIS, ell, minor_pt, 1, SKETCH_SUB_P0, 0.0f);
          session->active_circle = ell;
          session->active_line = major_axis;
          if (session_is_ellipse_arc(session)) {
            session->ellipse_arc_ent = ell;
            session->second = -1;
            session->phase = 3;
            session_store(C, session, sk);
          }
          else {
            session->phase = 0;
            session->anchor = -1;
            session->second = -1;
            if (session_auto_ref(C)) {
              session_measure_drawn(sk, session->stroke_ent);
            }
            session_solve(C, session, sk, true);
          }
        }
      }
      else {
        session->phase = 0;
        session->anchor = -1;
        session->second = -1;
      }
    }
    else if (session->tool == SKETCH_TOOL_POLYGON) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor)) {
        int sides = 6;
        if (hasNumInput(&session->num)) {
          sides = std::clamp(int(session->num.val[0] + 0.5), 3, 24);
        }
        /* Circumscribed: the cursor is the middle of a side, the corners lie further out. */
        const bool outside = session->shape == SKETCH_SHAPE_CENTER_OR_2POINT;
        /* A copy: adding the corners below grows the point array. */
        const float c[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float click_radius = len_v2v2(c, xy);
        if (click_radius < 1.0e-5f) {
          session_note(session, "多边形半径太小");
        }
        else {
          const float z = session->use_3d ? session->hover_z : 0.0f;
          const float orientation = std::atan2(xy[1] - c[1], xy[0] - c[0]);
          session->active_line = session_polygon_build(
              sk, session->anchor, c, click_radius, sides, orientation, outside, z, session->use_3d);
          session->phase = 0;
          session->anchor = -1;
          session_num_reset(session);
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
    }
    else if (session_is_slot_arc(session)) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->second = -1;
        session->ellipse_arc_ent = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        const float z = session_point_local_z(sk->points[session->anchor]);
        const int p = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
        const float min_distance = len_v2v2(sk->points[p].co, sk->points[session->anchor].co);
        if (min_distance < 1.0e-5f) {
          session_note(session, "槽弧：起点和终点不能重合");
        }
        else {
          session->second = p;
          session->phase = 2;
          session_store(C, session, sk);
        }
      }
      else if (session->phase == 2 && session_idx_ok(sk, session->second)) {
        float center[2];
        float radius = 0.0f;
        float sweep = 0.0f;
        int center_point = session->anchor;
        int end_point = session->second;
        bool valid = false;
        if (session->shape == SKETCH_SHAPE_SLOT_ARC3) {
          const float a[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
          const float b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
          valid = session_circle_through(a, b, xy, center, &radius);
          if (valid) {
            sweep = session_sweep_via(center, a, b, xy);
            center_point = session_add_point(
                sk, center[0], center[1], 0, session->hover_z, session->use_3d);
          }
        }
        else {
          const float *c = sk->points[session->anchor].co;
          const float *start = sk->points[session->second].co;
          radius = len_v2v2(c, start);
          const float candidate[2] = {xy[0] - c[0], xy[1] - c[1]};
          const float candidate_len = len_v2(candidate);
          if (radius > 1.0e-5f && candidate_len > 1.0e-5f) {
            const float a0 = std::atan2(start[1] - c[1], start[0] - c[0]);
            const float a1 = std::atan2(candidate[1], candidate[0]);
            sweep = session_wrap_tau(a1 - a0);
            const float z = session_point_local_z(sk->points[session->anchor]);
            end_point = session_add_point(
                sk, c[0] + std::cos(a1) * radius, c[1] + std::sin(a1) * radius, 0, z, session->use_3d);
            valid = sweep > 1.0e-4f && sweep < 6.2830853f;
          }
        }
        if (!valid || radius <= 1.0e-5f || std::fabs(sweep) <= 1.0e-4f) {
          session_note(session, "槽弧：这三点不能确定有效的圆弧");
        }
        else {
          const int path = session_add_entity(
              sk, SKETCH_ENT_ARC, center_point, session->shape == SKETCH_SHAPE_SLOT_ARC3 ?
                                                    session->anchor :
                                                    session->second,
              end_point, radius, sweep);
          sk->entities[path].flag |= SKETCH_ENT_CONSTRUCTION;
          sk->entities[path].flag |= SKETCH_ENT_RADIUS_FIXED;
          session->ellipse_arc_ent = path;
          session->phase = 3;
          session_store(C, session, sk);
        }
      }
      else if (session->phase == 3 && session_idx_ok(sk, session->ellipse_arc_ent)) {
        const SketchEntity path = sk->entities[session->ellipse_arc_ent];
        const float *c = sk->points[path.p0].co;
        const float cursor_radius = len_v2v2(c, xy);
        const float half_width = std::fabs(cursor_radius - path.radius);
        int outer = -1;
        int inner = -1;
        if (session_build_arc_slot(sk, session->ellipse_arc_ent, half_width, &outer, &inner)) {
          const int end_cap = sk->entities_num - 3;
          if (typed_now & SKETCH_TYPED_THIRD) {
            session_add_radius(sk, end_cap, half_width, false);
          }
          session->active_circle = outer;
          session->active_line = inner;
          session->anchor = -1;
          session->second = -1;
          session->ellipse_arc_ent = -1;
          session->phase = 0;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
        else {
          session_note(session, "槽弧：半宽必须大于 0，且小于中心线半径");
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_SLOT) {
      /* Center to center like a line, then the width. Two half circles and two sides, held
       * tangent, the radii equal; the center distance and the radius are the dimensions. */
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->stroke_line = -1;
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session->phase == 1) {
        const float z = session_point_local_z(sk->points[session->anchor]);
        const int c2 = session_place_snapped(sk, session, xy, place_tol, false, z, session->use_3d);
        if (c2 == session->anchor || len_v2v2(sk->points[c2].co, sk->points[session->anchor].co) < 1.0e-6f) {
          session_note(session, "槽：两个圆心不能重合");
        }
        else {
          const int axis = session_add_entity(sk, SKETCH_ENT_LINE, session->anchor, c2, -1, 0.0f, 0.0f);
          sk->entities[axis].flag |= SKETCH_ENT_CONSTRUCTION;
          session_apply_guide_constraints(sk, session, axis);
          session_live_constrain_line(session, sk, axis);
          session->stroke_line = axis;
          session->second = c2;
          session->phase = 2;
          session_store(C, session, sk);
        }
      }
      else if (session->stroke_line >= 0 && session_idx_ok(sk, session->second)) {
        const bool overall = session->shape == SKETCH_SHAPE_SLOT_OVERALL;
        const bool centered = session->shape == SKETCH_SHAPE_SLOT_CENTERED;
        const float input_a[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float input_b[2] = {sk->points[session->second].co[0], sk->points[session->second].co[1]};
        float d[2] = {input_b[0] - input_a[0], input_b[1] - input_a[1]};
        const float distance = normalize_v2(d);
        const float n[2] = {-d[1], d[0]};
        const float r = std::fabs((xy[0] - input_a[0]) * n[0] + (xy[1] - input_a[1]) * n[1]);
        const float half_span = centered ? distance : overall ? 0.5f * distance : 0.0f;
        if (r < 1.0e-5f) {
          session_note(session, "槽：宽度要大于 0");
        }
        else if ((overall || centered) && r >= half_span - 1.0e-5f) {
          session_note(session, "槽：半径必须小于总长的一半");
        }
        else {
          const float z = session_point_local_z(sk->points[session->anchor]);
          float outer_a[2], outer_b[2], center_a[2], center_b[2], midpoint[2];
          float axis_length = distance;
          int outside_a = session->anchor;
          int outside_b = session->second;
          int cap_a = session->anchor;
          int cap_b = session->second;
          if (overall) {
            copy_v2_v2(outer_a, input_a);
            copy_v2_v2(outer_b, input_b);
            midpoint[0] = 0.5f * (input_a[0] + input_b[0]);
            midpoint[1] = 0.5f * (input_a[1] + input_b[1]);
            center_a[0] = input_a[0] + d[0] * r;
            center_a[1] = input_a[1] + d[1] * r;
            center_b[0] = input_b[0] - d[0] * r;
            center_b[1] = input_b[1] - d[1] * r;
          }
          else if (centered) {
            midpoint[0] = input_a[0];
            midpoint[1] = input_a[1];
            outer_a[0] = input_a[0] - d[0] * distance;
            outer_a[1] = input_a[1] - d[1] * distance;
            outer_b[0] = input_a[0] + d[0] * distance;
            outer_b[1] = input_a[1] + d[1] * distance;
            center_a[0] = input_a[0] - d[0] * (distance - r);
            center_a[1] = input_a[1] - d[1] * (distance - r);
            center_b[0] = input_a[0] + d[0] * (distance - r);
            center_b[1] = input_a[1] + d[1] * (distance - r);
            outside_a = session_add_point(sk, outer_a[0], outer_a[1], 0, z, session->use_3d);
            outside_b = session_add_point(sk, outer_b[0], outer_b[1], 0, z, session->use_3d);
            sk->entities[session->stroke_line].p0 = outside_a;
            sk->entities[session->stroke_line].p1 = outside_b;
            axis_length = 2.0f * distance;
          }
          else {
            copy_v2_v2(center_a, input_a);
            copy_v2_v2(center_b, input_b);
            outer_a[0] = input_a[0] - d[0] * r;
            outer_a[1] = input_a[1] - d[1] * r;
            outer_b[0] = input_b[0] + d[0] * r;
            outer_b[1] = input_b[1] + d[1] * r;
            midpoint[0] = 0.5f * (input_a[0] + input_b[0]);
            midpoint[1] = 0.5f * (input_a[1] + input_b[1]);
          }
          if (overall || centered) {
            cap_a = session_add_point(sk, center_a[0], center_a[1], 0, z, session->use_3d);
            cap_b = session_add_point(sk, center_b[0], center_b[1], 0, z, session->use_3d);
          }
          const int a1 = session_add_point(sk, center_a[0] + n[0] * r, center_a[1] + n[1] * r, 0, z, session->use_3d);
          const int b1 = session_add_point(sk, center_b[0] + n[0] * r, center_b[1] + n[1] * r, 0, z, session->use_3d);
          const int b2 = session_add_point(sk, center_b[0] - n[0] * r, center_b[1] - n[1] * r, 0, z, session->use_3d);
          const int a2 = session_add_point(sk, center_a[0] - n[0] * r, center_a[1] - n[1] * r, 0, z, session->use_3d);
          const int top = session_add_entity(sk, SKETCH_ENT_LINE, a1, b1, -1, 0.0f, 0.0f);
          const int bottom = session_add_entity(sk, SKETCH_ENT_LINE, b2, a2, -1, 0.0f, 0.0f);
          /* Both ends turn the short way round the outside: from +n to -n through the far side. */
          const int end_b = session_add_entity(sk, SKETCH_ENT_ARC, cap_b, b1, b2, r, -3.14159265f);
          const int end_a = session_add_entity(sk, SKETCH_ENT_ARC, cap_a, a2, a1, r, -3.14159265f);
          session_add_constraint(sk, SKETCH_CONS_TANGENT, top, end_b, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_TANGENT, top, end_a, 0, 0, 0.0f, nullptr);
          session_add_constraint(sk, SKETCH_CONS_EQUAL, end_a, end_b, 0, 0, 0.0f, nullptr);
          if (overall || centered) {
            const int midpoint_point = centered ? session->anchor :
                session_add_point(sk, midpoint[0], midpoint[1], 0, z, session->use_3d);
            const int midpoint_ent = session_point_entity(sk, midpoint_point);
            session_hidden_constraint(
                sk, SKETCH_CONS_MIDPOINT, midpoint_ent, session->stroke_line, SKETCH_SUB_P0, 0, 0.0f);
            const int outside_ents[2] = {session_point_entity(sk, outside_a), session_point_entity(sk, outside_b)};
            const int cap_arcs[2] = {end_a, end_b};
            const int centers[2] = {cap_a, cap_b};
            for (int side = 0; side < 2; side++) {
              const int radial = session_add_entity(
                  sk, SKETCH_ENT_LINE, centers[side], side == 0 ? outside_a : outside_b, -1, 0.0f, 0.0f);
              sk->entities[radial].flag |= SKETCH_ENT_CONSTRUCTION;
              session_hidden_constraint(sk,
                                        SKETCH_CONS_PARALLEL,
                                        radial,
                                        session->stroke_line,
                                        0,
                                        0,
                                        0.0f);
              session_hidden_constraint(sk,
                                        SKETCH_CONS_COINCIDENT,
                                        outside_ents[side],
                                        cap_arcs[side],
                                        SKETCH_SUB_P0,
                                        SKETCH_SUB_BODY,
                                        0.0f);
            }
          }
          if (typed_now & SKETCH_TYPED_THIRD) {
            char name[32];
            SNPRINTF(name, "radius%d", end_b);
            session_add_constraint(sk, SKETCH_CONS_DISTANCE, end_b, end_b, SKETCH_SUB_P0, SKETCH_SUB_P1, r, name);
          }
          if ((typed_now & SKETCH_TYPED_FIRST) && session_length_constraint(sk, session->stroke_line) < 0) {
            session_add_constraint(sk,
                                   SKETCH_CONS_DISTANCE,
                                   session->stroke_line,
                                   session->stroke_line,
                                   SKETCH_SUB_P0,
                                   SKETCH_SUB_P1,
                                   axis_length,
                                   "slot");
          }
          session->active_circle = end_b;
          session->active_line = top;
          session->prev_line = bottom;
          session->phase = 0;
          session->anchor = -1;
          session->second = -1;
          session->stroke_line = -1;
          if (session_auto_ref(C)) {
            session_measure_drawn(sk, session->stroke_ent);
          }
          session_solve(C, session, sk, true);
        }
      }
      else {
        session->phase = 0;
        session->anchor = -1;
        session->second = -1;
        session->stroke_line = -1;
      }
    }
    else if (session->tool == SKETCH_TOOL_SPLINE && session->phase == 0 && (event->modifier & KM_SHIFT) &&
             session_nearest_point(sk, mouse_xy, tol) < 0 && session_nearest_curve(sk, mouse_xy, tol) >= 0 &&
             sk->entities[session_nearest_curve(sk, mouse_xy, tol)].type == SKETCH_ENT_SPLINE)
    {
 /* Shift+click in the middle of a curve puts a point into it there, as Alt+I. */
      session_run_curve_edit(C, session, sk, SKETCH_KM_CURVE_INSERT, mouse_xy, tol);
    }
    else if (session->tool == SKETCH_TOOL_SPLINE) {
      /* Each click adds a point; Enter or a right click ends the curve. Clicking the last point
 * again ends it too, as a double click does in. */
      const float z = (session->phase > 0 && session_idx_ok(sk, session->anchor)) ?
                          session_point_local_z(sk->points[session->anchor]) :
                          session->hover_z;
      const int p = session_place_snapped(sk, session, xy, place_tol, session->phase == 0, z, session->use_3d);
      /* The far end of the curve the stroke goes on from: back there closes it (35.1). */
      const Vector<int> reenter_pts = session_cv_reenter_points(session, sk);
      const bool reenter_close = session->phase > 0 && !reenter_pts.is_empty() && p == reenter_pts.first() &&
                                 int(reenter_pts.size() + session->spline_pts.size()) >= 3;
      if (session->phase > 0 && p == session->anchor) {
        session_finish_spline(C, session, sk);
      }
      else if (reenter_close ||
               (session->phase > 0 && session->spline_pts.size() >= 3 && p == session->spline_pts.first()))
      {
        /* Back at the first point: a closed curve. */
        session_finish_spline(C, session, sk, true);
      }
      else {
        if (session->phase == 0 && (event->modifier & KM_SHIFT) && session_draw_mode(C) == SKETCH_DRAW_PLAIN) {
 /* Shift on a free end of a curve of this kind: go on drawing that curve. A
           * plain click there starts a new curve joined to it, as it always did. */
          bool at_start = false;
          const int from = session_cv_end_of(sk, p, session->shape == SKETCH_SHAPE_CENTER_OR_2POINT, &at_start);
          session->reenter_ent = from;
          session->reenter_uid = (from >= 0) ? sk->entities[from].uid : 0;
          session->reenter_start = at_start;
          if (from >= 0) {
            session_note(session, "接着画这条曲线：继续点下一个点，回车结束；点它的另一端闭合");
          }
        }
        session->spline_pts.append(p);
        session->anchor = p;
        session->phase = std::min(session->phase + 1, 8);
        session_store(C, session, sk);
      }
    }
    else if (session->tool == SKETCH_TOOL_FREEHAND) {
      if (session->phase == 0 && session_face_stroke_begin(C, session, sk, event)) {
        /* On the model: the stroke follows it (41.3). */
      }
      else if (session->phase == 0) {
        session_freehand_begin(session, sk, mouse_xy);
      }
    }
    else if (session->tool == SKETCH_TOOL_SPIRAL) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->phase = 1;
        session_store(C, session, sk);
      }
      else if (session_idx_ok(sk, session->anchor)) {
        /* A copy: adding the turns below grows the point array. */
        const float c[2] = {sk->points[session->anchor].co[0], sk->points[session->anchor].co[1]};
        const float radius = len_v2v2(c, xy);
        if (radius < 1.0e-5f) {
          session_note(session, "螺旋线半径太小");
        }
        else {
          const float z = session->use_3d ? session->hover_z : 0.0f;
          int turns = 2;
          if (hasNumInput(&session->num)) {
            turns = std::clamp(int(std::lround(session->num.val[0])), 1, 32);
          }
          session->active_line = session_spiral_build(sk, c, radius, turns, z, session->use_3d);
          session->phase = 0;
          session->anchor = -1;
          session_num_reset(session);
          session_solve(C, session, sk, true);
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_EXTEND && session->extend_drag) {
      session_extend_drag_click(C, session, sk, xy);
    }
    else if (session->tool == SKETCH_TOOL_EXTEND && session->extend_method != 0) {
      const int ent = session_nearest_curve(sk, xy, tol);
      const float length = (hasNumInput(&session->num) && session->num.val[0] > 0.0) ? float(session->num.val[0]) : 0.0f;
      if (ent < 0 || !session_extend_with_method(sk, ent, xy, session->extend_method, length, -1, -1)) {
        session_note(session, "延伸：这一头沿当前延法接不出去（闭合曲线没有端点）");
      }
      else {
        session_num_reset(session);
        session_solve(C, session, sk, true);
        session_note(session, session->extend_method == 1 ? "已沿切线接直线" :
                               session->extend_method == 2 ? "已沿切线接圆弧" : "已沿曲线光滑延伸");
      }
    }
    else if (session->tool == SKETCH_TOOL_EXTEND) {
      const int ent = session_nearest_curve(sk, xy, tol);
      const bool curve = ent >= 0 &&
                         ELEM(sk->entities[ent].type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC);
 /* Alt: on along the tangent with a line, not along the curve. */
      const bool linear = curve && (event->modifier & KM_ALT) != 0;
      if (ent < 0 || (sk->entities[ent].type != SKETCH_ENT_LINE && !curve)) {
        session_note(session, "延伸：请点在直线、圆弧、椭圆弧、圆锥曲线或样条要延长的那一头");
      }
      else if (linear) {
        bool reached = false;
        SketchCurve c;
        const float fallback = (hasNumInput(&session->num) && session->num.val[0] > 0.0) ?
                                   float(session->num.val[0]) :
                                   (session_curve(sk, ent, c) ? float(c.length) * 0.25f : 0.0f);
        const int line = session_extend_linear(sk, ent, xy, fallback, &reached);
        if (line >= 0) {
          session_num_reset(session);
          session->active_line = line;
          session_publish(C, session, sk);
          session_solve(C, session, sk, true);
          session_note(session,
                       reached ? "已沿端点切线接一段直线，到最近的交点，和曲线相切" :
                                 "已沿端点切线接一段直线（前面没有交点：长度是打的数，没打就是曲线长的四分之一），和曲线相切");
        }
        else {
          session_note(session, "延伸：这一头接不出直线（闭合曲线没有端点）");
        }
      }
      else if (curve) {
        if (session_extend_curve(sk, ent, xy)) {
          session_publish(C, session, sk);
          session_solve(C, session, sk, true);
          session_note(session, "已沿曲线自身延伸到最近的交点（样条沿末段多项式，圆弧、椭圆弧沿圆和椭圆，圆锥曲线沿自身）。Alt+点击是沿切线接直线");
        }
        else {
          session_note(session, "延伸：这一头前面没有可以到达的线。Alt+点击沿切线接一段直线");
        }
      }
      else if (session_extend_line(sk, ent, xy)) {
        session->active_line = ent;
        session_solve(C, session, sk, true);
        if (!session->keep_status) {
          session_note(session, "已延伸到最近的交点。没有交点时，就延伸到光标的投影");
        }
      }
      else {
        session_note(session, "这条线没有延伸");
      }
    }
    else if (session->tool == SKETCH_TOOL_SPLIT) {
      const int ent = session_nearest_curve(sk, xy, tol);
      const bool curve = ent >= 0 && ELEM(sk->entities[ent].type,
                                         SKETCH_ENT_ARC,
                                         SKETCH_ENT_ELLIPSE,
                                         SKETCH_ENT_SPLINE,
                                         SKETCH_ENT_CONIC);
      if (ent < 0 || (sk->entities[ent].type != SKETCH_ENT_LINE && !curve)) {
        session_note(session, "切开：请点在一条和别的线相交的直线或曲线上");
      }
      else if (curve) {
        const bool fit = (sk->entities[ent].flag & SKETCH_ENT_FIT) != 0;
        bool dimension_used = false;
        if (session_split_curve(sk, ent, &dimension_used)) {
          session_publish(C, session, sk);
          session_note(session, fit ? "已在交点处切开。通过点曲线切开后，每段改成形状不变的控制点曲线" : "已在交点处切开，形状不变");
        }
        else {
          session_note(session,
                       dimension_used ? "切开会移除整弧的角度或长度尺寸；请先解除其他尺寸对它的表达式引用" :
                                        "这条曲线上没有可以切开的交点（闭合曲线要两个交点）");
        }
      }
      else if (session_split_line(sk, ent)) {
        session_publish(C, session, sk);
        session_note(session, "已在交点处切开。原来的整段改成了构造线");
      }
      else {
        session_note(session, "这条线上没有可以切开的交点");
      }
    }
    else if (session->tool == SKETCH_TOOL_CHAMFER) {
      const int line = session_nearest_curve(sk, xy, tol);
      if (line < 0 || sk->entities[line].type == SKETCH_ENT_POINT) {
        session_note(session, "斜切：请点在直线、圆弧、椭圆弧、圆锥曲线或样条上");
      }
      else if (session->active_line >= 0 && session->active_line != line &&
               session->active_line < sk->entities_num)
      {
        /* Two that do not share an end meet first, keeping the clicked parts (31). */
        int a = session->active_line, b = line;
        const char *why_not = nullptr;
        const float *xy_a = session->fillet_pick_ent == a ? session->fillet_pick : nullptr;
        const bool zero = session_corner_typed_zero(session);
        const int prep = session_corner_prepare(sk, a, xy_a, b, xy, false, &a, &b, &why_not);
        if (prep == 0) {
          char note[192];
          SNPRINTF(note, "斜切没有做成：%s", why_not);
          session_note(session, note);
        }
        else if (zero) {
          session_solve(C, session, sk, true);
          if (!session->keep_status) {
            session_note(session, "已接到一起：两条都延伸或修剪到交点，点过的那段留下（打 0 是 Connect，不斜切）");
          }
        }
        else {
          const float dist = session_fillet_radius(session, sk, a, b);
          const bool straight = sk->entities[a].type == SKETCH_ENT_LINE && sk->entities[b].type == SKETCH_ENT_LINE;
          const bool done = straight ? session_chamfer_lines(sk, a, b, dist) : session_chamfer_curves(sk, a, b, dist);
          if (done) {
            if (straight) {
              session_solve(C, session, sk, true);
            }
            else {
              session_publish(C, session, sk);
            }
            if (!session->keep_status) {
              session_note(session, "已斜切。数字是从共用端点沿两条曲线各量过去的长度（没接上的先延伸或修剪到交点）");
            }
          }
          else {
            session_note(session, "斜切没有做成：长度不能超过曲线，也不能破坏已有约束或表达式");
          }
        }
        session->prev_line = session->active_line = -1;
        session->fillet_pick_ent = -1;
      }
      else {
        session->active_line = line;
        session->fillet_pick_ent = line;
        copy_v2_v2(session->fillet_pick, xy);
        session_note(session, "已选中一条曲线。再点另一条：没接上的先延伸或修剪到交点，点的那段留下（打 0 只接上）");
      }
    }
    else if (session->tool == SKETCH_TOOL_BRIDGE) {
      if (session->phase == 0 || !session_idx_ok(sk, session->anchor)) {
        session->anchor = session_place_snapped(sk, session, xy, tol, true, session->hover_z, session->use_3d);
        session->phase = 1;
        session_note(session, "已点下第一个端点，再点另一个");
      }
      else {
        const int points_before = sk->points_num;
        const int end = session_place_snapped(sk, session, xy, tol, false, session->hover_z, session->use_3d);
        if (end != session->anchor) {
          const int cons_before = sk->constraints_num;
          session_finish_line(sk, session->anchor, end, false);
          if (session_auto_ref(C)) {
            session_measure_line(sk, sk->entities_num - 1, false);
          }
          session->active_line = sk->entities_num - 1;
          session_apply_guide_constraints(sk, session, session->active_line);
          session_solve_frozen(C, session, sk, end >= points_before ? end : -1, cons_before);
        }
        session->phase = 0;
        session->anchor = -1;
      }
    }
    else if (session->tool == SKETCH_TOOL_TCIRCLE && session->shape == SKETCH_SHAPE_3POINT) {
      /* Three curves; the circle in the triangle of the clicks starts the solve, which makes
       * it tangent to all three. */
      const int curve = session_nearest_curve(sk, xy, tol);
      if (curve < 0 || !ELEM(sk->entities[curve].type, SKETCH_ENT_LINE, SKETCH_ENT_ARC)) {
        session_note(session, "三切圆：请点在直线或圆弧上");
      }
      else if (session->phase == 0 || session->active_line < 0) {
        session->active_line = curve;
        copy_v2_v2(session->tan_click[0], xy);
        session->phase = 1;
        session_note(session, "三切圆：已选第一条。再点第二条");
      }
      else if (session->phase == 1) {
        if (curve == session->active_line) {
          session_note(session, "三切圆：请点另一条");
        }
        else {
          session->stroke_line = curve;
          copy_v2_v2(session->tan_click[1], xy);
          session->phase = 2;
          session_note(session, "三切圆：再点第三条");
        }
      }
      else if (curve == session->active_line || curve == session->stroke_line) {
        session_note(session, "三切圆：请点第三条不同的线");
      }
      else {
        const int picks[3] = {session->active_line, session->stroke_line, curve};
        float p[3][2];
        copy_v2_v2(p[0], session->tan_click[0]);
        copy_v2_v2(p[1], session->tan_click[1]);
        copy_v2_v2(p[2], xy);
        const float la = len_v2v2(p[1], p[2]);
        const float lb = len_v2v2(p[0], p[2]);
        const float lc = len_v2v2(p[0], p[1]);
        const float per = la + lb + lc;
        const float area = 0.5f * std::fabs((p[1][0] - p[0][0]) * (p[2][1] - p[0][1]) -
                                            (p[2][0] - p[0][0]) * (p[1][1] - p[0][1]));
        if (per < 1.0e-6f || area < 1.0e-8f) {
          session_note(session, "三切圆：三次点击几乎在一条直线上，请点在圆要落进的区域里");
        }
        else {
          const float center[2] = {(la * p[0][0] + lb * p[1][0] + lc * p[2][0]) / per,
                                   (la * p[0][1] + lb * p[1][1] + lc * p[2][1]) / per};
          const float radius = 2.0f * area / per;
          const float z = session->use_3d ? session->hover_z : 0.0f;
          const int cpt = session_add_point(sk, center[0], center[1], 0, z, session->use_3d);
          const int circle = session_add_entity(sk, SKETCH_ENT_ARC, cpt, -1, -1, radius, 0.0f);
          for (const int k : picks) {
            const int id = session_add_constraint(sk, SKETCH_CONS_TANGENT, k, circle, 0, 0, 0.0f, nullptr);
            const SketchEntity &e = sk->entities[k];
            if (e.type == SKETCH_ENT_ARC && len_v2v2(sk->points[e.p0].co, center) < e.radius) {
              /* Inside that circle: tangent from within. */
              sk->constraints[id].flag |= SKETCH_CONS_TANGENT_INTERNAL;
            }
          }
          const char *err = nullptr;
          if (BKE_sketch_solve(sk, &session->info, &err)) {
            session_publish(C, session, sk);
            session_take_freedom(session, sk);
            session_note(session, "已放下三切圆。半径由三条线决定");
          }
          else {
            /* Not stored: the sketch stays as it was. */
            session_note(session, "三切圆：找不到和这三条都相切的圆，换个位置点在圆要落进的区域里");
          }
          session->active_circle = circle;
          session->phase = 0;
          session->active_line = -1;
          session->stroke_line = -1;
        }
      }
    }
    else if (session->tool == SKETCH_TOOL_TCIRCLE) {
      const int curve = session_nearest_curve(sk, xy, tol);
      if (curve < 0) {
        session_note(session, "相切圆：请点在直线或圆弧上");
      }
      else if (session->active_line < 0 || session->active_line == curve || session->phase == 0) {
        session->active_line = curve;
        session->phase = 1;
        session_note(session, "已选中第一条。再点另一条直线或圆弧");
      }
      else {
        float radius = session->fillet_radius;
        if (hasNumInput(&session->num) && session->num.val[0] > 1.0e-5) {
          radius = float(session->num.val[0]);
          session->fillet_radius = radius;
        }
        if (radius < 1.0e-5f) {
          radius = 0.25f;
        }
        const int circle = session_tangent_circle(
            sk, session->active_line, curve, radius, xy, session->hover_z, session->use_3d);
        if (circle < 0) {
          session_note(session, "这个半径放不下和这两条边都相切的圆");
        }
        else {
          session->active_circle = circle;
          session->fillet_radius = radius;
          session->phase = 0;
          session_solve(C, session, sk, true);
          if (!session->keep_status) {
            session_note(session, "已放下相切圆。圆和两条边都保持相切");
          }
        }
        session->prev_line = session->active_line;
        session->active_line = curve;
      }
    }
    else if (session->tool == SKETCH_TOOL_TRIM) {
      const int ent = session_nearest_curve(sk, xy, tol);
      if (ent < 0) {
        session_note(session, "修剪：没有点到线或圆弧，请点在线上");
      }
      else if (session_trim_entity(sk, ent, xy)) {
        session_publish(C, session, sk);
        session_note(session, "已去掉这一段。其他交点还在原处，可以继续修剪下一个相交的地方");
      }
      else {
        session_note(session, "修剪没有改动这一段");
      }
    }
    else if (session->tool == SKETCH_TOOL_FILLET) {
      const int line = session_nearest_curve(sk, xy, tol);
      if (line < 0) {
        session_note(session, "倒角：没有点到直线或圆弧");
      }
      else {
        int last = line;
        if (session->active_line >= 0 && session->active_line != line) {
          last = session_do_fillet(C, session, sk, session->active_line, line, xy);
        }
        else {
          session_note(session,
                       "已选中一条。再点另一条：共用端点的直接倒；没接上的先延伸或修剪到交点，点的那段留下（打 0 只接上不倒）");
        }
        session->prev_line = session->active_line;
        session->active_line = last;
        session->fillet_pick_ent = last;
        copy_v2_v2(session->fillet_pick, xy);
      }
    }
    else if (session->tool == SKETCH_TOOL_OFFSET) {
      session_offset_ui_press(C, session, sk, xy, tol, event);
    }
    else if (session->tool == SKETCH_TOOL_FACE) {
      SketchFacePick pick;
      if (session_attach_face(C, session, sk, event, &pick)) {
        BKE_sketch_write_id(static_cast<ID *>(session->ob->data), sk);
        sketch_replace_splines(C, session->ob, sk, nullptr);
        if (pick.face_id == 0) {
          session_note(session, "草图平面已贴到这个网格面上。之后画的线落在这个面上");
        }
        else if (pick.planar) {
          session_note(session, "草图平面已贴到这个 sheet 平面上，挤出会和这个实体合并或切除");
        }
        else {
          session_note(session, "这是曲面：草图平面放在点击处的切平面上，挤出的顶面是平的");
        }
      }
      else {
        session_note(session, "贴面：光标下没有可见的网格面或 sheet 面");
      }
    }
  }
  else if (session->phase == SKETCH_PHASE_BLEND_HANDLE && event->type == MOUSEMOVE && hit) {
    /* Where the cursor is, not where it snapped: the handle slides along its tangent. */
    session_bridge_handle_move(C, session, sk, mouse_xy);
  }
  else if (session->phase == SKETCH_PHASE_BLEND_HANDLE && event->type == LEFTMOUSE && event->val == KM_RELEASE) {
    if (hit) {
      session_bridge_handle_move(C, session, sk, mouse_xy);
    }
    session_bridge_handle_release(session);
  }
  else if (session->tool == SKETCH_TOOL_EXTEND && session->extend_drag && session->phase == 1 &&
           event->type == MOUSEMOVE && hit)
  {
    session_extend_drag_move(session, sk, xy);
  }
  else if (session->tool == SKETCH_TOOL_FREEHAND && session->phase == 1 && session->free_face &&
           event->type == MOUSEMOVE)
  {
    session_face_stroke_sample(C, session, sk, event, tol * 0.25f);
  }
  else if (session->tool == SKETCH_TOOL_FREEHAND && session->phase == 1 && session->free_face &&
           event->type == LEFTMOUSE && event->val == KM_RELEASE)
  {
    session_face_stroke_sample(C, session, sk, event, tol * 0.01f);
    session_face_stroke_finish(C, session, sk, tol);
  }
  else if (session->tool == SKETCH_TOOL_FREEHAND && session->phase == 1 && event->type == MOUSEMOVE && hit) {
    /* The stroke follows the cursor as it is, not snapped; only its two ends snap. */
    session_freehand_sample(session, mouse_xy, tol * 0.25f);
  }
  else if (session->tool == SKETCH_TOOL_FREEHAND && session->phase == 1 && event->type == LEFTMOUSE &&
           event->val == KM_RELEASE)
  {
    session_freehand_finish(C, session, sk, mouse_xy, tol);
  }
  else if (session->phase == SKETCH_PHASE_DRAG && event->type == MOUSEMOVE && hit) {
    /* A click on a point only picks it: it moves once the cursor has gone a little way, not to
     * the pixel the button went down on. */
    if (session->drag_started || len_v2v2(xy, session->move_start) > tol * 0.25f) {
      session->drag_started = true;
      session_drag_point(C, session, sk, xy);
    }
  }
  else if (event->type == LEFTMOUSE && event->val == KM_RELEASE && session->phase == SKETCH_PHASE_DRAG) {
    /* Where the button came up, so a quick drag ends where it was let go. */
    const bool dragged = session->drag_started || len_v2v2(xy, session->move_start) > tol * 0.25f;
    if (hit && session->anchor >= 0 && session->anchor < sk->points_num && dragged &&
        len_v2v2(sk->points[session->anchor].co, xy) > 1.0e-7f)
    {
      session_drag_point(C, session, sk, xy);
    }
    if (hit && dragged) {
      session_drag_release_bind(C, session, sk);
    }
    session->phase = 0;
    session->anchor = -1;
    sketch_note_history(C, session->ob);
  }
  else if (session->phase == SKETCH_PHASE_BOX && event->type == MOUSEMOVE) {
    session->box_b[0] = event->mval[0];
    session->box_b[1] = event->mval[1];
  }
  else if (event->type == LEFTMOUSE && event->val == KM_RELEASE && session->phase == SKETCH_PHASE_BOX) {
    const int x0 = std::min(session->box_a[0], session->box_b[0]);
    const int y0 = std::min(session->box_a[1], session->box_b[1]);
    const int x1 = std::max(session->box_a[0], session->box_b[0]);
    const int y1 = std::max(session->box_a[1], session->box_b[1]);
    const bool tiny = (x1 - x0) < 6 && (y1 - y0) < 6;
    if (tiny && session->box_region >= 0) {
      SketchRegions *regions = BKE_sketch_regions_planar(sk);
      BKE_sketch_region_pick(
          sk, regions, session->box_region, session->box_extend ? SKETCH_PICK_TOGGLE : SKETCH_PICK_SET);
      int picked[64];
      const int picked_num = BKE_sketch_region_picked(sk, regions, picked, 64);
      BKE_sketch_regions_free(regions);
      session_store(C, session, sk);
      if (picked_num > 1) {
        session_note(session, "已选中多个闭合区域，挤出时合并成一个面，相邻区域之间的线不会生成侧壁");
      }
      else if (picked_num == 1) {
        session_note(session, "已选中闭合区域。Shift 点击加选或减选，挤出会沿区域原来的曲线和其中的孔");
      }
      else {
        session_note(session, "已取消选中这个区域");
      }
    }
    else if (tiny) {
      if (!session->box_extend) {
        /* A click on nothing: D, Shift+F and the rest no longer reach back to earlier picks. */
        session->sel.clear();
        session->prev_line = session->active_line = -1;
        session->active_circle = -1;
      }
    }
    else {
      if (!session->box_extend) {
        session->sel.clear();
        if (sk->region_picks_num > 0) {
          SketchRegions *regions = BKE_sketch_regions_planar(sk);
          BKE_sketch_region_pick(sk, regions, -1, SKETCH_PICK_SET);
          BKE_sketch_regions_free(regions);
        }
      }
      rctf rect;
      BLI_rctf_init(&rect, float(x0), float(x1), float(y0), float(y1));
      const bool crossing = session->box_b[0] < session->box_a[0];
      const int added = session_box_select(C, session, sk, rect, crossing);
      session_store(C, session, sk);
      char note[256];
      SNPRINTF(note,
               "%s选中 %d 个（%s）。从左往右拖只选整个在框里的，从右往左拖碰到就选",
               crossing ? "交叉" : "窗口",
               added,
               session_select_mode_text(session_select_mode(C)));
      session_note(session, note);
    }
    session->phase = 0;
  }
  if (press && was_live) {
    /* The next segment of a chain starts with empty fields. */
    session_num_reset(session);
    session->live_fields = 0;
  }
  if (press && was_coord) {
    session_coord_reset(session);
  }
  /* A key release is not a new action: the note from the press stays until the next press.
   * Otherwise Enter's release wipes "the plane moved" before it can be read. */
  const bool key_release = event->val == KM_RELEASE &&
                           !ELEM(event->type, LEFTMOUSE, MIDDLEMOUSE, RIGHTMOUSE);
  if (event->type != MOUSEMOVE && !key_release) {
    if (session->keep_status) {
      session_show_status(C, session);
    }
    else if (!(event->type == LEFTMOUSE && event->val == KM_RELEASE)) {
      /* The press already published the status. A release must not replace a refusal note. */
      session_status(C, session);
    }
  }
  ED_region_tag_redraw(session->region);
  BKE_sketch_free(sk);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus sketch_edit_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  SketchSession *session = static_cast<SketchSession *>(op->customdata);
  if (session != nullptr && session_object_alive(C, session->ob)) {
    const int tool = session_tool_from_toolbar(C, session);
    if (tool >= 0 && tool != session_tool_value(session)) {
      session_cancel_stroke(C, session);
      session_set_tool(session, tool);
      session_status(C, session);
      ED_region_tag_redraw(session->region);
    }
  }
  wmOperatorStatus ret = sketch_edit_modal_impl(C, op, event);
  session = static_cast<SketchSession *>(op->customdata);
  if (session == nullptr || (ret & OPERATOR_RUNNING_MODAL) == 0) {
    return ret;
  }
  const int fields = session->live_fields;
  const bool noted = session->keep_status;
  session_live_sync(session);
  if (event->type != MOUSEMOVE) {
    session_history_sync(session);
  }
  if (noted) {
    /* A refusal note was just shown. Restoring the typed-field count must not replace it. */
    session->keep_status = false;
  }
  else if (fields != session->live_fields) {
    session_status(C, session);
  }
  /* Let the gizmos of the view see the cursor, so the navigation gizmo can be clicked. */
  if (event->type == MOUSEMOVE && (ret & OPERATOR_PASS_THROUGH) == 0 &&
      session_event_in_view(C, session, event))
  {
    ret |= OPERATOR_PASS_THROUGH;
  }
  return ret;
}

static void session_append_sketch(Sketch *dst, const Sketch *src, float ox, float oy)
{
  const int pbase = dst->points_num;
  const int ebase = dst->entities_num;
  for (int i = 0; i < src->points_num; i++) {
    const SketchPoint &p = src->points[i];
    session_add_point(dst,
                      p.co[0] + ox,
                      p.co[1] + oy,
                      p.flag,
                      session_point_local_z(p),
                      (p.flag & SKETCH_POINT_3D) != 0);
  }
  for (int i = 0; i < src->entities_num; i++) {
    const SketchEntity &e = src->entities[i];
    const auto map = [&](int p) { return p < 0 ? -1 : p + pbase; };
    const int id = session_add_entity(dst, e.type, map(e.p0), map(e.p1), map(e.p2), e.radius, e.sweep);
    dst->entities[id].flag = e.flag;
    dst->entities[id]._pad = e._pad;
  }
  for (int i = 0; i < src->constraints_num; i++) {
    const SketchConstraint &c = src->constraints[i];
    const auto emap = [&](int e) { return e < 0 ? -1 : e + ebase; };
    const char *raw = (src->names != nullptr) ? src->names + size_t(i) * 64 : nullptr;
    char renamed[64];
    const char *name = nullptr;
    if (raw != nullptr && raw[0] != '\0') {
      SNPRINTF(renamed, "%s_%d", raw, ebase);
      name = renamed;
    }
    const int id = session_add_constraint(
        dst, c.type, emap(c.entity_a), emap(c.entity_b), c.sub_a, c.sub_b, c.value, name);
    dst->constraints[id].flag = c.flag;
    /* A mirror line, a turn's center or a step line is an entity of the appended sketch too. */
    dst->constraints[id]._pad = BKE_sketch_constraint_pad_entity(c) ? emap(c._pad) : c._pad;
  }
}

static int session_insert_preset(bContext *C,
                                 int preset,
                                 float width,
                                 float height,
                                 float radius,
                                 int resolution)
{
  if (session_live == nullptr || !session_object_alive(C, session_live->ob)) {
    return 0;
  }
  SketchSession *session = session_live;
  session_cancel_stroke(C, session);
  Sketch *built = BKE_sketch_new();
  const char *err = nullptr;
  bool ok = false;
  if (preset == SKETCH_PRESET_CIRCLE) {
    ok = BKE_sketch_build_circle(built, radius, resolution);
    err = ok ? nullptr : "圆的半径必须大于 0";
  }
  else if (preset == SKETCH_PRESET_SLOT) {
    ok = BKE_sketch_build_slot(built, width, radius, resolution, &err);
  }
  else {
    ok = BKE_sketch_build_rectangle(built, width, height, resolution);
    err = ok ? nullptr : "矩形的宽和高必须大于 0";
  }
  if (!ok) {
    session_note(session, err != nullptr ? err : "这个图形生成失败");
    session_show_status(C, session);
    BKE_sketch_free(built);
    return -1;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    session_note(session, "当前草图读不出来");
    session_show_status(C, session);
    BKE_sketch_free(built);
    return -1;
  }
  float ox = 0.0f;
  float oy = 0.0f;
  if (session->hover_ok && built->points_num > 0) {
    float minx = built->points[0].co[0];
    float maxx = minx;
    float miny = built->points[0].co[1];
    float maxy = miny;
    for (int i = 1; i < built->points_num; i++) {
      minx = std::min(minx, built->points[i].co[0]);
      maxx = std::max(maxx, built->points[i].co[0]);
      miny = std::min(miny, built->points[i].co[1]);
      maxy = std::max(maxy, built->points[i].co[1]);
    }
    ox = session->hover[0] - 0.5f * (minx + maxx);
    oy = session->hover[1] - 0.5f * (miny + maxy);
  }
  const int ebase = sk->entities_num;
  session_append_sketch(sk, built, ox, oy);
  BKE_sketch_free(built);
  int first_line = -1;
  int second_line = -1;
  for (int i = ebase; i < sk->entities_num; i++) {
    if (sk->entities[i].type == SKETCH_ENT_LINE) {
      if (first_line < 0) {
        first_line = i;
      }
      else if (second_line < 0) {
        second_line = i;
      }
    }
    else if (sk->entities[i].type == SKETCH_ENT_ARC && session->active_circle < 0) {
      session->active_circle = i;
    }
  }
  if (first_line >= 0) {
    session->active_line = first_line;
    session->prev_line = second_line;
  }
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    session_note(session, "已加进当前草图。鼠标在视图里时，图形出现在光标下");
  }
  session_show_status(C, session);
  if (session->region != nullptr) {
    ED_region_tag_redraw(session->region);
  }
  BKE_sketch_free(sk);
  session_history_sync(session);
  return 1;
}

static void session_apply_switched_tool(bContext *C, SketchSession *session)
{
  initNumInput(&session->num);
  session->num.idx_max = 0;
  session->num.val_flag[0] = NUM_NO_NEGATIVE | NUM_NO_ZERO;
  if (session->tool != SKETCH_TOOL_FILLET && session->tool != SKETCH_TOOL_OFFSET) {
    session_status(C, session);
    return;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    session_status(C, session);
    return;
  }
  bool acted = false;
  if (session->tool == SKETCH_TOOL_FILLET &&
      session_lines_share_point(sk, session->active_line, session->prev_line))
  {
    session_do_fillet(C, session, sk, session->active_line, session->prev_line);
    acted = true;
  }
  else if (session->tool == SKETCH_TOOL_OFFSET) {
    session_offset_arm_picks(C, session, sk);
    acted = session->phase == SKETCH_PHASE_OFFSET;
  }
  if (!acted) {
    session_status(C, session);
  }
  else {
    session_show_status(C, session);
  }
  BKE_sketch_free(sk);
}

/**
 * A sketch from before phase 23, opened for editing: what it held without a mark becomes something
 * that shows and can be deleted (see #SKETCH_FLAG_EXPLICIT). Shapes do not change.
 *
 * - A drawn circle had its radius fixed and a distance from its center to a construction rim
 *   point as its dimension: that becomes a #SKETCH_CONS_RADIUS and the rim point goes. Without the
 *   dimension (deleted) the radius is free again, as the user asked for. Circles of linked model
 *   geometry keep their fixed radius.
 * - The first point drawn was fixed by the sketch itself: it is now fixed by the user, with a lock,
 *   and Shift+F frees it. Linked points (at a coordinate a link group records) are left alone.
 *
 * \return True when \a sk was changed and has to be stored.
 */
static bool session_migrate_explicit(Object *ob, Sketch *sk)
{
  if (sk->flag & SKETCH_FLAG_EXPLICIT) {
    return false;
  }
  sk->flag |= SKETCH_FLAG_EXPLICIT;
  /* Where linked points are: both link groups record the coordinates they wrote. */
  Vector<float2> linked;
  if (IDProperty *sys = IDP_ID_system_properties_get(static_cast<ID *>(ob->data))) {
    for (const char *name : {"sketch_links", "sketch_face_links"}) {
      IDProperty *links = IDP_GetPropertyTypeFromGroup(sys, name, IDP_GROUP);
      if (links == nullptr) {
        continue;
      }
      for (IDProperty &link : links->data.group) {
        const IDProperty *xy = (link.type == IDP_GROUP) ? IDP_GetPropertyTypeFromGroup(&link, "xy", IDP_ARRAY) :
                                                          nullptr;
        if (xy == nullptr || xy->subtype != IDP_FLOAT) {
          continue;
        }
        const float *v = static_cast<const float *>(IDP_array_voidp_get(xy));
        for (int k = 0; k + 1 < xy->len; k += 2) {
          linked.append(float2(v[k], v[k + 1]));
        }
      }
    }
  }
  auto is_linked = [&](int p) {
    for (const float2 &q : linked) {
      if (math::distance(q, float2(sk->points[p].co)) < 1.0e-5f) {
        return true;
      }
    }
    return false;
  };
  Vector<int> rims;
  for (int i = 0; i < sk->entities_num; i++) {
    SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_ARC || !(e.flag & SKETCH_ENT_RADIUS_FIXED) || (e.flag & SKETCH_ENT_REFERENCE) ||
        !session_idx_ok(sk, e.p0))
    {
      continue;
    }
    int found = -1;
    for (int c = 0; c < sk->constraints_num && found < 0; c++) {
      const SketchConstraint &con = sk->constraints[c];
      if (con.type == SKETCH_CONS_DISTANCE && con.entity_a == i && con.sub_a == SKETCH_SUB_P0 &&
          con.sub_b == SKETCH_SUB_P0 && con.entity_b >= 0 && con.entity_b < sk->entities_num &&
          sk->entities[con.entity_b].type == SKETCH_ENT_POINT &&
          (sk->entities[con.entity_b].flag & SKETCH_ENT_CONSTRUCTION))
      {
        found = c;
      }
    }
    if (found >= 0) {
      SketchConstraint &con = sk->constraints[found];
      rims.append(con.entity_b);
      con.type = SKETCH_CONS_RADIUS;
      con.entity_b = -1;
      con.sub_b = 0;
      e.flag &= ~SKETCH_ENT_RADIUS_FIXED;
    }
    else if (!is_linked(e.p0)) {
      e.flag &= ~SKETCH_ENT_RADIUS_FIXED;
    }
  }
  for (int p = 0; p < sk->points_num; p++) {
    SketchPoint &pt = sk->points[p];
    if (pt.flag & SKETCH_POINT_REF) {
      continue;
    }
    if ((pt.flag & SKETCH_POINT_FIXED) == SKETCH_POINT_FIXED && !(pt.flag & SKETCH_POINT_PINNED) &&
        !is_linked(p))
    {
      pt.flag |= SKETCH_POINT_PINNED;
    }
    break;
  }
  /* The rim points, unless something else holds them. */
  Vector<int> gone;
  for (const int r : rims) {
    bool used = false;
    for (int c = 0; c < sk->constraints_num && !used; c++) {
      used = session_cons_touches(sk, c, r);
    }
    if (!used) {
      gone.append(r);
    }
  }
  if (!gone.is_empty()) {
    session_delete_entities(sk, gone);
  }
  return true;
}

static wmOperatorStatus sketch_edit_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  const int plane = RNA_enum_get(op->ptr, "plane");
  const bool align_view = RNA_boolean_get(op->ptr, "align_view");
  if (session_live != nullptr) {
    if (session_object_alive(C, session_live->ob) && plane != SKETCH_PLANE_KEEP &&
        session_live->op != nullptr)
    {
      /* A plane from the menu while sketching: the sketch moves there and keeps what is drawn. */
      SketchSession *live = session_live;
      session_cancel_stroke(C, live);
      session_plane_command(C, live, plane, align_view, event);
      session_history_sync(live);
      session_show_status(C, live);
      live->keep_status = false;
      ED_region_tag_redraw(live->region);
      return OPERATOR_CANCELLED;
    }
    if (session_object_alive(C, session_live->ob)) {
      /* A menu entry picked while sketching: switch tools, the stroke in progress is dropped. */
      session_cancel_stroke(C, session_live);
      session_set_tool(session_live, RNA_enum_get(op->ptr, "tool"));
      session_apply_switched_tool(C, session_live);
      session_history_sync(session_live);
      if (session_live->region != nullptr) {
        ED_region_tag_redraw(session_live->region);
      }
      return OPERATOR_CANCELLED;
    }
    session_live = nullptr;
  }
  Object *ob = CTX_data_active_object(C);
  /* Captured before a new sketch becomes the only selected object. */
  Object *host = nullptr;
  if (ob != nullptr && ed_sheet_is_body(ob)) {
    host = ob;
  }
  else {
    CTX_DATA_BEGIN (C, Object *, other, selected_objects) {
      if (host == nullptr && other != ob && ed_sheet_is_body(other)) {
        host = other;
      }
    }
    CTX_DATA_END;
  }
  bool created = (ob == nullptr || ob->type != OB_CURVES_LEGACY ||
                  RNA_boolean_get(op->ptr, "new_sketch"));
  if (created) {
    float loc[3] = {}, rot[3] = {};
    ob = blender::ed::object::add_type(C, OB_CURVES_LEGACY, "Sketch", loc, rot, false, 0);
    if (ob == nullptr || ob->data == nullptr) {
      return OPERATOR_CANCELLED;
    }
    zero_v3(ob->loc);
    zero_v3(ob->rot);
    ob->scale[0] = ob->scale[1] = ob->scale[2] = 1.0f;
    BKE_object_to_mat4(ob, ob->runtime->object_to_world.ptr());
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (created) {
    cu->flag |= CU_3D;
    if (cu->resolu < 12) {
      cu->resolu = 12;
    }
  }
  if (!BKE_sketch_id_has(&cu->id)) {
    Sketch *sk = BKE_sketch_new();
    ARegion *view_region = CTX_wm_region(C);
    ScrArea *view_area = CTX_wm_area(C);
    if (view_area != nullptr) {
      for (ARegion &candidate : view_area->regionbase) {
        if (candidate.regiontype == RGN_TYPE_WINDOW && candidate.regiondata != nullptr) {
          view_region = &candidate;
          break;
        }
      }
    }
    RegionView3D *rv3d = (view_region != nullptr) ?
                             static_cast<RegionView3D *>(view_region->regiondata) :
                             nullptr;
    unit_m4(sk->basis);
    /* No plane prompt: the view decides, see #sketch_plane_default. */
    sketch_plane_default(rv3d, sk);
    Scene *scene = CTX_data_scene(C);
    if (scene != nullptr) {
      copy_v3_v3(sk->basis[3], scene->cursor.location);
    }
    sk->basis[3][3] = 1.0f;
    BKE_sketch_write_id(&cu->id, sk);
    BKE_sketch_free(sk);
  }
  ScrArea *area = CTX_wm_area(C);
  ARegion *region = nullptr;
  if (area != nullptr) {
    for (ARegion &candidate : area->regionbase) {
      if (candidate.regiontype == RGN_TYPE_WINDOW && candidate.regiondata != nullptr) {
        region = &candidate;
        break;
      }
    }
  }
  if (region == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "在三维视图里打开草图");
    return OPERATOR_CANCELLED;
  }
  SketchSession *session = MEM_new<SketchSession>(__func__);
  session->ob = ob;
  session->angle_step = session_angle_step_get(CTX_wm_manager(C));
  session->host = (host != nullptr && host != ob) ? host : nullptr;
  session->area = area;
  session->region = region;
  session_set_tool(session, RNA_enum_get(op->ptr, "tool"));
  session->grid_on = session_grid_saved(C, false);
  initNumInput(&session->num);
  session->num.idx_max = 0;
  session->num.val_flag[0] = NUM_NO_NEGATIVE | NUM_NO_ZERO;
  session->draw_view = ED_region_draw_cb_activate(
      region->runtime->type, session_draw_view, session, REGION_DRAW_POST_VIEW);
  session->draw_pixel = ED_region_draw_cb_activate(
      region->runtime->type, session_draw_pixel, session, REGION_DRAW_POST_PIXEL);
  /* Linked projections catch up with the model before anything else: that is where the sketch
   * starts from, not a step of its own. */
  if (Sketch *sk = BKE_sketch_read_id(static_cast<ID *>(ob->data), nullptr)) {
    if (session_migrate_explicit(ob, sk)) {
      session_publish(C, session, sk);
    }
    int lost = 0;
    const int moved = session_links_refresh(C, ob, sk, &lost);
    if (moved > 0) {
      session_solve(C, session, sk, false);
      sketch_offset_links_settle(ob, sk);
    }
    if (lost > 0) {
      session_note(session, "模型引用丢失或拓扑变了：保留上次的投影，保持原样");
    }
    else if (moved > 0) {
      session_note(session, "模型改过：投影来的点已跟着更新");
    }
    session->link_stamp = session_links_stamp(C, ob);
    session->link_stamp_valid = true;
    session->link_stamp_time = BLI_time_now_seconds();
    BKE_sketch_free(sk);
  }
  session->base = session_group_copy(ob);
  session->start = session_group_copy(ob);
  /* The toolbar tool active now is not a switch. */
  if (const bToolRef *tref = WM_toolsystem_ref_from_context(C)) {
    STRNCPY(session->tool_idname, tref->idname);
  }
  op->customdata = session;
  session->op = op;
  session_live = session;
  if (plane != SKETCH_PLANE_KEEP) {
    /* A new sketch is empty, so this only sets its plane; on one that was there it moves the
     * drawing to the plane and keeps it. */
    session_plane_command(C, session, plane, align_view, event);
    /* The plane is where this session starts, not a step to undo. */
    if (session->base != nullptr) {
      IDP_FreeProperty(session->base);
    }
    session->base = session_group_copy(ob);
  }
  if (session->keep_status) {
    session_show_status(C, session);
    session->keep_status = false;
  }
  else {
    session_status(C, session);
  }
  WM_event_add_modal_handler(C, op);
  session_imprint_chip_start(C, session);
  /* The modal keymap does not redraw the view on its own. Without this the first menu
   * click starts the tool while the window still shows the previous frame. */
  if (session->area != nullptr) {
    ED_area_tag_redraw(session->area);
  }
  {
    View3D *v3d = nullptr;
    if (session->area != nullptr && session->area->spacetype == SPACE_VIEW3D) {
      v3d = session->area->spacedata.first_as<View3D>();
    }
    WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, v3d);
  }
  /* Started by a click with a sketch tool from the toolbar: that click is the first point. */
  if (RNA_boolean_get(op->ptr, "click_start") &&
      event != nullptr && event->type == LEFTMOUSE && event->val == KM_PRESS)
  {
    sketch_edit_modal(C, op, event);
  }
  return OPERATOR_RUNNING_MODAL;
}

static void sketch_edit_cancel(bContext *C, wmOperator *op)
{
  session_exit(C, op, false);
}

void CURVE_OT_sketch_edit(wmOperatorType *ot)
{
  ot->name = "Edit Sketch";
  ot->idname = "CURVE_OT_sketch_edit";
  ot->description =
      "Interactive sketch: click to draw, type a length or angle, then extrude the same sketch";
  ot->invoke = sketch_edit_invoke;
  ot->modal = sketch_edit_modal;
  ot->cancel = sketch_edit_cancel;
  ot->poll = ED_operator_scene_editable;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  static const EnumPropertyItem tool_items[] = {
      {SKETCH_TOOL_LINE, "LINE", 0, "Line", "Two clicks draw a line"},
      {SKETCH_TOOL_CIRCLE, "CIRCLE", 0, "Circle", "Center, then radius"},
      {SKETCH_TOOL_CIRCLE_2POINT, "CIRCLE_2POINT", 0, "2-Point Circle", "The two ends of a diameter"},
      {SKETCH_TOOL_CIRCLE_3POINT, "CIRCLE_3POINT", 0, "3-Point Circle", "Three points on the circle"},
      {SKETCH_TOOL_CIRCLE_RADIUS, "CIRCLE_RADIUS", 0, "2-Point Radius Circle", "Two points on the circle, then the radius"},
      {SKETCH_TOOL_ARC, "ARC", 0, "Arc", "Center, start, end"},
      {SKETCH_TOOL_ARC_SER, "ARC_SER", 0, "Start End Radius Arc", "Start, end, then the radius. The minor arc bulges toward the cursor"},
      {SKETCH_TOOL_RECT, "RECT", 0, "Rectangle", "Two corners"},
      {SKETCH_TOOL_RECT_CENTER, "RECT_CENTER", 0, "Center Rectangle", "Center, then a corner"},
      {SKETCH_TOOL_RECT_3POINT, "RECT_3POINT", 0, "3-Point Rectangle", "One side, then the height. Can be turned"},
      {SKETCH_TOOL_RECT_CENTER_3POINT, "RECT_CENTER_3POINT", 0, "3-Point Center Rectangle", "Center, the midpoint of one side, then the height. Can be turned"},
      {SKETCH_TOOL_PARALLELOGRAM, "PARALLELOGRAM", 0, "Parallelogram", "One side, then the opposite corner"},
      {SKETCH_TOOL_POINT, "POINT", 0, "Point", "Place a point"},
      {SKETCH_TOOL_SELECT, "SELECT", 0, "Select", "Pick an edge or drag a point"},
      {SKETCH_TOOL_TRIM, "TRIM", 0, "Trim", "Click the span to remove"},
      {SKETCH_TOOL_FILLET, "FILLET", 0, "Fillet", "Two lines or arcs that share an endpoint"},
      {SKETCH_TOOL_OFFSET, "OFFSET", 0, "Offset", "Drag to offset a closed chain, a face outline, or one curve"},
      {SKETCH_TOOL_FACE, "FACE", 0, "Face Plane", "Click a sheet or mesh face"},
      {SKETCH_TOOL_ARC3, "ARC3", 0, "3-Point Arc", "Start, end, then a point on the arc"},
      {SKETCH_TOOL_TARC, "TANGENT_ARC", 0, "Tangent Arc", "Leave an endpoint along its tangent"},
      {SKETCH_TOOL_ELLIPSE, "ELLIPSE", 0, "Ellipse", "Center, the end of the major axis, then the minor radius"},
      {SKETCH_TOOL_ELLIPSE_CORNER, "ELLIPSE_CORNER", 0, "Corner Ellipse", "Opposite corners of an axis-aligned box"},
      {SKETCH_TOOL_ELLIPSE_ARC, "ELLIPSE_ARC", 0, "Elliptical Arc", "Center, axes, then the start and end"},
      {SKETCH_TOOL_POLYGON, "POLYGON", 0, "Polygon", "Center, then radius. Type the side count"},
      {SKETCH_TOOL_EXTEND, "EXTEND", 0, "Extend", "Extend a line to the next intersection"},
      {SKETCH_TOOL_SPLIT, "SPLIT", 0, "Split", "Split a line at every intersection"},
      {SKETCH_TOOL_CHAMFER, "CHAMFER", 0, "Chamfer", "Two lines that share an endpoint"},
      {SKETCH_TOOL_BRIDGE, "BRIDGE", 0, "Bridge", "Connect two points"},
      {SKETCH_TOOL_TCIRCLE, "TANGENT_CIRCLE", 0, "Tangent Circle", "Circle tangent to two curves"},
      {SKETCH_TOOL_SPIRAL, "SPIRAL", 0, "Spiral", "Center, outer radius, then the number of turns"},
      {SKETCH_TOOL_SLOT, "SLOT", 0, "Center-to-Center Slot", "Two cap centers, then the half-width"},
      {SKETCH_TOOL_SLOT_OVERALL, "SLOT_OVERALL", 0, "Overall-Length Slot", "Two outside ends, then the half-width"},
      {SKETCH_TOOL_SLOT_CENTERED, "SLOT_CENTERED", 0, "Centered Slot", "Center, overall length, then the half-width"},
      {SKETCH_TOOL_SLOT_ARC3, "SLOT_ARC3", 0, "Three-Point Arc Slot", "Centerline start, end, a point on the arc, then half-width"},
      {SKETCH_TOOL_SLOT_CENTER_ARC, "SLOT_CENTER_ARC", 0, "Center Arc Slot", "Center, start, end, then half-width"},
      {SKETCH_TOOL_CIRCLE_TAN3, "CIRCLE_TAN3", 0, "3-Tangent Circle", "Circle tangent to three curves"},
      {SKETCH_TOOL_POLYGON_OUT, "POLYGON_OUT", 0, "Circumscribed Polygon", "Center, then the middle of a side"},
      {SKETCH_TOOL_SPLINE, "SPLINE", 0, "Fit Point Spline", "A curve through the clicked points. Enter or right click ends it"},
      {SKETCH_TOOL_SPLINE_CV, "SPLINE_CV", 0, "Control Point Spline", "A curve shaped by the clicked control points"},
      {SKETCH_TOOL_FREEHAND, "FREEHAND", 0, "Freehand Curve", "Hold the button and draw: the stroke becomes a control-point curve, with corners where it turns sharply"},
      {SKETCH_TOOL_POLYGON_EDGE, "POLYGON_EDGE", 0, "Polygon by Edge", "The two ends of one edge; the polygon lies to its left. Type the number of sides"},
      {SKETCH_TOOL_STAR, "STAR", 0, "Star", "Center, a tip, then the inner radius. Type the number of points"},
      {SKETCH_TOOL_RECT_ROUNDED, "RECT_ROUNDED", 0, "Rounded Rectangle", "Two corners, then the radius of the round corners"},
      {SKETCH_TOOL_PARABOLA, "PARABOLA", 0, "Parabola", "Vertex, focus, then an end: an exact parabola symmetric about its axis"},
      {SKETCH_TOOL_HYPERBOLA, "HYPERBOLA", 0, "Hyperbola", "Center, vertex, then a point it passes through: one exact branch"},
      {SKETCH_TOOL_CATENARY, "CATENARY", 0, "Catenary", "Its two ends, then how low it hangs (or how high it arches), up being the sketch's Y"},
      {SKETCH_TOOL_CONIC, "CONIC", 0, "Conic", "Start, end, then the shoulder. A typed number is rho"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "tool", tool_items, SKETCH_TOOL_LINE, "Tool", "Tool to start with");
  PropertyRNA *prop = RNA_def_boolean(ot->srna,
                                      "click_start",
                                      false,
                                      "Click Starts",
                                      "The click that runs the operator also places the first point");
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  prop = RNA_def_enum(ot->srna,
                      "plane",
                      sketch_plane_items,
                      SKETCH_PLANE_KEEP,
                      "Plane",
                      "Plane to sketch on. A sketch with drawing in it keeps the drawing and goes "
                      "on from this plane");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_boolean(
      ot->srna, "align_view", true, "Align View", "Turn the view to look straight at the plane");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_boolean(ot->srna,
                         "new_sketch",
                         false,
                         "New Sketch",
                         "Start a new sketch object even when a curve is active");
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
}

static bool sketch_enter_poll(bContext *C)
{
  if (session_live != nullptr || !ED_operator_objectmode(C)) {
    return false;
  }
  const Object *ob = CTX_data_active_object(C);
  return ob != nullptr && ob->type == OB_CURVES_LEGACY && ob->data != nullptr &&
         BKE_sketch_id_has(static_cast<const ID *>(ob->data));
}

static wmOperatorStatus sketch_enter_invoke(bContext *C, wmOperator * /*op*/, const wmEvent *event)
{
  wmOperatorType *ot = WM_operatortype_find("CURVE_OT_sketch_edit", false);
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  RNA_enum_set(&ptr, "tool", SKETCH_TOOL_SELECT);
  const wmOperatorStatus st = WM_operator_name_call_ptr(
      C, ot, wm::OpCallContext::InvokeRegionWin, &ptr, event);
  WM_operator_properties_free(&ptr);
  return (st & OPERATOR_RUNNING_MODAL) ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
}

void CURVE_OT_sketch_enter(wmOperatorType *ot)
{
  ot->name = "Edit Active Sketch";
  ot->idname = "CURVE_OT_sketch_enter";
  ot->description = "Open the active sketch for editing, as Tab opens edit mode";
  ot->invoke = sketch_enter_invoke;
  ot->poll = sketch_enter_poll;
}

/* -------------------------------------------------------------------- */
/** \name Constraint commands from the menu
 *
 * The same commands as the keys of the sketch session, acting on its selection. The menu entries
 * are greyed out while no sketch is open.
 * \{ */

static bool sketch_constrain_poll(bContext *C)
{
  return session_live != nullptr && session_object_alive(C, session_live->ob);
}

static wmOperatorStatus sketch_constrain_exec(bContext *C, wmOperator *op)
{
  SketchSession *session = session_live;
  if (session == nullptr || !session_object_alive(C, session->ob)) {
    BKE_report(op->reports, RPT_ERROR, "Open a sketch first");
    return OPERATOR_CANCELLED;
  }
  const int cmd = RNA_enum_get(op->ptr, "type");
  if (cmd == SKETCH_KM_ARRAY_DIALOG) {
    session_cancel_stroke(C, session);
    session_call_pattern_dialog(C, -1);
    return OPERATOR_CANCELLED;
  }
  /* "Type a number, then pick the menu entry": the number typed is the command's, not the open
   * stroke's, so it outlives the stroke being dropped. One the command did not take goes. */
  const NumInput typed = session->num;
  const bool has_typed = hasNumInput(&typed);
  session_cancel_stroke(C, session);
  if (has_typed) {
    session->num = typed;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return OPERATOR_CANCELLED;
  }
  if (cmd == SKETCH_KM_DELETE) {
    session_delete(C, session, sk);
  }
  else {
    session_run_command(C, session, sk, cmd, session->hover, session->last_tol);
  }
  if (has_typed && memcmp(&session->num, &typed, sizeof(NumInput)) == 0) {
    session_num_reset(session);
  }
  BKE_sketch_free(sk);
  session_history_sync(session);
  session_show_status(C, session);
  session->keep_status = false;
  if (session->region != nullptr) {
    ED_region_tag_redraw(session->region);
  }
  /* The sketch keeps its own undo history; this operator adds no step of its own. */
  return OPERATOR_CANCELLED;
}

void CURVE_OT_sketch_constrain(wmOperatorType *ot)
{
  ot->name = "Sketch Constraint";
  ot->idname = "CURVE_OT_sketch_constrain";
  ot->description = "Add a constraint or a pattern to what is picked in the open sketch";
  ot->exec = sketch_constrain_exec;
  ot->poll = sketch_constrain_poll;

  static const EnumPropertyItem type_items[] = {
      {SKETCH_KM_HORIZONTAL, "HORIZONTAL", 0, "Horizontal", "The current line"},
      {SKETCH_KM_VERTICAL, "VERTICAL", 0, "Vertical", "The current line"},
      {SKETCH_KM_PARALLEL, "PARALLEL", 0, "Parallel", "The previous and the current line"},
      {SKETCH_KM_PERPENDICULAR, "PERPENDICULAR", 0, "Perpendicular", "The previous and the current line"},
      {SKETCH_KM_COLLINEAR, "COLLINEAR", 0, "Collinear", "Two picked lines"},
      {SKETCH_KM_EQUAL, "EQUAL", 0, "Equal", "Two lines, or two circles or arcs"},
      {SKETCH_KM_TANGENT, "TANGENT", 0, "Tangent", "The current line and circle"},
      {SKETCH_KM_CONCENTRIC, "CONCENTRIC", 0, "Concentric", "Two picked circles, arcs or ellipses"},
      {SKETCH_KM_SYMMETRIC, "SYMMETRIC", 0, "Symmetric", "Two points, lines or circles, then the line of symmetry"},
      {SKETCH_KM_COINCIDENT, "COINCIDENT", 0, "Coincident", "The picked point onto the curve under the cursor"},
      {SKETCH_KM_MIDPOINT, "MIDPOINT", 0, "Midpoint", "A point onto the middle of the line under the cursor"},
      {SKETCH_KM_FIX, "FIX", 0, "Fix / Unfix", "Pin the points of what is picked, or free them again"},
      {SKETCH_KM_SMOOTH, "SMOOTH", 0, "Smooth (G2)", "Coincident, tangent and equal curvature where a spline meets a curve"},
      {SKETCH_KM_DIMENSION, "DIMENSION", 0, "Dimension", "Length, angle, radius, or the gap of two parallel lines"},
      {SKETCH_KM_RATIO, "RATIO", 0, "Length Ratio", "The current line over the previous one"},
      {SKETCH_KM_REFERENCE, "REFERENCE", 0, "Reference Dimension", "Make the picked dimension driven or driving"},
      {SKETCH_KM_DELETE, "DELETE", 0, "Delete", "Delete the picked constraint, or the picked curves"},
      {SKETCH_KM_CONSTRUCTION, "CONSTRUCTION", 0, "Construction", "Toggle construction on the current curve"},
      {SKETCH_KM_MIRROR, "MIRROR", 0, "Mirror", "The picked curves about the last picked line"},
      {SKETCH_KM_ARRAY_LINEAR, "ARRAY_LINEAR", 0, "Linear Pattern", "Copies of the picked curves along a line"},
      {SKETCH_KM_ARRAY_POLAR, "ARRAY_POLAR", 0, "Circular Pattern", "Copies of the picked curves around a center"},
      {SKETCH_KM_ARRAY_RECT, "ARRAY_RECT", 0, "Rectangular Pattern", "Copies along two directions, X and Y by default"},
      {SKETCH_KM_ARRAY_DIALOG, "ARRAY_SETTINGS", 0, "Array Settings…", "Create a linear, rectangular, circular, or curve array from the selection"},
      {SKETCH_KM_REFRESH_LINKS, "REFRESH_LINKS", 0, "Update Projections", "Move points projected from the model to where it is now"},
      {SKETCH_KM_CURVE_INSERT, "CURVE_INSERT_POINT", 0, "Insert Point", "A point into the curve under the cursor: a through point, or a knot that keeps the shape"},
      {SKETCH_KM_CURVE_CONVERT, "CURVE_CONVERT", 0, "Convert Curve", "Through-point and control-point curves into each other"},
      {SKETCH_KM_CURVE_DEGREE, "CURVE_DEGREE", 0, "Cubic / Quintic", "Switch a control-point curve between degree 3 and 5"},
      {SKETCH_KM_CURVE_HANDLE, "CURVE_HANDLE", 0, "Show Handle", "A tangent handle at the picked through point"},
      {SKETCH_KM_CURVE_COMB, "CURVE_COMB", 0, "Curvature Comb", "Show or hide the curvature comb of the curves"},
      {SKETCH_KM_BRIDGE_CURVE, "BRIDGE_CURVE", 0, "Blend Curve", "A curve between the near ends of two picked curves. Again: the next continuity, G0 to G3"},
      {SKETCH_KM_SHEET_REFS, "SHEET_REFS", 0, "Reference Selected Sheet Elements", "The vertices, edges and faces selected on visible sheets, linked to them"},
      {SKETCH_KM_SHEET_SECTION, "SHEET_SECTION", 0, "Intersect Models", "Where the sketch plane cuts selected sheets or meshes, or all visible ones, linked to them"},
      {SKETCH_KM_PATTERN_ADD, "PATTERN_ADD", 0, "Add to Pattern", "The picked curves that are not in a pattern join the pattern of the other picks"},
      {SKETCH_KM_PATTERN_DISSOLVE, "PATTERN_DISSOLVE", 0, "Dissolve Pattern", "The copies of the picked pattern become plain geometry"},
      {SKETCH_KM_PATTERN_ANGLE, "PATTERN_ANGLE", 0, "Circular Pattern Angle", "Type the total sweep angle of the picked circular pattern"},
      {SKETCH_KM_PATTERN_ROWS, "PATTERN_ROWS", 0, "Pattern Rows", "Type the second count of the picked rectangular pattern"},
      {SKETCH_KM_PATTERN_DIRECTION, "PATTERN_DIRECTION", 0, "Linear Pattern Direction", "Type the direction angle of the picked linear pattern"},
      {SKETCH_KM_PATTERN_LENGTH, "PATTERN_LENGTH", 0, "Linear Pattern Total Length", "Type the total length and divide it evenly between instances"},
      {SKETCH_KM_PATTERN_BIDIRECTIONAL, "PATTERN_BIDIRECTIONAL", 0, "Bidirectional Linear Pattern", "Extend the picked linear pattern by the same number of copies on both sides"},
      {SKETCH_KM_ANGLE_STEP_45, "ANGLE_STEP_45", 0, "45 Degrees", "Set angle snap to 45 degrees; Shift uses 15"},
      {SKETCH_KM_ANGLE_STEP_30, "ANGLE_STEP_30", 0, "30 Degrees", "Set angle snap to 30 degrees; Shift uses 10"},
      {SKETCH_KM_ANGLE_STEP_15, "ANGLE_STEP_15", 0, "15 Degrees", "Set angle snap to 15 degrees; Shift uses 5"},
      {SKETCH_KM_ANGLE_STEP_10, "ANGLE_STEP_10", 0, "10 Degrees", "Set angle snap to 10 degrees; Shift uses 3"},
      {SKETCH_KM_ANGLE_STEP_5, "ANGLE_STEP_5", 0, "5 Degrees", "Set angle snap to 5 degrees; Shift uses 1"},
      {SKETCH_KM_CURVE_JOIN, "CURVE_JOIN", 0, "Join Curves", "The picked curves end to end: two at their nearest ends, more where ends are close. Splines that meet become one curve"},
      {SKETCH_KM_CURVE_CLOSE, "CURVE_CLOSE", 0, "Close Curve", "A spline round into a loop; a chain closed by joining its ends or by a line between them"},
      {SKETCH_KM_CURVE_OPEN, "CURVE_OPEN", 0, "Open Curve", "Open the closed curve under the cursor there, keeping its shape"},
      {SKETCH_KM_CURVE_BREAK, "CURVE_BREAK", 0, "Break Curve", "Apart where the cursor is: curves at a join, or a curve cut there with the same shape"},
      {SKETCH_KM_CURVE_EXPLODE, "CURVE_EXPLODE", 0, "Explode Curves", "Splines apart at their corners, and the picked curves apart at every join"},
      {SKETCH_KM_CURVE_REVERSE, "CURVE_REVERSE", 0, "Reverse Curve", "The chains of the picked curves, or the one under the cursor, run the other way; a closed one keeps its start"},
      {SKETCH_KM_CURVE_SEAM, "CURVE_SEAM", 0, "Curve Seam", "A closed chain starts at the join under the cursor; a closed spline at the cursor, with the same shape"},
      {SKETCH_KM_CURVE_MATCH_DIR, "CURVE_MATCH_DIR", 0, "Match Curve Direction", "The picked chains run the way the first one does: closed ones by their turn, open ones end to end"},
      {SKETCH_KM_CURVE_DIRECTION, "CURVE_DIRECTION", 0, "Curve Direction", "Show which way every chain runs and where it starts, not only the picked ones"},
      {SKETCH_KM_CURVE_CONNECT, "CURVE_CONNECT", 0, "Connect Curves", "The two picked curves extended or trimmed to where they meet, their ends on one point"},
      {SKETCH_KM_CURVE_FILLET_CORNERS, "CURVE_FILLET_CORNERS", 0, "Fillet Corners", "Every corner of the picked chain gets a fillet of the fillet tool's radius where it fits"},
      {SKETCH_KM_CURVE_OUTLINE, "CURVE_OUTLINE", 0, "Region Outline", "The outline of the picked regions as new curves; the curves it came from become construction"},
      {SKETCH_KM_CURVE_UNION, "CURVE_UNION", 0, "Curve Union", "The outline of what is inside any of the picked closed curves, as new curves"},
      {SKETCH_KM_CURVE_INTERSECT, "CURVE_INTERSECT", 0, "Curve Intersection", "The outline of what is inside all of the picked closed curves, as new curves"},
      {SKETCH_KM_CURVE_DIFFERENCE, "CURVE_DIFFERENCE", 0, "Curve Difference", "The outline of what is inside the first picked closed curve and outside the others, as new curves"},
      {SKETCH_KM_DRAW_MODE, "DRAW_MODE", 0, "Next Drawing Mode", "Plain, left-right, up-down, four-way and half-turn drawing in turn; a picked line is the mirror line"},
      {SKETCH_KM_DRAW_PLAIN, "DRAW_PLAIN", 0, "Plain Drawing", "The curve and line tools draw only what is clicked"},
      {SKETCH_KM_DRAW_MIRROR_X, "DRAW_MIRROR_X", 0, "Draw Left-Right Symmetric", "Each point also mirrored across the Y axis, or across the picked line"},
      {SKETCH_KM_DRAW_MIRROR_Y, "DRAW_MIRROR_Y", 0, "Draw Up-Down Symmetric", "Each point also mirrored across the X axis, or across the picked line"},
      {SKETCH_KM_DRAW_FOUR, "DRAW_FOUR", 0, "Draw Four-Way Symmetric", "Each point also mirrored across both axes"},
      {SKETCH_KM_DRAW_HALF_TURN, "DRAW_HALF_TURN", 0, "Draw 180 Degree Symmetric", "Each point also turned half round the origin, or the picked point or circle"},
      {SKETCH_KM_DRAW_REPEAT, "DRAW_REPEAT", 0, "Draw Repeated", "Each point also in every copy one step apart; type the count"},
      {SKETCH_KM_DRAW_REVOLVE, "DRAW_REVOLVE", 0, "Draw Revolved", "Each point also in every sector round the center; type the count"},
      {SKETCH_KM_CURVE_KINK, "CURVE_KINK", 0, "Sharp / Smooth Point", "The picked control point or through point becomes a sharp corner, or smooth again"},
      {SKETCH_KM_CURVE_DEGREE_UP, "CURVE_DEGREE_UP", 0, "Degree Up", "The picked control-point curve one degree higher, with the same shape (up to 7)"},
      {SKETCH_KM_CURVE_DEGREE_DOWN, "CURVE_DEGREE_DOWN", 0, "Degree Down", "The picked control-point curve one degree lower, fitted (down to 2)"},
      {SKETCH_KM_CURVE_TO_SPLINE, "CURVE_TO_SPLINE", 0, "To Control-Point Curve", "The picked lines, arcs, circles, ellipses and conics as control-point curves"},
      {SKETCH_KM_OFFSET_CORNER, "OFFSET_CORNER", 0, "Offset Corner", "Sharp, round, smooth, chamfer, in turn, for the next closed offset"},
      {SKETCH_KM_OFFSET_BOTH, "OFFSET_BOTH", 0, "Offset Both Sides", "Offset the curve under the cursor to both sides"},
      {SKETCH_KM_OFFSET_THROUGH, "OFFSET_THROUGH", 0, "Offset Through Point", "Offset distance is the gap from the curve to the picked point"},
      {SKETCH_KM_OFFSET_CAP, "OFFSET_CAP", 0, "Offset Cap", "Join the two open offsets' ends with lines"},
      {SKETCH_KM_OFFSET_TOL, "OFFSET_TOL", 0, "Offset Tolerance", "Type the fit tolerance of the next free-curve offset"},
      {SKETCH_KM_EXTEND_NATURAL, "EXTEND_NATURAL", 0, "Extend Naturally", "Extend a curve along itself"},
      {SKETCH_KM_EXTEND_LINE, "EXTEND_LINE", 0, "Extend with a Line", "The extension is a straight tangent"},
      {SKETCH_KM_EXTEND_ARC, "EXTEND_ARC", 0, "Extend with an Arc", "The extension is a tangent arc"},
      {SKETCH_KM_EXTEND_SMOOTH, "EXTEND_SMOOTH", 0, "Extend Smoothly", "A spline keeps going along its end polynomial"},
      {SKETCH_KM_EXTEND_LENGTH, "EXTEND_LENGTH", 0, "Extend by Length", "Extend the picked curve by the typed length"},
      {SKETCH_KM_EXTEND_TO_POINT, "EXTEND_TO_POINT", 0, "Extend to Point", "Extend to the picked point, along the current extension"},
      {SKETCH_KM_EXTEND_TO_CURVE, "EXTEND_TO_CURVE", 0, "Extend to Curve", "Extend to the other picked curve"},
      {SKETCH_KM_EXTEND_DRAG, "EXTEND_DRAG", 0, "Extend by Dragging", "Drag the end: the next clicks in the extend tool follow the cursor"},
      {SKETCH_KM_BRIDGE_BULGE, "BRIDGE_BULGE", 0, "Blend Bulge", "Type how far the blend pulls away from a straight line"},
      {SKETCH_KM_BRIDGE_SYM, "BRIDGE_SYM", 0, "Symmetric Blend Handles", "Both ends of the blend use the same bulge"},
      {SKETCH_KM_BRIDGE_JOIN, "BRIDGE_JOIN", 0, "Join Blend", "Trim is already at the ends; join the blend to the two curves when they are splines"},
      {SKETCH_KM_MATCH_EDGE, "MATCH_EDGE", 0, "Match to Edge", "The picked curve's near end meets the sheet edge under the cursor. Again: G0, G1, G2"},
      {SKETCH_KM_REBUILD, "REBUILD", 0, "Rebuild Curve", "Refit the picked spline to a tolerance, keeping corners. Type the point count"},
      {SKETCH_KM_FIT_CRV, "FIT_CRV", 0, "Fit Curve", "The fewest controls that stay within the tolerance"},
      {SKETCH_KM_FAIR, "FAIR", 0, "Fair Curve", "Smooth the controls without leaving the tolerance"},
      {SKETCH_KM_SIMPLIFY, "SIMPLIFY", 0, "Simplify Curve", "Spans that are lines or arcs become real lines and arcs"},
      {SKETCH_KM_HELIX, "HELIX", 0, "Helix", "A 3D helix: turns, pitch, start radius, end radius. Type turns"},
      {SKETCH_KM_POINT_ON_FACE, "POINT_ON_FACE", 0, "Point on Face", "The picked point stays on the face under the cursor"},
      {SKETCH_KM_ISOCURVE, "ISOCURVE", 0, "Isocurve", "A curve across the surface under the cursor, at the typed fraction"},
      {SKETCH_KM_ARRAY_CURVE, "ARRAY_CURVE", 0, "Array Along Curve", "Copies of the picked curves along the last picked curve, following it when it changes. Type the count"},
      {SKETCH_KM_ARRAY_CURVE_SPACING, "ARRAY_CURVE_SPACING", 0, "Array Along Curve Spacing", "Type the gap between copies along the curve; 0 spreads them over the whole curve"},
      {SKETCH_KM_ARRAY_CURVE_MARGIN, "ARRAY_CURVE_MARGIN", 0, "Array Along Curve Margin", "Type how far the copies keep from both ends of the curve"},
      {SKETCH_KM_ARRAY_CURVE_TURN, "ARRAY_CURVE_TURN", 0, "Array Along Curve Turn", "Copies turn with the curve, or keep the seed's turn"},
      {SKETCH_KM_HELIX_AROUND, "HELIX_AROUND", 0, "Helix Around Curve", "A helix winding round the picked curve, refitted when the curve changes"},
      {SKETCH_KM_HELIX_TURNS, "HELIX_TURNS", 0, "Helix Turns", "Type the turns of the next helix, or of the picked one"},
      {SKETCH_KM_HELIX_RADIUS, "HELIX_RADIUS", 0, "Helix Radius", "Type the start radius of the next helix, or of the picked one"},
      {SKETCH_KM_HELIX_END_RADIUS, "HELIX_END_RADIUS", 0, "Helix End Radius", "Type the end radius; with nothing typed the end radius is the start radius"},
      {SKETCH_KM_HELIX_PITCH, "HELIX_PITCH", 0, "Helix Pitch", "Type the rise per turn"},
      {SKETCH_KM_HELIX_POINTS, "HELIX_POINTS", 0, "Helix Points Per Turn", "Type the control points per turn (4 to 32)"},
      {SKETCH_KM_HELIX_DIRECTION, "HELIX_DIRECTION", 0, "Helix Direction", "Clockwise or counter-clockwise"},
      {SKETCH_KM_REBUILD_SYM, "REBUILD_SYM", 0, "Rebuild Symmetric", "Refit the picked open spline with its control points in mirror pairs, across a picked line or the middle of its ends"},
      {SKETCH_KM_OFFSET_LOOSE, "OFFSET_LOOSE", 0, "Loose Offset", "Spline offsets move the spline's own control points along the normal instead of fitting a curve"},
      {SKETCH_KM_CURVE_TWEEN, "CURVE_TWEEN", 0, "Curves Between", "Curves evenly between the two picked curves, following them; type the count after"},
      {SKETCH_KM_DRAW_ON_FACE, "DRAW_ON_FACE", 0, "Freehand on Faces", "A freehand stroke that starts on the model follows it and becomes a 3D curve"},
      {SKETCH_KM_CONTOURS, "CONTOURS", 0, "Contours", "Sections of the object under the cursor parallel to the sketch plane, the typed distance apart"},
      {SKETCH_KM_SILHOUETTE, "SILHOUETTE", 0, "Silhouette", "The outline of the object under the cursor seen along the sketch normal"},
      {SKETCH_KM_ISOCURVE_DIR, "ISOCURVE_DIR", 0, "Isocurve Direction", "Isocurves run along U or along V"},
      {SKETCH_KM_CURVE_WEIGHT, "CURVE_WEIGHT", 0, "Control Point Weight", "The weight of the picked control point (0.01 to 100): above 1 pulls the curve to it"},
      {SKETCH_KM_PLANE_OFFSET, "PLANE_OFFSET", 0, "Offset Plane", "Move the sketch plane along its normal by the typed distance"},
      {SKETCH_KM_PLANE_EDGE, "PLANE_EDGE", 0, "Plane Through Line", "Turn the sketch plane about the picked line by the typed angle (90 degrees by default)"},
      {SKETCH_KM_PLANE_MID, "PLANE_MID", 0, "Mid Plane", "Put the sketch plane halfway between it and the parallel face under the cursor"},
      {SKETCH_KM_PLANE_SAVE, "PLANE_SAVE", 0, "Save Named Plane", "Keep the sketch plane in the scene under a number (the typed one, or the next)"},
      {SKETCH_KM_PLANE_RESTORE, "PLANE_RESTORE", 0, "Restore Named Plane", "Put the sketch on the named plane of the typed number"},
      {SKETCH_KM_PLANE_DELETE, "PLANE_DELETE", 0, "Delete Named Plane", "Type the number, then Enter"},
      {SKETCH_KM_PLANE_3PT, "PLANE_3PT", 0, "Plane Through Points", "Origin, +X, then a point on the +Y side. Two points and Enter: parallel to the view"},
      {SKETCH_KM_PLANE_THROUGH, "PLANE_THROUGH", 0, "Plane Through Point", "Keep the axes and move the plane along its normal onto the point"},
      {SKETCH_KM_PLANE_ALONG, "PLANE_ALONG", 0, "Plane Along Curve", "Perpendicular to a sketch curve at a point on it"},
      {SKETCH_KM_SLOT_FROM_LINE, "SLOT_FROM_LINE", 0, "Slot from Line", "The selected line becomes the centerline of a slot"},
      {SKETCH_KM_GUIDE_LINE, "GUIDE_LINE", 0, "Temporary Construction Line", "Drag a construction line from the current snap. It is not part of the sketch"},
      {SKETCH_KM_GUIDE_CLEAR, "GUIDE_CLEAR", 0, "Clear Temporary Construction Lines", "Drop every temporary construction line"},
      {SKETCH_KM_SNAP_CV, "SNAP_CV", 0, "Snap to Control Points", "Snap to the control points and knots of control-point curves, or stop"},
      {SKETCH_KM_SNAP_BETWEEN, "SNAP_BETWEEN", 0, "Snap Between", "Snap to the middle of the last two points snapped to, or stop"},
      {SKETCH_KM_SNAP_PERCENT, "SNAP_PERCENT", 0, "Snap Along by Percent", "The next point at the typed percent of the curve under the cursor"},
      {SKETCH_KM_SNAP_ALONG, "SNAP_ALONG", 0, "Snap Along by Distance", "The next point the typed distance along the curve under the cursor, from its nearer end"},
      {SKETCH_KM_SNAP_FROM, "SNAP_FROM", 0, "From", "The point under the cursor is the base of the next point and its relative coordinates"},
      {SKETCH_KM_LINE_INFINITE, "LINE_INFINITE", 0, "Infinite Line", "The picked lines become construction lines that go on for ever, or finite again"},
      {SKETCH_KM_DEFORM_BEND, "DEFORM_BEND", 0, "Bend", "Bend the picked curves round by the typed angle (90 degrees): their bottom edge becomes an arc"},
      {SKETCH_KM_DEFORM_TAPER, "DEFORM_TAPER", 0, "Taper", "Narrow the picked curves toward the right, to the typed factor (0.5)"},
      {SKETCH_KM_DEFORM_SKEW, "DEFORM_SKEW", 0, "Skew", "Slant the picked curves by the typed angle (30 degrees)"},
      {SKETCH_KM_DEFORM_FLOW, "DEFORM_FLOW", 0, "Flow Along Curve", "Lay the picked curves along the last picked curve, stretched to its length"},
      {SKETCH_KM_SELECT_TANGENT, "SELECT_TANGENT", 0, "Select Tangent Chain", "Pick the curves joined to the picked one where they run on smoothly"},
      {SKETCH_KM_SELECT_OVERLAP, "SELECT_OVERLAP", 0, "Select Overlapping", "Pick every curve that lies along another curve (of two the same, one); X deletes them"},
      {SKETCH_KM_CURVE_DEVIATION, "CURVE_DEVIATION", 0, "Curve Deviation", "The largest and smallest gap between the two picked curves, marked"},
      {SKETCH_KM_SHOW_SELF_ISECT, "SHOW_SELF_ISECT", 0, "Self Intersections", "Mark where curves cross themselves, or stop"},
      {SKETCH_KM_SHOW_CURVATURE_CIRCLE, "SHOW_CURVATURE_CIRCLE", 0, "Curvature Circle", "Show the osculating circle of the curve under the cursor, or stop"},
      {SKETCH_KM_CLIP_COPY, "CLIP_COPY", 0, "Copy Curves", "Copy the picked curves, held from the cursor"},
      {SKETCH_KM_CLIP_CUT, "CLIP_CUT", 0, "Cut Curves", "Copy the picked curves, held from the cursor, and remove them"},
      {SKETCH_KM_CLIP_PASTE, "CLIP_PASTE", 0, "Paste Curves", "Add the copied curves with their base point at the cursor"},
      {SKETCH_KM_HIDE_CURVES, "HIDE_CURVES", 0, "Hide Curves", "Hide the picked curves: still solved, not drawn, picked, snapped to or written"},
      {SKETCH_KM_SHOW_ALL, "SHOW_ALL", 0, "Show All", "Show every hidden curve again, picked"},
      {SKETCH_KM_HIDE_SWAP, "HIDE_SWAP", 0, "Swap Hidden", "Show the hidden curves and hide the others"},
      {SKETCH_KM_HIDE_CVS, "HIDE_CVS", 0, "Hide Control Points", "Hide the inner control points of control-point curves, or show them"},
      {SKETCH_KM_SELECT_FREE, "SELECT_FREE", 0, "Find Under-Constrained", "Pick every curve that can still move"},
      {SKETCH_KM_SELECT_CONFLICT, "SELECT_CONFLICT", 0, "Next Conflict", "Pick the next conflicting or redundant constraint and its curves; X deletes it"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "type", type_items, SKETCH_KM_HORIZONTAL, "Type", "");
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Snap categories
 *
 * The bits that are off live in the window manager as `sketch_snap_off`, so the menu can show
 * them as check boxes and the setting stays for the rest of the Blender session.
 * \{ */

static wmOperatorStatus sketch_snap_filter_exec(bContext *C, wmOperator *op)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const int bit = RNA_enum_get(op->ptr, "category");
  IDProperty *props = IDP_EnsureProperties(&wm->id);
  IDProperty *off = IDP_GetPropertyFromGroup(props, "sketch_snap_off");
  if (off == nullptr || off->type != IDP_INT) {
    if (off != nullptr) {
      IDP_FreeFromGroup(props, off);
    }
    off = bke::idprop::create("sketch_snap_off", 0).release();
    IDP_AddToGroup(props, off);
  }
  /* All on again from the "all" entry. */
  IDP_int_set(off, (bit == 0) ? 0 : (IDP_int_get(off) ^ bit));
  if (session_live != nullptr && session_live->region != nullptr) {
    ED_region_tag_redraw(session_live->region);
  }
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_snap_filter(wmOperatorType *ot)
{
  ot->name = "Sketch Snap Category";
  ot->idname = "CURVE_OT_sketch_snap_filter";
  ot->description = "Turn one kind of sketch snap on or off";
  ot->exec = sketch_snap_filter_exec;

  static const EnumPropertyItem items[] = {
      {0, "ALL", 0, "All", "Turn every kind back on"},
      {SNAP_CAT_END, "END", 0, "Endpoint", ""},
      {SNAP_CAT_MID, "MID", 0, "Midpoint", ""},
      {SNAP_CAT_CENTER, "CENTER", 0, "Center and Quadrant", ""},
      {SNAP_CAT_ISECT, "ISECT", 0, "Intersection", ""},
      {SNAP_CAT_VISECT, "VISECT", 0, "Extension Intersection", ""},
      {SNAP_CAT_TAN, "TAN", 0, "Tangent", ""},
      {SNAP_CAT_PERP, "PERP", 0, "Perpendicular", ""},
      {SNAP_CAT_ON, "ON", 0, "On Curve", ""},
      {SNAP_CAT_GUIDE, "GUIDE", 0, "Inference Lines", "Horizontal, vertical, parallel, perpendicular, alignment"},
      {SNAP_CAT_ANGLE, "ANGLE", 0, "Angle Steps", "45 degrees, 15 with Shift"},
      {SNAP_CAT_EXT, "EXT", 0, "Model", "Sheet and mesh geometry"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "category", items, SNAP_CAT_END, "Category", "");
}

/** \} */

static bool session_parameter_name_char(const char c, const bool first)
{
  return (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || c == '_' ||
         (!first && c >= '0' && c <= '9');
}

static bool session_parameter_name_valid(const char *name)
{
  const size_t len = strlen(name);
  if (len == 0 || len >= 64 || !session_parameter_name_char(name[0], true)) {
    return false;
  }
  for (size_t i = 1; i < len; i++) {
    if (!session_parameter_name_char(name[i], false)) {
      return false;
    }
  }
  return true;
}

static bool session_parameter_rewrite_references(
    Sketch *sk, const char *old_name, const char *new_name)
{
  if (STREQ(old_name, new_name)) {
    return true;
  }
  for (int i = 0; i < sk->constraints_num; i++) {
    char *expression = sk->constraints[i].expression;
    if (expression[0] == '\0') {
      continue;
    }
    const std::string source(expression);
    std::string rewritten;
    rewritten.reserve(source.size() + strlen(new_name));
    for (size_t at = 0; at < source.size();) {
      if ((source[at] >= '0' && source[at] <= '9') ||
          (source[at] == '.' && at + 1 < source.size() && source[at + 1] >= '0' &&
           source[at + 1] <= '9'))
      {
        const size_t start = at;
        while (at < source.size() && source[at] >= '0' && source[at] <= '9') {
          at++;
        }
        if (at < source.size() && source[at] == '.') {
          at++;
          while (at < source.size() && source[at] >= '0' && source[at] <= '9') {
            at++;
          }
        }
        if (at < source.size() && (source[at] == 'e' || source[at] == 'E')) {
          at++;
          if (at < source.size() && (source[at] == '+' || source[at] == '-')) {
            at++;
          }
          while (at < source.size() && source[at] >= '0' && source[at] <= '9') {
            at++;
          }
        }
        rewritten.append(source, start, at - start);
        continue;
      }
      if (!session_parameter_name_char(source[at], true)) {
        rewritten.push_back(source[at++]);
        continue;
      }
      const size_t start = at++;
      while (at < source.size() && session_parameter_name_char(source[at], false)) {
        at++;
      }
      const std::string token = source.substr(start, at - start);
      rewritten += (token == old_name) ? new_name : token;
      if (rewritten.size() >= sizeof(sk->constraints[i].expression)) {
        return false;
      }
    }
    memset(expression, 0, sizeof(sk->constraints[i].expression));
    memcpy(expression, rewritten.c_str(), rewritten.size() + 1);
  }
  return true;
}

template<typename T> static T *sketch_pattern_duplicate_array(const T *source)
{
  return source != nullptr ? static_cast<T *>(MEM_dupallocN(source)) : nullptr;
}

static Sketch *sketch_pattern_duplicate(const Sketch *source)
{
  if (source == nullptr) {
    return nullptr;
  }
  Sketch *copy = BKE_sketch_new();
  *copy = *source;
  copy->points = sketch_pattern_duplicate_array(source->points);
  copy->entities = sketch_pattern_duplicate_array(source->entities);
  copy->constraints = sketch_pattern_duplicate_array(source->constraints);
  copy->extra_pts = sketch_pattern_duplicate_array(source->extra_pts);
  copy->names = sketch_pattern_duplicate_array(source->names);
  copy->region_picks = sketch_pattern_duplicate_array(source->region_picks);
  copy->knots = sketch_pattern_duplicate_array(source->knots);
  copy->pattern_data = sketch_pattern_duplicate_array(source->pattern_data);
  return copy;
}

static bool sketch_pattern_parse_suppressed(const std::string &text,
                                            uint32_t &r_mask,
                                            Vector<int> &r_more,
                                            std::string &r_error)
{
  r_mask = 0;
  r_more.clear();
  size_t begin = 0;
  while (begin < text.size()) {
    while (begin < text.size() && (text[begin] == ',' || std::isspace(text[begin]))) {
      begin++;
    }
    if (begin == text.size()) {
      break;
    }
    const size_t end = text.find(',', begin);
    const std::string token = text.substr(begin, end == std::string::npos ? end : end - begin);
    size_t consumed = 0;
    long value = 0;
    try {
      value = std::stol(token, &consumed);
    }
    catch (const std::exception &) {
      r_error = "跳过编号必须是逗号分隔的正整数";
      return false;
    }
    if (consumed != token.size() || value < 1 ||
        value > bke::sketch_pattern::pattern_max_instances)
    {
      r_error = "跳过编号必须在 1 到 100000 之间";
      return false;
    }
    const int copy = int(value);
    if (copy < 32) {
      r_mask |= uint32_t(1) << copy;
    }
    else {
      r_more.append_non_duplicates(copy);
    }
    if (end == std::string::npos) {
      break;
    }
    begin = end + 1;
  }
  return true;
}

static int sketch_pattern_mode_for_type(const int type)
{
  return type == SKETCH_PATTERN_POLAR ? 1 : type == SKETCH_PATTERN_CURVE ? 2 : 0;
}

static int sketch_pattern_type_for_mode(const int mode, const bool two_d)
{
  return mode == 1 ? SKETCH_PATTERN_POLAR :
         mode == 2 ? SKETCH_PATTERN_CURVE :
         two_d      ? SKETCH_PATTERN_RECT :
                      SKETCH_PATTERN_LINEAR;
}

static bool sketch_pattern_edit_poll(bContext *C)
{
  const Object *ob = CTX_data_active_object(C);
  return session_live != nullptr && session_object_alive(C, session_live->ob) &&
         ob == session_live->ob && ob->data != nullptr;
}

static bool sketch_pattern_edit_read(bContext *C, wmOperator *op, Sketch **r_sk)
{
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob != (session_live != nullptr ? session_live->ob : nullptr) ||
      ob->data == nullptr)
  {
    return false;
  }
  const char *err = nullptr;
  Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(ob->data), &err);
  if (sk == nullptr) {
    return false;
  }
  const int index = RNA_int_get(op->ptr, "index");
  if (index >= 0) {
    const Vector<SessionPatternRec> recs = session_patterns_get(sk);
    if (index >= recs.size() || recs[index].type == SKETCH_PATTERN_MIRROR) {
      BKE_sketch_free(sk);
      return false;
    }
  }
  *r_sk = sk;
  return true;
}

static wmOperatorStatus sketch_pattern_edit_invoke(bContext *C,
                                                   wmOperator *op,
                                                   const wmEvent * /*event*/)
{
  Sketch *sk = nullptr;
  if (!sketch_pattern_edit_read(C, op, &sk)) {
    BKE_report(op->reports, RPT_ERROR, "先打开草图，并选择一个可编辑的阵列");
    return OPERATOR_CANCELLED;
  }
  const int index = RNA_int_get(op->ptr, "index");
  if (index >= 0) {
    const Vector<SessionPatternRec> recs = session_patterns_get(sk);
    const SessionPatternRec &rec = recs[index];
    RNA_enum_set(op->ptr, "mode", sketch_pattern_mode_for_type(rec.type));
    RNA_boolean_set(op->ptr, "two_d", rec.type == SKETCH_PATTERN_RECT);
    RNA_boolean_set(op->ptr, "use_axis", rec.axis != 0);
    RNA_boolean_set(op->ptr, "use_axis_b", rec.axis_b != 0);
    RNA_boolean_set(op->ptr, "use_selected_center", false);
    RNA_int_set(op->ptr, "count", rec.count);
    RNA_int_set(op->ptr, "count_b", rec.count_b > 0 ? rec.count_b : 3);
    RNA_float_set(op->ptr, "spacing", rec.value);
    RNA_float_set(op->ptr, "spacing_b", rec.value_b);
    RNA_float_set(op->ptr, "angle", rec.direction_angle);
    RNA_float_set(op->ptr, "angle_b", rec.direction_angle_b);
    RNA_float_set(op->ptr, "total_angle", rec.value);
    RNA_float_set(op->ptr, "margin", rec.value_b);
    RNA_boolean_set(
        op->ptr, "bidirectional", (rec.options & SKETCH_PATTERN_LINEAR_BIDIRECTIONAL) != 0);
    RNA_boolean_set(
        op->ptr, "total_length", (rec.options & SKETCH_PATTERN_LINEAR_TOTAL_LENGTH) != 0);
    RNA_boolean_set(
        op->ptr, "backward", (rec.options & SKETCH_PATTERN_CURVE_BACKWARD) != 0);
    RNA_boolean_set(
        op->ptr, "fixed_turn", (rec.options & SKETCH_PATTERN_CURVE_FIXED_TURN) != 0);
    std::string suppressed;
    for (int i = 1; i < 32; i++) {
      if ((rec.skip >> i) & 1u) {
        if (!suppressed.empty()) {
          suppressed += ", ";
        }
        suppressed += std::to_string(i);
      }
    }
    for (const int i : rec.skip_more) {
      if (!suppressed.empty()) {
        suppressed += ", ";
      }
      suppressed += std::to_string(i);
    }
    RNA_string_set(op->ptr, "suppressed", suppressed.c_str());
    if (rec.type == SKETCH_PATTERN_POLAR && rec.axis != 0) {
      const int center = session_ent_of_uid(sk, rec.axis);
      if (center >= 0 && session_idx_ok(sk, sk->entities[center].p0)) {
        RNA_float_set(op->ptr, "center_x", sk->points[sk->entities[center].p0].co[0]);
        RNA_float_set(op->ptr, "center_y", sk->points[sk->entities[center].p0].co[1]);
      }
    }
  }
  BKE_sketch_free(sk);
  return WM_operator_props_dialog_popup(C, op, 420);
}

static void sketch_pattern_edit_ui(bContext *C, wmOperator *op)
{
  ui::Layout &layout = *op->layout;
  const int index = RNA_int_get(op->ptr, "index");
  Sketch *sk = nullptr;
  if (index >= 0 && sketch_pattern_edit_read(C, op, &sk)) {
    const Vector<SessionPatternRec> recs = session_patterns_get(sk);
    char text[160];
    session_pattern_text(recs[index], text, sizeof(text));
    layout.label(text, ICON_MOD_ARRAY);
    BKE_sketch_free(sk);
  }
  else {
    layout.prop(op->ptr, "mode", UI_ITEM_NONE, "阵列类型", ICON_NONE);
  }
  const int mode = RNA_enum_get(op->ptr, "mode");
  const bool two_d = RNA_boolean_get(op->ptr, "two_d");
  const bool curve_spacing = mode == 2 && RNA_float_get(op->ptr, "spacing") > 0.0f;
  if (!curve_spacing) {
    layout.prop(op->ptr, "count", UI_ITEM_NONE,
                (mode == 0 && !two_d && RNA_boolean_get(op->ptr, "bidirectional")) ?
                    "每侧份数" :
                    (mode == 0 && two_d) ? "第一方向份数" : "份数",
                ICON_NONE);
  }
  if (mode == 0) {
    layout.prop(op->ptr, "two_d", UI_ITEM_NONE, "启用第二方向", ICON_NONE);
    if (two_d) {
      layout.prop(op->ptr, "count_b", UI_ITEM_NONE, "第二方向份数", ICON_NONE);
      layout.prop(op->ptr, "spacing", UI_ITEM_NONE, "第一方向间距（0 自动）", ICON_NONE);
      layout.prop(op->ptr, "spacing_b", UI_ITEM_NONE, "第二方向间距（0 自动）", ICON_NONE);
      layout.prop(op->ptr, "use_axis", UI_ITEM_NONE, "使用末尾选择的直线作为第一方向", ICON_NONE);
      if (!RNA_boolean_get(op->ptr, "use_axis")) {
        layout.prop(op->ptr, "angle", UI_ITEM_NONE, "第一方向角度", ICON_NONE);
      }
      layout.prop(op->ptr, "use_axis_b", UI_ITEM_NONE, "使用末尾选择的直线作为第二方向", ICON_NONE);
      if (!RNA_boolean_get(op->ptr, "use_axis_b")) {
        layout.prop(op->ptr, "angle_b", UI_ITEM_NONE, "第二方向角度", ICON_NONE);
      }
      layout.label("先选种子；启用方向线时，按第二方向、第一方向的顺序最后选择", ICON_NONE);
    }
    else {
      layout.prop(op->ptr, "spacing", UI_ITEM_NONE,
                  RNA_boolean_get(op->ptr, "total_length") ? "总长" : "间距（0 自动）",
                  ICON_NONE);
      layout.prop(op->ptr, "use_axis", UI_ITEM_NONE, "使用末尾选择的直线作为方向", ICON_NONE);
      if (!RNA_boolean_get(op->ptr, "use_axis")) {
        layout.prop(op->ptr, "angle", UI_ITEM_NONE, "方向角度", ICON_NONE);
      }
      layout.prop(op->ptr, "bidirectional", UI_ITEM_NONE, "双向", ICON_NONE);
      if (RNA_boolean_get(op->ptr, "bidirectional")) {
        layout.prop(op->ptr, "total_length", UI_ITEM_NONE, "输入总长", ICON_NONE);
      }
      layout.label("先选全部种子；启用时最后选择的直线作为方向", ICON_NONE);
    }
  }
  else if (mode == 1) {
    layout.prop(op->ptr, "total_angle", UI_ITEM_NONE, "总角度", ICON_NONE);
    if (index < 0) {
      layout.prop(op->ptr, "use_selected_center", UI_ITEM_NONE, "使用末尾选择的点或圆心", ICON_NONE);
    }
    if (index >= 0 || !RNA_boolean_get(op->ptr, "use_selected_center")) {
      layout.prop(op->ptr, "center_x", UI_ITEM_NONE, "中心 X", ICON_NONE);
      layout.prop(op->ptr, "center_y", UI_ITEM_NONE, "中心 Y", ICON_NONE);
    }
    layout.label(index >= 0 ? "修改中心后应用，所有副本会围绕新中心重建" :
                              "先选种子；启用选择中心时最后选择点或圆",
                 ICON_NONE);
  }
  else if (mode == 2) {
    layout.prop(op->ptr, "spacing", UI_ITEM_NONE, "间距（0 铺满）", ICON_NONE);
    layout.prop(op->ptr, "margin", UI_ITEM_NONE, "两端留白", ICON_NONE);
    layout.prop(op->ptr, "fixed_turn", UI_ITEM_NONE, "保持种子朝向", ICON_NONE);
    layout.prop(op->ptr, "backward", UI_ITEM_NONE, "沿路径反向", ICON_NONE);
    layout.label("间距大于 0 时会沿路径尽量放满，份数由路径长度决定", ICON_NONE);
    layout.label("先选种子，再按 Shift 选择路径曲线", ICON_NONE);
  }
  layout.prop(op->ptr, "suppressed", UI_ITEM_NONE, "跳过编号", ICON_NONE);
  layout.label("编号用逗号分隔，例如 2, 5, 32；原图形是第 0 份", ICON_NONE);
}

static wmOperatorStatus sketch_pattern_edit_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  Sketch *original = nullptr;
  if (!sketch_pattern_edit_read(C, op, &original)) {
    BKE_report(op->reports, RPT_ERROR, "无法读取当前草图");
    return OPERATOR_CANCELLED;
  }
  Sketch *sk = sketch_pattern_duplicate(original);
  BKE_sketch_free(original);
  auto cancel = [&](const char *message) {
    BKE_report(op->reports, RPT_ERROR, message);
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  };
  const int index = RNA_int_get(op->ptr, "index");
  const int mode = RNA_enum_get(op->ptr, "mode");
  const bool two_d = RNA_boolean_get(op->ptr, "two_d");
  const int type = sketch_pattern_type_for_mode(mode, two_d);
  const int count = RNA_int_get(op->ptr, "count");
  const int count_b = RNA_int_get(op->ptr, "count_b");
  float spacing = RNA_float_get(op->ptr, "spacing");
  float spacing_b = RNA_float_get(op->ptr, "spacing_b");
  const float angle = RNA_float_get(op->ptr, "angle");
  const float angle_b = RNA_float_get(op->ptr, "angle_b");
  const float total_angle = RNA_float_get(op->ptr, "total_angle");
  const float margin = RNA_float_get(op->ptr, "margin");
  const bool bidirectional = RNA_boolean_get(op->ptr, "bidirectional");
  const bool total_length = RNA_boolean_get(op->ptr, "total_length");
  const bool backward = RNA_boolean_get(op->ptr, "backward");
  const bool fixed_turn = RNA_boolean_get(op->ptr, "fixed_turn");
  const bool use_axis = RNA_boolean_get(op->ptr, "use_axis");
  const bool use_axis_b = RNA_boolean_get(op->ptr, "use_axis_b");
  const bool use_center = RNA_boolean_get(op->ptr, "use_selected_center");
  if (!std::isfinite(spacing) || !std::isfinite(spacing_b) || !std::isfinite(angle) ||
      !std::isfinite(angle_b) || !std::isfinite(total_angle) || !std::isfinite(margin) ||
      spacing < 0.0f || spacing_b < 0.0f || margin < 0.0f)
  {
    return cancel("阵列参数必须是有限的非负数");
  }
  uint32_t skip = 0;
  Vector<int> skip_more;
  std::string parse_error;
  if (!sketch_pattern_parse_suppressed(
          RNA_string_get(op->ptr, "suppressed"), skip, skip_more, parse_error))
  {
    return cancel(parse_error.c_str());
  }
  if (type == SKETCH_PATTERN_LINEAR && (count < (bidirectional ? 1 : 2) ||
                                        (bidirectional && int64_t(count) * 2 + 1 >
                                                              bke::sketch_pattern::pattern_max_instances)))
  {
    return cancel("线性阵列份数超出范围或资源预算");
  }
  if (type == SKETCH_PATTERN_RECT &&
      (count < 2 || count_b < 2 ||
       int64_t(count) * count_b > bke::sketch_pattern::pattern_max_instances))
  {
    return cancel("矩形阵列总份数超出 100000 的资源预算");
  }
  if (type == SKETCH_PATTERN_POLAR &&
      (count < 2 || count > bke::sketch_pattern::pattern_max_instances ||
       std::fabs(total_angle) < 1.0e-6f ||
       std::fabs(total_angle) > 2.0f * float(M_PI) + 1.0e-5f))
  {
    return cancel("环形阵列需要至少 2 份，总角度范围为 −360° 到 360°，且不能为 0°");
  }
  if (type == SKETCH_PATTERN_CURVE &&
      (count < 2 || count > bke::sketch_pattern::pattern_max_instances))
  {
    return cancel("沿曲线阵列份数超出范围");
  }

  int changed_index = index;
  if (index >= 0) {
    Vector<SessionPatternRec> recs = session_patterns_get(sk);
    SessionPatternRec &rec = recs[index];
    const int previous_axis = rec.axis;
    const int previous_axis_b = rec.axis_b;
    const int previous_type = rec.type;
    rec.type = type;
    Vector<int> seeds = session_pattern_seeds(sk, rec);
    auto axis_direction = [&](const int uid, const float fallback_angle, float r_direction[2]) {
      const int ent = session_ent_of_uid(sk, uid);
      if (ent >= 0 && sk->entities[ent].type == SKETCH_ENT_LINE) {
        const SketchEntity &line = sk->entities[ent];
        r_direction[0] = sk->points[line.p1].co[0] - sk->points[line.p0].co[0];
        r_direction[1] = sk->points[line.p1].co[1] - sk->points[line.p0].co[1];
        if (normalize_v2(r_direction) > 1.0e-8f) {
          return;
        }
      }
      r_direction[0] = std::cos(fallback_angle);
      r_direction[1] = std::sin(fallback_angle);
    };
    rec.count = (type == SKETCH_PATTERN_CURVE && spacing > 0.0f) ?
                    bke::sketch_pattern::pattern_max_instances :
                    count;
    rec.skip = skip;
    rec.skip_more = skip_more;
    if (type == SKETCH_PATTERN_LINEAR) {
      rec.axis = use_axis ? previous_axis : 0;
      if (use_axis && rec.axis == 0) {
        return cancel("当前阵列没有方向线；请取消使用方向线并输入角度");
      }
      rec.direction_angle = angle;
      float direction[2];
      axis_direction(rec.axis, angle, direction);
      const int64_t intervals = bidirectional ? int64_t(count) * 2 : int64_t(count - 1);
      const float auto_spacing = session_pattern_extent_spacing(sk, seeds, direction, 0.0f);
      rec.value = spacing > 0.0f ?
                      spacing :
                      auto_spacing * float(total_length ? std::max<int64_t>(intervals, 1) : 1);
      rec.options &= ~(SKETCH_PATTERN_LINEAR_BIDIRECTIONAL |
                       SKETCH_PATTERN_LINEAR_TOTAL_LENGTH |
                       SKETCH_PATTERN_LINEAR_ANGLE_DIRECTION);
      if (rec.axis == 0) {
        rec.options |= SKETCH_PATTERN_LINEAR_ANGLE_DIRECTION;
      }
      if (bidirectional) {
        rec.options |= SKETCH_PATTERN_LINEAR_BIDIRECTIONAL;
      }
      if (total_length) {
        rec.options |= SKETCH_PATTERN_LINEAR_TOTAL_LENGTH;
      }
    }
    else if (type == SKETCH_PATTERN_RECT) {
      rec.axis = use_axis ? previous_axis : 0;
      rec.axis_b = use_axis_b ? previous_axis_b : 0;
      if ((use_axis && rec.axis == 0) || (use_axis_b && rec.axis_b == 0)) {
        return cancel("当前阵列没有相应方向线；请取消使用方向线并输入角度");
      }
      rec.options = 0;
      rec.count_b = count_b;
      rec.direction_angle = angle;
      rec.direction_angle_b = angle_b;
      float direction[2], direction_b[2];
      axis_direction(rec.axis, angle, direction);
      axis_direction(rec.axis_b, angle_b, direction_b);
      rec.value = spacing > 0.0f ? spacing :
                                  session_pattern_extent_spacing(sk, seeds, direction, 0.0f);
      rec.value_b = spacing_b > 0.0f ? spacing_b :
                                       session_pattern_extent_spacing(sk, seeds, direction_b, 0.0f);
    }
    else if (type == SKETCH_PATTERN_POLAR) {
      if (previous_type != SKETCH_PATTERN_POLAR) {
        return cancel("修改阵列时只能在矩阵的一维和二维之间切换");
      }
      rec.value = total_angle;
      const float center_x = RNA_float_get(op->ptr, "center_x");
      const float center_y = RNA_float_get(op->ptr, "center_y");
      const int old_center = session_ent_of_uid(sk, rec.axis);
      const float old_x = old_center >= 0 && session_idx_ok(sk, sk->entities[old_center].p0) ?
                              sk->points[sk->entities[old_center].p0].co[0] :
                              0.0f;
      const float old_y = old_center >= 0 && session_idx_ok(sk, sk->entities[old_center].p0) ?
                              sk->points[sk->entities[old_center].p0].co[1] :
                              0.0f;
      if (!use_center && (rec.axis == 0 || std::hypot(center_x - old_x, center_y - old_y) > 1.0e-6f)) {
        const float center_co[2] = {center_x, center_y};
        const int center = session_ref_point(sk, center_co);
        rec.axis = session_uid(sk, center);
      }
    }
    else {
      if (previous_type != SKETCH_PATTERN_CURVE) {
        return cancel("修改阵列时不能替换为沿曲线模式");
      }
      rec.count = spacing > 0.0f ? bke::sketch_pattern::pattern_max_instances : count;
      rec.value = spacing;
      rec.value_b = margin;
      rec.options &= ~(SKETCH_PATTERN_CURVE_BACKWARD | SKETCH_PATTERN_CURVE_FIXED_TURN);
      rec.options |= SKETCH_PATTERN_CURVE_DIRECTION_FIXED;
      if (backward) {
        rec.options |= SKETCH_PATTERN_CURVE_BACKWARD;
      }
      if (fixed_turn) {
        rec.options |= SKETCH_PATTERN_CURVE_FIXED_TURN;
      }
    }
    session_patterns_set(sk, recs);
    const int rebuild_count = (type == SKETCH_PATTERN_CURVE && spacing > 0.0f) ?
                                  bke::sketch_pattern::pattern_max_instances :
                                  count;
    const char *rebuild_error = nullptr;
    if (!session_pattern_rebuild(
            sk, index, rebuild_count, {}, session_live->last_tol * 4.0f, true, &rebuild_error))
    {
      return cancel(rebuild_error != nullptr ? rebuild_error : "无法重建阵列");
    }
    const Vector<SessionPatternRec> rebuilt = session_patterns_get(sk);
    if (index >= rebuilt.size()) {
      return cancel("新参数无法在当前路径或资源预算内放置阵列");
    }
  }
  else {
    Vector<int> picks = session_picks(session_live, sk);
    if (picks.is_empty()) {
      return cancel("先选择要阵列的曲线");
    }
    Vector<int> seeds = picks;
    int axis = -1;
    int axis_b = -1;
    int options = 0;
    float value = spacing;
    if (type == SKETCH_PATTERN_CURVE) {
      if (picks.size() < 2) {
        return cancel("沿曲线阵列需要先选种子曲线，最后 Shift 选择一条路径");
      }
      axis = picks.pop_last();
      seeds = picks;
      options = SKETCH_PATTERN_CURVE_DIRECTION_FIXED |
                (backward ? SKETCH_PATTERN_CURVE_BACKWARD : 0) |
                (fixed_turn ? SKETCH_PATTERN_CURVE_FIXED_TURN : 0);
      spacing_b = margin;
    }
    else if (type == SKETCH_PATTERN_LINEAR) {
      if (use_axis) {
        if (picks.size() < 2 || sk->entities[picks.last()].type != SKETCH_ENT_LINE) {
          return cancel("先选种子，再选择一条直线作为方向");
        }
        axis = picks.pop_last();
        seeds = picks;
      }
      options = (axis < 0 ? SKETCH_PATTERN_LINEAR_ANGLE_DIRECTION : 0) |
                (bidirectional ? SKETCH_PATTERN_LINEAR_BIDIRECTIONAL : 0) |
                (total_length ? SKETCH_PATTERN_LINEAR_TOTAL_LENGTH : 0);
    }
    else if (type == SKETCH_PATTERN_RECT) {
      if (use_axis) {
        if (picks.size() < 2 || sk->entities[picks.last()].type != SKETCH_ENT_LINE) {
          return cancel("第一方向需要在种子之后选择一条直线");
        }
        axis = picks.pop_last();
      }
      if (use_axis_b) {
        if (picks.size() < 2 || sk->entities[picks.last()].type != SKETCH_ENT_LINE) {
          return cancel("第二方向需要在种子之后、第一方向之前选择一条直线");
        }
        axis_b = picks.pop_last();
      }
      seeds = picks;
    }
    else if (type == SKETCH_PATTERN_POLAR) {
      if (use_center) {
        if (picks.size() < 2 ||
            !(sk->entities[picks.last()].type == SKETCH_ENT_POINT ||
              session_is_full_circle(sk->entities[picks.last()])))
        {
          return cancel("先选种子，最后选择一个点或圆作为中心");
        }
        axis = picks.pop_last();
        seeds = picks;
      }
      else {
        const float center[2] = {RNA_float_get(op->ptr, "center_x"),
                                 RNA_float_get(op->ptr, "center_y")};
        axis = session_ref_point(sk, center);
        session_uid(sk, axis);
      }
      value = total_angle;
    }
    SessionPatternRec rec = session_build_pattern(sk,
                                                  type,
                                                  seeds,
                                                  axis,
                                                  (type == SKETCH_PATTERN_CURVE && spacing > 0.0f) ?
                                                      bke::sketch_pattern::pattern_max_instances :
                                                      count,
                                                  value,
                                                  skip,
                                                  session_live->last_tol * 4.0f,
                                                  nullptr,
                                                  axis_b,
                                                  count_b,
                                                  spacing_b,
                                                  options,
                                                  angle,
                                                  skip_more,
                                                  angle_b,
                                                  type == SKETCH_PATTERN_RECT);
    if (rec.made.is_empty()) {
      return cancel("没有可用副本；检查选择、路径长度和阵列资源预算");
    }
    Vector<SessionPatternRec> recs = session_patterns_get(sk);
    recs.append(std::move(rec));
    session_patterns_set(sk, recs);
    changed_index = int(recs.size()) - 1;
  }

  const char *err = nullptr;
  SketchSolveResult result;
  if (!BKE_sketch_solve(sk, &result, &err)) {
    return cancel(err != nullptr ? err : "阵列约束求解失败，原阵列保持不变");
  }
  session_round4b_after_solve(C, session_live, sk);
  if (!sketch_replace_splines(C, ob, sk, &err)) {
    return cancel(err != nullptr ? err : "无法更新草图曲线");
  }
  if (!BKE_sketch_write_id(static_cast<ID *>(ob->data), sk)) {
    return cancel("无法保存阵列参数");
  }
  session_forget_picks(session_live);
  const Vector<SessionPatternRec> final_recs = session_patterns_get(sk);
  if (changed_index >= 0 && changed_index < final_recs.size()) {
    session_live->sel = session_pattern_copies(sk, final_recs[changed_index]);
    char note[180];
    session_pattern_text(final_recs[changed_index], note, sizeof(note));
    session_note(session_live, note);
  }
  session_history_sync(session_live);
  session_live->dirty = true;
  session_show_status(C, session_live);
  BKE_sketch_free(sk);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_pattern_edit(wmOperatorType *ot)
{
  static const EnumPropertyItem mode_items[] = {
      {0, "MATRIX", 0, "Matrix", "Copies along one or two directions"},
      {1, "POLAR", 0, "Circular", "Copies around a center with a total sweep angle"},
      {2, "CURVE", 0, "Along Curve", "Copies along a selected path"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Sketch Array";
  ot->idname = "CURVE_OT_sketch_pattern_edit";
  ot->description = "Create or edit a sketch array feature";
  ot->invoke = sketch_pattern_edit_invoke;
  ot->exec = sketch_pattern_edit_exec;
  ot->ui = sketch_pattern_edit_ui;
  ot->poll = sketch_pattern_edit_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  PropertyRNA *prop = RNA_def_int(
      ot->srna, "index", -1, -1, 1000000, "Pattern", "Array record to edit", -1, 1000);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  RNA_def_enum(ot->srna, "mode", mode_items, 0, "Mode", "Layout mode");
  RNA_def_boolean(ot->srna, "two_d", false, "Second Direction", "Enable a second matrix direction");
  RNA_def_boolean(ot->srna, "use_axis", false, "Use Selected Direction", "Use the stored or selected direction line");
  RNA_def_boolean(ot->srna, "use_axis_b", false, "Use Selected Second Direction", "Use the stored or selected second direction line");
  RNA_def_boolean(ot->srna, "use_selected_center", false, "Use Selected Center", "Use the stored or selected point or circle as center");
  RNA_def_int(ot->srna, "count", 4, 1, 100000, "Count", "Instances or columns", 2, 100);
  RNA_def_int(ot->srna, "count_b", 3, 1, 100000, "Second Count", "Rows", 2, 100);
  RNA_def_float_distance(
      ot->srna, "spacing", 0.0f, 0.0f, 1.0e6f, "Spacing", "Zero chooses the seed extent or fills the curve", 0.0f, 10.0f);
  RNA_def_float_distance(
      ot->srna, "spacing_b", 0.0f, 0.0f, 1.0e6f, "Second Spacing", "Second rectangular spacing", 0.0f, 10.0f);
  prop = RNA_def_float(ot->srna, "angle", 0.0f, -1000.0f, 1000.0f, "Direction", "First layout direction", -M_PI, M_PI);
  RNA_def_property_subtype(prop, PROP_ANGLE);
  prop = RNA_def_float(ot->srna, "angle_b", float(M_PI_2), -1000.0f, 1000.0f, "Second Direction", "Second rectangular direction", -M_PI, M_PI);
  RNA_def_property_subtype(prop, PROP_ANGLE);
  prop = RNA_def_float(ot->srna, "total_angle", float(2.0 * M_PI), -1000.0f, 1000.0f, "Total Angle", "Circular pattern total sweep", -2.0f * float(M_PI), 2.0f * float(M_PI));
  RNA_def_property_subtype(prop, PROP_ANGLE);
  RNA_def_float_distance(
      ot->srna, "margin", 0.0f, 0.0f, 1.0e6f, "End Margin", "Leave this distance clear at each end", 0.0f, 10.0f);
  RNA_def_boolean(ot->srna, "bidirectional", false, "Bidirectional", "Instances on both sides of the seed");
  RNA_def_boolean(ot->srna, "total_length", false, "Total Length", "Divide the entered length between instances");
  RNA_def_boolean(ot->srna, "backward", false, "Backward", "Place curve copies toward the path start");
  RNA_def_boolean(ot->srna, "fixed_turn", false, "Keep Turn", "Keep the seed orientation along a curve");
  RNA_def_float_distance(ot->srna, "center_x", 0.0f, -1.0e6f, 1.0e6f, "Center X", "Circular center in sketch coordinates", -1000.0f, 1000.0f);
  RNA_def_float_distance(ot->srna, "center_y", 0.0f, -1.0e6f, 1.0e6f, "Center Y", "Circular center in sketch coordinates", -1000.0f, 1000.0f);
  RNA_def_string(ot->srna, "suppressed", nullptr, 512, "Suppressed Copies", "Comma-separated copy numbers to leave out");
}

static bool sketch_parameter_poll(bContext *C)
{
  if (!sketch_solve_poll(C)) {
    return false;
  }
  const Object *ob = CTX_data_active_object(C);
  return ob != nullptr && BKE_sketch_id_has(static_cast<const ID *>(ob->data));
}

static bool sketch_parameter_read(bContext *C, wmOperator *op, Sketch **r_sk, int *r_index)
{
  Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->type != OB_CURVES_LEGACY || ob->data == nullptr) {
    return false;
  }
  const char *err = nullptr;
  Sketch *sk = BKE_sketch_read_id(static_cast<const ID *>(ob->data), &err);
  const int index = RNA_int_get(op->ptr, "constraint");
  if (sk == nullptr || index < 0 || index >= sk->constraints_num ||
      !session_constraint_is_value(sk->constraints[index].type))
  {
    BKE_sketch_free(sk);
    return false;
  }
  session_ensure_dimension_names(sk);
  *r_sk = sk;
  *r_index = index;
  return true;
}

static wmOperatorStatus sketch_parameter_invoke(bContext *C,
                                                wmOperator *op,
                                                const wmEvent * /*event*/)
{
  Sketch *sk = nullptr;
  int index = -1;
  if (!sketch_parameter_read(C, op, &sk, &index)) {
    BKE_report(op->reports, RPT_ERROR, "Could not read this sketch dimension");
    return OPERATOR_CANCELLED;
  }
  SketchConstraint &c = sk->constraints[index];
  if (RNA_string_get(op->ptr, "name").empty()) {
    RNA_string_set(op->ptr, "name", sk->names + size_t(index) * 64);
    float displayed = c.value;
    if (c.type == SKETCH_CONS_RADIUS && (c.flag & SKETCH_CONS_DIAMETER)) {
      displayed *= 2.0f;
    }
    RNA_float_set(op->ptr, "value_length", displayed);
    RNA_float_set(op->ptr, "value_angle", c.value);
    RNA_float_set(op->ptr, "value_scalar", c.value);
  }
  BKE_sketch_free(sk);
  return WM_operator_props_dialog_popup(C, op, 320);
}

static void sketch_parameter_ui(bContext *C, wmOperator *op)
{
  ui::Layout &layout = *op->layout;
  layout.prop(op->ptr, "name", UI_ITEM_NONE, "名称", ICON_NONE);
  Sketch *sk = nullptr;
  int index = -1;
  if (!sketch_parameter_read(C, op, &sk, &index)) {
    return;
  }
  const SketchConstraint &c = sk->constraints[index];
  if (c.flag & SKETCH_CONS_REFERENCE) {
    layout.label("参考尺寸", ICON_NONE);
  }
  else if (c.type == SKETCH_CONS_ANGLE) {
    layout.prop(op->ptr, "value_angle", UI_ITEM_NONE, "数值", ICON_NONE);
  }
  else if (ELEM(c.type, SKETCH_CONS_RATIO, SKETCH_CONS_CURVATURE)) {
    layout.prop(op->ptr, "value_scalar", UI_ITEM_NONE, "数值", ICON_NONE);
  }
  else {
    layout.prop(op->ptr, "value_length", UI_ITEM_NONE, "数值", ICON_NONE);
  }
  BKE_sketch_free(sk);
}

static wmOperatorStatus sketch_parameter_exec(bContext *C, wmOperator *op)
{
  Object *ob = CTX_data_active_object(C);
  Sketch *sk = nullptr;
  int index = -1;
  if (ob == nullptr || !sketch_parameter_read(C, op, &sk, &index)) {
    BKE_report(op->reports, RPT_ERROR, "Could not read this sketch dimension");
    return OPERATOR_CANCELLED;
  }
  SketchConstraint &c = sk->constraints[index];
  const std::string new_name = RNA_string_get(op->ptr, "name");
  if (!session_parameter_name_valid(new_name.c_str())) {
    BKE_report(op->reports, RPT_ERROR, "Name must be an ASCII identifier");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  for (int i = 0; i < sk->constraints_num; i++) {
    if (i != index && session_constraint_is_value(sk->constraints[i].type) &&
        STREQ(sk->names + size_t(i) * 64, new_name.c_str()))
    {
      BKE_report(op->reports, RPT_ERROR, "Dimension names must be unique");
      BKE_sketch_free(sk);
      return OPERATOR_CANCELLED;
    }
  }
  char *stored_name = sk->names + size_t(index) * 64;
  char old_name[64];
  STRNCPY(old_name, stored_name);
  if (!session_parameter_rewrite_references(sk, old_name, new_name.c_str())) {
    BKE_report(op->reports, RPT_ERROR, "Renaming this dimension makes an expression too long");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  BLI_strncpy(stored_name, new_name.c_str(), 64);

  if (!(c.flag & SKETCH_CONS_REFERENCE)) {
    float value;
    if (c.type == SKETCH_CONS_ANGLE) {
      value = RNA_float_get(op->ptr, "value_angle");
    }
    else if (ELEM(c.type, SKETCH_CONS_RATIO, SKETCH_CONS_CURVATURE)) {
      value = RNA_float_get(op->ptr, "value_scalar");
    }
    else {
      value = RNA_float_get(op->ptr, "value_length");
      if (c.type == SKETCH_CONS_RADIUS && (c.flag & SKETCH_CONS_DIAMETER)) {
        value *= 0.5f;
      }
    }
    if (!std::isfinite(value)) {
      BKE_report(op->reports, RPT_ERROR, "Dimension value must be finite");
      BKE_sketch_free(sk);
      return OPERATOR_CANCELLED;
    }
    const float tolerance = 1.0e-6f * std::max(1.0f, std::fabs(c.value));
    if (std::fabs(value - c.value) > tolerance) {
      c.value = value;
      c.expression[0] = '\0';
    }
  }

  const char *err = nullptr;
  SketchSolveResult info;
  if (!BKE_sketch_solve(sk, &info, &err)) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Sketch solve failed");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  if (!sketch_replace_splines(C, ob, sk, &err)) {
    BKE_report(op->reports, RPT_ERROR, err != nullptr ? err : "Sketch did not produce a curve");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (!BKE_sketch_write_id(&cu->id, sk)) {
    BKE_report(op->reports, RPT_ERROR, "Could not store the sketch parameters");
    BKE_sketch_free(sk);
    return OPERATOR_CANCELLED;
  }
  sketch_note_history(C, ob);
  BKE_sketch_free(sk);
  return OPERATOR_FINISHED;
}

void CURVE_OT_sketch_parameter_edit(wmOperatorType *ot)
{
  ot->name = "编辑草图参数";
  ot->idname = "CURVE_OT_sketch_parameter_edit";
  ot->description = "重命名尺寸或设置数值";
  ot->invoke = sketch_parameter_invoke;
  ot->exec = sketch_parameter_exec;
  ot->ui = sketch_parameter_ui;
  ot->poll = sketch_parameter_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  PropertyRNA *prop = RNA_def_int(
      ot->srna, "constraint", -1, -1, 0x7fffffff, "Dimension", "", -1, 1000);
  RNA_def_property_flag(prop, PropertyFlag(PROP_HIDDEN | PROP_SKIP_SAVE));
  RNA_def_string(ot->srna, "name", nullptr, 64, "Name", "Unique identifier used by dimension expressions");
  RNA_def_float_distance(ot->srna,
                         "value_length",
                         0.0f,
                         -1.0e6f,
                         1.0e6f,
                         "Value",
                         "Dimension value in scene units",
                         -1000.0f,
                         1000.0f);
  prop = RNA_def_float(ot->srna,
                       "value_angle",
                       0.0f,
                       -1.0e6f,
                       1.0e6f,
                       "Value",
                       "Dimension angle",
                       -100.0f,
                       100.0f);
  RNA_def_property_subtype(prop, PROP_ANGLE);
  RNA_def_float(ot->srna,
                "value_scalar",
                0.0f,
                -1.0e6f,
                1.0e6f,
                "Value",
                "Dimension value",
                -1000.0f,
                1000.0f);
}
