/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Shared between the garment operator files. Not a public editor API.
 */

#pragma once

#include <cstddef>
#include <string>

#include "BLI_index_range.hh"
#include "BLI_math_matrix_types.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_string_ref.hh"
#include "BLI_vector.hh"

#include "BKE_garment_zones.hh"
#include "BKE_report.hh"

/* DNA_sketch_types.h keeps the sketch outside the blender namespace. */
struct Sketch;

namespace blender {

struct ARegionType;
struct bContext;
struct GarmentDocument;
struct ID;
struct Main;
struct Object;
struct PanelType;
struct Scene;
struct wmOperatorType;
struct wmKeyConfig;
struct GarmentBoardPick;
struct GarmentPiece;
struct GarmentTeeSpec;
struct GarmentTeeRefs;
namespace ui {
struct Layout;
}

namespace geometry {
struct GEO_GarmentMaterial;
struct GEO_GarmentMesh;
struct GEO_GarmentSeamLink;
}  // namespace geometry

/** GARMENT_OT_build_mesh level. Later levels start from the earlier level's result. */
enum {
  /** Start positions on the body. No Newton solve. */
  GARMENT_LEVEL_INIT = 0,
  /** Sew-progress solves on a coarse mesh, under gravity, one grain per piece. */
  GARMENT_LEVEL_COARSE = 1,
  /** The coarse result carried onto the fine mesh, then finishing iterations. */
  GARMENT_LEVEL_FINE = 2,
};

/**
 * One level's sew-progress snapshots, metres in the avatar frame, kept on the
 * preview object under the hash of what that level solved from.
 */
struct GarmentCacheRecord {
  int level = 0;
  std::string key;
  int count = 0;
  /** #count snapshots of three doubles per vertex. */
  Vector<double> forms_m;
};

/** Hash of every input one level solves from, as 32 hex digits. */
std::string garment_solve_key(int level,
                              const geometry::GEO_GarmentMesh &mesh,
                              Span<geometry::GEO_GarmentSeamLink> links,
                              Span<double3> start_m,
                              Span<int> vertex_piece,
                              Span<double3> body_m,
                              Span<int3> body_tris,
                              const geometry::GEO_GarmentMaterial &material,
                              const double3 &accel_m_s2,
                              int strategy);
void garment_cache_collect(const Object *preview, Vector<GarmentCacheRecord> &r_records);
/** The record of #level with #key and #verts_num vertices, or null. */
const GarmentCacheRecord *garment_cache_find(Span<GarmentCacheRecord> records,
                                             int level,
                                             StringRef key,
                                             int verts_num);
void garment_cache_snapshots(const GarmentCacheRecord &record,
                             Vector<Vector<double3>> &r_snapshots);
GarmentCacheRecord garment_cache_record(int level,
                                        std::string key,
                                        Span<Vector<double3>> snapshots);
/** Write #records onto #preview, replacing the records of the same levels. */
void garment_cache_store(Object *preview, Span<GarmentCacheRecord> records);

/**
 * Positions on #to_mesh from positions #from_m on #from_mesh, two reference
 * meshes of the same pieces. Each #to_mesh vertex takes the barycentric mix of
 * the #from_mesh triangle of its piece that holds it in pattern coordinates;
 * one outside every triangle extrapolates from the nearest. Vertices of a
 * piece #from_mesh does not have are left alone.
 */
void garment_carry_positions(const geometry::GEO_GarmentMesh &from_mesh,
                             Span<int> from_piece,
                             Span<double3> from_m,
                             const geometry::GEO_GarmentMesh &to_mesh,
                             Span<int> to_piece,
                             MutableSpan<double3> r_to_m);

/** An unsolved placement sampled in pattern coordinates, for importing into arrangement. */
struct GarmentArrangementSurface {
  Object *worn = nullptr;
  Object *source = nullptr;
  int piece_id = 0;
  Vector<double2> pattern_mm;
  Vector<int3> triangles;
  Vector<double3> local_mm;
};

/** Build the existing placement's initial shape, without running a cloth solver or writing a mesh.
 */
bool garment_arrangement_surfaces_from_placement(bContext *C,
                                                 ReportList *reports,
                                                 Vector<GarmentArrangementSurface> &r_surfaces);

/**
 * Rigid copy ID property: the id of the piece the copy places on the body, or 0 for a half
 * piece's mirror image shown for the other side. A clone shares its original's curve, so the
 * copies are told apart by this, not by their data.
 */
constexpr char GARMENT_WORN_PIECE_PROP[] = "garment_piece";
/** Placed-piece role, the `garment_role` property of a rigid copy on the body. */
enum {
  GARMENT_PLACE_FRONT = 0,
  GARMENT_PLACE_BACK = 1,
  GARMENT_PLACE_SLEEVE = 2,
};

/** A sketch read for one piece while an operator works on a document copy. */
struct GarmentSketchHold {
  int piece_id = 0;
  Sketch *sketch = nullptr;
};

bool garment_has_document_poll(bContext *C);
int garment_id_int(const ID *id, const char *name, int fallback);
void garment_id_int_set(ID *id, const char *name, int value);
double garment_id_double(const ID *id, const char *name, double fallback);
void garment_id_double_set(ID *id, const char *name, double value);
const Sketch *garment_held_sketch(const Vector<GarmentSketchHold> &held, int piece_id);
const char *garment_piece_label(const GarmentDocument *document, int piece_id);
/**
 * Report seam sides that double back, for every seam or only #seam_id.
 * Sketches must be bound. Returns the number of such junctions, and the
 * largest distance between a junction carried across and the nearest junction
 * on the other side.
 */
int garment_report_seam_turns(const GarmentDocument *document,
                              ReportList *reports,
                              eReportType type,
                              int seam_id,
                              double &r_offset_mm);
/** The one sewn preview mesh object, or null. */
Object *garment_preview_object(Main *bmain);

/**
 * One arm in the avatar's own space, millimetres. Stored on the avatar for the
 * right arm, the +X side. The left arm is its mirror in X.
 */
struct GarmentArmAxis {
  /** Where the arm leaves the torso, on the axis. */
  double3 root = double3(0.0);
  /** The wrist, on the axis. */
  double3 tip = double3(0.0);
  double root_radius_mm = 0.0;
};

bool garment_arm_axis_get(const Object *avatar, GarmentArmAxis &r_axis);
void garment_arm_axis_put(Object *avatar, const GarmentArmAxis &axis);
GarmentArmAxis garment_arm_axis_mirror(const GarmentArmAxis &axis);

/**
 * Start positions, metres, of a sleeve rolled around #arm. The highest pattern
 * point is the cap top and sits over the arm root; pattern Y runs down the arm
 * and pattern X goes round it. The radius closes the widest row and clears
 * the arm. #drawn_face_out turns the drawn face of the pattern outward.
 */
bool garment_roll_sleeve(const GarmentArmAxis &arm,
                         bool drawn_face_out,
                         Span<double2> rest_mm,
                         MutableSpan<double3> r_position_m);

/**
 * Wrap placed flat panels, metres, round the torso of #body_m / #body_tris. Each
 * vertex keeps its height. Placed x is the distance round the body from the
 * centre line, which placement puts at x = 0; it becomes arc length round an
 * ellipse fitted to the torso section at that height plus a clearance. A
 * section grows where the panels are wider, so a front and a back of equal
 * width meet at the side. A panel in front of the body starts at the front of
 * the section, one behind it at the back. #arm, when set, keeps the arms out
 * of the sections. False leaves the positions alone.
 */
bool garment_wrap_panels(Span<double3> body_m,
                         Span<int3> body_tris,
                         const GarmentArmAxis *arm,
                         Span<IndexRange> panels,
                         MutableSpan<double3> r_position_m);

/**
 * Cloth vertices more than #depth_mm behind the nearest body face. Body faces
 * must wind outward.
 */
int garment_count_inside(Span<double3> body_m,
                         Span<int3> body_tris,
                         Span<double3> cloth_m,
                         double depth_mm);

/**
 * Move cloth vertices that are more than #depth_mm behind their nearest body
 * face to #clearance_mm in front of it. A wrapped bodice crosses the arm root,
 * where the armhole will be sewn round the arm. Returns the number moved.
 */
int garment_push_outside(Span<double3> body_m,
                         Span<int3> body_tris,
                         MutableSpan<double3> r_cloth_m,
                         double depth_mm,
                         double clearance_mm);

/** Clear vertex and sampled triangle-interior contacts in an initial placement. */
int garment_clear_initial_contacts(Span<double3> body_m,
                                   Span<int3> body_tris,
                                   const geometry::GEO_GarmentMesh &mesh,
                                   double clearance_mm,
                                   MutableSpan<double3> cloth_m);

/** Exact body/cloth triangle intersections, including edges in either direction. */
int garment_body_face_intersections(Span<double3> body_m,
                                    Span<int3> body_tris,
                                    const geometry::GEO_GarmentMesh &mesh,
                                    Span<double3> cloth_m);

/**
 * Stand the pattern board upright and put it to the left of the avatar.
 * Pieces become children of the board. Their own transform is read as board
 * coordinates: X right, Y up. Sketch coordinates and the document do not change.
 * With an avatar, the board's zones and silhouettes are laid out from it and
 * stored on the board (#GARMENT_ZONES_PROP); the zones end
 * #GARMENT_BOARD_GAP_MM left of the avatar and board Y = 0 is its lowest
 * point. Without an avatar the board keeps its place. Returns false with a
 * message when the avatar has no geometry.
 */
bool garment_workspace_layout(Main *bmain, Scene *scene, char *r_message, size_t message_len);

/**
 * The board, the avatar, and the 3D results are shown together. Only derived
 * duplicates are hidden: rigid copies once a preview exists, seam lines when
 * switched off, and the sewing pairs once the seams are closed.
 */
void garment_workspace_visibility(Main *bmain, Scene *scene);

void GARMENT_OT_avatar_set(wmOperatorType *ot);
void GARMENT_OT_avatar_build(wmOperatorType *ot);
void GARMENT_OT_workspace_layout(wmOperatorType *ot);
void GARMENT_OT_view_frame(wmOperatorType *ot);
/* garment_build.cc */
void GARMENT_OT_build_mesh(wmOperatorType *ot);
void GARMENT_OT_dynamics(wmOperatorType *ot);
void GARMENT_OT_resew(wmOperatorType *ot);
void GARMENT_OT_form_factor(wmOperatorType *ot);
void GARMENT_OT_seam_display(wmOperatorType *ot);
void GARMENT_OT_solve_stop(wmOperatorType *ot);
/* garment_board_draw.cc */
/** Scene ID property: 0 hides the board marks. Missing means shown. */
constexpr char GARMENT_BOARD_MARKS_PROP[] = "garment_board_marks";
void garment_board_draw_register();

/** A piece visible in the 3D View, its sketch read and bound to the document. */
struct GarmentBoardPiece {
  int piece_id = 0;
  /** Pattern millimetres to world: the piece object, then the sketch basis. */
  float4x4 to_world;
  Sketch *sketch = nullptr;
};
/**
 * Read and bind the sketches of the pieces visible in the 3D View of \a C.
 * Release with #garment_board_pieces_release before the document changes.
 */
void garment_board_pieces(const bContext *C, Vector<GarmentBoardPiece> &r_pieces);
void garment_board_pieces_release(GarmentDocument *document, Vector<GarmentBoardPiece> &pieces);

/* garment_board_pick.cc */
/**
 * Scene ID properties of the last edge picked on the board: piece id, entity
 * UID, and the fraction along the entity. Not part of the document.
 */
constexpr char GARMENT_PICK_PIECE_PROP[] = "garment_pick_piece";
constexpr char GARMENT_PICK_ENTITY_PROP[] = "garment_pick_entity";
constexpr char GARMENT_PICK_T_PROP[] = "garment_pick_t";
/** The edge under the cursor while #GARMENT_OT_board_pick runs, 0 when none. */
void garment_board_hover_get(int &r_piece_id, int &r_entity_uid);
/** One line for the picked edge: piece, shape, length, role, seams, notches. */
bool garment_board_pick_text(const bContext *C, char *r_text, size_t text_len);
/** Short Chinese name of a #eGarmentEntityShape and of a #eGarmentRefRole. */
const char *garment_shape_label(int shape);
const char *garment_role_label(int role);
void GARMENT_OT_board_pick(wmOperatorType *ot);
/** The cursor on \a piece's plane, in its pattern millimetres, and millimetres per pixel there. */
bool garment_board_cursor(const bContext *C,
                          const GarmentBoardPiece &piece,
                          const float2 &mval,
                          double2 &r_point_mm,
                          float &r_mm_per_px);
/**
 * Nearest drawn edge to \a mval among the bound \a pieces, by screen distance; only on
 * \a only_piece when it is not 0.
 */
bool garment_board_pick_bound(const bContext *C,
                              Span<GarmentBoardPiece> pieces,
                              const float2 &mval,
                              int only_piece,
                              GarmentBoardPick &r_pick,
                              float &r_mm_per_px);
/** Make the area's main 3D View region the context region. False outside a 3D View. */
bool garment_view_region_set(bContext *C);

/* garment_inspect_panel.cc */
/** The 检查 sub-panel under \a parent: the picked edge, open outline edges, seam issues. */
void garment_inspect_panel_register(ARegionType *art, PanelType *parent);

/** Read and bind every piece's sketch, visible or not, for an edit. */
void garment_bind_sketches(GarmentDocument *document, Vector<GarmentSketchHold> &held);
void garment_unbind_sketches(GarmentDocument *document, Vector<GarmentSketchHold> &held);
/** The piece adopted from \a object, or null. */
GarmentPiece *garment_piece_for_object(GarmentDocument *document, const Object *object);

/* garment_board_zones.cc */
/** Board object ID property: zones and silhouettes, see #BKE_garment_board_zones_pack. */
constexpr char GARMENT_ZONES_PROP[] = "garment_zones";
/** Scene ID property: 0 hides the zones and silhouettes. Missing means shown. */
constexpr char GARMENT_SHOW_ZONES_PROP[] = "garment_show_zones";
/** Short Chinese name of a body part, as the board and the panel show it. */
const char *garment_body_part_label(int part);
void garment_board_zones_store(Object *board, const GarmentBoardZones &zones);
bool garment_board_zones_get(const Object *board, GarmentBoardZones &r_zones);
/** Pattern millimetres of \a piece_object's sketch to board millimetres. */
bool garment_piece_to_board(const Object *board,
                            const Object *piece_object,
                            const Sketch *sketch,
                            float4x4 &r_to_board);
/**
 * The part of the zone that holds the centre of the piece's outline bounds on the board, or
 * #GARMENT_PART_NONE. The piece's sketch must be bound.
 */
int garment_piece_zone_part(const GarmentDocument *document,
                            int piece_id,
                            const float4x4 &to_board,
                            Span<GarmentBoardZone> zones);
void garment_zones_draw_register();
void garment_arrangement_draw_register();
void GARMENT_OT_arrangement(wmOperatorType *ot);
void GARMENT_OT_arrangement_from_placement(wmOperatorType *ot);
void GARMENT_OT_arrangement_reset(wmOperatorType *ot);
/** A worn copy placed by the arrangement tool, rather than by place-on-body. */
bool garment_arrangement_uses_point(const Object *object);
bool garment_arrangement_has_surface(const Object *worn);
/** Evaluate an imported placement in the worn object's local millimetres. */
bool garment_arrangement_surface_positions(const Object *worn,
                                           Span<double2> pattern_mm,
                                           MutableSpan<double3> r_local_mm);
/** Cylinder map in pattern millimetres, shared by the worn curve and the initial cloth mesh. */
float3 garment_arrangement_bend_position(const float3 &pattern_mm,
                                         float centre_x_mm,
                                         float width_mm,
                                         float bend);
/** Mapping parameters of the displayed pose; old files fall back to source bounds. */
bool garment_arrangement_bend_get(
    const Object *worn, Object *source, float &r_centre_x, float &r_width, float &r_bend);
void garment_arrangement_pose_get(const Object *worn,
                                  float &r_off_x,
                                  float &r_off_y,
                                  float &r_bend);
bool garment_arrangement_set_pose(bContext *C, Object *worn, float off_x, float off_y, float bend);
/**
 * Mouse delta from #start_mval to #mval, in pattern millimetres along the worn
 * piece. Falls back to 0.8 mm per pixel when the axes do not project.
 */
void garment_arrangement_screen_offset(bContext *C,
                                       Object *worn,
                                       const int start_mval[2],
                                       const int mval[2],
                                       float &r_dx,
                                       float &r_dy);
void GARMENT_OT_board_zones(wmOperatorType *ot);
void GARMENT_OT_parts_from_zones(wmOperatorType *ot);
void GARMENT_OT_piece_part_set(wmOperatorType *ot);

/* garment_sew_tool.cc, garment_seam_edit.cc */
/** What a running sew or seam edit tool shows on the board, in pattern millimetres. */
struct GarmentToolLine {
  int piece_id = 0;
  Vector<double2> points;
  float4 color = float4(1.0f);
  bool thick = true;
};
struct GarmentToolDot {
  int piece_id = 0;
  double2 point;
  float4 color = float4(1.0f);
  /** A short bar across the line instead of a dot, at #point along #across. */
  bool bar = false;
  double2 across;
};
/** A straight connector between two pieces, such as start to start of the two sides. */
struct GarmentToolLink {
  int piece_a = 0;
  double2 a;
  int piece_b = 0;
  double2 b;
  float4 color = float4(1.0f);
};
struct GarmentToolOverlay {
  Vector<GarmentToolLine> lines;
  Vector<GarmentToolDot> dots;
  Vector<GarmentToolLink> links;
  /** Drawn beside the cursor. */
  std::string text;
  bool text_warn = false;
  float2 cursor = float2(0.0f);
};
/** The running tool's overlay. Sketches must be bound. False when no tool runs. */
bool garment_tool_overlay(const GarmentDocument *document, GarmentToolOverlay &r_overlay);
bool garment_seam_edit_overlay(const GarmentDocument *document, GarmentToolOverlay &r_overlay);
bool garment_notch_tool_overlay(const GarmentDocument *document, GarmentToolOverlay &r_overlay);
void GARMENT_OT_notch_tool(wmOperatorType *ot);
/* garment_allowance_tool.cc */
bool garment_allowance_tool_overlay(const GarmentDocument *document,
                                    GarmentToolOverlay &r_overlay);
void GARMENT_OT_allowance_tool(wmOperatorType *ot);
void GARMENT_OT_allowance_set(wmOperatorType *ot);
/* garment_dart_tool.cc */
bool garment_dart_tool_overlay(const GarmentDocument *document, GarmentToolOverlay &r_overlay);
void GARMENT_OT_dart_tool(wmOperatorType *ot);
void GARMENT_OT_dart_add(wmOperatorType *ot);
/* garment_grain_tool.cc */
bool garment_grain_tool_overlay(const GarmentDocument *document, GarmentToolOverlay &r_overlay);
void GARMENT_OT_grain_tool(wmOperatorType *ot);
/** Short Chinese name of an #eGarmentCorner, as the panel shows it. */
const char *garment_corner_label(int corner);
/** Scene ID property: id of the seam selected with the seam edit tool, 0 for none. */
constexpr char GARMENT_SEAM_SELECTED_PROP[] = "garment_seam_selected";
void GARMENT_OT_sew(wmOperatorType *ot);
void GARMENT_OT_seam_edit(wmOperatorType *ot);
void GARMENT_OT_seam_resolve(wmOperatorType *ot);
void GARMENT_OT_seam_reverse(wmOperatorType *ot);
void GARMENT_OT_seam_delete(wmOperatorType *ot);
/** Esc, Enter, Ctrl+B, Ctrl+Z, and Delete inside the sewing tools. */
enum {
  GARMENT_SEW_KM_CANCEL = 1,
  GARMENT_SEW_KM_CONFIRM = 2,
  GARMENT_SEW_KM_FLIP = 3,
  GARMENT_SEW_KM_STEP_BACK = 4,
  GARMENT_SEW_KM_DELETE = 5,
};
void garment_sew_modal_keymap(wmKeyConfig *keyconf);
/* garment_draw_tool.cc */
/** The garment draw mode's own keys, apart from the sketch edit keys. */
enum {
  GARMENT_DRAW_KM_CANCEL = 1,
  GARMENT_DRAW_KM_CONFIRM = 2,
  GARMENT_DRAW_KM_STEP_BACK = 3,
  GARMENT_DRAW_KM_PEN = 4,
  GARMENT_DRAW_KM_RECTANGLE = 5,
  GARMENT_DRAW_KM_ELLIPSE = 6,
  GARMENT_DRAW_KM_SEW_SEGMENT = 7,
  GARMENT_DRAW_KM_SEW_FREE = 8,
  GARMENT_DRAW_KM_SEAM_EDIT = 9,
  GARMENT_DRAW_KM_PIECE_EDIT = 10,
  GARMENT_DRAW_KM_NOTCH = 11,
  GARMENT_DRAW_KM_ALLOWANCE = 12,
  GARMENT_DRAW_KM_DART = 13,
  GARMENT_DRAW_KM_GRAIN = 14,
};
void GARMENT_OT_board_draw(wmOperatorType *ot);
void garment_board_draw_modal_keymap(wmKeyConfig *keyconf);
void garment_draw_tool_register();
/** Give every entity a uid, as #GARMENT_OT_piece_from_sketch does. */
void garment_assign_entity_uids(Sketch *sketch, Vector<int> &r_uids, bool *r_changed);
/** Write \a sketch into \a object's curve: its splines and its stored sketch. */
bool garment_sketch_write(Object *object, const Sketch *sketch, const char **r_err);
/**
 * A flat sketch object on \a board at \a location (board millimetres) holding \a sketch, whose
 * entities must have their UIDs and whose basis is the identity. Null with \a r_err when it
 * cannot be written.
 */
Object *garment_piece_object_new(bContext *C,
                                 Object *board,
                                 const char *name,
                                 const Sketch *sketch,
                                 const double2 &location,
                                 const char **r_err);
/* garment_dxf_import_ops.cc */
void GARMENT_OT_import_dxf(wmOperatorType *ot);
/* garment_piece_edit.cc */
void GARMENT_OT_piece_edit(wmOperatorType *ot);
/** Follow edits of pieces' sketches: carry the document onto the new edges when a sketch closes.
 */
void garment_piece_edit_register();
/** Go back to the draw mode with \a tool when the piece's sketch closes; -1 for none. */
void garment_piece_edit_return(Scene *scene, int tool);
/* garment_mirror_ops.cc */
void GARMENT_OT_piece_unfold(wmOperatorType *ot);
void GARMENT_OT_piece_clone(wmOperatorType *ot);
/* garment_tee_ops.cc */
void GARMENT_OT_tee_create(wmOperatorType *ot);
void GARMENT_OT_tee_check(wmOperatorType *ot);
bool garment_tee_contract(const bContext *C, GarmentTeeSpec &r_spec, GarmentTeeRefs &r_refs);
void garment_tee_panel(const bContext *C, ui::Layout &layout);
/* garment_seam_draw.cc */
/**
 * Preview object ID properties the 3D seam overlay draws, written by
 * GARMENT_OT_build_mesh. #GARMENT_SEAM_LINES_PROP packs each seam side on the
 * cloth as [seam id, side (0 = A), vertex count, vertex indices...].
 * #GARMENT_SEWING_PAIRS_PROP packs each sewing link as [vertex, other vertex, seam id].
 */
constexpr char GARMENT_SEAM_LINES_PROP[] = "garment_seam_lines";
constexpr char GARMENT_SEWING_PAIRS_PROP[] = "garment_sewing_pairs";
/**
 * Every seam link of the solve, as doubles [vertex, target0, target1 (-1 for none), target u,
 * seam id]: the vertex is sewn to target0 + u (target1 - target0). What a seam's gap is
 * measured by, for every seam, not only the closure seam.
 */
constexpr char GARMENT_SEAM_LINKS_PROP[] = "garment_seam_links";
void garment_seam_draw_register();
void GARMENT_OT_board_marks(wmOperatorType *ot);
/* garment_edit_ops.cc */
void GARMENT_OT_seam_add(wmOperatorType *ot);
void GARMENT_OT_notch_add(wmOperatorType *ot);
void GARMENT_OT_ref_role_set(wmOperatorType *ot);

}  // namespace blender
