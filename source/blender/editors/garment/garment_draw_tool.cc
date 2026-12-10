/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Garment draw mode on the pattern board (GARMENT_OT_board_draw). One modal
 * operator with its own keys (Garment Board Modal Map), so the letters mean
 * garment tools here and sketch tools in sketch edit mode:
 *
 * - H pen: click corners, Ctrl+click curve points; Shift locks the next
 *   segment to 45 degrees; typing a number sets its length. Click the first
 *   point to close; Enter ends an open line; Backspace takes back a point.
 * - S rectangle, E ellipse: click a corner, click the opposite corner; typing
 *   sets the width, Tab the height; Shift makes it square or round.
 * - N, M, B hand over to segment sewing, free sewing, and seam editing; K to the notch
 *   tool, F to the seam allowance tool, D to the dart tool, W to the grain tool. A, G, Z, C, V
 *   and X stay free for later piece tools (move piece, internal line, edit pattern).
 *
 * A closed shape in empty board space becomes a new piece: a sketch object on
 * the board whose edges are the piece's outline, with the body part of the zone
 * it is drawn in. A shape inside a piece is added to that piece's sketch: an
 * open line as an internal line, a closed shape as an internal shape or a hole.
 * A shape across a piece's edge is refused. Each shape is one undo step.
 * This file does not call Python.
 */

#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "DNA_curve_types.h"
#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_sketch_types.h"
#include "DNA_space_types.h"
#include "DNA_userdef_types.h"
#include "DNA_view3d_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_garment.hh"
#include "BKE_garment_draw.hh"
#include "BKE_garment_sew.hh"
#include "BKE_garment_zones.hh"
#include "BKE_idprop.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"
#include "BKE_sketch.hh"
#include "BKE_unit.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "ED_numinput.hh"
#include "ED_object.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_undo.hh"
#include "ED_view3d.hh"

#include "GPU_immediate.hh"
#include "GPU_state.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_interface.hh"

#include "WM_api.hh"
#include "WM_keymap.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

enum { DRAW_PEN = 0, DRAW_RECTANGLE = 1, DRAW_ELLIPSE = 2 };

/** What the last finished shape became, for the panel and tests. */
enum {
  DRAW_RESULT_REFUSED = -1,
  DRAW_RESULT_NONE = 0,
  DRAW_RESULT_PIECE = 1,
  DRAW_RESULT_INTERNAL = 2,
};

/** The pen closes the stroke when the cursor is this close to its first point. */
constexpr float DRAW_CLOSE_PX = 10.0f;
/** Samples per entity of the drawn curve. */
constexpr int DRAW_SAMPLES = 24;
constexpr int DRAW_ARC_RESOLUTION = 24;
/** Grain of a drawn piece: warp along board Y. */
constexpr double DRAW_GRAIN_DEG = 90.0;
/** Marks on the stroke's points, in pixels. */
constexpr float DRAW_MARK_PX = 4.0f;
/** In front of the pieces, which sit at board z = 0. */
constexpr float DRAW_LIFT_MM = 1.2f;
static const float4 DRAW_LINE_COLOR(1.0f, 1.0f, 1.0f, 0.95f);
static const float4 DRAW_POLYGON_COLOR(1.0f, 1.0f, 1.0f, 0.35f);
static const float4 DRAW_CORNER_COLOR(0.15f, 0.75f, 1.0f, 1.0f);
static const float4 DRAW_CURVE_COLOR(1.0f, 0.55f, 0.85f, 1.0f);
static const float4 DRAW_SNAP_COLOR(1.0f, 0.85f, 0.2f, 1.0f);
/** The board's frame while the mode runs. */
static const float4 DRAW_FRAME_COLOR(0.15f, 0.55f, 1.0f, 0.9f);

struct DrawTool {
  bool active = false;
  int tool = DRAW_PEN;
  /** Role of a closed shape drawn inside a piece. */
  int inner_role = GARMENT_REF_INTERNAL;
  /** The pen's points, in board millimetres. */
  Vector<GarmentDrawPoint> stroke;
  /** Rectangle and ellipse: the first corner is placed. */
  bool box_started = false;
  double2 box_anchor = double2(0.0);
  bool cursor_valid = false;
  /** Board millimetres under the cursor, and where a click puts the next point. */
  double2 cursor = double2(0.0);
  double2 next = double2(0.0);
  /** Ctrl: the next point is a curve point. Shift: lock the angle, or make it square. */
  bool curve = false;
  bool lock = false;
  /** The cursor is on the pen's first point, so a click closes the stroke. */
  bool close_snap = false;
  float mm_per_px = 1.0f;
  NumInput num;
  bool typing = false;
  int pieces_made = 0;
  int internals_made = 0;
  int last_result = DRAW_RESULT_NONE;
  float2 mval = float2(0.0f);
};

static DrawTool pen;

static const char *draw_tool_label(const int tool)
{
  switch (tool) {
    case DRAW_RECTANGLE:
      return "矩形";
    case DRAW_ELLIPSE:
      return "椭圆";
    default:
      return "笔";
  }
}

static Object *draw_board(const bContext *C)
{
  const Scene *scene = CTX_data_scene(C);
  return (scene != nullptr && scene->garment != nullptr) ? scene->garment->board_object : nullptr;
}

static void draw_num_reset()
{
  initNumInput(&pen.num);
  pen.num.idx_max = pen.tool == DRAW_PEN ? 0 : 1;
  pen.num.unit_sys = USER_UNIT_NONE;
  pen.num.unit_type[0] = B_UNIT_NONE;
  pen.num.unit_type[1] = B_UNIT_NONE;
  pen.typing = false;
}

static void draw_clear()
{
  pen.stroke.clear();
  pen.box_started = false;
  pen.close_snap = false;
  draw_num_reset();
}

/** Whether typed numbers go to the tool now. */
static bool draw_takes_numbers()
{
  return pen.tool == DRAW_PEN ? !pen.stroke.is_empty() : pen.box_started;
}

/* -------------------------------------------------------------------- */
/** \name Shapes
 * \{ */

/** The shape a click or Enter would finish now, in board millimetres. */
static Vector<GarmentDrawPoint> draw_shape(const bool with_next, bool &r_closed)
{
  r_closed = false;
  if (pen.tool == DRAW_PEN) {
    Vector<GarmentDrawPoint> shape = pen.stroke;
    if (pen.close_snap) {
      r_closed = true;
    }
    else if (with_next && pen.cursor_valid && !pen.stroke.is_empty()) {
      shape.append({pen.next, pen.curve});
    }
    return shape;
  }
  if (!pen.box_started) {
    return {};
  }
  r_closed = true;
  if (pen.tool == DRAW_RECTANGLE) {
    return BKE_garment_draw_rectangle(pen.box_anchor, pen.next);
  }
  return BKE_garment_draw_ellipse(0.5 * (pen.box_anchor + pen.next),
                                  0.5 * (pen.next - pen.box_anchor));
}

/** The drawn curve of \a shape, sampled, in the shape's own millimetres. */
static Vector<double2> draw_sample(const Span<GarmentDrawPoint> shape, const bool closed)
{
  Vector<double2> samples;
  std::string text;
  if (!BKE_garment_draw_definition(shape, closed, double2(0.0), text)) {
    for (const GarmentDrawPoint &point : shape) {
      samples.append(point.co);
    }
    return samples;
  }
  Sketch *sketch = BKE_sketch_new();
  const char *err = nullptr;
  if (BKE_sketch_parse(sketch, text.c_str(), DRAW_ARC_RESOLUTION, &err)) {
    for (int i = 0; i < sketch->entities_num; i++) {
      sketch->entities[i].uid = i + 1;
    }
    for (int i = 0; i < sketch->entities_num; i++) {
      for (int k = (samples.is_empty() ? 0 : 1); k <= DRAW_SAMPLES; k++) {
        double2 p;
        if (BKE_garment_net_point(sketch, i + 1, double(k) / DRAW_SAMPLES, &p.x, &p.y)) {
          samples.append(p);
        }
      }
    }
  }
  BKE_sketch_free(sketch);
  return samples;
}

/** Where the cursor is on the board, and where the next point goes. */
static void draw_hover(const bContext *C)
{
  pen.cursor_valid = false;
  pen.close_snap = false;
  const Object *board = draw_board(C);
  if (board == nullptr) {
    return;
  }
  GarmentBoardPiece frame;
  frame.to_world = board->object_to_world();
  float mm_per_px = 0.0f;
  if (!garment_board_cursor(C, frame, pen.mval, pen.cursor, mm_per_px)) {
    return;
  }
  pen.cursor_valid = true;
  pen.mm_per_px = mm_per_px;
  pen.typing = draw_takes_numbers() && hasNumInput(&pen.num);

  if (pen.tool == DRAW_PEN) {
    if (pen.stroke.is_empty()) {
      pen.next = pen.cursor;
      return;
    }
    const double2 prev = pen.stroke.last().co;
    float typed[2] = {float(math::distance(prev, pen.cursor)), 0.0f};
    if (pen.typing) {
      applyNumInput(&pen.num, typed);
    }
    pen.next = BKE_garment_draw_next(
        prev, pen.cursor, pen.lock, pen.typing ? std::abs(double(typed[0])) : 0.0);
    if (!pen.typing && pen.stroke.size() >= 3 &&
        math::distance(pen.cursor, pen.stroke.first().co) < DRAW_CLOSE_PX * mm_per_px)
    {
      pen.close_snap = true;
      pen.next = pen.stroke.first().co;
    }
    return;
  }
  if (!pen.box_started) {
    pen.next = pen.cursor;
    return;
  }
  double2 size = pen.cursor - pen.box_anchor;
  const double2 sign(size.x < 0.0 ? -1.0 : 1.0, size.y < 0.0 ? -1.0 : 1.0);
  size = math::abs(size);
  if (pen.lock) {
    size = double2(std::max(size.x, size.y));
  }
  float typed[2] = {float(size.x), float(size.y)};
  if (pen.typing) {
    applyNumInput(&pen.num, typed);
    size = double2(std::abs(typed[0]), std::abs(typed[1]));
  }
  pen.next = pen.box_anchor + sign * size;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Making pieces
 * \{ */

static const char *draw_part_name(const int part)
{
  switch (part) {
    case GARMENT_PART_BACK:
      return "Back";
    case GARMENT_PART_SLEEVE_RIGHT:
      return "SleeveR";
    case GARMENT_PART_FRONT:
      return "Front";
    case GARMENT_PART_SLEEVE_LEFT:
      return "SleeveL";
    case GARMENT_PART_COLLAR:
      return "Collar";
    case GARMENT_PART_CUFF_RIGHT:
      return "CuffR";
    case GARMENT_PART_CUFF_LEFT:
      return "CuffL";
    default:
      return "Piece";
  }
}

/** Write \a sketch into \a object's curve: its splines and its stored sketch. */
bool garment_sketch_write(Object *object, const Sketch *sketch, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(object->data);
  ListBaseT<Nurb> built = {nullptr, nullptr};
  if (BKE_sketch_append_nurbs(sketch, &built, cu->resolu, r_err) < 1) {
    BKE_nurbList_free(&built);
    return false;
  }
  BKE_nurbList_free(&cu->nurb);
  BLI_movelisttolist(&cu->nurb, &built);
  cu->actnu = 0;
  if (!BKE_sketch_write_id(&cu->id, sketch)) {
    *r_err = "Could not store the sketch";
    return false;
  }
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&object->id, ID_RECALC_GEOMETRY);
  return true;
}

Object *garment_piece_object_new(bContext *C,
                                 Object *board,
                                 const char *name,
                                 const Sketch *sketch,
                                 const double2 &location,
                                 const char **r_err)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  const float zero[3] = {0.0f, 0.0f, 0.0f};
  Object *object = ed::object::add_type(C, OB_CURVES_LEGACY, name, zero, zero, false, 0);
  Curve *cu = id_cast<Curve *>(object->data);
  /* A flat filled panel, as the board shows pieces. */
  cu->flag &= ~CU_3D;
  cu->flag |= CU_FRONT | CU_BACK;
  object->parent = board;
  object->partype = PAROBJECT;
  unit_m4(object->parentinv);
  object->loc[0] = float(location.x);
  object->loc[1] = float(location.y);
  object->loc[2] = 0.0f;
  zero_v3(object->rot);
  if (!garment_sketch_write(object, sketch, r_err)) {
    ed::object::base_free_and_unlink(bmain, scene, object);
    return nullptr;
  }
  return object;
}

/**
 * A new piece from a closed shape: a sketch object on the board at the shape's lower left,
 * its edges the piece's outline, and \a part its body part. One garment transaction.
 */
static bool draw_new_piece(bContext *C,
                           Object *board,
                           const Span<GarmentDrawPoint> shape,
                           const double2 &origin,
                           const int part,
                           char *r_message,
                           const size_t message_len)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  std::string text;
  if (!BKE_garment_draw_definition(shape, true, origin, text)) {
    BLI_strncpy(r_message, "The shape is too small", message_len);
    return false;
  }
  const char *err = nullptr;
  Sketch *sketch = BKE_sketch_new();
  if (!BKE_sketch_parse(sketch, text.c_str(), DRAW_ARC_RESOLUTION, &err) ||
      !BKE_sketch_solve(sketch, nullptr, &err))
  {
    BLI_strncpy(r_message, err != nullptr ? err : "Could not build the sketch", message_len);
    BKE_sketch_free(sketch);
    return false;
  }
  Vector<int> uids;
  bool changed = false;
  garment_assign_entity_uids(sketch, uids, &changed);
  unit_m4(sketch->basis);
  Object *object = garment_piece_object_new(C, board, draw_part_name(part), sketch, origin, &err);
  BKE_sketch_free(sketch);
  if (object == nullptr) {
    BLI_strncpy(r_message, err != nullptr ? err : "Could not write the curve", message_len);
    return false;
  }

  GarmentDocument *document = scene->garment;
  GarmentTransaction transaction;
  bool ok = BKE_garment_transaction_begin(document, &transaction);
  if (ok) {
    GarmentPiece *piece = BKE_garment_piece_add(
        transaction.candidate, object, object->id.name + 2);
    ok = piece != nullptr;
    if (ok) {
      piece->body_part = part;
      /* Warp along board Y, up the body, as the drafted pieces have it. */
      piece->grain_angle_deg = DRAW_GRAIN_DEG;
      for (const int uid : uids) {
        if (uid > 0 && BKE_garment_geometry_ref_add_role(transaction.candidate,
                                                         piece,
                                                         object,
                                                         uid,
                                                         0.0,
                                                         1.0,
                                                         GARMENT_CURVE_DIRECTION_FORWARD,
                                                         GARMENT_REF_OUTER) == nullptr)
        {
          ok = false;
        }
      }
    }
    if (!ok) {
      BKE_garment_transaction_cancel(&transaction);
      BLI_strncpy(r_message, "Could not add the piece", message_len);
    }
    else if (BKE_garment_transaction_commit(&transaction, r_message, message_len) !=
             GARMENT_TXN_OK)
    {
      ok = false;
    }
  }
  else {
    BLI_strncpy(r_message, "Garment document failed precheck", message_len);
  }
  if (!ok) {
    ed::object::base_free_and_unlink(bmain, scene, object);
    return false;
  }
  DEG_id_tag_update(&object->id, ID_RECALC_TRANSFORM);
  DEG_relations_tag_update(bmain);
  return true;
}

/**
 * Add a shape drawn inside piece \a piece_id to its sketch, in the piece's own millimetres,
 * and reference the new edges with \a role. One garment transaction; on failure the sketch is
 * put back.
 */
static bool draw_into_piece(const Scene *scene,
                            const int piece_id,
                            const Span<GarmentDrawPoint> shape,
                            const bool closed,
                            const int role,
                            char *r_message,
                            const size_t message_len)
{
  GarmentDocument *document = scene->garment;
  Object *object = nullptr;
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      object = piece.sketch_object;
    }
  }
  if (object == nullptr || object->data == nullptr) {
    BLI_strncpy(r_message, "The piece has no sketch", message_len);
    return false;
  }
  ID *data = static_cast<ID *>(object->data);
  std::string text;
  if (!BKE_garment_draw_definition(shape, closed, double2(0.0), text)) {
    BLI_strncpy(r_message, "The shape is too small", message_len);
    return false;
  }
  const char *err = nullptr;
  Sketch *sketch = BKE_sketch_read_id(data, &err);
  Sketch *original = BKE_sketch_read_id(data, &err);
  Sketch *drawn = BKE_sketch_new();
  Vector<int> added;
  bool ok = sketch != nullptr && original != nullptr &&
            BKE_sketch_parse(drawn, text.c_str(), DRAW_ARC_RESOLUTION, &err) &&
            BKE_garment_sketch_append(sketch, drawn, added) &&
            garment_sketch_write(object, sketch, &err);
  if (!ok) {
    BLI_strncpy(r_message, err != nullptr ? err : "Could not add to the sketch", message_len);
  }
  else {
    GarmentTransaction transaction;
    ok = BKE_garment_transaction_begin(document, &transaction);
    GarmentPiece *piece = nullptr;
    if (ok) {
      for (GarmentPiece &candidate : transaction.candidate->pieces) {
        if (candidate.id == piece_id) {
          piece = &candidate;
        }
      }
      for (const int index : added) {
        ok = ok && piece != nullptr &&
             BKE_garment_geometry_ref_add_role(transaction.candidate,
                                               piece,
                                               object,
                                               sketch->entities[index].uid,
                                               0.0,
                                               1.0,
                                               GARMENT_CURVE_DIRECTION_FORWARD,
                                               role) != nullptr;
      }
      if (!ok) {
        BKE_garment_transaction_cancel(&transaction);
        BLI_strncpy(r_message, "Could not reference the new edges", message_len);
      }
      else if (BKE_garment_transaction_commit(&transaction, r_message, message_len) !=
               GARMENT_TXN_OK)
      {
        ok = false;
      }
    }
    else {
      BLI_strncpy(r_message, "Garment document failed precheck", message_len);
    }
    if (!ok) {
      garment_sketch_write(object, original, &err);
    }
  }
  BKE_sketch_free(drawn);
  BKE_sketch_free(sketch);
  BKE_sketch_free(original);
  return ok;
}

/**
 * Finish \a shape: a new piece in empty space, an internal line or shape inside a piece, or a
 * refusal across a piece's edge.
 */
static void draw_finish(bContext *C, wmOperator *op, const bool closed)
{
  Scene *scene = CTX_data_scene(C);
  Object *board = draw_board(C);
  bool shape_closed = false;
  const Vector<GarmentDrawPoint> shape = draw_shape(false, shape_closed);
  const Vector<double2> samples = draw_sample(shape, closed);
  if (board == nullptr || samples.size() < 2) {
    return;
  }
  const float4x4 board_to_world = board->object_to_world();

  /* Which piece holds the shape: all of it inside one piece, none of it, or some. */
  GarmentDocument *document = scene->garment;
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  int target = 0;
  float4x4 board_to_piece = float4x4::identity();
  bool across = false;
  for (const GarmentBoardPiece &piece : pieces) {
    GarmentOutline outline;
    if (!BKE_garment_outline(document, piece.piece_id, outline)) {
      continue;
    }
    const float4x4 to_piece = math::invert(piece.to_world) * board_to_world;
    int inside = 0;
    for (const double2 &p : samples) {
      const float3 q = math::transform_point(to_piece, float3(float(p.x), float(p.y), 0.0f));
      inside += BKE_garment_outline_contains(outline, double2(q.x, q.y)) ? 1 : 0;
    }
    if (inside == samples.size() && target == 0) {
      target = piece.piece_id;
      board_to_piece = to_piece;
    }
    else if (inside > 0) {
      across = true;
    }
  }
  garment_board_pieces_release(document, pieces);

  char message[256] = {};
  bool ok = false;
  const char *undo_name = nullptr;
  int result = DRAW_RESULT_REFUSED;
  if (across) {
    SNPRINTF(message, "%s", IFACE_("形状跨过裁片的边，没有画上"));
  }
  else if (target != 0) {
    Vector<GarmentDrawPoint> local = shape;
    for (GarmentDrawPoint &point : local) {
      const float3 q = math::transform_point(board_to_piece,
                                             float3(float(point.co.x), float(point.co.y), 0.0f));
      point.co = double2(q.x, q.y);
    }
    const int role = closed ? pen.inner_role : GARMENT_REF_INTERNAL;
    ok = draw_into_piece(scene, target, local, closed, role, message, sizeof(message));
    undo_name = closed ? "Draw Internal Shape" : "Draw Internal Line";
    result = DRAW_RESULT_INTERNAL;
    if (ok) {
      pen.internals_made++;
    }
  }
  else if (!closed) {
    SNPRINTF(message, "%s", IFACE_("开放线只能画在裁片里；空白处要闭合成片"));
  }
  else {
    double2 lo(DBL_MAX);
    double2 hi(-DBL_MAX);
    for (const double2 &p : samples) {
      lo = math::min(lo, p);
      hi = math::max(hi, p);
    }
    GarmentBoardZones zones;
    const int part = garment_board_zones_get(board, zones) ?
                         BKE_garment_zone_part(zones.zones, float2(0.5 * (lo + hi))) :
                         int(GARMENT_PART_NONE);
    ok = draw_new_piece(C, board, shape, lo, part, message, sizeof(message));
    undo_name = "Draw Piece";
    result = DRAW_RESULT_PIECE;
    if (ok) {
      pen.pieces_made++;
    }
  }
  if (ok) {
    pen.last_result = result;
    ED_undo_push(C, undo_name);
    WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
  }
  else {
    pen.last_result = DRAW_RESULT_REFUSED;
    BKE_report(op->reports, RPT_WARNING, message);
  }
  draw_clear();
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Overlay
 * \{ */

static float3 draw_world(const float4x4 &to_world, const double2 &p)
{
  return math::transform_point(to_world, float3(float(p.x), float(p.y), DRAW_LIFT_MM));
}

static void draw_lines(const Span<float3> points, const Span<float4> colors, const float width_px)
{
  if (points.is_empty()) {
    return;
  }
  float viewport[4];
  GPU_viewport_size_get_f(viewport);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  const uint col = GPU_vertformat_attr_add(format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_FLAT_COLOR);
  immUniform2fv("viewportSize", &viewport[2]);
  immUniform1f("lineWidth", width_px * UI_SCALE_FAC);
  immBegin(GPU_PRIM_LINES, uint(points.size()));
  for (const int i : points.index_range()) {
    immAttr4fv(col, colors[i]);
    immVertex3fv(pos, points[i]);
  }
  immEnd();
  immUnbindProgram();
}

struct DrawLines {
  Vector<float3> points;
  Vector<float4> colors;

  void add(const float3 &a, const float3 &b, const float4 &color)
  {
    points.append(a);
    points.append(b);
    colors.append(color);
    colors.append(color);
  }

  void strip(const float4x4 &to_world, const Span<double2> strip, const float4 &color)
  {
    for (int i = 1; i < strip.size(); i++) {
      add(draw_world(to_world, strip[i - 1]), draw_world(to_world, strip[i]), color);
    }
  }

  /** A square for a corner, a diamond for a curve point, \a r millimetres across. */
  void mark(const float4x4 &to_world,
            const double2 &p,
            const double r,
            const bool curve,
            const float4 &color)
  {
    double2 corners[5];
    if (curve) {
      corners[0] = p + double2(r, 0.0);
      corners[1] = p + double2(0.0, r);
      corners[2] = p + double2(-r, 0.0);
      corners[3] = p + double2(0.0, -r);
    }
    else {
      corners[0] = p + double2(r, r);
      corners[1] = p + double2(-r, r);
      corners[2] = p + double2(-r, -r);
      corners[3] = p + double2(r, -r);
    }
    corners[4] = corners[0];
    strip(to_world, Span<double2>(corners, 5), color);
  }
};

static void draw_tool_view(const bContext *C, ARegion * /*region*/, void * /*arg*/)
{
  if (!pen.active) {
    return;
  }
  const Object *board = draw_board(C);
  if (board == nullptr) {
    return;
  }
  const float4x4 to_world = board->object_to_world();
  DrawLines frame;
  GarmentBoardZones zones;
  if (garment_board_zones_get(board, zones)) {
    /* The whole board, collar and cuff bands included, in the mode's colour. */
    const double2 lo(0.0, -GARMENT_ZONE_BAND_MM);
    const double2 hi(zones.width, zones.height + GARMENT_ZONE_BAND_MM);
    const double2 corners[5] = {lo, double2(hi.x, lo.y), hi, double2(lo.x, hi.y), lo};
    frame.strip(to_world, Span<double2>(corners, 5), DRAW_FRAME_COLOR);
  }
  DrawLines curve;
  DrawLines thin;
  bool closed = false;
  const Vector<GarmentDrawPoint> shape = draw_shape(true, closed);
  if (shape.size() >= 2) {
    curve.strip(to_world, draw_sample(shape, closed), DRAW_LINE_COLOR);
  }
  const double r = DRAW_MARK_PX * pen.mm_per_px;
  if (pen.tool == DRAW_PEN) {
    for (const int i : pen.stroke.index_range()) {
      const GarmentDrawPoint &point = pen.stroke[i];
      const bool hot = i == 0 && pen.close_snap;
      thin.mark(to_world,
                point.co,
                hot ? 2.0 * r : r,
                point.curve,
                hot ? DRAW_SNAP_COLOR : (point.curve ? DRAW_CURVE_COLOR : DRAW_CORNER_COLOR));
      if (i > 0) {
        thin.add(draw_world(to_world, pen.stroke[i - 1].co),
                 draw_world(to_world, point.co),
                 DRAW_POLYGON_COLOR);
      }
    }
  }
  else if (pen.box_started) {
    thin.mark(to_world, pen.box_anchor, r, false, DRAW_CORNER_COLOR);
  }
  if (pen.cursor_valid && !pen.close_snap) {
    thin.mark(to_world, pen.next, r, pen.curve && pen.tool == DRAW_PEN, DRAW_SNAP_COLOR);
  }
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_NONE);
  draw_lines(frame.points, frame.colors, 2.0f);
  draw_lines(curve.points, curve.colors, 3.0f);
  draw_lines(thin.points, thin.colors, 1.5f);
  GPU_blend(GPU_BLEND_NONE);
}

/** The mode's name at the top of the view, and the length or size by the cursor. */
static void draw_tool_pixel(const bContext * /*C*/, ARegion *region, void * /*arg*/)
{
  if (!pen.active || region == nullptr) {
    return;
  }
  const int font = BLF_default();
  BLF_enable(font, BLF_SHADOW);
  const float shadow[4] = {0.0f, 0.0f, 0.0f, 0.9f};
  BLF_shadow(font, FontShadowType::Outline, shadow);
  GPU_blend(GPU_BLEND_ALPHA);

  char header[96];
  SNPRINTF(header, "%s · %s", IFACE_("服装绘制"), IFACE_(draw_tool_label(pen.tool)));
  BLF_size(font, 16.0f * UI_SCALE_FAC);
  BLF_color4f(
      font, DRAW_FRAME_COLOR.x, DRAW_FRAME_COLOR.y, DRAW_FRAME_COLOR.z, DRAW_FRAME_COLOR.w);
  const float w = BLF_width(font, header, strlen(header));
  /* Below the header and tool settings, which overlap the region. */
  BLF_position(font, 0.5f * (region->winx - w), region->winy - 72.0f * UI_SCALE_FAC, 0.0f);
  BLF_draw(font, header, strlen(header));

  char text[128] = {};
  if (pen.cursor_valid) {
    char typed[NUM_STR_REP_LEN * 2] = {};
    if (pen.typing) {
      UnitSettings unit = {};
      outputNumInput(&pen.num, typed, unit);
    }
    if (pen.tool == DRAW_PEN && !pen.stroke.is_empty()) {
      const double length = math::distance(pen.stroke.last().co, pen.next);
      SNPRINTF(text, "%s %.1f mm %s", IFACE_("长"), length, typed);
    }
    else if (pen.tool != DRAW_PEN && pen.box_started) {
      const double2 size = math::abs(pen.next - pen.box_anchor);
      SNPRINTF(text, "%.1f × %.1f mm %s", size.x, size.y, typed);
    }
  }
  if (text[0] != '\0') {
    BLF_size(font, 13.0f * UI_SCALE_FAC);
    BLF_color4f(font, 1.0f, 1.0f, 1.0f, 1.0f);
    BLF_position(font, pen.mval.x + 18.0f * UI_SCALE_FAC, pen.mval.y - 22.0f * UI_SCALE_FAC, 0.0f);
    BLF_draw(font, text, strlen(text));
  }
  GPU_blend(GPU_BLEND_NONE);
  BLF_disable(font, BLF_SHADOW);
}

void garment_draw_tool_register()
{
  SpaceType *st = BKE_spacetype_from_id(SPACE_VIEW3D);
  ARegionType *art = st ? BKE_regiontype_from_id(st, RGN_TYPE_WINDOW) : nullptr;
  if (art != nullptr) {
    ED_region_draw_cb_activate(art, draw_tool_view, nullptr, REGION_DRAW_POST_VIEW);
    ED_region_draw_cb_activate(art, draw_tool_pixel, nullptr, REGION_DRAW_POST_PIXEL);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operator
 *
 * The window manager's ID properties hold the tool's state for GUI tests:
 * `garment_draw_state` is [running, tool, pen points, box started, typing, closing, pieces made,
 * internal shapes made, last result]; `garment_draw_next` is [next x, next y, cursor x,
 * cursor y] in board millimetres.
 * \{ */

static void draw_publish(bContext *C)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  const int state[9] = {pen.active ? 1 : 0,
                        pen.tool,
                        int(pen.stroke.size()),
                        pen.box_started ? 1 : 0,
                        pen.typing ? 1 : 0,
                        pen.close_snap ? 1 : 0,
                        pen.pieces_made,
                        pen.internals_made,
                        pen.last_result};
  const double next[4] = {pen.next.x, pen.next.y, pen.cursor.x, pen.cursor.y};
  IDProperty *group = IDP_EnsureProperties(&wm->id);
  IDP_ReplaceInGroup(group,
                     bke::idprop::create("garment_draw_state", Span<int>(state, 9)).release());
  IDP_ReplaceInGroup(group,
                     bke::idprop::create("garment_draw_next", Span<double>(next, 4)).release());
}

static void draw_status(bContext *C)
{
  const char *text = nullptr;
  if (pen.tool == DRAW_PEN) {
    text = IFACE_(
        "服装绘制 · 笔：单击放角点 · Ctrl+单击放曲线点 · Shift 锁 45° · 输入数字定长 · "
        "单击起点闭合 · 回车结束开放线 · Backspace 撤点 · H/S/E 换工具 · Tab 编辑光标下的裁片 · K "
        "刀口 · F 缝份 · D 省 · W 布纹 · "
        "N/M/B 缝合 · Esc 退出");
  }
  else {
    text = IFACE_(
        "服装绘制 · 矩形/椭圆：单击一角，再单击对角 · 输入宽，Tab 输入高 · Shift 正方/正圆 · "
        "H/S/E 换工具 · Tab 编辑光标下的裁片 · K 刀口 · F 缝份 · D 省 · W 布纹 · N/M/B 缝合 · Esc "
        "退出");
  }
  ED_workspace_status_text(C, text);
}

static void draw_redraw(bContext *C)
{
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static void draw_end(bContext *C)
{
  pen.active = false;
  draw_clear();
  ED_workspace_status_text(C, nullptr);
  draw_publish(C);
  draw_redraw(C);
}

static bool garment_board_draw_poll(bContext *C)
{
  if (!garment_has_document_poll(C)) {
    return false;
  }
  if (CTX_data_edit_object(C) != nullptr) {
    CTX_wm_operator_poll_msg_set(C, "Leave edit mode to draw on the pattern board");
    return false;
  }
  return true;
}

static wmOperatorStatus garment_board_draw_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent *event)
{
  if (!garment_view_region_set(C) || CTX_wm_region_view3d(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Draw on the pattern board in a 3D View");
    return OPERATOR_CANCELLED;
  }
  Scene *scene = CTX_data_scene(C);
  if (scene->garment->board_object == nullptr) {
    char message[160];
    garment_workspace_layout(CTX_data_main(C), scene, message, sizeof(message));
  }
  if (scene->garment->board_object == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "The garment has no pattern board");
    return OPERATOR_CANCELLED;
  }
  pen = DrawTool();
  pen.active = true;
  pen.tool = RNA_enum_get(op->ptr, "tool");
  pen.inner_role = RNA_enum_get(op->ptr, "inner_role");
  draw_num_reset();
  if (ARegion *region = CTX_wm_region(C)) {
    pen.mval = float2(event->xy[0] - region->winrct.xmin, event->xy[1] - region->winrct.ymin);
  }
  draw_hover(C);
  WM_event_add_modal_handler(C, op);
  draw_status(C);
  draw_publish(C);
  draw_redraw(C);
  return OPERATOR_RUNNING_MODAL;
}

/** Start another garment tool in place of this one. */
static void draw_hand_over(bContext *C, const char *idname, const int sew_mode)
{
  wmOperatorType *ot = WM_operatortype_find(idname, true);
  if (ot == nullptr) {
    return;
  }
  PointerRNA ptr = WM_operator_properties_create_ptr(ot);
  if (sew_mode >= 0) {
    RNA_enum_set(&ptr, "mode", sew_mode);
  }
  WM_operator_name_call_ptr(C, ot, wm::OpCallContext::InvokeDefault, &ptr, nullptr);
  WM_operator_properties_free(&ptr);
}

/** The piece whose outline holds the cursor, or 0. */
static int draw_piece_under_cursor(const bContext *C)
{
  const Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  int found = 0;
  for (const GarmentBoardPiece &piece : pieces) {
    GarmentOutline outline;
    double2 cursor;
    float mm_per_px = 0.0f;
    if (found == 0 && garment_board_cursor(C, piece, pen.mval, cursor, mm_per_px) &&
        BKE_garment_outline(document, piece.piece_id, outline) &&
        BKE_garment_outline_contains(outline, cursor))
    {
      found = piece.piece_id;
    }
  }
  garment_board_pieces_release(document, pieces);
  return found;
}

static void draw_click(bContext *C, wmOperator *op)
{
  if (!pen.cursor_valid) {
    return;
  }
  if (pen.tool == DRAW_PEN) {
    if (pen.close_snap) {
      draw_finish(C, op, true);
      return;
    }
    pen.stroke.append({pen.next, pen.curve});
    draw_num_reset();
    return;
  }
  if (!pen.box_started) {
    pen.box_started = true;
    pen.box_anchor = pen.cursor;
    draw_num_reset();
    return;
  }
  draw_finish(C, op, true);
}

static wmOperatorStatus garment_board_draw_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    draw_end(C);
    return OPERATOR_CANCELLED;
  }
  /* Keys do not move the cursor: a key event's position is whatever sent it. */
  if (ISMOUSE(event->type) || ISMOUSE_BUTTON(event->type)) {
    pen.mval = float2(event->mval[0], event->mval[1]);
  }
  const bool modifiers_changed = pen.lock != ((event->modifier & KM_SHIFT) != 0) ||
                                 pen.curve != ((event->modifier & KM_CTRL) != 0);
  pen.lock = (event->modifier & KM_SHIFT) != 0;
  pen.curve = (event->modifier & KM_CTRL) != 0;
  wmOperatorStatus status = OPERATOR_RUNNING_MODAL;
  bool ended = false;
  const char *hand_over = nullptr;
  int edit_piece = 0;
  int sew_mode = -1;

  if (event->type != EVT_MODAL_MAP && event->val == KM_PRESS && draw_takes_numbers() &&
      handleNumInput(C, &pen.num, event))
  {
    draw_hover(C);
  }
  else if (event->type == EVT_MODAL_MAP) {
    switch (event->val) {
      case GARMENT_DRAW_KM_CANCEL:
        if (pen.typing) {
          draw_num_reset();
        }
        else if (!pen.stroke.is_empty() || pen.box_started) {
          draw_clear();
        }
        else {
          ended = true;
        }
        break;
      case GARMENT_DRAW_KM_CONFIRM:
        if (pen.tool == DRAW_PEN) {
          if (pen.typing) {
            draw_click(C, op);
          }
          else if (pen.stroke.size() >= 2) {
            draw_finish(C, op, false);
          }
        }
        else if (pen.box_started) {
          draw_finish(C, op, true);
        }
        break;
      case GARMENT_DRAW_KM_STEP_BACK:
        if (pen.typing) {
          draw_num_reset();
        }
        else if (!pen.stroke.is_empty()) {
          pen.stroke.remove_last();
        }
        else {
          pen.box_started = false;
        }
        break;
      case GARMENT_DRAW_KM_PEN:
      case GARMENT_DRAW_KM_RECTANGLE:
      case GARMENT_DRAW_KM_ELLIPSE:
        pen.tool = event->val == GARMENT_DRAW_KM_PEN       ? DRAW_PEN :
                   event->val == GARMENT_DRAW_KM_RECTANGLE ? DRAW_RECTANGLE :
                                                             DRAW_ELLIPSE;
        draw_clear();
        break;
      case GARMENT_DRAW_KM_SEW_SEGMENT:
        hand_over = "GARMENT_OT_sew";
        sew_mode = 0;
        break;
      case GARMENT_DRAW_KM_SEW_FREE:
        hand_over = "GARMENT_OT_sew";
        sew_mode = 1;
        break;
      case GARMENT_DRAW_KM_SEAM_EDIT:
        hand_over = "GARMENT_OT_seam_edit";
        break;
      case GARMENT_DRAW_KM_NOTCH:
        hand_over = "GARMENT_OT_notch_tool";
        break;
      case GARMENT_DRAW_KM_ALLOWANCE:
        hand_over = "GARMENT_OT_allowance_tool";
        break;
      case GARMENT_DRAW_KM_DART:
        hand_over = "GARMENT_OT_dart_tool";
        break;
      case GARMENT_DRAW_KM_GRAIN:
        hand_over = "GARMENT_OT_grain_tool";
        break;
      case GARMENT_DRAW_KM_PIECE_EDIT:
        /* Only between shapes: while drawing, Tab is the next typed field. */
        if (draw_takes_numbers()) {
          wmEvent tab = *event;
          tab.type = EVT_TABKEY;
          tab.val = KM_PRESS;
          if (handleNumInput(C, &pen.num, &tab)) {
            draw_hover(C);
          }
        }
        else if (pen.stroke.is_empty() && !pen.box_started) {
          edit_piece = draw_piece_under_cursor(C);
          if (edit_piece == 0) {
            BKE_report(op->reports, RPT_INFO, "Point at a piece to edit its sketch");
          }
        }
        break;
      default:
        break;
    }
    if (!ended && hand_over == nullptr && edit_piece == 0) {
      draw_hover(C);
    }
  }
  else {
    switch (event->type) {
      case MOUSEMOVE:
        draw_hover(C);
        break;
      case LEFTMOUSE:
        if (event->val == KM_PRESS) {
          draw_hover(C);
          draw_click(C, op);
          draw_hover(C);
        }
        break;
      case RIGHTMOUSE:
        if (event->val == KM_PRESS) {
          if (!pen.stroke.is_empty() || pen.box_started) {
            draw_clear();
          }
          else {
            ended = true;
          }
        }
        break;
      default:
        if (modifiers_changed) {
          draw_hover(C);
        }
        /* View navigation and everything else the tool does not use. */
        status = OPERATOR_PASS_THROUGH;
        break;
    }
  }
  if (edit_piece != 0) {
    /* The piece's sketch, and back to this tool when it closes. */
    const int tool = pen.tool;
    draw_end(C);
    wmOperatorType *ot = WM_operatortype_find("GARMENT_OT_piece_edit", true);
    if (ot != nullptr) {
      PointerRNA ptr = WM_operator_properties_create_ptr(ot);
      RNA_int_set(&ptr, "piece_id", edit_piece);
      RNA_int_set(&ptr, "return_tool", tool);
      WM_operator_name_call_ptr(C, ot, wm::OpCallContext::InvokeDefault, &ptr, event);
      WM_operator_properties_free(&ptr);
    }
    return OPERATOR_FINISHED;
  }
  if (ended || hand_over != nullptr) {
    draw_end(C);
    if (hand_over != nullptr) {
      draw_hand_over(C, hand_over, sew_mode);
    }
    return OPERATOR_FINISHED;
  }
  draw_status(C);
  draw_publish(C);
  draw_redraw(C);
  return status;
}

static void garment_board_draw_cancel(bContext *C, wmOperator * /*op*/)
{
  draw_end(C);
}

void GARMENT_OT_board_draw(wmOperatorType *ot)
{
  static const EnumPropertyItem tool_items[] = {
      {DRAW_PEN, "PEN", 0, "笔", "Corners and curve points; closes on the first point"},
      {DRAW_RECTANGLE, "RECTANGLE", 0, "矩形", "Two opposite corners"},
      {DRAW_ELLIPSE, "ELLIPSE", 0, "椭圆", "The box it fills, by two opposite corners"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem inner_items[] = {
      {GARMENT_REF_INTERNAL, "INTERNAL", 0, "内部图形", "A closed internal shape"},
      {GARMENT_REF_HOLE, "HOLE", 0, "孔", "A hole cut out of the piece"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Garment Draw Mode";
  ot->idname = "GARMENT_OT_board_draw";
  ot->description =
      "Draw on the pattern board: a closed shape in empty space becomes a piece with the body "
      "part of its zone; inside a piece it becomes an internal line, shape, or hole";
  ot->invoke = garment_board_draw_invoke;
  ot->modal = garment_board_draw_modal;
  ot->cancel = garment_board_draw_cancel;
  ot->poll = garment_board_draw_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_BLOCKING;
  RNA_def_enum(ot->srna, "tool", tool_items, DRAW_PEN, "Tool", "The tool to start with");
  RNA_def_enum(ot->srna,
               "inner_role",
               inner_items,
               GARMENT_REF_INTERNAL,
               "Inside a Piece",
               "What a closed shape drawn inside a piece becomes");
}

/**
 * The default items live in `blender_default.py` (km_garment_board_modal_map), like the sewing
 * tools' keys; the ones added here only serve a session without the Python key configuration.
 */
void garment_board_draw_modal_keymap(wmKeyConfig *keyconf)
{
  static const EnumPropertyItem modal_items[] = {
      {GARMENT_DRAW_KM_CANCEL, "CANCEL", 0, "Cancel", "Drop the shape being drawn, or end"},
      {GARMENT_DRAW_KM_CONFIRM, "CONFIRM", 0, "Confirm", "Place a typed point or end a line"},
      {GARMENT_DRAW_KM_STEP_BACK, "STEP_BACK", 0, "Step Back", "Take back the last point"},
      {GARMENT_DRAW_KM_PEN, "PEN", 0, "Pen", ""},
      {GARMENT_DRAW_KM_RECTANGLE, "RECTANGLE", 0, "Rectangle", ""},
      {GARMENT_DRAW_KM_ELLIPSE, "ELLIPSE", 0, "Ellipse", ""},
      {GARMENT_DRAW_KM_SEW_SEGMENT, "SEW_SEGMENT", 0, "Segment Sewing", ""},
      {GARMENT_DRAW_KM_SEW_FREE, "SEW_FREE", 0, "Free Sewing", ""},
      {GARMENT_DRAW_KM_SEAM_EDIT, "SEAM_EDIT", 0, "Edit Seams", ""},
      {GARMENT_DRAW_KM_PIECE_EDIT,
       "PIECE_EDIT",
       0,
       "Edit Piece",
       "Open the sketch of the piece under the cursor"},
      {GARMENT_DRAW_KM_NOTCH, "NOTCH", 0, "Notch Tool", ""},
      {GARMENT_DRAW_KM_ALLOWANCE, "ALLOWANCE", 0, "Seam Allowance Tool", ""},
      {GARMENT_DRAW_KM_DART, "DART", 0, "Dart Tool", ""},
      {GARMENT_DRAW_KM_GRAIN, "GRAIN", 0, "Grain Tool", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  wmKeyMap *keymap = WM_modalkeymap_find(keyconf, "Garment Board Modal Map");
  if (keymap && keymap->modal_items) {
    return;
  }
  keymap = WM_modalkeymap_ensure(keyconf, "Garment Board Modal Map", modal_items);
  struct Item {
    int16_t type;
    int value;
  };
  const Item items[] = {
      {EVT_ESCKEY, GARMENT_DRAW_KM_CANCEL},
      {EVT_RETKEY, GARMENT_DRAW_KM_CONFIRM},
      {EVT_PADENTER, GARMENT_DRAW_KM_CONFIRM},
      {EVT_BACKSPACEKEY, GARMENT_DRAW_KM_STEP_BACK},
      {EVT_DELKEY, GARMENT_DRAW_KM_STEP_BACK},
      {EVT_HKEY, GARMENT_DRAW_KM_PEN},
      {EVT_SKEY, GARMENT_DRAW_KM_RECTANGLE},
      {EVT_EKEY, GARMENT_DRAW_KM_ELLIPSE},
      {EVT_NKEY, GARMENT_DRAW_KM_SEW_SEGMENT},
      {EVT_MKEY, GARMENT_DRAW_KM_SEW_FREE},
      {EVT_BKEY, GARMENT_DRAW_KM_SEAM_EDIT},
      {EVT_TABKEY, GARMENT_DRAW_KM_PIECE_EDIT},
      {EVT_KKEY, GARMENT_DRAW_KM_NOTCH},
      {EVT_FKEY, GARMENT_DRAW_KM_ALLOWANCE},
      {EVT_DKEY, GARMENT_DRAW_KM_DART},
      {EVT_WKEY, GARMENT_DRAW_KM_GRAIN},
  };
  for (const Item &item : items) {
    KeyMapItem_Params params{};
    params.type = item.type;
    params.value = KM_PRESS;
    params.modifier = KM_NOTHING;
    params.direction = KM_ANY;
    WM_modalkeymap_add_item(keymap, &params, item.value);
  }
  WM_modalkeymap_assign(keymap, "GARMENT_OT_board_draw");
}

/** \} */

}  // namespace blender
