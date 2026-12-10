/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * The pattern board overlay. Draws #BKE_garment_board_marks on every piece in
 * the 3D View: open outline thin and grey, sewn spans thick in their seam's
 * colour with chevrons the way the side walks, a dot at each side's start and
 * a seam label at its middle, notches as slits or T's out of the piece, the
 * grain as a double arrow, and the cut line where an allowance makes one.
 * Nothing is stored; the marks follow the document on every redraw.
 * This file does not call Python.
 */

#include <cstring>

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_sketch_types.h"
#include "DNA_space_types.h"
#include "DNA_view3d_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_board.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_screen.hh"
#include "BKE_sketch.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "GPU_immediate.hh"
#include "GPU_state.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_interface.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** Toward the viewer of the upright board, so marks sit on the filled piece. */
constexpr float BOARD_LIFT_MM = 0.6f;
constexpr float BOARD_OPEN_PX = 1.5f;
constexpr float BOARD_SEWN_PX = 4.0f;
constexpr float BOARD_MARK_PX = 2.0f;
constexpr float BOARD_DOT_MM = 3.0f;
constexpr float BOARD_GRAIN_HEAD_MM = 10.0f;

static const float4 BOARD_OPEN_COLOR(0.25f, 0.24f, 0.22f, 1.0f);
static const float4 BOARD_INTERNAL_COLOR(0.35f, 0.34f, 0.32f, 0.8f);
static const float4 BOARD_SYMMETRY_COLOR(0.20f, 0.45f, 0.75f, 0.9f);
static const float4 BOARD_NOTCH_COLOR(0.85f, 0.12f, 0.10f, 1.0f);
static const float4 BOARD_GRAIN_COLOR(0.10f, 0.55f, 0.20f, 1.0f);
/* Not orange: that is the viewport selection outline. */
static const float4 BOARD_CUT_COLOR(0.30f, 0.33f, 0.40f, 0.9f);
/** Under the line it marks, so the edge's own colour shows inside the halo. */
constexpr float BOARD_PICK_PX = 9.0f;
/** Sewing tool lines, over the marks. */
constexpr float BOARD_TOOL_PX = 5.0f;
/** Half length of the bar at the end of a sewing tool side. */
constexpr float BOARD_BAR_MM = 5.0f;
/** A pending seam until its length difference is set as ease or kept as an error. */
constexpr float BOARD_PENDING_ALPHA = 0.4f;
static const float4 BOARD_PICK_COLOR(1.0f, 1.0f, 1.0f, 0.85f);
static const float4 BOARD_HOVER_COLOR(1.0f, 0.85f, 0.20f, 0.75f);

/** Pattern millimetres to world, per piece: object, then the sketch basis. */
struct BoardFrame {
  int piece_id = 0;
  float4x4 to_world;
};

struct BoardScene {
  GarmentBoardMarks marks;
  Vector<BoardFrame> frames;
  /** What a running sewing tool holds. */
  GarmentToolOverlay tool;
  bool has_tool = false;
  int selected_seam = 0;
};

static bool board_marks_enabled(const Scene *scene)
{
  return garment_id_int(&scene->id, GARMENT_BOARD_MARKS_PROP, 1) != 0;
}

void garment_board_pieces(const bContext *C, Vector<GarmentBoardPiece> &r_pieces)
{
  r_pieces.clear();
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  const View3D *v3d = CTX_wm_view3d(C);
  if (scene == nullptr || scene->garment == nullptr || view_layer == nullptr || v3d == nullptr) {
    return;
  }
  GarmentDocument *document = scene->garment;
  BKE_view_layer_synced_ensure(*CTX_data_main(C), scene, view_layer);
  for (GarmentPiece &piece : document->pieces) {
    Object *object = piece.sketch_object;
    if (object == nullptr || object->data == nullptr) {
      continue;
    }
    Base *base = BKE_view_layer_base_find(view_layer, object);
    if (base == nullptr || !BKE_base_is_visible(v3d, base)) {
      continue;
    }
    const char *error = nullptr;
    Sketch *sketch = BKE_sketch_read_id(static_cast<ID *>(object->data), &error);
    if (sketch == nullptr) {
      continue;
    }
    BKE_garment_sketch_bind(document, piece.id, sketch);
    GarmentBoardPiece entry;
    entry.piece_id = piece.id;
    entry.to_world = object->object_to_world() * float4x4(sketch->basis);
    entry.sketch = sketch;
    r_pieces.append(entry);
  }
}

void garment_board_pieces_release(GarmentDocument *document, Vector<GarmentBoardPiece> &pieces)
{
  for (GarmentBoardPiece &piece : pieces) {
    if (document != nullptr) {
      BKE_garment_sketch_bind(document, piece.piece_id, nullptr);
    }
    BKE_sketch_free(piece.sketch);
    piece.sketch = nullptr;
  }
  pieces.clear();
}

/** Reads the visible pieces and builds the marks. False when there is nothing to draw. */
static bool board_collect(const bContext *C, BoardScene &r_scene)
{
  Scene *scene = CTX_data_scene(C);
  const View3D *v3d = CTX_wm_view3d(C);
  if (scene == nullptr || scene->garment == nullptr || v3d == nullptr ||
      (v3d->flag2 & V3D_HIDE_OVERLAYS) != 0)
  {
    return false;
  }
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  for (const GarmentBoardPiece &piece : pieces) {
    BoardFrame frame;
    frame.piece_id = piece.piece_id;
    frame.to_world = piece.to_world *
                     math::from_location<float4x4>(float3(0.0f, 0.0f, BOARD_LIFT_MM));
    r_scene.frames.append(frame);
  }
  BKE_garment_board_marks(scene->garment, r_scene.marks);
  r_scene.has_tool = garment_tool_overlay(scene->garment, r_scene.tool);
  r_scene.selected_seam = garment_id_int(&scene->id, GARMENT_SEAM_SELECTED_PROP, 0);
  garment_board_pieces_release(scene->garment, pieces);
  return !r_scene.frames.is_empty();
}

static const float4x4 *board_frame(const BoardScene &board, const int piece_id)
{
  for (const BoardFrame &frame : board.frames) {
    if (frame.piece_id == piece_id) {
      return &frame.to_world;
    }
  }
  return nullptr;
}

static float3 board_world(const float4x4 &to_world, const double2 &p)
{
  return math::transform_point(to_world, float3(float(p.x), float(p.y), 0.0f));
}

/** Line segments of one width, each with its own colour. */
struct BoardLines {
  Vector<float3> points;
  Vector<float4> colors;

  void add(const float3 &a, const float3 &b, const float4 &color)
  {
    points.append(a);
    points.append(b);
    colors.append(color);
    colors.append(color);
  }

  void add_strip(const float4x4 &to_world, const Span<double2> strip, const float4 &color)
  {
    for (int i = 1; i < strip.size(); i++) {
      add(board_world(to_world, strip[i - 1]), board_world(to_world, strip[i]), color);
    }
  }

  void draw(const float width_px) const
  {
    if (points.is_empty()) {
      return;
    }
    float viewport[4];
    GPU_viewport_size_get_f(viewport);
    GPUVertFormat *format = immVertexFormat();
    const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
    const uint col = GPU_vertformat_attr_add(
        format, "color", gpu::VertAttrType::SFLOAT_32_32_32_32);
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
};

static float4 board_seam_color(const int seam_id)
{
  const float3 rgb = BKE_garment_seam_color(seam_id);
  return float4(rgb.x, rgb.y, rgb.z, 1.0f);
}

static bool seam_pending(const GarmentBoardMarks &marks, const int seam_id)
{
  for (const GarmentBoardSpan &span : marks.spans) {
    if (span.kind == GARMENT_BOARD_SEWN && span.seam_id == seam_id) {
      return span.pending;
    }
  }
  return false;
}

/** A small diamond with its two diagonals at \a p, \a scale times the dot size. */
static void board_dot(BoardLines &lines,
                      const float4x4 &to_world,
                      const double2 &p,
                      const float4 &color,
                      const double scale = 1.0)
{
  const double r = BOARD_DOT_MM * scale;
  const double2 corners[5] = {p + double2(r, 0.0),
                              p + double2(0.0, r),
                              p + double2(-r, 0.0),
                              p + double2(0.0, -r),
                              p + double2(r, 0.0)};
  lines.add_strip(to_world, Span<double2>(corners, 5), color);
  lines.add(board_world(to_world, p + double2(-r, 0.0)),
            board_world(to_world, p + double2(r, 0.0)),
            color);
  lines.add(board_world(to_world, p + double2(0.0, -r)),
            board_world(to_world, p + double2(0.0, r)),
            color);
}

/** A halo under the hovered and the picked edge, whatever the marks toggle says. */
static void board_draw_highlight(const bContext *C, const BoardScene &board)
{
  const Scene *scene = CTX_data_scene(C);
  int hover_piece = 0;
  int hover_uid = 0;
  garment_board_hover_get(hover_piece, hover_uid);
  const int pick_piece = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
  const int pick_uid = garment_id_int(&scene->id, GARMENT_PICK_ENTITY_PROP, 0);
  BoardLines picked;
  BoardLines hovered;
  for (const GarmentBoardSpan &span : board.marks.spans) {
    if (span.kind == GARMENT_BOARD_SEWN) {
      continue;
    }
    const float4x4 *to_world = board_frame(board, span.piece_id);
    if (to_world == nullptr) {
      continue;
    }
    if (span.piece_id == pick_piece && span.entity_uid == pick_uid) {
      picked.add_strip(*to_world, span.points, BOARD_PICK_COLOR);
    }
    if (span.piece_id == hover_piece && span.entity_uid == hover_uid) {
      hovered.add_strip(*to_world, span.points, BOARD_HOVER_COLOR);
    }
  }
  picked.draw(BOARD_PICK_PX);
  hovered.draw(BOARD_PICK_PX);
}

static void board_draw_view(const bContext *C, ARegion * /*region*/, void * /*arg*/)
{
  BoardScene board;
  if (!board_collect(C, board)) {
    return;
  }
  const GarmentBoardMarks &marks = board.marks;
  BoardLines thin;
  BoardLines thick;
  BoardLines marks_lines;
  BoardLines selected;
  for (const GarmentBoardSpan &span : marks.spans) {
    const float4x4 *to_world = board_frame(board, span.piece_id);
    if (to_world == nullptr) {
      continue;
    }
    switch (span.kind) {
      case GARMENT_BOARD_SEWN: {
        /* A pending seam is faded until its length difference is settled. */
        float4 color = board_seam_color(span.seam_id);
        color.w = span.pending ? BOARD_PENDING_ALPHA : 1.0f;
        thick.add_strip(*to_world, span.points, color);
        if (span.seam_id == board.selected_seam) {
          selected.add_strip(*to_world, span.points, BOARD_PICK_COLOR);
        }
        break;
      }
      case GARMENT_BOARD_INTERNAL:
      case GARMENT_BOARD_HOLE:
        thin.add_strip(*to_world, span.points, BOARD_INTERNAL_COLOR);
        break;
      case GARMENT_BOARD_SYMMETRY:
        /* Dashed: every other sample step. */
        for (int i = 1; i < span.points.size(); i += 2) {
          thin.add(board_world(*to_world, span.points[i - 1]),
                   board_world(*to_world, span.points[i]),
                   BOARD_SYMMETRY_COLOR);
        }
        break;
      default:
        thin.add_strip(*to_world, span.points, BOARD_OPEN_COLOR);
        break;
    }
  }
  for (const GarmentBoardArrow &arrow : marks.arrows) {
    if (const float4x4 *to_world = board_frame(board, arrow.piece_id)) {
      const float4 color = board_seam_color(arrow.seam_id);
      marks_lines.add(
          board_world(*to_world, arrow.left), board_world(*to_world, arrow.tip), color);
      marks_lines.add(
          board_world(*to_world, arrow.right), board_world(*to_world, arrow.tip), color);
    }
  }
  for (const GarmentBoardSeamEnd &end : marks.seam_ends) {
    if (const float4x4 *to_world = board_frame(board, end.piece_id)) {
      board_dot(marks_lines, *to_world, end.start, board_seam_color(end.seam_id));
    }
  }
  for (const GarmentBoardNotch &notch : marks.notches) {
    if (const float4x4 *to_world = board_frame(board, notch.piece_id)) {
      marks_lines.add(board_world(*to_world, notch.base),
                      board_world(*to_world, notch.tip),
                      BOARD_NOTCH_COLOR);
      if (notch.type == GARMENT_NOTCH_T) {
        marks_lines.add(board_world(*to_world, notch.bar_a),
                        board_world(*to_world, notch.bar_b),
                        BOARD_NOTCH_COLOR);
      }
    }
  }
  for (const GarmentBoardGrain &grain : marks.grains) {
    const float4x4 *to_world = board_frame(board, grain.piece_id);
    if (to_world == nullptr) {
      continue;
    }
    marks_lines.add(
        board_world(*to_world, grain.from), board_world(*to_world, grain.to), BOARD_GRAIN_COLOR);
    const double2 dir = math::normalize(grain.to - grain.from);
    const double2 side(-dir.y, dir.x);
    for (const double2 &tip : {grain.to, grain.from}) {
      const double2 back = tip - (tip == grain.to ? dir : -dir) * double(BOARD_GRAIN_HEAD_MM);
      marks_lines.add(board_world(*to_world, tip),
                      board_world(*to_world, back + side * (0.4 * BOARD_GRAIN_HEAD_MM)),
                      BOARD_GRAIN_COLOR);
      marks_lines.add(board_world(*to_world, tip),
                      board_world(*to_world, back - side * (0.4 * BOARD_GRAIN_HEAD_MM)),
                      BOARD_GRAIN_COLOR);
    }
  }
  for (const std::pair<int, Vector<double2>> &cut : marks.cut_lines) {
    if (const float4x4 *to_world = board_frame(board, cut.first)) {
      thin.add_strip(*to_world, cut.second, BOARD_CUT_COLOR);
      thin.add(board_world(*to_world, cut.second.last()),
               board_world(*to_world, cut.second.first()),
               BOARD_CUT_COLOR);
    }
  }

  /* The running sewing tool: its sides and preview, ends, and start-middle-end connectors. */
  BoardLines tool_thick;
  BoardLines tool_thin;
  if (board.has_tool) {
    for (const GarmentToolLine &line : board.tool.lines) {
      if (const float4x4 *to_world = board_frame(board, line.piece_id)) {
        (line.thick ? tool_thick : tool_thin).add_strip(*to_world, line.points, line.color);
      }
    }
    for (const GarmentToolDot &dot : board.tool.dots) {
      const float4x4 *to_world = board_frame(board, dot.piece_id);
      if (to_world == nullptr) {
        continue;
      }
      if (dot.bar) {
        tool_thick.add(board_world(*to_world, dot.point + dot.across * double(BOARD_BAR_MM)),
                       board_world(*to_world, dot.point - dot.across * double(BOARD_BAR_MM)),
                       dot.color);
      }
      else {
        board_dot(tool_thin, *to_world, dot.point, dot.color);
        board_dot(tool_thin, *to_world, dot.point, dot.color, 0.5);
      }
    }
    for (const GarmentToolLink &link : board.tool.links) {
      const float4x4 *a = board_frame(board, link.piece_a);
      const float4x4 *b = board_frame(board, link.piece_b);
      if (a != nullptr && b != nullptr) {
        tool_thin.add(board_world(*a, link.a), board_world(*b, link.b), link.color);
      }
    }
  }

  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
  board_draw_highlight(C, board);
  selected.draw(BOARD_PICK_PX);
  if (board_marks_enabled(CTX_data_scene(C))) {
    thin.draw(BOARD_OPEN_PX);
    thick.draw(BOARD_SEWN_PX);
    marks_lines.draw(BOARD_MARK_PX);
  }
  tool_thick.draw(BOARD_TOOL_PX);
  tool_thin.draw(BOARD_MARK_PX);
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_blend(GPU_BLEND_NONE);
}

/** The running tool's lengths beside the cursor, red when the sides differ too much. */
static void board_draw_tool_text(const BoardScene &board)
{
  if (!board.has_tool || board.tool.text.empty()) {
    return;
  }
  const int font = BLF_default();
  BLF_size(font, 13.0f * UI_SCALE_FAC);
  BLF_enable(font, BLF_SHADOW);
  const float shadow[4] = {0.0f, 0.0f, 0.0f, 0.9f};
  BLF_shadow(font, FontShadowType::Outline, shadow);
  if (board.tool.text_warn) {
    BLF_color4f(font, 1.0f, 0.35f, 0.3f, 1.0f);
  }
  else {
    BLF_color4f(font, 1.0f, 1.0f, 1.0f, 1.0f);
  }
  BLF_position(font,
               board.tool.cursor.x + 18.0f * UI_SCALE_FAC,
               board.tool.cursor.y - 22.0f * UI_SCALE_FAC,
               0.0f);
  BLF_draw(font, board.tool.text.c_str(), board.tool.text.size());
  BLF_disable(font, BLF_SHADOW);
}

/** Seam labels: the seam number and side letter at the middle of each sewn span, inside the piece.
 */
static void board_draw_pixel(const bContext *C, ARegion *region, void * /*arg*/)
{
  if (region == nullptr || region->regiondata == nullptr) {
    return;
  }
  BoardScene board;
  if (!board_collect(C, board)) {
    return;
  }
  GPU_blend(GPU_BLEND_ALPHA);
  board_draw_tool_text(board);
  GPU_blend(GPU_BLEND_NONE);
  if (!board_marks_enabled(CTX_data_scene(C))) {
    return;
  }
  const int font = BLF_default();
  BLF_size(font, 12.0f * UI_SCALE_FAC);
  BLF_enable(font, BLF_SHADOW);
  const float shadow[4] = {1.0f, 1.0f, 1.0f, 0.9f};
  BLF_shadow(font, FontShadowType::Outline, shadow);
  GPU_blend(GPU_BLEND_ALPHA);
  for (const GarmentBoardSeamEnd &end : board.marks.seam_ends) {
    const float4x4 *to_world = board_frame(board, end.piece_id);
    if (to_world == nullptr) {
      continue;
    }
    float2 px;
    if (ED_view3d_project_float_global(
            region, board_world(*to_world, end.middle), px, V3D_PROJ_TEST_CLIP_NEAR) !=
        V3D_PROJ_RET_OK)
    {
      continue;
    }
    char text[16];
    const bool pending = seam_pending(board.marks, end.seam_id);
    SNPRINTF(text, "%d%c%s", end.seam_id, end.seam_side == 0 ? 'A' : 'B', pending ? "?" : "");
    const float3 rgb = BKE_garment_seam_color(end.seam_id);
    const float w = BLF_width(font, text, strlen(text));
    BLF_color4f(font, rgb.x, rgb.y, rgb.z, 1.0f);
    BLF_position(font, px.x - 0.5f * w, px.y + 6.0f * UI_SCALE_FAC, 0.0f);
    BLF_draw(font, text, strlen(text));
  }
  GPU_blend(GPU_BLEND_NONE);
  BLF_disable(font, BLF_SHADOW);
}

static wmOperatorStatus garment_board_marks_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  garment_id_int_set(
      &scene->id, GARMENT_BOARD_MARKS_PROP, RNA_boolean_get(op->ptr, "show") ? 1 : 0);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

void GARMENT_OT_board_marks(wmOperatorType *ot)
{
  ot->name = "Board Marks";
  ot->idname = "GARMENT_OT_board_marks";
  ot->description =
      "Show or hide the pattern board marks: seams by colour and direction, notches, grain, and "
      "cut lines. The document does not change";
  ot->exec = garment_board_marks_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER;
  RNA_def_boolean(ot->srna, "show", true, "Show", "Draw the board marks");
}

void garment_board_draw_register()
{
  SpaceType *st = BKE_spacetype_from_id(SPACE_VIEW3D);
  ARegionType *art = st ? BKE_regiontype_from_id(st, RGN_TYPE_WINDOW) : nullptr;
  if (art != nullptr) {
    ED_region_draw_cb_activate(art, board_draw_view, nullptr, REGION_DRAW_POST_VIEW);
    ED_region_draw_cb_activate(art, board_draw_pixel, nullptr, REGION_DRAW_POST_PIXEL);
  }
}

}  // namespace blender
