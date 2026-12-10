/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Board zones in the 3D View. The workspace layout stores the zones and the
 * avatar's silhouettes on the board object (#GARMENT_ZONES_PROP); this file
 * draws them behind the pieces with a label per zone, and sets a piece's body
 * part from the zone its outline is centred in.
 *
 * GARMENT_OT_parts_from_zones: every piece in a zone takes that zone's part.
 * GARMENT_OT_piece_part_set: one piece takes a part, for a piece outside the
 * zones or a correction. GARMENT_OT_board_zones shows or hides the zones.
 * This file does not call Python.
 */

#include <cfloat>
#include <cstring>

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_sketch_types.h"
#include "DNA_space_types.h"
#include "DNA_view3d_types.h"

#include "BLI_array.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_polyfill_2d.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_sew.hh"
#include "BKE_garment_zones.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_main.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "GPU_immediate.hh"
#include "GPU_state.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_enum_types.hh"

#include "UI_interface.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** Behind the pieces, which sit at board z = 0. */
constexpr float ZONES_DEPTH_MM = -1.0f;
constexpr float ZONES_OUTLINE_PX = 1.5f;
constexpr float ZONES_FRAME_PX = 1.0f;
static const float4 ZONES_FILL_COLOR(0.55f, 0.55f, 0.55f, 0.16f);
static const float4 ZONES_OUTLINE_COLOR(0.40f, 0.40f, 0.40f, 0.55f);
static const float4 ZONES_FRAME_COLOR(0.45f, 0.45f, 0.45f, 0.45f);

const char *garment_body_part_label(const int part)
{
  switch (part) {
    case GARMENT_PART_BACK:
      return "后片";
    case GARMENT_PART_SLEEVE_RIGHT:
      return "右袖";
    case GARMENT_PART_FRONT:
      return "前片";
    case GARMENT_PART_SLEEVE_LEFT:
      return "左袖";
    case GARMENT_PART_COLLAR:
      return "领";
    case GARMENT_PART_CUFF_RIGHT:
      return "右袖口";
    case GARMENT_PART_CUFF_LEFT:
      return "左袖口";
    default:
      return "未分区";
  }
}

void garment_board_zones_store(Object *board, const GarmentBoardZones &zones)
{
  Vector<double> values;
  BKE_garment_board_zones_pack(zones, values);
  IDP_ReplaceInGroup(IDP_EnsureProperties(&board->id),
                     bke::idprop::create(GARMENT_ZONES_PROP, values.as_span()).release());
}

bool garment_board_zones_get(const Object *board, GarmentBoardZones &r_zones)
{
  r_zones = GarmentBoardZones();
  if (board == nullptr || board->id.properties == nullptr) {
    return false;
  }
  const IDProperty *prop = IDP_GetPropertyFromGroup(board->id.properties, GARMENT_ZONES_PROP);
  if (prop == nullptr || prop->type != IDP_ARRAY || prop->subtype != IDP_DOUBLE) {
    return false;
  }
  return BKE_garment_board_zones_unpack(
      Span<double>(static_cast<const double *>(IDP_array_double_get(prop)), prop->len), r_zones);
}

bool garment_piece_to_board(const Object *board,
                            const Object *piece_object,
                            const Sketch *sketch,
                            float4x4 &r_to_board)
{
  if (board == nullptr || piece_object == nullptr || sketch == nullptr) {
    return false;
  }
  float4x4 piece_on_board;
  if (piece_object->parent == board) {
    /* From the original transform, so it holds before the depsgraph runs. */
    float local[4][4];
    BKE_object_to_mat4(piece_object, local);
    piece_on_board = float4x4(piece_object->parentinv) * float4x4(local);
  }
  else {
    piece_on_board = board->world_to_object() * piece_object->object_to_world();
  }
  r_to_board = piece_on_board * float4x4(sketch->basis);
  return true;
}

int garment_piece_zone_part(const GarmentDocument *document,
                            const int piece_id,
                            const float4x4 &to_board,
                            const Span<GarmentBoardZone> zones)
{
  GarmentOutline outline;
  if (!BKE_garment_outline(document, piece_id, outline) || outline.samples.is_empty()) {
    return GARMENT_PART_NONE;
  }
  float2 min(FLT_MAX);
  float2 max(-FLT_MAX);
  for (const GarmentOutline::Sample &sample : outline.samples) {
    const float3 p = math::transform_point(
        to_board, float3(float(sample.point.x), float(sample.point.y), 0.0f));
    min = math::min(min, p.xy());
    max = math::max(max, p.xy());
  }
  return BKE_garment_zone_part(zones, 0.5f * (min + max));
}

/* -------------------------------------------------------------------- */
/** \name Drawing
 * \{ */

static bool zones_shown(const Scene *scene)
{
  return garment_id_int(&scene->id, GARMENT_SHOW_ZONES_PROP, 1) != 0;
}

/** The board and its zones when they should be drawn in the 3D View of \a C. */
static const Object *zones_board(const bContext *C, GarmentBoardZones &r_zones)
{
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  const View3D *v3d = CTX_wm_view3d(C);
  if (scene == nullptr || scene->garment == nullptr || view_layer == nullptr || v3d == nullptr ||
      (v3d->flag2 & V3D_HIDE_OVERLAYS) != 0 || !zones_shown(scene))
  {
    return nullptr;
  }
  Object *board = scene->garment->board_object;
  if (board == nullptr) {
    return nullptr;
  }
  BKE_view_layer_synced_ensure(*CTX_data_main(C), scene, view_layer);
  Base *base = BKE_view_layer_base_find(view_layer, board);
  if (base == nullptr || !BKE_base_is_visible(v3d, base)) {
    return nullptr;
  }
  return garment_board_zones_get(board, r_zones) ? board : nullptr;
}

static float3 zones_world(const float4x4 &to_world, const float2 &p)
{
  return math::transform_point(to_world, float3(p.x, p.y, ZONES_DEPTH_MM));
}

static void zones_draw_lines(const Span<float3> points, const float4 &color, const float width_px)
{
  if (points.is_empty()) {
    return;
  }
  float viewport[4];
  GPU_viewport_size_get_f(viewport);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_UNIFORM_COLOR);
  immUniform2fv("viewportSize", &viewport[2]);
  immUniform1f("lineWidth", width_px * UI_SCALE_FAC);
  immUniformColor4fv(color);
  immBegin(GPU_PRIM_LINES, uint(points.size()));
  for (const float3 &point : points) {
    immVertex3fv(pos, point);
  }
  immEnd();
  immUnbindProgram();
}

static void zones_draw_fill(const float4x4 &to_world, const Span<float2> outline)
{
  if (outline.size() < 3) {
    return;
  }
  Array<uint3> tris(outline.size() - 2);
  BLI_polyfill_calc(reinterpret_cast<const float (*)[2]>(outline.data()),
                    uint(outline.size()),
                    0,
                    reinterpret_cast<uint(*)[3]>(tris.data()));
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_UNIFORM_COLOR);
  immUniformColor4fv(ZONES_FILL_COLOR);
  immBegin(GPU_PRIM_TRIS, uint(tris.size() * 3));
  for (const uint3 &tri : tris) {
    for (const uint i : {tri.x, tri.y, tri.z}) {
      immVertex3fv(pos, zones_world(to_world, outline[i]));
    }
  }
  immEnd();
  immUnbindProgram();
}

static void zones_draw_view(const bContext *C, ARegion * /*region*/, void * /*arg*/)
{
  GarmentBoardZones zones;
  const Object *board = zones_board(C, zones);
  if (board == nullptr) {
    return;
  }
  const float4x4 to_world = board->object_to_world();
  Vector<float3> outlines;
  Vector<float3> frames;
  for (const Vector<float2> &outline : zones.silhouettes) {
    for (const int i : outline.index_range()) {
      outlines.append(zones_world(to_world, outline[i]));
      outlines.append(zones_world(to_world, outline[(i + 1) % outline.size()]));
    }
  }
  for (const GarmentBoardZone &zone : zones.zones) {
    const float2 corners[4] = {
        zone.min, float2(zone.max.x, zone.min.y), zone.max, float2(zone.min.x, zone.max.y)};
    for (const int i : IndexRange(4)) {
      frames.append(zones_world(to_world, corners[i]));
      frames.append(zones_world(to_world, corners[(i + 1) % 4]));
    }
  }
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_LESS_EQUAL);
  for (const Vector<float2> &outline : zones.silhouettes) {
    zones_draw_fill(to_world, outline);
  }
  zones_draw_lines(outlines, ZONES_OUTLINE_COLOR, ZONES_OUTLINE_PX);
  zones_draw_lines(frames, ZONES_FRAME_COLOR, ZONES_FRAME_PX);
  GPU_depth_test(GPU_DEPTH_NONE);
  GPU_blend(GPU_BLEND_NONE);
}

/** Each zone's part at its top-left corner, inside. */
static void zones_draw_pixel(const bContext *C, ARegion *region, void * /*arg*/)
{
  if (region == nullptr || region->regiondata == nullptr) {
    return;
  }
  GarmentBoardZones zones;
  const Object *board = zones_board(C, zones);
  if (board == nullptr) {
    return;
  }
  const float4x4 to_world = board->object_to_world();
  const int font = BLF_default();
  BLF_size(font, 13.0f * UI_SCALE_FAC);
  BLF_color4f(font, 0.30f, 0.30f, 0.30f, 0.9f);
  GPU_blend(GPU_BLEND_ALPHA);
  for (const GarmentBoardZone &zone : zones.zones) {
    float2 px;
    if (ED_view3d_project_float_global(region,
                                       zones_world(to_world, float2(zone.min.x, zone.max.y)),
                                       px,
                                       V3D_PROJ_TEST_CLIP_NEAR) != V3D_PROJ_RET_OK)
    {
      continue;
    }
    const char *text = garment_body_part_label(zone.part);
    BLF_position(font, px.x + 6.0f * UI_SCALE_FAC, px.y - 18.0f * UI_SCALE_FAC, 0.0f);
    BLF_draw(font, text, strlen(text));
  }
  GPU_blend(GPU_BLEND_NONE);
}

void garment_zones_draw_register()
{
  SpaceType *st = BKE_spacetype_from_id(SPACE_VIEW3D);
  ARegionType *art = st ? BKE_regiontype_from_id(st, RGN_TYPE_WINDOW) : nullptr;
  if (art != nullptr) {
    ED_region_draw_cb_activate(art, zones_draw_view, nullptr, REGION_DRAW_POST_VIEW);
    ED_region_draw_cb_activate(art, zones_draw_pixel, nullptr, REGION_DRAW_POST_PIXEL);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operators
 * \{ */

static void zones_notify(bContext *C, Scene *scene)
{
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
}

static wmOperatorStatus garment_board_zones_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  garment_id_int_set(
      &scene->id, GARMENT_SHOW_ZONES_PROP, RNA_boolean_get(op->ptr, "show") ? 1 : 0);
  zones_notify(C, scene);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_board_zones(wmOperatorType *ot)
{
  ot->name = "Board Zones";
  ot->idname = "GARMENT_OT_board_zones";
  ot->description =
      "Show or hide the board zones and the avatar silhouettes behind the pieces. The document "
      "does not change";
  ot->exec = garment_board_zones_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER;
  RNA_def_boolean(ot->srna, "show", true, "Show", "Draw the zones and silhouettes");
}

static wmOperatorStatus garment_parts_from_zones_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  GarmentBoardZones zones;
  if (!garment_board_zones_get(document->board_object, zones)) {
    BKE_report(op->reports, RPT_ERROR, "The board has no zones: set an avatar first");
    return OPERATOR_CANCELLED;
  }
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  Vector<GarmentPiecePart> parts;
  std::string outside;
  for (const GarmentPiece &piece : document->pieces) {
    float4x4 to_board;
    const Sketch *sketch = garment_held_sketch(held, piece.id);
    const int part = garment_piece_to_board(
                         document->board_object, piece.sketch_object, sketch, to_board) ?
                         garment_piece_zone_part(document, piece.id, to_board, zones.zones) :
                         GARMENT_PART_NONE;
    if (part == GARMENT_PART_NONE) {
      outside += outside.empty() ? "" : ", ";
      outside += piece.name;
      continue;
    }
    parts.append({piece.id, part});
  }
  char message[256] = {};
  const bool ok = !parts.is_empty() &&
                  BKE_garment_piece_parts_set(document, parts, message, sizeof(message));
  garment_unbind_sketches(document, held);
  if (parts.is_empty()) {
    BKE_report(op->reports, RPT_ERROR, "No piece is in a zone");
    return OPERATOR_CANCELLED;
  }
  if (!ok) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  if (!outside.empty()) {
    BKE_reportf(op->reports, RPT_WARNING, "Outside every zone, part kept: %s", outside.c_str());
  }
  BKE_reportf(op->reports, RPT_INFO, "Set the body part of %d pieces", int(parts.size()));
  zones_notify(C, scene);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_parts_from_zones(wmOperatorType *ot)
{
  ot->name = "Body Parts from Zones";
  ot->idname = "GARMENT_OT_parts_from_zones";
  ot->description =
      "Give every piece the body part of the board zone its outline is centred in. A piece "
      "outside every zone keeps its part";
  ot->exec = garment_parts_from_zones_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

static wmOperatorStatus garment_piece_part_set_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  int piece_id = RNA_int_get(op->ptr, "piece_id");
  if (piece_id == 0) {
    const GarmentPiece *piece = garment_piece_for_object(document, CTX_data_active_object(C));
    piece_id = piece != nullptr ? piece->id : 0;
  }
  const GarmentPiecePart entry = {piece_id, RNA_enum_get(op->ptr, "part")};
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  char message[256] = {};
  const bool ok = BKE_garment_piece_parts_set(
      document, Span<GarmentPiecePart>(&entry, 1), message, sizeof(message));
  garment_unbind_sketches(document, held);
  if (!ok) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  zones_notify(C, scene);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_piece_part_set(wmOperatorType *ot)
{
  ot->name = "Set Body Part";
  ot->idname = "GARMENT_OT_piece_part_set";
  ot->description = "Set where a piece goes on the body";
  ot->exec = garment_piece_part_set_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna,
              "piece_id",
              0,
              0,
              INT_MAX,
              "Piece ID",
              "Stable piece id; 0 takes the active object's piece",
              0,
              1000);
  RNA_def_enum(ot->srna, "part", rna_enum_garment_body_part_items, GARMENT_PART_NONE, "Part", "");
}

/** \} */

}  // namespace blender
