/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Darts on the pattern board. With the dart tool (GARMENT_OT_dart_tool, D in the draw mode)
 * hover an outline edge to see the dart a click would cut there, centred under the cursor;
 * click to cut it. Type a number for its width, Tab and a number for its depth, Enter to keep
 * them for the next clicks; S turns sewing the legs on and off. Each dart is one undo step: the
 * piece's sketch is split at the feet, the legs join the outline and are sewn from the feet to
 * the apex. GARMENT_OT_dart_add does the same from a script or the panel. Esc or a right click
 * ends the tool. This file does not call Python.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_sketch_types.h"
#include "DNA_userdef_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_board.hh"
#include "BKE_garment_dart.hh"
#include "BKE_idprop.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"
#include "BKE_unit.hh"

#include "ED_numinput.hh"
#include "ED_screen.hh"
#include "ED_undo.hh"
#include "ED_view3d.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

constexpr double DART_DEFAULT_WIDTH_MM = 20.0;
constexpr double DART_DEFAULT_DEPTH_MM = 80.0;
static const float4 DART_PREVIEW_COLOR(1.0f, 0.85f, 0.2f, 1.0f);

/* -------------------------------------------------------------------- */
/** \name Cutting a dart
 * \{ */

/**
 * Plan \a dart, cut it into its piece's sketch, write the sketch back and commit the document.
 * The sketch is put back as it was when the commit fails. Returns the leg seam's id, 0 when not
 * sewn, -1 with \a r_message on failure.
 */
static int dart_cut(GarmentDocument *document,
                    const GarmentDart &dart,
                    char *r_message,
                    const size_t message_len)
{
  Object *object = nullptr;
  for (const GarmentPiece &piece : document->pieces) {
    object = piece.id == dart.piece_id ? piece.sketch_object : object;
  }
  if (object == nullptr || object->data == nullptr) {
    BLI_strncpy(r_message, "The piece has no sketch", message_len);
    return -1;
  }
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  GarmentDartPlan plan;
  const bool planned = BKE_garment_dart_plan(document, dart, plan, r_message, message_len);
  garment_unbind_sketches(document, held);
  if (!planned) {
    return -1;
  }
  const char *err = nullptr;
  ID *data = static_cast<ID *>(object->data);
  Sketch *before = BKE_sketch_read_id(data, &err);
  Sketch *after = BKE_sketch_read_id(data, &err);
  int seam_id = -1;
  GarmentDartCut cut;
  if (before == nullptr || after == nullptr || !BKE_garment_sketch_dart(after, plan, cut, &err) ||
      !garment_sketch_write(object, after, &err))
  {
    BLI_strncpy(r_message, err != nullptr ? err : "Could not cut the dart", message_len);
  }
  else {
    seam_id = BKE_garment_dart_commit(document, plan, cut, before, after, r_message, message_len);
    if (seam_id < 0) {
      garment_sketch_write(object, before, &err);
    }
  }
  BKE_sketch_free(before);
  BKE_sketch_free(after);
  return seam_id;
}

static void dart_done(bContext *C)
{
  Scene *scene = CTX_data_scene(C);
  ED_undo_push(C, "Add Dart");
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, nullptr);
}

static wmOperatorStatus garment_dart_add_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  GarmentDart dart;
  dart.piece_id = RNA_int_get(op->ptr, "piece_id");
  dart.entity_uid = RNA_int_get(op->ptr, "entity_uid");
  if (dart.piece_id <= 0 || dart.entity_uid <= 0) {
    dart.piece_id = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
    dart.entity_uid = garment_id_int(&scene->id, GARMENT_PICK_ENTITY_PROP, 0);
  }
  dart.centre_mm = RNA_float_get(op->ptr, "centre");
  dart.width_mm = RNA_float_get(op->ptr, "width");
  dart.depth_mm = RNA_float_get(op->ptr, "depth");
  dart.sew = RNA_boolean_get(op->ptr, "sew");
  if (!RNA_struct_property_is_set(op->ptr, "centre")) {
    /* The middle of the edge. */
    Vector<GarmentSketchHold> held;
    garment_bind_sketches(scene->garment, held);
    double length = 0.0;
    for (const GarmentSketchHold &hold : held) {
      if (hold.piece_id == dart.piece_id) {
        BKE_garment_entity_length(hold.sketch, dart.entity_uid, 0.0, 1.0, &length);
      }
    }
    garment_unbind_sketches(scene->garment, held);
    dart.centre_mm = 0.5 * length;
  }
  char message[256] = {};
  if (dart_cut(scene->garment, dart, message, sizeof(message)) < 0) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, nullptr);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

void GARMENT_OT_dart_add(wmOperatorType *ot)
{
  ot->name = "Add Dart";
  ot->idname = "GARMENT_OT_dart_add";
  ot->description =
      "Cut a dart into an outline edge (the picked one by default): split the edge at its feet, "
      "add its legs to the apex, and sew them from the feet to the apex";
  ot->exec = garment_dart_add_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_int(
      ot->srna, "piece_id", 0, 0, INT_MAX, "Piece", "0 for the picked edge's piece", 0, 1000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_int(
      ot->srna, "entity_uid", 0, 0, INT_MAX, "Edge", "0 for the picked edge", 0, 100000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_float(ot->srna,
                       "centre",
                       0.0f,
                       0.0f,
                       FLT_MAX,
                       "Centre",
                       "Dart centre along the edge from its start, in millimetres; unset is the "
                       "middle",
                       0.0f,
                       2000.0f);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  RNA_def_float(ot->srna,
                "width",
                DART_DEFAULT_WIDTH_MM,
                GARMENT_DART_MIN_MM,
                500.0f,
                "Width",
                "Length the dart takes out of the edge, in millimetres",
                GARMENT_DART_MIN_MM,
                100.0f);
  RNA_def_float(ot->srna,
                "depth",
                DART_DEFAULT_DEPTH_MM,
                GARMENT_DART_MIN_MM,
                1000.0f,
                "Depth",
                "Distance of the apex into the piece, square to the edge, in millimetres",
                GARMENT_DART_MIN_MM,
                300.0f);
  RNA_def_boolean(ot->srna, "sew", true, "Sew Legs", "Sew the legs from the feet to the apex");
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Tool
 * \{ */

struct DartTool {
  bool active = false;
  bool on_edge = false;
  /** The dart a click would cut, and why not when it would not. */
  GarmentDartPlan plan;
  bool plan_ok = false;
  char reason[128] = {};
  double width_mm = DART_DEFAULT_WIDTH_MM;
  double depth_mm = DART_DEFAULT_DEPTH_MM;
  bool sew = true;
  NumInput num;
  bool typing = false;
  int added = 0;
  float2 mval = float2(0.0f);
};

static DartTool dart_tool;

static void dart_num_reset()
{
  DartTool &tool = dart_tool;
  initNumInput(&tool.num);
  tool.num.idx_max = 1;
  tool.num.unit_sys = USER_UNIT_NONE;
  tool.num.unit_type[0] = B_UNIT_NONE;
  tool.num.unit_type[1] = B_UNIT_NONE;
  tool.typing = false;
}

/** Width and depth with what is typed so far. */
static void dart_size(double &r_width, double &r_depth)
{
  DartTool &tool = dart_tool;
  r_width = tool.width_mm;
  r_depth = tool.depth_mm;
  if (tool.typing && hasNumInput(&tool.num)) {
    float values[2] = {float(r_width), float(r_depth)};
    applyNumInput(&tool.num, values);
    r_width = std::max(double(std::abs(values[0])), GARMENT_DART_MIN_MM);
    r_depth = std::max(double(std::abs(values[1])), GARMENT_DART_MIN_MM);
  }
}

static void dart_hover(const bContext *C,
                       const GarmentDocument *document,
                       const Span<GarmentBoardPiece> pieces)
{
  DartTool &tool = dart_tool;
  tool.on_edge = false;
  tool.plan_ok = false;
  tool.reason[0] = '\0';
  GarmentBoardPick pick;
  float mm_per_px = 0.0f;
  if (!garment_board_pick_bound(C, pieces, tool.mval, 0, pick, mm_per_px) ||
      pick.role != GARMENT_REF_OUTER)
  {
    return;
  }
  const Sketch *sketch = nullptr;
  for (const GarmentBoardPiece &piece : pieces) {
    sketch = piece.piece_id == pick.piece_id ? piece.sketch : sketch;
  }
  tool.on_edge = true;
  GarmentDart dart;
  dart.piece_id = pick.piece_id;
  dart.entity_uid = pick.entity_uid;
  BKE_garment_entity_length(sketch, pick.entity_uid, 0.0, pick.t, &dart.centre_mm);
  dart_size(dart.width_mm, dart.depth_mm);
  dart.sew = tool.sew;
  tool.plan.dart = dart;
  tool.plan_ok = BKE_garment_dart_plan(
      document, dart, tool.plan, tool.reason, sizeof(tool.reason));
}

bool garment_dart_tool_overlay(const GarmentDocument * /*document*/, GarmentToolOverlay &r_overlay)
{
  const DartTool &tool = dart_tool;
  if (!tool.active) {
    return false;
  }
  double width = 0.0;
  double depth = 0.0;
  dart_size(width, depth);
  char text[192];
  SNPRINTF(text,
           IFACE_("省 宽 %.1f · 深 %.1f mm · %s"),
           width,
           depth,
           tool.sew ? IFACE_("缝合两边（S 关）") : IFACE_("不缝合（S 开）"));
  r_overlay.text = text;
  if (tool.on_edge && tool.plan_ok) {
    GarmentToolLine line;
    line.piece_id = tool.plan.dart.piece_id;
    line.points = {tool.plan.foot1, tool.plan.apex, tool.plan.foot2};
    line.color = DART_PREVIEW_COLOR;
    r_overlay.lines.append(std::move(line));
  }
  else if (tool.on_edge && tool.reason[0] != '\0') {
    r_overlay.text += std::string(" · ") + tool.reason;
    r_overlay.text_warn = true;
  }
  if (tool.typing) {
    char typed[NUM_STR_REP_LEN * 2];
    UnitSettings unit = {};
    outputNumInput(const_cast<NumInput *>(&tool.num), typed, unit);
    r_overlay.text += std::string(IFACE_("  输入 ")) + typed;
  }
  r_overlay.cursor = tool.mval;
  return true;
}

/** Window manager ID properties for tests: [running, on edge, plan ok, added, sew, typing], and
 * [width, depth, centre] of the dart under the cursor. */
static void dart_publish(bContext *C)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  const DartTool &tool = dart_tool;
  const int state[6] = {tool.active ? 1 : 0,
                        tool.on_edge ? 1 : 0,
                        tool.plan_ok ? 1 : 0,
                        tool.added,
                        tool.sew ? 1 : 0,
                        tool.typing ? 1 : 0};
  double width = 0.0;
  double depth = 0.0;
  dart_size(width, depth);
  const double size[3] = {width, depth, tool.plan.dart.centre_mm};
  IDProperty *group = IDP_EnsureProperties(&wm->id);
  IDP_ReplaceInGroup(group,
                     bke::idprop::create("garment_dart_state", Span<int>(state, 6)).release());
  IDP_ReplaceInGroup(group,
                     bke::idprop::create("garment_dart_size", Span<double>(size, 3)).release());
}

static void dart_status(bContext *C)
{
  ED_workspace_status_text(C,
                           IFACE_("省：单击轮廓边在光标处切省 · 输入宽，Tab 输入深，回车记住 · "
                                  "S 是否缝合两边 · Esc 退出"));
}

static void dart_redraw(bContext *C)
{
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static void dart_end(bContext *C)
{
  dart_tool.active = false;
  ED_workspace_status_text(C, nullptr);
  dart_publish(C);
  dart_redraw(C);
}

static wmOperatorStatus garment_dart_tool_invoke(bContext *C,
                                                 wmOperator *op,
                                                 const wmEvent * /*event*/)
{
  if (!garment_view_region_set(C) || CTX_wm_region_view3d(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Cut darts on the pattern board in a 3D View");
    return OPERATOR_CANCELLED;
  }
  dart_tool = DartTool();
  dart_tool.active = true;
  dart_num_reset();
  WM_event_add_modal_handler(C, op);
  dart_status(C);
  dart_publish(C);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus garment_dart_tool_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    dart_end(C);
    return OPERATOR_CANCELLED;
  }
  GarmentDocument *document = scene->garment;
  DartTool &tool = dart_tool;
  if (ISMOUSE(event->type) || ISMOUSE_BUTTON(event->type)) {
    tool.mval = float2(event->mval[0], event->mval[1]);
  }
  wmOperatorStatus status = OPERATOR_RUNNING_MODAL;
  bool ended = false;
  bool cut = false;
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);

  if (event->val == KM_PRESS && event->type != EVT_SKEY &&
      !ELEM(event->type, EVT_ESCKEY, EVT_RETKEY, EVT_PADENTER) &&
      handleNumInput(C, &tool.num, event))
  {
    tool.typing = hasNumInput(&tool.num);
    dart_hover(C, document, pieces);
  }
  else {
    switch (event->type) {
      case MOUSEMOVE:
        dart_hover(C, document, pieces);
        break;
      case LEFTMOUSE:
        dart_hover(C, document, pieces);
        cut = event->val == KM_PRESS && tool.on_edge;
        break;
      case EVT_SKEY:
        if (event->val == KM_PRESS) {
          tool.sew = !tool.sew;
          dart_hover(C, document, pieces);
        }
        break;
      case EVT_RETKEY:
      case EVT_PADENTER:
        if (event->val == KM_PRESS && tool.typing) {
          dart_size(tool.width_mm, tool.depth_mm);
          dart_num_reset();
          dart_hover(C, document, pieces);
        }
        break;
      case EVT_ESCKEY:
      case RIGHTMOUSE:
        if (event->val == KM_PRESS) {
          if (tool.typing) {
            dart_num_reset();
          }
          else {
            ended = true;
          }
        }
        break;
      default:
        status = OPERATOR_PASS_THROUGH;
        break;
    }
  }
  /* The board pieces hold the sketches being cut: let them go first. */
  garment_board_pieces_release(document, pieces);
  if (cut) {
    if (!tool.plan_ok) {
      BKE_report(op->reports, RPT_ERROR, tool.reason);
    }
    else {
      char message[256] = {};
      if (dart_cut(document, tool.plan.dart, message, sizeof(message)) >= 0) {
        tool.added++;
        dart_done(C);
      }
      else {
        BKE_report(op->reports, RPT_ERROR, message);
      }
    }
    tool.on_edge = false;
    tool.plan_ok = false;
  }
  if (ended) {
    dart_end(C);
    return tool.added > 0 ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  dart_publish(C);
  dart_redraw(C);
  return status;
}

static void garment_dart_tool_cancel(bContext *C, wmOperator * /*op*/)
{
  dart_end(C);
}

void GARMENT_OT_dart_tool(wmOperatorType *ot)
{
  ot->name = "Dart Tool";
  ot->idname = "GARMENT_OT_dart_tool";
  ot->description =
      "Cut darts into pattern outlines on the board: click an edge where the dart's centre goes; "
      "type the width, Tab the depth; S switches sewing the legs";
  ot->invoke = garment_dart_tool_invoke;
  ot->modal = garment_dart_tool_modal;
  ot->cancel = garment_dart_tool_cancel;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_BLOCKING;
}

/** \} */

}  // namespace blender
