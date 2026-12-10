/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Seam allowances on the pattern board. With the allowance tool
 * (GARMENT_OT_allowance_tool) hover an outline edge to see the cut line it would get, click
 * to add the allowance at the tool's width, Shift+click to add it to every outline edge of
 * that piece, Delete or X over an edge to remove it. Type a number to set the width for the
 * next clicks. Every change is one undo step and follows to the edge's mirror image. Width at
 * each end and the corner at each end are set in the 检查 panel for the picked edge, through
 * GARMENT_OT_allowance_set. Esc or a right click ends the tool.
 * This file does not call Python.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "DNA_garment_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_userdef_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_allowance.hh"
#include "BKE_garment_board.hh"
#include "BKE_garment_sew.hh"
#include "BKE_idprop.hh"
#include "BKE_report.hh"
#include "BKE_unit.hh"

#include "ED_numinput.hh"
#include "ED_screen.hh"
#include "ED_undo.hh"
#include "ED_view3d.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"
#include "RNA_enum_types.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

static const float4 ALLOWANCE_PREVIEW_COLOR(1.0f, 0.85f, 0.2f, 1.0f);

const char *garment_corner_label(const int corner)
{
  switch (corner) {
    case GARMENT_CORNER_SQUARE:
      return IFACE_("切角");
    case GARMENT_CORNER_RIGHT_SELF:
      return IFACE_("直角（本边）");
    case GARMENT_CORNER_RIGHT_OTHER:
      return IFACE_("直角（邻边）");
    case GARMENT_CORNER_MIRROR_SELF:
      return IFACE_("镜像（本边）");
    case GARMENT_CORNER_MIRROR_OTHER:
      return IFACE_("镜像（邻边）");
    default:
      return IFACE_("延长");
  }
}

/* -------------------------------------------------------------------- */
/** \name Set and remove
 * \{ */

static wmOperatorStatus allowance_exec_with(bContext *C,
                                            wmOperator *op,
                                            const FunctionRef<bool(GarmentDocument *, char *)> fn)
{
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  char message[256] = {};
  const bool ok = fn(document, message);
  garment_unbind_sketches(document, held);
  if (!ok) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

/** The given piece and edge, or the edge picked with 点选查看. */
static bool allowance_target(bContext *C, wmOperator *op, int &r_piece_id, int &r_entity_uid)
{
  r_piece_id = RNA_int_get(op->ptr, "piece_id");
  r_entity_uid = RNA_int_get(op->ptr, "entity_uid");
  if (r_piece_id <= 0 || r_entity_uid <= 0) {
    const Scene *scene = CTX_data_scene(C);
    r_piece_id = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
    r_entity_uid = garment_id_int(&scene->id, GARMENT_PICK_ENTITY_PROP, 0);
  }
  if (r_piece_id <= 0 || r_entity_uid <= 0) {
    BKE_report(op->reports, RPT_ERROR, "Pick an outline edge first");
    return false;
  }
  return true;
}

static wmOperatorStatus garment_allowance_set_exec(bContext *C, wmOperator *op)
{
  int piece_id = 0;
  int uid = 0;
  if (!allowance_target(C, op, piece_id, uid)) {
    return OPERATOR_CANCELLED;
  }
  const bool all = RNA_boolean_get(op->ptr, "whole_piece");
  const bool remove = RNA_boolean_get(op->ptr, "remove");
  return allowance_exec_with(C, op, [&](GarmentDocument *document, char *message) {
    /* The whole piece: every outline edge, at the given width, corners kept. */
    Vector<int> uids = {uid};
    if (all) {
      GarmentOutline outline;
      if (!BKE_garment_outline(document, piece_id, outline)) {
        BLI_strncpy(message, "The piece's outline is not closed", 256);
        return false;
      }
      uids.clear();
      for (const GarmentSeamSpan &span : outline.spans) {
        uids.append(span.entity_uid);
      }
    }
    if (remove) {
      Vector<GarmentAllowanceEdge> edges;
      for (const int u : uids) {
        GarmentAllowanceSpec have;
        if (!all || BKE_garment_allowance_get(document, piece_id, u, have)) {
          edges.append({piece_id, u});
        }
      }
      return BKE_garment_allowance_remove(document, edges, message, 256);
    }
    Vector<GarmentAllowanceSpec> specs;
    for (const int u : uids) {
      GarmentAllowanceSpec spec;
      spec.piece_id = piece_id;
      spec.entity_uid = u;
      spec.width_start = RNA_float_get(op->ptr, "width_start");
      spec.width_end = RNA_property_is_set(op->ptr,
                                           RNA_struct_find_property(op->ptr, "width_end")) ?
                           RNA_float_get(op->ptr, "width_end") :
                           spec.width_start;
      const bool corners = !all;
      spec.corner_start = corners && RNA_struct_property_is_set(op->ptr, "corner_start") ?
                              RNA_enum_get(op->ptr, "corner_start") :
                              GARMENT_ALLOWANCE_CORNER_KEEP;
      spec.corner_end = corners && RNA_struct_property_is_set(op->ptr, "corner_end") ?
                            RNA_enum_get(op->ptr, "corner_end") :
                            GARMENT_ALLOWANCE_CORNER_KEEP;
      specs.append(spec);
    }
    return BKE_garment_allowance_set(document, specs, message, 256);
  });
}

void GARMENT_OT_allowance_set(wmOperatorType *ot)
{
  ot->name = "Set Seam Allowance";
  ot->idname = "GARMENT_OT_allowance_set";
  ot->description =
      "Add, change or remove the seam allowance of an outline edge (the picked one by default) "
      "or of every outline edge of its piece; its mirror image follows";
  ot->exec = garment_allowance_set_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  PropertyRNA *prop = RNA_def_int(
      ot->srna, "piece_id", 0, 0, INT_MAX, "Piece", "0 for the picked edge's piece", 0, 1000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_int(
      ot->srna, "entity_uid", 0, 0, INT_MAX, "Edge", "0 for the picked edge", 0, 100000);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  RNA_def_float(ot->srna,
                "width_start",
                GARMENT_ALLOWANCE_DEFAULT_MM,
                0.0f,
                GARMENT_ALLOWANCE_MAX_MM,
                "Width",
                "Allowance width where the outline walk enters the edge, in millimetres",
                0.0f,
                50.0f);
  prop = RNA_def_float(ot->srna,
                       "width_end",
                       GARMENT_ALLOWANCE_DEFAULT_MM,
                       0.0f,
                       GARMENT_ALLOWANCE_MAX_MM,
                       "End Width",
                       "Width where the walk leaves the edge; unset means the same as Width",
                       0.0f,
                       50.0f);
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_enum(ot->srna,
                      "corner_start",
                      rna_enum_garment_corner_items,
                      GARMENT_CORNER_MITER,
                      "Start Corner",
                      "Corner where the walk enters the edge; unset keeps it");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_enum(ot->srna,
                      "corner_end",
                      rna_enum_garment_corner_items,
                      GARMENT_CORNER_MITER,
                      "End Corner",
                      "Corner where the walk leaves the edge; unset keeps it");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_boolean(
      ot->srna, "whole_piece", false, "Whole Piece", "Every outline edge of the piece");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
  prop = RNA_def_boolean(ot->srna, "remove", false, "Remove", "Remove the allowance instead");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Tool
 * \{ */

struct AllowanceTool {
  bool active = false;
  bool on_edge = false;
  int piece_id = 0;
  int entity_uid = 0;
  /** The hovered edge already has an allowance. */
  bool has = false;
  double width_mm = GARMENT_ALLOWANCE_DEFAULT_MM;
  /** The hovered edge's offset at the tool's width, for the preview. */
  Vector<double2> preview;
  NumInput num;
  bool typing = false;
  int added = 0;
  int removed = 0;
  float2 mval = float2(0.0f);
};

static AllowanceTool allowance_tool;

static void allowance_num_reset()
{
  initNumInput(&allowance_tool.num);
  allowance_tool.num.idx_max = 0;
  allowance_tool.num.unit_sys = USER_UNIT_NONE;
  allowance_tool.num.unit_type[0] = B_UNIT_NONE;
  allowance_tool.typing = false;
}

static double allowance_typed_width()
{
  AllowanceTool &tool = allowance_tool;
  if (!tool.typing || !hasNumInput(&tool.num)) {
    return tool.width_mm;
  }
  float typed = float(tool.width_mm);
  applyNumInput(&tool.num, &typed);
  return std::clamp(double(std::abs(typed)), 0.0, GARMENT_ALLOWANCE_MAX_MM);
}

/** The edge under the cursor, and the line it would be cut along. */
static void allowance_hover(const bContext *C,
                            const GarmentDocument *document,
                            const Span<GarmentBoardPiece> pieces)
{
  AllowanceTool &tool = allowance_tool;
  tool.on_edge = false;
  tool.preview.clear();
  GarmentBoardPick pick;
  float mm_per_px = 0.0f;
  if (!garment_board_pick_bound(C, pieces, tool.mval, 0, pick, mm_per_px) ||
      pick.role != GARMENT_REF_OUTER)
  {
    return;
  }
  GarmentOutline outline;
  if (!BKE_garment_outline(document, pick.piece_id, outline)) {
    return;
  }
  int span_index = -1;
  for (const int i : outline.spans.index_range()) {
    if (outline.spans[i].entity_uid == pick.entity_uid) {
      span_index = i;
    }
  }
  if (span_index < 0) {
    return;
  }
  tool.on_edge = true;
  tool.piece_id = pick.piece_id;
  tool.entity_uid = pick.entity_uid;
  GarmentAllowanceSpec have;
  tool.has = BKE_garment_allowance_get(document, pick.piece_id, pick.entity_uid, have);
  /* The walk's samples on this edge, pushed out by the width: right of the walk. */
  const double width = allowance_typed_width();
  Vector<double2> run;
  for (const GarmentOutline::Sample &sample : outline.samples) {
    if (sample.span == span_index) {
      run.append(sample.point);
    }
  }
  for (const int i : run.index_range()) {
    const double2 a = run[std::max(0, i - 1)];
    const double2 b = run[std::min(int(run.size()) - 1, i + 1)];
    if (!(math::distance(a, b) > 1.0e-9)) {
      continue;
    }
    const double2 along = math::normalize(b - a);
    tool.preview.append(run[i] + double2(along.y, -along.x) * width);
  }
}

bool garment_allowance_tool_overlay(const GarmentDocument * /*document*/,
                                    GarmentToolOverlay &r_overlay)
{
  const AllowanceTool &tool = allowance_tool;
  if (!tool.active) {
    return false;
  }
  if (tool.on_edge && tool.preview.size() >= 2) {
    GarmentToolLine line;
    line.piece_id = tool.piece_id;
    line.points = tool.preview;
    line.color = ALLOWANCE_PREVIEW_COLOR;
    line.thick = false;
    r_overlay.lines.append(std::move(line));
  }
  char text[160];
  SNPRINTF(text, IFACE_("缝份 %.1f mm"), allowance_typed_width());
  r_overlay.text = text;
  if (tool.on_edge && tool.has) {
    r_overlay.text += IFACE_(" · 已有，单击改宽度 · Delete 删除");
    r_overlay.text_warn = false;
  }
  if (tool.typing) {
    char typed[NUM_STR_REP_LEN];
    UnitSettings unit = {};
    outputNumInput(const_cast<NumInput *>(&tool.num), typed, unit);
    r_overlay.text += std::string(IFACE_("  输入 ")) + typed;
  }
  r_overlay.cursor = tool.mval;
  return true;
}

/** Window manager ID property for tests: [running, on edge, piece, edge, has, added, removed,
 * typing], and the width in millimetres. */
static void allowance_publish(bContext *C)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  const AllowanceTool &tool = allowance_tool;
  const int state[8] = {tool.active ? 1 : 0,
                        tool.on_edge ? 1 : 0,
                        tool.piece_id,
                        tool.entity_uid,
                        tool.has ? 1 : 0,
                        tool.added,
                        tool.removed,
                        tool.typing ? 1 : 0};
  IDProperty *group = IDP_EnsureProperties(&wm->id);
  IDP_ReplaceInGroup(
      group, bke::idprop::create("garment_allowance_state", Span<int>(state, 8)).release());
  IDP_ReplaceInGroup(
      group, bke::idprop::create("garment_allowance_width", allowance_typed_width()).release());
}

static void allowance_status(bContext *C)
{
  ED_workspace_status_text(
      C,
      IFACE_("缝份：单击轮廓边添加 · Shift+单击整片 · 输入数字定宽度 · Delete/X 删除 · "
             "各端宽度和角部在“检查”面板设 · Esc 退出"));
}

static void allowance_redraw(bContext *C)
{
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static void allowance_end(bContext *C)
{
  allowance_tool.active = false;
  ED_workspace_status_text(C, nullptr);
  allowance_publish(C);
  allowance_redraw(C);
}

static bool allowance_apply(bContext *C,
                            wmOperator *op,
                            GarmentDocument *document,
                            const bool whole_piece,
                            const bool remove)
{
  AllowanceTool &tool = allowance_tool;
  char message[256] = {};
  bool ok = false;
  if (remove) {
    const GarmentAllowanceEdge edge = {tool.piece_id, tool.entity_uid};
    ok = BKE_garment_allowance_remove(document, Span(&edge, 1), message, sizeof(message));
  }
  else {
    Vector<GarmentAllowanceSpec> specs;
    Vector<int> uids = {tool.entity_uid};
    GarmentOutline outline;
    if (whole_piece && BKE_garment_outline(document, tool.piece_id, outline)) {
      uids.clear();
      for (const GarmentSeamSpan &span : outline.spans) {
        uids.append(span.entity_uid);
      }
    }
    for (const int uid : uids) {
      GarmentAllowanceSpec spec;
      spec.piece_id = tool.piece_id;
      spec.entity_uid = uid;
      spec.width_start = spec.width_end = allowance_typed_width();
      specs.append(spec);
    }
    ok = BKE_garment_allowance_set(document, specs, message, sizeof(message));
  }
  if (!ok) {
    BKE_report(op->reports, RPT_ERROR, message);
    return false;
  }
  (remove ? tool.removed : tool.added)++;
  ED_undo_push(C, remove ? "Remove Seam Allowance" : "Add Seam Allowance");
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, CTX_data_scene(C));
  return true;
}

static wmOperatorStatus garment_allowance_tool_invoke(bContext *C,
                                                      wmOperator *op,
                                                      const wmEvent * /*event*/)
{
  if (!garment_view_region_set(C) || CTX_wm_region_view3d(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Add seam allowances on the pattern board in a 3D View");
    return OPERATOR_CANCELLED;
  }
  allowance_tool = AllowanceTool();
  allowance_tool.active = true;
  allowance_tool.width_mm = RNA_float_get(op->ptr, "width");
  allowance_num_reset();
  WM_event_add_modal_handler(C, op);
  allowance_status(C);
  allowance_publish(C);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus garment_allowance_tool_modal(bContext *C,
                                                     wmOperator *op,
                                                     const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    allowance_end(C);
    return OPERATOR_CANCELLED;
  }
  GarmentDocument *document = scene->garment;
  AllowanceTool &tool = allowance_tool;
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  if (ISMOUSE(event->type) || ISMOUSE_BUTTON(event->type)) {
    tool.mval = float2(event->mval[0], event->mval[1]);
  }
  wmOperatorStatus status = OPERATOR_RUNNING_MODAL;
  bool ended = false;

  if (event->val == KM_PRESS &&
      !ELEM(event->type, EVT_ESCKEY, EVT_RETKEY, EVT_PADENTER, EVT_DELKEY, EVT_XKEY) &&
      handleNumInput(C, &tool.num, event))
  {
    tool.typing = hasNumInput(&tool.num);
    allowance_hover(C, document, pieces);
  }
  else {
    switch (event->type) {
      case MOUSEMOVE:
        allowance_hover(C, document, pieces);
        break;
      case LEFTMOUSE:
        allowance_hover(C, document, pieces);
        if (event->val == KM_PRESS && tool.on_edge) {
          allowance_apply(C, op, document, (event->modifier & KM_SHIFT) != 0, false);
          allowance_hover(C, document, pieces);
        }
        break;
      case EVT_RETKEY:
      case EVT_PADENTER:
        /* Enter keeps the typed width for the next clicks. */
        if (event->val == KM_PRESS && tool.typing) {
          tool.width_mm = allowance_typed_width();
          allowance_num_reset();
          allowance_hover(C, document, pieces);
        }
        break;
      case EVT_DELKEY:
      case EVT_XKEY:
        if (event->val == KM_PRESS && tool.on_edge && tool.has) {
          allowance_apply(C, op, document, false, true);
          allowance_hover(C, document, pieces);
        }
        break;
      case EVT_ESCKEY:
      case RIGHTMOUSE:
        if (event->val == KM_PRESS) {
          if (tool.typing) {
            allowance_num_reset();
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
  garment_board_pieces_release(document, pieces);
  if (ended) {
    allowance_end(C);
    return tool.added + tool.removed > 0 ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  allowance_publish(C);
  allowance_redraw(C);
  return status;
}

static void garment_allowance_tool_cancel(bContext *C, wmOperator * /*op*/)
{
  allowance_end(C);
}

void GARMENT_OT_allowance_tool(wmOperatorType *ot)
{
  ot->name = "Seam Allowance Tool";
  ot->idname = "GARMENT_OT_allowance_tool";
  ot->description =
      "Add seam allowances on the pattern board: click an outline edge, Shift+click for the "
      "whole piece, type a width; Delete removes the hovered edge's allowance";
  ot->invoke = garment_allowance_tool_invoke;
  ot->modal = garment_allowance_tool_modal;
  ot->cancel = garment_allowance_tool_cancel;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_BLOCKING;
  RNA_def_float(ot->srna,
                "width",
                GARMENT_ALLOWANCE_DEFAULT_MM,
                0.0f,
                GARMENT_ALLOWANCE_MAX_MM,
                "Width",
                "Width a click adds, in millimetres",
                0.0f,
                50.0f);
}

/** \} */

}  // namespace blender
