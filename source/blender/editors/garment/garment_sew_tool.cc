/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * The sewing tool on the pattern board, GARMENT_OT_sew.
 *
 * A seam has side A and side B, each a chain of directed spans; sewing pairs A's start with
 * B's start and A's end with B's end. The tool builds side A, then side B:
 *
 * - Segment sewing takes one segment per click: an edge up to its notches, walked from the
 *   end nearer the cursor. Over side B the preview follows the cursor's half of the segment,
 *   and Ctrl+B flips it.
 * - Free sewing takes a start click and an end click on one piece's outline, across corners,
 *   walked the way the cursor went. On side B a dot marks the end of A's length; the cursor
 *   snaps to it, and a typed length sets the end.
 *
 * Shift+click adds to the side and keeps it open; a plain click adds and closes it; Enter
 * closes it. A side added on from a shared end walks on from there. Esc drops the side being
 * built, Ctrl+Z steps back one span or one seam. A seam whose sides differ by more than
 * #GARMENT_SEW_EASE_TOL_MM is sewn pending: the panel sets it as ease or keeps it as an error.
 *
 * The board overlay draws what the tool holds through #garment_tool_overlay. This file does
 * not call Python.
 */

#include <cmath>
#include <cstdio>
#include <string>

#include "DNA_garment_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_userdef_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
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

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

enum { SEW_SEGMENT = 0, SEW_FREE = 1 };

/** Free sewing: the end snaps to the point at side A's length within this many pixels. */
constexpr float SEW_HINT_PX = 12.0f;
/** Free sewing: start points snap to corners within this many pixels. */
constexpr float SEW_CORNER_PX = 10.0f;
/** Free sewing: the walk direction is the way the cursor first goes this far round. */
constexpr double SEW_DIRECTION_MM = 8.0;
/** Free sewing: back within this of the start, the direction is undecided again. */
constexpr double SEW_RESET_MM = 3.0;
constexpr double SEW_ARROW_STEP_MM = 40.0;
constexpr double SEW_ARROW_MM = 7.0;

struct SewTool {
  bool active = false;
  int mode = SEW_SEGMENT;
  /** 0 builds side A, 1 builds side B. */
  int phase = 0;
  Vector<GarmentSeamSpan> sides[2];
  /** What a click would add to the side being built. */
  Vector<GarmentSeamSpan> preview;
  /** Segment sewing: Ctrl+B over a segment flips it until the cursor leaves the segment. */
  bool flip = false;
  GarmentSeamSpan flip_on;
  /* Free sewing. */
  bool free_started = false;
  int free_piece = 0;
  double free_s0 = 0.0;
  double free_last = 0.0;
  double free_track = 0.0;
  int free_dir = 0;
  bool cursor_valid = false;
  int cursor_piece = 0;
  double2 cursor_point;
  bool hint_valid = false;
  double2 hint_point;
  NumInput num;
  bool typing = false;
  /** Seams sewn in this run, for Ctrl+Z. */
  Vector<int> made;
  float2 mval = float2(0.0f);
};

static SewTool sew;

static Vector<GarmentSeamSpan> &sew_side()
{
  return sew.sides[sew.phase];
}

static void sew_free_reset()
{
  sew.free_started = false;
  sew.free_dir = 0;
  sew.free_track = 0.0;
  sew.hint_valid = false;
  sew.typing = false;
  initNumInput(&sew.num);
  sew.num.idx_max = 0;
  sew.num.unit_sys = USER_UNIT_NONE;
  sew.num.unit_type[0] = B_UNIT_NONE;
}

static bool same_segment(const GarmentSeamSpan &a, const GarmentSeamSpan &b)
{
  return a.piece_id == b.piece_id && a.entity_uid == b.entity_uid &&
         std::abs(a.interval_start - b.interval_start) < 1.0e-9 &&
         std::abs(a.interval_end - b.interval_end) < 1.0e-9;
}

/* -------------------------------------------------------------------- */
/** \name Hover
 * \{ */

static void sew_hover_segment(const bContext *C,
                              const GarmentDocument *document,
                              const Span<GarmentBoardPiece> pieces)
{
  sew.preview.clear();
  GarmentBoardPick pick;
  float mm_per_px = 0.0f;
  if (!garment_board_pick_bound(C, pieces, sew.mval, 0, pick, mm_per_px) ||
      pick.role != GARMENT_REF_OUTER)
  {
    return;
  }
  GarmentSeamSpan span;
  const Vector<GarmentSeamSpan> &side = sew_side();
  const bool found = side.is_empty() ?
                         BKE_garment_sew_segment(
                             document, pick.piece_id, pick.entity_uid, pick.t, span) :
                         BKE_garment_sew_segment_after(
                             document, side.last(), pick.piece_id, pick.entity_uid, pick.t, span);
  if (!found) {
    return;
  }
  if (!same_segment(span, sew.flip_on)) {
    sew.flip = false;
  }
  sew.flip_on = span;
  if (sew.flip) {
    span.direction = span.direction == GARMENT_CURVE_DIRECTION_FORWARD ?
                         GARMENT_CURVE_DIRECTION_REVERSE :
                         GARMENT_CURVE_DIRECTION_FORWARD;
  }
  sew.preview.append(span);
}

/** Signed distance from \a a to \a b round an outline of \a length, in (-length/2, length/2]. */
static double wrap_delta(const double a, const double b, const double length)
{
  double d = std::fmod(b - a, length);
  if (d > 0.5 * length) {
    d -= length;
  }
  else if (d <= -0.5 * length) {
    d += length;
  }
  return d;
}

static void sew_hover_free(const bContext *C,
                           const GarmentDocument *document,
                           const Span<GarmentBoardPiece> pieces)
{
  sew.preview.clear();
  sew.cursor_valid = false;
  sew.hint_valid = false;
  GarmentBoardPick pick;
  float mm_per_px = 0.0f;
  const int only = sew.free_started ? sew.free_piece : 0;
  if (!garment_board_pick_bound(C, pieces, sew.mval, only, pick, mm_per_px) ||
      pick.role != GARMENT_REF_OUTER)
  {
    if (!(sew.free_started && sew.typing)) {
      return;
    }
  }
  const int piece_id = sew.free_started ? sew.free_piece : pick.piece_id;
  GarmentOutline outline;
  if (!BKE_garment_outline(document, piece_id, outline)) {
    return;
  }
  double s = 0.0;
  const bool on_outline = pick.piece_id == piece_id &&
                          BKE_garment_outline_locate(outline, pick.entity_uid, pick.t, s);
  if (!sew.free_started) {
    if (!on_outline) {
      return;
    }
    /* Start points snap to the corners. */
    double best = SEW_CORNER_PX * mm_per_px;
    for (const GarmentOutline::Sample &sample : outline.samples) {
      const bool corner = &sample == &outline.samples.first() ||
                          sample.span != (&sample - 1)->span;
      if (corner && math::distance(sample.point, pick.point) < best) {
        best = math::distance(sample.point, pick.point);
        s = sample.s;
      }
    }
    int uid = 0;
    double t = 0.0;
    BKE_garment_outline_at(outline, s, uid, t, sew.cursor_point);
    sew.cursor_piece = piece_id;
    sew.cursor_valid = true;
    sew.free_last = s;
    return;
  }

  if (on_outline) {
    const double from_start = wrap_delta(sew.free_s0, s, outline.length);
    sew.free_track += wrap_delta(sew.free_last, s, outline.length);
    sew.free_last = s;
    if (std::abs(from_start) < SEW_RESET_MM) {
      sew.free_dir = 0;
      sew.free_track = 0.0;
    }
    else if (sew.free_dir == 0 && std::abs(sew.free_track) >= SEW_DIRECTION_MM) {
      sew.free_dir = sew.free_track > 0.0 ? 1 : -1;
    }
  }
  const int dir = sew.free_dir != 0 ? sew.free_dir : (sew.typing ? 1 : 0);
  if (dir == 0) {
    return;
  }
  double length = 0.0;
  if (on_outline) {
    length = dir > 0 ? std::fmod(s - sew.free_s0 + 2.0 * outline.length, outline.length) :
                       -std::fmod(sew.free_s0 - s + 2.0 * outline.length, outline.length);
  }
  /* Side B: the end of side A's length, which the cursor snaps to. */
  if (sew.phase == 1 && !sew.sides[0].is_empty()) {
    const double target = BKE_garment_spans_length(document, sew.sides[0]);
    if (target < outline.length) {
      int uid = 0;
      double t = 0.0;
      BKE_garment_outline_at(outline, sew.free_s0 + dir * target, uid, t, sew.hint_point);
      sew.hint_valid = true;
      if (on_outline && math::distance(sew.hint_point, pick.point) < SEW_HINT_PX * mm_per_px) {
        length = dir * target;
      }
    }
  }
  if (sew.typing && hasNumInput(&sew.num)) {
    float typed = 0.0f;
    applyNumInput(&sew.num, &typed);
    length = dir * std::min(double(std::abs(typed)), outline.length);
  }
  if (std::abs(length) > 1.0e-6) {
    sew.preview = BKE_garment_outline_walk(outline, sew.free_s0, length);
  }
}

static void sew_hover(const bContext *C, const Span<GarmentBoardPiece> pieces)
{
  const Scene *scene = CTX_data_scene(C);
  if (sew.mode == SEW_SEGMENT) {
    sew_hover_segment(C, scene->garment, pieces);
  }
  else {
    sew_hover_free(C, scene->garment, pieces);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Test channel
 *
 * The window manager's ID properties hold the tool's state, so a GUI test can check what the
 * tool shows without reading pixels: `garment_sew_state` is [running, mode, phase, spans in A,
 * spans in B, spans in the preview, first preview span's direction, free start placed, free
 * direction, side A's end marked, typing, seams made]; `garment_sew_lengths` is [A, B, preview,
 * marked end x, y].
 * \{ */

static void sew_publish(bContext *C, const GarmentDocument *document)
{
  wmWindowManager *wm = CTX_wm_manager(C);
  if (wm == nullptr) {
    return;
  }
  const int state[12] = {sew.active ? 1 : 0,
                         sew.mode,
                         sew.phase,
                         int(sew.sides[0].size()),
                         int(sew.sides[1].size()),
                         int(sew.preview.size()),
                         sew.preview.is_empty() ? 0 : sew.preview[0].direction,
                         sew.free_started ? 1 : 0,
                         sew.free_dir,
                         sew.hint_valid ? 1 : 0,
                         sew.typing ? 1 : 0,
                         int(sew.made.size())};
  const double lengths[5] = {
      document != nullptr ? BKE_garment_spans_length(document, sew.sides[0]) : 0.0,
      document != nullptr ? BKE_garment_spans_length(document, sew.sides[1]) : 0.0,
      document != nullptr ? BKE_garment_spans_length(document, sew.preview) : 0.0,
      sew.hint_point.x,
      sew.hint_point.y};
  IDProperty *group = IDP_EnsureProperties(&wm->id);
  IDP_ReplaceInGroup(group,
                     bke::idprop::create("garment_sew_state", Span<int>(state, 12)).release());
  IDP_ReplaceInGroup(
      group, bke::idprop::create("garment_sew_lengths", Span<double>(lengths, 5)).release());
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Overlay
 * \{ */

/** A chain with chevrons along it, a dot at its start and a bar at its end. */
static void overlay_chain(const GarmentDocument *document,
                          const Span<GarmentSeamSpan> spans,
                          const float4 &color,
                          GarmentToolOverlay &r_overlay)
{
  if (spans.is_empty()) {
    return;
  }
  for (const GarmentSeamSpan &span : spans) {
    GarmentToolLine line;
    line.piece_id = span.piece_id;
    line.points = BKE_garment_span_polyline(document, span);
    line.color = color;
    r_overlay.lines.append(std::move(line));
  }
  const double length = BKE_garment_spans_length(document, spans);
  const int count = std::max(1, int(length / SEW_ARROW_STEP_MM));
  for (int k = 0; k < count; k++) {
    const double s = length * (k + 0.5) / count;
    int piece_a = 0;
    int piece_b = 0;
    const double2 a = BKE_garment_spans_point_at(document, spans, s - 0.5 * SEW_ARROW_MM, piece_a);
    const double2 b = BKE_garment_spans_point_at(document, spans, s + 0.5 * SEW_ARROW_MM, piece_b);
    if (piece_a != piece_b || !(math::distance(a, b) > 1.0e-9)) {
      continue;
    }
    const double2 along = math::normalize(b - a);
    const double2 across(-along.y, along.x);
    for (const double sign : {1.0, -1.0}) {
      GarmentToolLine chevron;
      chevron.piece_id = piece_a;
      chevron.points = {a + across * (sign * 0.6 * SEW_ARROW_MM), b};
      chevron.color = color;
      chevron.thick = false;
      r_overlay.lines.append(std::move(chevron));
    }
  }
  GarmentToolDot start;
  start.piece_id = spans.first().piece_id;
  start.point = BKE_garment_span_point(document, spans.first(), 0.0);
  start.color = color;
  r_overlay.dots.append(start);
  GarmentToolDot end;
  end.piece_id = spans.last().piece_id;
  end.point = BKE_garment_span_point(document, spans.last(), 1.0);
  const double2 before = BKE_garment_span_point(document, spans.last(), 0.95);
  const double2 along = math::distance(before, end.point) > 1.0e-9 ?
                            math::normalize(end.point - before) :
                            double2(1.0, 0.0);
  end.bar = true;
  end.across = double2(-along.y, along.x);
  end.color = color;
  r_overlay.dots.append(end);
}

static bool sew_overlay(const GarmentDocument *document, GarmentToolOverlay &r_overlay)
{
  if (!sew.active || document == nullptr) {
    return false;
  }
  const float3 rgb = BKE_garment_seam_color(document->next_seam_id);
  const float4 color(rgb.x, rgb.y, rgb.z, 1.0f);
  const float4 faded(rgb.x, rgb.y, rgb.z, 0.55f);
  overlay_chain(document, sew.sides[0], color, r_overlay);
  overlay_chain(document, sew.sides[1], color, r_overlay);
  overlay_chain(document, sew.preview, faded, r_overlay);

  if (sew.mode == SEW_FREE && !sew.free_started && sew.cursor_valid) {
    GarmentToolDot dot;
    dot.piece_id = sew.cursor_piece;
    dot.point = sew.cursor_point;
    dot.color = faded;
    r_overlay.dots.append(dot);
  }
  if (sew.hint_valid) {
    GarmentToolDot hint;
    hint.piece_id = sew.free_piece;
    hint.point = sew.hint_point;
    hint.color = float4(0.15f, 0.75f, 1.0f, 1.0f);
    r_overlay.dots.append(hint);
  }

  /* Side B as it would be: the spans so far and the preview. */
  const Vector<GarmentSeamSpan> &a = sew.sides[0];
  Vector<GarmentSeamSpan> b = sew.sides[1];
  if (sew.phase == 1) {
    b.extend(sew.preview);
  }
  const double length_a = BKE_garment_spans_length(document, a) +
                          (sew.phase == 0 ? BKE_garment_spans_length(document, sew.preview) : 0.0);
  char text[160];
  if (sew.phase == 0) {
    SNPRINTF(text, "A %.1f mm", length_a);
  }
  else {
    const double length_b = BKE_garment_spans_length(document, b);
    const double delta = length_a - length_b;
    SNPRINTF(text, "A %.1f / B %.1f / Δ %+.1f mm", length_a, length_b, delta);
    r_overlay.text_warn = !b.is_empty() && std::abs(delta) > GARMENT_SEW_EASE_TOL_MM;
    /* Start to start, middle to middle, end to end: crossed lines show a twisted seam. */
    if (!a.is_empty() && !b.is_empty()) {
      const double length_bb = BKE_garment_spans_length(document, b);
      for (const double f : {0.0, 0.5, 1.0}) {
        GarmentToolLink link;
        link.a = BKE_garment_spans_point_at(document, a, f * length_a, link.piece_a);
        link.b = BKE_garment_spans_point_at(document, b, f * length_bb, link.piece_b);
        link.color = faded;
        r_overlay.links.append(link);
      }
    }
  }
  r_overlay.text = text;
  if (sew.typing) {
    char typed[NUM_STR_REP_LEN];
    UnitSettings unit = {};
    outputNumInput(&sew.num, typed, unit);
    r_overlay.text += std::string(IFACE_("  长度 ")) + typed;
  }
  r_overlay.cursor = sew.mval;
  return true;
}

bool garment_tool_overlay(const GarmentDocument *document, GarmentToolOverlay &r_overlay)
{
  r_overlay = GarmentToolOverlay();
  return sew_overlay(document, r_overlay) || garment_seam_edit_overlay(document, r_overlay) ||
         garment_notch_tool_overlay(document, r_overlay) ||
         garment_allowance_tool_overlay(document, r_overlay) ||
         garment_dart_tool_overlay(document, r_overlay) ||
         garment_grain_tool_overlay(document, r_overlay);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operator
 * \{ */

static void sew_status(bContext *C)
{
  const char *side = sew.phase == 0 ? "A" : "B";
  char text[256];
  if (sew.mode == SEW_SEGMENT) {
    SNPRINTF(text,
             IFACE_("线段缝合 · %s 侧：单击一段（Shift+单击串段，回车结束这一侧）· Ctrl+B 翻转 · "
                    "Esc 取消这一侧 · Ctrl+Z 撤回"),
             side);
  }
  else if (!sew.free_started) {
    SNPRINTF(text, IFACE_("自由缝合 · %s 侧：单击起点 · Esc 取消 · Ctrl+Z 撤回"), side);
  }
  else {
    SNPRINTF(text,
             IFACE_("自由缝合 · %s 侧：沿轮廓移动后单击终点（Shift 继续这一侧）· 输入数字定长度 · "
                    "Ctrl+B 换方向 · Esc 取消起点"),
             side);
  }
  ED_workspace_status_text(C, text);
}

static void sew_redraw(bContext *C)
{
  if (ARegion *region = CTX_wm_region(C)) {
    ED_region_tag_redraw(region);
  }
}

static void sew_finish(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  double delta = 0.0;
  char message[256] = {};
  const double length_a = BKE_garment_spans_length(scene->garment, sew.sides[0]);
  const double length_b = BKE_garment_spans_length(scene->garment, sew.sides[1]);
  const int seam_id = BKE_garment_seam_sew(
      scene->garment, sew.sides[0], sew.sides[1], &delta, message, sizeof(message));
  if (seam_id == 0) {
    BKE_report(op->reports, RPT_ERROR, message);
    sew.sides[1].clear();
    return;
  }
  sew.made.append(seam_id);
  if (std::abs(delta) > GARMENT_SEW_EASE_TOL_MM) {
    BKE_reportf(
        op->reports,
        RPT_WARNING,
        IFACE_(
            "缝 %d：A %.1f / B %.1f / 差 %+.1f mm，超过 %.0f mm，待在面板中设为吃势或保留为误差"),
        seam_id,
        length_a,
        length_b,
        delta,
        GARMENT_SEW_EASE_TOL_MM);
  }
  else {
    BKE_reportf(op->reports,
                RPT_INFO,
                IFACE_("缝 %d：A %.1f / B %.1f / 差 %+.1f mm"),
                seam_id,
                length_a,
                length_b,
                delta);
  }
  ED_undo_push(C, "Sew Seam");
  sew.sides[0].clear();
  sew.sides[1].clear();
  sew.phase = 0;
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
}

/** Add the preview to the side being built; a plain click closes the side. */
static void sew_click(bContext *C,
                      wmOperator *op,
                      const Span<GarmentBoardPiece> pieces,
                      const bool shift)
{
  if (sew.mode == SEW_FREE && !sew.free_started) {
    if (!sew.cursor_valid) {
      return;
    }
    /* Hover left the snapped start's walk position in #free_last. */
    sew.free_started = true;
    sew.free_piece = sew.cursor_piece;
    sew.free_s0 = sew.free_last;
    sew.free_track = 0.0;
    sew.free_dir = 0;
    return;
  }
  if (sew.preview.is_empty()) {
    return;
  }
  sew_side().extend(sew.preview);
  BKE_garment_spans_merge(sew_side());
  sew.preview.clear();
  sew.flip = false;
  sew_free_reset();
  if (shift) {
    return;
  }
  if (sew.phase == 0) {
    sew.phase = 1;
  }
  else {
    sew_finish(C, op);
  }
  sew_hover(C, pieces);
}

static void sew_step_back(bContext *C, wmOperator *op)
{
  if (sew.typing) {
    sew_free_reset();
    sew.free_started = true;
    return;
  }
  if (sew.free_started) {
    sew_free_reset();
    return;
  }
  if (!sew_side().is_empty()) {
    sew_side().remove_last();
    return;
  }
  if (sew.phase == 1) {
    sew.phase = 0;
    return;
  }
  if (!sew.made.is_empty()) {
    Scene *scene = CTX_data_scene(C);
    char message[256] = {};
    const int seam_id = sew.made.pop_last();
    if (BKE_garment_seam_delete(scene->garment, seam_id, message, sizeof(message))) {
      BKE_reportf(op->reports, RPT_INFO, IFACE_("撤回缝 %d"), seam_id);
      ED_undo_push(C, "Unsew Seam");
      WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
    }
  }
}

/** Esc: drop what is being placed, then the side, then end the tool. True when it ends. */
static bool sew_cancel_step()
{
  if (sew.typing) {
    const bool started = sew.free_started;
    sew_free_reset();
    sew.free_started = started;
    return false;
  }
  if (sew.free_started) {
    sew_free_reset();
    return false;
  }
  if (!sew_side().is_empty()) {
    sew_side().clear();
    return false;
  }
  if (sew.phase == 1) {
    sew.phase = 0;
    sew.sides[0].clear();
    return false;
  }
  return true;
}

static void sew_end(bContext *C)
{
  sew.active = false;
  sew.sides[0].clear();
  sew.sides[1].clear();
  sew.preview.clear();
  ED_workspace_status_text(C, nullptr);
  sew_publish(C, nullptr);
  sew_redraw(C);
}

static wmOperatorStatus garment_sew_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  if (!garment_view_region_set(C) || CTX_wm_region_view3d(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Sew on the pattern board in a 3D View");
    return OPERATOR_CANCELLED;
  }
  sew = SewTool();
  sew.active = true;
  sew.mode = RNA_enum_get(op->ptr, "mode");
  sew_free_reset();
  WM_event_add_modal_handler(C, op);
  sew_status(C);
  sew_publish(C, CTX_data_scene(C)->garment);
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus garment_sew_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    sew_end(C);
    return OPERATOR_CANCELLED;
  }
  Vector<GarmentBoardPiece> pieces;
  garment_board_pieces(C, pieces);
  /* Keys do not move the cursor: a key event's position is whatever sent it. */
  if (ISMOUSE(event->type) || ISMOUSE_BUTTON(event->type)) {
    sew.mval = float2(event->mval[0], event->mval[1]);
  }
  wmOperatorStatus status = OPERATOR_RUNNING_MODAL;
  bool ended = false;

  /* Free sewing takes a typed length while the end is being placed. */
  if (sew.mode == SEW_FREE && sew.free_started && event->type != EVT_MODAL_MAP &&
      event->val == KM_PRESS && handleNumInput(C, &sew.num, event))
  {
    sew.typing = hasNumInput(&sew.num);
    sew_hover(C, pieces);
  }
  else if (event->type == EVT_MODAL_MAP) {
    switch (event->val) {
      case GARMENT_SEW_KM_CANCEL:
        ended = sew_cancel_step();
        break;
      case GARMENT_SEW_KM_CONFIRM:
        if (sew.typing) {
          sew_click(C, op, pieces, false);
        }
        else if (!sew_side().is_empty()) {
          if (sew.phase == 0) {
            sew.phase = 1;
          }
          else {
            sew_finish(C, op);
          }
        }
        break;
      case GARMENT_SEW_KM_FLIP:
        if (sew.mode == SEW_FREE && sew.free_started) {
          sew.free_dir = sew.free_dir != 0 ? -sew.free_dir : 1;
        }
        else if (!sew.preview.is_empty()) {
          sew.flip = !sew.flip;
        }
        else if (!sew_side().is_empty()) {
          BKE_garment_spans_reverse(sew_side());
        }
        break;
      case GARMENT_SEW_KM_STEP_BACK:
        sew_step_back(C, op);
        break;
      default:
        break;
    }
    if (!ended) {
      sew_hover(C, pieces);
    }
  }
  else {
    switch (event->type) {
      case MOUSEMOVE:
        sew_hover(C, pieces);
        break;
      case LEFTMOUSE:
        if (event->val == KM_PRESS) {
          sew_hover(C, pieces);
          sew_click(C, op, pieces, (event->modifier & KM_SHIFT) != 0);
        }
        break;
      case RIGHTMOUSE:
        if (event->val == KM_PRESS) {
          if (sew.mode == SEW_FREE && sew.free_started && !sew.typing) {
            /* Type the length of this stretch. */
            sew.typing = true;
          }
          else {
            ended = sew_cancel_step();
          }
          sew_hover(C, pieces);
        }
        break;
      default:
        /* View navigation and everything else the tool does not use. */
        status = OPERATOR_PASS_THROUGH;
        break;
    }
  }
  if (ended) {
    garment_board_pieces_release(scene->garment, pieces);
    const bool made = !sew.made.is_empty();
    sew_end(C);
    return made ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  sew_status(C);
  /* Lengths are measured on the sketches, so before they are released. */
  sew_publish(C, scene->garment);
  garment_board_pieces_release(scene->garment, pieces);
  sew_redraw(C);
  return status;
}

static void garment_sew_cancel(bContext *C, wmOperator * /*op*/)
{
  sew_end(C);
}

void GARMENT_OT_sew(wmOperatorType *ot)
{
  static const EnumPropertyItem mode_items[] = {
      {SEW_SEGMENT,
       "SEGMENT",
       0,
       "线段缝合",
       "One segment of an edge per click, up to its notches"},
      {SEW_FREE, "FREE", 0, "自由缝合", "Any stretch of a piece's outline between two clicks"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Sew";
  ot->idname = "GARMENT_OT_sew";
  ot->description =
      "Sew on the pattern board: pick side A, then side B; their starts meet, their ends meet";
  ot->invoke = garment_sew_invoke;
  ot->modal = garment_sew_modal;
  ot->cancel = garment_sew_cancel;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_BLOCKING;
  RNA_def_enum(ot->srna, "mode", mode_items, SEW_SEGMENT, "Mode", "How a side is picked");
}

/** \} */

}  // namespace blender
