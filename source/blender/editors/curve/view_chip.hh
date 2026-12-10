/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * View chips: small labels drawn in the viewport at a point of the model, which a click cycles or
 * edits. One look and one hit test for every
 * place that shows them: the gizmo group on construction history in object mode, and modal tools
 * such as the sketch session that do their own event handling.
 */

#pragma once

#include "BLI_math_vector_types.hh"
#include "BLI_span.hh"
#include "BLI_vector.hh"

namespace blender {

struct Main;
struct Object;
struct wmGizmoMapType;
struct wmOperatorType;
struct bContext;

enum ViewChipStyle {
  VIEW_CHIP_G0 = 0,
  VIEW_CHIP_G1 = 1,
  VIEW_CHIP_G2 = 2,
  VIEW_CHIP_G3 = 3,
  /** A number, a size of a construction step or a sketch dimension. */
  VIEW_CHIP_VALUE = 4,
  /** An action on several chips, such as "every edge". */
  VIEW_CHIP_ACTION = 5,
};

/** What a chip edits, for the operator a click runs. */
enum ViewChipKind {
  /** The continuity of one input of a patch step. */
  VIEW_CHIP_PATCH_INPUT = 0,
  /** Every input of a patch step that can change, to the next level of the first. */
  VIEW_CHIP_PATCH_ALL = 1,
  /** The continuity at the first or the second edge of a blend step. */
  VIEW_CHIP_BLEND_A = 2,
  VIEW_CHIP_BLEND_B = 3,
  /** The end condition at the first or the last profile of a loft or sweep step. */
  VIEW_CHIP_LOFT_START = 4,
  VIEW_CHIP_LOFT_END = 5,
  /** A named size of a step: radius, depth, angle, count. */
  VIEW_CHIP_DIM_RADIUS = 6,
  VIEW_CHIP_DIM_DEPTH = 7,
  VIEW_CHIP_DIM_ANGLE = 8,
  VIEW_CHIP_DIM_COUNT = 9,
  /**
   * One edge of the hole of the last sheet patch, still adjustable: a click runs that patch again
   * with the edge at the next level (Blender's redo) while the patch is still open.
   */
  VIEW_CHIP_SHEET_EDGE = 10,
  /** The continuity of a match step, on the matched edge. */
  VIEW_CHIP_MATCH = 11,
  /** The continuity of a continuity link (#ViewChip.index is its record on the active surface). */
  VIEW_CHIP_LINK = 12,
  /** One hole edge of a sheet patch kept as a construction step (#CU_HIST_SHEET_PATCH). */
  VIEW_CHIP_SHEET_STEP_EDGE = 13,
};

struct ViewChip {
  float3 anchor{0.0f, 0.0f, 0.0f};
  char text[32] = "";
  int style = VIEW_CHIP_G0;
  /** Gray, and a click only says why. */
  bool enabled = true;
  /** Drawn with a red rim: the result is off what was asked. */
  bool warn = false;
  /**
   * Measured along the edge, shown on hover: the largest distance, normal angle (radians),
   * curvature difference and curvature-rate difference (#EdSeamDeviation); -1 where not measured.
   */
  float dev[4] = {-1.0f, -1.0f, -1.0f, -1.0f};
  /** The tolerance of each of `dev`, from the seam measure. */
  float dev_tol[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  /** The largest angle at the ends where the faces disagree, left out of `dev[1]`; -1 for none. */
  float dev_corner = -1.0f;
  /** The length of the measured edge. */
  float dev_len = 0.0f;
  /** The level the measurement is judged at; -1 when nothing was measured. */
  int dev_level = -1;
  /** The highest level the measurement meets, -1 when not even G0. */
  int dev_met = -1;
  int kind = VIEW_CHIP_PATCH_INPUT;
  int step_id = 0;
  int index = 0;
};

/** How a chip is drawn: its style and state, and for chips a tool draws itself (sketch dimensions)
 * a text color and an open value field. */
struct ViewChipLook {
  int style = VIEW_CHIP_G0;
  bool enabled = true;
  bool hot = false;
  bool warn = false;
  /** The text in this color instead of the style's; alpha 0 keeps the style's. */
  float text_color[4] = {0.0f, 0.0f, 0.0f, 0.0f};
  /** An open value field: light, with a blue rim and a caret after `caret` characters (-1: at the end). */
  bool editing = false;
  int caret = -1;
  /**
   * A value measured from the model rather than set by the user, as a sketch's reference dimension:
   * the field is left unfilled, so it reads as "read", not "type here", the way drawings mark a
   * reference size.
   */
  bool measured = false;
};

/** The size in pixels of a chip with \a text; an open value field is at least a little wider. */
float2 ED_view_chip_size(const char *text, bool editing = false);
/** Draw a chip centered at \a center, in region pixel space. */
void ED_view_chip_draw(const float2 &center, const char *text, int style, bool enabled, bool hot, bool warn);
void ED_view_chip_draw_look(const float2 &center, const char *text, const ViewChipLook &look);
/** \a mval on the chip centered at \a center. */
bool ED_view_chip_hit(const float2 &center, const char *text, const float2 &mval);

/** Where the delete button (a small ×) of the chip centered at \a center goes: its top right corner. */
float2 ED_view_chip_close_center(const float2 &center, const char *text);
/** Draw a delete button centered at \a center, in region pixel space. */
void ED_view_chip_draw_close(const float2 &center, bool hot);
/** \a mval on the delete button centered at \a center. */
bool ED_view_chip_close_hit(const float2 &center, const float2 &mval);
/**
 * The lines of the box a measured chip shows on hover: distance, normal angle, curvature and
 * curvature-rate difference against their tolerances. \a r_bad marks a line over its tolerance at
 * the chip's level, \a r_extra one above that level, shown for information. \return How many lines.
 */
int ED_view_chip_info(const ViewChip &chip, char r_lines[4][64], bool r_bad[4], bool r_extra[4]);
/** Draw the box of #ED_view_chip_info under the chip centered at \a center. */
void ED_view_chip_draw_info(const float2 &center, const ViewChip &chip);
/** Move chip centers apart so their boxes do not overlap, keeping their order. */
void ED_view_chips_spread(Span<const char *> texts, MutableSpan<float2> centers);

/** Chips for the construction steps whose result is \a ob. */
void ED_view_chips_history(Main *bmain, const Object *ob, Vector<ViewChip> &r_chips);
/** Chips on the edges of \a ob held by continuity links. */
void ED_view_chips_links(Main *bmain, const Object *ob, Vector<ViewChip> &r_chips);
/** Chips on the hole edges of the last sheet patch of \a ob, while it can be adjusted. */
void ED_view_chips_sheet_patch(const bContext *C, const Object *ob, Vector<ViewChip> &r_chips);

/** The text of continuity \a level, for a chip. */
const char *ED_view_chip_level_text(int level);

void ED_curve_view_chips_register(wmGizmoMapType *gzmap_type);
void SURFACE_OT_history_chip(wmOperatorType *ot);

}  // namespace blender
