/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * View chips, see view_chip.hh. In object mode a gizmo group shows the chips of the construction
 * steps whose result is the active object: the continuity of each edge of a patch, of the two
 * edges of a blend, the end conditions of a loft or a sweep, and the named sizes of a step. A
 * click runs #SURFACE_OT_history_chip, which changes the step and replays the history.
 */

#include <algorithm>
#include <cmath>
#include <cstring>
#include <string>

#include "MEM_guardedalloc.h"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"
#include "DNA_windowmanager_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_rect.hh"
#include "BLI_string.hh"

#include "BKE_context.hh"
#include "BKE_idprop.hh"
#include "BKE_global.hh"
#include "BKE_main.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"
#include "BKE_unit.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "GPU_state.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_interface.hh"
#include "UI_resources.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_numinput.hh"
#include "ED_object.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_undo.hh"
#include "ED_view3d.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"
#include "view_chip.hh"

namespace blender {

/* -------------------------------------------------------------------- */
/** \name Drawing and hits
 * \{ */

static constexpr float CHIP_FONT = 11.0f;

const char *ED_view_chip_level_text(int level)
{
  static const char *texts[5] = {"G0", "G1", "G2", "G3", "G4"};
  return texts[std::clamp(level, 0, 4)];
}

float2 ED_view_chip_size(const char *text, const bool editing)
{
  const int font = BLF_default();
  BLF_size(font, CHIP_FONT * UI_SCALE_FAC);
  const float w = BLF_width(font, text, strlen(text));
  /* An open field has room to type into. */
  const float least = (editing ? 60.0f : 22.0f) * UI_SCALE_FAC;
  return float2(std::max(w + (editing ? 16.0f : 10.0f) * UI_SCALE_FAC, least), (editing ? 18.0f : 16.0f) * UI_SCALE_FAC);
}

static void chip_colors(int style, bool enabled, bool hot, float r_fill[4], float r_text[4])
{
  /* G0 gray, G1 blue, G2 green, G3 purple, as the continuity check draws them. */
  static const float fills[6][3] = {
      {0.38f, 0.38f, 0.40f},
      {0.20f, 0.42f, 0.78f},
      {0.18f, 0.60f, 0.30f},
      {0.55f, 0.30f, 0.70f},
      {0.22f, 0.22f, 0.24f},
      {0.70f, 0.50f, 0.15f},
  };
  const float *f = fills[std::clamp(style, 0, 5)];
  const float lift = hot ? 0.15f : 0.0f;
  for (int i = 0; i < 3; i++) {
    r_fill[i] = std::min(f[i] + lift, 1.0f);
  }
  r_fill[3] = enabled ? 0.92f : 0.45f;
  const float t = enabled ? 1.0f : 0.65f;
  r_text[0] = r_text[1] = r_text[2] = t;
  r_text[3] = 1.0f;
}

void ED_view_chip_draw_look(const float2 &center, const char *text, const ViewChipLook &look)
{
  const float px = UI_SCALE_FAC;
  const float2 size = ED_view_chip_size(text, look.editing);
  rctf rect;
  BLI_rctf_init(&rect, center.x - 0.5f * size.x, center.x + 0.5f * size.x, center.y - 0.5f * size.y,
                center.y + 0.5f * size.y);
  float fill[4], col[4];
  chip_colors(look.style, look.enabled, look.hot, fill, col);
  if (look.text_color[3] > 0.0f) {
    copy_v4_v4(col, look.text_color);
  }
  float outline[4] = {0.08f, 0.08f, 0.08f, 0.9f};
  float rim = 1.0f;
  if (look.editing) {
    /* A light field with a blue rim, as the number field of a Blender panel. */
    copy_v4_fl4(fill, 0.94f, 0.94f, 0.95f, 1.0f);
    copy_v4_fl4(outline, 0.32f, 0.6f, 1.0f, 1.0f);
    copy_v4_fl4(col, 0.08f, 0.08f, 0.1f, 1.0f);
    rim = 1.5f;
  }
  else if (look.warn) {
    copy_v4_fl4(outline, 0.95f, 0.20f, 0.20f, 0.9f);
    rim = 2.0f;
  }
  else if (look.measured) {
    /* A value read off the model, not typed: an unfilled field. The rim carries the text's own
     * color, so a measured value keeps the gray a reference dimension has. */
    fill[3] = 0.0f;
    copy_v4_v4(outline, col);
    outline[3] = 0.55f;
    rim = 1.0f;
  }
  GPU_blend(GPU_BLEND_ALPHA);
  ui::draw_roundbox_corner_set(ui::CNR_ALL);
  ui::draw_roundbox_4fv_ex(&rect, fill, nullptr, 0.0f, outline, rim * px, (look.editing ? 3.0f * px : 0.5f * size.y));
  const int font = BLF_default();
  BLF_size(font, CHIP_FONT * px);
  BLF_color4fv(font, col);
  const size_t len = strlen(text);
  const float w = BLF_width(font, text, len);
  const float x = center.x - 0.5f * w;
  BLF_position(font, x, center.y - 0.35f * CHIP_FONT * px, 0.0f);
  BLF_draw(font, text, len);
  if (look.editing) {
    const size_t cur = (look.caret < 0) ? len : std::min(size_t(look.caret), len);
    const float cx = x + BLF_width(font, text, cur) + 1.0f * px;
    rctf caret;
    BLI_rctf_init(&caret, cx, cx + 1.0f * px, center.y - 6.0f * px, center.y + 6.0f * px);
    const float dark[4] = {0.1f, 0.1f, 0.12f, 1.0f};
    ui::draw_roundbox_corner_set(ui::CNR_NONE);
    ui::draw_roundbox_4fv(&caret, true, 0.0f, dark);
  }
  GPU_blend(GPU_BLEND_NONE);
}

void ED_view_chip_draw(const float2 &center, const char *text, int style, bool enabled, bool hot, bool warn)
{
  ViewChipLook look;
  look.style = style;
  look.enabled = enabled;
  look.hot = hot;
  look.warn = warn;
  ED_view_chip_draw_look(center, text, look);
}

/** Half the size of a delete button. */
static constexpr float CHIP_CLOSE_HALF = 6.0f;

float2 ED_view_chip_close_center(const float2 &center, const char *text)
{
  const float2 size = ED_view_chip_size(text);
  return center + float2(0.5f * size.x + 3.0f * UI_SCALE_FAC, 0.5f * size.y + 1.0f * UI_SCALE_FAC);
}

void ED_view_chip_draw_close(const float2 &center, const bool hot)
{
  const float px = UI_SCALE_FAC;
  const float h = CHIP_CLOSE_HALF * px;
  rctf rect;
  BLI_rctf_init(&rect, center.x - h, center.x + h, center.y - h, center.y + h);
  const float fill[4] = {hot ? 0.85f : 0.35f, hot ? 0.25f : 0.12f, hot ? 0.25f : 0.14f, 0.95f};
  GPU_blend(GPU_BLEND_ALPHA);
  ui::draw_roundbox_corner_set(ui::CNR_ALL);
  ui::draw_roundbox_4fv(&rect, true, 2.0f * px, fill);
  /* The cross as text: the same font on every screen scale. */
  const int font = BLF_default();
  BLF_size(font, CHIP_FONT * px);
  const float white[4] = {1.0f, 1.0f, 1.0f, 1.0f};
  BLF_color4fv(font, white);
  const char *cross = "×";
  const float w = BLF_width(font, cross, strlen(cross));
  BLF_position(font, center.x - 0.5f * w, center.y - 0.35f * CHIP_FONT * px, 0.0f);
  BLF_draw(font, cross, strlen(cross));
  GPU_blend(GPU_BLEND_NONE);
}

bool ED_view_chip_close_hit(const float2 &center, const float2 &mval)
{
  const float half = (CHIP_CLOSE_HALF + 1.0f) * UI_SCALE_FAC;
  return std::fabs(mval.x - center.x) <= half && std::fabs(mval.y - center.y) <= half;
}

int ED_view_chip_info(const ViewChip &chip, char r_lines[4][64], bool r_bad[4], bool r_extra[4])
{
  if (chip.dev_level < 0 || chip.dev[0] < 0.0f) {
    return 0;
  }
  /* The tolerances are the seam measure's: the curve's seam tolerance and the roles' length. */
  const float *tol = chip.dev_tol;
  int n = 0;
  for (int k = 0; k < 4; k++) {
    if (chip.dev[k] < 0.0f) {
      continue;
    }
    const bool extra = k > chip.dev_level;
    r_extra[n] = extra;
    r_bad[n] = !extra && chip.dev[k] > tol[k];
    switch (k) {
      case 0:
        if (extra) {
          SNPRINTF(r_lines[n], "位置差 %.2g", chip.dev[0]);
        }
        else {
          SNPRINTF(r_lines[n], "位置差 %.2g / %.2g", chip.dev[0], tol[0]);
        }
        break;
      case 1:
        if (extra) {
          SNPRINTF(r_lines[n], "法向差 %.3f°", RAD2DEGF(chip.dev[1]));
        }
        else {
          SNPRINTF(r_lines[n], "法向差 %.3f° / %.2f°", RAD2DEGF(chip.dev[1]), RAD2DEGF(tol[1]));
        }
        if (chip.dev_corner >= 0.0f) {
          /* The ends where the faces disagree are not judged: say how far they are off. */
          const size_t len = strlen(r_lines[n]);
          BLI_snprintf(r_lines[n] + len, 64 - len, "，角上 %.1f°", RAD2DEGF(chip.dev_corner));
        }
        break;
      case 2:
        if (extra) {
          SNPRINTF(r_lines[n], "曲率差 %.2g", chip.dev[2]);
        }
        else {
          SNPRINTF(r_lines[n], "曲率差 %.2g / %.2g", chip.dev[2], tol[2]);
        }
        break;
      default:
        if (extra) {
          SNPRINTF(r_lines[n], "曲率变化率差 %.2g", chip.dev[3]);
        }
        else {
          SNPRINTF(r_lines[n], "曲率变化率差 %.2g / %.2g", chip.dev[3], tol[3]);
        }
        break;
    }
    n++;
  }
  return n;
}


void ED_view_chip_draw_info(const float2 &center, const ViewChip &chip)
{
  char lines[4][64];
  bool bad[4], extra[4];
  const int n = ED_view_chip_info(chip, lines, bad, extra);
  if (n == 0) {
    return;
  }
  const int font = BLF_default();
  BLF_size(font, CHIP_FONT * UI_SCALE_FAC);
  const float line_h = 14.0f * UI_SCALE_FAC;
  const float pad = 5.0f * UI_SCALE_FAC;
  float width = 0.0f;
  for (int i = 0; i < n; i++) {
    width = std::max(width, BLF_width(font, lines[i], strlen(lines[i])));
  }
  const float2 chip_size = ED_view_chip_size(chip.text);
  const float left = center.x - 0.5f * chip_size.x;
  const float top = center.y - 0.5f * chip_size.y - 3.0f * UI_SCALE_FAC;
  rctf rect;
  BLI_rctf_init(&rect, left, left + width + 2.0f * pad, top - float(n) * line_h - 2.0f * pad, top);
  const float fill[4] = {0.10f, 0.10f, 0.11f, 0.88f};
  const float outline[4] = {0.0f, 0.0f, 0.0f, 0.9f};
  GPU_blend(GPU_BLEND_ALPHA);
  ui::draw_roundbox_corner_set(ui::CNR_ALL);
  ui::draw_roundbox_4fv_ex(&rect, fill, nullptr, 0.0f, outline, UI_SCALE_FAC, 4.0f * UI_SCALE_FAC);
  for (int i = 0; i < n; i++) {
    /* Over its tolerance red, within it white, above the chip's level gray. */
    const float red[4] = {1.0f, 0.42f, 0.38f, 1.0f};
    const float white[4] = {0.92f, 0.92f, 0.92f, 1.0f};
    const float gray[4] = {0.6f, 0.6f, 0.6f, 1.0f};
    BLF_color4fv(font, bad[i] ? red : extra[i] ? gray : white);
    BLF_position(font, left + pad, top - pad - float(i + 1) * line_h + 0.3f * line_h, 0.0f);
    BLF_draw(font, lines[i], strlen(lines[i]));
  }
  GPU_blend(GPU_BLEND_NONE);
}

bool ED_view_chip_hit(const float2 &center, const char *text, const float2 &mval)
{
  const float2 size = ED_view_chip_size(text) + float2(4.0f * UI_SCALE_FAC);
  return std::fabs(mval.x - center.x) <= 0.5f * size.x && std::fabs(mval.y - center.y) <= 0.5f * size.y;
}

void ED_view_chips_spread(Span<const char *> texts, MutableSpan<float2> centers)
{
  /* A few passes pushing overlapping pairs apart along the line between them. */
  const int n = int(centers.size());
  for (int pass = 0; pass < 8; pass++) {
    bool moved = false;
    for (int i = 0; i < n; i++) {
      for (int j = i + 1; j < n; j++) {
        const float2 si = ED_view_chip_size(texts[i]), sj = ED_view_chip_size(texts[j]);
        const float2 d = centers[j] - centers[i];
        const float ox = 0.5f * (si.x + sj.x) + 2.0f - std::fabs(d.x);
        const float oy = 0.5f * (si.y + sj.y) + 2.0f - std::fabs(d.y);
        if (ox <= 0.0f || oy <= 0.0f) {
          continue;
        }
        /* Apart vertically: chips are wider than tall. */
        const float push = 0.5f * oy + 0.5f;
        const float s = (d.y >= 0.0f) ? 1.0f : -1.0f;
        centers[i].y -= s * push;
        centers[j].y += s * push;
        moved = true;
      }
    }
    if (!moved) {
      break;
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Chips of construction history
 * \{ */

static Nurb *chip_out_nurb(const Object *ob)
{
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return nullptr;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  for (Nurb &nu : listbase_typed<Nurb>(cu->nurb)) {
    if (nu.pntsv > 1 && nu.bp != nullptr) {
      return &nu;
    }
  }
  return nullptr;
}

/** Where on result \a ob a chip near \a p goes: its nearest control point, in world space. */
static void chip_snap_to_result(const Object *ob, float3 &p)
{
  Nurb *nu = chip_out_nurb(ob);
  if (nu == nullptr) {
    return;
  }
  const float (*mat)[4] = ob->object_to_world().ptr();
  float best = FLT_MAX;
  float3 found = p;
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    float3 q;
    mul_v3_m4v3(q, mat, nu->bp[i].vec);
    const float d = math::distance_squared(q, p);
    if (d < best) {
      best = d;
      found = q;
    }
  }
  /* Between the boundary and the patch: a chip on the boundary sits on the edge they share. */
  p = math::interpolate(p, found, 0.15f);
}

/** The center of the result \a ob, for chips about the step as a whole. */
static bool chip_result_center(const Object *ob, float3 &r_center)
{
  Nurb *nu = chip_out_nurb(ob);
  if (nu == nullptr) {
    return false;
  }
  const float (*mat)[4] = ob->object_to_world().ptr();
  float3 sum(0.0f);
  const int n = nu->pntsu * nu->pntsv;
  for (int i = 0; i < n; i++) {
    float3 q;
    mul_v3_m4v3(q, mat, nu->bp[i].vec);
    sum += q;
  }
  r_center = sum / float(std::max(n, 1));
  return true;
}

/** What was measured along a chip's edge, judged at `level`: over a tolerance draws a red rim. */
static void chip_set_measured(ViewChip &chip, const EdSeamDeviation &dev, const int level)
{
  for (int k = 0; k < 4; k++) {
    chip.dev[k] = dev.value(k);
    chip.dev_tol[k] = dev.tol[k];
  }
  chip.dev_corner = dev.corner;
  chip.dev_len = dev.length;
  chip.dev_met = dev.level;
  chip.dev_level = std::clamp(level, 0, 3);
  char lines[4][64];
  bool bad[4], extra[4];
  const int n = ED_view_chip_info(chip, lines, bad, extra);
  for (int i = 0; i < n; i++) {
    chip.warn |= bad[i];
  }
}

static void chips_patch(const CurveHistStep &step, const Object *ob, Vector<ViewChip> &r_chips)
{
  float3 center;
  const bool have_center = chip_result_center(ob, center);
  int index = 0;
  int changeable = 0;
  int first_level = -1;
  for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
    EdSurfPick pick{nullptr, nullptr};
    float3 at;
    bool curve = false;
    if (ed_curve_history_input_pick(&in, pick) &&
        ED_patch_input_anchor(pick.ob, pick.nu, -1, have_center ? &center.x : nullptr, &at.x, &curve))
    {
      ViewChip chip;
      chip.anchor = at;
      const int level = curve ? 0 : std::clamp(int(in.continuity), 0, 2);
      STRNCPY(chip.text, ED_view_chip_level_text(level));
      chip.style = level;
      chip.enabled = !curve;
      chip.kind = VIEW_CHIP_PATCH_INPUT;
      chip.step_id = step.step_id;
      chip.index = index;
      EdSeamDeviation dev;
      if (ED_patch_input_deviation(pick.ob, pick.nu, -1, have_center ? &center.x : nullptr, const_cast<Object *>(ob),
                                   chip_out_nurb(ob), dev))
      {
        chip_set_measured(chip, dev, level);
      }
      r_chips.append(chip);
      if (!curve) {
        changeable++;
        if (first_level < 0) {
          first_level = level;
        }
      }
    }
    index++;
  }
  if (changeable >= 2 && have_center) {
    ViewChip all;
    all.anchor = center;
    SNPRINTF(all.text, "全部 %s", ED_view_chip_level_text((first_level + 1) % 3));
    all.style = VIEW_CHIP_ACTION;
    all.kind = VIEW_CHIP_PATCH_ALL;
    all.step_id = step.step_id;
    r_chips.append(all);
  }
}

static void chips_blend(const CurveHistStep &step, const Object *ob, Vector<ViewChip> &r_chips)
{
  float3 center;
  const bool have_center = chip_result_center(ob, center);
  int index = 0;
  for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
    if (index > 1) {
      break;
    }
    EdSurfPick pick{nullptr, nullptr};
    float3 at;
    bool curve = false;
    /* The side the step recorded, or the one nearest the blend for "auto". */
    const int side = (index == 0) ? step.param_operation : step.edge_id;
    if (ed_curve_history_input_pick(&in, pick) &&
        ED_patch_input_anchor(pick.ob, pick.nu, (side >= 0 && side < 4) ? side : -1,
                              have_center ? &center.x : nullptr, &at.x, &curve))
    {
      chip_snap_to_result(ob, at);
      ViewChip chip;
      chip.anchor = at;
      const int level = std::clamp(index == 0 ? step.param_profile : step.param_reverse, 0, 3);
      STRNCPY(chip.text, ED_view_chip_level_text(level));
      chip.style = level;
      chip.kind = (index == 0) ? VIEW_CHIP_BLEND_A : VIEW_CHIP_BLEND_B;
      chip.step_id = step.step_id;
      EdSeamDeviation dev;
      if (ED_patch_input_deviation(pick.ob, pick.nu, (side >= 0 && side < 4) ? side : -1,
                                   have_center ? &center.x : nullptr, const_cast<Object *>(ob), chip_out_nurb(ob), dev))
      {
        chip_set_measured(chip, dev, level);
      }
      r_chips.append(chip);
    }
    index++;
  }
}

/** A match: one chip where the result meets the target edge. */
static void chips_match(const CurveHistStep &step, const Object *ob, Vector<ViewChip> &r_chips)
{
  const CurveHistInput *target = static_cast<const CurveHistInput *>(BLI_findlink(&step.inputs, 1));
  float3 center;
  const bool have_center = chip_result_center(ob, center);
  EdSurfPick pick{nullptr, nullptr};
  float3 at;
  bool curve = false;
  const int side = step.param_reverse;
  if (target == nullptr || !ed_curve_history_input_pick(target, pick) ||
      !ED_patch_input_anchor(pick.ob, pick.nu, (side >= 0 && side < 4) ? side : -1,
                             have_center ? &center.x : nullptr, &at.x, &curve))
  {
    return;
  }
  chip_snap_to_result(ob, at);
  ViewChip chip;
  chip.anchor = at;
  const int level = std::clamp(step.param_profile, 0, 3);
  STRNCPY(chip.text, ED_view_chip_level_text(level));
  chip.style = level;
  chip.kind = VIEW_CHIP_MATCH;
  chip.step_id = step.step_id;
  EdSeamDeviation dev;
  if (ED_patch_input_deviation(pick.ob, pick.nu, (side >= 0 && side < 4) ? side : -1,
                               have_center ? &center.x : nullptr, const_cast<Object *>(ob), chip_out_nurb(ob), dev))
  {
    chip_set_measured(chip, dev, level);
  }
  r_chips.append(chip);
}

/**
 * Hole edge \a in of a kept sheet patch: the edge on the sheet (null when gone) and the highest
 * level it may take, by the non-G1 / non-G2 marks it had before the patch.
 */
static int chip_sheet_edge_cap(const Curve *cu, const CurveHistInput &in, const CurveSheetEdge **r_edge)
{
  *r_edge = nullptr;
  for (const CurveSheetEdge &edge : listbase_typed<CurveSheetEdge>(cu->sheet_edges)) {
    if (edge.edge_id == in.nu_index) {
      *r_edge = &edge;
      break;
    }
  }
  return (in.continuity & ED_HIST_SHEET_NON_G1) ? 0 : (in.continuity & ED_HIST_SHEET_NON_G2) ? 1 : 2;
}

/** A sheet patch kept as a step: a chip on each edge of its hole, at the level it has there. */
static void chips_sheet_patch_step(const CurveHistStep &step, const Object *ob, Vector<ViewChip> &r_chips)
{
  if (ob == nullptr || ob->data == nullptr) {
    return;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  int index = 0;
  for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
    if (in.role != ED_HIST_ROLE_SHEET_EDGE) {
      continue;
    }
    const CurveSheetEdge *edge = nullptr;
    const int cap = chip_sheet_edge_cap(cu, in, &edge);
    if (edge != nullptr) {
      ViewChip chip;
      float3 mid = (float3(edge->a) + float3(edge->b)) * 0.5f;
      mul_m4_v3(ob->object_to_world().ptr(), mid);
      chip.anchor = mid;
      const int level = std::min(in.continuity & ED_HIST_SHEET_LEVEL, cap);
      STRNCPY(chip.text, ED_view_chip_level_text(level));
      chip.style = level;
      chip.enabled = cap > 0;
      /* What the edge got: the marks it carries now, which a corner of the last run may have
       * added. Less than asked for draws a red rim. */
      const int got = (edge->flag & CU_SHEET_EDGE_NON_G1) ? 0 : (edge->flag & CU_SHEET_EDGE_NON_G2) ? 1 : 2;
      chip.warn = got < level;
      chip.kind = VIEW_CHIP_SHEET_STEP_EDGE;
      chip.step_id = step.step_id;
      chip.index = index;
      EdSeamDeviation dev;
      if (ed_sheet_edge_deviation(const_cast<Object *>(ob), edge->edge_id, dev)) {
        chip_set_measured(chip, dev, level);
      }
      r_chips.append(chip);
    }
    index++;
  }
}

void ED_view_chips_links(Main *bmain, const Object *ob, Vector<ViewChip> &r_chips)
{
  EdSurfLinkEdge edges[16];
  Object *obm = const_cast<Object *>(ob);
  const int n = ED_curve_link_edges(obm, edges, 16);
  Nurb *nu = ED_curve_link_surface(obm);
  if (nu == nullptr) {
    return;
  }
  for (int i = 0; i < n; i++) {
    float3 at;
    if (edges[i].side < 0 || edges[i].side > 3 ||
        !ED_patch_sample_side(obm, nu, edges[i].side, 0.5f, &at.x, nullptr, nullptr))
    {
      continue;
    }
    ViewChip chip;
    chip.anchor = at;
    const int level = std::clamp(edges[i].cont, 0, 2);
    /* The master side of a link reads as the source: it does not change, the other surface does. */
    SNPRINTF(chip.text, "%s %s", edges[i].dependent ? "链接" : "主", ED_view_chip_level_text(level));
    chip.style = level;
    chip.kind = VIEW_CHIP_LINK;
    chip.index = edges[i].record;
    EdSeamDeviation dev;
    if (ED_curve_link_deviation(bmain, obm, edges[i].record, dev)) {
      chip_set_measured(chip, dev, level);
    }
    r_chips.append(chip);
  }
}

static const char *chip_clamp_text(int clamp)
{
  static const char *texts[3] = {"自由", "相切", "曲率"};
  return texts[std::clamp(clamp, 0, 2)];
}

static void chips_loft(const CurveHistStep &step, Vector<ViewChip> &r_chips)
{
  /* The first and the last profile: guides come after the profiles and are not ends. */
  const int count = BLI_listbase_count(&step.inputs);
  const int guides = (step.type == CU_HIST_LOFT) ? std::max(step.param_operation, 0) : 0;
  const int profiles = count - guides;
  const CurveHistInput *first = static_cast<const CurveHistInput *>(step.inputs.first_);
  const CurveHistInput *last = static_cast<const CurveHistInput *>(BLI_findlink(&step.inputs, profiles - 1));
  if (first == nullptr || last == nullptr || profiles < (step.type == CU_HIST_LOFT ? 2 : 1)) {
    return;
  }
  const int start = std::clamp(step.param_profile, 0, 2);
  const int end = (step.param_clamp_end > 0) ? std::clamp(step.param_clamp_end - 1, 0, 2) : start;
  for (const auto &[in, kind, value] :
       {std::tuple(first, VIEW_CHIP_LOFT_START, start), std::tuple(last, VIEW_CHIP_LOFT_END, end)})
  {
    EdSurfPick pick{nullptr, nullptr};
    float3 at;
    bool curve = false;
    if (!ed_curve_history_input_pick(in, pick) ||
        !ED_patch_input_anchor(pick.ob, pick.nu, -1, nullptr, &at.x, &curve))
    {
      continue;
    }
    ViewChip chip;
    chip.anchor = at;
    STRNCPY(chip.text, chip_clamp_text(value));
    chip.style = value;
    chip.kind = kind;
    chip.step_id = step.step_id;
    r_chips.append(chip);
  }
}

static void chips_dims(const CurveHistStep &step, const Object *ob, Vector<ViewChip> &r_chips)
{
  float3 center;
  if (!chip_result_center(ob, center)) {
    return;
  }
  struct Dim {
    int flag;
    int kind;
    const char *name;
    float value;
    bool degrees;
  };
  const Dim dims[4] = {
      {CU_HIST_DIM_RADIUS, VIEW_CHIP_DIM_RADIUS, step.name_radius, step.dim_radius, false},
      {CU_HIST_DIM_DEPTH, VIEW_CHIP_DIM_DEPTH, step.name_depth, step.dim_depth, false},
      {CU_HIST_DIM_ANGLE, VIEW_CHIP_DIM_ANGLE, step.name_angle, step.dim_angle, true},
      {CU_HIST_DIM_COUNT, VIEW_CHIP_DIM_COUNT, step.name_count, float(step.dim_count), false},
  };
  for (const Dim &d : dims) {
    if (!(step.dim_flag & d.flag)) {
      continue;
    }
    ViewChip chip;
    chip.anchor = center;
    if (d.kind == VIEW_CHIP_DIM_COUNT) {
      SNPRINTF(chip.text, "%s %d", d.name, step.dim_count);
    }
    else if (d.degrees) {
      SNPRINTF(chip.text, "%s %.1f°", d.name, RAD2DEGF(d.value));
    }
    else {
      SNPRINTF(chip.text, "%s %.3g", d.name, d.value);
    }
    chip.style = VIEW_CHIP_VALUE;
    chip.kind = d.kind;
    chip.step_id = step.step_id;
    chip.warn = (step.flag & CU_HIST_FAILED) != 0;
    r_chips.append(chip);
  }
}

void ED_view_chips_history(Main *bmain, const Object *ob, Vector<ViewChip> &r_chips)
{
  r_chips.clear();
  if (bmain == nullptr || ob == nullptr) {
    return;
  }
  for (Curve &cu : listbase_typed<Curve>(bmain->curves)) {
    for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu.hist_steps)) {
      if (step.out_surf != ob || (step.flag & CU_HIST_SUPPRESSED)) {
        continue;
      }
      switch (step.type) {
        case CU_HIST_PATCH:
          chips_patch(step, ob, r_chips);
          break;
        case CU_HIST_BLEND:
          chips_blend(step, ob, r_chips);
          break;
        case CU_HIST_MATCH:
          chips_match(step, ob, r_chips);
          break;
        case CU_HIST_SHEET_PATCH:
          chips_sheet_patch_step(step, ob, r_chips);
          break;
        case CU_HIST_SHEET_BOOLEAN:
        case CU_HIST_SHEET_FILLET:
        case CU_HIST_SHEET_OFFSET_FACE:
        case CU_HIST_SHEET_PULL:
        case CU_HIST_SHEET_THICKEN:
        case CU_HIST_SHEET_DELETE_FACE:
        case CU_HIST_SHEET_DRAFT:
        case CU_HIST_SHEET_EXTEND:
        case CU_HIST_SHEET_TOPOLOGY:
        case CU_HIST_SHEET_FEATURE:
        case CU_HIST_SHEET_MIRROR: {
          float3 center;
          if (chip_result_center(ob, center)) {
            ViewChip chip;
            chip.anchor = center;
            const char *label = "Sheet";
            switch (step.type) {
              case CU_HIST_SHEET_BOOLEAN:
                label = "Boolean";
                break;
              case CU_HIST_SHEET_FILLET:
                label = "Fillet";
                break;
              case CU_HIST_SHEET_OFFSET_FACE:
                label = "Offset";
                break;
              case CU_HIST_SHEET_PULL:
                label = "Pull";
                break;
              case CU_HIST_SHEET_THICKEN:
                label = "Shell";
                break;
              case CU_HIST_SHEET_DELETE_FACE:
                label = "Delete";
                break;
              case CU_HIST_SHEET_DRAFT:
                label = "Draft";
                break;
              case CU_HIST_SHEET_EXTEND:
                label = "Extend";
                break;
              case CU_HIST_SHEET_TOPOLOGY:
                switch (step.param_operation) {
                  case CU_SHEET_TOPOLOGY_SPLIT_EDGE:
                    label = "Split Edge";
                    break;
                  case CU_SHEET_TOPOLOGY_CONNECT_VERTICES:
                    label = "Connect";
                    break;
                  case CU_SHEET_TOPOLOGY_MERGE_FACES:
                    label = "Merge Faces";
                    break;
                  case CU_SHEET_TOPOLOGY_DISSOLVE_VERTEX:
                    label = "Dissolve Vertex";
                    break;
                  case CU_SHEET_TOPOLOGY_INSET_REGION:
                    label = "Inset";
                    break;
                  case CU_SHEET_TOPOLOGY_OFFSET_LOOP:
                    label = "Offset Loop";
                    break;
                }
                break;
              case CU_HIST_SHEET_FEATURE:
                label = "Feature";
                break;
              case CU_HIST_SHEET_MIRROR:
                label = "Mirror";
                break;
            }
            SNPRINTF(chip.text, "%s", (step.flag & CU_HIST_FAILED) ? "Failed" : label);
            chip.style = VIEW_CHIP_ACTION;
            chip.warn = (step.flag & CU_HIST_FAILED) != 0;
            chip.enabled = (step.flag & CU_HIST_FAILED) == 0;
            chip.step_id = step.step_id;
            r_chips.append(chip);
          }
          break;
        }
        case CU_HIST_LOFT:
        case CU_HIST_SWEEP:
          chips_loft(step, r_chips);
          break;
        default:
          break;
      }
      chips_dims(step, ob, r_chips);
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Operator
 * \{ */

/**
 * A row of `sheet_patch_chips`, as the sheet patch writes it: the anchor, the level asked for, the
 * highest the edge allows, the level it got, the edge id.
 */
static constexpr int CHIP_SHEET_ROW = 7;

/** The last adjustable operation, when it is a sheet patch of \a ob. */
static wmOperator *chip_sheet_patch_op(const bContext *C, const Object *ob)
{
  wmOperator *last = WM_operator_last_redo(C);
  if (last == nullptr || !STREQ(last->idname, "SURFACE_OT_patch_fill") || ob == nullptr ||
      ob->data == nullptr || CTX_data_active_object(C) != ob)
  {
    return nullptr;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  if (cu->id.properties == nullptr || IDP_GetPropertyFromGroup(cu->id.properties, "sheet_patch_chips") == nullptr) {
    return nullptr;
  }
  return last;
}

void ED_view_chips_sheet_patch(const bContext *C, const Object *ob, Vector<ViewChip> &r_chips)
{
  if (chip_sheet_patch_op(C, ob) == nullptr) {
    return;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  const IDProperty *arr = IDP_GetPropertyFromGroup(cu->id.properties, "sheet_patch_chips");
  if (arr->type != IDP_ARRAY || arr->subtype != IDP_FLOAT || arr->len < CHIP_SHEET_ROW) {
    return;
  }
  const float *v = IDP_array_float_get(arr);
  for (int i = 0; i + CHIP_SHEET_ROW - 1 < arr->len; i += CHIP_SHEET_ROW) {
    ViewChip chip;
    chip.anchor = float3(v[i], v[i + 1], v[i + 2]);
    const int level = int(v[i + 3]);
    const int cap = int(v[i + 4]);
    STRNCPY(chip.text, ED_view_chip_level_text(level));
    chip.style = level;
    chip.enabled = cap > 0;
    chip.kind = VIEW_CHIP_SHEET_EDGE;
    chip.index = i / CHIP_SHEET_ROW;
    /* Asked for more than the edge got (a corner dropped it): a red rim. */
    chip.warn = int(v[i + 5]) < level;
    EdSeamDeviation dev;
    if (ed_sheet_edge_deviation(const_cast<Object *>(ob), int(v[i + 6]), dev)) {
      chip_set_measured(chip, dev, level);
    }
    r_chips.append(chip);
  }
}

static CurveHistStep *chip_find_step(Main *bmain, int step_id)
{
  for (Curve &cu : listbase_typed<Curve>(bmain->curves)) {
    for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu.hist_steps)) {
      if (step.step_id == step_id) {
        return &step;
      }
    }
  }
  return nullptr;
}

/** Run the last sheet patch again with hole edge \a index at its next level. */
static wmOperatorStatus chip_sheet_edge(bContext *C, wmOperator *op, int index, int value, bool reverse)
{
  Object *ob = CTX_data_active_object(C);
  wmOperator *last = chip_sheet_patch_op(C, ob);
  if (last == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const Curve *cu = id_cast<const Curve *>(ob->data);
  const IDProperty *arr = IDP_GetPropertyFromGroup(cu->id.properties, "sheet_patch_chips");
  const float *v = IDP_array_float_get(arr);
  if (index < 0 || (index + 1) * CHIP_SHEET_ROW > arr->len) {
    return OPERATOR_CANCELLED;
  }
  const int now = int(v[index * CHIP_SHEET_ROW + 3]);
  const int cap = int(v[index * CHIP_SHEET_ROW + 4]);
  if (cap == 0) {
    BKE_report(op->reports, RPT_WARNING, "This edge cannot be smoother than G0");
    return OPERATOR_CANCELLED;
  }
  int edges[16];
  RNA_int_get_array(last->ptr, "continuity_edges", edges);
  edges[index] = (value >= 0) ? std::min(value, cap) :
                                (((now + (reverse ? cap : 1)) % (cap + 1)) + cap + 1) % (cap + 1);
  RNA_int_set_array(last->ptr, "continuity_edges", edges);
  /* Redo pushes its own undo step; this click adds none. */
  if (!ED_undo_operator_repeat(C, last)) {
    BKE_report(op->reports, RPT_WARNING, "The patch could not run again here");
  }
  return OPERATOR_CANCELLED;
}

static wmOperatorStatus history_chip_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  const bool reverse = RNA_boolean_get(op->ptr, "reverse");
  if (RNA_enum_get(op->ptr, "kind") == VIEW_CHIP_SHEET_EDGE) {
    return chip_sheet_edge(
        C, op, RNA_int_get(op->ptr, "index"), RNA_int_get(op->ptr, "value"), reverse);
  }
  if (RNA_enum_get(op->ptr, "kind") == VIEW_CHIP_LINK) {
    /* A link lives on the surfaces, not in a construction step. */
    Object *ob = CTX_data_active_object(C);
    const int record = RNA_int_get(op->ptr, "index");
    const int value = RNA_int_get(op->ptr, "value");
    EdSurfLinkEdge edges[16];
    const int n = ED_curve_link_edges(ob, edges, 16);
    int now = -1;
    for (int i = 0; i < n; i++) {
      if (edges[i].record == record) {
        now = edges[i].cont;
      }
    }
    const int level = (value >= 0) ? std::clamp(value, 0, 2) :
                                     (((now + (reverse ? 2 : 1)) % 3) + 3) % 3;
    if (now < 0 || !ED_curve_link_set_continuity(bmain, ob, record, level)) {
      BKE_report(op->reports, RPT_ERROR, "The link or its other surface is gone");
      return OPERATOR_CANCELLED;
    }
    WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
    WM_event_add_notifier(C, NC_GEOM | ND_DATA, nullptr);
    return OPERATOR_FINISHED;
  }
  CurveHistStep *step = chip_find_step(bmain, RNA_int_get(op->ptr, "step"));
  if (step == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Construction step not found");
    return OPERATOR_CANCELLED;
  }
  const int kind = RNA_enum_get(op->ptr, "kind");
  const int index = RNA_int_get(op->ptr, "index");
  const int value = RNA_int_get(op->ptr, "value");
  /* Shift on a chip steps the other way; a plain click steps up and wraps. */
  auto next = [&](int now, int levels) {
    if (value >= 0) {
      return std::clamp(value, 0, levels - 1);
    }
    return (((now + (reverse ? levels - 1 : 1)) % levels) + levels) % levels;
  };
  switch (kind) {
    case VIEW_CHIP_PATCH_INPUT:
    case VIEW_CHIP_PATCH_ALL: {
      int i = 0;
      int level = -1;
      for (CurveHistInput &in : listbase_typed<CurveHistInput>(step->inputs)) {
        EdSurfPick pick{nullptr, nullptr};
        const bool curve = !ed_curve_history_input_pick(&in, pick) || pick.nu->pntsv <= 1;
        if (kind == VIEW_CHIP_PATCH_INPUT && i == index) {
          if (curve) {
            BKE_report(op->reports, RPT_WARNING, "A curve boundary has no cross-derivative: that edge stays at G0");
            return OPERATOR_CANCELLED;
          }
          in.continuity = char(next(in.continuity, 3));
        }
        else if (kind == VIEW_CHIP_PATCH_ALL && !curve) {
          if (level < 0) {
            level = next(in.continuity, 3);
          }
          in.continuity = char(level);
        }
        i++;
      }
      break;
    }
    case VIEW_CHIP_BLEND_A:
      step->param_profile = next(step->param_profile, 4);
      break;
    case VIEW_CHIP_BLEND_B:
      step->param_reverse = next(step->param_reverse, 4);
      break;
    case VIEW_CHIP_MATCH:
      step->param_profile = next(step->param_profile, 4);
      break;
    case VIEW_CHIP_SHEET_STEP_EDGE: {
      /* One hole edge of a kept sheet patch: its next level, as far as the edge allows; the
       * patch is made again on the next replay. */
      const Curve *cu = (step->out_surf && step->out_surf->data) ? id_cast<const Curve *>(step->out_surf->data) :
                                                                   nullptr;
      int i = 0;
      bool found = false;
      for (CurveHistInput &in : listbase_typed<CurveHistInput>(step->inputs)) {
        if (in.role != ED_HIST_ROLE_SHEET_EDGE) {
          continue;
        }
        if (i++ != index) {
          continue;
        }
        const CurveSheetEdge *edge = nullptr;
        const int cap = cu ? chip_sheet_edge_cap(cu, in, &edge) : 0;
        if (cap == 0) {
          BKE_report(op->reports, RPT_WARNING, "This edge cannot be smoother than G0");
          return OPERATOR_CANCELLED;
        }
        const int marks = in.continuity & ~ED_HIST_SHEET_LEVEL;
        const int now = std::min(in.continuity & ED_HIST_SHEET_LEVEL, cap);
        in.continuity = char(next(now, cap + 1) | marks);
        found = true;
      }
      if (!found) {
        return OPERATOR_CANCELLED;
      }
      step->flag |= CU_HIST_RERUN;
      break;
    }
    case VIEW_CHIP_LOFT_START: {
      const int end = (step->param_clamp_end > 0) ? step->param_clamp_end - 1 : step->param_profile;
      step->param_profile = next(step->param_profile, 3);
      step->param_clamp_end = end + 1;
      break;
    }
    case VIEW_CHIP_LOFT_END: {
      const int end = (step->param_clamp_end > 0) ? step->param_clamp_end - 1 : step->param_profile;
      step->param_clamp_end = next(end, 3) + 1;
      break;
    }
    case VIEW_CHIP_DIM_RADIUS:
    case VIEW_CHIP_DIM_DEPTH:
    case VIEW_CHIP_DIM_ANGLE:
    case VIEW_CHIP_DIM_COUNT: {
      /* A size. The chip's own modal editor has already asked for the number and left it here;
       * without one (a click from a script or a keymap) the dimension operator asks. */
      const int which = kind - VIEW_CHIP_DIM_RADIUS;
      const float now[4] = {step->dim_radius, step->dim_depth, step->dim_angle, float(step->dim_count)};
      const bool typed = RNA_property_is_set(op->ptr, RNA_struct_find_property(op->ptr, "number"));
      wmOperatorType *ot = WM_operatortype_find("SURFACE_OT_history_dimension", true);
      if (ot == nullptr) {
        return OPERATOR_CANCELLED;
      }
      PointerRNA ptr = WM_operator_properties_create_ptr(ot);
      RNA_int_set(&ptr, "step_id", step->step_id);
      RNA_enum_set(&ptr, "kind", which);
      RNA_float_set(&ptr, "value", typed ? RNA_float_get(op->ptr, "number") : now[which]);
      const wmOperatorStatus st = WM_operator_name_call_ptr(
          C, ot, typed ? wm::OpCallContext::ExecDefault : wm::OpCallContext::InvokeDefault, &ptr, nullptr);
      WM_operator_properties_free(&ptr);
      return st;
    }
    default:
      return OPERATOR_CANCELLED;
  }
  const wmOperatorStatus st = ed_curve_history_replay(C, op);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, nullptr);
  return st;
}

#include "editcurve_history_chip_modal.inc"

void SURFACE_OT_history_chip(wmOperatorType *ot)
{
  ot->name = "Construction Chip";
  ot->idname = "SURFACE_OT_history_chip";
  ot->description =
      "Change what a view chip on a surface shows: the continuity of one edge of a patch or a blend, "
      "the end condition of a loft, or a size of its step, and rebuild the construction history";
  ot->invoke = history_chip_invoke;
  ot->exec = history_chip_exec;
  ot->modal = history_chip_modal;
  ot->cancel = history_chip_cancel;
  /* Not registered: the last adjustable operation stays what it was, so the chips of a sheet patch
   * can adjust it again and again. */
  ot->flag = OPTYPE_UNDO | OPTYPE_INTERNAL;
  RNA_def_int(ot->srna, "step", 0, 0, INT_MAX, "Step", "Construction step", 0, INT_MAX);
  static const EnumPropertyItem kind_items[] = {
      {VIEW_CHIP_PATCH_INPUT, "PATCH_INPUT", 0, "Patch Edge", ""},
      {VIEW_CHIP_PATCH_ALL, "PATCH_ALL", 0, "Every Patch Edge", ""},
      {VIEW_CHIP_BLEND_A, "BLEND_A", 0, "Blend Edge A", ""},
      {VIEW_CHIP_BLEND_B, "BLEND_B", 0, "Blend Edge B", ""},
      {VIEW_CHIP_LOFT_START, "LOFT_START", 0, "Loft Start", ""},
      {VIEW_CHIP_LOFT_END, "LOFT_END", 0, "Loft End", ""},
      {VIEW_CHIP_DIM_RADIUS, "DIM_RADIUS", 0, "Radius", ""},
      {VIEW_CHIP_DIM_DEPTH, "DIM_DEPTH", 0, "Depth", ""},
      {VIEW_CHIP_DIM_ANGLE, "DIM_ANGLE", 0, "Angle", ""},
      {VIEW_CHIP_DIM_COUNT, "DIM_COUNT", 0, "Count", ""},
      {VIEW_CHIP_SHEET_EDGE, "SHEET_EDGE", 0, "Sheet Patch Edge", ""},
      {VIEW_CHIP_MATCH, "MATCH", 0, "Match Edge", ""},
      {VIEW_CHIP_LINK, "LINK", 0, "Continuity Link", ""},
      {VIEW_CHIP_SHEET_STEP_EDGE, "SHEET_STEP_EDGE", 0, "Kept Sheet Patch Edge", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "kind", kind_items, VIEW_CHIP_PATCH_INPUT, "Kind", "");
  RNA_def_int(ot->srna, "index", 0, 0, 64, "Index", "Input of the step", 0, 64);
  RNA_def_int(ot->srna, "value", -1, -1, 3, "Value", "The level to set; -1 steps to the next one", -1, 3);
  RNA_def_float(ot->srna,
                "number",
                0.0f,
                -1.0e6f,
                1.0e6f,
                "Number",
                "The size the chip's inline field took; unset asks for it in a popup",
                -1.0e4f,
                1.0e4f);
  RNA_def_int(
      ot->srna, "chip_x", 0, 0, 16384, "Chip X", "Where the chip sits, in region pixels", 0, 16384);
  RNA_def_int(
      ot->srna, "chip_y", 0, 0, 16384, "Chip Y", "Where the chip sits, in region pixels", 0, 16384);
  RNA_def_boolean(ot->srna,
                  "reverse",
                  false,
                  "Reverse",
                  "Shift held: step the continuity or condition the other way");
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Gizmo
 * \{ */

struct ViewChipGizmo {
  wmGizmo gizmo;
  ViewChip chip;
};

static void gizmo_view_chip_draw(const bContext * /*C*/, wmGizmo *gz)
{
  const ViewChip &chip = reinterpret_cast<ViewChipGizmo *>(gz)->chip;
  const bool hot = (gz->state & WM_GIZMO_STATE_HIGHLIGHT) != 0;
  const float2 center(gz->matrix_basis[3]);
  if (RNA_boolean_get(gz->ptr, "use_script_text")) {
    char text[256];
    RNA_string_get(gz->ptr, "text", text);
    ViewChipLook look;
    look.style = RNA_int_get(gz->ptr, "style");
    look.enabled = RNA_boolean_get(gz->ptr, "enabled");
    look.hot = hot || RNA_boolean_get(gz->ptr, "active");
    look.warn = RNA_boolean_get(gz->ptr, "warn");
    look.editing = RNA_boolean_get(gz->ptr, "editing");
    look.caret = RNA_int_get(gz->ptr, "caret");
    ED_view_chip_draw_look(center, text, look);
    return;
  }
  ED_view_chip_draw(center, chip.text, chip.style, chip.enabled, hot, chip.warn);
  if (hot) {
    /* What the edge measures, under the chip. */
    ED_view_chip_draw_info(center, chip);
  }
}

static int gizmo_view_chip_test_select(bContext * /*C*/, wmGizmo *gz, const int mval[2])
{
  const ViewChip &chip = reinterpret_cast<ViewChipGizmo *>(gz)->chip;
  if (RNA_boolean_get(gz->ptr, "use_script_text")) {
    char text[256];
    RNA_string_get(gz->ptr, "text", text);
    return ED_view_chip_hit(float2(gz->matrix_basis[3]), text, float2(mval[0], mval[1])) ? 0 : -1;
  }
  return ED_view_chip_hit(float2(gz->matrix_basis[3]), chip.text, float2(mval[0], mval[1])) ? 0 :
                                                                                              -1;
}

static void GIZMO_GT_view_chip(wmGizmoType *gzt)
{
  gzt->idname = "GIZMO_GT_view_chip";
  gzt->draw = gizmo_view_chip_draw;
  gzt->test_select = gizmo_view_chip_test_select;
  gzt->struct_size = sizeof(ViewChipGizmo);
  /* Share the native drawing with Python modal tools, without changing history-chip behavior. */
  RNA_def_boolean(
      gzt->srna, "use_script_text", false, "Script Text", "Use the RNA chip appearance");
  RNA_def_string(gzt->srna, "text", nullptr, 256, "Text", "Text displayed inside the chip");
  RNA_def_int(gzt->srna, "style", VIEW_CHIP_G0, 0, 4, "Style", "Continuity color", 0, 4);
  RNA_def_boolean(gzt->srna, "enabled", true, "Enabled", "");
  RNA_def_boolean(gzt->srna, "active", false, "Active", "Highlight the selected field");
  RNA_def_boolean(gzt->srna, "warn", false, "Warning", "Draw a warning rim");
  RNA_def_boolean(gzt->srna, "editing", false, "Editing", "Draw the numeric input caret");
  RNA_def_int(
      gzt->srna, "caret", -1, -1, 255, "Caret", "Character position; -1 means end", -1, 255);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Gizmo group
 *
 * A pool of chip gizmos; each redraw gathers the chips of the active object's construction steps
 * and gives them to the first gizmos, so the chips follow every change of the history.
 * \{ */

static constexpr int CHIP_POOL = 32;

struct ChipGroup {
  wmGizmo *gizmos[CHIP_POOL];
  Vector<ViewChip> chips;
};

static bool chip_group_poll(const bContext *C, wmGizmoGroupType * /*gzgt*/)
{
  const View3D *v3d = CTX_wm_view3d(C);
  if (v3d == nullptr || (v3d->gizmo_flag & (V3D_GIZMO_HIDE | V3D_GIZMO_HIDE_CONTEXT))) {
    return false;
  }
  const Object *ob = CTX_data_active_object(C);
  if (ob == nullptr || ob->mode != OB_MODE_OBJECT || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return false;
  }
  if (const wmWindowManager *wm = CTX_wm_manager(C)) {
    if (const IDProperty *props = wm->id.properties) {
      if (const IDProperty *off = IDP_GetPropertyFromGroup(props, "surface_chips_off")) {
        if (off->type == IDP_INT && IDP_int_get(off) != 0) {
          return false;
        }
      }
    }
  }
  if (chip_sheet_patch_op(C, ob) != nullptr) {
    return true;
  }
  EdSurfLinkEdge link;
  if (ED_curve_link_edges(const_cast<Object *>(ob), &link, 1) > 0) {
    return true;
  }
  Main *bmain = CTX_data_main(C);
  for (Curve &cu : listbase_typed<Curve>(bmain->curves)) {
    for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu.hist_steps)) {
      if (step.out_surf == ob) {
        return true;
      }
    }
  }
  return false;
}

static void chip_group_free(void *customdata)
{
  MEM_delete(static_cast<ChipGroup *>(customdata));
}

static void chip_group_setup(const bContext * /*C*/, wmGizmoGroup *gzgroup)
{
  ChipGroup *group = MEM_new<ChipGroup>(__func__);
  const wmGizmoType *gzt = WM_gizmotype_find("GIZMO_GT_view_chip", false);
  for (int i = 0; i < CHIP_POOL; i++) {
    group->gizmos[i] = WM_gizmo_new_ptr(gzt, gzgroup, nullptr);
    WM_gizmo_set_flag(group->gizmos[i], WM_GIZMO_HIDDEN, true);
  }
  gzgroup->customdata = group;
  gzgroup->customdata_free = chip_group_free;
}

static void chip_group_draw_prepare(const bContext *C, wmGizmoGroup *gzgroup)
{
  ChipGroup *group = static_cast<ChipGroup *>(gzgroup->customdata);
  ARegion *region = CTX_wm_region(C);
  const Object *ob = CTX_data_active_object(C);
  ED_view_chips_history(CTX_data_main(C), ob, group->chips);
  ED_view_chips_links(CTX_data_main(C), ob, group->chips);
  const int64_t before = group->chips.size();
  ED_view_chips_sheet_patch(C, ob, group->chips);
  if (group->chips.size() > before) {
    /* The patch just made can still be redone: its redo chips stand for its step's chips. */
    int last_step = 0;
    for (const ViewChip &chip : group->chips) {
      if (chip.kind == VIEW_CHIP_SHEET_STEP_EDGE) {
        last_step = std::max(last_step, chip.step_id);
      }
    }
    group->chips.remove_if(
        [&](const ViewChip &chip) { return chip.kind == VIEW_CHIP_SHEET_STEP_EDGE && chip.step_id == last_step; });
  }
  const int n = std::min(int(group->chips.size()), CHIP_POOL);
  Vector<float2> centers(n, float2(0.0f));
  Vector<const char *> texts(n);
  Vector<bool> shown(n, false);
  for (int i = 0; i < n; i++) {
    texts[i] = group->chips[i].text;
    float2 px;
    if (region != nullptr &&
        ED_view3d_project_float_global(region, group->chips[i].anchor, px, V3D_PROJ_TEST_CLIP_BB) == V3D_PROJ_RET_OK)
    {
      centers[i] = px;
      shown[i] = true;
    }
  }
  ED_view_chips_spread(texts, centers);
  /* For tests: where the chips are, in window pixels: x, y, kind, index, step, level, red rim, and
   * the measured distance, angle in degrees, curvature difference, corner angle in degrees,
   * curvature-rate difference and the level met (-1 for none). And the lines of the chip under the
   * cursor, as its box shows them. */
  if (wmWindowManager *wm = CTX_wm_manager(C)) {
    IDProperty *props = wm->id.properties;
    const IDProperty *on = props ? IDP_GetPropertyFromGroup(props, "surface_chips_report") : nullptr;
    if (on != nullptr && on->type == IDP_INT && IDP_int_get(on) != 0 && region != nullptr) {
      Vector<float> rows;
      for (int i = 0; i < n; i++) {
        if (!shown[i]) {
          continue;
        }
        const ViewChip &c = group->chips[i];
        rows.extend({float(region->winrct.xmin) + centers[i].x, float(region->winrct.ymin) + centers[i].y,
                     float(c.kind), float(c.index), float(c.step_id), float(c.style), float(c.warn), c.dev[0],
                     c.dev[1] >= 0.0f ? RAD2DEGF(c.dev[1]) : -1.0f, c.dev[2],
                     c.dev_corner >= 0.0f ? RAD2DEGF(c.dev_corner) : -1.0f, c.dev[3], float(c.dev_met)});
      }
      std::string info;
      for (int i = 0; i < CHIP_POOL; i++) {
        const wmGizmo *gz = group->gizmos[i];
        if ((gz->flag & WM_GIZMO_HIDDEN) || !(gz->state & WM_GIZMO_STATE_HIGHLIGHT)) {
          continue;
        }
        char lines[4][64];
        bool bad[4], extra[4];
        const int nl = ED_view_chip_info(reinterpret_cast<const ViewChipGizmo *>(gz)->chip, lines, bad, extra);
        for (int k = 0; k < nl; k++) {
          info += std::string(bad[k] ? "!" : "") + lines[k] + "\n";
        }
      }
      IDP_ReplaceInGroup(props, IDP_NewString(info.c_str(), "surface_chip_info"));
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "surface_chips")) {
        IDP_FreeFromGroup(props, old);
      }
      IDPropertyTemplate val{};
      val.array.len = std::max(int(rows.size()), 1);
      val.array.type = IDP_FLOAT;
      IDProperty *arr = IDP_New(IDP_ARRAY, &val, "surface_chips");
      float *data = static_cast<float *>(IDP_array_voidp_get(arr));
      for (int i = 0; i < int(rows.size()); i++) {
        data[i] = rows[i];
      }
      if (rows.is_empty()) {
        data[0] = -1.0f;
      }
      IDP_AddToGroup(props, arr);
    }
  }
  wmOperatorType *ot = WM_operatortype_find("SURFACE_OT_history_chip", true);
  for (int i = 0; i < CHIP_POOL; i++) {
    wmGizmo *gz = group->gizmos[i];
    if (i >= n || !shown[i]) {
      WM_gizmo_set_flag(gz, WM_GIZMO_HIDDEN, true);
      continue;
    }
    const ViewChip &chip = group->chips[i];
    reinterpret_cast<ViewChipGizmo *>(gz)->chip = chip;
    gz->matrix_basis[3][0] = roundf(centers[i].x);
    gz->matrix_basis[3][1] = roundf(centers[i].y);
    WM_gizmo_set_flag(gz, WM_GIZMO_HIDDEN, false);
    if (ot != nullptr) {
      PointerRNA *ptr = WM_gizmo_operator_set(gz, 0, ot, nullptr);
      RNA_int_set(ptr, "step", chip.step_id);
      RNA_enum_set(ptr, "kind", chip.kind);
      RNA_int_set(ptr, "index", chip.index);
      RNA_int_set(ptr, "value", -1);
      RNA_int_set(ptr, "chip_x", int(std::lround(centers[i].x)));
      RNA_int_set(ptr, "chip_y", int(std::lround(centers[i].y)));
    }
  }
}

static void SURFACE_GGT_history_chips(wmGizmoGroupType *gzgt)
{
  gzgt->name = "Construction Chips";
  gzgt->idname = "SURFACE_GGT_history_chips";
  gzgt->flag |= WM_GIZMOGROUPTYPE_PERSISTENT;
  gzgt->poll = chip_group_poll;
  gzgt->setup = chip_group_setup;
  gzgt->draw_prepare = chip_group_draw_prepare;
}

void ED_curve_view_chips_register(wmGizmoMapType *gzmap_type)
{
  WM_gizmotype_append(GIZMO_GT_view_chip);
  WM_gizmogrouptype_append_and_link(gzmap_type, SURFACE_GGT_history_chips);
}

/** \} */

}  // namespace blender
