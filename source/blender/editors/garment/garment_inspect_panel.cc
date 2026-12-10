/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * The inspection sub-panel of the garment sidebar. For the edge picked with
 * 点选查看: its shape, which way it bends seen from the piece, its length and
 * role, every seam over it with the other side, both lengths, the designed
 * ease and the leftover, and its notches by distance. For the document: the
 * outline edges no seam covers and the seams with a leftover, each a button
 * that picks it. Everything is read on draw from #BKE_garment_inspect_edge and
 * #BKE_garment_inspect_document; nothing is stored. This file does not call
 * Python.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include "MEM_guardedalloc.h"

#include "DNA_garment_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"

#include "BLI_listbase.hh"
#include "BLI_string.hh"
#include "BLI_string_utf8.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_allowance.hh"
#include "BKE_garment_inspect.hh"
#include "BKE_screen.hh"

#include "RNA_access.hh"
#include "RNA_enum_types.hh"

#include "UI_interface.hh"
#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "garment_intern.hh"

namespace blender {

/** Rows of each document list before the rest is summed up in one line. */
constexpr int INSPECT_LIST_ROWS = 8;

static const char *inspect_bend_label(const int bend)
{
  switch (bend) {
    case GARMENT_BEND_CONVEX:
      return IFACE_("外凸");
    case GARMENT_BEND_CONCAVE:
      return IFACE_("内凹");
    case GARMENT_BEND_MIXED:
      return IFACE_("S 形");
    default:
      return IFACE_("直");
  }
}

/** "Front 3" for the list rows: the piece's name and the edge's outline number. */
static std::string inspect_edge_label(const GarmentDocument *document,
                                      const int piece_id,
                                      const int outline_index)
{
  return std::string(garment_piece_label(document, piece_id)) + " " +
         std::to_string(outline_index);
}

static void inspect_pick_button(
    ui::Layout &layout, const char *text, const int icon, const int piece_id, const int entity_uid)
{
  PointerRNA pick = layout.op("GARMENT_OT_board_pick", text, icon);
  RNA_int_set(&pick, "piece_id", piece_id);
  RNA_int_set(&pick, "entity_uid", entity_uid);
}

static PointerRNA inspect_allowance_button(ui::Layout &layout,
                                           const char *text,
                                           const int piece_id,
                                           const int entity_uid)
{
  PointerRNA ptr = layout.op("GARMENT_OT_allowance_set", text, ICON_NONE);
  RNA_int_set(&ptr, "piece_id", piece_id);
  RNA_int_set(&ptr, "entity_uid", entity_uid);
  return ptr;
}

/**
 * The picked outline edge's seam allowance: widths along the walk and the corner at each end,
 * with buttons to add it, change its corners, give the whole piece the same, or remove it.
 */
static void inspect_draw_allowance(const GarmentDocument *document,
                                   const int piece_id,
                                   const int entity_uid,
                                   ui::Layout &col)
{
  GarmentAllowanceSpec spec;
  char line[192];
  if (!BKE_garment_allowance_get(document, piece_id, entity_uid, spec)) {
    ui::Layout &row = col.row(true);
    row.label(IFACE_("缝份：无"), ICON_NONE);
    PointerRNA add = inspect_allowance_button(row, IFACE_("加 10 mm"), piece_id, entity_uid);
    RNA_float_set(&add, "width_start", float(GARMENT_ALLOWANCE_DEFAULT_MM));
    add = inspect_allowance_button(row, IFACE_("整片 10 mm"), piece_id, entity_uid);
    RNA_float_set(&add, "width_start", float(GARMENT_ALLOWANCE_DEFAULT_MM));
    RNA_boolean_set(&add, "whole_piece", true);
    return;
  }
  if (std::abs(spec.width_start - spec.width_end) < 1.0e-6) {
    SNPRINTF(line, IFACE_("缝份 %.1f mm"), spec.width_start);
  }
  else {
    SNPRINTF(line, IFACE_("缝份 %.1f → %.1f mm"), spec.width_start, spec.width_end);
  }
  col.label(line, ICON_NONE);
  /* Widths in steps the pattern room uses; the operator's redo panel takes any value. */
  ui::Layout &widths = col.row(true);
  for (const double w : {6.0, 10.0, 15.0, 30.0}) {
    char text[16];
    SNPRINTF(text, "%g", w);
    PointerRNA set = inspect_allowance_button(widths, text, piece_id, entity_uid);
    RNA_float_set(&set, "width_start", float(w));
  }
  for (const bool end : {false, true}) {
    const int corner = end ? spec.corner_end : spec.corner_start;
    SNPRINTF(
        line, "%s %s", end ? IFACE_("终点角") : IFACE_("起点角"), garment_corner_label(corner));
    col.label(line, ICON_NONE);
    ui::Layout &corners = col.grid_flow(true, 3, true, true, true);
    for (const EnumPropertyItem *item = rna_enum_garment_corner_items; item->identifier != nullptr;
         item++)
    {
      PointerRNA set = inspect_allowance_button(
          corners, garment_corner_label(item->value), piece_id, entity_uid);
      RNA_float_set(&set, "width_start", float(spec.width_start));
      RNA_float_set(&set, "width_end", float(spec.width_end));
      RNA_enum_set(&set, end ? "corner_end" : "corner_start", item->value);
    }
  }
  ui::Layout &row = col.row(true);
  PointerRNA whole = inspect_allowance_button(row, IFACE_("整片同宽"), piece_id, entity_uid);
  RNA_float_set(&whole, "width_start", float(spec.width_start));
  RNA_boolean_set(&whole, "whole_piece", true);
  PointerRNA remove = inspect_allowance_button(row, IFACE_("删除缝份"), piece_id, entity_uid);
  RNA_boolean_set(&remove, "remove", true);
}

/** The picked edge in detail. */
static void inspect_draw_edge(const GarmentDocument *document,
                              const int piece_id,
                              const int entity_uid,
                              ui::Layout &col)
{
  GarmentInspectEdge edge;
  if (!BKE_garment_inspect_edge(document, piece_id, entity_uid, edge)) {
    col.label(IFACE_("选中的边已不在"), ICON_ERROR);
    return;
  }
  char line[256];
  if (edge.outline_index > 0) {
    SNPRINTF(line,
             IFACE_("%s 第 %d 段 · %s"),
             garment_piece_label(document, piece_id),
             edge.outline_index,
             garment_role_label(edge.info.role));
  }
  else {
    SNPRINTF(line,
             "%s · %s",
             garment_piece_label(document, piece_id),
             garment_role_label(edge.info.role));
  }
  col.label(line, ICON_NONE);
  switch (edge.bend) {
    case GARMENT_BEND_STRAIGHT:
      SNPRINTF(line,
               IFACE_("%s · %s · %.1f mm"),
               garment_shape_label(edge.info.shape),
               inspect_bend_label(edge.bend),
               edge.info.length_mm);
      break;
    case GARMENT_BEND_MIXED:
      SNPRINTF(line,
               IFACE_("%s · %s 外 %.1f / 内 %.1f · %.1f mm"),
               garment_shape_label(edge.info.shape),
               inspect_bend_label(edge.bend),
               edge.out_mm,
               edge.in_mm,
               edge.info.length_mm);
      break;
    default:
      SNPRINTF(line,
               IFACE_("%s · %s 拱高 %.1f · %.1f mm"),
               garment_shape_label(edge.info.shape),
               inspect_bend_label(edge.bend),
               std::max(edge.out_mm, edge.in_mm),
               edge.info.length_mm);
      break;
  }
  col.label(line, ICON_NONE);
  if (edge.seams.is_empty()) {
    col.label(IFACE_("未缝合"), ICON_NONE);
  }
  for (const GarmentInspectSeam &seam : edge.seams) {
    const bool off = seam.pending || seam.invalid ||
                     std::abs(seam.leftover_mm) > GARMENT_INSPECT_SEAM_TOL_MM;
    SNPRINTF(line,
             IFACE_("缝 %d%c → %s%s"),
             seam.seam_id,
             seam.side == 0 ? 'A' : 'B',
             seam.other.c_str(),
             seam.invalid ? IFACE_(" · 失效") :
             seam.pending ? IFACE_(" · 待定") :
                            "");
    col.label(line, off ? ICON_ERROR : ICON_NONE);
    /* A side can run over several edges: these are the sides' lengths, not this edge's. */
    SNPRINTF(
        line, IFACE_("    本侧 %.1f / 对侧 %.1f mm"), seam.this_length_mm, seam.other_length_mm);
    col.label(line, ICON_NONE);
    SNPRINTF(line, IFACE_("    吃势 %.1f · 余 %+.1f mm"), seam.designed_ease_mm, seam.leftover_mm);
    col.label(line, ICON_NONE);
  }
  if (!edge.notches.is_empty()) {
    std::string text = IFACE_("刀口：");
    const char *sep = "";
    for (const GarmentInspectNotch &notch : edge.notches) {
      char part[48];
      if (notch.pair_id != 0) {
        SNPRINTF(part, IFACE_("%s%.1f (对 %d)"), sep, notch.from_start_mm, notch.pair_id);
      }
      else {
        SNPRINTF(part, "%s%.1f", sep, notch.from_start_mm);
      }
      text += part;
      sep = " · ";
    }
    text += " mm";
    col.label(text, ICON_NONE);
  }
  if (edge.outline_index > 0) {
    inspect_draw_allowance(document, piece_id, entity_uid, col);
  }
}

/** The open outline edges and the seams with an issue, each one a pick button. */
static void inspect_draw_document(const GarmentDocument *document, ui::Layout &col)
{
  GarmentInspectDocument doc;
  BKE_garment_inspect_document(document, doc);
  char line[192];
  SNPRINTF(line, IFACE_("未缝外轮廓 %d 段 · 共 %.1f mm"), int(doc.open_edges.size()), doc.open_mm);
  col.label(line, ICON_NONE);
  ui::Layout &open = col.column(true);
  for (const int i : doc.open_edges.index_range().take_front(INSPECT_LIST_ROWS)) {
    const GarmentOpenEdge &edge = doc.open_edges[i];
    SNPRINTF(line,
             "%s · %.1f mm",
             inspect_edge_label(document, edge.piece_id, edge.outline_index).c_str(),
             edge.length_mm);
    inspect_pick_button(open, line, ICON_NONE, edge.piece_id, edge.entity_uid);
  }
  if (doc.open_edges.size() > INSPECT_LIST_ROWS) {
    SNPRINTF(line, IFACE_("另有 %d 段"), int(doc.open_edges.size()) - INSPECT_LIST_ROWS);
    col.label(line, ICON_NONE);
  }

  if (doc.seam_issues.is_empty()) {
    col.label(IFACE_("各缝长度与吃势相符"), ICON_CHECKMARK);
    return;
  }
  SNPRINTF(line, IFACE_("缝合问题 %d 条"), int(doc.seam_issues.size()));
  col.label(line, ICON_ERROR);
  ui::Layout &issues = col.column(true);
  for (const int i : doc.seam_issues.index_range().take_front(INSPECT_LIST_ROWS)) {
    const GarmentSeamIssue &issue = doc.seam_issues[i];
    /* Short for the sidebar; picking the row shows both lengths and the ease. */
    SNPRINTF(line,
             IFACE_("缝 %d · 余 %+.1f mm%s"),
             issue.seam_id,
             issue.leftover_mm,
             issue.invalid ? IFACE_(" · 失效") :
             issue.pending ? IFACE_(" · 待定") :
                             "");
    /* Picks the first edge of side A, so the seam shows on the board. */
    const GarmentSeam *seam = nullptr;
    for (const GarmentSeam &iter : document->seams) {
      seam = iter.id == issue.seam_id ? &iter : seam;
    }
    const GarmentSeamInterval *first = seam != nullptr ? seam->side_a.first() : nullptr;
    if (first != nullptr) {
      inspect_pick_button(issues, line, ICON_NONE, first->piece_id, first->entity_uid);
    }
    else {
      issues.label(line, ICON_NONE);
    }
  }
  if (doc.seam_issues.size() > INSPECT_LIST_ROWS) {
    SNPRINTF(line, IFACE_("另有 %d 条"), int(doc.seam_issues.size()) - INSPECT_LIST_ROWS);
    col.label(line, ICON_NONE);
  }
}

static void inspect_panel_draw(const bContext *C, Panel *panel)
{
  Scene *scene = CTX_data_scene(C);
  ui::Layout &col = panel->layout->column(false);
  if (scene == nullptr || scene->garment == nullptr) {
    return;
  }
  GarmentDocument *document = scene->garment;
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  garment_tee_panel(C, col);
  const int piece_id = garment_id_int(&scene->id, GARMENT_PICK_PIECE_PROP, 0);
  const int uid = garment_id_int(&scene->id, GARMENT_PICK_ENTITY_PROP, 0);
  if (piece_id > 0 && uid > 0) {
    inspect_draw_edge(document, piece_id, uid, col.box().column(true));
  }
  inspect_draw_document(document, col);
  garment_unbind_sketches(document, held);
}

void garment_inspect_panel_register(ARegionType *art, PanelType *parent)
{
  PanelType *pt = MEM_new_zeroed<PanelType>("garment inspect panel");
  STRNCPY_UTF8(pt->idname, "VIEW3D_PT_garment_inspect");
  STRNCPY_UTF8(pt->label, N_("检查"));
  STRNCPY_UTF8(pt->category, parent->category);
  STRNCPY_UTF8(pt->translation_context, BLT_I18NCONTEXT_DEFAULT_BPYRNA);
  STRNCPY_UTF8(pt->parent_id, parent->idname);
  pt->draw = inspect_panel_draw;
  pt->poll = parent->poll;
  pt->parent = parent;
  BLI_addtail(&parent->children, BLI_genericNodeN(pt));
  BLI_addtail(&art->paneltypes, pt);
}

}  // namespace blender
