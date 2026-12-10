/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * GARMENT_OT_import_dxf: pattern pieces from a DXF onto the board of the scene's garment. Each
 * piece becomes a flat sketch object on the board with its edges, notches, seam allowances, hem,
 * grain and body part (see #BKE_garment_import_dxf). A piece with a body part goes into that
 * part's zone, pieces sharing a zone side by side; the others go to the right of the zones. One
 * undo step. This file does not call Python.
 */

#include <cfloat>
#include <cstdio>
#include <string>

#include "MEM_guardedalloc.h"

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_sketch_types.h"

#include "BLI_fileops.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_garment_zones.hh"
#include "BKE_main.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "ED_object.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** Gap between imported pieces, and from the zones, in millimetres. */
constexpr double IMPORT_GAP_MM = 60.0;

static bool import_read(const char *filepath, std::string &r_text)
{
  const std::optional<Vector<char>> data = BLI_file_read_text_as_mem(filepath);
  if (!data.has_value()) {
    return false;
  }
  r_text.assign(data->data(), data->size());
  return true;
}

/** Bounds of a sketch's curves, in its millimetres: not its points, as an arc's centre can lie
 * far off the piece. */
static void import_bounds(const Sketch *sketch, double2 &r_min, double2 &r_max)
{
  constexpr int samples = 32;
  r_min = double2(DBL_MAX);
  r_max = double2(-DBL_MAX);
  for (int e = 0; e < sketch->entities_num; e++) {
    for (int i = 0; i <= samples; i++) {
      double2 p;
      if (BKE_garment_net_point(sketch, sketch->entities[e].uid, double(i) / samples, &p.x, &p.y))
      {
        r_min = math::min(r_min, p);
        r_max = math::max(r_max, p);
      }
    }
  }
  if (r_min.x > r_max.x) {
    r_min = r_max = double2(0.0);
  }
}

static wmOperatorStatus garment_import_dxf_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = scene->garment;
  Object *board = document->board_object;
  if (board == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Lay out the workspace first: the pieces go on its board");
    return OPERATOR_CANCELLED;
  }
  char filepath[FILE_MAX];
  RNA_string_get(op->ptr, "filepath", filepath);
  std::string text;
  if (!import_read(filepath, text)) {
    BKE_report(op->reports, RPT_ERROR, "Could not read the DXF file");
    return OPERATOR_CANCELLED;
  }
  char message[256] = {};
  GarmentDocument *imported = BKE_garment_import_dxf(text, message, sizeof(message));
  if (imported == nullptr) {
    BKE_report(op->reports, RPT_ERROR, message[0] != '\0' ? message : "Could not read the DXF");
    return OPERATOR_CANCELLED;
  }

  /* Where each piece goes: its zone, after the pieces already put there; or past the zones. */
  GarmentBoardZones zones;
  const bool have_zones = garment_board_zones_get(board, zones);
  Vector<double> zone_x;
  for (const GarmentBoardZone &zone : zones.zones) {
    zone_x.append(zone.min.x + IMPORT_GAP_MM);
  }
  double free_x = (have_zones ? zones.width : 0.0) + IMPORT_GAP_MM;

  Vector<Object *> objects;
  bool ok = true;
  const char *err = nullptr;
  int index = 0;
  for (const GarmentPiece &piece : imported->pieces) {
    const Sketch *sketch = BKE_garment_import_sketch(imported, index++);
    if (sketch == nullptr) {
      ok = false;
      break;
    }
    double2 low;
    double2 high;
    import_bounds(sketch, low, high);
    double2 location(free_x - low.x, -low.y);
    bool placed = false;
    for (const int z : zones.zones.index_range()) {
      if (have_zones && piece.body_part != GARMENT_PART_NONE &&
          zones.zones[z].part == piece.body_part)
      {
        location = double2(zone_x[z] - low.x, zones.zones[z].min.y + IMPORT_GAP_MM - low.y);
        zone_x[z] += (high.x - low.x) + IMPORT_GAP_MM;
        placed = true;
        break;
      }
    }
    if (!placed) {
      free_x += (high.x - low.x) + IMPORT_GAP_MM;
    }
    Object *object = garment_piece_object_new(C, board, piece.name, sketch, location, &err);
    if (object == nullptr) {
      ok = false;
      break;
    }
    objects.append(object);
  }
  Vector<int> piece_ids;
  if (ok) {
    ok = BKE_garment_import_merge(
        document, imported, objects, piece_ids, message, sizeof(message));
  }
  else {
    STRNCPY(message, err != nullptr ? err : "Could not make the piece objects");
  }
  BKE_garment_document_free(imported);
  if (!ok) {
    for (Object *object : objects) {
      ed::object::base_free_and_unlink(bmain, scene, object);
    }
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  BKE_reportf(op->reports, RPT_INFO, "Imported %d pieces", int(piece_ids.size()));
  DEG_relations_tag_update(bmain);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_import_dxf_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent * /*event*/)
{
  if (RNA_struct_property_is_set(op->ptr, "filepath")) {
    return garment_import_dxf_exec(C, op);
  }
  WM_event_add_fileselect(C, op);
  return OPERATOR_RUNNING_MODAL;
}

void GARMENT_OT_import_dxf(wmOperatorType *ot)
{
  ot->name = "Import Garment DXF";
  ot->idname = "GARMENT_OT_import_dxf";
  ot->description =
      "Add the pattern pieces of a DXF to the board: edges, notches, seam allowances, hems, "
      "grain and body part. Pieces with a body part go into its zone";
  ot->exec = garment_import_dxf_exec;
  ot->invoke = garment_import_dxf_invoke;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  WM_operator_properties_filesel(ot,
                                 FILE_TYPE_FOLDER | FILE_TYPE_TEXT,
                                 FILE_SPECIAL,
                                 FILE_OPENFILE,
                                 WM_FILESEL_FILEPATH,
                                 FILE_DEFAULTDISPLAY,
                                 FILE_SORT_DEFAULT);
  PropertyRNA *prop = RNA_def_string(
      ot->srna, "filter_glob", "*.dxf", 255, "Extension Filter", "");
  RNA_def_property_flag(prop, PROP_HIDDEN);
}

}  // namespace blender
