/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editor/io
 *
 * STEP/IGES import and export. OpenCASCADE reads the file into a B-rep,
 * which is converted to trimmed NURBS. Without the library the operators
 * run and report that it is not linked.
 */

#ifdef WITH_OPENCASCADE
#  include "io_step_occt.h"
#endif

#include "BLI_path_utils.hh"
#include "BLI_string.hh"

#include "BKE_context.hh"
#include "BKE_report.hh"

#include "DNA_space_types.h"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "io_rhino_import.h"


namespace blender {
static bool step_path_ok(const char *filepath)
{
  return filepath != nullptr && filepath[0] != '\0';
}

static wmOperatorStatus step_import_one(bContext *C, wmOperator *op, const char *filepath)
{
  if (!step_path_ok(filepath)) {
    BKE_report(op->reports, RPT_ERROR, "No filename given");
    return OPERATOR_CANCELLED;
  }
#ifndef WITH_OPENCASCADE
  (void)C;
  (void)filepath;
  BKE_report(op->reports, RPT_ERROR, "未链接 OpenCASCADE，不能读 STEP/IGES");
  return OPERATOR_CANCELLED;
#else
  return occt_import_cad(C, op->reports, filepath) > 0 ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
#endif
}

static wmOperatorStatus step_import_exec(bContext *C, wmOperator *op)
{
  char directory[FILE_MAX];
  RNA_string_get(op->ptr, "directory", directory);
  PropertyRNA *files = RNA_struct_find_property(op->ptr, "files");
  const int file_count = (files != nullptr) ? RNA_property_collection_length(op->ptr, files) : 0;
  if (file_count > 0 && directory[0] != '\0') {
    int done = 0;
    int failed = 0;
    RNA_PROP_BEGIN (op->ptr, itemptr, files) {
      char name[FILE_MAX];
      RNA_string_get(&itemptr, "name", name);
      if (name[0] == '\0') {
        continue;
      }
      char path[FILE_MAX];
      BLI_path_join(path, directory, name);
      if (step_import_one(C, op, path) == OPERATOR_FINISHED) {
        done++;
      }
      else {
        failed++;
      }
    }
    RNA_PROP_END;
    return done > 0 ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
  }
  char filepath[FILE_MAX];
  RNA_string_get(op->ptr, "filepath", filepath);
  return step_import_one(C, op, filepath);
}

static wmOperatorStatus step_export_exec(bContext *C, wmOperator *op)
{
  char filepath[FILE_MAX];
  RNA_string_get(op->ptr, "filepath", filepath);
  if (!step_path_ok(filepath)) {
    BKE_report(op->reports, RPT_ERROR, "No filename given");
    return OPERATOR_CANCELLED;
  }
#ifndef WITH_OPENCASCADE
  (void)C;
  (void)filepath;
  BKE_report(op->reports, RPT_ERROR, "未链接 OpenCASCADE，不能写 STEP/IGES");
  return OPERATOR_CANCELLED;
#else
  return occt_export_cad(C, op->reports, filepath) > 0 ? OPERATOR_FINISHED : OPERATOR_CANCELLED;
#endif
}

static wmOperatorStatus step_import_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  if (!RNA_struct_property_is_set(op->ptr, "filepath")) {
    RNA_string_set(op->ptr, "filepath", "");
  }
  WM_event_add_fileselect(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static void step_filesel(wmOperatorType *ot, const bool save)
{
  if (save) {
    WM_operator_properties_filesel(ot,
                                   FILE_TYPE_FOLDER,
                                   FILE_BLENDER,
                                   FILE_SAVE,
                                   WM_FILESEL_FILEPATH,
                                   FILE_DEFAULTDISPLAY,
                                   FILE_SORT_DEFAULT);
  }
  else {
    WM_operator_properties_filesel(ot,
                                   FILE_TYPE_FOLDER,
                                   FILE_BLENDER,
                                   FILE_OPENFILE,
                                   WM_FILESEL_FILEPATH | WM_FILESEL_FILES | WM_FILESEL_DIRECTORY,
                                   FILE_DEFAULTDISPLAY,
                                   FILE_SORT_DEFAULT);
  }
  PropertyRNA *prop = RNA_def_string(
      ot->srna, "filter_glob", "*.stp;*.step;*.igs;*.iges", 0, "Extension Filter", "");
  RNA_def_property_flag(prop, PROP_HIDDEN);
}

void WM_OT_step_import(wmOperatorType *ot)
{
  ot->name = "Import STEP/IGES";
  ot->idname = "WM_OT_step_import";
  ot->description =
      "Import a STEP or IGES file as NURBS surfaces with trims. "
      "Analytic faces are converted to NURBS. Lengths follow the scene unit scale";
  ot->invoke = step_import_invoke;
  ot->exec = step_import_exec;
  ot->poll = WM_operator_winactive;
  ot->flag = OPTYPE_UNDO | OPTYPE_REGISTER;
  step_filesel(ot, false);
}

void WM_OT_step_export(wmOperatorType *ot)
{
  ot->name = "Export STEP/IGES";
  ot->idname = "WM_OT_step_export";
  ot->description =
      "Export selected NURBS curves and surfaces, including trim loops, to STEP or IGES. "
      "File numbers and the unit label are meters";
  ot->invoke = step_import_invoke;
  ot->exec = step_export_exec;
  ot->poll = WM_operator_winactive;
  ot->flag = OPTYPE_UNDO | OPTYPE_REGISTER;
  step_filesel(ot, true);
}
}  // namespace blender
