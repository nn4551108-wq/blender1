/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Garment operators. Business rules stay in BKE. This file does not call Python.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "DNA_ID.h"
#include "DNA_action_types.h"
#include "DNA_curve_types.h"
#include "DNA_material_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_sketch_types.h"

#include "MEM_guardedalloc.h"

#include "BLI_array.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_string.hh"
#include "BLI_time.hh"
#include "BLI_vector.hh"

#include "BKE_attribute.hh"
#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_garment.hh"
#include "BKE_global.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_material.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"

#include "GEO_garment_assembly.hh"
#include "GEO_garment_solver.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "BLT_translation.hh"

#include "ED_screen.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

static bool garment_document_new_poll(bContext *C)
{
  const Scene *scene = CTX_data_scene(C);
  return scene != nullptr && scene->garment == nullptr;
}

static bool garment_piece_from_sketch_poll(bContext *C)
{
  const Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    return false;
  }
  const Object *object = CTX_data_active_object(C);
  if (object == nullptr || object->data == nullptr) {
    return false;
  }
  return BKE_sketch_id_has(static_cast<const ID *>(object->data));
}

static wmOperatorStatus garment_document_new_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment != nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene already has a garment document");
    return OPERATOR_CANCELLED;
  }
  scene->garment = BKE_garment_document_new();
  DEG_id_tag_update(&scene->id, ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

void garment_assign_entity_uids(Sketch *sketch, Vector<int> &r_uids, bool *r_changed)
{
  const int count = sketch->entities_num;
  r_uids.resize(count);
  int next = sketch->next_uid > 1 ? sketch->next_uid : 1;
  if (sketch->entities != nullptr) {
    for (int i = 0; i < count; i++) {
      const int uid = sketch->entities[i].uid;
      if (uid + 1 > next) {
        next = uid + 1;
      }
    }
  }
  Vector<int> seen;
  bool changed = false;
  for (int i = 0; i < count; i++) {
    int uid = 0;
    SketchEntity &entity = sketch->entities[i];
    if ((entity.flag & SKETCH_ENT_DERIVED) == 0) {
      uid = entity.uid;
      bool duplicate = false;
      for (const int previous : seen) {
        if (previous == uid) {
          duplicate = true;
          break;
        }
      }
      if (uid <= 0 || duplicate) {
        uid = next;
        next++;
        entity.uid = uid;
        changed = true;
      }
      seen.append(uid);
    }
    r_uids[i] = uid;
  }
  if (sketch->next_uid != next) {
    sketch->next_uid = next;
    changed = true;
  }
  *r_changed = changed;
}

static wmOperatorStatus garment_piece_from_sketch_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  Object *object = CTX_data_active_object(C);
  if (scene == nullptr || scene->garment == nullptr || object == nullptr ||
      object->data == nullptr)
  {
    BKE_report(op->reports, RPT_ERROR, "No garment document or active sketch");
    return OPERATOR_CANCELLED;
  }
  ID *data_id = static_cast<ID *>(object->data);
  if (!BKE_sketch_id_has(data_id)) {
    BKE_report(op->reports, RPT_ERROR, "Active object has no sketch");
    return OPERATOR_CANCELLED;
  }

  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(scene->garment, &transaction)) {
    BKE_report(op->reports, RPT_ERROR, "Garment document failed precheck");
    return OPERATOR_CANCELLED;
  }

  const char *read_error = nullptr;
  Sketch *sketch = BKE_sketch_read_id(data_id, &read_error);
  if (sketch == nullptr) {
    BKE_garment_transaction_cancel(&transaction);
    BKE_report(
        op->reports, RPT_ERROR, read_error != nullptr ? read_error : "Could not read sketch");
    return OPERATOR_CANCELLED;
  }

  Vector<int> uids;
  bool uids_changed = false;
  if (sketch->entities_num > 0 && sketch->entities != nullptr) {
    garment_assign_entity_uids(sketch, uids, &uids_changed);
  }

  const char *piece_name = object->id.name[0] != '\0' ? object->id.name + 2 : "Piece";
  GarmentPiece *piece = BKE_garment_piece_add(transaction.candidate, object, piece_name);
  if (piece == nullptr) {
    BKE_sketch_free(sketch);
    BKE_garment_transaction_cancel(&transaction);
    BKE_report(op->reports, RPT_ERROR, "Could not add garment piece");
    return OPERATOR_CANCELLED;
  }
  for (const int uid : uids) {
    if (uid <= 0) {
      continue;
    }
    if (BKE_garment_geometry_ref_add_role(transaction.candidate,
                                          piece,
                                          object,
                                          uid,
                                          0.0,
                                          1.0,
                                          GARMENT_CURVE_DIRECTION_FORWARD,
                                          GARMENT_REF_OUTER) == nullptr)
    {
      BKE_sketch_free(sketch);
      BKE_garment_transaction_cancel(&transaction);
      BKE_report(op->reports, RPT_ERROR, "Could not store a sketch entity reference");
      return OPERATOR_CANCELLED;
    }
  }

  char message[256] = {};
  const eGarmentTransactionStatus status = BKE_garment_transaction_commit(
      &transaction, message, sizeof(message));
  if (status != GARMENT_TXN_OK) {
    BKE_sketch_free(sketch);
    BKE_report(
        op->reports, RPT_ERROR, message[0] != '\0' ? message : "Garment piece was not committed");
    return OPERATOR_CANCELLED;
  }

  if (uids_changed && !BKE_sketch_write_id(data_id, sketch)) {
    BKE_garment_undo(scene->garment);
    BKE_garment_redo_clear(scene->garment);
    BKE_sketch_free(sketch);
    BKE_report(op->reports, RPT_ERROR, "Could not store sketch entity UIDs");
    return OPERATOR_CANCELLED;
  }
  BKE_sketch_free(sketch);

  /* The new piece stands on the board. A layout failure does not undo the piece. */
  char layout_message[160];
  if (!garment_workspace_layout(CTX_data_main(C), scene, layout_message, sizeof(layout_message))) {
    BKE_report(op->reports, RPT_WARNING, layout_message);
  }

  DEG_id_tag_update(&scene->id, ID_RECALC_SYNC_TO_EVAL);
  if (uids_changed) {
    DEG_id_tag_update(data_id, ID_RECALC_GEOMETRY);
  }
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

void GARMENT_OT_document_new(wmOperatorType *ot)
{
  ot->name = "New Garment Document";
  ot->idname = "GARMENT_OT_document_new";
  ot->description = "Create an empty millimetre garment document on the scene";
  ot->exec = garment_document_new_exec;
  ot->poll = garment_document_new_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

void GARMENT_OT_piece_from_sketch(wmOperatorType *ot)
{
  ot->name = "Piece from Sketch";
  ot->idname = "GARMENT_OT_piece_from_sketch";
  ot->description = "Adopt the active sketch as a garment piece";
  ot->exec = garment_piece_from_sketch_exec;
  ot->poll = garment_piece_from_sketch_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

bool garment_has_document_poll(bContext *C)
{
  const Scene *scene = CTX_data_scene(C);
  return scene != nullptr && scene->garment != nullptr;
}

static GarmentPiece *garment_active_piece(GarmentDocument *document)
{
  if (document == nullptr) {
    return nullptr;
  }
  for (GarmentPiece &piece : document->pieces) {
    if (piece.id == document->active_piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

static wmOperatorStatus garment_piece_add_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(scene->garment, &transaction)) {
    BKE_report(op->reports, RPT_ERROR, "Garment document failed precheck");
    return OPERATOR_CANCELLED;
  }
  char name[64];
  RNA_string_get(op->ptr, "name", name);
  if (BKE_garment_piece_add(transaction.candidate, nullptr, name[0] != '\0' ? name : "Piece") ==
      nullptr)
  {
    BKE_garment_transaction_cancel(&transaction);
    BKE_report(op->reports, RPT_ERROR, "Could not add garment piece");
    return OPERATOR_CANCELLED;
  }
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    BKE_report(
        op->reports, RPT_ERROR, message[0] != '\0' ? message : "Garment piece was not committed");
    return OPERATOR_CANCELLED;
  }
  DEG_id_tag_update(&scene->id, ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_placement_set_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(scene->garment, &transaction)) {
    BKE_report(op->reports, RPT_ERROR, "Garment document failed precheck");
    return OPERATOR_CANCELLED;
  }
  GarmentPiece *piece = garment_active_piece(transaction.candidate);
  if (piece == nullptr) {
    BKE_garment_transaction_cancel(&transaction);
    BKE_report(op->reports, RPT_ERROR, "Garment document has no active piece");
    return OPERATOR_CANCELLED;
  }
  const int piece_id = piece->id;
  BKE_garment_piece_set_placement(piece,
                                  RNA_float_get(op->ptr, "x"),
                                  RNA_float_get(op->ptr, "y"),
                                  RNA_float_get(op->ptr, "rotation"),
                                  RNA_boolean_get(op->ptr, "flip_x"),
                                  RNA_boolean_get(op->ptr, "flip_y"));
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    BKE_report(
        op->reports, RPT_ERROR, message[0] != '\0' ? message : "Placement was not committed");
    return OPERATOR_CANCELLED;
  }
  GarmentPiece *committed = garment_active_piece(scene->garment);
  if (committed == nullptr || committed->id != piece_id) {
    BKE_report(op->reports, RPT_ERROR, "Placement changed the piece id");
    return OPERATOR_CANCELLED;
  }
  DEG_id_tag_update(&scene->id, ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_grain_set_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  GarmentTransaction transaction;
  if (!BKE_garment_transaction_begin(scene->garment, &transaction)) {
    BKE_report(op->reports, RPT_ERROR, "Garment document failed precheck");
    return OPERATOR_CANCELLED;
  }
  GarmentPiece *piece = garment_active_piece(transaction.candidate);
  if (piece == nullptr) {
    BKE_garment_transaction_cancel(&transaction);
    BKE_report(op->reports, RPT_ERROR, "Garment document has no active piece");
    return OPERATOR_CANCELLED;
  }
  piece->grain_angle_deg = RNA_float_get(op->ptr, "angle");
  char message[256] = {};
  if (BKE_garment_transaction_commit(&transaction, message, sizeof(message)) != GARMENT_TXN_OK) {
    BKE_report(op->reports, RPT_ERROR, message[0] != '\0' ? message : "Grain was not committed");
    return OPERATOR_CANCELLED;
  }
  DEG_id_tag_update(&scene->id, ID_RECALC_SYNC_TO_EVAL);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

void GARMENT_OT_grain_set(wmOperatorType *ot)
{
  ot->name = "Set Garment Grain";
  ot->idname = "GARMENT_OT_grain_set";
  ot->description =
      "Set the warp direction of the active piece, in degrees from the pattern X axis. "
      "90 runs the warp along the pattern Y axis, the usual centre-line grain";
  ot->exec = garment_grain_set_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna,
                "angle",
                90.0f,
                -360.0f,
                360.0f,
                "Angle",
                "Warp direction in degrees from the pattern X axis",
                -180.0f,
                180.0f);
}

static wmOperatorStatus garment_export_exec(bContext *C, wmOperator *op, const bool svg)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  char filepath[1024];
  RNA_string_get(op->ptr, "filepath", filepath);
  char message[256] = {};
  /* The pieces' geometry is in their sketches. */
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(scene->garment, held);
  const bool ok =
      svg ? BKE_garment_export_svg_file(scene->garment, filepath, message, sizeof(message)) :
            BKE_garment_export_dxf_file(scene->garment, filepath, message, sizeof(message));
  garment_unbind_sketches(scene->garment, held);
  if (!ok) {
    BKE_report(op->reports, RPT_ERROR, message[0] != '\0' ? message : "Garment export failed");
    return OPERATOR_CANCELLED;
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_export_svg_exec(bContext *C, wmOperator *op)
{
  return garment_export_exec(C, op, true);
}

static wmOperatorStatus garment_export_dxf_exec(bContext *C, wmOperator *op)
{
  return garment_export_exec(C, op, false);
}

void GARMENT_OT_piece_add(wmOperatorType *ot)
{
  ot->name = "Add Garment Piece";
  ot->idname = "GARMENT_OT_piece_add";
  ot->description = "Add an empty pattern piece to the garment document";
  ot->exec = garment_piece_add_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_string(ot->srna, "name", "Piece", 64, "Name", "Piece name");
}

void GARMENT_OT_placement_set(wmOperatorType *ot)
{
  ot->name = "Set Garment Placement";
  ot->idname = "GARMENT_OT_placement_set";
  ot->description = "Move, rotate, or flip the active piece without changing its net";
  ot->exec = garment_placement_set_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(
      ot->srna, "x", 0.0f, -1.0e6f, 1.0e6f, "X", "Placement X in millimetres", -1.0e5f, 1.0e5f);
  RNA_def_float(
      ot->srna, "y", 0.0f, -1.0e6f, 1.0e6f, "Y", "Placement Y in millimetres", -1.0e5f, 1.0e5f);
  RNA_def_float(ot->srna,
                "rotation",
                0.0f,
                -360.0f,
                360.0f,
                "Rotation",
                "Placement rotation in degrees",
                -360.0f,
                360.0f);
  RNA_def_boolean(ot->srna, "flip_x", false, "Flip X", "Flip placement in X");
  RNA_def_boolean(ot->srna, "flip_y", false, "Flip Y", "Flip placement in Y");
}

void GARMENT_OT_export_svg(wmOperatorType *ot)
{
  ot->name = "Export Garment SVG";
  ot->idname = "GARMENT_OT_export_svg";
  ot->description = "Export the net pattern as a millimetre SVG, refusing documents with errors";
  ot->exec = garment_export_svg_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER;
  RNA_def_string(ot->srna, "filepath", nullptr, 1024, "File Path", "SVG file path");
}

static wmOperatorStatus garment_export_dxf_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent * /*event*/)
{
  if (RNA_struct_property_is_set(op->ptr, "filepath")) {
    return garment_export_dxf_exec(C, op);
  }
  RNA_string_set(op->ptr, "filepath", "pattern.dxf");
  WM_event_add_fileselect(C, op);
  return OPERATOR_RUNNING_MODAL;
}

void GARMENT_OT_export_dxf(wmOperatorType *ot)
{
  ot->name = "Export Garment DXF";
  ot->idname = "GARMENT_OT_export_dxf";
  ot->description =
      "Export the pattern: net edges as exact lines, arcs and splines; cut line, notches, seam "
      "allowances, grain, internal lines and drills on their layers. Import reads it back";
  ot->exec = garment_export_dxf_exec;
  ot->invoke = garment_export_dxf_invoke;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER;
  WM_operator_properties_filesel(ot,
                                 FILE_TYPE_FOLDER | FILE_TYPE_TEXT,
                                 FILE_SPECIAL,
                                 FILE_SAVE,
                                 WM_FILESEL_FILEPATH,
                                 FILE_DEFAULTDISPLAY,
                                 FILE_SORT_DEFAULT);
  PropertyRNA *prop = RNA_def_string(
      ot->srna, "filter_glob", "*.dxf", 255, "Extension Filter", "");
  RNA_def_property_flag(prop, PROP_HIDDEN);
}

constexpr float GARMENT_HEM_Z = 40.0f;
constexpr float GARMENT_BODY_CLEARANCE = 80.0f;
constexpr float GARMENT_CAP_GAP = 36.0f;
/** Rise of the sleeve cap direction, before it is normalized. Keeps the copy rigid. */
constexpr float GARMENT_CAP_RISE = 0.18f;

int garment_id_int(const ID *id, const char *name, int fallback)
{
  if (id == nullptr || id->properties == nullptr) {
    return fallback;
  }
  IDProperty *prop = IDP_GetPropertyFromGroup(
      const_cast<IDProperty *>(static_cast<const IDProperty *>(id->properties)), name);
  if (prop == nullptr || prop->type != IDP_INT) {
    return fallback;
  }
  return prop->data.val;
}

void garment_id_int_set(ID *id, const char *name, int value)
{
  IDProperty *group = IDP_EnsureProperties(id);
  IDProperty *prop = IDP_GetPropertyFromGroup(group, name);
  if (prop != nullptr && prop->type != IDP_INT) {
    IDP_FreeFromGroup(group, prop);
    prop = nullptr;
  }
  if (prop == nullptr) {
    IDPropertyTemplate val{};
    val.i = value;
    IDP_AddToGroup(group, IDP_New(IDP_INT, &val, name));
    return;
  }
  IDP_int_set(prop, value);
}

double garment_id_double(const ID *id, const char *name, double fallback)
{
  if (id == nullptr || id->properties == nullptr) {
    return fallback;
  }
  IDProperty *prop = IDP_GetPropertyFromGroup(
      const_cast<IDProperty *>(static_cast<const IDProperty *>(id->properties)), name);
  if (prop == nullptr || prop->type != IDP_DOUBLE) {
    return fallback;
  }
  return IDP_double_get(prop);
}

void garment_id_double_set(ID *id, const char *name, double value)
{
  IDProperty *group = IDP_EnsureProperties(id);
  IDProperty *prop = IDP_GetPropertyFromGroup(group, name);
  if (prop != nullptr && prop->type != IDP_DOUBLE) {
    IDP_FreeFromGroup(group, prop);
    prop = nullptr;
  }
  if (prop == nullptr) {
    IDPropertyTemplate val{};
    val.d = value;
    IDP_AddToGroup(group, IDP_New(IDP_DOUBLE, &val, name));
    return;
  }
  IDP_double_set(prop, value);
}

static int garment_pack_edge(int piece_id, int uid)
{
  return (piece_id << 16) | (uid & 0xffff);
}

static void garment_unpack_edge(int packed, int &piece_id, int &uid)
{
  piece_id = (packed >> 16) & 0xffff;
  uid = packed & 0xffff;
}

static GarmentPiece *garment_piece_by_id(GarmentDocument *document, int piece_id)
{
  if (document == nullptr) {
    return nullptr;
  }
  for (GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

GarmentPiece *garment_piece_for_object(GarmentDocument *document, const Object *object)
{
  if (document == nullptr || object == nullptr) {
    return nullptr;
  }
  for (GarmentPiece &piece : document->pieces) {
    if (piece.sketch_object == object) {
      return &piece;
    }
  }
  return nullptr;
}

static bool garment_seam_has_edge(const GarmentSeam &seam, int piece_id, int uid)
{
  for (const GarmentSeamInterval &interval : seam.side_a) {
    if (interval.piece_id == piece_id && interval.entity_uid == uid) {
      return true;
    }
  }
  for (const GarmentSeamInterval &interval : seam.side_b) {
    if (interval.piece_id == piece_id && interval.entity_uid == uid) {
      return true;
    }
  }
  return false;
}

static const GarmentSeam *garment_ease_seam(const GarmentDocument *document)
{
  const GarmentSeam *best = nullptr;
  double best_abs = -1.0;
  if (document == nullptr) {
    return nullptr;
  }
  for (const GarmentSeam &seam : document->seams) {
    const double ease = std::fabs(seam.designed_ease_mm);
    if (best == nullptr || ease > best_abs) {
      best = &seam;
      best_abs = ease;
    }
  }
  return best;
}

static bool garment_seam_has_edge_any(const GarmentDocument *document, int piece_id, int uid);

/* System heap, not Blender's allocator: these outlive MEM_exit. */
static std::vector<std::string> garment_seam_edge_idents;
static std::vector<std::string> garment_seam_edge_labels;
static std::vector<EnumPropertyItem> garment_seam_edge_storage;

static const EnumPropertyItem *garment_seam_edge_items(bContext *C,
                                                       PointerRNA * /*ptr*/,
                                                       PropertyRNA * /*prop*/,
                                                       bool *r_free)
{
  garment_seam_edge_idents.clear();
  garment_seam_edge_labels.clear();
  garment_seam_edge_storage.clear();
  Scene *scene = CTX_data_scene(C);
  GarmentDocument *document = (scene != nullptr) ? scene->garment : nullptr;
  if (document != nullptr) {
    for (const GarmentPiece &piece : document->pieces) {
      for (const GarmentGeometryRef &ref : piece.refs) {
        if (ref.entity_uid <= 0 || !garment_seam_has_edge_any(document, piece.id, ref.entity_uid))
        {
          continue;
        }
        char ident[32];
        char label[96];
        SNPRINTF(ident, "P%dE%d", piece.id, ref.entity_uid);
        SNPRINTF(label, "%s   uid %d", piece.name, ref.entity_uid);
        garment_seam_edge_idents.push_back(std::string(ident));
        garment_seam_edge_labels.push_back(std::string(label));
        EnumPropertyItem item{};
        item.value = garment_pack_edge(piece.id, ref.entity_uid);
        item.description = "Seam edge on this piece";
        garment_seam_edge_storage.push_back(item);
      }
    }
  }
  if (garment_seam_edge_storage.empty()) {
    garment_seam_edge_idents.push_back(std::string("NONE"));
    garment_seam_edge_labels.push_back(std::string("No seam edge"));
    EnumPropertyItem item{};
    item.value = 0;
    item.description = "The document has no seam edges yet";
    garment_seam_edge_storage.push_back(item);
  }
  for (int i = 0; i < garment_seam_edge_storage.size(); i++) {
    garment_seam_edge_storage[i].identifier = garment_seam_edge_idents[i].c_str();
    garment_seam_edge_storage[i].name = garment_seam_edge_labels[i].c_str();
  }
  garment_seam_edge_storage.push_back({});
  *r_free = false;
  return garment_seam_edge_storage.data();
}

static bool garment_seam_has_edge_any(const GarmentDocument *document, int piece_id, int uid)
{
  if (document == nullptr) {
    return false;
  }
  for (const GarmentSeam &seam : document->seams) {
    if (garment_seam_has_edge(seam, piece_id, uid)) {
      return true;
    }
  }
  return false;
}

void garment_bind_sketches(GarmentDocument *document, Vector<GarmentSketchHold> &held)
{
  held.clear();
  if (document == nullptr) {
    return;
  }
  for (GarmentPiece &piece : document->pieces) {
    if (piece.sketch_object == nullptr || piece.sketch_object->data == nullptr) {
      continue;
    }
    const char *error = nullptr;
    Sketch *sketch = BKE_sketch_read_id(static_cast<ID *>(piece.sketch_object->data), &error);
    if (sketch == nullptr) {
      continue;
    }
    BKE_garment_sketch_bind(document, piece.id, sketch);
    held.append({piece.id, sketch});
  }
}

void garment_unbind_sketches(GarmentDocument *document, Vector<GarmentSketchHold> &held)
{
  for (GarmentSketchHold &hold : held) {
    if (document != nullptr) {
      BKE_garment_sketch_bind(document, hold.piece_id, nullptr);
    }
    BKE_sketch_free(hold.sketch);
    hold.sketch = nullptr;
  }
  held.clear();
}

const Sketch *garment_held_sketch(const Vector<GarmentSketchHold> &held, int piece_id)
{
  for (const GarmentSketchHold &hold : held) {
    if (hold.piece_id == piece_id && hold.sketch != nullptr) {
      return hold.sketch;
    }
  }
  return nullptr;
}

static bool garment_edge_length(const Vector<GarmentSketchHold> &held,
                                int piece_id,
                                int uid,
                                double &r_length)
{
  const Sketch *sketch = garment_held_sketch(held, piece_id);
  if (sketch == nullptr) {
    return false;
  }
  return BKE_garment_entity_length(sketch, uid, 0.0, 1.0, &r_length);
}

static void garment_store_seam_report(Scene *scene,
                                      const GarmentEaseReport &report,
                                      double edge_a,
                                      double edge_b)
{
  garment_id_int_set(&scene->id, "garment_seam_ok", report.ok);
  garment_id_int_set(&scene->id, "garment_seam_id", report.seam_id);
  garment_id_double_set(&scene->id, "garment_seam_edge_a", edge_a);
  garment_id_double_set(&scene->id, "garment_seam_edge_b", edge_b);
  garment_id_double_set(&scene->id, "garment_seam_side_a", report.side_a_length);
  garment_id_double_set(&scene->id, "garment_seam_side_b", report.side_b_length);
  garment_id_double_set(&scene->id, "garment_seam_ease", report.designed_ease);
  garment_id_double_set(&scene->id, "garment_seam_error", report.error);
}

static bool garment_prefill_seam_edges(GarmentDocument *document, int &r_a, int &r_b)
{
  const GarmentSeam *seam = garment_ease_seam(document);
  if (seam == nullptr || seam->side_a.first() == nullptr || seam->side_b.first() == nullptr) {
    return false;
  }
  const GarmentSeamInterval *side_a = seam->side_a.first();
  const GarmentSeamInterval *side_b = seam->side_b.first();
  r_a = garment_pack_edge(side_a->piece_id, side_a->entity_uid);
  r_b = garment_pack_edge(side_b->piece_id, side_b->entity_uid);
  return r_a != 0 && r_b != 0;
}

const char *garment_piece_label(const GarmentDocument *document, const int piece_id)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return piece.name;
    }
  }
  return "?";
}

int garment_report_seam_turns(const GarmentDocument *document,
                              ReportList *reports,
                              const eReportType type,
                              const int seam_id,
                              double &r_offset_mm)
{
  r_offset_mm = 0.0;
  Vector<GarmentSeamJunction> junctions;
  BKE_garment_seam_junctions(document, junctions);
  int turns = 0;
  for (const GarmentSeamJunction &junction : junctions) {
    if (seam_id > 0 && junction.seam_id != seam_id) {
      continue;
    }
    if (junction.other_param >= 0.0) {
      r_offset_mm = std::max(r_offset_mm, std::abs(junction.offset_mm));
    }
    if (junction.joined != 0) {
      continue;
    }
    turns++;
    BKE_reportf(reports,
                type,
                "Seam %d side %s doubles back: %s ends at (%.1f, %.1f) and %s starts at "
                "(%.1f, %.1f), and no seam joins those points. Reverse one of the two intervals",
                junction.seam_id,
                junction.side == 0 ? "A" : "B",
                garment_piece_label(document, junction.piece_end),
                junction.end_x,
                junction.end_y,
                garment_piece_label(document, junction.piece_start),
                junction.start_x,
                junction.start_y);
  }
  return turns;
}

static wmOperatorStatus garment_seam_check_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  GarmentDocument *document = scene->garment;
  int packed_a = RNA_enum_get(op->ptr, "edge_a");
  int packed_b = RNA_enum_get(op->ptr, "edge_b");
  if (packed_a == 0 || packed_b == 0) {
    if (!garment_prefill_seam_edges(document, packed_a, packed_b)) {
      BKE_report(op->reports, RPT_ERROR, "Pick two seam edges");
      return OPERATOR_CANCELLED;
    }
  }
  int piece_a = 0, uid_a = 0, piece_b = 0, uid_b = 0;
  garment_unpack_edge(packed_a, piece_a, uid_a);
  garment_unpack_edge(packed_b, piece_b, uid_b);

  const GarmentSeam *seam = nullptr;
  for (const GarmentSeam &candidate : document->seams) {
    if (garment_seam_has_edge(candidate, piece_a, uid_a) &&
        garment_seam_has_edge(candidate, piece_b, uid_b))
    {
      seam = &candidate;
      break;
    }
  }
  if (seam == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Those two edges are not on the same seam");
    return OPERATOR_CANCELLED;
  }

  const double ease_before = seam->designed_ease_mm;
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  GarmentEaseReport report;
  const bool walked = BKE_garment_seam_walk(document, seam, report);
  double edge_a = 0.0;
  double edge_b = 0.0;
  const bool length_a = garment_edge_length(held, piece_a, uid_a, edge_a);
  const bool length_b = garment_edge_length(held, piece_b, uid_b, edge_b);
  double junction_offset_mm = 0.0;
  const int turns = garment_report_seam_turns(
      document, op->reports, RPT_WARNING, seam->id, junction_offset_mm);
  garment_unbind_sketches(document, held);
  garment_id_int_set(&scene->id, "garment_seam_turns", turns);
  garment_id_double_set(&scene->id, "garment_seam_junction_offset_mm", junction_offset_mm);

  if (seam->designed_ease_mm != ease_before) {
    BKE_report(op->reports, RPT_ERROR, "Seam check changed the designed ease");
    return OPERATOR_CANCELLED;
  }
  if (!walked || !length_a || !length_b) {
    BKE_report(op->reports, RPT_ERROR, "Could not walk that seam");
    return OPERATOR_CANCELLED;
  }

  /* The walk already copied designed_ease. Do not write it back onto the seam. */
  report.designed_ease = ease_before;
  garment_store_seam_report(scene, report, edge_a, edge_b);
  BKE_reportf(op->reports,
              RPT_INFO,
              "Arc A %.3f mm  Arc B %.3f mm  Side A %.3f  Side B %.3f  Ease %.3f  Error %.3f",
              edge_a,
              edge_b,
              report.side_a_length,
              report.side_b_length,
              report.designed_ease,
              report.error);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_seam_check_invoke(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent * /*event*/)
{
  Scene *scene = CTX_data_scene(C);
  PropertyRNA *prop_a = RNA_struct_find_property(op->ptr, "edge_a");
  PropertyRNA *prop_b = RNA_struct_find_property(op->ptr, "edge_b");
  if (scene != nullptr && scene->garment != nullptr && prop_a != nullptr && prop_b != nullptr &&
      !RNA_property_is_set(op->ptr, prop_a) && !RNA_property_is_set(op->ptr, prop_b))
  {
    int packed_a = 0;
    int packed_b = 0;
    if (garment_prefill_seam_edges(scene->garment, packed_a, packed_b)) {
      RNA_property_enum_set(op->ptr, prop_a, packed_a);
      RNA_property_enum_set(op->ptr, prop_b, packed_b);
    }
  }
  if (G.background || CTX_wm_window(C) == nullptr) {
    return garment_seam_check_exec(C, op);
  }
  return WM_operator_props_dialog_popup(C, op, 420, "核对缝线", "核对");
}

static bool garment_boundary_bounds(
    const Sketch *sketch, float &min_x, float &min_y, float &max_x, float &max_y)
{
  if (sketch == nullptr || sketch->points == nullptr || sketch->entities == nullptr ||
      sketch->points_num <= 0)
  {
    return false;
  }
  Vector<char> used(sketch->points_num, 0);
  bool any = false;
  for (int i = 0; i < sketch->entities_num; i++) {
    const SketchEntity &entity = sketch->entities[i];
    if ((entity.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_HIDDEN)) != 0) {
      continue;
    }
    auto mark = [&](int point) {
      if (point >= 0 && point < sketch->points_num) {
        used[point] = 1;
        any = true;
      }
    };
    if (entity.type == SKETCH_ENT_LINE) {
      mark(entity.p0);
      mark(entity.p1);
    }
    else if (entity.type == SKETCH_ENT_ARC && entity.p1 >= 0) {
      mark(entity.p1);
      mark(entity.p2);
    }
  }
  if (!any) {
    return false;
  }
  min_x = min_y = 1.0e30f;
  max_x = max_y = -1.0e30f;
  for (int i = 0; i < sketch->points_num; i++) {
    if (used[i] == 0) {
      continue;
    }
    min_x = std::min(min_x, sketch->points[i].co[0]);
    min_y = std::min(min_y, sketch->points[i].co[1]);
    max_x = std::max(max_x, sketch->points[i].co[0]);
    max_y = std::max(max_y, sketch->points[i].co[1]);
  }
  return min_x <= max_x && min_y <= max_y;
}

static bool garment_torso_span(const Object *torso, float &min_y, float &max_y)
{
  if (torso == nullptr || torso->type != OB_MESH || torso->data == nullptr) {
    return false;
  }
  const Mesh *mesh = reinterpret_cast<const Mesh *>(torso->data);
  if (mesh->verts_num <= 0) {
    return false;
  }
  min_y = 1.0e30f;
  max_y = -1.0e30f;
  for (const float3 &position : mesh->vert_positions()) {
    min_y = std::min(min_y, position.y);
    max_y = std::max(max_y, position.y);
  }
  return min_y <= max_y;
}

static void garment_mat_axes(float r_mat[4][4],
                             const float origin[3],
                             const float x_axis[3],
                             const float y_axis[3])
{
  float x[3], y[3], z[3];
  copy_v3_v3(x, x_axis);
  copy_v3_v3(y, y_axis);
  normalize_v3(x);
  normalize_v3(y);
  cross_v3_v3v3(z, x, y);
  normalize_v3(z);
  cross_v3_v3v3(y, z, x);
  normalize_v3(y);
  unit_m4(r_mat);
  r_mat[0][0] = x[0];
  r_mat[1][0] = y[0];
  r_mat[2][0] = z[0];
  r_mat[3][0] = origin[0];
  r_mat[0][1] = x[1];
  r_mat[1][1] = y[1];
  r_mat[2][1] = z[1];
  r_mat[3][1] = origin[1];
  r_mat[0][2] = x[2];
  r_mat[1][2] = y[2];
  r_mat[2][2] = z[2];
  r_mat[3][2] = origin[2];
}

static bool garment_body_frame(const Sketch *sketch,
                               const Vector<GarmentSketchHold> &held,
                               const GarmentSeam *seam,
                               int piece_id,
                               float &seam_x,
                               float &seam_y)
{
  if (sketch == nullptr || seam == nullptr) {
    return false;
  }
  double sx = 0.0;
  double sy = 0.0;
  int count = 0;
  auto take = [&](const ListBaseT<GarmentSeamInterval> &side) {
    for (const GarmentSeamInterval &interval : side) {
      if (interval.piece_id != piece_id) {
        continue;
      }
      double x = 0.0;
      double y = 0.0;
      if (!BKE_garment_net_point(sketch, interval.entity_uid, 0.5, &x, &y)) {
        continue;
      }
      sx += x;
      sy += y;
      count++;
    }
  };
  take(seam->side_a);
  take(seam->side_b);
  if (count == 0) {
    return false;
  }
  seam_x = float(sx / double(count));
  seam_y = float(sy / double(count));
  (void)held;
  return true;
}

static GarmentPiece *garment_sleeve_mate(GarmentDocument *document,
                                         const GarmentSeam *seam,
                                         int self_id)
{
  if (document == nullptr || seam == nullptr) {
    return nullptr;
  }
  GarmentPiece *fallback = nullptr;
  auto consider = [&](const ListBaseT<GarmentSeamInterval> &side) {
    for (const GarmentSeamInterval &interval : side) {
      if (interval.piece_id == self_id) {
        continue;
      }
      GarmentPiece *piece = garment_piece_by_id(document, interval.piece_id);
      if (piece == nullptr) {
        continue;
      }
      if (STREQ(piece->name, "Front")) {
        fallback = piece;
        return true;
      }
      if (fallback == nullptr) {
        fallback = piece;
      }
    }
    return false;
  };
  if (consider(seam->side_b) && fallback != nullptr && STREQ(fallback->name, "Front")) {
    return fallback;
  }
  consider(seam->side_a);
  return fallback;
}

static bool garment_read_piece_sketch(GarmentPiece *piece, Sketch **r_sketch)
{
  *r_sketch = nullptr;
  if (piece == nullptr || piece->sketch_object == nullptr || piece->sketch_object->data == nullptr)
  {
    return false;
  }
  const char *error = nullptr;
  *r_sketch = BKE_sketch_read_id(static_cast<ID *>(piece->sketch_object->data), &error);
  return *r_sketch != nullptr;
}

static bool garment_is_piece_object(const GarmentDocument *document, const Object *object)
{
  if (document == nullptr || object == nullptr) {
    return false;
  }
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.sketch_object == object) {
      return true;
    }
  }
  return false;
}

void garment_workspace_visibility(Main *bmain, Scene *scene)
{
  if (bmain == nullptr || scene == nullptr) {
    return;
  }
  const GarmentDocument *document = scene->garment;
  const Object *preview = garment_preview_object(bmain);
  const bool show_seams = garment_id_int(&scene->id, "garment_show_seams", 1) != 0;
  const double form_t = (preview != nullptr) ?
                            garment_id_double(&preview->id, "garment_form_t", 1.0) :
                            1.0;
  for (Object &object : bmain->objects) {
    const bool worn = garment_id_int(&object.id, "garment_worn", 0) == 1;
    const bool piece = garment_is_piece_object(document, &object);
    const bool workspace = document != nullptr && (&object == document->board_object ||
                                                   &object == document->avatar_object);
    const bool preview_mesh = garment_id_int(&object.id, "garment_preview_mesh", 0) == 1;
    const bool seam_line = garment_id_int(&object.id, "garment_seam_line", 0) == 1;
    const bool sewing_pair = garment_id_int(&object.id, "garment_sewing_pair", 0) == 1;
    const bool rigid_copy = worn && !preview_mesh && !seam_line &&
                            garment_id_int(&object.id, "garment_role", -1) >= 0;
    if (!worn && !piece && !workspace && !preview_mesh && !seam_line) {
      continue;
    }
    const bool hide = (rigid_copy && preview != nullptr) || (seam_line && !show_seams) ||
                      (sewing_pair && form_t >= 0.999);
    if (hide) {
      object.visibility_flag |= OB_HIDE_VIEWPORT | OB_HIDE_RENDER;
    }
    else {
      object.visibility_flag &= ~(OB_HIDE_VIEWPORT | OB_HIDE_RENDER);
    }
    DEG_id_tag_update(&object.id, ID_RECALC_SYNC_TO_EVAL);
  }
}

/**
 * Pattern x of a body piece's centre front or back: the centre line of an unfolded piece, else
 * the fold edge, opposite the side its armhole is on.
 */
static float garment_centre_x(const GarmentPiece *piece,
                              const Sketch *sketch,
                              const bool armhole_on_max_x,
                              const float min_x,
                              const float max_x)
{
  if (piece != nullptr && piece->symmetry_entity_uid != 0) {
    for (const GarmentGeometryRef &ref : piece->refs) {
      double x = 0.0;
      double y = 0.0;
      if (ref.entity_uid == piece->symmetry_entity_uid && ref.role == GARMENT_REF_SYMMETRY &&
          BKE_garment_net_point(sketch, ref.entity_uid, 0.5, &x, &y))
      {
        return float(x);
      }
    }
  }
  return armhole_on_max_x ? min_x : max_x;
}

/**
 * Pattern y of the shoulder point: the highest outline point on the armhole side.
 * The neck point is higher, but it sits on the centre side.
 */
static bool garment_shoulder_y(const Sketch *sketch,
                               const float min_x,
                               const float max_x,
                               const bool armhole_on_max_x,
                               float &r_y)
{
  if (sketch == nullptr || sketch->points == nullptr) {
    return false;
  }
  Vector<char> used(sketch->points_num, 0);
  for (int i = 0; i < sketch->entities_num; i++) {
    const SketchEntity &entity = sketch->entities[i];
    if ((entity.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_HIDDEN)) != 0) {
      continue;
    }
    auto mark = [&](int point) {
      if (point >= 0 && point < sketch->points_num) {
        used[point] = 1;
      }
    };
    if (entity.type == SKETCH_ENT_LINE) {
      mark(entity.p0);
      mark(entity.p1);
    }
    else if (entity.type == SKETCH_ENT_ARC && entity.p1 >= 0) {
      mark(entity.p1);
      mark(entity.p2);
    }
  }
  const float mid = 0.5f * (min_x + max_x);
  bool found = false;
  for (int i = 0; i < sketch->points_num; i++) {
    if (used[i] == 0) {
      continue;
    }
    const float x = sketch->points[i].co[0];
    const bool outward = armhole_on_max_x ? x >= mid : x <= mid;
    if (!outward) {
      continue;
    }
    const float y = sketch->points[i].co[1];
    if (!found || y > r_y) {
      r_y = y;
      found = true;
    }
  }
  return found;
}

/**
 * Hem height so the shoulder point sits on the top of the shoulder.
 * Without that height, the neckline sits on the neck-side point. Bodies that
 * carry neither keep the short-torso hem.
 */
static float garment_hem_z(const Object *torso,
                           const Sketch *sketch,
                           const float min_x,
                           const float min_y,
                           const float max_x,
                           const float max_y,
                           const bool armhole_on_max_x)
{
  const double shoulder = garment_id_double(&torso->id, "garment_shoulder_z", 0.0);
  float shoulder_y = 0.0f;
  if (shoulder > 0.0 && garment_shoulder_y(sketch, min_x, max_x, armhole_on_max_x, shoulder_y)) {
    return float(shoulder - double(shoulder_y - min_y));
  }
  const double neck = garment_id_double(&torso->id, "garment_neck_z", 0.0);
  const float span = max_y - min_y;
  if (neck > double(span) + 1.0) {
    return float(neck - span);
  }
  return GARMENT_HEM_Z;
}

static bool garment_place_frame(GarmentDocument *document,
                                GarmentPiece *piece,
                                int role,
                                const Object *torso,
                                float r_mat[4][4],
                                char *r_message,
                                size_t message_len)
{
  Sketch *self_sketch = nullptr;
  if (!garment_read_piece_sketch(piece, &self_sketch)) {
    BLI_snprintf(r_message, message_len, "The piece has no sketch");
    return false;
  }
  float min_x = 0.0f, min_y = 0.0f, max_x = 0.0f, max_y = 0.0f;
  if (!garment_boundary_bounds(self_sketch, min_x, min_y, max_x, max_y)) {
    BKE_sketch_free(self_sketch);
    BLI_snprintf(r_message, message_len, "The piece has no outline");
    return false;
  }
  float torso_min_y = -120.0f;
  float torso_max_y = 120.0f;
  if (!garment_torso_span(torso, torso_min_y, torso_max_y)) {
    BKE_sketch_free(self_sketch);
    BLI_snprintf(r_message, message_len, "Torso has no mesh");
    return false;
  }

  const GarmentSeam *seam = garment_ease_seam(document);
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  float seam_x = (min_x + max_x) * 0.5f;
  float seam_y = (min_y + max_y) * 0.5f;
  garment_body_frame(self_sketch, held, seam, piece->id, seam_x, seam_y);

  if (role == GARMENT_PLACE_FRONT || role == GARMENT_PLACE_BACK) {
    const bool seam_on_max_x = seam_x >= (min_x + max_x) * 0.5f;
    /* The centre front or back goes to the body's middle: a half piece's fold edge, or the
     * centre line of an unfolded one. */
    const float centre_x = garment_centre_x(piece, self_sketch, seam_on_max_x, min_x, max_x);
    const float hem = garment_hem_z(torso, self_sketch, min_x, min_y, max_x, max_y, seam_on_max_x);
    const float origin[3] = {
        seam_on_max_x ? -centre_x : centre_x,
        (role == GARMENT_PLACE_FRONT) ? (torso_min_y - GARMENT_BODY_CLEARANCE) :
                                        (torso_max_y + GARMENT_BODY_CLEARANCE),
        hem - min_y,
    };
    const float x_axis[3] = {seam_on_max_x ? 1.0f : -1.0f, 0.0f, 0.0f};
    const float y_axis[3] = {0.0f, 0.0f, 1.0f};
    garment_mat_axes(r_mat, origin, x_axis, y_axis);
    garment_unbind_sketches(document, held);
    BKE_sketch_free(self_sketch);
    return true;
  }

  GarmentPiece *mate = garment_sleeve_mate(document, seam, piece->id);
  Sketch *mate_sketch = nullptr;
  float mate_min_x = 0.0f, mate_min_y = 0.0f, mate_max_x = 270.0f, mate_max_y = 400.0f;
  float mate_seam_x = mate_max_x;
  float mate_seam_y = mate_max_y;
  bool have_mate = false;
  /* From the mate's centre line to the side its armhole is on. */
  float mate_half = 270.0f;
  if (garment_read_piece_sketch(mate, &mate_sketch) &&
      garment_boundary_bounds(mate_sketch, mate_min_x, mate_min_y, mate_max_x, mate_max_y))
  {
    have_mate = true;
    garment_body_frame(mate_sketch, held, seam, mate->id, mate_seam_x, mate_seam_y);
    const bool mate_on_max = mate_seam_x >= (mate_min_x + mate_max_x) * 0.5f;
    const float mate_centre = garment_centre_x(
        mate, mate_sketch, mate_on_max, mate_min_x, mate_max_x);
    mate_half = mate_on_max ? mate_max_x - mate_centre : mate_centre - mate_min_x;
  }
  const float cap_world_x = mate_half + GARMENT_CAP_GAP;
  const float hem = garment_hem_z(torso,
                                  have_mate ? mate_sketch : self_sketch,
                                  have_mate ? mate_min_x : min_x,
                                  have_mate ? mate_min_y : min_y,
                                  have_mate ? mate_max_x : max_x,
                                  have_mate ? mate_max_y : max_y,
                                  have_mate ? (mate_seam_x >= (mate_min_x + mate_max_x) * 0.5f) :
                                              (seam_x >= (min_x + max_x) * 0.5f));
  const float z_arm = hem + ((have_mate ? mate_seam_y : max_y) - (have_mate ? mate_min_y : min_y));

  const float center_x = (min_x + max_x) * 0.5f;
  const float center_y = (min_y + max_y) * 0.5f;
  float toward_x = seam_x - center_x;
  float toward_y = seam_y - center_y;
  if (std::hypot(toward_x, toward_y) < 1.0e-4f) {
    toward_x = 0.0f;
    toward_y = 1.0f;
  }
  const float toward_len = std::hypot(toward_x, toward_y);
  toward_x /= toward_len;
  toward_y /= toward_len;
  float across_x = -toward_y;
  float across_y = toward_x;
  if (across_x < 0.0f) {
    across_x = -across_x;
    across_y = -across_y;
  }
  const float rise[3] = {-1.0f, 0.0f, GARMENT_CAP_RISE};
  float toward_world[3];
  copy_v3_v3(toward_world, rise);
  normalize_v3(toward_world);
  const float across_world[3] = {0.0f, 1.0f, 0.0f};
  float image_x[3], image_y[3];
  for (int axis = 0; axis < 3; axis++) {
    image_x[axis] = across_world[axis] * across_x + toward_world[axis] * toward_x;
    image_y[axis] = across_world[axis] * across_y + toward_world[axis] * toward_y;
  }
  const float across_pos = (seam_x - center_x) * across_x + (seam_y - center_y) * across_y;
  const float target[3] = {cap_world_x, across_pos, z_arm};
  float origin[3];
  copy_v3_v3(origin, target);
  madd_v3_v3fl(origin, image_x, -seam_x);
  madd_v3_v3fl(origin, image_y, -seam_y);
  garment_mat_axes(r_mat, origin, image_x, image_y);

  garment_unbind_sketches(document, held);
  BKE_sketch_free(mate_sketch);
  BKE_sketch_free(self_sketch);
  return true;
}

static void garment_remove_worn(Main *bmain, int role)
{
  Vector<Object *> doomed;
  for (Object &object : bmain->objects) {
    if (garment_id_int(&object.id, "garment_worn", 0) == 1 &&
        garment_id_int(&object.id, "garment_role", -1) == role)
    {
      doomed.append(&object);
    }
  }
  for (Object *object : doomed) {
    BKE_id_delete(bmain, object);
  }
}

static bool garment_seam_has_piece(const GarmentSeam *seam, const int piece_id)
{
  if (seam == nullptr) {
    return false;
  }
  for (const ListBaseT<GarmentSeamInterval> *side : {&seam->side_a, &seam->side_b}) {
    for (const GarmentSeamInterval &interval : *side) {
      if (interval.piece_id == piece_id) {
        return true;
      }
    }
  }
  return false;
}

/** The placement role of a body part, or -1 for a part that has no placement yet. */
static int garment_part_place_role(const int part)
{
  switch (part) {
    case GARMENT_PART_FRONT:
      return GARMENT_PLACE_FRONT;
    case GARMENT_PART_BACK:
      return GARMENT_PLACE_BACK;
    case GARMENT_PART_SLEEVE_RIGHT:
    case GARMENT_PART_SLEEVE_LEFT:
      return GARMENT_PLACE_SLEEVE;
    default:
      return -1;
  }
}

static wmOperatorStatus garment_place_on_body_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  Main *bmain = CTX_data_main(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (scene == nullptr || bmain == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  Object *source = CTX_data_active_object(C);
  GarmentPiece *piece = garment_piece_for_object(scene->garment, source);
  if (piece == nullptr || source == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a flat pattern piece");
    return OPERATOR_CANCELLED;
  }
  /* A clone shares its original's curve, so the object names either. Of a pair, the one sewn
   * on the main seam is placed and its twin takes the mirror copy. */
  if (piece->mirror_piece_id != 0) {
    const GarmentSeam *main = garment_ease_seam(scene->garment);
    GarmentPiece *twin = garment_piece_by_id(scene->garment, piece->mirror_piece_id);
    if (twin != nullptr && !garment_seam_has_piece(main, piece->id) &&
        garment_seam_has_piece(main, twin->id))
    {
      piece = twin;
    }
  }
  source = piece->sketch_object;
  /* An unfolded piece is whole: it has no mirror copy. */
  bool unfolded = false;
  for (const GarmentGeometryRef &ref : piece->refs) {
    unfolded |= piece->symmetry_entity_uid != 0 && ref.entity_uid == piece->symmetry_entity_uid &&
                ref.role == GARMENT_REF_SYMMETRY;
  }
  const int mirror_piece_id = piece->mirror_piece_id;
  Object *torso = scene->garment->avatar_object;
  if (torso == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Set an avatar first");
    return OPERATOR_CANCELLED;
  }
  int role = RNA_enum_get(op->ptr, "role");
  if (!RNA_struct_property_is_set(op->ptr, "role")) {
    role = garment_part_place_role(piece->body_part);
    if (role < 0) {
      BKE_report(op->reports,
                 RPT_ERROR,
                 "The piece has no body part to place by: set one, or pick a role");
      return OPERATOR_CANCELLED;
    }
  }
  float mat[4][4];
  char message[160] = {};
  if (!garment_place_frame(scene->garment, piece, role, torso, mat, message, sizeof(message))) {
    BKE_report(op->reports, RPT_ERROR, message[0] != '\0' ? message : "Could not place the piece");
    return OPERATOR_CANCELLED;
  }

  garment_remove_worn(bmain, role);
  Object *copy = BKE_object_duplicate(bmain, source, eDupli_ID_Flags(0), 0);
  if (copy == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not copy the pattern piece");
    return OPERATOR_CANCELLED;
  }
  const char *worn_name = (role == GARMENT_PLACE_BACK)   ? "BackOnBody" :
                          (role == GARMENT_PLACE_SLEEVE) ? "SleeveOnBody" :
                                                           "FrontOnBody";
  BKE_id_rename(*bmain, copy->id, worn_name);
  BKE_collection_object_add_from(bmain, scene, source, copy);
  copy->parent = torso;
  unit_m4(copy->parentinv);
  BKE_object_apply_mat4(copy, mat, false, false);
  garment_id_int_set(&copy->id, "garment_worn", 1);
  garment_id_int_set(&copy->id, "garment_role", role);
  garment_id_int_set(&copy->id, "garment_mirror", 0);
  garment_id_int_set(&copy->id, "garment_slot", role);
  garment_id_int_set(&copy->id, GARMENT_WORN_PIECE_PROP, piece->id);
  /* The other side: a half piece's mirror image for show, or the twin's own placement. */
  Object *mirror = unfolded ? nullptr : BKE_object_duplicate(bmain, copy, eDupli_ID_Flags(0), 0);
  if (mirror != nullptr) {
    const char *mirror_name = (role == GARMENT_PLACE_BACK)   ? "BackOnBody.L" :
                              (role == GARMENT_PLACE_SLEEVE) ? "SleeveOnBody.L" :
                                                               "FrontOnBody.L";
    BKE_id_rename(*bmain, mirror->id, mirror_name);
    BKE_collection_object_add_from(bmain, scene, source, mirror);
    mirror->parent = torso;
    unit_m4(mirror->parentinv);
    float mirror_mat[4][4];
    BKE_object_to_mat4(copy, mirror_mat);
    mirror_mat[3][0] = -mirror_mat[3][0];
    mirror_mat[0][0] = -mirror_mat[0][0];
    mirror_mat[1][0] = -mirror_mat[1][0];
    mirror_mat[2][0] = -mirror_mat[2][0];
    BKE_object_apply_mat4(mirror, mirror_mat, false, false);
    garment_id_int_set(&mirror->id, "garment_worn", 1);
    garment_id_int_set(&mirror->id, "garment_role", role);
    garment_id_int_set(&mirror->id, "garment_mirror", 1);
    garment_id_int_set(&mirror->id, "garment_slot", (role == GARMENT_PLACE_SLEEVE) ? 3 : 4);
    garment_id_int_set(&mirror->id, GARMENT_WORN_PIECE_PROP, mirror_piece_id);
  }
  garment_workspace_visibility(bmain, scene);
  if (view_layer != nullptr) {
    BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  }
  DEG_id_tag_update(&copy->id, ID_RECALC_TRANSFORM);
  DEG_relations_tag_update(bmain);
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, copy);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  BKE_reportf(op->reports,
              RPT_INFO,
              "Placed %s on the avatar. The flat pattern stays on the board.",
              worn_name);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_place_on_body_invoke(bContext *C,
                                                     wmOperator *op,
                                                     const wmEvent * /*event*/)
{
  if (G.background || CTX_wm_window(C) == nullptr) {
    return garment_place_on_body_exec(C, op);
  }
  /* The dialog starts at the role of the piece's body part. */
  const Scene *scene = CTX_data_scene(C);
  const GarmentPiece *piece = garment_piece_for_object(scene->garment, CTX_data_active_object(C));
  if (piece != nullptr && !RNA_struct_property_is_set(op->ptr, "role")) {
    const int role = garment_part_place_role(piece->body_part);
    if (role >= 0) {
      RNA_enum_set(op->ptr, "role", role);
    }
  }
  return WM_operator_props_dialog_popup(C, op, 360, "放到身上", "放置");
}

static bool garment_place_poll(bContext *C)
{
  const Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    return false;
  }
  const Object *object = CTX_data_active_object(C);
  return garment_piece_for_object(scene->garment, object) != nullptr;
}

void GARMENT_OT_seam_check(wmOperatorType *ot)
{
  ot->name = "Check Seam";
  ot->idname = "GARMENT_OT_seam_check";
  ot->description =
      "Pick two seam edges and report their arc lengths, the designed ease, and the walk error";
  ot->invoke = garment_seam_check_invoke;
  ot->exec = garment_seam_check_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER;
  static const EnumPropertyItem dummy_items[] = {
      {0, "NONE", 0, "No seam edge", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  PropertyRNA *edge_a = RNA_def_enum(
      ot->srna, "edge_a", dummy_items, 0, "Edge A", "First seam edge");
  RNA_def_enum_funcs(edge_a, garment_seam_edge_items);
  PropertyRNA *edge_b = RNA_def_enum(
      ot->srna, "edge_b", dummy_items, 0, "Edge B", "Second seam edge");
  RNA_def_enum_funcs(edge_b, garment_seam_edge_items);
}

void GARMENT_OT_place_on_body(wmOperatorType *ot)
{
  ot->name = "Place on Body";
  ot->idname = "GARMENT_OT_place_on_body";
  ot->description =
      "Move a rigid copy of the selected flat piece onto the torso. The pattern board stays put";
  ot->invoke = garment_place_on_body_invoke;
  ot->exec = garment_place_on_body_exec;
  ot->poll = garment_place_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem role_items[] = {
      {GARMENT_PLACE_FRONT, "FRONT", 0, "前片", "Center front toward the front of the torso"},
      {GARMENT_PLACE_BACK, "BACK", 0, "后片", "Center back toward the back of the torso"},
      {GARMENT_PLACE_SLEEVE, "SLEEVE", 0, "袖片", "Sleeve cap toward the armhole"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  PropertyRNA *prop = RNA_def_enum(ot->srna,
                                   "role",
                                   role_items,
                                   GARMENT_PLACE_FRONT,
                                   "Role",
                                   "Where this piece sits on the body. Unset takes the piece's "
                                   "body part");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
}

struct GarmentArrangeState {
  float loc[3];
  float off_x = 0.0f;
  float off_y = 0.0f;
  float bend = 0.0f;
  int mval[2];
  bool posed = false;
};

static wmOperatorStatus garment_arrange_exec(bContext *C, wmOperator *op)
{
  Object *object = CTX_data_active_object(C);
  if (object == nullptr || garment_id_int(&object->id, "garment_worn", 0) != 1 ||
      garment_id_int(&object->id, "garment_mirror", 0) == 1)
  {
    BKE_report(op->reports, RPT_ERROR, "Select a placed pattern piece");
    return OPERATOR_CANCELLED;
  }
  if (garment_arrangement_uses_point(object)) {
    float off_x = 0.0f, off_y = 0.0f, bend = 0.0f;
    garment_arrangement_pose_get(object, off_x, off_y, bend);
    if (!garment_arrangement_set_pose(C,
                                      object,
                                      off_x + RNA_float_get(op->ptr, "dx"),
                                      off_y + RNA_float_get(op->ptr, "dz"),
                                      bend))
    {
      BKE_report(op->reports, RPT_ERROR, "Could not move the arranged piece");
      return OPERATOR_CANCELLED;
    }
    return OPERATOR_FINISHED;
  }
  object->loc[0] += RNA_float_get(op->ptr, "dx");
  object->loc[1] += RNA_float_get(op->ptr, "dy");
  object->loc[2] += RNA_float_get(op->ptr, "dz");
  garment_id_double_set(&object->id, "garment_arrange_x", object->loc[0]);
  garment_id_double_set(&object->id, "garment_arrange_y", object->loc[1]);
  garment_id_double_set(&object->id, "garment_arrange_z", object->loc[2]);
  DEG_id_tag_update(&object->id, ID_RECALC_TRANSFORM);
  WM_event_add_notifier(C, NC_OBJECT | ND_TRANSFORM, object);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus garment_arrange_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  Object *object = CTX_data_active_object(C);
  GarmentArrangeState *state = static_cast<GarmentArrangeState *>(op->customdata);
  if (object == nullptr || state == nullptr) {
    return OPERATOR_CANCELLED;
  }
  if (event->type == EVT_ESCKEY) {
    if (state->posed) {
      garment_arrangement_set_pose(C, object, state->off_x, state->off_y, state->bend);
    }
    else {
      copy_v3_v3(object->loc, state->loc);
    }
    ED_workspace_status_text(C, nullptr);
    MEM_delete(state);
    op->customdata = nullptr;
    return OPERATOR_CANCELLED;
  }
  if (state->posed && (event->type == WHEELUPMOUSE || event->type == WHEELDOWNMOUSE) &&
      event->val == KM_PRESS)
  {
    const float sign = (event->type == WHEELUPMOUSE) ? 1.0f : -1.0f;
    state->bend += sign * DEG2RADF(5.0f);
    float dx = 0.0f, dy = 0.0f;
    const int now[2] = {event->mval[0], event->mval[1]};
    garment_arrangement_screen_offset(C, object, state->mval, now, dx, dy);
    garment_arrangement_set_pose(C, object, state->off_x + dx, state->off_y + dy, state->bend);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == MOUSEMOVE) {
    if (state->posed) {
      float dx = 0.0f, dy = 0.0f;
      const int now[2] = {event->mval[0], event->mval[1]};
      garment_arrangement_screen_offset(C, object, state->mval, now, dx, dy);
      garment_arrangement_set_pose(C, object, state->off_x + dx, state->off_y + dy, state->bend);
    }
    else {
      object->loc[0] = state->loc[0] + float(event->mval[0] - state->mval[0]) * 0.8f;
      object->loc[2] = state->loc[2] + float(event->mval[1] - state->mval[1]) * 0.8f;
      DEG_id_tag_update(&object->id, ID_RECALC_TRANSFORM);
      WM_event_add_notifier(C, NC_OBJECT | ND_TRANSFORM, object);
    }
  }
  if (event->type == LEFTMOUSE && event->val == KM_RELEASE) {
    if (!state->posed) {
      garment_id_double_set(&object->id, "garment_arrange_x", object->loc[0]);
      garment_id_double_set(&object->id, "garment_arrange_y", object->loc[1]);
      garment_id_double_set(&object->id, "garment_arrange_z", object->loc[2]);
    }
    ED_workspace_status_text(C, nullptr);
    MEM_delete(state);
    op->customdata = nullptr;
    return OPERATOR_FINISHED;
  }
  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus garment_arrange_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (G.background || event == nullptr) {
    return garment_arrange_exec(C, op);
  }
  Object *object = CTX_data_active_object(C);
  if (object == nullptr || garment_id_int(&object->id, "garment_worn", 0) != 1) {
    BKE_report(op->reports, RPT_ERROR, "Select a placed pattern piece");
    return OPERATOR_CANCELLED;
  }
  GarmentArrangeState *state = MEM_new<GarmentArrangeState>(__func__);
  copy_v3_v3(state->loc, object->loc);
  state->mval[0] = event->mval[0];
  state->mval[1] = event->mval[1];
  state->posed = garment_arrangement_uses_point(object);
  if (state->posed) {
    garment_arrangement_pose_get(object, state->off_x, state->off_y, state->bend);
    ED_workspace_status_text(
        C, IFACE_("拖动摆片：沿纸样移动，滚轮弯曲，松开确认，Esc 取消。安排点保持不变"));
  }
  op->customdata = state;
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

void GARMENT_OT_arrange(wmOperatorType *ot)
{
  ot->name = "Arrange Piece";
  ot->idname = "GARMENT_OT_arrange";
  ot->description =
      "Drag a placed piece around the avatar. An arranged piece slides on its pattern and "
      "bends with the wheel; the arrangement point stays put";
  ot->invoke = garment_arrange_invoke;
  ot->modal = garment_arrange_modal;
  ot->exec = garment_arrange_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_float(ot->srna,
                "dx",
                0.0f,
                -10000.0f,
                10000.0f,
                "X",
                "Millimetres in the avatar frame",
                -500.0f,
                500.0f);
  RNA_def_float(ot->srna,
                "dy",
                0.0f,
                -10000.0f,
                10000.0f,
                "Y",
                "Millimetres in the avatar frame",
                -500.0f,
                500.0f);
  RNA_def_float(ot->srna,
                "dz",
                0.0f,
                -10000.0f,
                10000.0f,
                "Z",
                "Millimetres in the avatar frame",
                -500.0f,
                500.0f);
}

void ED_operatortypes_garment()
{
  WM_operatortype_append(GARMENT_OT_document_new);
  WM_operatortype_append(GARMENT_OT_piece_from_sketch);
  WM_operatortype_append(GARMENT_OT_piece_add);
  WM_operatortype_append(GARMENT_OT_placement_set);
  WM_operatortype_append(GARMENT_OT_grain_set);
  WM_operatortype_append(GARMENT_OT_seam_check);
  WM_operatortype_append(GARMENT_OT_seam_add);
  WM_operatortype_append(GARMENT_OT_notch_add);
  WM_operatortype_append(GARMENT_OT_ref_role_set);
  WM_operatortype_append(GARMENT_OT_board_marks);
  WM_operatortype_append(GARMENT_OT_board_zones);
  WM_operatortype_append(GARMENT_OT_parts_from_zones);
  WM_operatortype_append(GARMENT_OT_piece_part_set);
  WM_operatortype_append(GARMENT_OT_board_draw);
  WM_operatortype_append(GARMENT_OT_piece_unfold);
  WM_operatortype_append(GARMENT_OT_piece_clone);
  WM_operatortype_append(GARMENT_OT_tee_create);
  WM_operatortype_append(GARMENT_OT_tee_check);
  WM_operatortype_append(GARMENT_OT_piece_edit);
  WM_operatortype_append(GARMENT_OT_notch_tool);
  WM_operatortype_append(GARMENT_OT_allowance_tool);
  WM_operatortype_append(GARMENT_OT_allowance_set);
  WM_operatortype_append(GARMENT_OT_dart_tool);
  WM_operatortype_append(GARMENT_OT_dart_add);
  WM_operatortype_append(GARMENT_OT_grain_tool);
  WM_operatortype_append(GARMENT_OT_board_pick);
  WM_operatortype_append(GARMENT_OT_sew);
  WM_operatortype_append(GARMENT_OT_seam_edit);
  WM_operatortype_append(GARMENT_OT_seam_resolve);
  WM_operatortype_append(GARMENT_OT_seam_reverse);
  WM_operatortype_append(GARMENT_OT_seam_delete);
  WM_operatortype_append(GARMENT_OT_place_on_body);
  WM_operatortype_append(GARMENT_OT_arrange);
  WM_operatortype_append(GARMENT_OT_arrangement);
  WM_operatortype_append(GARMENT_OT_arrangement_from_placement);
  WM_operatortype_append(GARMENT_OT_arrangement_reset);
  WM_operatortype_append(GARMENT_OT_build_mesh);
  WM_operatortype_append(GARMENT_OT_dynamics);
  WM_operatortype_append(GARMENT_OT_resew);
  WM_operatortype_append(GARMENT_OT_solve_stop);
  WM_operatortype_append(GARMENT_OT_form_factor);
  WM_operatortype_append(GARMENT_OT_seam_display);
  WM_operatortype_append(GARMENT_OT_avatar_set);
  WM_operatortype_append(GARMENT_OT_avatar_build);
  WM_operatortype_append(GARMENT_OT_workspace_layout);
  WM_operatortype_append(GARMENT_OT_view_frame);
  WM_operatortype_append(GARMENT_OT_export_svg);
  WM_operatortype_append(GARMENT_OT_export_dxf);
  WM_operatortype_append(GARMENT_OT_import_dxf);
}

void ED_keymap_garment(wmKeyConfig *keyconf)
{
  garment_sew_modal_keymap(keyconf);
  garment_board_draw_modal_keymap(keyconf);
}

}  // namespace blender
