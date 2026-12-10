/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup RNA
 */

#include "DNA_garment_types.h"

#include "RNA_define.hh"
#include "RNA_enum_types.hh"

#include "rna_internal.hh"

#ifdef RNA_RUNTIME
#  include <algorithm>
#  include <cmath>

#  include "MEM_guardedalloc.h"

#  include "BKE_garment.hh"
#  include "BKE_garment_board.hh"
#  include "BKE_garment_inspect.hh"
#  include "BKE_sketch.hh"
#endif

namespace blender {

const EnumPropertyItem rna_enum_garment_unit_items[] = {
    {GARMENT_UNIT_MILLIMETRE, "MILLIMETRES", 0, "Millimetres", "Document distances are millimetres"},
    {0, nullptr, 0, nullptr, nullptr},
};

const EnumPropertyItem rna_enum_garment_diagnostic_severity_items[] = {
    {GARMENT_DIAG_INFO, "INFO", 0, "Info", ""},
    {GARMENT_DIAG_WARNING, "WARNING", 0, "Warning", ""},
    {GARMENT_DIAG_ERROR, "ERROR", 0, "Error", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

const EnumPropertyItem rna_enum_garment_diagnostic_code_items[] = {
    {GARMENT_DIAG_OK, "OK", 0, "Ok", ""},
    {GARMENT_DIAG_MISSING_UID, "MISSING_UID", 0, "Missing UID", "Sketch entity UID was not found"},
    {GARMENT_DIAG_MISSING_SKETCH, "MISSING_SKETCH", 0, "Missing Sketch", ""},
    {GARMENT_DIAG_INVALID_REFERENCE, "INVALID_REFERENCE", 0, "Invalid Reference", ""},
    {GARMENT_DIAG_INVALID_DOCUMENT, "INVALID_DOCUMENT", 0, "Invalid Document", ""},
    {GARMENT_DIAG_INTERVAL, "INTERVAL", 0, "Interval", ""},
    {GARMENT_DIAG_SELF_INTERSECTION, "SELF_INTERSECTION", 0, "Self Intersection", ""},
    {GARMENT_DIAG_OFFSET_TOLERANCE, "OFFSET_TOLERANCE", 0, "Offset Tolerance", ""},
    {GARMENT_DIAG_DANGLING_REFERENCE, "DANGLING_REFERENCE", 0, "Dangling Reference", ""},
    {GARMENT_DIAG_EXPORT_BLOCKED, "EXPORT_BLOCKED", 0, "Export Blocked", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

const EnumPropertyItem rna_enum_garment_ref_role_items[] = {
    {GARMENT_REF_CURVE, "CURVE", 0, "Curve", ""},
    {GARMENT_REF_OUTER, "OUTER", 0, "Outer", ""},
    {GARMENT_REF_HOLE, "HOLE", 0, "Hole", ""},
    {GARMENT_REF_INTERNAL, "INTERNAL", 0, "Internal", ""},
    {GARMENT_REF_GRAIN, "GRAIN", 0, "Grain", ""},
    {GARMENT_REF_SYMMETRY, "SYMMETRY", 0, "Symmetry", ""},
    {GARMENT_REF_CUT, "CUT", 0, "Cut", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

const EnumPropertyItem rna_enum_garment_side_items[] = {
    {GARMENT_SIDE_NONE, "NONE", 0, "None", ""},
    {GARMENT_SIDE_LEFT, "LEFT", 0, "Left", ""},
    {GARMENT_SIDE_RIGHT, "RIGHT", 0, "Right", ""},
    {GARMENT_SIDE_MIRROR, "MIRROR", 0, "Mirror", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

const EnumPropertyItem rna_enum_garment_body_part_items[] = {
    {GARMENT_PART_NONE, "NONE", 0, "None", "Not placed in a board zone"},
    {GARMENT_PART_BACK, "BACK", 0, "Back", "Back zone"},
    {GARMENT_PART_SLEEVE_RIGHT, "SLEEVE_RIGHT", 0, "Right Sleeve", "Right side zone"},
    {GARMENT_PART_FRONT, "FRONT", 0, "Front", "Front zone"},
    {GARMENT_PART_SLEEVE_LEFT, "SLEEVE_LEFT", 0, "Left Sleeve", "Left side zone"},
    {GARMENT_PART_COLLAR, "COLLAR", 0, "Collar", "Zone above the front"},
    {GARMENT_PART_CUFF_RIGHT, "CUFF_RIGHT", 0, "Right Cuff", "Zone below the right side"},
    {GARMENT_PART_CUFF_LEFT, "CUFF_LEFT", 0, "Left Cuff", "Zone below the left side"},
    {0, nullptr, 0, nullptr, nullptr},
};

const EnumPropertyItem rna_enum_garment_corner_items[] = {
    {GARMENT_CORNER_MITER, "MITER", 0, "Extend", "Both cut lines run on until they meet"},
    {GARMENT_CORNER_SQUARE,
     "SQUARE",
     0,
     "Cut Off",
     "As Extend, cut straight across where it would reach past a right angle"},
    {GARMENT_CORNER_RIGHT_SELF,
     "RIGHT_SELF",
     0,
     "Right Angle (This)",
     "This edge's allowance ends square to its seam line"},
    {GARMENT_CORNER_RIGHT_OTHER,
     "RIGHT_OTHER",
     0,
     "Right Angle (Neighbour)",
     "The neighbour's allowance ends square to its seam line"},
    {GARMENT_CORNER_MIRROR_SELF,
     "MIRROR_SELF",
     0,
     "Mirror (This)",
     "This edge's allowance ends on the neighbour's cut line folded over its seam line, so it "
     "lies flat when turned back, as at a hem"},
    {GARMENT_CORNER_MIRROR_OTHER,
     "MIRROR_OTHER",
     0,
     "Mirror (Neighbour)",
     "The neighbour's allowance ends on this edge's cut line folded over its seam line"},
    {0, nullptr, 0, nullptr, nullptr},
};

const EnumPropertyItem rna_enum_garment_product_state_items[] = {
    {GARMENT_PRODUCT_NONE, "NONE", 0, "None", "Not generated"},
    {GARMENT_PRODUCT_CURRENT, "CURRENT", 0, "Current", ""},
    {GARMENT_PRODUCT_EXPIRED, "EXPIRED", 0, "Expired", ""},
    {0, nullptr, 0, nullptr, nullptr},
};

#ifdef RNA_RUNTIME

/** Where \a notch_id sits on its piece, in the piece's sketch millimetres; (0, 0) when it cannot
 * be located. Reads the piece's sketch for the call. */
static void rna_GarmentDocument_notch_location(GarmentDocument *document,
                                               int notch_id,
                                               bool *r_found,
                                               float r_location[2])
{
  *r_found = false;
  r_location[0] = r_location[1] = 0.0f;
  const GarmentNotch *notch = nullptr;
  for (const GarmentNotch &iter : document->notches) {
    notch = iter.id == notch_id ? &iter : notch;
  }
  const GarmentPiece *piece = nullptr;
  for (const GarmentPiece &iter : document->pieces) {
    piece = (notch != nullptr && iter.id == notch->piece_id) ? &iter : piece;
  }
  if (piece == nullptr || piece->sketch_object == nullptr || piece->sketch_object->data == nullptr)
  {
    return;
  }
  Sketch *sketch = BKE_sketch_read_id(static_cast<const ID *>(piece->sketch_object->data),
                                      nullptr);
  if (sketch == nullptr) {
    return;
  }
  BKE_garment_sketch_bind(document, piece->id, sketch);
  GarmentNotchPlace place;
  if (BKE_garment_notch_locate(document, notch, place) && place.ok) {
    *r_found = true;
    r_location[0] = float(place.x);
    r_location[1] = float(place.y);
  }
  BKE_garment_sketch_bind(document, piece->id, nullptr);
  BKE_sketch_free(sketch);
}

/** Every piece's sketch read and bound for one call; #rna_garment_unbind_all frees them. */
static Vector<std::pair<int, Sketch *>> rna_garment_bind_all(GarmentDocument *document)
{
  Vector<std::pair<int, Sketch *>> held;
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.sketch_object == nullptr || piece.sketch_object->data == nullptr) {
      continue;
    }
    Sketch *sketch = BKE_sketch_read_id(static_cast<const ID *>(piece.sketch_object->data),
                                        nullptr);
    if (sketch != nullptr) {
      BKE_garment_sketch_bind(document, piece.id, sketch);
      held.append({piece.id, sketch});
    }
  }
  return held;
}

static void rna_garment_unbind_all(GarmentDocument *document,
                                   const Vector<std::pair<int, Sketch *>> &held)
{
  for (const auto &[piece_id, sketch] : held) {
    BKE_garment_sketch_bind(document, piece_id, nullptr);
    BKE_sketch_free(sketch);
  }
}

/** What the inspection panel shows for one edge; the leftover of its most uneven seam. */
static void rna_GarmentDocument_inspect_edge(GarmentDocument *document,
                                             int piece_id,
                                             int entity_uid,
                                             bool *r_found,
                                             int *r_bend,
                                             float *r_out,
                                             float *r_in,
                                             float *r_length,
                                             int *r_outline_index,
                                             int *r_seams,
                                             float *r_leftover,
                                             int *r_notches)
{
  static_assert(GARMENT_BEND_STRAIGHT == 0 && GARMENT_BEND_MIXED == 3, "bend_items in RNA");
  const Vector<std::pair<int, Sketch *>> held = rna_garment_bind_all(document);
  GarmentInspectEdge edge;
  *r_found = BKE_garment_inspect_edge(document, piece_id, entity_uid, edge);
  rna_garment_unbind_all(document, held);
  *r_bend = edge.bend;
  *r_out = float(edge.out_mm);
  *r_in = float(edge.in_mm);
  *r_length = float(edge.info.length_mm);
  *r_outline_index = edge.outline_index;
  *r_seams = int(edge.seams.size());
  *r_leftover = 0.0f;
  for (const GarmentInspectSeam &seam : edge.seams) {
    if (std::abs(seam.leftover_mm) > std::abs(*r_leftover)) {
      *r_leftover = float(seam.leftover_mm);
    }
  }
  *r_notches = int(edge.notches.size());
}

static void rna_GarmentDocument_inspect_document(GarmentDocument *document,
                                                 int *r_open_edges,
                                                 float *r_open_length,
                                                 int *r_seam_issues)
{
  const Vector<std::pair<int, Sketch *>> held = rna_garment_bind_all(document);
  GarmentInspectDocument doc;
  BKE_garment_inspect_document(document, doc);
  rna_garment_unbind_all(document, held);
  *r_open_edges = int(doc.open_edges.size());
  *r_open_length = float(doc.open_mm);
  *r_seam_issues = int(doc.seam_issues.size());
}

/** The piece's cut line as flat x, y pairs in its sketch millimetres; empty when it fails. */
static void rna_GarmentDocument_cut_line(
    GarmentDocument *document, int piece_id, bool *r_found, float **r_points, int *r_points_num)
{
  const Vector<std::pair<int, Sketch *>> held = rna_garment_bind_all(document);
  GarmentCutLine cut;
  Vector<double2> points;
  *r_found = BKE_garment_piece_cut_line(document, piece_id, cut, points, false);
  rna_garment_unbind_all(document, held);
  *r_points_num = int(points.size()) * 2;
  *r_points = MEM_malloc_arrayN<float>(size_t(std::max(*r_points_num, 1)), __func__);
  for (const int i : points.index_range()) {
    (*r_points)[2 * i] = float(points[i].x);
    (*r_points)[2 * i + 1] = float(points[i].y);
  }
}

/** The piece's grain arrow as the board draws it, in its sketch millimetres. */
static void rna_GarmentDocument_grain_line(
    GarmentDocument *document, int piece_id, bool *r_found, float r_from[2], float r_to[2])
{
  const Vector<std::pair<int, Sketch *>> held = rna_garment_bind_all(document);
  GarmentBoardMarks marks;
  BKE_garment_board_marks(document, marks);
  rna_garment_unbind_all(document, held);
  *r_found = false;
  r_from[0] = r_from[1] = r_to[0] = r_to[1] = 0.0f;
  for (const GarmentBoardGrain &grain : marks.grains) {
    if (grain.piece_id == piece_id) {
      *r_found = true;
      r_from[0] = float(grain.from.x);
      r_from[1] = float(grain.from.y);
      r_to[0] = float(grain.to.x);
      r_to[1] = float(grain.to.y);
    }
  }
}

static float rna_GarmentAllowance_width_start_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentAllowance *>(ptr->data)->width_start);
}

static float rna_GarmentAllowance_width_end_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentAllowance *>(ptr->data)->width_end);
}

/** Open outline edge \a index, longest first, as the inspection panel lists it. */
static void rna_GarmentDocument_open_edge(GarmentDocument *document,
                                          int index,
                                          bool *r_found,
                                          int *r_piece_id,
                                          int *r_entity_uid,
                                          float *r_length)
{
  const Vector<std::pair<int, Sketch *>> held = rna_garment_bind_all(document);
  GarmentInspectDocument doc;
  BKE_garment_inspect_document(document, doc);
  rna_garment_unbind_all(document, held);
  *r_found = doc.open_edges.index_range().contains(index);
  const GarmentOpenEdge edge = *r_found ? doc.open_edges[index] : GarmentOpenEdge();
  *r_piece_id = edge.piece_id;
  *r_entity_uid = edge.entity_uid;
  *r_length = float(edge.length_mm);
}

static float rna_GarmentGeometryRef_interval_start_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentGeometryRef *>(ptr->data)->interval_start);
}

static float rna_GarmentGeometryRef_interval_end_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentGeometryRef *>(ptr->data)->interval_end);
}

static float rna_GarmentPiece_grain_angle_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentPiece *>(ptr->data)->grain_angle_deg);
}

static float rna_GarmentPiece_place_x_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentPiece *>(ptr->data)->place_x);
}

static float rna_GarmentPiece_place_y_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentPiece *>(ptr->data)->place_y);
}

static float rna_GarmentPiece_place_rotation_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentPiece *>(ptr->data)->place_rotation_deg);
}

static float rna_GarmentSeam_designed_ease_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentSeam *>(ptr->data)->designed_ease_mm);
}

static float rna_GarmentNotch_distance_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentNotch *>(ptr->data)->distance_mm);
}

static float rna_GarmentNotch_ratio_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentNotch *>(ptr->data)->ratio);
}

static float rna_GarmentSeamInterval_interval_start_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentSeamInterval *>(ptr->data)->interval_start);
}

static float rna_GarmentSeamInterval_interval_end_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentSeamInterval *>(ptr->data)->interval_end);
}

static float rna_GarmentDiagnostic_interval_start_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentDiagnostic *>(ptr->data)->interval_start);
}

static float rna_GarmentDiagnostic_interval_end_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentDiagnostic *>(ptr->data)->interval_end);
}

static float rna_GarmentDocument_fabric_thickness_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentDocument *>(ptr->data)->fabric.thickness_mm);
}

static float rna_GarmentDocument_fabric_density_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentDocument *>(ptr->data)->fabric.areal_density);
}

static float rna_GarmentDocument_fabric_warp_get(PointerRNA *ptr)
{
  return float(static_cast<const GarmentDocument *>(ptr->data)->fabric.warp);
}

static int rna_GarmentDocument_fabric_source_get(PointerRNA *ptr)
{
  return static_cast<const GarmentDocument *>(ptr->data)->fabric.source;
}

static int rna_GarmentDocument_fabric_calibration_get(PointerRNA *ptr)
{
  return static_cast<const GarmentDocument *>(ptr->data)->fabric.calibration_version;
}

#else

static void rna_def_garment_geometry_ref(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentGeometryRef", nullptr);
  RNA_def_struct_sdna(srna, "GarmentGeometryRef");
  RNA_def_struct_ui_text(srna,
                         "Garment Geometry Reference",
                         "Sketch object, entity UID, and directed interval");

  PropertyRNA *prop = RNA_def_property(srna, "sketch_object", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "sketch_object");
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_flag(prop, PROP_PTR_NO_OWNERSHIP);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Sketch Object", "Object that owns the sketch");

  prop = RNA_def_property(srna, "entity_uid", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "entity_uid");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Entity UID", "Stable sketch entity UID");

  prop = RNA_def_property(srna, "piece_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "piece_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Piece ID", "Stable id of the owning piece");

  prop = RNA_def_property(srna, "direction", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "direction");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Direction", "1 follows the entity, -1 reverses it");

  prop = RNA_def_property(srna, "role", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "role");
  RNA_def_property_enum_items(prop, rna_enum_garment_ref_role_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Role", "Outer, hole, internal, grain, symmetry, or cut");

  prop = RNA_def_property(srna, "interval_start", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentGeometryRef_interval_start_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Interval Start", "Start parameter on the sketch entity");

  prop = RNA_def_property(srna, "interval_end", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentGeometryRef_interval_end_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Interval End", "End parameter on the sketch entity");
}

static void rna_def_garment_piece(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentPiece", nullptr);
  RNA_def_struct_sdna(srna, "GarmentPiece");
  RNA_def_struct_ui_text(srna, "Garment Piece", "Pattern piece with a stable id");

  PropertyRNA *prop = RNA_def_property(srna, "id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "ID", "Stable piece id");

  prop = RNA_def_property(srna, "name", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "name");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Name", "Piece name");
  RNA_def_struct_name_property(srna, prop);

  prop = RNA_def_property(srna, "sketch_object", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "sketch_object");
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_flag(prop, PROP_PTR_NO_OWNERSHIP);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Sketch Object", "Sketch this piece was adopted from");

  prop = RNA_def_property(srna, "geometry_refs", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "refs", nullptr);
  RNA_def_property_struct_type(prop, "GarmentGeometryRef");
  RNA_def_property_ui_text(prop, "Geometry References", "Directed intervals stored by entity UID");

  prop = RNA_def_property(srna, "quantity", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "quantity");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Quantity", "How many of this piece are cut");

  prop = RNA_def_property(srna, "side", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "side");
  RNA_def_property_enum_items(prop, rna_enum_garment_side_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Side", "Left, right, or a mirrored piece");

  prop = RNA_def_property(srna, "body_part", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "body_part");
  RNA_def_property_enum_items(prop, rna_enum_garment_body_part_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Body Part", "Where the piece goes on the body, from the board zone it was drawn in");

  prop = RNA_def_property(srna, "mirror_piece_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "mirror_piece_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop,
                           "Symmetric Clone",
                           "Id of the linked mirror twin sharing this piece's sketch; 0 for none");

  prop = RNA_def_property(srna, "symmetry_entity_uid", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "symmetry_entity_uid");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop,
      "Symmetry Line",
      "Entity uid of the centre line the piece is symmetric about; 0 for none");

  prop = RNA_def_property(srna, "grain_angle", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentPiece_grain_angle_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Grain Angle", "Grain angle stored with the piece, in degrees");

  prop = RNA_def_property(srna, "place_x", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentPiece_place_x_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Placement X", "Table placement in millimetres");

  prop = RNA_def_property(srna, "place_y", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentPiece_place_y_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Placement Y", "Table placement in millimetres");

  prop = RNA_def_property(srna, "place_rotation", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentPiece_place_rotation_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Placement Rotation", "Table rotation in degrees");

  prop = RNA_def_property(srna, "place_flip_x", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "place_flip_x", 1);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Flip X", "Flip the table placement");
}

static void rna_def_garment_diagnostic(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentDiagnostic", nullptr);
  RNA_def_struct_sdna(srna, "GarmentDiagnostic");
  RNA_def_struct_ui_text(srna, "Garment Diagnostic", "Code, severity, and location");

  PropertyRNA *prop = RNA_def_property(srna, "code", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "code");
  RNA_def_property_enum_items(prop, rna_enum_garment_diagnostic_code_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Code", "Diagnostic code");

  prop = RNA_def_property(srna, "severity", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "severity");
  RNA_def_property_enum_items(prop, rna_enum_garment_diagnostic_severity_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Severity", "Diagnostic severity");

  prop = RNA_def_property(srna, "piece_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "piece_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Piece ID", "Piece this diagnostic locates");

  prop = RNA_def_property(srna, "entity_uid", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "entity_uid");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Entity UID", "Sketch entity UID this diagnostic locates");

  prop = RNA_def_property(srna, "message", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "message");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Message", "Diagnostic message");

  prop = RNA_def_property(srna, "interval_start", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentDiagnostic_interval_start_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Interval Start", "Located span start");

  prop = RNA_def_property(srna, "interval_end", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentDiagnostic_interval_end_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Interval End", "Located span end");
}

static void rna_def_garment_seam_interval(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentSeamInterval", nullptr);
  RNA_def_struct_sdna(srna, "GarmentSeamInterval");
  RNA_def_struct_ui_text(
      srna, "Garment Seam Interval", "One directed span of a seam side, by entity UID");

  PropertyRNA *prop = RNA_def_property(srna, "piece_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "piece_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Piece ID", "Stable id of the piece the span is on");

  prop = RNA_def_property(srna, "entity_uid", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "entity_uid");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Entity UID", "Stable sketch entity UID");

  prop = RNA_def_property(srna, "direction", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "direction");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Direction", "1 walks start to end, -1 end to start");

  prop = RNA_def_property(srna, "interval_start", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(
      prop, "rna_GarmentSeamInterval_interval_start_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Interval Start", "Start fraction of the entity's span");

  prop = RNA_def_property(srna, "interval_end", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentSeamInterval_interval_end_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Interval End", "End fraction of the entity's span");
}

/** Item of an operator's seam side. Operator properties, not document data. */
static void rna_def_garment_seam_span_item(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentSeamSpanItem", "PropertyGroup");
  RNA_def_struct_ui_text(srna, "Garment Seam Span", "Directed span passed to a seam operator");

  PropertyRNA *prop = RNA_def_property(srna, "piece_id", PROP_INT, PROP_NONE);
  RNA_def_property_flag(prop, PROP_IDPROPERTY);
  RNA_def_property_ui_text(prop, "Piece ID", "Stable id of the piece");

  prop = RNA_def_property(srna, "entity_uid", PROP_INT, PROP_NONE);
  RNA_def_property_flag(prop, PROP_IDPROPERTY);
  RNA_def_property_ui_text(prop, "Entity UID", "Sketch entity UID the piece references");

  prop = RNA_def_property(srna, "start", PROP_FLOAT, PROP_FACTOR);
  RNA_def_property_flag(prop, PROP_IDPROPERTY);
  RNA_def_property_range(prop, 0.0, 1.0);
  RNA_def_property_ui_text(prop, "Start", "Start fraction of the entity's span");

  prop = RNA_def_property(srna, "end", PROP_FLOAT, PROP_FACTOR);
  RNA_def_property_flag(prop, PROP_IDPROPERTY);
  RNA_def_property_range(prop, 0.0, 1.0);
  RNA_def_property_float_default(prop, 1.0f);
  RNA_def_property_ui_text(prop, "End", "End fraction of the entity's span");

  prop = RNA_def_property(srna, "direction", PROP_INT, PROP_NONE);
  RNA_def_property_flag(prop, PROP_IDPROPERTY);
  RNA_def_property_range(prop, -1, 1);
  RNA_def_property_int_default(prop, 1);
  RNA_def_property_ui_text(prop, "Direction", "1 walks start to end, -1 end to start");
}

static void rna_def_garment_seam(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentSeam", nullptr);
  RNA_def_struct_sdna(srna, "GarmentSeam");
  RNA_def_struct_ui_text(srna, "Garment Seam", "Seam chain and its designed ease");

  PropertyRNA *prop = RNA_def_property(srna, "id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "ID", "Stable seam id");

  prop = RNA_def_property(srna, "side_a", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "side_a", nullptr);
  RNA_def_property_struct_type(prop, "GarmentSeamInterval");
  RNA_def_property_ui_text(prop, "Side A", "Spans of side A, in walk order");

  prop = RNA_def_property(srna, "side_b", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "side_b", nullptr);
  RNA_def_property_struct_type(prop, "GarmentSeamInterval");
  RNA_def_property_ui_text(prop, "Side B", "Spans of side B, in walk order");

  prop = RNA_def_property(srna, "designed_ease", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentSeam_designed_ease_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Designed Ease", "Prescribed length difference in millimetres");

  prop = RNA_def_property(srna, "invalid", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flags", GARMENT_LINK_INVALID);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Invalid", "A referenced edge was deleted");

  prop = RNA_def_property(srna, "pending", PROP_BOOLEAN, PROP_NONE);
  RNA_def_property_boolean_sdna(prop, nullptr, "flags", GARMENT_SEAM_PENDING);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop,
      "Pending",
      "Sewn with a length difference that is not yet set as ease or kept as an error");
}

static void rna_def_garment_notch(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentNotch", nullptr);
  RNA_def_struct_sdna(srna, "GarmentNotch");
  RNA_def_struct_ui_text(srna, "Garment Notch", "Slit or T notch with a stable anchor");

  PropertyRNA *prop = RNA_def_property(srna, "id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "ID", "Stable notch id");

  prop = RNA_def_property(srna, "piece_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "piece_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Piece ID", "Stable id of the piece the notch is on");

  prop = RNA_def_property(srna, "entity_uid", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "entity_uid");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Entity UID", "Sketch entity the notch is measured along");

  prop = RNA_def_property(srna, "pair_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "pair_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Pair ID", "Notches with the same pair id match across a seam");

  prop = RNA_def_property(srna, "direction", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "direction");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Direction", "-1 measures from the end of the entity");

  prop = RNA_def_property(srna, "type", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "type");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Type", "0 is a slit, 1 is a T");

  prop = RNA_def_property(srna, "anchor", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "anchor");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Anchor", "Distance, arc-length ratio, or feature point");

  prop = RNA_def_property(srna, "distance", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentNotch_distance_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Distance", "Distance from the directed start, in millimetres");

  prop = RNA_def_property(srna, "ratio", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentNotch_ratio_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Ratio", "Arc-length ratio that stays fixed when the curve is lengthened");
}

static void rna_def_garment_allowance(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentAllowance", nullptr);
  RNA_def_struct_sdna(srna, "GarmentAllowance");
  RNA_def_struct_ui_text(
      srna, "Garment Seam Allowance", "Seam allowance of one outline edge, set with its tools");

  PropertyRNA *prop = RNA_def_property(srna, "id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "ID", "Stable allowance id");

  prop = RNA_def_property(srna, "piece_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "piece_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Piece ID", "Stable id of the piece");

  prop = RNA_def_property(srna, "entity_uid", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "entity_uid");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Entity UID", "Sketch entity of the outline edge");

  prop = RNA_def_property(srna, "direction", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "direction");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Direction", "-1 when start and end below run against the entity");

  prop = RNA_def_property(srna, "width_start", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentAllowance_width_start_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Start Width", "Width at the start, in millimetres");

  prop = RNA_def_property(srna, "width_end", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentAllowance_width_end_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "End Width", "Width at the end, in millimetres");

  prop = RNA_def_property(srna, "corner_start", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "corner_start");
  RNA_def_property_enum_items(prop, rna_enum_garment_corner_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Start Corner", "Join at the start, seen from this edge");

  prop = RNA_def_property(srna, "corner_end", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "corner_end");
  RNA_def_property_enum_items(prop, rna_enum_garment_corner_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "End Corner", "Join at the end, seen from this edge");
}

static void rna_def_garment_document(BlenderRNA *brna)
{
  StructRNA *srna = RNA_def_struct(brna, "GarmentDocument", nullptr);
  RNA_def_struct_sdna(srna, "GarmentDocument");
  RNA_def_struct_ui_text(srna, "Garment Document", "Pattern document owned by the scene");

  PropertyRNA *prop = RNA_def_property(srna, "schema_version", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "schema_version");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Schema Version", "Garment document schema version");

  prop = RNA_def_property(srna, "unit", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "unit");
  RNA_def_property_enum_items(prop, rna_enum_garment_unit_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Unit", "Length unit stored in the document");

  prop = RNA_def_property(srna, "revision", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "revision");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Revision", "Design revision");

  prop = RNA_def_property(srna, "document_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "document_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Document ID", "Stable document identity");

  prop = RNA_def_property(srna, "name", PROP_STRING, PROP_NONE);
  RNA_def_property_string_sdna(prop, nullptr, "name");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Name", "Document name");
  RNA_def_struct_name_property(srna, prop);

  prop = RNA_def_property(srna, "active_piece_id", PROP_INT, PROP_NONE);
  RNA_def_property_int_sdna(prop, nullptr, "active_piece_id");
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Active Piece ID", "Stable id of the active piece");

  prop = RNA_def_property(srna, "pieces", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "pieces", nullptr);
  RNA_def_property_struct_type(prop, "GarmentPiece");
  RNA_def_property_ui_text(prop, "Pieces", "Pattern pieces");

  prop = RNA_def_property(srna, "diagnostics", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "diagnostics", nullptr);
  RNA_def_property_struct_type(prop, "GarmentDiagnostic");
  RNA_def_property_ui_text(prop, "Diagnostics", "Structured diagnostics");

  FunctionRNA *func = RNA_def_function(
      srna, "notch_location", "rna_GarmentDocument_notch_location");
  RNA_def_function_ui_description(
      func, "Where a notch sits on its piece, in the piece's sketch millimetres");
  PropertyRNA *parm = RNA_def_int(
      func, "notch_id", 0, 0, INT_MAX, "Notch ID", "Stable notch id", 0, 1000);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  parm = RNA_def_boolean(func, "found", false, "", "The notch was located");
  RNA_def_function_output(func, parm);
  parm = RNA_def_float_vector(
      func, "location", 2, nullptr, -FLT_MAX, FLT_MAX, "Location", "", -1e4, 1e4);
  RNA_def_parameter_flags(parm, PROP_THICK_WRAP, ParameterFlag(0));
  RNA_def_function_output(func, parm);

  /* #eGarmentEdgeBend, which the define pass does not see. */
  static const EnumPropertyItem bend_items[] = {
      {0, "STRAIGHT", 0, "Straight", ""},
      {1, "CONVEX", 0, "Convex", "Bulges out of the piece"},
      {2, "CONCAVE", 0, "Concave", "Bows into the piece"},
      {3, "MIXED", 0, "Mixed", "Out at some places and in at others"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  func = RNA_def_function(srna, "inspect_edge", "rna_GarmentDocument_inspect_edge");
  RNA_def_function_ui_description(func,
                                  "What the inspection panel shows for one piece edge. Reads "
                                  "the pieces' sketches for the call");
  parm = RNA_def_int(func, "piece_id", 0, 0, INT_MAX, "Piece ID", "", 0, 1000);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  parm = RNA_def_int(func, "entity_uid", 0, 0, INT_MAX, "Entity UID", "", 0, 100000);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  parm = RNA_def_boolean(func, "found", false, "", "The edge was found");
  RNA_def_function_output(func, parm);
  parm = RNA_def_enum(func, "bend", bend_items, 0, "", "Which way it bends, seen from the piece");
  RNA_def_function_output(func, parm);
  parm = RNA_def_float(func,
                       "bulge_out",
                       0.0f,
                       0.0f,
                       FLT_MAX,
                       "",
                       "Largest distance from its chord out of the piece, mm",
                       0.0f,
                       1e4f);
  RNA_def_function_output(func, parm);
  parm = RNA_def_float(func,
                       "bulge_in",
                       0.0f,
                       0.0f,
                       FLT_MAX,
                       "",
                       "Largest distance from its chord into the piece, mm",
                       0.0f,
                       1e4f);
  RNA_def_function_output(func, parm);
  parm = RNA_def_float(func, "length", 0.0f, 0.0f, FLT_MAX, "", "Length, mm", 0.0f, 1e4f);
  RNA_def_function_output(func, parm);
  parm = RNA_def_int(func,
                     "outline_index",
                     0,
                     0,
                     INT_MAX,
                     "",
                     "Number in the outline walk, 0 when off it",
                     0,
                     100);
  RNA_def_function_output(func, parm);
  parm = RNA_def_int(func, "seams", 0, 0, INT_MAX, "", "Seams over the edge", 0, 100);
  RNA_def_function_output(func, parm);
  parm = RNA_def_float(func,
                       "leftover",
                       0.0f,
                       -FLT_MAX,
                       FLT_MAX,
                       "",
                       "Leftover of its most uneven seam: |length A - length B| - ease, mm",
                       -1e4f,
                       1e4f);
  RNA_def_function_output(func, parm);
  parm = RNA_def_int(func, "notches", 0, 0, INT_MAX, "", "Notches on the edge", 0, 100);
  RNA_def_function_output(func, parm);

  func = RNA_def_function(srna, "inspect_document", "rna_GarmentDocument_inspect_document");
  RNA_def_function_ui_description(
      func, "Open outline edges and seams with an issue, as the inspection panel counts them");
  parm = RNA_def_int(
      func, "open_edges", 0, 0, INT_MAX, "", "Outline edges not fully sewn", 0, 100);
  RNA_def_function_output(func, parm);
  parm = RNA_def_float(
      func, "open_length", 0.0f, 0.0f, FLT_MAX, "", "Unsewn outline length, mm", 0.0f, 1e5f);
  RNA_def_function_output(func, parm);
  parm = RNA_def_int(func,
                     "seam_issues",
                     0,
                     0,
                     INT_MAX,
                     "",
                     "Seams pending, invalid, or with leftover length",
                     0,
                     100);
  RNA_def_function_output(func, parm);

  func = RNA_def_function(srna, "open_edge", "rna_GarmentDocument_open_edge");
  RNA_def_function_ui_description(func, "Open outline edge by index, longest first");
  parm = RNA_def_int(func, "index", 0, 0, INT_MAX, "Index", "", 0, 100);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  parm = RNA_def_boolean(func, "found", false, "", "");
  RNA_def_function_output(func, parm);
  parm = RNA_def_int(func, "piece_id", 0, 0, INT_MAX, "", "", 0, 1000);
  RNA_def_function_output(func, parm);
  parm = RNA_def_int(func, "entity_uid", 0, 0, INT_MAX, "", "", 0, 100000);
  RNA_def_function_output(func, parm);
  parm = RNA_def_float(
      func, "length", 0.0f, 0.0f, FLT_MAX, "", "Unsewn length of the edge, mm", 0.0f, 1e4f);
  RNA_def_function_output(func, parm);

  func = RNA_def_function(srna, "cut_line", "rna_GarmentDocument_cut_line");
  RNA_def_function_ui_description(
      func,
      "The piece's cut line, its allowances added, as flat x, y pairs in the piece's sketch "
      "millimetres. Reads the pieces' sketches for the call");
  parm = RNA_def_int(func, "piece_id", 0, 0, INT_MAX, "Piece ID", "", 0, 1000);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  parm = RNA_def_boolean(func, "found", false, "", "The cut line could be derived");
  RNA_def_function_output(func, parm);
  parm = RNA_def_float_array(
      func, "points", 1, nullptr, -FLT_MAX, FLT_MAX, "", "x, y, x, y, ...", 0.0f, 0.0f);
  RNA_def_parameter_flags(parm, PROP_DYNAMIC, PARM_OUTPUT);

  func = RNA_def_function(srna, "grain_line", "rna_GarmentDocument_grain_line");
  RNA_def_function_ui_description(
      func, "The piece's grain arrow as the board draws it, in its sketch millimetres");
  parm = RNA_def_int(func, "piece_id", 0, 0, INT_MAX, "Piece ID", "", 0, 1000);
  RNA_def_parameter_flags(parm, PropertyFlag(0), PARM_REQUIRED);
  parm = RNA_def_boolean(func, "found", false, "", "");
  RNA_def_function_output(func, parm);
  parm = RNA_def_float_vector(
      func, "start", 2, nullptr, -FLT_MAX, FLT_MAX, "Start", "Tail end", -1e4, 1e4);
  RNA_def_parameter_flags(parm, PROP_THICK_WRAP, ParameterFlag(0));
  RNA_def_function_output(func, parm);
  parm = RNA_def_float_vector(func,
                              "end",
                              2,
                              nullptr,
                              -FLT_MAX,
                              FLT_MAX,
                              "End",
                              "Head end, toward the grain angle",
                              -1e4,
                              1e4);
  RNA_def_parameter_flags(parm, PROP_THICK_WRAP, ParameterFlag(0));
  RNA_def_function_output(func, parm);

  prop = RNA_def_property(srna, "allowances", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "allowances", nullptr);
  RNA_def_property_struct_type(prop, "GarmentAllowance");
  RNA_def_property_ui_text(prop, "Seam Allowances", "Seam allowances, one per outline edge");

  prop = RNA_def_property(srna, "seams", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "seams", nullptr);
  RNA_def_property_struct_type(prop, "GarmentSeam");
  RNA_def_property_ui_text(prop, "Seams", "Seam chains");

  prop = RNA_def_property(srna, "notches", PROP_COLLECTION, PROP_NONE);
  RNA_def_property_collection_sdna(prop, nullptr, "notches", nullptr);
  RNA_def_property_struct_type(prop, "GarmentNotch");
  RNA_def_property_ui_text(prop, "Notches", "Slit and T notches");

  prop = RNA_def_property(srna, "board_object", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "board_object");
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_flag(prop, PROP_PTR_NO_OWNERSHIP);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Pattern Board", "Upright parent of the flat pieces, left of the avatar");

  prop = RNA_def_property(srna, "avatar_object", PROP_POINTER, PROP_NONE);
  RNA_def_property_pointer_sdna(prop, nullptr, "avatar_object");
  RNA_def_property_struct_type(prop, "Object");
  RNA_def_property_flag(prop, PROP_PTR_NO_OWNERSHIP);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Avatar", "Body used for placement and contact");

  prop = RNA_def_property(srna, "simulation_state", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "simulation_state");
  RNA_def_property_enum_items(prop, rna_enum_garment_product_state_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Simulation", "Simulation product state");

  prop = RNA_def_property(srna, "marker_state", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "marker_state");
  RNA_def_property_enum_items(prop, rna_enum_garment_product_state_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Marker", "Marker product state");

  prop = RNA_def_property(srna, "consumption_state", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "consumption_state");
  RNA_def_property_enum_items(prop, rna_enum_garment_product_state_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Consumption", "Consumption product state");

  prop = RNA_def_property(srna, "release_state", PROP_ENUM, PROP_NONE);
  RNA_def_property_enum_sdna(prop, nullptr, "release_state");
  RNA_def_property_enum_items(prop, rna_enum_garment_product_state_items);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Release", "Release product state");

  prop = RNA_def_property(srna, "fabric_thickness_mm", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentDocument_fabric_thickness_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(
      prop, "Thickness", "Fabric thickness in millimetres. Not a render material");

  prop = RNA_def_property(srna, "fabric_areal_density", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentDocument_fabric_density_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Areal Density", "Kilograms per square metre");

  prop = RNA_def_property(srna, "fabric_warp", PROP_FLOAT, PROP_NONE);
  RNA_def_property_float_funcs(prop, "rna_GarmentDocument_fabric_warp_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Warp", "Warp stiffness in newtons per metre");

  prop = RNA_def_property(srna, "fabric_source", PROP_INT, PROP_NONE);
  RNA_def_property_int_funcs(prop, "rna_GarmentDocument_fabric_source_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Fabric Source", "1 is synthetic and uncalibrated");

  prop = RNA_def_property(srna, "fabric_calibration_version", PROP_INT, PROP_NONE);
  RNA_def_property_int_funcs(prop, "rna_GarmentDocument_fabric_calibration_get", nullptr, nullptr);
  RNA_def_property_clear_flag(prop, PROP_EDITABLE);
  RNA_def_property_ui_text(prop, "Calibration Version", "0 until a measured batch is stored");
}

void RNA_def_garment(BlenderRNA *brna)
{
  rna_def_garment_geometry_ref(brna);
  rna_def_garment_piece(brna);
  rna_def_garment_diagnostic(brna);
  rna_def_garment_seam_interval(brna);
  rna_def_garment_seam_span_item(brna);
  rna_def_garment_seam(brna);
  rna_def_garment_notch(brna);
  rna_def_garment_allowance(brna);
  rna_def_garment_document(brna);
}

#endif

}  // namespace blender
