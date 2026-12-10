/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * Side-by-side garment workspace in one 3D View: the upright pattern board on
 * the left, the avatar with its placed pieces and preview on the right.
 * Nothing here hides one side to show the other. This file does not call Python.
 */

#include <algorithm>
#include <cfloat>
#include <optional>

#include "DNA_garment_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_view3d_types.h"

#include "BLI_bounds_types.hh"
#include "BLI_listbase.hh"
#include "BLI_math_constants.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_rotation_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_math_vector_types.hh"
#include "BLI_string.hh"

#include "DNA_mesh_types.h"

#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_garment.hh"
#include "BKE_idprop.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "ED_screen.hh"
#include "ED_view3d.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

/** Rotation about X that stands the board's XY plane up and faces it toward the front view. */
constexpr float GARMENT_BOARD_TILT = float(M_PI_2);
/** Gap between the board's right edge and the avatar's left edge. */
constexpr float GARMENT_BOARD_GAP_MM = 200.0f;
constexpr float GARMENT_BOARD_AXES_MM = 60.0f;
constexpr char GARMENT_BOARD_NAME[] = "GarmentBoard";
/** Room around the framed bounds. */
constexpr float GARMENT_FRAME_MARGIN = 1.15f;

enum {
  GARMENT_FRAME_ALL = 0,
  GARMENT_FRAME_PATTERN = 1,
  GARMENT_FRAME_AVATAR = 2,
};

static bool garment_bounds_add(const Object *object, const float mat[4][4], float3 &r_min, float3 &r_max)
{
  if (object == nullptr) {
    return false;
  }
  const std::optional<Bounds<float3>> bounds = BKE_object_boundbox_get(object);
  if (!bounds) {
    return false;
  }
  for (int corner = 0; corner < 8; corner++) {
    float co[3] = {(corner & 1) ? bounds->max.x : bounds->min.x,
                   (corner & 2) ? bounds->max.y : bounds->min.y,
                   (corner & 4) ? bounds->max.z : bounds->min.z};
    mul_m4_v3(mat, co);
    minmax_v3v3_v3(r_min, r_max, co);
  }
  return true;
}

static bool garment_world_bounds(const Object *object, float3 &r_min, float3 &r_max)
{
  if (object == nullptr) {
    return false;
  }
  /* From the original data, so a hidden or not yet evaluated object still counts. */
  float world[4][4];
  BKE_object_where_is_calc_mat4(object, world);
  return garment_bounds_add(object, world, r_min, r_max);
}

static Object *garment_board_ensure(Main *bmain, Scene *scene, GarmentDocument *document)
{
  if (document->board_object != nullptr) {
    return document->board_object;
  }
  Object *board = BKE_object_add_only_object(bmain, OB_EMPTY, GARMENT_BOARD_NAME);
  Object *sibling = nullptr;
  for (GarmentPiece &piece : document->pieces) {
    if (piece.sketch_object != nullptr) {
      sibling = piece.sketch_object;
      break;
    }
  }
  if (sibling != nullptr) {
    BKE_collection_object_add_from(bmain, scene, sibling, board);
  }
  else {
    BKE_collection_object_add(bmain, scene->master_collection, board);
  }
  board->empty_drawtype = OB_PLAINAXES;
  board->empty_drawsize = GARMENT_BOARD_AXES_MM;
  board->rotmode = ROT_MODE_EUL;
  board->rot[0] = GARMENT_BOARD_TILT;
  document->board_object = board;
  DEG_relations_tag_update(bmain);
  return board;
}

/** Zones and silhouettes from the avatar's own mesh in world millimetres. */
static bool garment_avatar_zones(const Object *avatar,
                                 GarmentBoardZones &r_zones,
                                 float3 &r_min,
                                 float3 &r_max)
{
  if (avatar->type != OB_MESH || avatar->data == nullptr) {
    return false;
  }
  const Mesh *mesh = reinterpret_cast<const Mesh *>(avatar->data);
  float world[4][4];
  BKE_object_where_is_calc_mat4(avatar, world);
  const float4x4 to_world(world);
  Vector<float3> positions;
  for (const float3 &position : mesh->vert_positions()) {
    positions.append(math::transform_point(to_world, position));
  }
  Vector<int3> tris;
  const OffsetIndices faces = mesh->faces();
  const Span<int> corners = mesh->corner_verts();
  for (const int face_index : faces.index_range()) {
    const IndexRange face = faces[face_index];
    for (int k = 1; k + 1 < face.size(); k++) {
      tris.append(int3(corners[face[0]], corners[face[k]], corners[face[k + 1]]));
    }
  }
  return BKE_garment_board_zones(positions, tris, r_zones, r_min, r_max);
}

bool garment_workspace_layout(Main *bmain, Scene *scene, char *r_message, size_t message_len)
{
  if (r_message != nullptr && message_len > 0) {
    r_message[0] = '\0';
  }
  GarmentDocument *document = (scene != nullptr) ? scene->garment : nullptr;
  if (bmain == nullptr || document == nullptr) {
    BLI_strncpy(r_message, "Scene has no garment document", message_len);
    return false;
  }
  Object *board = garment_board_ensure(bmain, scene, document);
  bool reparented = false;
  for (GarmentPiece &piece : document->pieces) {
    Object *object = piece.sketch_object;
    if (object == nullptr || object->parent == board) {
      continue;
    }
    object->parent = board;
    object->partype = PAROBJECT;
    unit_m4(object->parentinv);
    DEG_id_tag_update(&object->id, ID_RECALC_TRANSFORM);
    reparented = true;
  }
  if (reparented) {
    DEG_relations_tag_update(bmain);
  }
  if (document->avatar_object == nullptr) {
    return true;
  }

  GarmentBoardZones zones;
  float3 avatar_min;
  float3 avatar_max;
  if (!garment_avatar_zones(document->avatar_object, zones, avatar_min, avatar_max)) {
    BLI_strncpy(r_message, "The avatar has no geometry", message_len);
    return false;
  }
  garment_board_zones_store(board, zones);
  /* Rx(90): board (x, y) lands on world (loc.x + x, loc.y, loc.z + y). The zones end
   * #GARMENT_BOARD_GAP_MM left of the avatar, and board y = 0 is its lowest point. */
  board->parent = nullptr;
  board->rotmode = ROT_MODE_EUL;
  zero_v3(board->rot);
  board->rot[0] = GARMENT_BOARD_TILT;
  copy_v3_fl(board->scale, 1.0f);
  board->loc[0] = avatar_min.x - GARMENT_BOARD_GAP_MM - zones.width;
  board->loc[1] = 0.5f * (avatar_min.y + avatar_max.y);
  board->loc[2] = avatar_min.z;
  DEG_id_tag_update(&board->id, ID_RECALC_TRANSFORM);
  return true;
}

static bool garment_has_document_poll(bContext *C)
{
  const Scene *scene = CTX_data_scene(C);
  return scene != nullptr && scene->garment != nullptr;
}

static void garment_workspace_notify(bContext *C, Scene *scene)
{
  WM_event_add_notifier(C, NC_SCENE | ND_OB_ACTIVE, scene);
  WM_event_add_notifier(C, NC_OBJECT | ND_TRANSFORM, nullptr);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
}

static bool garment_is_derived(const GarmentDocument *document, const Object *object)
{
  /* Placed copies, the preview, and seam lines all hang off the avatar. */
  return document->avatar_object != nullptr && object->parent == document->avatar_object;
}

static bool garment_is_piece(const GarmentDocument *document, const Object *object)
{
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.sketch_object == object) {
      return true;
    }
  }
  return false;
}

static void garment_id_double_put(ID *id, const char *name, double value)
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

static void garment_id_int_put(ID *id, const char *name, int value)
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

/**
 * Cloth contact takes the face winding as the outward side. Store the winding
 * on the avatar and warn when contact would push cloth into the body.
 */
static void garment_avatar_winding_put(Object *object, ReportList *reports)
{
  const GarmentAvatarWinding winding = BKE_garment_avatar_winding(
      *reinterpret_cast<const Mesh *>(object->data));
  garment_id_int_put(&object->id, "avatar_open_edges", winding.boundary_edges);
  garment_id_int_put(&object->id, "avatar_flipped_edges", winding.flipped_edges);
  garment_id_int_put(&object->id, "avatar_nonmanifold_edges", winding.nonmanifold_edges);
  garment_id_int_put(&object->id, "avatar_inward_parts", winding.inward_parts);
  if (winding.flipped_edges > 0 || winding.nonmanifold_edges > 0 || winding.inward_parts > 0) {
    BKE_reportf(reports,
                RPT_WARNING,
                "Contact uses the face winding: %d edges are wound against a neighbour, %d edges "
                "have more than two faces, %d of %d parts face inward. Recalculate normals "
                "outside before sewing",
                winding.flipped_edges,
                winding.nonmanifold_edges,
                winding.inward_parts,
                winding.parts);
  }
}

static wmOperatorStatus garment_avatar_set_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  GarmentDocument *document = scene->garment;
  Object *object = CTX_data_active_object(C);
  if (object == nullptr || object->type != OB_MESH || object == document->board_object ||
      garment_is_piece(document, object) || garment_is_derived(document, object))
  {
    BKE_report(op->reports, RPT_ERROR, "Select a body mesh that is not a pattern piece or a result");
    return OPERATOR_CANCELLED;
  }
  float3 min(FLT_MAX);
  float3 max(-FLT_MAX);
  if (!garment_world_bounds(object, min, max)) {
    BKE_report(op->reports, RPT_ERROR, "The avatar has no geometry");
    return OPERATOR_CANCELLED;
  }
  const Object *previous = document->avatar_object;
  document->avatar_object = object;
  garment_avatar_winding_put(object, op->reports);
  char message[160];
  if (!garment_workspace_layout(bmain, scene, message, sizeof(message))) {
    BKE_report(op->reports, RPT_WARNING, message);
  }
  garment_workspace_visibility(bmain, scene);
  DEG_relations_tag_update(bmain);
  garment_workspace_notify(C, scene);
  if (previous != nullptr && previous != object) {
    BKE_report(op->reports,
               RPT_INFO,
               "Placed copies and the preview stay on the previous avatar until they are placed again");
  }
  return OPERATOR_FINISHED;
}

void GARMENT_OT_avatar_set(wmOperatorType *ot)
{
  ot->name = "Set Avatar";
  ot->idname = "GARMENT_OT_avatar_set";
  ot->description =
      "Use the active mesh as the body for placement and contact, and stand the pattern board "
      "beside it";
  ot->exec = garment_avatar_set_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

static wmOperatorStatus garment_workspace_layout_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  char message[160];
  if (!garment_workspace_layout(bmain, scene, message, sizeof(message))) {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  garment_workspace_visibility(bmain, scene);
  garment_workspace_notify(C, scene);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_workspace_layout(wmOperatorType *ot)
{
  ot->name = "Lay Out Garment Workspace";
  ot->idname = "GARMENT_OT_workspace_layout";
  ot->description =
      "Stand the pattern board upright to the left of the avatar and show both. Pattern "
      "coordinates do not change";
  ot->exec = garment_workspace_layout_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

static bool garment_frame_bounds(const GarmentDocument *document, int target, float3 &r_min, float3 &r_max)
{
  bool any = false;
  if (target != GARMENT_FRAME_AVATAR) {
    for (const GarmentPiece &piece : document->pieces) {
      any |= garment_world_bounds(piece.sketch_object, r_min, r_max);
    }
    /* The zones' body columns, so an empty board still frames where pieces are drawn. */
    GarmentBoardZones zones;
    const Object *board = document->board_object;
    if (garment_board_zones_get(board, zones)) {
      float world[4][4];
      BKE_object_where_is_calc_mat4(board, world);
      for (const float2 corner : {float2(0.0f), float2(zones.width, zones.height)}) {
        float co[3] = {corner.x, corner.y, 0.0f};
        mul_m4_v3(world, co);
        minmax_v3v3_v3(r_min, r_max, co);
      }
      any = true;
    }
  }
  if (target != GARMENT_FRAME_PATTERN) {
    any |= garment_world_bounds(document->avatar_object, r_min, r_max);
  }
  return any;
}

static wmOperatorStatus garment_view_frame_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  View3D *v3d = nullptr;
  ARegion *region = nullptr;
  if (scene == nullptr || scene->garment == nullptr ||
      !ED_view3d_context_user_region(C, &v3d, &region))
  {
    BKE_report(op->reports, RPT_ERROR, "Needs a 3D View with a garment document");
    return OPERATOR_CANCELLED;
  }
  RegionView3D *rv3d = static_cast<RegionView3D *>(region->regiondata);
  const int target = RNA_enum_get(op->ptr, "target");
  float3 min(FLT_MAX);
  float3 max(-FLT_MAX);
  if (!garment_frame_bounds(scene->garment, target, min, max)) {
    BKE_report(op->reports, RPT_ERROR, "Nothing to frame");
    return OPERATOR_CANCELLED;
  }

  /* Leave the camera alone: a camera view becomes a free perspective view. */
  if (rv3d->persp == RV3D_CAMOB) {
    rv3d->persp = RV3D_PERSP;
  }
  float quat[4];
  ED_view3d_quat_from_axis_view(RV3D_VIEW_FRONT, RV3D_VIEW_AXIS_ROLL_0, quat);
  copy_qt_qt(rv3d->viewquat, quat);
  rv3d->view = RV3D_VIEW_FRONT;
  rv3d->view_axis_roll = RV3D_VIEW_AXIS_ROLL_0;

  float center[3];
  mid_v3_v3v3(center, min, max);
  negate_v3_v3(rv3d->ofs, center);
  /* Facing the front, the screen spans world X and Z. Without the aspect option the
   * radius fits the longer side of the region, so scale the other extent into it. */
  const float half_x = 0.5f * (max.x - min.x);
  const float half_z = 0.5f * (max.z - min.z);
  const float aspect = (region->winx > 0 && region->winy > 0) ?
                           float(region->winx) / float(region->winy) :
                           1.0f;
  const float half = (aspect >= 1.0f) ? std::max(half_x, half_z * aspect) :
                                        std::max(half_z, half_x / aspect);
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  const float dist = std::max(ED_view3d_radius_to_dist(v3d,
                                                       region,
                                                       depsgraph,
                                                       rv3d->persp,
                                                       false,
                                                       half * GARMENT_FRAME_MARGIN),
                              ED_view3d_dist_soft_min_get(v3d, rv3d->persp != RV3D_ORTHO));
  rv3d->dist = dist;
  /* Millimetre scenes are larger than the default clip range. */
  const float depth = dist + (max.y - min.y) + 2.0f * half;
  if (v3d->clip_end < depth) {
    v3d->clip_end = depth;
  }
  ED_region_tag_redraw(region);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_view_frame(wmOperatorType *ot)
{
  ot->name = "Frame Garment";
  ot->idname = "GARMENT_OT_view_frame";
  ot->description =
      "Look at the pattern board, the avatar, or both from the front. Only the view moves; "
      "nothing is hidden";
  ot->exec = garment_view_frame_exec;
  ot->poll = ED_operator_view3d_active;
  ot->flag = OPTYPE_REGISTER;
  static const EnumPropertyItem target_items[] = {
      {GARMENT_FRAME_ALL, "ALL", 0, "全部", "The pattern board and the avatar"},
      {GARMENT_FRAME_PATTERN, "PATTERN", 0, "纸样", "The pattern board"},
      {GARMENT_FRAME_AVATAR, "AVATAR", 0, "人模", "The avatar"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "target", target_items, GARMENT_FRAME_ALL, "Target", "What to frame");
}

static wmOperatorStatus garment_avatar_build_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  if (scene == nullptr || scene->garment == nullptr || view_layer == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  GarmentAvatarSpec spec = BKE_garment_avatar_spec(RNA_enum_get(op->ptr, "preset"));
  const float stature = RNA_float_get(op->ptr, "stature");
  const float bust = RNA_float_get(op->ptr, "bust");
  const float waist = RNA_float_get(op->ptr, "waist");
  const float hip = RNA_float_get(op->ptr, "hip");
  if (stature > 0.0f) {
    spec.stature_mm = stature;
  }
  if (bust > 0.0f) {
    spec.bust_girth_mm = bust;
  }
  if (waist > 0.0f) {
    spec.waist_girth_mm = waist;
  }
  if (hip > 0.0f) {
    spec.hip_girth_mm = hip;
  }
  Vector<GarmentAvatarGirth> girths;
  Vector<GarmentAvatarPoint> points;
  bool self_hit = false;
  GarmentAvatarArm arm;
  Mesh *mesh = BKE_garment_avatar_create(spec, girths, self_hit, &arm, &points);
  if (mesh == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not build the avatar");
    return OPERATOR_CANCELLED;
  }
  Object *object = nullptr;
  for (Object &iter : bmain->objects) {
    if (iter.type == OB_MESH && STREQ(iter.id.name + 2, "GarmentAvatar")) {
      object = &iter;
      break;
    }
  }
  if (object == nullptr) {
    object = BKE_object_add(bmain, scene, view_layer, OB_MESH, "GarmentAvatar");
  }
  BKE_mesh_nomain_to_mesh(mesh, reinterpret_cast<Mesh *>(object->data), object);
  for (const GarmentAvatarGirth &girth : girths) {
    char key[64];
    SNPRINTF(key, "girth_%s", girth.name);
    garment_id_double_put(&object->id, key, girth.measured_mm);
    SNPRINTF(key, "girth_%s_target", girth.name);
    garment_id_double_put(&object->id, key, girth.target_mm);
  }
  garment_id_int_put(&object->id, "avatar_self_hit", self_hit ? 1 : 0);
  garment_id_int_put(&object->id, "garment_avatar", 1);
  garment_id_double_put(&object->id, "height_mm", spec.stature_mm);
  garment_id_double_put(&object->id, "bust_mm", spec.bust_girth_mm);
  garment_id_double_put(&object->id, "waist_mm", spec.waist_girth_mm);
  for (const GarmentAvatarPoint &point : points) {
    if (STREQ(point.name, "neck")) {
      garment_id_double_put(&object->id, "garment_neck_z", point.position.z);
    }
  }
  garment_avatar_winding_put(object, op->reports);
  GarmentArmAxis axis;
  axis.root = double3(arm.root);
  axis.tip = double3(arm.tip);
  axis.root_radius_mm = arm.root_radius_mm;
  garment_arm_axis_put(object, axis);
  const Mesh *body = reinterpret_cast<const Mesh *>(object->data);
  const float3 root(axis.root);
  const float3 tip(axis.tip);
  const float3 along = tip - root;
  const float along_sq = math::length_squared(along);
  const float reach = float(axis.root_radius_mm) + 15.0f;
  float shoulder_z = -1.0e30f;
  for (const float3 &p : body->vert_positions()) {
    const float3 rel = p - root;
    const float along_t = along_sq > 1.0f ?
                              std::clamp(math::dot(rel, along) / along_sq, 0.0f, 1.0f) :
                              0.0f;
    if (along_t > 0.25f) {
      continue;
    }
    if (math::distance(p, root + along * along_t) > reach) {
      continue;
    }
    shoulder_z = std::max(shoulder_z, p.z);
  }
  if (shoulder_z > 0.0f) {
    garment_id_double_put(&object->id, "garment_shoulder_z", shoulder_z);
  }
  scene->garment->avatar_object = object;
  char message[160];
  if (!garment_workspace_layout(bmain, scene, message, sizeof(message))) {
    BKE_report(op->reports, RPT_WARNING, message);
  }
  garment_workspace_visibility(bmain, scene);
  DEG_relations_tag_update(bmain);
  garment_workspace_notify(C, scene);
  BKE_reportf(op->reports,
              self_hit ? RPT_WARNING : RPT_INFO,
              "Avatar %s. Arm clearance %s",
              spec.name,
              self_hit ? "hits the torso" : "is clear");
  return OPERATOR_FINISHED;
}

void GARMENT_OT_avatar_build(wmOperatorType *ot)
{
  ot->name = "Build Avatar";
  ot->idname = "GARMENT_OT_avatar_build";
  ot->description =
      "Fit the MakeHuman body to a GB/T 1335 size, stand it in a T pose, and put the pattern "
      "board beside it";
  ot->exec = garment_avatar_build_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem preset_items[] = {
      {GARMENT_AVATAR_WOMEN_160_84A, "WOMEN_160_84A", 0, "160/84A", "GB/T 1335.2 women's intermediate body"},
      {GARMENT_AVATAR_MEN_170_88A, "MEN_170_88A", 0, "170/88A", "GB/T 1335.1 men's intermediate body"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna,
               "preset",
               preset_items,
               GARMENT_AVATAR_WOMEN_160_84A,
               "Size",
               "Intermediate body from GB/T 1335");
  RNA_def_float(ot->srna,
                "stature",
                0.0f,
                0.0f,
                2200.0f,
                "Stature",
                "Millimetres. Zero keeps the preset",
                0.0f,
                2200.0f);
  RNA_def_float(ot->srna,
                "bust",
                0.0f,
                0.0f,
                2000.0f,
                "Bust",
                "Bust girth in millimetres. Zero keeps the preset",
                0.0f,
                2000.0f);
  RNA_def_float(ot->srna,
                "waist",
                0.0f,
                0.0f,
                2000.0f,
                "Waist",
                "Waist girth in millimetres. Zero keeps the preset",
                0.0f,
                2000.0f);
  RNA_def_float(ot->srna,
                "hip",
                0.0f,
                0.0f,
                2000.0f,
                "Hip",
                "Hip girth in millimetres. Zero keeps the preset",
                0.0f,
                2000.0f);
}

}  // namespace blender
