/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup editors
 *
 * 3D arrangement of flat pieces onto the avatar. Points sit on the
 * bounding volumes around the avatar: front and back of the torso, both upper
 * arms, the neck and the waist. Around runs 0 at the back, 0.25 on the right,
 * 0.5 at the front, 0.75 on the left. Up runs 0 at the feet and 1 at the head.
 *
 * Select a flat piece and start the tool. Hovering a point previews the piece
 * there; a click places it, and a side point also places the other side.
 * The wheel bends the placed piece toward the body, Shift and Ctrl move it
 * along the pattern, and R clears that offset. Esc leaves the tool.
 * The flat pattern on the board does not move.
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_screen_types.h"
#include "DNA_space_types.h"
#include "DNA_userdef_enums.h"
#include "DNA_view3d_types.h"

#include "MEM_guardedalloc.h"

#include "BLI_array.hh"
#include "BLI_bounds.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_string.hh"

#include "BKE_collection.hh"
#include "BKE_context.hh"
#include "BKE_garment_sew.hh"
#include "BKE_global.hh"
#include "BKE_idprop.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_mesh.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"
#include "BKE_sketch.hh"

#include "GEO_garment_mesh.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "BLT_translation.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_build.hh"

#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "GPU_immediate.hh"
#include "GPU_state.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "UI_interface.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "garment_intern.hh"

namespace blender {

constexpr int ARRANGE_MAX = 8;
constexpr char ARRANGE_ON[] = "garment_arrangement";
constexpr char ARRANGE_HOVER[] = "garment_arrangement_hover";
constexpr char ARRANGE_PIECE[] = "garment_arrangement_piece";
constexpr char ARRANGE_POINT[] = "garment_arrange_point";
constexpr char ARRANGE_SOURCE[] = "garment_arrange_source";
constexpr char ARRANGE_OFF_X[] = "garment_arrange_off_x";
constexpr char ARRANGE_OFF_Y[] = "garment_arrange_off_y";
constexpr char ARRANGE_BEND[] = "garment_arrange_bend";
constexpr char ARRANGE_CENTRE_X[] = "garment_arrange_centre_x";
constexpr char ARRANGE_WIDTH[] = "garment_arrange_width";
constexpr char ARRANGE_SURFACE_PATTERN[] = "garment_arrange_surface_pattern";
constexpr char ARRANGE_SURFACE_POSITION[] = "garment_arrange_surface_position";
constexpr char ARRANGE_SURFACE_TRIANGLES[] = "garment_arrange_surface_triangles";
constexpr char ARRANGE_FRAME[] = "garment_arrange_frame";

struct ArrangePoint {
  char name[16];
  char label[16];
  int part = GARMENT_PART_NONE;
  /** 0 back, 0.25 right, 0.5 front, 0.75 left. */
  float around = 0.0f;
  /** 0 at the feet, 1 at the head. */
  float up = 0.0f;
  /** Avatar-local millimetres. */
  float3 local = float3(0.0f);
  bool side = false;
  bool arm = false;
};

struct ArrangeTool {
  int hover = -1;
};

static void arrange_flag(Scene *scene, const bool on, const int hover, const int piece)
{
  garment_id_int_set(&scene->id, ARRANGE_ON, on ? 1 : 0);
  garment_id_int_set(&scene->id, ARRANGE_HOVER, hover);
  garment_id_int_set(&scene->id, ARRANGE_PIECE, piece);
}

static int arrange_points(const Object *avatar, ArrangePoint *out)
{
  if (avatar == nullptr || avatar->type != OB_MESH || avatar->data == nullptr) {
    return 0;
  }
  const Mesh *mesh = reinterpret_cast<const Mesh *>(avatar->data);
  const Span<float3> positions = mesh->vert_positions();
  if (positions.is_empty()) {
    return 0;
  }
  float3 min(FLT_MAX);
  float3 max(-FLT_MAX);
  for (const float3 &p : positions) {
    min = math::min(min, p);
    max = math::max(max, p);
  }
  const float height = std::max(max.z - min.z, 1.0f);
  const float neck = float(
      garment_id_double(&avatar->id, "garment_neck_z", min.z + 0.86f * height));
  const float bust = min.z + 0.70f * height;
  const float waist = min.z + 0.55f * height;
  const float front_y = min.y - 80.0f;
  const float back_y = max.y + 80.0f;
  int n = 0;
  auto add = [&](const char *name,
                 const char *label,
                 int part,
                 float around,
                 float up,
                 float3 local,
                 bool side,
                 bool arm) {
    if (n >= ARRANGE_MAX) {
      return;
    }
    ArrangePoint &point = out[n++];
    BLI_strncpy(point.name, name, sizeof(point.name));
    BLI_strncpy(point.label, label, sizeof(point.label));
    point.part = part;
    point.around = around;
    point.up = std::clamp(up, 0.0f, 1.0f);
    point.local = local;
    point.side = side;
    point.arm = arm;
  };
  add("front",
      "前中",
      GARMENT_PART_FRONT,
      0.5f,
      (bust - min.z) / height,
      float3(0.0f, front_y, bust),
      false,
      false);
  add("back",
      "后中",
      GARMENT_PART_BACK,
      0.0f,
      (bust - min.z) / height,
      float3(0.0f, back_y, bust),
      false,
      false);
  add("neck",
      "领",
      GARMENT_PART_COLLAR,
      0.5f,
      (neck - min.z) / height,
      float3(0.0f, front_y + 40.0f, neck),
      false,
      false);
  add("waist",
      "腰",
      GARMENT_PART_FRONT,
      0.5f,
      (waist - min.z) / height,
      float3(0.0f, front_y, waist),
      false,
      false);

  GarmentArmAxis arm;
  if (garment_arm_axis_get(avatar, arm)) {
    const float3 root = float3(arm.root);
    const float3 tip = float3(arm.tip);
    const float3 mid = root + (tip - root) * 0.35f;
    const float lift = std::max(float(arm.root_radius_mm) + 40.0f, 50.0f);
    const float up = std::clamp((mid.z + lift - min.z) / height, 0.0f, 1.0f);
    add("arm_r",
        "右袖",
        GARMENT_PART_SLEEVE_RIGHT,
        0.25f,
        up,
        mid + float3(0.0f, 0.0f, lift),
        true,
        true);
    float3 left = mid + float3(0.0f, 0.0f, lift);
    left.x = -left.x;
    add("arm_l", "左袖", GARMENT_PART_SLEEVE_LEFT, 0.75f, up, left, true, true);
  }
  return n;
}

static const ArrangePoint *arrange_find(const ArrangePoint *points,
                                        const int count,
                                        const char *name)
{
  for (int i = 0; i < count; i++) {
    if (STREQ(points[i].name, name)) {
      return &points[i];
    }
  }
  return nullptr;
}

static bool piece_bounds(Object *object, float &r_cx, float &r_cy, float &r_hx, float &r_hy)
{
  const std::optional<Bounds<float3>> box = BKE_object_boundbox_get(object);
  if (!box.has_value()) {
    return false;
  }
  if (!(box->max.x > box->min.x && box->max.y > box->min.y)) {
    return false;
  }
  r_cx = 0.5f * (box->min.x + box->max.x);
  r_cy = 0.5f * (box->min.y + box->max.y);
  r_hx = 0.5f * (box->max.x - box->min.x);
  r_hy = 0.5f * (box->max.y - box->min.y);
  return true;
}

static void arrange_axes(const Object *avatar, const ArrangePoint &point, float3 &r_x, float3 &r_y)
{
  if (point.arm) {
    GarmentArmAxis arm;
    float3 along(1.0f, 0.0f, 0.0f);
    if (garment_arm_axis_get(avatar, arm)) {
      along = math::normalize(float3(arm.tip - arm.root));
      if (point.local.x < 0.0f) {
        along = -along;
      }
    }
    else if (point.local.x < 0.0f) {
      along = float3(-1.0f, 0.0f, 0.0f);
    }
    /* The card lies across the arm: pattern height along the bone, width toward the front. */
    r_y = along;
    r_x = float3(0.0f, -1.0f, 0.0f);
    return;
  }
  if (point.around < 0.25f) {
    r_x = float3(-1.0f, 0.0f, 0.0f);
  }
  else {
    r_x = float3(1.0f, 0.0f, 0.0f);
  }
  r_y = float3(0.0f, 0.0f, 1.0f);
}

static void arrange_matrix(const Object *avatar,
                           const ArrangePoint &point,
                           const float cx,
                           const float cy,
                           const float off_x,
                           const float off_y,
                           float r_world[4][4])
{
  float3 x_axis, y_axis;
  arrange_axes(avatar, point, x_axis, y_axis);
  const float4x4 to_world = avatar->object_to_world();
  const float3 point_w = math::transform_point(to_world, point.local);
  const float3 x_w = math::normalize(math::transform_direction(to_world, x_axis));
  const float3 y_w = math::normalize(math::transform_direction(to_world, y_axis));
  /* Pattern centre lands on the point, then slides by the stored offset. */
  const float3 origin = point_w - x_w * (cx - off_x) - y_w * (cy - off_y);
  const float o[3] = {origin.x, origin.y, origin.z};
  const float x[3] = {x_w.x, x_w.y, x_w.z};
  const float y[3] = {y_w.x, y_w.y, y_w.z};
  float z[3];
  cross_v3_v3v3(z, x, y);
  normalize_v3(z);
  unit_m4(r_world);
  r_world[0][0] = x[0];
  r_world[1][0] = y[0];
  r_world[2][0] = z[0];
  r_world[3][0] = o[0];
  r_world[0][1] = x[1];
  r_world[1][1] = y[1];
  r_world[2][1] = z[1];
  r_world[3][1] = o[1];
  r_world[0][2] = x[2];
  r_world[1][2] = y[2];
  r_world[2][2] = z[2];
  r_world[3][2] = o[2];
}

static GarmentPiece *arrange_piece_of(GarmentDocument *document, Object *object)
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

static GarmentPiece *arrange_piece_id(GarmentDocument *document, const int id)
{
  for (GarmentPiece &piece : document->pieces) {
    if (piece.id == id) {
      return &piece;
    }
  }
  return nullptr;
}

static void arrange_clear_piece(Main *bmain, const int piece_id)
{
  Vector<Object *> doomed;
  for (Object &object : bmain->objects) {
    if (garment_id_int(&object.id, "garment_worn", 0) != 1) {
      continue;
    }
    if (garment_id_int(&object.id, ARRANGE_SOURCE, 0) == piece_id ||
        garment_id_int(&object.id, GARMENT_WORN_PIECE_PROP, 0) == piece_id)
    {
      doomed.append(&object);
    }
  }
  for (Object *object : doomed) {
    BKE_id_delete(bmain, object);
  }
}

static Object *arrange_spawn(Main *bmain,
                             Scene *scene,
                             Object *source,
                             Object *avatar,
                             const float world[4][4],
                             const char *name)
{
  /* Own curve data, so a bend does not move the flat piece on the board. */
  Object *copy = BKE_object_duplicate(bmain, source, eDupli_ID_Flags(USER_DUP_OBDATA), 0);
  if (copy == nullptr) {
    return nullptr;
  }
  BKE_id_rename(*bmain, copy->id, name);
  BKE_collection_object_add_from(bmain, scene, source, copy);
  copy->parent = avatar;
  unit_m4(copy->parentinv);
  BKE_object_apply_mat4(copy, world, false, true);
  return copy;
}

static void arrange_tag(Object *copy,
                        const GarmentPiece *piece,
                        const ArrangePoint &point,
                        const int mirror,
                        const int source_id)
{
  int role = -1;
  if (point.part == GARMENT_PART_FRONT) {
    role = GARMENT_PLACE_FRONT;
  }
  else if (point.part == GARMENT_PART_BACK) {
    role = GARMENT_PLACE_BACK;
  }
  else if (point.part == GARMENT_PART_SLEEVE_RIGHT || point.part == GARMENT_PART_SLEEVE_LEFT) {
    role = GARMENT_PLACE_SLEEVE;
  }
  garment_id_int_set(&copy->id, "garment_worn", 1);
  garment_id_int_set(&copy->id, "garment_role", role);
  garment_id_int_set(&copy->id, "garment_mirror", mirror);
  garment_id_int_set(&copy->id, GARMENT_WORN_PIECE_PROP, mirror ? 0 : piece->id);
  garment_id_int_set(&copy->id, ARRANGE_SOURCE, source_id);
  garment_id_double_set(&copy->id, "garment_arrange_x", point.local.x);
  garment_id_double_set(&copy->id, "garment_arrange_y", point.local.y);
  garment_id_double_set(&copy->id, "garment_arrange_z", point.local.z);
  garment_id_double_set(&copy->id, "garment_arrange_around", point.around);
  garment_id_double_set(&copy->id, "garment_arrange_up", point.up);
  IDProperty *group = IDP_EnsureProperties(&copy->id);
  IDProperty *old = IDP_GetPropertyFromGroup(group, ARRANGE_POINT);
  if (old != nullptr) {
    IDP_FreeFromGroup(group, old);
  }
  IDPropertyTemplate val{};
  val.string.str = point.name;
  val.string.len = int(strlen(point.name)) + 1;
  val.string.subtype = IDP_STRING_SUB_UTF8;
  IDP_AddToGroup(group, IDP_New(IDP_STRING, &val, ARRANGE_POINT));
}

static const char *arrange_point_name(const ID *id)
{
  if (id == nullptr || id->properties == nullptr) {
    return nullptr;
  }
  const IDProperty *prop = IDP_GetPropertyFromGroup(id->properties, ARRANGE_POINT);
  if (prop == nullptr || prop->type != IDP_STRING) {
    return nullptr;
  }
  return IDP_string_get(prop);
}

static void arrange_store_pose(Object *worn,
                               const float off_x,
                               const float off_y,
                               const float bend,
                               const float centre_x,
                               const float width)
{
  garment_id_double_set(&worn->id, ARRANGE_OFF_X, off_x);
  garment_id_double_set(&worn->id, ARRANGE_OFF_Y, off_y);
  garment_id_double_set(&worn->id, ARRANGE_BEND, bend);
  garment_id_double_set(&worn->id, ARRANGE_CENTRE_X, centre_x);
  garment_id_double_set(&worn->id, ARRANGE_WIDTH, width);
}

float3 garment_arrangement_bend_position(const float3 &pattern_mm,
                                         const float centre_x_mm,
                                         const float width_mm,
                                         const float bend)
{
  if (!(std::fabs(bend) > 1.0e-4f) || !(width_mm > 1.0f)) {
    return pattern_mm;
  }
  const float radius = width_mm / bend;
  const float theta = (pattern_mm.x - centre_x_mm) / radius;
  return float3(
      centre_x_mm + radius * std::sin(theta), pattern_mm.y, -radius * (1.0f - std::cos(theta)));
}

bool garment_arrangement_has_surface(const Object *worn)
{
  return worn != nullptr && worn->id.properties != nullptr &&
         IDP_GetPropertyFromGroup(worn->id.properties, ARRANGE_SURFACE_PATTERN) != nullptr;
}

bool garment_arrangement_surface_positions(const Object *worn,
                                           const Span<double2> pattern_mm,
                                           MutableSpan<double3> r_local_mm)
{
  if (!garment_arrangement_has_surface(worn) || pattern_mm.size() != r_local_mm.size()) {
    return false;
  }
  const IDProperty *pattern = IDP_GetPropertyFromGroup(worn->id.properties,
                                                       ARRANGE_SURFACE_PATTERN);
  const IDProperty *position = IDP_GetPropertyFromGroup(worn->id.properties,
                                                        ARRANGE_SURFACE_POSITION);
  const IDProperty *triangles = IDP_GetPropertyFromGroup(worn->id.properties,
                                                         ARRANGE_SURFACE_TRIANGLES);
  if (position == nullptr || triangles == nullptr || pattern->type != IDP_ARRAY ||
      position->type != IDP_ARRAY || triangles->type != IDP_ARRAY ||
      pattern->subtype != IDP_DOUBLE || position->subtype != IDP_DOUBLE ||
      triangles->subtype != IDP_INT || pattern->len % 2 != 0 ||
      position->len != pattern->len / 2 * 3 || triangles->len % 3 != 0)
  {
    return false;
  }
  geometry::GEO_GarmentMesh from, to;
  Vector<double3> from_m;
  const double *refs = IDP_array_double_get(pattern);
  const double *coords = IDP_array_double_get(position);
  const int *indices = IDP_array_int_get(triangles);
  from.vertices.resize(pattern->len / 2);
  for (const int i : from.vertices.index_range()) {
    from.vertices[i].rest_mm_x = refs[2 * i];
    from.vertices[i].rest_mm_y = refs[2 * i + 1];
    from_m.append(double3(coords[3 * i], coords[3 * i + 1], coords[3 * i + 2]) * 0.001);
  }
  for (int i = 0; i < triangles->len; i += 3) {
    for (int j = 0; j < 3; j++) {
      if (indices[i + j] < 0 || indices[i + j] >= from.vertices.size()) {
        return false;
      }
    }
    geometry::GEO_GarmentMeshTriangle tri;
    tri.v0 = indices[i];
    tri.v1 = indices[i + 1];
    tri.v2 = indices[i + 2];
    from.triangles.append(tri);
  }
  if (from.triangles.is_empty()) {
    return false;
  }
  to.vertices.resize(pattern_mm.size());
  for (const int i : pattern_mm.index_range()) {
    to.vertices[i].rest_mm_x = pattern_mm[i].x;
    to.vertices[i].rest_mm_y = pattern_mm[i].y;
    r_local_mm[i] = double3(pattern_mm[i].x, pattern_mm[i].y, 0.0) * 0.001;
  }
  const Array<int> from_piece(from.vertices.size(), 0);
  const Array<int> to_piece(to.vertices.size(), 0);
  garment_carry_positions(from, from_piece, from_m, to, to_piece, r_local_mm);
  for (double3 &p : r_local_mm) {
    p *= 1000.0;
  }
  return true;
}

/** Map pattern-x onto a cylinder so the piece width spans #bend radians, toward the body. */
static void arrange_bend_curve(
    Object *worn, Object *source, const float cx, const float width, const float bend)
{
  if (worn == nullptr || source == nullptr || worn->type != OB_CURVES_LEGACY ||
      source->type != OB_CURVES_LEGACY || worn->data == nullptr || source->data == nullptr ||
      worn->data == source->data)
  {
    return;
  }
  Curve *dst = reinterpret_cast<Curve *>(worn->data);
  Curve *src = reinterpret_cast<Curve *>(source->data);
  Nurb *dst_nu = dst->nurb.first();
  Nurb *src_nu = src->nurb.first();
  for (; dst_nu != nullptr && src_nu != nullptr; dst_nu = dst_nu->next, src_nu = src_nu->next) {
    if (dst_nu->bezt != nullptr && src_nu->bezt != nullptr && dst_nu->pntsu == src_nu->pntsu) {
      memcpy(dst_nu->bezt, src_nu->bezt, sizeof(BezTriple) * size_t(dst_nu->pntsu));
    }
    const int dst_v = std::max(int(dst_nu->pntsv), 1);
    const int src_v = std::max(int(src_nu->pntsv), 1);
    if (dst_nu->bp != nullptr && src_nu->bp != nullptr && dst_nu->pntsu == src_nu->pntsu &&
        dst_v == src_v)
    {
      memcpy(dst_nu->bp, src_nu->bp, sizeof(BPoint) * size_t(dst_nu->pntsu) * size_t(dst_v));
    }
  }
  const bool surface = garment_arrangement_has_surface(worn);
  if (!surface && (!(std::fabs(bend) > 1.0e-4f) || !(width > 1.0f))) {
    dst->flag = src->flag;
  }
  else {
    dst->flag |= CU_3D;
    Vector<float *> controls;
    for (Nurb &nu : dst->nurb) {
      if (nu.bezt != nullptr) {
        for (int i = 0; i < nu.pntsu; i++) {
          for (int handle = 0; handle < 3; handle++) {
            controls.append(nu.bezt[i].vec[handle]);
          }
        }
      }
      if (nu.bp != nullptr) {
        const int count = nu.pntsu * std::max(int(nu.pntsv), 1);
        for (int i = 0; i < count; i++) {
          controls.append(nu.bp[i].vec);
        }
      }
    }
    Vector<double2> pattern;
    Vector<double3> mapped;
    for (const float *co : controls) {
      pattern.append(double2(co[0], co[1]));
    }
    mapped.resize(controls.size());
    if (surface && !garment_arrangement_surface_positions(worn, pattern, mapped)) {
      return;
    }
    for (const int i : controls.index_range()) {
      const float3 p(controls[i]);
      float3 q = garment_arrangement_bend_position(p, cx, width, bend);
      if (surface) {
        q += float3(mapped[i]) - float3(p.x, p.y, 0.0f);
      }
      copy_v3_v3(controls[i], q);
    }
  }
  DEG_id_tag_update(&dst->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&worn->id, ID_RECALC_GEOMETRY | ID_RECALC_TRANSFORM);
}

static bool arrange_set_pose(
    bContext *C, Object *worn, float off_x, float off_y, float bend, const bool pair);

static bool arrange_set_pose(
    bContext *C, Object *worn, float off_x, float off_y, float bend, const bool pair)
{
  Scene *scene = CTX_data_scene(C);
  Main *bmain = CTX_data_main(C);
  if (scene == nullptr || scene->garment == nullptr || worn == nullptr || bmain == nullptr) {
    return false;
  }
  Object *avatar = scene->garment->avatar_object;
  const char *point_name = arrange_point_name(&worn->id);
  if (avatar == nullptr || point_name == nullptr || point_name[0] == '\0') {
    return false;
  }
  off_x = std::clamp(off_x, -500.0f, 500.0f);
  off_y = std::clamp(off_y, -500.0f, 500.0f);
  bend = std::clamp(bend, -float(M_PI), float(M_PI));
  const int source_id = garment_id_int(&worn->id, ARRANGE_SOURCE, 0);
  GarmentPiece *piece = arrange_piece_id(scene->garment, source_id);
  if (piece == nullptr) {
    piece = arrange_piece_id(scene->garment,
                             garment_id_int(&worn->id, GARMENT_WORN_PIECE_PROP, 0));
  }
  if (piece == nullptr || piece->sketch_object == nullptr) {
    return false;
  }
  ArrangePoint points[ARRANGE_MAX];
  const int count = arrange_points(avatar, points);
  const ArrangePoint *point = arrange_find(points, count, point_name);
  if (point == nullptr) {
    return false;
  }
  float cx = 0.0f, cy = 0.0f, hx = 50.0f, hy = 50.0f;
  piece_bounds(piece->sketch_object, cx, cy, hx, hy);
  float world[4][4];
  const IDProperty *frame = IDP_GetPropertyFromGroup(worn->id.properties, ARRANGE_FRAME);
  if (frame != nullptr && frame->type == IDP_ARRAY && frame->subtype == IDP_DOUBLE &&
      frame->len == 16)
  {
    float local[4][4];
    const double *values = IDP_array_double_get(frame);
    for (int i = 0; i < 16; i++) {
      (&local[0][0])[i] = float(values[i]);
    }
    mul_m4_m4m4(world, avatar->object_to_world().ptr(), local);
    madd_v3_v3fl(world[3], world[0], off_x);
    madd_v3_v3fl(world[3], world[1], off_y);
  }
  else {
    arrange_matrix(avatar, *point, cx, cy, off_x, off_y, world);
  }
  BKE_object_apply_mat4(worn, world, false, true);
  arrange_bend_curve(worn, piece->sketch_object, cx, hx * 2.0f, bend);
  arrange_store_pose(worn, off_x, off_y, bend, cx, hx * 2.0f);
  if (pair) {
    const int twin_id = piece->mirror_piece_id;
    for (Object &other : bmain->objects) {
      if (&other == worn || garment_id_int(&other.id, "garment_worn", 0) != 1) {
        continue;
      }
      const int other_source = garment_id_int(&other.id, ARRANGE_SOURCE, 0);
      const bool display_mirror = garment_id_int(&other.id, "garment_mirror", 0) == 1 &&
                                  other_source == piece->id;
      const bool twin = twin_id != 0 && other_source == twin_id &&
                        garment_id_int(&other.id, "garment_mirror", 0) == 0;
      if (display_mirror || twin) {
        arrange_set_pose(C, &other, off_x, off_y, bend, false);
      }
    }
  }
  DEG_id_tag_update(&worn->id, ID_RECALC_TRANSFORM);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, worn);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return true;
}

static bool arrange_place(bContext *C,
                          GarmentPiece *piece,
                          const char *point_name,
                          const float off_x,
                          const float off_y,
                          const float bend,
                          char *message,
                          const size_t message_len)
{
  Scene *scene = CTX_data_scene(C);
  Main *bmain = CTX_data_main(C);
  Object *avatar = scene->garment->avatar_object;
  Object *source = piece->sketch_object;
  if (avatar == nullptr || source == nullptr) {
    BLI_strncpy(message, "Set an avatar and a pattern piece first", message_len);
    return false;
  }
  ArrangePoint points[ARRANGE_MAX];
  const int count = arrange_points(avatar, points);
  const ArrangePoint *point = arrange_find(points, count, point_name);
  if (point == nullptr) {
    BLI_strncpy(message, "That arrangement point is not on this avatar", message_len);
    return false;
  }
  float cx = 0.0f, cy = 0.0f, hx = 50.0f, hy = 50.0f;
  piece_bounds(source, cx, cy, hx, hy);
  float world[4][4];
  arrange_matrix(avatar, *point, cx, cy, 0.0f, 0.0f, world);
  arrange_clear_piece(bmain, piece->id);
  char name[64];
  SNPRINTF(name, "%s@%s", piece->name, point->name);
  Object *copy = arrange_spawn(bmain, scene, source, avatar, world, name);
  if (copy == nullptr) {
    BLI_strncpy(message, "Could not copy the pattern piece", message_len);
    return false;
  }
  arrange_tag(copy, piece, *point, 0, piece->id);

  GarmentPiece *twin = piece->mirror_piece_id != 0 ?
                           arrange_piece_id(scene->garment, piece->mirror_piece_id) :
                           nullptr;
  const ArrangePoint *other = nullptr;
  if (point->side) {
    for (int i = 0; i < count; i++) {
      if (points[i].side && !STREQ(points[i].name, point->name) &&
          std::fabs(points[i].up - point->up) < 0.05f)
      {
        other = &points[i];
        break;
      }
    }
  }
  if (twin != nullptr && twin->sketch_object != nullptr && other != nullptr) {
    arrange_clear_piece(bmain, twin->id);
    float tcx = 0, tcy = 0, thx = 50, thy = 50;
    piece_bounds(twin->sketch_object, tcx, tcy, thx, thy);
    float twin_world[4][4];
    arrange_matrix(avatar, *other, tcx, tcy, 0.0f, 0.0f, twin_world);
    SNPRINTF(name, "%s@%s", twin->name, other->name);
    Object *twin_copy = arrange_spawn(bmain, scene, twin->sketch_object, avatar, twin_world, name);
    if (twin_copy != nullptr) {
      arrange_tag(twin_copy, twin, *other, 0, twin->id);
    }
  }
  else if (point->side) {
    float mirror_world[4][4];
    copy_m4_m4(mirror_world, world);
    mirror_world[3][0] = -mirror_world[3][0];
    mirror_world[0][0] = -mirror_world[0][0];
    mirror_world[1][0] = -mirror_world[1][0];
    mirror_world[2][0] = -mirror_world[2][0];
    SNPRINTF(name, "%s@%s.L", piece->name, point->name);
    Object *mirror = arrange_spawn(bmain, scene, source, avatar, mirror_world, name);
    if (mirror != nullptr && other != nullptr) {
      arrange_tag(mirror, piece, *other, 1, piece->id);
    }
    else if (mirror != nullptr) {
      arrange_tag(mirror, piece, *point, 1, piece->id);
    }
  }

  char listed[128] = {};
  for (int i = 0; i < count; i++) {
    BLI_strncat({listed, sizeof(listed)}, points[i].name);
    if (i + 1 < count) {
      BLI_strncat({listed, sizeof(listed)}, ",");
    }
  }
  IDProperty *group = IDP_EnsureProperties(&avatar->id);
  IDProperty *old = IDP_GetPropertyFromGroup(group, "garment_arrangement_points");
  if (old != nullptr) {
    IDP_FreeFromGroup(group, old);
  }
  IDPropertyTemplate val{};
  val.string.str = listed;
  val.string.len = int(strlen(listed)) + 1;
  val.string.subtype = IDP_STRING_SUB_UTF8;
  IDP_AddToGroup(group, IDP_New(IDP_STRING, &val, "garment_arrangement_points"));

  DEG_id_tag_update(&copy->id, ID_RECALC_TRANSFORM);
  DEG_relations_tag_update(bmain);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, copy);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  if (!arrange_set_pose(C, copy, off_x, off_y, bend, true)) {
    BLI_strncpy(message, "Could not pose the pattern piece", message_len);
    return false;
  }
  BLI_strncpy(message, point->label, message_len);
  return true;
}

static int arrange_hover(ARegion *region, const Object *avatar, const int mval[2])
{
  ArrangePoint points[ARRANGE_MAX];
  const int count = arrange_points(avatar, points);
  const float4x4 to_world = avatar->object_to_world();
  int best = -1;
  float best_d = 18.0f * UI_SCALE_FAC;
  for (int i = 0; i < count; i++) {
    float2 px;
    const float3 world = math::transform_point(to_world, points[i].local);
    if (ED_view3d_project_float_global(region, world, px, V3D_PROJ_TEST_CLIP_NEAR) !=
        V3D_PROJ_RET_OK)
    {
      continue;
    }
    const float d = math::distance(px, float2(float(mval[0]), float(mval[1])));
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

static void arrange_draw_lines(const Span<float3> points,
                               const float4 &color,
                               const float width_px)
{
  if (points.size() < 2) {
    return;
  }
  float viewport[4];
  GPU_viewport_size_get_f(viewport);
  GPUVertFormat *format = immVertexFormat();
  const uint pos = GPU_vertformat_attr_add(format, "pos", gpu::VertAttrType::SFLOAT_32_32_32);
  immBindBuiltinProgram(GPU_SHADER_3D_POLYLINE_UNIFORM_COLOR);
  immUniform2fv("viewportSize", &viewport[2]);
  immUniform1f("lineWidth", width_px * UI_SCALE_FAC);
  immUniformColor4fv(color);
  immBegin(GPU_PRIM_LINES, uint(points.size()));
  for (const float3 &point : points) {
    immVertex3fv(pos, point);
  }
  immEnd();
  immUnbindProgram();
}

static void arrangement_draw_view(const bContext *C, ARegion *region, void * /*arg*/)
{
  const Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr ||
      garment_id_int(&scene->id, ARRANGE_ON, 0) == 0)
  {
    return;
  }
  const Object *avatar = scene->garment->avatar_object;
  if (avatar == nullptr || region == nullptr) {
    return;
  }
  ArrangePoint points[ARRANGE_MAX];
  const int count = arrange_points(avatar, points);
  const int hover = garment_id_int(&scene->id, ARRANGE_HOVER, -1);
  const float4x4 to_world = avatar->object_to_world();
  Vector<float3> plain, hot, card;
  for (int i = 0; i < count; i++) {
    const float3 c = math::transform_point(to_world, points[i].local);
    const float arm = (i == hover) ? 28.0f : 16.0f;
    const float3 dx = math::normalize(math::transform_direction(to_world, float3(1, 0, 0))) * arm;
    const float3 dy = math::normalize(math::transform_direction(to_world, float3(0, 1, 0))) * arm;
    const float3 dz = math::normalize(math::transform_direction(to_world, float3(0, 0, 1))) * arm;
    Vector<float3> &dest = (i == hover) ? hot : plain;
    dest.append(c - dx);
    dest.append(c + dx);
    dest.append(c - dy);
    dest.append(c + dy);
    dest.append(c - dz);
    dest.append(c + dz);
  }
  const int piece_id = garment_id_int(&scene->id, ARRANGE_PIECE, 0);
  GarmentPiece *piece = arrange_piece_id(scene->garment, piece_id);
  if (piece != nullptr && piece->sketch_object != nullptr && hover >= 0 && hover < count) {
    float cx = 0, cy = 0, hx = 40, hy = 40;
    piece_bounds(piece->sketch_object, cx, cy, hx, hy);
    float world[4][4];
    arrange_matrix(avatar, points[hover], cx, cy, 0.0f, 0.0f, world);
    const float corners[4][2] = {
        {cx - hx, cy - hy}, {cx + hx, cy - hy}, {cx + hx, cy + hy}, {cx - hx, cy + hy}};
    float3 w[4];
    for (int i = 0; i < 4; i++) {
      float local[3] = {corners[i][0], corners[i][1], 0.0f};
      mul_m4_v3(world, local);
      w[i] = float3(local);
    }
    for (int i = 0; i < 4; i++) {
      card.append(w[i]);
      card.append(w[(i + 1) % 4]);
    }
  }
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_depth_test(GPU_DEPTH_NONE);
  arrange_draw_lines(plain, float4(0.95f, 0.85f, 0.35f, 0.95f), 2.0f);
  arrange_draw_lines(hot, float4(1.0f, 0.45f, 0.15f, 1.0f), 3.0f);
  arrange_draw_lines(card, float4(0.25f, 0.55f, 0.95f, 0.9f), 2.0f);
  GPU_blend(GPU_BLEND_NONE);

  const int font = BLF_default();
  BLF_size(font, 13.0f * UI_SCALE_FAC);
  BLF_color4f(font, 0.15f, 0.12f, 0.05f, 1.0f);
  GPU_blend(GPU_BLEND_ALPHA);
  for (int i = 0; i < count; i++) {
    float2 px;
    const float3 c = math::transform_point(to_world, points[i].local);
    if (ED_view3d_project_float_global(region, c, px, V3D_PROJ_TEST_CLIP_NEAR) != V3D_PROJ_RET_OK)
    {
      continue;
    }
    BLF_position(font, px.x + 8.0f * UI_SCALE_FAC, px.y + 6.0f * UI_SCALE_FAC, 0.0f);
    BLF_draw(font, points[i].label, strlen(points[i].label));
  }
  GPU_blend(GPU_BLEND_NONE);
}

void garment_arrangement_draw_register()
{
  SpaceType *st = BKE_spacetype_from_id(SPACE_VIEW3D);
  ARegionType *art = st ? BKE_regiontype_from_id(st, RGN_TYPE_WINDOW) : nullptr;
  if (art != nullptr) {
    ED_region_draw_cb_activate(art, arrangement_draw_view, nullptr, REGION_DRAW_POST_VIEW);
  }
}

static wmOperatorStatus garment_arrangement_exec(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Scene has no garment document");
    return OPERATOR_CANCELLED;
  }
  char point[64];
  RNA_string_get(op->ptr, "point", point);
  if (point[0] == '\0') {
    BKE_report(op->reports, RPT_ERROR, "Name an arrangement point");
    return OPERATOR_CANCELLED;
  }
  GarmentPiece *piece = arrange_piece_of(scene->garment, CTX_data_active_object(C));
  if (piece == nullptr) {
    piece = arrange_piece_id(scene->garment, scene->garment->active_piece_id);
  }
  if (piece == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Select a flat pattern piece");
    return OPERATOR_CANCELLED;
  }
  char message[160];
  if (!arrange_place(C,
                     piece,
                     point,
                     RNA_float_get(op->ptr, "offset_x"),
                     RNA_float_get(op->ptr, "offset_y"),
                     RNA_float_get(op->ptr, "bend"),
                     message,
                     sizeof(message)))
  {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  BKE_reportf(op->reports, RPT_INFO, "Placed on %s", message);
  return OPERATOR_FINISHED;
}

static Object *arrange_worn_of(Main *bmain, const int piece_id)
{
  if (bmain == nullptr || piece_id == 0) {
    return nullptr;
  }
  for (Object &object : bmain->objects) {
    if (garment_id_int(&object.id, "garment_worn", 0) == 1 &&
        garment_id_int(&object.id, "garment_mirror", 0) == 0 &&
        garment_id_int(&object.id, ARRANGE_SOURCE, 0) == piece_id)
    {
      return &object;
    }
  }
  return nullptr;
}

void garment_arrangement_pose_get(const Object *worn,
                                  float &r_off_x,
                                  float &r_off_y,
                                  float &r_bend)
{
  r_off_x = 0.0f;
  r_off_y = 0.0f;
  r_bend = 0.0f;
  if (worn == nullptr) {
    return;
  }
  r_off_x = float(garment_id_double(&worn->id, ARRANGE_OFF_X, 0.0));
  r_off_y = float(garment_id_double(&worn->id, ARRANGE_OFF_Y, 0.0));
  r_bend = float(garment_id_double(&worn->id, ARRANGE_BEND, 0.0));
}

bool garment_arrangement_bend_get(
    const Object *worn, Object *source, float &r_centre_x, float &r_width, float &r_bend)
{
  if (!garment_arrangement_uses_point(worn)) {
    return false;
  }
  float cy, hx, hy;
  if (!piece_bounds(source, r_centre_x, cy, hx, hy)) {
    return false;
  }
  /* Use the same bounds that produced the preview, even if a later evaluation
   * gives the source curve a slightly different bound. Old files use its current bounds. */
  r_centre_x = float(garment_id_double(&worn->id, ARRANGE_CENTRE_X, r_centre_x));
  r_width = float(garment_id_double(&worn->id, ARRANGE_WIDTH, hx * 2.0f));
  r_bend = float(garment_id_double(&worn->id, ARRANGE_BEND, 0.0));
  return true;
}

static wmOperatorStatus garment_arrangement_modal(bContext *C,
                                                  wmOperator *op,
                                                  const wmEvent *event)
{
  Scene *scene = CTX_data_scene(C);
  ArrangeTool *tool = static_cast<ArrangeTool *>(op->customdata);
  Object *avatar = (scene && scene->garment) ? scene->garment->avatar_object : nullptr;
  ARegion *region = CTX_wm_region(C);
  if (tool == nullptr || avatar == nullptr || region == nullptr || scene == nullptr) {
    if (scene != nullptr) {
      arrange_flag(scene, false, -1, 0);
    }
    ED_workspace_status_text(C, nullptr);
    MEM_delete(tool);
    op->customdata = nullptr;
    return OPERATOR_CANCELLED;
  }
  if (event->type == EVT_ESCKEY && event->val == KM_PRESS) {
    arrange_flag(scene, false, -1, 0);
    ED_workspace_status_text(C, nullptr);
    MEM_delete(tool);
    op->customdata = nullptr;
    if (ScrArea *area = CTX_wm_area(C)) {
      ED_area_tag_redraw(area);
    }
    return OPERATOR_CANCELLED;
  }
  if (event->type == MOUSEMOVE) {
    const int mval[2] = {event->mval[0], event->mval[1]};
    const int hover = arrange_hover(region, avatar, mval);
    GarmentPiece *active = arrange_piece_of(scene->garment, CTX_data_active_object(C));
    if (active != nullptr) {
      garment_id_int_set(&scene->id, ARRANGE_PIECE, active->id);
    }
    if (hover != tool->hover) {
      tool->hover = hover;
      garment_id_int_set(&scene->id, ARRANGE_HOVER, hover);
      ED_region_tag_redraw(region);
    }
    /* Orbit, zoom and selecting another flat piece keep working. */
    return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
  }
  if (event->type == LEFTMOUSE && event->val == KM_PRESS && tool->hover >= 0) {
    ArrangePoint points[ARRANGE_MAX];
    const int count = arrange_points(avatar, points);
    if (tool->hover >= count) {
      return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
    }
    GarmentPiece *piece = arrange_piece_of(scene->garment, CTX_data_active_object(C));
    if (piece == nullptr) {
      piece = arrange_piece_id(scene->garment, garment_id_int(&scene->id, ARRANGE_PIECE, 0));
    }
    if (piece == nullptr) {
      BKE_report(op->reports, RPT_WARNING, "Select a flat pattern piece");
      return OPERATOR_RUNNING_MODAL;
    }
    garment_id_int_set(&scene->id, ARRANGE_PIECE, piece->id);
    char message[160];
    if (!arrange_place(
            C, piece, points[tool->hover].name, 0.0f, 0.0f, 0.0f, message, sizeof(message)))
    {
      BKE_report(op->reports, RPT_WARNING, message);
    }
    else {
      BKE_reportf(op->reports, RPT_INFO, "Placed on %s", message);
    }
    return OPERATOR_RUNNING_MODAL;
  }
  if ((event->type == WHEELUPMOUSE || event->type == WHEELDOWNMOUSE) && event->val == KM_PRESS) {
    const int piece_id = garment_id_int(&scene->id, ARRANGE_PIECE, 0);
    Object *worn = arrange_worn_of(CTX_data_main(C), piece_id);
    if (worn == nullptr) {
      BKE_report(op->reports, RPT_WARNING, "Place a piece before bending it");
      return OPERATOR_RUNNING_MODAL;
    }
    float off_x = 0.0f, off_y = 0.0f, bend = 0.0f;
    garment_arrangement_pose_get(worn, off_x, off_y, bend);
    const float sign = (event->type == WHEELUPMOUSE) ? 1.0f : -1.0f;
    if ((event->modifier & KM_SHIFT) != 0) {
      off_x += sign * 5.0f;
    }
    else if ((event->modifier & KM_CTRL) != 0) {
      off_y += sign * 5.0f;
    }
    else {
      bend += sign * DEG2RADF(5.0f);
    }
    arrange_set_pose(C, worn, off_x, off_y, bend, true);
    char status[160];
    SNPRINTF(
        status,
        IFACE_("三维安排：偏移 %.0f，%.0f mm，弯曲 %.0f°；Shift/Ctrl 滚轮移动，R 归零，Esc 退出"),
        off_x,
        off_y,
        RAD2DEGF(bend));
    ED_workspace_status_text(C, status);
    return OPERATOR_RUNNING_MODAL;
  }
  if (event->type == EVT_RKEY && event->val == KM_PRESS) {
    const int piece_id = garment_id_int(&scene->id, ARRANGE_PIECE, 0);
    Object *worn = arrange_worn_of(CTX_data_main(C), piece_id);
    if (worn != nullptr) {
      arrange_set_pose(C, worn, 0.0f, 0.0f, 0.0f, true);
    }
    ED_workspace_status_text(
        C,
        IFACE_("三维安排：已归零。悬停预览，单击放置；滚轮弯曲，Shift/Ctrl 滚轮移动，Esc 退出"));
    return OPERATOR_RUNNING_MODAL;
  }
  return OPERATOR_RUNNING_MODAL | OPERATOR_PASS_THROUGH;
}

static wmOperatorStatus garment_arrangement_invoke(bContext *C,
                                                   wmOperator *op,
                                                   const wmEvent *event)
{
  if (RNA_struct_property_is_set(op->ptr, "point")) {
    char point[64];
    RNA_string_get(op->ptr, "point", point);
    if (point[0] != '\0') {
      return garment_arrangement_exec(C, op);
    }
  }
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr || scene->garment == nullptr || scene->garment->avatar_object == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Build an avatar first");
    return OPERATOR_CANCELLED;
  }
  if (G.background || CTX_wm_region(C) == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Name an arrangement point");
    return OPERATOR_CANCELLED;
  }
  GarmentPiece *piece = arrange_piece_of(scene->garment, CTX_data_active_object(C));
  ArrangeTool *tool = MEM_new<ArrangeTool>("garment arrangement");
  tool->hover = -1;
  if (event != nullptr && CTX_wm_region(C) != nullptr) {
    const int mval[2] = {event->mval[0], event->mval[1]};
    tool->hover = arrange_hover(CTX_wm_region(C), scene->garment->avatar_object, mval);
  }
  op->customdata = tool;
  arrange_flag(scene, true, tool->hover, piece != nullptr ? piece->id : 0);
  ED_workspace_status_text(
      C,
      IFACE_(
          "三维安排：悬停预览，单击放置，侧点同时放到对侧；滚轮弯曲，Shift/Ctrl 滚轮移动，R 归零；"
          "中键转视图，点空白处换片；Esc 退出"));
  WM_event_add_modal_handler(C, op);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  return OPERATOR_RUNNING_MODAL;
}

static void garment_arrangement_cancel(bContext *C, wmOperator *op)
{
  Scene *scene = CTX_data_scene(C);
  if (scene != nullptr) {
    arrange_flag(scene, false, -1, 0);
  }
  ED_workspace_status_text(C, nullptr);
  MEM_delete(static_cast<ArrangeTool *>(op->customdata));
  op->customdata = nullptr;
}

void GARMENT_OT_arrangement(wmOperatorType *ot)
{
  ot->name = "Arrange on Body";
  ot->idname = "GARMENT_OT_arrangement";
  ot->description =
      "Show the arrangement points around the avatar. Hover previews the selected piece; "
      "click places it, and a side point places the other side too";
  ot->invoke = garment_arrangement_invoke;
  ot->modal = garment_arrangement_modal;
  ot->exec = garment_arrangement_exec;
  ot->cancel = garment_arrangement_cancel;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_string(ot->srna,
                 "point",
                 nullptr,
                 64,
                 "Point",
                 "Arrangement point name: front, back, neck, waist, arm_r, arm_l. "
                 "Empty starts the 3D tool");
  RNA_def_float(ot->srna,
                "offset_x",
                0.0f,
                -500.0f,
                500.0f,
                "Offset X",
                "Millimetres along the pattern width after the piece is on the point",
                -200.0f,
                200.0f);
  RNA_def_float(ot->srna,
                "offset_y",
                0.0f,
                -500.0f,
                500.0f,
                "Offset Y",
                "Millimetres along the pattern height after the piece is on the point",
                -200.0f,
                200.0f);
  RNA_def_float(ot->srna,
                "bend",
                0.0f,
                -float(M_PI),
                float(M_PI),
                "Bend",
                "Radians the pattern width wraps toward the body. Zero leaves the piece flat",
                -float(M_PI),
                float(M_PI));
}

bool garment_arrangement_uses_point(const Object *object)
{
  const char *name = (object != nullptr) ? arrange_point_name(&object->id) : nullptr;
  return name != nullptr && name[0] != '\0';
}

bool garment_arrangement_set_pose(
    bContext *C, Object *worn, const float off_x, const float off_y, const float bend)
{
  return arrange_set_pose(C, worn, off_x, off_y, bend, true);
}

void garment_arrangement_screen_offset(bContext *C,
                                       Object *worn,
                                       const int start_mval[2],
                                       const int mval[2],
                                       float &r_dx,
                                       float &r_dy)
{
  r_dx = float(mval[0] - start_mval[0]) * 0.8f;
  r_dy = float(mval[1] - start_mval[1]) * 0.8f;
  ARegion *region = CTX_wm_region(C);
  if (region == nullptr || worn == nullptr) {
    return;
  }
  const float3 origin = worn->object_to_world().location();
  const float3 x_axis = math::normalize(
      math::transform_direction(worn->object_to_world(), float3(1.0f, 0.0f, 0.0f)));
  const float3 y_axis = math::normalize(
      math::transform_direction(worn->object_to_world(), float3(0.0f, 1.0f, 0.0f)));
  float2 origin_px, x_px, y_px;
  if (ED_view3d_project_float_global(region, origin, origin_px, V3D_PROJ_TEST_CLIP_NEAR) !=
          V3D_PROJ_RET_OK ||
      ED_view3d_project_float_global(region, origin + x_axis, x_px, V3D_PROJ_TEST_CLIP_NEAR) !=
          V3D_PROJ_RET_OK ||
      ED_view3d_project_float_global(region, origin + y_axis, y_px, V3D_PROJ_TEST_CLIP_NEAR) !=
          V3D_PROJ_RET_OK)
  {
    return;
  }
  const float2 mouse(float(mval[0] - start_mval[0]), float(mval[1] - start_mval[1]));
  const float2 screen_x = x_px - origin_px;
  const float2 screen_y = y_px - origin_px;
  const float x_len = math::length(screen_x);
  const float y_len = math::length(screen_y);
  if (x_len > 1.0e-3f) {
    r_dx = math::dot(mouse, screen_x) / (x_len * x_len);
  }
  if (y_len > 1.0e-3f) {
    r_dy = math::dot(mouse, screen_y) / (y_len * y_len);
  }
}

static bool arrange_reset_board(bContext *C, char *message, const size_t message_len)
{
  Scene *scene = CTX_data_scene(C);
  Main *bmain = CTX_data_main(C);
  GarmentDocument *document = (scene != nullptr) ? scene->garment : nullptr;
  if (document == nullptr || bmain == nullptr) {
    BLI_strncpy(message, "Scene has no garment document", message_len);
    return false;
  }
  Object *board = document->board_object;
  GarmentBoardZones zones;
  if (!garment_board_zones_get(board, zones)) {
    char layout_message[160];
    if (!garment_workspace_layout(bmain, scene, layout_message, sizeof(layout_message)) ||
        !garment_board_zones_get(board, zones))
    {
      BLI_strncpy(message, "The board has no zones", message_len);
      return false;
    }
  }
  int moved = 0;
  Vector<GarmentSketchHold> held;
  garment_bind_sketches(document, held);
  for (GarmentPiece &piece : document->pieces) {
    if (piece.body_part == GARMENT_PART_NONE || piece.sketch_object == nullptr) {
      continue;
    }
    const GarmentBoardZone *best = nullptr;
    float best_area = 0.0f;
    for (const GarmentBoardZone &zone : zones.zones) {
      if (zone.part != piece.body_part) {
        continue;
      }
      const float area = (zone.max.x - zone.min.x) * (zone.max.y - zone.min.y);
      if (best == nullptr || area > best_area) {
        best = &zone;
        best_area = area;
      }
    }
    if (best == nullptr) {
      continue;
    }
    const Sketch *sketch = garment_held_sketch(held, piece.id);
    if (sketch == nullptr) {
      continue;
    }
    float4x4 to_board;
    if (!garment_piece_to_board(board, piece.sketch_object, sketch, to_board)) {
      continue;
    }
    GarmentOutline outline;
    if (!BKE_garment_outline(document, piece.id, outline) || outline.samples.is_empty()) {
      continue;
    }
    float2 low(FLT_MAX);
    float2 high(-FLT_MAX);
    for (const GarmentOutline::Sample &sample : outline.samples) {
      const float3 p = math::transform_point(
          to_board, float3(float(sample.point.x), float(sample.point.y), 0.0f));
      low = math::min(low, p.xy());
      high = math::max(high, p.xy());
    }
    const float2 center = 0.5f * (low + high);
    const float2 target = 0.5f * (best->min + best->max);
    /* Board local axes, not the cached world matrix: the piece may have moved
     * since the last depsgraph evaluation. */
    float board_mat[4][4];
    BKE_object_to_mat4(board, board_mat);
    float origin[3] = {0.0f, 0.0f, 0.0f};
    float tip[3] = {target.x - center.x, target.y - center.y, 0.0f};
    mul_m4_v3(board_mat, origin);
    mul_m4_v3(board_mat, tip);
    float local[4][4];
    BKE_object_to_mat4(piece.sketch_object, local);
    float world[4][4];
    if (piece.sketch_object->parent != nullptr) {
      float parent_mat[4][4];
      float placed[4][4];
      BKE_object_to_mat4(piece.sketch_object->parent, parent_mat);
      mul_m4_m4m4(placed, piece.sketch_object->parentinv, local);
      mul_m4_m4m4(world, parent_mat, placed);
    }
    else {
      copy_m4_m4(world, local);
    }
    world[3][0] += tip[0] - origin[0];
    world[3][1] += tip[1] - origin[1];
    world[3][2] += tip[2] - origin[2];
    BKE_object_apply_mat4(piece.sketch_object, world, false, true);
    DEG_id_tag_update(&piece.sketch_object->id, ID_RECALC_TRANSFORM);
    moved++;
  }
  garment_unbind_sketches(document, held);
  if (moved == 0) {
    BLI_strncpy(message, "No piece has a body part to reset", message_len);
    return false;
  }
  WM_event_add_notifier(C, NC_OBJECT | ND_TRANSFORM, board);
  if (ScrArea *area = CTX_wm_area(C)) {
    ED_area_tag_redraw(area);
  }
  BLI_snprintf(message, message_len, "Reset %d pattern pieces onto their zones", moved);
  return true;
}

static wmOperatorStatus garment_arrangement_from_placement_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  if (bmain == nullptr || scene == nullptr || scene->garment == nullptr) {
    return OPERATOR_CANCELLED;
  }
  Vector<GarmentArrangementSurface> surfaces;
  if (!garment_arrangement_surfaces_from_placement(C, op->reports, surfaces)) {
    BKE_report(op->reports, RPT_ERROR, "Could not initialize the placed pieces for arrangement");
    return OPERATOR_CANCELLED;
  }
  ArrangePoint points[ARRANGE_MAX];
  const int count = arrange_points(scene->garment->avatar_object, points);
  Vector<Object *> created;
  auto cancel_import = [&](const char *message) {
    for (Object *object : created) {
      BKE_id_delete(bmain, object);
    }
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  };
  for (const GarmentArrangementSurface &surface : surfaces) {
    const int role = garment_id_int(&surface.worn->id, "garment_role", -1);
    const char *name = role == GARMENT_PLACE_BACK ? "back" : "front";
    if (role == GARMENT_PLACE_SLEEVE) {
      name = surface.worn->loc[0] < 0.0f ? "arm_l" : "arm_r";
    }
    const ArrangePoint *point = arrange_find(points, count, name);
    GarmentPiece *piece = arrange_piece_id(scene->garment, surface.piece_id);
    if (point == nullptr || piece == nullptr) {
      return cancel_import("The placement has no corresponding arrangement point");
    }
    Object *copy = BKE_object_duplicate(bmain, surface.worn, eDupli_ID_Flags(USER_DUP_OBDATA), 0);
    if (copy == nullptr) {
      return cancel_import("Could not duplicate the placed piece");
    }
    BKE_collection_object_add_from(bmain, scene, surface.worn, copy);
    created.append(copy);
    arrange_tag(copy, piece, *point, 0, piece->id);
    Vector<double> pattern, positions, frame;
    Vector<int> triangles;
    for (const double2 &p : surface.pattern_mm) {
      pattern.extend({p.x, p.y});
    }
    for (const double3 &p : surface.local_mm) {
      positions.extend({p.x, p.y, p.z});
    }
    for (const int3 &tri : surface.triangles) {
      triangles.extend({tri.x, tri.y, tri.z});
    }
    float local[4][4];
    BKE_object_to_mat4(surface.worn, local);
    for (int i = 0; i < 16; i++) {
      frame.append(double((&local[0][0])[i]));
    }
    IDProperty *group = IDP_EnsureProperties(&copy->id);
    IDP_ReplaceInGroup(group,
                       bke::idprop::create(ARRANGE_SURFACE_PATTERN, pattern.as_span()).release());
    IDP_ReplaceInGroup(
        group, bke::idprop::create(ARRANGE_SURFACE_POSITION, positions.as_span()).release());
    IDP_ReplaceInGroup(
        group, bke::idprop::create(ARRANGE_SURFACE_TRIANGLES, triangles.as_span()).release());
    IDP_ReplaceInGroup(group, bke::idprop::create(ARRANGE_FRAME, frame.as_span()).release());
    if (!arrange_set_pose(C, copy, 0.0f, 0.0f, 0.0f, false)) {
      return cancel_import("Could not initialize the imported arrangement");
    }
  }
  for (const GarmentArrangementSurface &surface : surfaces) {
    BKE_id_delete(bmain, surface.worn);
  }
  garment_workspace_visibility(bmain, scene);
  DEG_relations_tag_update(bmain);
  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, nullptr);
  BKE_reportf(
      op->reports, RPT_INFO, "Imported %d placed pieces into arrangement", int(created.size()));
  return OPERATOR_FINISHED;
}

void GARMENT_OT_arrangement_from_placement(wmOperatorType *ot)
{
  ot->name = "Arrange from Placement";
  ot->idname = "GARMENT_OT_arrangement_from_placement";
  ot->description =
      "Import placed panels, including torso wrapping and sleeve rolling, into editable "
      "arrangement";
  ot->exec = garment_arrangement_from_placement_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
}

static bool arrange_reset_body(bContext *C, char *message, const size_t message_len)
{
  Main *bmain = CTX_data_main(C);
  if (bmain == nullptr) {
    BLI_strncpy(message, "Scene has no garment document", message_len);
    return false;
  }
  Vector<Object *> worn;
  for (Object &object : bmain->objects) {
    if (garment_arrangement_uses_point(&object) &&
        garment_id_int(&object.id, "garment_mirror", 0) == 0)
    {
      worn.append(&object);
    }
  }
  int moved = 0;
  for (Object *object : worn) {
    if (arrange_set_pose(C, object, 0.0f, 0.0f, 0.0f, true)) {
      moved++;
    }
  }
  if (moved == 0) {
    BLI_strncpy(message, "No arranged piece to reset", message_len);
    return false;
  }
  BLI_snprintf(message, message_len, "Reset %d worn pieces onto their points", moved);
  return true;
}

static const EnumPropertyItem arrange_reset_items[] = {
    {0, "BOARD", 0, "Board", "Move each piece back to the centre of its body-part zone"},
    {1, "BODY", 0, "Body", "Clear offset and bend so worn pieces sit on their arrangement points"},
    {0, nullptr, 0, nullptr, nullptr},
};

static wmOperatorStatus garment_arrangement_reset_exec(bContext *C, wmOperator *op)
{
  char message[160];
  const bool board = RNA_enum_get(op->ptr, "target") == 0;
  if (!(board ? arrange_reset_board(C, message, sizeof(message)) :
                arrange_reset_body(C, message, sizeof(message))))
  {
    BKE_report(op->reports, RPT_ERROR, message);
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, message);
  return OPERATOR_FINISHED;
}

void GARMENT_OT_arrangement_reset(wmOperatorType *ot)
{
  ot->name = "Reset Arrangement";
  ot->idname = "GARMENT_OT_arrangement_reset";
  ot->description =
      "Put pattern pieces back on their board zones, or worn pieces back on their arrangement "
      "points";
  ot->exec = garment_arrangement_reset_exec;
  ot->poll = garment_has_document_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna,
               "target",
               arrange_reset_items,
               0,
               "Target",
               "Board moves the flat pieces. Body clears offset and bend");
}

}  // namespace blender
