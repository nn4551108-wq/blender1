/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C3: more planes for the sketch, all going through #session_replane_finish, so what is
 * drawn comes along as it does for the world and face planes.
 *
 * - Offset: the plane moved along its own normal by the typed distance.
 * - Through a line: turned about the picked line of the sketch, by the typed angle (90 degrees
 * when nothing is typed), so the new plane contains the line.
 * - Mid plane: halfway between the plane and the parallel face under the cursor (
 *   Midplane).
 * - Named planes: the plane kept in the scene under a number, and put back later. They live in the scene's `sketch_named_planes` system property, in world space.
 *
 * Included in editcurve_sketch_session.inc after editcurve_sketch_plane.inc.
 */

/** Defined in editcurve_sketch_plane_edit.inc, included below. */
static bool session_plane_edit_begin(bContext *C, SketchSession *session, int cmd);

static constexpr const char *SKETCH_PLANE_OFFSET_PROP = "sketch_plane_offset";
static constexpr const char *SKETCH_NAMED_PLANES = "sketch_named_planes";

/** How far the sketch's plane was moved along its normal, from the curve ID. */
static float sketch_plane_offset_get(const Object *ob)
{
  ID *id = (ob != nullptr) ? static_cast<ID *>(ob->data) : nullptr;
  const IDProperty *props = (id != nullptr) ? IDP_ID_system_properties_get(id) : nullptr;
  const IDProperty *p = (props != nullptr) ? IDP_GetPropertyTypeFromGroup(props, SKETCH_PLANE_OFFSET_PROP, IDP_FLOAT) :
                                             nullptr;
  return (p != nullptr) ? IDP_float_get(p) : 0.0f;
}

static void sketch_plane_offset_set(Object *ob, const float value)
{
  IDProperty *props = IDP_ID_system_properties_ensure(static_cast<ID *>(ob->data));
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, SKETCH_PLANE_OFFSET_PROP)) {
    IDP_FreeFromGroup(props, old);
  }
  IDP_AddToGroup(props, bke::idprop::create(SKETCH_PLANE_OFFSET_PROP, value).release());
}

/** The name of a plane of this file for the chip and the status bar. False for the others. */
static bool sketch_plane_label_c(const Object *ob, const Sketch *sk, char *text, const size_t len)
{
  switch (sk->plane_kind) {
    case SKETCH_PLANE_KIND_OFFSET:
      BLI_snprintf(text, len, "偏移平面 %+.4g", sketch_plane_offset_get(ob));
      return true;
    case SKETCH_PLANE_KIND_EDGE:
      BLI_strncpy(text, "过线平面", len);
      return true;
    case SKETCH_PLANE_KIND_MID:
      BLI_strncpy(text, "中面", len);
      return true;
    case SKETCH_PLANE_KIND_NAMED:
      BLI_snprintf(text, len, "命名平面 %d", sk->plane_face);
      return true;
    case SKETCH_PLANE_KIND_POINTS:
      BLI_strncpy(text, sk->plane_face == 2 ? "两点平面" : "三点平面", len);
      return true;
    case SKETCH_PLANE_KIND_THROUGH:
      BLI_strncpy(text, "过点平面", len);
      return true;
    case SKETCH_PLANE_KIND_ALONG:
      BLI_strncpy(text, "沿曲线", len);
      return true;
    default:
      return false;
  }
}

/** The sketch's plane in world space. */
static void session_plane_world(const SketchSession *session, const Sketch *sk, float r_world[4][4])
{
  session_sketch_world_matrix(session->ob, sk, r_world);
}

/** World plane \a world as an object-local basis of the sketch object. */
static void session_plane_local(const SketchSession *session, const float world[4][4], float r_local[4][4])
{
  float inv[4][4];
  if (session->ob != nullptr && invert_m4_m4(inv, session->ob->object_to_world().ptr())) {
    mul_m4_m4m4(r_local, inv, world);
  }
  else {
    copy_m4_m4(r_local, world);
  }
}

/** The plane moved \a d along its normal. */
static bool session_plane_offset(bContext *C, SketchSession *session, const float d)
{
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return false;
  }
  float to[4][4];
  copy_m4_m4(to, sk->basis);
  float n[3];
  normalize_v3_v3(n, sk->basis[2]);
  madd_v3_v3fl(to[3], n, d);
  /* From a plane already moved, the distance adds up; from any other it starts again. */
  const float total = ((sk->plane_kind == SKETCH_PLANE_KIND_OFFSET) ? sketch_plane_offset_get(session->ob) : 0.0f) + d;
  const int axis = sk->plane_axis;
  char note[96];
  SNPRINTF(note, "草图平面沿法向移了 %+.4g（共 %+.4g）。已有的线留在原处", d, total);
  if (!session_replane_finish(C, session, sk, to, SKETCH_PLANE_KIND_OFFSET, axis, 0, nullptr, -1, note)) {
    return false;
  }
  sketch_plane_offset_set(session->ob, total);
  return true;
}

/** The plane turned by \a angle about line \a line of the sketch, so that it contains the line. */
static bool session_plane_edge(bContext *C, SketchSession *session, const int line, const float angle)
{
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return false;
  }
  const SketchEntity &e = sk->entities[line];
  if (e.type != SKETCH_ENT_LINE || !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1)) {
    BKE_sketch_free(sk);
    return false;
  }
  float a[3], b[3];
  session_local_to_world(sk, sk->points[e.p0].co[0], sk->points[e.p0].co[1], session_point_local_z(sk->points[e.p0]), a);
  session_local_to_world(sk, sk->points[e.p1].co[0], sk->points[e.p1].co[1], session_point_local_z(sk->points[e.p1]), b);
  float world[4][4];
  session_plane_world(session, sk, world);
  float x[3], z0[3], y0[3];
  sub_v3_v3v3(x, b, a);
  if (normalize_v3(x) < 1.0e-8f) {
    BKE_sketch_free(sk);
    return false;
  }
  normalize_v3_v3(z0, world[2]);
  cross_v3_v3v3(y0, z0, x);
  normalize_v3(y0);
  /* Turned about X (the line) by angle: Y goes toward the old normal. */
  float y[3], z[3];
  for (int k = 0; k < 3; k++) {
    y[k] = y0[k] * std::cos(angle) + z0[k] * std::sin(angle);
  }
  cross_v3_v3v3(z, x, y);
  normalize_v3(z);
  float to_world[4][4];
  unit_m4(to_world);
  copy_v3_v3(to_world[0], x);
  copy_v3_v3(to_world[1], y);
  copy_v3_v3(to_world[2], z);
  copy_v3_v3(to_world[3], a);
  float to[4][4];
  session_plane_local(session, to_world, to);
  char note[128];
  SNPRINTF(note, "草图平面过这条线，转了 %.4g°（线是新平面的 X 轴）。已有的线留在原处", RAD2DEGF(angle));
  return session_replane_finish(C, session, sk, to, SKETCH_PLANE_KIND_EDGE, 0, 0, nullptr, SKETCH_PLANE_FACE, note);
}

/* -------------------------------------------------------------------- */
/** \name Named planes
 * \{ */

static IDProperty *sketch_named_planes(bContext *C, const bool ensure)
{
  Scene *scene = CTX_data_scene(C);
  if (scene == nullptr) {
    return nullptr;
  }
  IDProperty *props = ensure ? IDP_ID_system_properties_ensure(&scene->id) : IDP_ID_system_properties_get(&scene->id);
  if (props == nullptr) {
    return nullptr;
  }
  IDProperty *group = IDP_GetPropertyTypeFromGroup(props, SKETCH_NAMED_PLANES, IDP_GROUP);
  if (group == nullptr && ensure) {
    group = bke::idprop::create_group(SKETCH_NAMED_PLANES).release();
    IDP_AddToGroup(props, group);
  }
  return group;
}

static IDProperty *sketch_named_plane(bContext *C, const int number)
{
  IDProperty *group = sketch_named_planes(C, false);
  char name[16];
  SNPRINTF(name, "%d", number);
  return (group != nullptr) ? IDP_GetPropertyTypeFromGroup(group, name, IDP_GROUP) : nullptr;
}

/** The numbers of the named planes, in order. */
static Vector<int> sketch_named_plane_numbers(bContext *C)
{
  Vector<int> out;
  if (IDProperty *group = sketch_named_planes(C, false)) {
    for (IDProperty &p : group->data.group) {
      out.append(atoi(p.name));
    }
  }
  std::sort(out.begin(), out.end());
  return out;
}

/** The sketch's plane kept as named plane \a number (the next free one when 0). \return It. */
static int session_plane_save(bContext *C, SketchSession *session, int number)
{
  Sketch *sk = session_sketch(session->ob);
  IDProperty *group = sketch_named_planes(C, true);
  if (sk == nullptr || group == nullptr) {
    BKE_sketch_free(sk);
    return -1;
  }
  if (number <= 0) {
    const Vector<int> used = sketch_named_plane_numbers(C);
    number = used.is_empty() ? 1 : used.last() + 1;
  }
  char name[16];
  SNPRINTF(name, "%d", number);
  if (IDProperty *old = IDP_GetPropertyFromGroup(group, name)) {
    IDP_FreeFromGroup(group, old);
  }
  float world[4][4];
  session_plane_world(session, sk, world);
  char label[96];
  sketch_plane_label(session->ob, sk, label, sizeof(label));
  IDProperty *rec = bke::idprop::create_group(name).release();
  IDP_AddToGroup(rec, bke::idprop::create("basis", Span<float>(&world[0][0], 16)).release());
  IDP_AddToGroup(rec, bke::idprop::create("from", StringRefNull(label)).release());
  char title[64];
  SNPRINTF(title, "平面 %d", number);
  IDP_AddToGroup(rec, bke::idprop::create("name", StringRefNull(title)).release());
  IDP_AddToGroup(group, rec);
  BKE_sketch_free(sk);
  return number;
}

/** The stored basis of named plane \a number, in world space. */
static bool sketch_named_plane_basis(bContext *C, const int number, float r_world[4][4])
{
  IDProperty *rec = sketch_named_plane(C, number);
  const IDProperty *basis = (rec != nullptr) ? IDP_GetPropertyTypeFromGroup(rec, "basis", IDP_ARRAY) : nullptr;
  if (basis == nullptr || basis->len != 16 || basis->subtype != IDP_FLOAT) {
    return false;
  }
  memcpy(&r_world[0][0], IDP_array_voidp_get(basis), sizeof(float) * 16);
  return true;
}

/** The name shown for named plane \a number: the stored one, or "平面 N" for an older record. */
static void sketch_named_plane_title(bContext *C, const int number, char *text, const size_t len)
{
  IDProperty *rec = sketch_named_plane(C, number);
  const IDProperty *name = (rec != nullptr) ? IDP_GetPropertyTypeFromGroup(rec, "name", IDP_STRING) : nullptr;
  if (name != nullptr && IDP_string_get(name)[0] != '\0') {
    BLI_strncpy(text, IDP_string_get(name), len);
    return;
  }
  BLI_snprintf(text, len, "平面 %d", number);
}

/** The sketch put on named plane \a number. \a align_view turns the view to face it. */
static bool session_plane_restore(bContext *C, SketchSession *session, const int number, const bool align_view)
{
  float world[4][4];
  if (!sketch_named_plane_basis(C, number, world)) {
    return false;
  }
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return false;
  }
  float to[4][4];
  session_plane_local(session, world, to);
  char note[96];
  SNPRINTF(note, "草图平面换到命名平面 %d。已有的线留在原处", number);
  return session_replane_finish(C,
                                session,
                                sk,
                                to,
                                SKETCH_PLANE_KIND_NAMED,
                                0,
                                number,
                                nullptr,
                                align_view ? SKETCH_PLANE_FACE : -1,
                                note);
}

/** The status line's list of the named planes. */
static void session_plane_list_note(bContext *C, SketchSession *session, const char *lead)
{
  const Vector<int> numbers = sketch_named_plane_numbers(C);
  std::string text = lead;
  if (numbers.is_empty()) {
    text += "（还没有命名平面）";
  }
  else {
    text += "命名平面：";
    for (const int n : numbers) {
      text += std::to_string(n) + " ";
    }
  }
  session_note(session, text.c_str());
}

/** \} */

static bool session_run_c_plane(bContext *C, SketchSession *session, Sketch *sk, const int cmd)
{
  if (!ELEM(cmd,
            SKETCH_KM_PLANE_OFFSET,
            SKETCH_KM_PLANE_EDGE,
            SKETCH_KM_PLANE_MID,
            SKETCH_KM_PLANE_SAVE,
            SKETCH_KM_PLANE_RESTORE,
            SKETCH_KM_PLANE_DELETE,
            SKETCH_KM_PLANE_3PT,
            SKETCH_KM_PLANE_THROUGH,
            SKETCH_KM_PLANE_ALONG))
  {
    return false;
  }
  (void)sk;
  session_plane_edit_begin(C, session, cmd);
  return true;
}

#include "editcurve_sketch_plane_edit.inc"
