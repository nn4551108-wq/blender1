/* Which plane a sketch is drawn on. Included
 * inside namespace blender from `editcurve_sketch_session.inc`, before the modal handler.
 *
 * - Nothing asks for a plane first. A new sketch lies on the plane of the view when the view
 *   looks straight down an axis, and on the world XY plane otherwise.
 * - Space puts the sketch on the face under the cursor and turns the view to it; Shift+Space
 *   keeps the view. The sketch menu has the XY, XZ and YZ planes.
 * - Changing the plane keeps the drawing: the points keep their place in the world, and what is
 *   off the new plane becomes a point with its own height (#SKETCH_POINT_3D). Later strokes start
 * on the new plane, so a sketch can run across several planes. Curves that only make sense in their own plane (arcs, ellipses, splines) stay
 *   put only when the new plane is parallel to the old one. */

/** #CURVE_OT_sketch_edit "plane". */
enum {
  SKETCH_PLANE_KEEP = 0,
  SKETCH_PLANE_XY = 1,
  SKETCH_PLANE_XZ = 2,
  SKETCH_PLANE_YZ = 3,
  /** The sheet or mesh face under the cursor. */
  SKETCH_PLANE_FACE = 4,
};

static const EnumPropertyItem sketch_plane_items[] = {
    {SKETCH_PLANE_KEEP, "KEEP", 0, "Keep", "The plane the sketch has, or the default for a new one"},
    {SKETCH_PLANE_XY, "XY", 0, "XY", "World XY plane, seen from the top"},
    {SKETCH_PLANE_XZ, "XZ", 0, "XZ", "World XZ plane, seen from the front"},
    {SKETCH_PLANE_YZ, "YZ", 0, "YZ", "World YZ plane, seen from the right"},
    {SKETCH_PLANE_FACE, "FACE", 0, "Face", "The face under the cursor"},
    {0, nullptr, 0, nullptr, nullptr},
};

/** Rotation of a world plane; the origin is left alone. */
static void sketch_plane_axes(int plane, float basis[4][4])
{
  static const float axes[3][3][3] = {
      /* XY: from the top. */
      {{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}},
      /* XZ: from the front, Y points away. */
      {{1.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {0.0f, -1.0f, 0.0f}},
      /* YZ: from the right. */
      {{0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}},
  };
  const int i = std::clamp(plane - SKETCH_PLANE_XY, 0, 2);
  for (int k = 0; k < 3; k++) {
    copy_v3_v3(basis[k], axes[i][k]);
    basis[k][3] = 0.0f;
  }
  basis[3][3] = 1.0f;
}

/**
 * The plane of a new sketch: the view's when it looks straight along an axis (a top, front or
 * side view, also one orbited back within a degree), world XY otherwise. Taking the view as it
 * is gave tilted planes whenever the view was orbited.
 */
static void sketch_plane_default(const RegionView3D *rv3d, Sketch *sk)
{
  float basis[4][4];
  sketch_plane_axes(SKETCH_PLANE_XY, basis);
  int kind = SKETCH_PLANE_KIND_WORLD;
  int axis = SKETCH_PLANE_AXIS_XY;
  if (rv3d != nullptr) {
    float quat[4];
    copy_qt_qt(quat, rv3d->viewquat);
    eRegionView3D_View view;
    eRegionView3D_ViewAxisRoll roll;
    if (ED_view3d_quat_to_axis_view_and_reset_quat(quat, DEG2RADF(1.0f), &view, &roll)) {
      float origin[3];
      copy_v3_v3(origin, basis[3]);
      Sketch tmp = {};
      unit_m4(tmp.basis);
      session_basis_from_viewquat(&tmp, quat);
      copy_m4_m4(basis, tmp.basis);
      copy_v3_v3(basis[3], origin);
      basis[3][3] = 1.0f;
      /* Looking straight down an axis makes a world plane: its name, not a plane that follows
       * the view. Only an orbited view is a view plane. */
      switch (view) {
        case RV3D_VIEW_FRONT:
        case RV3D_VIEW_BACK:
          axis = SKETCH_PLANE_AXIS_XZ;
          break;
        case RV3D_VIEW_RIGHT:
        case RV3D_VIEW_LEFT:
          axis = SKETCH_PLANE_AXIS_YZ;
          break;
        default:
          axis = SKETCH_PLANE_AXIS_XY;
          break;
      }
    }
    else {
      /* An orbited view: the sketch starts on XY, which is still a world plane. */
      kind = SKETCH_PLANE_KIND_WORLD;
      axis = SKETCH_PLANE_AXIS_XY;
    }
  }
  copy_m4_m4(sk->basis, basis);
  sk->plane_kind = kind;
  sk->plane_axis = axis;
  sk->plane_face = 0;
}

/** Curves whose shape is written in the sketch's own XY: only a move that keeps the plane's axes
 * can carry them. Arcs, ellipses, conics and splines have no form off their plane. */
static bool session_sketch_has_flat_curves(const Sketch *sk)
{
  for (int i = 0; sk != nullptr && i < sk->entities_num; i++) {
    if (ELEM(sk->entities[i].type,
             SKETCH_ENT_ARC,
             SKETCH_ENT_ELLIPSE,
             SKETCH_ENT_CONIC,
             SKETCH_ENT_SPLINE))
    {
      return true;
    }
  }
  return false;
}

/** \a a and \a b turn the same way: the same axes, however they are placed. */
static bool session_basis_same_axes(const float a[4][4], const float b[4][4])
{
  for (int i = 0; i < 3; i++) {
    /* A zero row has no direction: it can only match one that is zero too. */
    if (len_squared_v3v3(a[i], a[i]) < 1.0e-10f || len_squared_v3v3(b[i], b[i]) < 1.0e-10f) {
      if (len_squared_v3v3(a[i], b[i]) > 1.0e-10f) {
        return false;
      }
      continue;
    }
    if (dot_v3v3(a[i], b[i]) < 1.0f - 1.0e-5f) {
      return false;
    }
  }
  return true;
}

/**
 * Re-express every point of \a sk through \a map (old plane into the new one): the shape stays
 * where it is in the world, and a point off the new plane keeps its height as
 * #SKETCH_POINT_3D. What is left of the drawing is therefore a 3D sketch that runs across
 * planes.
 */
static void session_replane_points(const float map[4][4], Sketch *sk)
{
  for (int i = 0; i < sk->points_num; i++) {
    SketchPoint &p = sk->points[i];
    float w[3] = {p.co[0], p.co[1], session_point_local_z(p)};
    mul_m4_v3(map, w);
    p.co[0] = w[0];
    p.co[1] = w[1];
    p.flag &= ~SKETCH_POINT_3D;
    p._pad = 0;
    if (std::fabs(w[2]) > 1.0e-5f) {
      p.flag |= SKETCH_POINT_3D;
      const float z = w[2];
      memcpy(&p._pad, &z, sizeof(z));
    }
  }
  /* A picked region is a point in sketch XY. */
  for (int i = 0; i < sk->region_picks_num && sk->region_picks != nullptr; i++) {
    float w[3] = {sk->region_picks[size_t(i) * 3],
                  sk->region_picks[size_t(i) * 3 + 1],
                  sk->region_picks[size_t(i) * 3 + 2]};
    mul_m4_v3(map, w);
    sk->region_picks[size_t(i) * 3] = w[0];
    sk->region_picks[size_t(i) * 3 + 1] = w[1];
    sk->region_picks[size_t(i) * 3 + 2] = w[2];
  }
}

/** A constraint that reads the sketch's X or Y axis: horizontal, vertical, and an angle or a
 * length measured from X. A move that turns the axes leaves them meaningless. */
static bool session_cons_frame_relative(const SketchConstraint &c)
{
  if (ELEM(c.type, SKETCH_CONS_HORIZONTAL, SKETCH_CONS_VERTICAL)) {
    return true;
  }
  if (c.type == SKETCH_CONS_ANGLE && c.entity_b < 0) {
    return true;
  }
  return (c.type == SKETCH_CONS_DISTANCE) &&
         (c.flag & (SKETCH_CONS_ALONG_X | SKETCH_CONS_ALONG_Y)) != 0;
}

/** Drop the constraints #session_cons_frame_relative names, and their names with them. */
static int session_drop_frame_constraints(Sketch *sk)
{
  int keep = 0;
  for (int i = 0; i < sk->constraints_num; i++) {
    if (!session_cons_frame_relative(sk->constraints[i])) {
      if (keep != i) {
        sk->constraints[keep] = sk->constraints[i];
        if (sk->names != nullptr) {
          memcpy(sk->names + size_t(keep) * 64, sk->names + size_t(i) * 64, 64);
        }
      }
      keep++;
    }
  }
  const int dropped = sk->constraints_num - keep;
  sk->constraints_num = keep;
  return dropped;
}

/** Run with the sketch's own view region in the context: view operators need it, and a menu
 * click has the header there. */
static void session_view_align_plane(bContext *C, SketchSession *session, int plane, const Sketch *sk)
{
  ARegion *region_prev = CTX_wm_region(C);
  ScrArea *area_prev = CTX_wm_area(C);
  CTX_wm_area_set(C, session->area);
  CTX_wm_region_set(C, session->region);
  if (plane == SKETCH_PLANE_FACE) {
    session_align_view_to_basis(C, sk);
  }
  else {
    session_call_view_axis(C,
                           plane == SKETCH_PLANE_XZ ? "FRONT" :
                           plane == SKETCH_PLANE_YZ ? "RIGHT" :
                                                      "TOP");
  }
  CTX_wm_area_set(C, area_prev);
  CTX_wm_region_set(C, region_prev);
}

/** \a from re-expressed in \a to: the map that takes a point of the old sketch to the new one. */
static void session_basis_map(const float from[4][4], const float to[4][4], float r_map[4][4])
{
  float inv[4][4];
  if (!invert_m4_m4(inv, to)) {
    unit_m4(r_map);
    return;
  }
  mul_m4_m4m4(r_map, inv, from);
}

/** The plane of \a plane, placed at the 3D cursor. */
static void session_plane_basis(bContext *C, int plane, float r_basis[4][4])
{
  unit_m4(r_basis);
  sketch_plane_axes(plane, r_basis);
  if (const Scene *scene = CTX_data_scene(C)) {
    copy_v3_v3(r_basis[3], scene->cursor.location);
  }
  r_basis[3][3] = 1.0f;
}

static const char *sketch_plane_note(int plane, bool fresh_sketch)
{
  switch (plane) {
    case SKETCH_PLANE_XY:
      return fresh_sketch ? "已在 XY 平面上新建草图" : "草图平面改为 XY";
    case SKETCH_PLANE_XZ:
      return fresh_sketch ? "已在 XZ 平面上新建草图" : "草图平面改为 XZ";
    case SKETCH_PLANE_YZ:
      return fresh_sketch ? "已在 YZ 平面上新建草图" : "草图平面改为 YZ";
    default:
      return fresh_sketch ? "已在这个面上新建草图" : "草图平面已贴到这个面上";
  }
}

/** The source kind and its detail for \a plane as #session_replane is about to set it. */
static void sketch_plane_source(int plane, const SketchFacePick &pick,
                                int *r_kind, int *r_axis, int *r_face)
{
  *r_axis = 0;
  *r_face = 0;
  switch (plane) {
    case SKETCH_PLANE_XY:
      *r_kind = SKETCH_PLANE_KIND_WORLD;
      *r_axis = SKETCH_PLANE_AXIS_XY;
      break;
    case SKETCH_PLANE_XZ:
      *r_kind = SKETCH_PLANE_KIND_WORLD;
      *r_axis = SKETCH_PLANE_AXIS_XZ;
      break;
    case SKETCH_PLANE_YZ:
      *r_kind = SKETCH_PLANE_KIND_WORLD;
      *r_axis = SKETCH_PLANE_AXIS_YZ;
      break;
    default:
      *r_kind = SKETCH_PLANE_KIND_FACE;
      *r_face = pick.face_id;
      break;
  }
}

/** Which world plane \a sk is on, or #SKETCH_PLANE_KEEP for a face or a view plane. */
static int sketch_plane_of(const Sketch *sk)
{
  if (sk == nullptr) {
    return SKETCH_PLANE_KEEP;
  }
  for (const int plane : {SKETCH_PLANE_XY, SKETCH_PLANE_XZ, SKETCH_PLANE_YZ}) {
    float basis[4][4];
    unit_m4(basis);
    sketch_plane_axes(plane, basis);
    if (session_basis_same_axes(sk->basis, basis)) {
      return plane;
    }
  }
  return SKETCH_PLANE_KEEP;
}

/** The world plane's short name, or null when \a axis is not one. */
static const char *sketch_plane_axis_text(int axis)
{
  switch (axis) {
    case SKETCH_PLANE_AXIS_XY:
      return "XY";
    case SKETCH_PLANE_AXIS_XZ:
      return "XZ";
    case SKETCH_PLANE_AXIS_YZ:
      return "YZ";
    default:
      return nullptr;
  }
}

/**
 * The plane's name for the chip and the status bar: the world plane, the face it is on with the
 * object it belongs to, or a plane that follows the view. Read from the recorded source, so a
 * face plane whose axes happen to line up with the world is still named after its face.
 *
 * \param ob: The sketch object, for the object of a face plane. Null leaves the face unnamed.
 * \param text: Where to write the name.
 * \param len: Bytes available in \a text.
 * \return \a text.
 */
/* The offset, through-a-line, mid and named planes, in editcurve_sketch_c_plane.inc. */
static bool sketch_plane_label_c(const Object *ob, const Sketch *sk, char *text, size_t len);

static const char *sketch_plane_label(const Object *ob, const Sketch *sk, char *text, size_t len)
{
  const int kind = (sk != nullptr) ? sk->plane_kind : -1;
  if (sk != nullptr && sketch_plane_label_c(ob, sk, text, len)) {
    return text;
  }
  if (kind == SKETCH_PLANE_KIND_FACE) {
    const Object *host = (ob != nullptr) ? sketch_noted_host(ob) : nullptr;
    if (host != nullptr && sk->plane_face > 0) {
      BLI_snprintf(text, len, "面 · %s", host->id.name + 2);
    }
    else if (host != nullptr) {
      BLI_snprintf(text, len, "面 · %s（曲面切面）", host->id.name + 2);
    }
    else {
      BLI_strncpy(text, "面所在平面", len);
    }
    return text;
  }
  if (kind == SKETCH_PLANE_KIND_VIEW) {
    /* A view plane that lines up with the world is named after it; an orbited one is not. */
    const int plane = sketch_plane_of(sk);
    const char *axis = (plane != SKETCH_PLANE_KEEP) ?
                           sketch_plane_axis_text(
                               plane == SKETCH_PLANE_XY ? SKETCH_PLANE_AXIS_XY :
                               plane == SKETCH_PLANE_XZ ? SKETCH_PLANE_AXIS_XZ :
                                                          SKETCH_PLANE_AXIS_YZ) :
                           nullptr;
    if (axis != nullptr) {
      BLI_snprintf(text, len, "视图 %s", axis);
    }
    else {
      BLI_strncpy(text, "视图平面", len);
    }
    return text;
  }
  if (kind == SKETCH_PLANE_KIND_WORLD) {
    if (const char *axis = sketch_plane_axis_text(sk->plane_axis)) {
      BLI_snprintf(text, len, "%s 平面", axis);
      return text;
    }
  }
  /* No recorded source (a file from before it was kept) or an axis the basis no longer matches:
   * the basis is all there is. */
  const int plane = sketch_plane_of(sk);
  const char *axis = (plane == SKETCH_PLANE_XY) ? "XY" :
                     (plane == SKETCH_PLANE_XZ) ? "XZ" :
                     (plane == SKETCH_PLANE_YZ) ? "YZ" :
                                                  nullptr;
  if (axis != nullptr) {
    BLI_snprintf(text, len, "%s 平面", axis);
  }
  else {
    BLI_strncpy(text, "自定义平面", len);
  }
  return text;
}

/**
 * Put \a sk (the session's sketch, freed here) on the plane \a to (object-local), keeping what is
 * drawn: refused when the axes turn and the sketch has curves written in its own XY. The plane's
 * source is \a kind, \a axis and \a face_id; \a pick is the face it lies on, or null. With
 * \a align_plane other than -1 the view turns to the plane, as #session_view_align_plane does for
 * it. \a note is what the status bar says. \return False when it was refused.
 */
static bool session_replane_finish(bContext *C,
                                   SketchSession *session,
                                   Sketch *sk,
                                   const float to[4][4],
                                   const int kind,
                                   const int axis,
                                   const int face_id,
                                   const SketchFacePick *pick,
                                   const int align_plane,
                                   const char *note_text)
{
  float map[4][4];
  session_basis_map(sk->basis, to, map);
  const bool same_axes = session_basis_same_axes(sk->basis, to);
  if (!same_axes && session_sketch_has_flat_curves(sk)) {
    session_note(session,
                 "这个面和草图的取向不同：弧、圆、椭圆和样条只能在它们原来的方向上。删掉它们，或者新建一张草图");
    BKE_sketch_free(sk);
    return false;
  }
  const int dropped = session_drop_frame_constraints(sk);
  session_replane_points(map, sk);
  copy_m4_m4(sk->basis, to);
  sk->plane_kind = kind;
  sk->plane_axis = axis;
  sk->plane_face = face_id;
  session_reset_stroke_state(session);
  session_forget_picks(session);
  session->ext_cache_ob = nullptr;
  session->ext_cache.clear();
  session->ext_outline.clear();
  if (pick == nullptr) {
    sketch_note_host(session->ob, SketchFacePick{});
    session->host = nullptr;
  }
  else {
    sketch_note_host(session->ob, *pick);
    session->host = pick->host;
  }
  session_publish(C, session, sk);
  DEG_id_tag_update(static_cast<ID *>(session->ob->data), ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, session->ob->data);
  if (align_plane >= 0) {
    session_view_align_plane(C, session, align_plane, sk);
  }
  char note[320];
  if (dropped > 0) {
    SNPRINTF(note,
             "%s。%d 个读草图 X/Y 轴的约束已去掉（水平、竖直、沿轴尺寸、和 X 轴的角度），平面转正后轴的取向变了",
             note_text,
             dropped);
  }
  else {
    STRNCPY(note, note_text);
  }
  session_note(session, note);
  BKE_sketch_free(sk);
  return true;
}

/**
 * Put the session's sketch on \a plane, keeping what is drawn.
 *
 * The points are re-expressed in the new plane and their world positions do not move; a point
 * off the new plane keeps its height and becomes #SKETCH_POINT_3D, so drawing after the change
 * makes a sketch that runs across planes.
 *
 * Curves written in the old XY (arcs, ellipses, conics, splines) cannot lie off it: a plane that
 * turns the axes is refused while the sketch has any, and the caller says why. Constraints that
 * read the sketch's own X and Y axis lose their meaning when the axes turn; those are dropped.
 *
 * \return False when no face was under the cursor, or when the sketch cannot go to that plane.
 */
static bool session_replane(
    bContext *C, SketchSession *session, int plane, bool align_view, const wmEvent *event)
{
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return false;
  }
  float to[4][4];
  session_plane_basis(C, plane, to);
  SketchFacePick pick;
  bool face = false;
  if (plane == SKETCH_PLANE_FACE) {
    /* A bare ray test: #session_attach_face would also write this sketch's host, which must not
     * happen when the plane turns out to be one the drawing cannot go to. */
    Sketch *probe = BKE_sketch_new();
    bool hit = false;
    if (event != nullptr && session->region != nullptr) {
      float ray_start[3], ray_dir[3];
      const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
      ED_view3d_win_to_ray(session->region, mval, ray_start, ray_dir);
      hit = sketch_plane_from_ray(C, session->ob, probe, ray_start, ray_dir, &pick);
    }
    if (!hit) {
      BKE_sketch_free(probe);
      BKE_sketch_free(sk);
      return false;
    }
    copy_m4_m4(to, probe->basis);
    BKE_sketch_free(probe);
    face = true;
  }
  else if (session->ob != nullptr) {
    /* World axes and the cursor are world space. basis is stored object-local, same as a face
     * plane, so a transformed sketch object does not apply them a second time. */
    float inv[4][4], local[4][4];
    if (invert_m4_m4(inv, session->ob->object_to_world().ptr())) {
      mul_m4_m4m4(local, inv, to);
      copy_m4_m4(to, local);
    }
  }
  int kind = 0, axis = 0, face_id = 0;
  sketch_plane_source(plane, pick, &kind, &axis, &face_id);
  return session_replane_finish(C,
                                session,
                                sk,
                                to,
                                kind,
                                axis,
                                face_id,
                                face ? &pick : nullptr,
                                align_view ? plane : -1,
                                sketch_plane_note(plane, false));
}

/** The corner rate of the reference frame: fixed in the world, so zooming shows its size. */
constexpr float SKETCH_PLANE_FRAME = 8.0f;

/** The two viewport grid levels currently visible in this region: its fine and major spacing.
 * In perspective the distance is to \a sk's plane, the same blend the viewport uses for its
 * floor. A world-Z distance collapses when the view turns to face XZ or YZ. */
static void session_viewport_grid_steps(const bContext *C,
                                        const SketchSession *session,
                                        const RegionView3D *rv3d,
                                        const Sketch *sk,
                                        float &r_minor_step,
                                        float &r_major_step)
{
  const Scene *scene = (C != nullptr) ? CTX_data_scene(C) : nullptr;
  const View3D *v3d = (C != nullptr) ? CTX_wm_view3d(C) : nullptr;
  if (scene == nullptr || v3d == nullptr || rv3d == nullptr || session->region == nullptr) {
    r_minor_step = 1.0f;
    r_major_step = 10.0f;
    return;
  }

  /* The viewport overlay uses the same stepped values, then picks a level from its distance. */
  float steps[8];
  ED_view3d_grid_steps(scene, v3d, rv3d, steps);
  float dist = rv3d->dist;
  if (rv3d->is_persp) {
    float cam_pos[3], cam_back[3], plane_no[3], plane_co[3];
    copy_v3_v3(cam_pos, rv3d->viewinv[3]);
    copy_v3_v3(cam_back, rv3d->viewinv[2]);
    if (sk != nullptr) {
      copy_v3_v3(plane_no, sk->basis[2]);
      copy_v3_v3(plane_co, sk->basis[3]);
    }
    else {
      zero_v3(plane_co);
      plane_no[0] = plane_no[1] = 0.0f;
      plane_no[2] = 1.0f;
    }
    if (normalize_v3(plane_no) < 1.0e-8f) {
      plane_no[0] = plane_no[1] = 0.0f;
      plane_no[2] = 1.0f;
    }
    const float facing = std::fabs(dot_v3v3(cam_back, plane_no));
    float to_plane[3];
    sub_v3_v3v3(to_plane, plane_co, cam_pos);
    const float perp = std::fabs(dot_v3v3(to_plane, plane_no));
    const float along = perp / std::max(facing, 1.0e-6f);
    dist = along * facing + perp * (1.0f - facing);
  }
  else if (RV3D_VIEW_IS_AXIS(rv3d->view)) {
    /* The overlay uses this zoom-derived distance in axis-aligned orthographic views. */
    dist = 10.0f * 12.0f / (session->region->sizex * rv3d->winmat[0][0]);
    dist = std::max(dist, steps[0]);
  }
  else {
    dist = rv3d->dist;
  }
  int level = 0;
  for (; level < 7; level++) {
    const float next = (steps[level + 1] > 0.0f) ? steps[level + 1] : steps[level] * 10.0f;
    if (next >= dist) {
      break;
    }
  }
  /* The viewport fades between adjacent levels. Its lower level is the fine grid, and the
   * selected level is the major grid. This keeps the sketch lattice at the same density while
   * Blender promotes the scene grid during zoom. */
  r_major_step = std::max(steps[level], 1.0e-6f);
  r_minor_step = (level > 0) ? std::max(steps[level - 1], 1.0e-6f) : r_major_step;
}

/**
 * The ghost of the plane under the cursor: a wire square on the face a click would put the sketch
 * on, blue where the sketch could go there and red where it could not (it holds curves that stay
 * in their own plane). Shown while the face entry of the chip is armed, so the preview answers the
 * click that is about to happen rather than restating where the plane already is.
 */
/** Filled in editcurve_sketch_plane_edit.inc. The chip menu lists named planes after the four. */
static void session_plane_menu_fill(bContext *C, SketchSession *session);
static const char *session_plane_entry_text(int i);

static void session_plane_row_text(const SketchSession *session, const int i, char *buf, const size_t len)
{
  if (i >= 0 && i < 4) {
    BLI_strncpy(buf, session_plane_entry_text(i), len);
    return;
  }
  const int named = i - 4;
  if (named >= 0 && named < session->plane_menu_named_num) {
    BLI_strncpy(buf, session->plane_menu_label[named], len);
    return;
  }
  BLI_strncpy(buf, "删除", len);
}

static int session_plane_menu_rows(const SketchSession *session)
{
  return 4 + session->plane_menu_named_num + (session->plane_menu_has_delete ? 1 : 0);
}

static void session_draw_plane_ghost(const SketchSession *session,
                                     const Sketch * /*sk*/,
                                     const RegionView3D *rv3d,
                                     uint pos)
{
  const bool editing = session->phase == SKETCH_PHASE_PLANE && session->plane_edit_ok;
  if (!editing && (!session->plane_hover_ok || !session->plane_pick_face)) {
    return;
  }
  /* Both bases are in the sketch object's local space, which is where the vertices go. */
  const float(*basis)[4] = editing ? session->plane_edit_basis : session->plane_hover_basis;
  const bool refused = editing ? session->plane_edit_refused : session->plane_hover_refused;

  float half = SKETCH_PLANE_FRAME;
  if (rv3d != nullptr && session->region != nullptr) {
    const float px = ED_view3d_pixel_size(rv3d, basis[3]);
    half = std::max(half, px * float(std::min(session->region->winx, session->region->winy)) * 0.35f);
  }
  if (refused) {
    immUniformColor4f(0.95f, 0.30f, 0.30f, 0.45f);
  }
  else {
    immUniformColor4f(0.30f, 0.62f, 0.95f, 0.40f);
  }

  auto to_world = [&](const float x, const float y, float r[3]) {
    const float local[3] = {x, y, 0.0f};
    mul_m4_v3(const_cast<float(*)[4]>(basis), const_cast<float *>(local));
    copy_v3_v3(r, local);
  };

  immBegin(GPU_PRIM_LINE_LOOP, 4);
  float p[3];
  to_world(-half, -half, p);
  immVertex3fv(pos, p);
  to_world(half, -half, p);
  immVertex3fv(pos, p);
  to_world(half, half, p);
  immVertex3fv(pos, p);
  to_world(-half, half, p);
  immVertex3fv(pos, p);
  immEnd();

  /* The face's normal, so the ghost reads as a plane and not as a frame on the screen. */
  const float tick = (rv3d != nullptr) ? ED_view3d_pixel_size(rv3d, basis[3]) * 22.0f : 0.08f;
  float n[3] = {basis[2][0], basis[2][1], basis[2][2]};
  normalize_v3(n);
  float a[3], b[3];
  copy_v3_v3(a, basis[3]);
  madd_v3_v3v3fl(b, a, n, tick);
  immBegin(GPU_PRIM_LINES, 2);
  immVertex3fv(pos, a);
  immVertex3fv(pos, b);
  immEnd();
}

/**
 * The reference frame of the plane the next stroke goes on: a barely tinted work surface, a
 * gray-blue grid, and a cross at the origin. The cell under the cursor fills and gets a quiet
 * outline and reticle, so the pointer has a relationship to the plane without covering the model:
 *
 * - Its size follows the view, so it covers about the same part of the screen at any zoom, and it
 *   never runs off past the edges as a hard diagonal.
 * - Its grid is independent of the snap grid. Minor lines are fainter than major lines, and they
 *   fade out once a cell is only a few pixels, so zooming out does not pile them into a sheet.
 * - The cell under the cursor and the origin cross lift slightly while the mouse is on the plane.
 *
 * Drawn after the session's program is bound, with #pos its 3D vertex attribute. This is the only
 * place in the sketch draw that turns alpha blending on for 3D lines: the caller leaves it off,
 * and turns it back off afterwards.
 */
static void session_draw_plane_frame(const bContext *C,
                                     const SketchSession *session,
                                     const Sketch *sk,
                                     const RegionView3D *rv3d,
                                     uint pos)
{
  /* The frame covers the view: half the shorter screen side in world units, at least the old
   * fixed size so a distant plane still shows. */
  float half = SKETCH_PLANE_FRAME;
  if (rv3d != nullptr && session->region != nullptr) {
    const float px = ED_view3d_pixel_size(rv3d, sk->basis[3]);
    const float span = px * float(std::min(session->region->winx, session->region->winy)) * 0.6f;
    half = std::max(half, span);
  }
  const bool hot = session->hover_ok && std::fabs(session->hover[0]) <= half &&
                   std::fabs(session->hover[1]) <= half;
  float grid_step, major_step;
  session_viewport_grid_steps(C, session, rv3d, sk, grid_step, major_step);
  /* Do not use TH_WIRE here: Blender's dark theme deliberately makes that color black.
   * Fine lines add up when a cell covers only a few pixels. Full strength near 32 px, gone by 6. */
  float line_fade = 1.0f;
  float px = 0.0f;
  if (rv3d != nullptr) {
    px = std::max(ED_view3d_pixel_size(rv3d, sk->basis[3]), 1.0e-8f);
    const float minor_px = grid_step / px;
    line_fade = std::max(0.0f, std::min(1.0f, (minor_px - 6.0f) / 26.0f));
  }
  /* Highlight the spacing that is still on screen. An aligned front or side view keeps the
   * major lines and fades the fine ones; the cursor cell used to stay on that faded step, so
   * turning the view to face the plane made the highlight disappear. */
  float cell_step = (line_fade > 0.02f) ? grid_step : major_step;
  if (px > 0.0f) {
    for (int n = 0; n < 8 && cell_step < half && (cell_step / px) < 8.0f; n++) {
      const float grown = cell_step * 10.0f;
      if (grown > half) {
        break;
      }
      cell_step = grown;
    }
  }
  /* A work plane is a sheet, visible from either side. The view's cull state would drop the
   * fill when the camera looks at the back of the basis. */
  const GPUFaceCullTest cull_prev = GPU_face_culling_get();
  GPU_face_culling(GPU_CULL_NONE);
  const float plane_fill[4] = {0.22f, 0.34f, 0.44f, 0.016f};
  immUniformColor4fv(plane_fill);
  immBegin(GPU_PRIM_TRIS, 6);
  float p[3];
  session_local_to_world(sk, -half, -half, 0.0f, p);
  immVertex3fv(pos, p);
  session_local_to_world(sk, half, -half, 0.0f, p);
  immVertex3fv(pos, p);
  session_local_to_world(sk, half, half, 0.0f, p);
  immVertex3fv(pos, p);
  session_local_to_world(sk, -half, -half, 0.0f, p);
  immVertex3fv(pos, p);
  session_local_to_world(sk, half, half, 0.0f, p);
  immVertex3fv(pos, p);
  session_local_to_world(sk, -half, half, 0.0f, p);
  immVertex3fv(pos, p);
  immEnd();

  /* The outer boundary is intentionally open: no dark square is left around the work area. */
  Vector<float3> minor_lines;
  Vector<float3> major_lines;
  const int first_line = int(std::floor(-half / grid_step)) - 1;
  const int last_line = int(std::ceil(half / grid_step)) + 1;
  for (int i = first_line; i <= last_line; i++) {
    const float t = float(i) * grid_step;
    const float major_index = t / major_step;
    const bool major = std::fabs(major_index - std::round(major_index)) < 1.0e-4f;
    Vector<float3> &lines = major ? major_lines : minor_lines;
    float a[3], b[3];
    session_local_to_world(sk, t, -half, 0.0f, a);
    session_local_to_world(sk, t, half, 0.0f, b);
    lines.append(float3(a));
    lines.append(float3(b));
    session_local_to_world(sk, -half, t, 0.0f, a);
    session_local_to_world(sk, half, t, 0.0f, b);
    lines.append(float3(a));
    lines.append(float3(b));
  }
  if (line_fade > 0.02f && !minor_lines.is_empty()) {
    immUniformColor4f(0.58f, 0.68f, 0.74f, (hot ? 0.07f : 0.04f) * line_fade);
    GPU_line_width(1.0f);
    immBegin(GPU_PRIM_LINES, uint(minor_lines.size()));
    for (const float3 &v : minor_lines) {
      immVertex3fv(pos, v);
    }
    immEnd();
  }
  immUniformColor4f(0.52f, 0.64f, 0.72f, hot ? 0.14f : 0.08f);
  GPU_line_width(1.0f);
  immBegin(GPU_PRIM_LINES, uint(major_lines.size()));
  for (const float3 &v : major_lines) {
    immVertex3fv(pos, v);
  }
  immEnd();

  /* The cursor's cell gets a faint fill and a quiet outline. */
  if (hot && cell_step > 1.0e-8f) {
    const float x0 = std::floor(session->hover[0] / cell_step) * cell_step;
    const float x1 = x0 + cell_step;
    const float y0 = std::floor(session->hover[1] / cell_step) * cell_step;
    const float y1 = y0 + cell_step;
    immUniformColor4f(0.42f, 0.58f, 0.68f, 0.06f);
    immBegin(GPU_PRIM_TRIS, 6);
    float a[3], b[3];
    session_local_to_world(sk, x0, y0, 0.0f, a);
    session_local_to_world(sk, x1, y0, 0.0f, b);
    immVertex3fv(pos, a);
    immVertex3fv(pos, b);
    session_local_to_world(sk, x1, y1, 0.0f, a);
    immVertex3fv(pos, a);
    session_local_to_world(sk, x0, y0, 0.0f, a);
    immVertex3fv(pos, a);
    session_local_to_world(sk, x1, y1, 0.0f, a);
    immVertex3fv(pos, a);
    session_local_to_world(sk, x0, y1, 0.0f, a);
    immVertex3fv(pos, a);
    immEnd();

    immUniformColor4f(0.55f, 0.70f, 0.78f, 0.32f);
    GPU_line_width(1.0f);
    immBegin(GPU_PRIM_LINE_LOOP, 4);
    session_local_to_world(sk, x0, y0, 0.0f, a);
    immVertex3fv(pos, a);
    session_local_to_world(sk, x1, y0, 0.0f, a);
    immVertex3fv(pos, a);
    session_local_to_world(sk, x1, y1, 0.0f, a);
    immVertex3fv(pos, a);
    session_local_to_world(sk, x0, y1, 0.0f, a);
    immVertex3fv(pos, a);
    immEnd();

    /* A small screen-space reticle tracks the exact cursor point inside the highlighted cell. */
    if (rv3d != nullptr) {
      float hover[3], right[3], up[3];
      session_local_to_world(sk, session->hover[0], session->hover[1], 0.0f, hover);
      copy_v3_v3(right, rv3d->viewinv[0]);
      copy_v3_v3(up, rv3d->viewinv[1]);
      normalize_v3(right);
      normalize_v3(up);
      const float radius = ED_view3d_pixel_size(rv3d, hover) * 7.0f;
      immUniformColor4f(0.62f, 0.76f, 0.82f, 0.38f);
      immBegin(GPU_PRIM_LINE_LOOP, 16);
      for (int i = 0; i < 16; i++) {
        const float angle = float(i) * (2.0f * 3.14159265f / 16.0f);
        float q[3];
        madd_v3_v3v3fl(q, hover, right, std::cos(angle) * radius);
        madd_v3_v3fl(q, up, std::sin(angle) * radius);
        immVertex3fv(pos, q);
      }
      immEnd();
    }
  }
  /* The origin cross, in the theme's axis colors, in a size that stays on screen. */
  const float tick = (rv3d != nullptr) ? ED_view3d_pixel_size(rv3d, sk->basis[3]) * 14.0f : 0.05f;
  float o[3];
  copy_v3_v3(o, sk->basis[3]);
  float x_axis[3] = {sk->basis[0][0], sk->basis[0][1], sk->basis[0][2]};
  float y_axis[3] = {sk->basis[1][0], sk->basis[1][1], sk->basis[1][2]};
  normalize_v3(x_axis);
  normalize_v3(y_axis);
  mul_v3_fl(x_axis, tick);
  mul_v3_fl(y_axis, tick);
  float p0[3], p1[3];
  float axis_col[3];
  ui::theme::get_color_3fv(TH_AXIS_X, axis_col);
  immUniformColor4f(axis_col[0], axis_col[1], axis_col[2], 0.38f);
  immBegin(GPU_PRIM_LINES, 2);
  add_v3_v3v3(p0, o, x_axis);
  sub_v3_v3v3(p1, o, x_axis);
  immVertex3fv(pos, p0);
  immVertex3fv(pos, p1);
  immEnd();
  ui::theme::get_color_3fv(TH_AXIS_Y, axis_col);
  immUniformColor4f(axis_col[0], axis_col[1], axis_col[2], 0.38f);
  immBegin(GPU_PRIM_LINES, 2);
  add_v3_v3v3(p0, o, y_axis);
  sub_v3_v3v3(p1, o, y_axis);
  immVertex3fv(pos, p0);
  immVertex3fv(pos, p1);
  immEnd();
  /* A pale halo keeps the origin legible while the X/Y axis colors preserve orientation. */
  if (rv3d != nullptr) {
    const float radius = ED_view3d_pixel_size(rv3d, o) * 10.0f;
    float right[3], up[3];
    copy_v3_v3(right, rv3d->viewinv[0]);
    copy_v3_v3(up, rv3d->viewinv[1]);
    normalize_v3(right);
    normalize_v3(up);
    immUniformColor4f(0.52f, 0.66f, 0.74f, 0.24f);
    GPU_line_width(1.0f);
    immBegin(GPU_PRIM_LINE_LOOP, 20);
    for (int i = 0; i < 20; i++) {
      const float angle = float(i) * (2.0f * 3.14159265f / 20.0f);
      float q[3];
      madd_v3_v3v3fl(q, o, right, std::cos(angle) * radius);
      madd_v3_v3fl(q, up, std::sin(angle) * radius);
      immVertex3fv(pos, q);
    }
    immEnd();
  }
  GPU_face_culling(cull_prev);
  GPU_line_width(2.0f);
}

/**
 * The plane chip: the plane in short, drawn over the view's top left, as the size chips are. A
 * click opens the three world planes and the face under the cursor, a click on one puts the sketch
 * there (see #session_plane_command); Esc or a click elsewhere closes it.
 */

/** Where the plane chip sits, in region pixels: the middle of the bottom edge, clear of the tool
 * bar on the left and of the status bar below, and where it is. */
static float2 session_plane_chip_at(const ARegion *region)
{
  const float px = UI_SCALE_FAC;
  const float winx = (region != nullptr) ? float(region->winx) : 800.0f;
  return float2(0.5f * winx, 30.0f * px);
}

static const char *session_plane_entry_text(int i)
{
  return i == 0 ? "XY" : i == 1 ? "XZ" : i == 2 ? "YZ" : "面";
}

static int session_plane_entry_of(int i)
{
  return i == 3 ? SKETCH_PLANE_FACE : SKETCH_PLANE_XY + i;
}

/** The entry under \a mval: 0 to 3 are XY, XZ, YZ and the face, then named planes, then 删除. */
static int session_plane_menu_at(const ARegion *region, const SketchSession *session, const int mval[2])
{
  if (!session->plane_menu_open || region == nullptr) {
    return -1;
  }
  const float px = UI_SCALE_FAC;
  const float2 base = session_plane_chip_at(region);
  const float2 mouse{float(mval[0]), float(mval[1])};
  char text[64];
  const int rows = session_plane_menu_rows(session);
  for (int i = 0; i < rows; i++) {
    const float2 c = base + float2(0.0f, float(i + 1) * 24.0f * px);
    session_plane_row_text(session, i, text, sizeof(text));
    if (ED_view_chip_hit(c, text, mouse)) {
      return i;
    }
  }
  return -1;
}

/** The chip and its menu, in region pixel space. */
static void session_draw_plane_chip(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk)
{
  if (region == nullptr) {
    return;
  }
  const float px = UI_SCALE_FAC;
  const float2 base = session_plane_chip_at(region);
  session_plane_menu_fill(const_cast<bContext *>(C), const_cast<SketchSession *>(session));
  const int hot_entry = session_plane_menu_at(region, session, session->plane_chip_mval);
  char label[96];
  if (session->phase == SKETCH_PHASE_PLANE && session->plane_edit_tag[0] != '\0') {
    BLI_strncpy(label, session->plane_edit_tag, sizeof(label));
  }
  else {
    sketch_plane_label(session->ob, sk, label, sizeof(label));
  }
  GPU_matrix_push_projection();
  wmOrtho2_region_pixelspace(region);
  ED_view_chip_draw(base, label, VIEW_CHIP_VALUE, true, session->hover_plane_chip, false);
  if (session->plane_menu_open) {
    char row[64];
    const int rows = session_plane_menu_rows(session);
    for (int i = 0; i < rows; i++) {
      const float2 c = base + float2(0.0f, float(i + 1) * 24.0f * px);
      session_plane_row_text(session, i, row, sizeof(row));
      ED_view_chip_draw(c, row, VIEW_CHIP_VALUE, true, hot_entry == i, false);
    }
  }
  GPU_matrix_pop_projection();
  /* For tests: the chip's center in window pixels, and -1 when it is not drawn. */
  if (wmWindowManager *wm = CTX_wm_manager(C)) {
    IDProperty *props = wm->id.properties;
    const IDProperty *on = props ? IDP_GetPropertyFromGroup(props, "sketch_marks_report") : nullptr;
    if (on != nullptr && on->type == IDP_INT && IDP_int_get(on) != 0) {
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_plane_chip")) {
        IDP_FreeFromGroup(props, old);
      }
      IDPropertyTemplate val{};
      val.array.len = 3;
      val.array.type = IDP_FLOAT;
      IDProperty *arr = IDP_New(IDP_ARRAY, &val, "sketch_plane_chip");
      float *data = static_cast<float *>(IDP_array_voidp_get(arr));
      data[0] = float(region->winrct.xmin) + base.x;
      data[1] = float(region->winrct.ymin) + base.y;
      data[2] = session->plane_menu_open ? 1.0f : 0.0f;
      IDP_AddToGroup(props, arr);
      /* And the text it shows, so a test can tell a world plane from a face. */
      if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sketch_plane_chip_text")) {
        IDP_FreeFromGroup(props, old);
      }
      IDP_AddToGroup(props, IDP_NewString(label, "sketch_plane_chip_text"));
      auto report_row = [&](const char *prop, const int row) {
        if (IDProperty *old = IDP_GetPropertyFromGroup(props, prop)) {
          IDP_FreeFromGroup(props, old);
        }
        if (!session->plane_menu_open || row < 0) {
          return;
        }
        IDPropertyTemplate row_val{};
        row_val.array.len = 2;
        row_val.array.type = IDP_FLOAT;
        IDProperty *row_arr = IDP_New(IDP_ARRAY, &row_val, prop);
        float *row_data = static_cast<float *>(IDP_array_voidp_get(row_arr));
        row_data[0] = float(region->winrct.xmin) + base.x;
        row_data[1] = float(region->winrct.ymin) + base.y + float(row + 1) * 24.0f * px;
        IDP_AddToGroup(props, row_arr);
      };
      report_row("sketch_plane_xy_at", 0);
      report_row("sketch_plane_named_at", session->plane_menu_named_num > 0 ? 4 : -1);
    }
  }
}
static bool session_plane_command(
    bContext *C, SketchSession *session, int plane, bool align_view, const wmEvent *event)
{
  const bool moved = session_replane(C, session, plane, align_view, event);
  if (!moved) {
    session_note(session,
                 "没有换平面：光标下没有面，或者草图里的弧、圆、椭圆和样条只能在原平面上");
  }
  return moved;
}

/** How far the cursor has to move before the face under it is looked up again. */
constexpr int SKETCH_PLANE_HOVER_PX = 6;

/**
 * Follow the face under the cursor with a ghost of the plane the sketch would get: what Space and
 * a click on the face entry of the chip do, shown before the click rather than after it. The plane
 * is refused (drawn in warning) when the sketch holds curves that cannot leave their own plane.
 *
 * The lookup is a ray test over every visible sheet and mesh, so it is done once per few pixels
 * rather than per event, and not at all while a stroke is open.
 */
static void session_plane_hover(bContext *C, SketchSession *session, const Sketch *sk,
                                const wmEvent *event)
{
  if (event == nullptr || session->region == nullptr || session->phase != 0) {
    session->plane_hover_ok = false;
    session->plane_hover_refused = false;
    session->plane_hover_mval[0] = -1;
    return;
  }
  if (session->plane_hover_mval[0] >= 0 &&
      std::abs(session->plane_hover_mval[0] - event->mval[0]) < SKETCH_PLANE_HOVER_PX &&
      std::abs(session->plane_hover_mval[1] - event->mval[1]) < SKETCH_PLANE_HOVER_PX)
  {
    return;
  }
  session->plane_hover_mval[0] = event->mval[0];
  session->plane_hover_mval[1] = event->mval[1];
  session->plane_hover_ok = false;
  session->plane_hover_refused = false;
  session->plane_hover_ob = nullptr;
  session->plane_hover_face = 0;

  float ray_start[3], ray_dir[3];
  const float mval[2] = {float(event->mval[0]), float(event->mval[1])};
  ED_view3d_win_to_ray(session->region, mval, ray_start, ray_dir);
  Sketch *probe = BKE_sketch_new();
  SketchFacePick pick;
  const bool hit = sketch_plane_from_ray(C, session->ob, probe, ray_start, ray_dir, &pick);
  if (hit) {
    copy_m4_m4(session->plane_hover_basis, probe->basis);
    /* The same rule the move itself applies: curves written in the sketch's own XY cannot go to a
     * plane whose axes turn. */
    session->plane_hover_refused =
        !session_basis_same_axes(sk->basis, session->plane_hover_basis) &&
        session_sketch_has_flat_curves(sk);
    session->plane_hover_ok = true;
    session->plane_hover_ob = pick.host;
    session->plane_hover_face = pick.face_id;
  }
  BKE_sketch_free(probe);
}
