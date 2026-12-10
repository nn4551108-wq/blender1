/* Snapping and inference of the interactive sketch. Included inside namespace blender from
 * `editcurve_sketch_session.inc`, after the session helpers and the tools.
 *
 * Every mouse move collects candidates: points and curves of the sketch, its origin and axes,
 * inference lines (horizontal and vertical from the anchor, parallel and perpendicular to other
 * lines, alignment with tracked points), the grid, and the sheets and meshes under the cursor.
 * The best one by rank, then by distance, moves the cursor. A click binds the new point to what
 * it snapped to with a constraint; alignment and the grid only place it. */

/** Pixels around the cursor #session_mouse_xy turns into the `tol` of a snap. */
constexpr float SKETCH_SNAP_PX = 18.0f;

/** Lower wins before the distance is looked at. */
enum {
  SNAP_RANK_END = 0,
  SNAP_RANK_ISECT = 1,
  SNAP_RANK_CENTER = 2,
  SNAP_RANK_MID = 3,
  SNAP_RANK_PERP = 4,
  SNAP_RANK_TAN = 5,
  /** Where curves would cross when extended. */
  SNAP_RANK_VISECT = 6,
  /** Where an inference line crosses a curve, an axis or another inference line. */
  SNAP_RANK_GUIDE_CROSS = 7,
  SNAP_RANK_ON = 8,
  SNAP_RANK_AXIS = 9,
  SNAP_RANK_GUIDE = 10,
  SNAP_RANK_EXT_EDGE = 11,
  SNAP_RANK_GRID = 12,
};

/** Snap categories the snap menu turns on and off. Stored in the window manager as
 * `sketch_snap_off`, the bits that are off. */
enum {
  SNAP_CAT_END = 1 << 0,
  SNAP_CAT_MID = 1 << 1,
  SNAP_CAT_CENTER = 1 << 2,
  SNAP_CAT_ISECT = 1 << 3,
  SNAP_CAT_VISECT = 1 << 4,
  SNAP_CAT_TAN = 1 << 5,
  SNAP_CAT_PERP = 1 << 6,
  SNAP_CAT_ON = 1 << 7,
  SNAP_CAT_GUIDE = 1 << 8,
  SNAP_CAT_ANGLE = 1 << 9,
  SNAP_CAT_EXT = 1 << 10,
};

struct SessionSnapPick {
  int rank = 1000;
  float d = 0.0f;
  int kind = SKETCH_SNAP_NONE;
  int ent = -1;
  int ent_b = -1;
  int axis = 0;
  int guide_num = 0;
  SketchGuide guides[2];
  float co[2] = {0.0f, 0.0f};
  /** Outside snaps: the point before projection, and the cached outline loop and piece it is
   * on. A piece of -1 is the whole loop, for a face center. */
  float ext[3] = {0.0f, 0.0f, 0.0f};
  int ext_loop = -1;
  int ext_piece = -1;
  /** The object an outside snap is on, and the mesh vertex for a vertex snap (else -1). */
  const Object *ext_ob = nullptr;
  int ext_vert = -1;
  /** Vertex count of the evaluated mesh when #ext_vert numbers its vertices, else 0. */
  int ext_vcount = 0;
};

static bool session_snap_enabled(const SketchSession *session)
{
  /* Ctrl inverts the toggle, as it does for snapping in a transform. */
  return session->snap_off == session->snap_held_off;
}

static void session_snap_clear(SketchSession *session)
{
  session->snap_kind = SKETCH_SNAP_NONE;
  session->snap_ent = -1;
  session->snap_ent_b = -1;
  session->snap_axis = 0;
  session->snap_guide_num = 0;
  session->ext_outline.clear();
}

static void session_track_reset(SketchSession *session)
{
  session->track_num = 0;
}

static bool session_snap_is_point(int kind)
{
  return ELEM(kind,
              SKETCH_SNAP_END,
              SKETCH_SNAP_MID,
              SKETCH_SNAP_CENTER,
              SKETCH_SNAP_ISECT,
              SKETCH_SNAP_VISECT,
              SKETCH_SNAP_QUAD,
              SKETCH_SNAP_ORIGIN,
              SKETCH_SNAP_EXT_VERT,
              SKETCH_SNAP_EXT_MID,
              SKETCH_SNAP_EXT_CENTER,
              SKETCH_SNAP_EXT_FACE,
              SKETCH_SNAP_CV,
              SKETCH_SNAP_KNOT,
              SKETCH_SNAP_ALONG,
              SKETCH_SNAP_BETWEEN);
}

static bool session_snap_is_ext(int kind)
{
  return ELEM(kind,
              SKETCH_SNAP_EXT_VERT,
              SKETCH_SNAP_EXT_MID,
              SKETCH_SNAP_EXT_CENTER,
              SKETCH_SNAP_EXT_FACE,
              SKETCH_SNAP_EXT_EDGE);
}

static int session_snap_category(int kind)
{
  switch (kind) {
    case SKETCH_SNAP_END:
    case SKETCH_SNAP_ORIGIN:
      return SNAP_CAT_END;
    case SKETCH_SNAP_MID:
      return SNAP_CAT_MID;
    case SKETCH_SNAP_CENTER:
    case SKETCH_SNAP_QUAD:
      return SNAP_CAT_CENTER;
    case SKETCH_SNAP_ISECT:
      return SNAP_CAT_ISECT;
    case SKETCH_SNAP_VISECT:
      return SNAP_CAT_VISECT;
    case SKETCH_SNAP_TAN:
      return SNAP_CAT_TAN;
    case SKETCH_SNAP_PERP:
      return SNAP_CAT_PERP;
    case SKETCH_SNAP_ON:
    case SKETCH_SNAP_AXIS:
      return SNAP_CAT_ON;
    case SKETCH_SNAP_GUIDE:
      return SNAP_CAT_GUIDE;
    default:
      return session_snap_is_ext(kind) ? SNAP_CAT_EXT : 0;
  }
}

/** Remember a point the cursor snapped to; guides align with the last few of them. */
static void session_track_push(SketchSession *session, const float co[2])
{
  for (int i = 0; i < session->track_num; i++) {
    if (len_v2v2(session->track[i], co) < 1.0e-6f) {
      return;
    }
  }
  if (session->track_num == SKETCH_TRACK_MAX) {
    for (int i = 1; i < SKETCH_TRACK_MAX; i++) {
      copy_v2_v2(session->track[i - 1], session->track[i]);
    }
    session->track_num--;
  }
  copy_v2_v2(session->track[session->track_num], co);
  session->track_num++;
}

static bool session_ent_is_ref(const SketchEntity &e)
{
  return (e.flag & SKETCH_ENT_REFERENCE) != 0;
}

/** Nothing snaps to it: reference geometry, which has its own snaps, and hidden curves (C8). */
static bool session_ent_unsnappable(const SketchEntity &e)
{
  return (e.flag & (SKETCH_ENT_REFERENCE | SKETCH_ENT_HIDDEN)) != 0;
}

static bool session_point_lies_on(const Sketch *sk, int point, int ent)
{
  if (!session_idx_ok(sk, point) || ent < 0 || ent >= sk->entities_num) {
    return false;
  }
  const float *p = sk->points[point].co;
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
    const float *a = sk->points[e.p0].co;
    const float *b = sk->points[e.p1].co;
    const float abx = b[0] - a[0];
    const float aby = b[1] - a[1];
    const float lab = std::hypot(abx, aby);
    if (lab < 1.0e-8f) {
      return len_v2v2(p, a) <= 1.0e-5f;
    }
    const float gap = std::fabs((p[0] - a[0]) * aby - (p[1] - a[1]) * abx) / lab;
    return gap <= std::max(1.0e-5f, lab * 1.0e-4f);
  }
  if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0) && e.radius > 1.0e-8f) {
    const float gap = std::fabs(len_v2v2(sk->points[e.p0].co, p) - e.radius);
    return gap <= std::max(1.0e-5f, e.radius * 1.0e-4f);
  }
  if (e.type == SKETCH_ENT_ELLIPSE && session_idx_ok(sk, e.p0) && e.radius > 1.0e-8f && e.sweep > 1.0e-8f) {
    /* The same measure as the solver's point-on-ellipse equation. */
    const float rot = session_ellipse_rot(e);
    const float dx = p[0] - sk->points[e.p0].co[0];
    const float dy = p[1] - sk->points[e.p0].co[1];
    const float u = dx * std::cos(rot) + dy * std::sin(rot);
    const float v = -dx * std::sin(rot) + dy * std::cos(rot);
    const float gap = std::fabs(std::sqrt(u * u / (e.radius * e.radius) + v * v / (e.sweep * e.sweep)) - 1.0f) *
                      std::sqrt(e.radius * e.sweep);
    return gap <= std::max(1.0e-5f, e.radius * 1.0e-4f);
  }
  if (ELEM(e.type, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
    SketchCurve c;
    if (!session_curve(sk, ent, c)) {
      return false;
    }
    const double gap = BKE_sketch_curve_closest(c, double2(p[0], p[1]), false, nullptr);
    return gap <= std::max(1.0e-5, c.length * 1.0e-4);
  }
  return false;
}

/* -------------------------------------------------------------------- */
/** \name Reference geometry
 *
 * The origin, the axes and points projected from outside are fixed construction entities with
 * #SKETCH_ENT_REFERENCE. They are made the first time a snap needs them.
 * \{ */

static int session_ref_point(Sketch *sk, const float co[2])
{
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_POINT && session_ent_is_ref(e) && session_idx_ok(sk, e.p0) &&
        len_v2v2(sk->points[e.p0].co, co) < 1.0e-6f)
    {
      return i;
    }
  }
  const int p = session_add_point(sk, co[0], co[1], SKETCH_POINT_FIXED | SKETCH_POINT_REF);
  const int ent = session_add_entity(sk, SKETCH_ENT_POINT, p, -1, -1, 0.0f, 0.0f);
  sk->entities[ent].flag |= SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE;
  return ent;
}

/** The X (1) or Y (2) axis as a fixed line from the origin. */
static int session_ref_axis(Sketch *sk, int axis)
{
  const float zero[2] = {0.0f, 0.0f};
  const float tip[2] = {axis == 1 ? 1.0f : 0.0f, axis == 2 ? 1.0f : 0.0f};
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type == SKETCH_ENT_LINE && session_ent_is_ref(e) && session_idx_ok(sk, e.p0) &&
        session_idx_ok(sk, e.p1) && len_v2v2(sk->points[e.p0].co, zero) < 1.0e-6f &&
        len_v2v2(sk->points[e.p1].co, tip) < 1.0e-6f)
    {
      return i;
    }
  }
  const int origin = session_ref_point(sk, zero);
  const int p0 = sk->entities[origin].p0;
  const int p1 = session_add_point(sk, tip[0], tip[1], SKETCH_POINT_FIXED | SKETCH_POINT_REF);
  const int ent = session_add_entity(sk, SKETCH_ENT_LINE, p0, p1, -1, 0.0f, 0.0f);
  sk->entities[ent].flag |= SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_REFERENCE;
  return ent;
}

/* -------------------------------------------------------------------- */
/** \name Links to the model
 *
 * A reference point made from a mesh or sheet remembers where it came from in the group
 * `sketch_links` next to the sketch: the object by name, the mesh vertex (or -1) and the point in
 * the object's own space. #session_links_refresh projects them again, so the sketch follows when
 * the object is moved or the vertex edited, as Project in and Use in. A link
 * finds its point by the place it last put it, which survives deletes renumbering the points.
 * \{ */

static constexpr const char *SKETCH_LINKS_GROUP = "sketch_links";

static IDProperty *session_links(Object *ob, bool ensure)
{
  ID *id = static_cast<ID *>(ob->data);
  IDProperty *sys = ensure ? IDP_ID_system_properties_ensure(id) : IDP_ID_system_properties_get(id);
  if (sys == nullptr) {
    return nullptr;
  }
  IDProperty *links = IDP_GetPropertyTypeFromGroup(sys, SKETCH_LINKS_GROUP, IDP_GROUP);
  if (links == nullptr && ensure) {
    links = bke::idprop::create_group(SKETCH_LINKS_GROUP).release();
    IDP_AddToGroup(sys, links);
  }
  return links;
}

/**
 * The evaluated mesh of a mesh object with modifiers, and its matrix. Null without modifiers:
 * then the vertex numbers are those of the original mesh.
 */
static const Mesh *session_eval_mesh(const Depsgraph *depsgraph, const Object *ob, float4x4 *r_world)
{
  if (depsgraph == nullptr || ob == nullptr || ob->type != OB_MESH ||
      BLI_listbase_is_empty(&ob->modifiers))
  {
    return nullptr;
  }
  const Object *eval = DEG_get_evaluated(depsgraph, DEG_get_original(ob));
  const Mesh *mesh = (eval != nullptr) ? BKE_object_get_evaluated_mesh(eval) : nullptr;
  if (mesh != nullptr && r_world != nullptr) {
    *r_world = eval->object_to_world();
  }
  return mesh;
}

/** The world position a link points at now. */
static bool session_link_world(Main *bmain, const Depsgraph *depsgraph, const IDProperty *link, float r_world[3])
{
  const IDProperty *ob_name = IDP_GetPropertyTypeFromGroup(link, "ob", IDP_STRING);
  const IDProperty *vert = IDP_GetPropertyTypeFromGroup(link, "vert", IDP_INT);
  const IDProperty *local = IDP_GetPropertyTypeFromGroup(link, "local", IDP_ARRAY);
  if (ob_name == nullptr || local == nullptr || local->len != 3) {
    return false;
  }
  Object *src = reinterpret_cast<Object *>(
      BKE_libblock_find_name(bmain, ID_OB, IDP_string_get(ob_name)));
  if (src == nullptr) {
    return false;
  }
  float3 p(static_cast<const float *>(IDP_array_voidp_get(local)));
  /* A vertex of the evaluated mesh (with modifiers) holds while the mesh keeps its vertex count. */
  const IDProperty *vcount = IDP_GetPropertyTypeFromGroup(link, "vcount", IDP_INT);
  if (vcount != nullptr && IDP_int_get(vcount) > 0 && vert != nullptr && IDP_int_get(vert) >= 0) {
    float4x4 world;
    const Mesh *mesh = session_eval_mesh(depsgraph, src, &world);
    if (mesh != nullptr && mesh->verts_num == IDP_int_get(vcount) && IDP_int_get(vert) < mesh->verts_num) {
      copy_v3_v3(r_world, math::transform_point(world, mesh->vert_positions()[IDP_int_get(vert)]));
      return true;
    }
  }
  else if (vert != nullptr && IDP_int_get(vert) >= 0 && src->type == OB_MESH && src->data != nullptr) {
    const Span<float3> verts = id_cast<Mesh *>(src->data)->vert_positions();
    if (IDP_int_get(vert) < verts.size()) {
      p = verts[IDP_int_get(vert)];
    }
  }
  copy_v3_v3(r_world, math::transform_point(src->object_to_world(), p));
  return true;
}

/**
 * Remember that the reference point at \a xy comes from \a world on \a src: vertex \a vert of the
 * original mesh, or of the evaluated one when \a vcount (its vertex count) is above 0.
 */
static void session_link_add(
    Object *sketch_ob, const Object *src, int vert, int vcount, const float world[3], const float xy[2])
{
  if (sketch_ob == nullptr || src == nullptr) {
    return;
  }
  IDProperty *links = session_links(sketch_ob, true);
  /* One link per place. */
  for (IDProperty &link_ref : links->data.group) {
    IDProperty *link = &link_ref;
    const IDProperty *at = IDP_GetPropertyTypeFromGroup(link, "xy", IDP_ARRAY);
    if (at != nullptr && at->len == 2 && len_v2v2(static_cast<const float *>(IDP_array_voidp_get(at)), xy) < 1.0e-6f) {
      return;
    }
  }
  const float3 local = math::transform_point(math::invert(src->object_to_world()), float3(world));
  char name[32];
  /* Removed links leave gaps in the numbers: take the first free name. */
  for (int n = BLI_listbase_count(&links->data.group);; n++) {
    SNPRINTF(name, "link%d", n);
    if (IDP_GetPropertyFromGroup(links, name) == nullptr) {
      break;
    }
  }
  IDProperty *link = bke::idprop::create_group(name).release();
  IDP_AddToGroup(link, bke::idprop::create("ob", StringRefNull(src->id.name + 2)).release());
  IDP_AddToGroup(link, bke::idprop::create("vert", vert).release());
  if (vcount > 0) {
    IDP_AddToGroup(link, bke::idprop::create("vcount", vcount).release());
  }
  IDP_AddToGroup(link, bke::idprop::create("local", Span<float>(&local.x, 3)).release());
  IDP_AddToGroup(link, bke::idprop::create("xy", Span<float>(xy, 2)).release());
  IDP_AddToGroup(links, link);
}

/**
 * Move the linked reference points to where their model points project now. Links whose point is
 * gone are dropped. \return The number of points that moved, or -1 when nothing is linked.
 */
/* In editcurve_sketch_feature.inc: the sheet face outlines Shift+J brought in. */
static int sketch_face_links_refresh(bContext *C, Object *ob, Sketch *sk, int *r_lost);

static int session_links_refresh(bContext *C, Object *sketch_ob, Sketch *sk, int *r_lost = nullptr)
{
  Main *bmain = CTX_data_main(C);
  const Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  int face_lost = 0, ring_lost = 0, curve_lost = 0;
  const int face_moved = sketch_face_links_refresh(C, sketch_ob, sk, &face_lost);
  /* After the source points moved, the offset rings made from them move by as much. */
  const int ring_moved = sketch_offset_links_refresh(sketch_ob, sk, &ring_lost);
  const int curve_moved = sketch_offset_curve_links_refresh(sketch_ob, sk, &curve_lost);
  /* Each refresher initializes its own counter. A later kind with no links must
   * not erase an earlier lost face/mesh-section reference. */
  if (r_lost != nullptr) {
    *r_lost = face_lost + ring_lost + curve_lost;
  }
  session_face_points_refresh(C, sketch_ob, sk);
  session_offset_fit_refresh(sk);
  const int offsets_moved = std::max(ring_moved, curve_moved);
  IDProperty *links = session_links(sketch_ob, false);
  if (links == nullptr || BLI_listbase_is_empty(&links->data.group)) {
    return (face_moved < 0) ? offsets_moved : std::max(face_moved, std::max(offsets_moved, 0));
  }
  int moved = std::max(std::max(face_moved, 0), std::max(offsets_moved, 0));
  Vector<IDProperty *> stale;
  for (IDProperty &link_ref : links->data.group) {
    IDProperty *link = &link_ref;
    IDProperty *at = IDP_GetPropertyTypeFromGroup(link, "xy", IDP_ARRAY);
    if (at == nullptr || at->len != 2) {
      stale.append(link);
      continue;
    }
    float *last = static_cast<float *>(IDP_array_voidp_get(at));
    int point = -1;
    for (int i = 0; i < sk->entities_num && point < 0; i++) {
      const SketchEntity &e = sk->entities[i];
      if (e.type == SKETCH_ENT_POINT && session_ent_is_ref(e) && session_idx_ok(sk, e.p0) &&
          len_v2v2(sk->points[e.p0].co, last) < 1.0e-5f)
      {
        point = e.p0;
      }
    }
    if (point < 0) {
      stale.append(link);
      continue;
    }
    float world[3], xy[2];
    if (!session_link_world(bmain, depsgraph, link, world) || !session_to_xy(sk, world, xy)) {
      continue;
    }
    if (len_v2v2(xy, sk->points[point].co) > 1.0e-6f) {
      copy_v2_v2(sk->points[point].co, xy);
      moved++;
    }
    copy_v2_v2(last, xy);
  }
  for (IDProperty *link : stale) {
    IDP_FreeFromGroup(links, link);
  }
  return moved;
}

static void session_hash_mix(uint64_t &h, uint64_t v)
{
  h ^= v + 0x9e3779b97f4a7c15ULL + (h << 6) + (h >> 2);
}

static uint64_t session_hash_f(float f)
{
  uint32_t u = 0;
  memcpy(&u, &f, sizeof(u));
  return u;
}

/** Object matrix, mesh vertices, and sheet vertices: what a projection follows while a sketch is open. */
static void session_hash_source(Object *ob, uint64_t &h)
{
  if (ob == nullptr || ob->data == nullptr) {
    session_hash_mix(h, 0xdeadULL);
    return;
  }
  const float4x4 &mat = ob->object_to_world();
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      session_hash_mix(h, session_hash_f(mat[i][j]));
    }
  }
  if (ob->type == OB_MESH) {
    const Span<float3> verts = id_cast<Mesh *>(ob->data)->vert_positions();
    session_hash_mix(h, uint64_t(verts.size()));
    for (const float3 &p : verts) {
      session_hash_mix(h, session_hash_f(p.x));
      session_hash_mix(h, session_hash_f(p.y));
      session_hash_mix(h, session_hash_f(p.z));
    }
  }
  else if (ob->type == OB_CURVES_LEGACY) {
    const Curve *cu = id_cast<Curve *>(ob->data);
    session_hash_mix(h, uint64_t(BLI_listbase_count(&cu->sheet_verts)));
    for (const CurveSheetVertex &v : cu->sheet_verts) {
      session_hash_mix(h, session_hash_f(v.co[0]));
      session_hash_mix(h, session_hash_f(v.co[1]));
      session_hash_mix(h, session_hash_f(v.co[2]));
    }
  }
}

/** Fingerprint of every object a sketch link or face link names. Gone objects hash as missing. */
static uint64_t session_links_stamp(bContext *C, Object *sketch_ob)
{
  uint64_t h = 0x5a17ULL;
  if (sketch_ob == nullptr || sketch_ob->data == nullptr) {
    return h;
  }
  IDProperty *sys = IDP_ID_system_properties_get(static_cast<ID *>(sketch_ob->data));
  if (sys == nullptr) {
    return h;
  }
  Main *bmain = CTX_data_main(C);
  for (const char *group_name : {"sketch_links", "sketch_face_links"}) {
    IDProperty *links = IDP_GetPropertyTypeFromGroup(sys, group_name, IDP_GROUP);
    if (links == nullptr) {
      continue;
    }
    for (IDProperty &link_ref : links->data.group) {
      const IDProperty *ob_name = IDP_GetPropertyTypeFromGroup(&link_ref, "ob", IDP_STRING);
      if (ob_name == nullptr) {
        session_hash_mix(h, 1);
        continue;
      }
      Object *src = reinterpret_cast<Object *>(
          BKE_libblock_find_name(bmain, ID_OB, IDP_string_get(ob_name)));
      session_hash_source(src, h);
    }
  }
  return h;
}

/**
 * While the sketch is open, move existing projection points when their source object or its
 * vertices are still there. A missing edge or vertex keeps the old geometry. Does not retarget.
 */
static void session_links_catchup(bContext *C, SketchSession *session, Sketch *sk)
{
  if (session == nullptr || sk == nullptr || session->ob == nullptr || session->phase != 0) {
    return;
  }
  const double now = BLI_time_now_seconds();
  if (session->link_stamp_valid && (now - session->link_stamp_time) < 0.1) {
    return;
  }
  session->link_stamp_time = now;
  const uint64_t stamp = session_links_stamp(C, session->ob);
  if (session->link_stamp_valid && stamp == session->link_stamp) {
    return;
  }
  session->link_stamp = stamp;
  session->link_stamp_valid = true;
  int lost = 0;
  const int moved = session_links_refresh(C, session->ob, sk, &lost);
  if (moved > 0) {
    session_solve(C, session, sk, false);
    sketch_offset_links_settle(session->ob, sk);
  }
  if (lost > 0) {
    session_note(session, "模型引用丢失或拓扑变了：保留上次的投影，保持原样");
  }
  else if (moved > 0) {
    session_note(session, "模型改过：投影来的点已跟着更新");
  }
}

/** \} */

static int session_point_entity(Sketch *sk, int point)
{
  const int pent = session_add_entity(sk, SKETCH_ENT_POINT, point, -1, -1, 0.0f, 0.0f);
  sk->entities[pent].flag |= SKETCH_ENT_CONSTRUCTION;
  return pent;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Candidates
 * \{ */

static bool session_guide_same(const SketchGuide &a, const SketchGuide &b)
{
  return a.kind == b.kind && a.ent == b.ent && len_v2v2(a.o, b.o) < 1.0e-6f;
}

static bool session_snap_same(const SessionSnapPick &a, const SketchSession *s)
{
  if (a.kind != s->snap_kind || a.ent != s->snap_ent || a.ent_b != s->snap_ent_b ||
      a.axis != s->snap_axis || a.guide_num != s->snap_guide_num)
  {
    return false;
  }
  for (int i = 0; i < a.guide_num; i++) {
    if (!session_guide_same(a.guides[i], s->snap_guides[i])) {
      return false;
    }
  }
  return true;
}

/** Keep `cand` when it ranks better. What snapped on the last move wins ties of distance by a
 * wide margin, so the cursor does not flicker between two snaps that are about as close. */
static void session_snap_consider(SessionSnapPick &best,
                                  SessionSnapPick cand,
                                  const SketchSession *session,
                                  float tol)
{
  float d = cand.d;
  if (d > tol) {
    return;
  }
  if (session_snap_category(cand.kind) & session->snap_off_mask) {
    return;
  }
  if (session_snap_same(cand, session)) {
    d *= 0.5f;
  }
  if (cand.rank > best.rank || (cand.rank == best.rank && d >= best.d)) {
    return;
  }
  cand.d = d;
  best = cand;
}

static SessionSnapPick session_snap_at(int rank, int kind, const float co[2], const float xy[2], int ent = -1, int ent_b = -1)
{
  SessionSnapPick p;
  p.rank = rank;
  p.kind = kind;
  p.ent = ent;
  p.ent_b = ent_b;
  copy_v2_v2(p.co, co);
  p.d = len_v2v2(co, xy);
  return p;
}

/** A curve inference lines and the cursor can land on: a line segment, a circle or arc, or an
 * axis (an infinite line). */
struct SessionSnapCurve {
  int ent = -1;
  int axis = 0;
  bool circle = false;
  float a[2] = {0.0f, 0.0f};
  float b[2] = {0.0f, 0.0f};
  float radius = 0.0f;
};

static void session_snap_curves(const Sketch *sk, Vector<SessionSnapCurve> &r_curves)
{
  r_curves.clear();
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (session_ent_unsnappable(e)) {
      continue;
    }
    SessionSnapCurve c;
    c.ent = i;
    if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1) &&
        len_v2v2(sk->points[e.p0].co, sk->points[e.p1].co) > 1.0e-8f)
    {
      copy_v2_v2(c.a, sk->points[e.p0].co);
      copy_v2_v2(c.b, sk->points[e.p1].co);
      r_curves.append(c);
    }
    else if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0) && e.radius > 1.0e-6f) {
      c.circle = true;
      copy_v2_v2(c.a, sk->points[e.p0].co);
      c.radius = e.radius;
      r_curves.append(c);
    }
  }
  for (int axis = 1; axis <= 2; axis++) {
    SessionSnapCurve c;
    c.axis = axis;
    c.b[0] = axis == 1 ? 1.0f : 0.0f;
    c.b[1] = axis == 2 ? 1.0f : 0.0f;
    r_curves.append(c);
  }
}

/** The point of `c` nearest to `xy`. */
static bool session_curve_nearest(const Sketch *sk, const SessionSnapCurve &c, const float xy[2], float r_co[2])
{
  if (c.circle) {
    float dir[2] = {xy[0] - c.a[0], xy[1] - c.a[1]};
    if (normalize_v2(dir) < 1.0e-8f) {
      return false;
    }
    if (!session_angle_on_arc(sk, sk->entities[c.ent], std::atan2(dir[1], dir[0]))) {
      return false;
    }
    r_co[0] = c.a[0] + dir[0] * c.radius;
    r_co[1] = c.a[1] + dir[1] * c.radius;
    return true;
  }
  const float dx = c.b[0] - c.a[0];
  const float dy = c.b[1] - c.a[1];
  float t = ((xy[0] - c.a[0]) * dx + (xy[1] - c.a[1]) * dy) / (dx * dx + dy * dy);
  if (c.axis == 0) {
    t = std::clamp(t, 0.0f, 1.0f);
  }
  r_co[0] = c.a[0] + dx * t;
  r_co[1] = c.a[1] + dy * t;
  return true;
}

/** Where the infinite line through `o` along `d` crosses `c`. */
static int session_guide_cross_curve(const Sketch *sk,
                                     const float o[2],
                                     const float d[2],
                                     const SessionSnapCurve &c,
                                     float r_pts[2][2])
{
  if (c.circle) {
    const float fx = o[0] - c.a[0];
    const float fy = o[1] - c.a[1];
    const float b = fx * d[0] + fy * d[1];
    const float cc = fx * fx + fy * fy - c.radius * c.radius;
    const float disc = b * b - cc;
    if (disc < 0.0f) {
      return 0;
    }
    const float root = std::sqrt(disc);
    int n = 0;
    for (const float t : {-b - root, -b + root}) {
      const float p[2] = {o[0] + d[0] * t, o[1] + d[1] * t};
      if (session_angle_on_arc(sk, sk->entities[c.ent], std::atan2(p[1] - c.a[1], p[0] - c.a[0]))) {
        copy_v2_v2(r_pts[n++], p);
      }
      if (root < 1.0e-7f) {
        break;
      }
    }
    return n;
  }
  const float e[2] = {c.b[0] - c.a[0], c.b[1] - c.a[1]};
  const float den = d[0] * e[1] - d[1] * e[0];
  if (std::fabs(den) < 1.0e-8f * std::max(len_v2(e), 1.0e-8f)) {
    return 0;
  }
  const float s = ((c.a[0] - o[0]) * d[1] - (c.a[1] - o[1]) * d[0]) / den;
  if (c.axis == 0 && (s < -1.0e-5f || s > 1.0f + 1.0e-5f)) {
    return 0;
  }
  r_pts[0][0] = c.a[0] + e[0] * s;
  r_pts[0][1] = c.a[1] + e[1] * s;
  return 1;
}

static float session_guide_gap(const SketchGuide &g, const float xy[2])
{
  return std::fabs((xy[0] - g.o[0]) * g.d[1] - (xy[1] - g.o[1]) * g.d[0]);
}

static void session_guide_project(const SketchGuide &g, const float xy[2], float r_co[2])
{
  const float t = (xy[0] - g.o[0]) * g.d[0] + (xy[1] - g.o[1]) * g.d[1];
  r_co[0] = g.o[0] + g.d[0] * t;
  r_co[1] = g.o[1] + g.d[1] * t;
}

/** Tools whose next point leaves the anchor in a direction worth inferring. */
static bool session_tool_infers_from_anchor(const SketchSession *session)
{
  if (session_is_rect3(session) || session_is_parallelogram(session) ||
      session_is_rect_center3(session) || session_is_arc_ser(session))
  {
    return session->phase == 1;
  }
  switch (session->tool) {
    case SKETCH_TOOL_LINE:
    case SKETCH_TOOL_BRIDGE:
    case SKETCH_TOOL_CIRCLE:
    case SKETCH_TOOL_POLYGON:
    case SKETCH_TOOL_SPIRAL:
      return true;
    case SKETCH_TOOL_ARC:
      return session->phase == 1;
    case SKETCH_TOOL_ARC3:
      return session->phase == 1;
    case SKETCH_TOOL_CONIC:
      return session->phase == 1;
    case SKETCH_TOOL_SLOT:
    case SKETCH_TOOL_ELLIPSE:
      return session->phase == 1;
    case SKETCH_TOOL_SPLINE:
      return true;
    default:
      return false;
  }
}

/** Tools that turn a guide through the anchor into a constraint on the new line. */
static bool session_tool_draws_line(const SketchSession *session)
{
  return ELEM(session->tool, SKETCH_TOOL_LINE, SKETCH_TOOL_BRIDGE) ||
         (session->tool == SKETCH_TOOL_SLOT && session->phase == 1) ||
         ((session_is_rect3(session) || session_is_parallelogram(session)) && session->phase == 1);
}

/** Inference lines the cursor is near, nearest first. */
static int session_collect_guides(const Sketch *sk,
                                  const SketchSession *session,
                                  const float xy[2],
                                  float tol,
                                  SketchGuide *r_guides,
                                  int max)
{
  Vector<SketchGuide> all;
  const bool drawing = session->phase != 0 && session_idx_ok(sk, session->anchor);
  const float *anchor = drawing ? sk->points[session->anchor].co : nullptr;
  auto add = [&](int kind, int ent, const float o[2], float dx, float dy) {
    for (const SketchGuide &g : all) {
      /* The same line again, e.g. parallel to a line that is already horizontal. */
      if (std::fabs(g.d[0] * dy - g.d[1] * dx) < 1.0e-5f && session_guide_gap(g, o) < 1.0e-6f) {
        return;
      }
    }
    SketchGuide g;
    g.kind = kind;
    g.ent = ent;
    copy_v2_v2(g.o, o);
    g.d[0] = dx;
    g.d[1] = dy;
    all.append(g);
  };
  const bool guides_on = !(session->snap_off_mask & SNAP_CAT_GUIDE);
  if (guides_on && drawing && session_tool_infers_from_anchor(session)) {
    add(SKETCH_GUIDE_H, -1, anchor, 1.0f, 0.0f);
    add(SKETCH_GUIDE_V, -1, anchor, 0.0f, 1.0f);
  }
  /* Angle steps through the anchor. Horizontal and vertical are the guides above. */
  if (!(session->snap_off_mask & SNAP_CAT_ANGLE) && drawing && session_tool_draws_line(session) &&
      len_v2v2(xy, anchor) > tol * 2.0f)
  {
    const int step = session->fine_angle ? std::max(session->angle_step / 3, 1) : session->angle_step;
    for (int deg = step; deg < 180; deg += step) {
      if (deg == 90) {
        continue;
      }
      const float a = DEG2RADF(float(deg));
      add(SKETCH_GUIDE_ANGLE, -1, anchor, std::cos(a), std::sin(a));
    }
  }
  /* Parallel and perpendicular are directions: near the anchor every one of them is close. */
  if (guides_on && drawing && session_tool_draws_line(session) && len_v2v2(xy, anchor) > tol * 2.0f) {
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if (e.type != SKETCH_ENT_LINE || session_ent_unsnappable(e) ||
          !session_idx_ok(sk, e.p0) || !session_idx_ok(sk, e.p1))
      {
        continue;
      }
      float u[2] = {sk->points[e.p1].co[0] - sk->points[e.p0].co[0],
                    sk->points[e.p1].co[1] - sk->points[e.p0].co[1]};
      if (normalize_v2(u) < 1.0e-8f) {
        continue;
      }
      add(SKETCH_GUIDE_PARALLEL, i, anchor, u[0], u[1]);
      add(SKETCH_GUIDE_PERP, i, anchor, -u[1], u[0]);
    }
  }
  for (const SketchGuide &user : session->user_guides) {
    if (len_v2(user.d) < 1.0e-8f) {
      continue;
    }
    add(SKETCH_GUIDE_USER, -1, user.o, user.d[0], user.d[1]);
  }
  for (int i = 0; guides_on && i < session->track_num; i++) {
    const float *t = session->track[i];
    if (drawing && len_v2v2(t, anchor) < 1.0e-6f) {
      continue;
    }
    add(SKETCH_GUIDE_TRACK_H, -1, t, 1.0f, 0.0f);
    add(SKETCH_GUIDE_TRACK_V, -1, t, 0.0f, 1.0f);
  }
  const float reach = tol * 0.5f;
  Vector<std::pair<float, int>> near;
  for (int i = 0; i < all.size(); i++) {
    const float gap = session_guide_gap(all[i], xy);
    if (gap <= reach) {
      near.append({gap, i});
    }
  }
  std::sort(near.begin(), near.end());
  const int n = std::min(int(near.size()), max);
  for (int i = 0; i < n; i++) {
    r_guides[i] = all[near[i].second];
  }
  return n;
}

/** Grid spacing on a 1-2-5 scale, at least 24 pixels wide. */
static float session_grid_step(float px)
{
  const float want = std::max(px * 24.0f, 1.0e-6f);
  const float decade = std::pow(10.0f, std::ceil(std::log10(want)));
  if (decade * 0.2f >= want) {
    return decade * 0.2f;
  }
  if (decade * 0.5f >= want) {
    return decade * 0.5f;
  }
  return decade;
}

static float session_grid_round(float v, float step)
{
  return std::round(v / step) * step;
}

/** How the grid spacing is picked, `Scene.sketch_grid_mode`. */
enum {
  /** 1-2-5 steps at least 24 pixels wide. */
  SKETCH_GRID_AUTO = 0,
  /** The steps of the viewport grid: scene units, grid scale and subdivisions. */
  SKETCH_GRID_SCENE = 1,
  /** `Scene.sketch_grid_size`, whatever the zoom. */
  SKETCH_GRID_FIXED = 2,
};

/** One of the `sketch_grid_*` scene properties `bl_ui` adds, null when the scripts did not run. */
static PropertyRNA *session_grid_prop(Scene *scene, PointerRNA &r_ptr, const char *name)
{
  if (scene == nullptr) {
    return nullptr;
  }
  r_ptr = RNA_id_pointer_create(&scene->id);
  return RNA_struct_find_property(&r_ptr, name);
}

/** Grid snapping as last left in this scene, so it is still on in the next sketch. `fallback`
 * without the property. */
static bool session_grid_saved(const bContext *C, bool fallback)
{
  PointerRNA ptr;
  PropertyRNA *prop = session_grid_prop(CTX_data_scene(C), ptr, "sketch_grid_snap");
  return prop != nullptr ? RNA_property_boolean_get(&ptr, prop) : fallback;
}

static void session_grid_save(const bContext *C, bool on)
{
  PointerRNA ptr;
  if (PropertyRNA *prop = session_grid_prop(CTX_data_scene(C), ptr, "sketch_grid_snap")) {
    RNA_property_boolean_set(&ptr, prop, on);
  }
}

/**
 * The smallest step of the viewport grid at least `want` wide: the lengths of the unit system
 * times the grid scale, or without units the grid scale times powers of the subdivisions.
 * Like the viewport, but every step at every view: the viewport skips the small units in a
 * perspective view, which is too coarse to draw parts in.
 */
static float session_grid_scene_step(const Scene *scene, const View3D *v3d, float want)
{
  const float scale = (v3d != nullptr && v3d->grid > 0.0f) ? v3d->grid : 1.0f;
  float best = 0.0f;
  float largest = 0.0f;
  auto offer = [&](const float s) {
    if (s <= 0.0f) {
      return;
    }
    largest = std::max(largest, s);
    if (s >= want && (best == 0.0f || s < best)) {
      best = s;
    }
  };
  const void *usys;
  int len;
  BKE_unit_system_get(scene->unit.system, B_UNIT_LENGTH, &usys, &len);
  if (usys != nullptr) {
    const float unit = scale / (scene->unit.scale_length > 0.0f ? scene->unit.scale_length : 1.0f);
    for (int i = 0; i < len; i++) {
      offer(float(BKE_unit_scalar_get(usys, i)) * unit);
    }
  }
  else {
    const float sub = std::max(float(v3d != nullptr ? v3d->gridsubdiv : 10), 2.0f);
    for (int k = -8; k <= 8; k++) {
      offer(scale * std::pow(sub, float(k)));
    }
  }
  return best > 0.0f ? best : largest;
}

/** Grid spacing at this zoom, `px` being the sketch length of a pixel at the cursor. */
static float session_grid_spacing(const bContext *C, float px)
{
  Scene *scene = CTX_data_scene(C);
  PointerRNA ptr;
  PropertyRNA *mode = session_grid_prop(scene, ptr, "sketch_grid_mode");
  switch (mode != nullptr ? RNA_property_enum_get(&ptr, mode) : SKETCH_GRID_AUTO) {
    case SKETCH_GRID_SCENE:
      /* 12 pixels, as the grid snap of a transform: the steps are ten times apart. */
      return session_grid_scene_step(scene, CTX_wm_view3d(C), std::max(px * 12.0f, 1.0e-6f));
    case SKETCH_GRID_FIXED:
      if (PropertyRNA *size = RNA_struct_find_property(&ptr, "sketch_grid_size")) {
        const float s = RNA_property_float_get(&ptr, size);
        if (s > 1.0e-6f) {
          return s;
        }
      }
      break;
  }
  return session_grid_step(px);
}

/** The sketch points, curves and the origin. The candidates from before inference lines. */
static void session_snap_sketch(const Sketch *sk,
                                const SketchSession *session,
                                const float xy[2],
                                float tol,
                                SessionSnapPick &best)
{
  const bool drawing = session->phase != 0 && session_idx_ok(sk, session->anchor);
  auto skip_anchor = [&](int p) { return drawing && p == session->anchor; };
  auto offer = [&](int rank, int kind, const float co[2], int ent, int ent_b = -1) {
    session_snap_consider(best, session_snap_at(rank, kind, co, xy, ent, ent_b), session, tol);
  };
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (session_ent_unsnappable(e)) {
      continue;
    }
    if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p0) && session_idx_ok(sk, e.p1)) {
      if (!skip_anchor(e.p0)) {
        offer(SNAP_RANK_END, SKETCH_SNAP_END, sk->points[e.p0].co, i);
      }
      if (!skip_anchor(e.p1)) {
        offer(SNAP_RANK_END, SKETCH_SNAP_END, sk->points[e.p1].co, i);
      }
      const float mid[2] = {0.5f * (sk->points[e.p0].co[0] + sk->points[e.p1].co[0]),
                            0.5f * (sk->points[e.p0].co[1] + sk->points[e.p1].co[1])};
      offer(SNAP_RANK_MID, SKETCH_SNAP_MID, mid, i);
    }
    else if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p0)) {
      if (!skip_anchor(e.p0)) {
        offer(SNAP_RANK_CENTER, SKETCH_SNAP_CENTER, sk->points[e.p0].co, i);
      }
      if (session_idx_ok(sk, e.p1) && !skip_anchor(e.p1)) {
        offer(SNAP_RANK_END, SKETCH_SNAP_END, sk->points[e.p1].co, i);
      }
      if (session_idx_ok(sk, e.p2) && !skip_anchor(e.p2)) {
        offer(SNAP_RANK_END, SKETCH_SNAP_END, sk->points[e.p2].co, i);
      }
      if (session_idx_ok(sk, e.p1) && session_idx_ok(sk, e.p2) && e.radius > 1.0e-6f) {
        const float *c = sk->points[e.p0].co;
        const float a0 = std::atan2(sk->points[e.p1].co[1] - c[1], sk->points[e.p1].co[0] - c[0]);
        const float am = a0 + e.sweep * 0.5f;
        const float mid[2] = {c[0] + std::cos(am) * e.radius, c[1] + std::sin(am) * e.radius};
        offer(SNAP_RANK_MID, SKETCH_SNAP_MID, mid, i);
      }
    }
    else if (ELEM(e.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
      SketchCurve c;
      if (!session_curve(sk, i, c)) {
        continue;
      }
      if (e.type == SKETCH_ENT_ELLIPSE) {
        if (!skip_anchor(e.p0)) {
          offer(SNAP_RANK_CENTER, SKETCH_SNAP_CENTER, sk->points[e.p0].co, i);
        }
        /* The ends of both axes, like the quadrants of a circle, where the arc is drawn. */
        for (int k = 0; k < 4; k++) {
          const double t = double(k) * 1.5707963267948966;
          if (c.on_span(t, 0.0)) {
            offer(SNAP_RANK_CENTER, SKETCH_SNAP_QUAD, session_f2(c.eval(t)), i);
          }
        }
      }
      if (!c.closed()) {
        /* Ends, by the points that hold them, and the middle by length. */
        const int a = (e.type == SKETCH_ENT_SPLINE) ? sk->extra_pts[e.p0] : e.p1;
        const int b = (e.type == SKETCH_ENT_SPLINE) ? sk->extra_pts[e.p0 + e.p1 - 1] :
                      (e.type == SKETCH_ENT_CONIC)  ? e.p1 :
                                                      e.p2;
        const int first = (e.type == SKETCH_ENT_CONIC) ? e.p0 : a;
        for (const int tip : {first, b}) {
          if (session_idx_ok(sk, tip) && !skip_anchor(tip)) {
            offer(SNAP_RANK_END, SKETCH_SNAP_END, sk->points[tip].co, i);
          }
        }
        offer(SNAP_RANK_MID, SKETCH_SNAP_MID, session_f2(c.eval(session_curve_mid_param(c))), i);
      }
      double t = 0.0;
      if (BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, &t) <= double(tol)) {
        offer(SNAP_RANK_ON, SKETCH_SNAP_ON, session_f2(c.eval(t)), i);
      }
    }
    else if (e.type == SKETCH_ENT_POINT && session_idx_ok(sk, e.p0) && !skip_anchor(e.p0)) {
      offer(SNAP_RANK_END, SKETCH_SNAP_END, sk->points[e.p0].co, i);
    }
  }
  const float zero[2] = {0.0f, 0.0f};
  if (!(drawing && len_v2v2(sk->points[session->anchor].co, zero) < 1.0e-6f)) {
    offer(SNAP_RANK_END, SKETCH_SNAP_ORIGIN, zero, -1);
  }
  /* Crossings of every pair of curves near the cursor, whatever kind they are. */
  {
    Vector<SketchCurve> near;
    for (int i = 0; i < sk->entities_num; i++) {
      SketchCurve c;
      if (sk->entities[i].type == SKETCH_ENT_POINT || !session_curve(sk, i, c)) {
        continue;
      }
      if (BKE_sketch_curve_closest(c, double2(xy[0], xy[1]), false, nullptr) <= double(tol) * 2.0) {
        near.append(std::move(c));
      }
    }
    const double exact = std::max(1.0e-6, double(tol) * 1.0e-4);
    Vector<SketchCurveHit> hits;
    for (int a = 0; a < near.size(); a++) {
      for (int b = a + 1; b < near.size(); b++) {
        BKE_sketch_curve_intersect(near[a], near[b], exact, 0, hits);
        for (const SketchCurveHit &h : hits) {
          /* Curves that just meet at an end: that is an end point, not a crossing. */
          bool at_end = false;
          for (const SketchCurve *c : {&near[a], &near[b]}) {
            if (!c->closed()) {
              const double near_end = std::max(exact * 10.0, c->length * 1.0e-4);
              at_end |= math::distance(c->start(), h.co) <= near_end ||
                        math::distance(c->end(), h.co) <= near_end;
            }
          }
          if (!at_end) {
            offer(SNAP_RANK_ISECT, SKETCH_SNAP_ISECT, session_f2(h.co), near[a].entity, near[b].entity);
          }
        }
      }
    }
  }
  if (drawing && session_tool_draws_line(session)) {
    /* The foot of the perpendicular from the anchor onto a curve. */
    const float *anchor = sk->points[session->anchor].co;
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if (!ELEM(e.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
        continue;
      }
      SketchCurve c;
      if (!session_curve(sk, i, c)) {
        continue;
      }
      Vector<double> ts;
      BKE_sketch_curve_normal_points(c, double2(anchor[0], anchor[1]), ts);
      for (const double t : ts) {
        const float2 foot = session_f2(c.eval(t));
        if (len_v2v2(foot, anchor) > 1.0e-5f) {
          offer(SNAP_RANK_PERP, SKETCH_SNAP_PERP, foot, i);
        }
      }
    }
  }
  if (drawing && session_tool_draws_line(session)) {
    /* The foot of the perpendicular from the anchor. The direction alone is a guide. */
    const float *anchor = sk->points[session->anchor].co;
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if (e.type != SKETCH_ENT_LINE || session_ent_unsnappable(e) || !session_idx_ok(sk, e.p0) ||
          !session_idx_ok(sk, e.p1) || e.p0 == session->anchor || e.p1 == session->anchor)
      {
        continue;
      }
      const float *a = sk->points[e.p0].co;
      const float *b = sk->points[e.p1].co;
      const float abx = b[0] - a[0];
      const float aby = b[1] - a[1];
      const float lab2 = abx * abx + aby * aby;
      if (lab2 < 1.0e-12f) {
        continue;
      }
      const float t = ((anchor[0] - a[0]) * abx + (anchor[1] - a[1]) * aby) / lab2;
      const float foot[2] = {a[0] + abx * t, a[1] + aby * t};
      /* Only on the line itself. A foot on its extension would bind the point to the extension;
       * alignment with the end of the line says what was meant there. */
      if (t >= -1.0e-4f && t <= 1.0f + 1.0e-4f && len_v2v2(foot, anchor) > 1.0e-5f) {
        offer(SNAP_RANK_PERP, SKETCH_SNAP_PERP, foot, i);
      }
    }
  }
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_ARC || session_ent_unsnappable(e) || !session_idx_ok(sk, e.p0) ||
        e.radius < 1.0e-6f)
    {
      continue;
    }
    const float *c = sk->points[e.p0].co;
    const float quadrants[4] = {0.0f, 1.5707963f, 3.14159265f, -1.5707963f};
    for (float ang : quadrants) {
      if (!session_angle_on_arc(sk, e, ang)) {
        continue;
      }
      const float p[2] = {c[0] + std::cos(ang) * e.radius, c[1] + std::sin(ang) * e.radius};
      offer(SNAP_RANK_CENTER, SKETCH_SNAP_QUAD, p, i);
    }
  }
  if (drawing && session->tool == SKETCH_TOOL_LINE) {
    const float *anchor = sk->points[session->anchor].co;
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if (e.type != SKETCH_ENT_ARC || session_ent_unsnappable(e) || !session_idx_ok(sk, e.p0) ||
          e.radius < 1.0e-6f || e.p0 == session->anchor)
      {
        continue;
      }
      const float *c = sk->points[e.p0].co;
      const float d = len_v2v2(anchor, c);
      if (d <= e.radius + 1.0e-4f) {
        continue;
      }
      const float base = std::atan2(anchor[1] - c[1], anchor[0] - c[0]);
      const float delta = std::acos(std::clamp(e.radius / d, -1.0f, 1.0f));
      for (int s = -1; s <= 1; s += 2) {
        const float ang = base + float(s) * delta;
        if (!session_angle_on_arc(sk, e, ang)) {
          continue;
        }
        const float p[2] = {c[0] + std::cos(ang) * e.radius, c[1] + std::sin(ang) * e.radius};
        offer(SNAP_RANK_TAN, SKETCH_SNAP_TAN, p, i);
      }
    }
    /* Tangent points on ellipses, conics and splines: where the line from the anchor touches. */
    for (int i = 0; i < sk->entities_num; i++) {
      const SketchEntity &e = sk->entities[i];
      if (!ELEM(e.type, SKETCH_ENT_ELLIPSE, SKETCH_ENT_SPLINE, SKETCH_ENT_CONIC)) {
        continue;
      }
      SketchCurve c;
      if (!session_curve(sk, i, c)) {
        continue;
      }
      Vector<double> ts;
      BKE_sketch_curve_tangent_points(c, double2(anchor[0], anchor[1]), ts);
      for (const double t : ts) {
        offer(SNAP_RANK_TAN, SKETCH_SNAP_TAN, session_f2(c.eval(t)), i);
      }
    }
  }
}

/** Whether `p`, which lies on the line or the circle of `ent`, is on the drawn segment or arc. */
static bool session_on_drawn_span(const Sketch *sk, int ent, const float p[2])
{
  const SketchEntity &e = sk->entities[ent];
  const float *a = sk->points[e.p0].co;
  if (e.type == SKETCH_ENT_LINE) {
    const float *b = sk->points[e.p1].co;
    const float dx = b[0] - a[0];
    const float dy = b[1] - a[1];
    const float t = ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy);
    return t >= -1.0e-4f && t <= 1.0f + 1.0e-4f;
  }
  return session_angle_on_arc(sk, e, std::atan2(p[1] - a[1], p[0] - a[0]));
}

/** Where the infinite line through `o` along `d` meets the whole circle around `c`. */
static int session_line_meets_circle(const float o[2], const float d[2], const float c[2], float radius, float r_pts[2][2])
{
  const float dd = d[0] * d[0] + d[1] * d[1];
  if (dd < 1.0e-16f) {
    return 0;
  }
  const float fx = o[0] - c[0];
  const float fy = o[1] - c[1];
  const float b = (fx * d[0] + fy * d[1]) / dd;
  const float cc = (fx * fx + fy * fy - radius * radius) / dd;
  const float disc = b * b - cc;
  if (disc < 0.0f) {
    return 0;
  }
  const float root = std::sqrt(disc);
  int n = 0;
  for (const float t : {-b - root, -b + root}) {
    r_pts[n][0] = o[0] + d[0] * t;
    r_pts[n][1] = o[1] + d[1] * t;
    n++;
    if (root < 1.0e-7f) {
      break;
    }
  }
  return n;
}

/**
 * Crossings of curves extended past their ends: two lines that would meet, a line that would
 * reach a circle, an arc that would reach a line or another arc. Bound like an intersection,
 * since "on a line" and "on a circle" in the solver are the whole line and the whole circle.
 */
static void session_snap_virtual(const Sketch *sk,
                                 const SketchSession *session,
                                 const float xy[2],
                                 float tol,
                                 SessionSnapPick &best)
{
  if (best.rank < SNAP_RANK_VISECT) {
    return;
  }
  const bool drawing = session->phase != 0 && session_idx_ok(sk, session->anchor);
  Vector<int> curves;
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (session_ent_unsnappable(e) || !session_idx_ok(sk, e.p0)) {
      continue;
    }
    if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p1) &&
        len_v2v2(sk->points[e.p0].co, sk->points[e.p1].co) > 1.0e-6f)
    {
      curves.append(i);
    }
    else if (e.type == SKETCH_ENT_ARC && e.radius > 1.0e-6f) {
      curves.append(i);
    }
  }
  auto offer = [&](const float p[2], int i, int j) {
    if (len_v2v2(p, xy) > tol) {
      return;
    }
    /* On both drawn curves it is a real intersection or a shared end, snapped as such. */
    if (session_on_drawn_span(sk, i, p) && session_on_drawn_span(sk, j, p)) {
      return;
    }
    if (drawing && len_v2v2(p, sk->points[session->anchor].co) < 1.0e-5f) {
      return;
    }
    session_snap_consider(best, session_snap_at(SNAP_RANK_VISECT, SKETCH_SNAP_VISECT, p, xy, i, j), session, tol);
  };
  for (int ii = 0; ii < curves.size(); ii++) {
    const int i = curves[ii];
    const SketchEntity &a = sk->entities[i];
    for (int jj = ii + 1; jj < curves.size(); jj++) {
      const int j = curves[jj];
      const SketchEntity &b = sk->entities[j];
      const bool a_line = a.type == SKETCH_ENT_LINE;
      const bool b_line = b.type == SKETCH_ENT_LINE;
      if (a_line && b_line) {
        const float *a0 = sk->points[a.p0].co;
        const float *b0 = sk->points[b.p0].co;
        const float da[2] = {sk->points[a.p1].co[0] - a0[0], sk->points[a.p1].co[1] - a0[1]};
        const float db[2] = {sk->points[b.p1].co[0] - b0[0], sk->points[b.p1].co[1] - b0[1]};
        /* Nearly parallel lines meet far away, where the crossing jumps with every move. */
        if (std::fabs(da[0] * db[1] - da[1] * db[0]) < 0.02f * len_v2(da) * len_v2(db)) {
          continue;
        }
        float p[2];
        if (session_inf_isect(a0, da, b0, db, p)) {
          offer(p, i, j);
        }
      }
      else if (a_line != b_line) {
        const SketchEntity &ln = a_line ? a : b;
        const SketchEntity &cr = a_line ? b : a;
        const float *o = sk->points[ln.p0].co;
        const float d[2] = {sk->points[ln.p1].co[0] - o[0], sk->points[ln.p1].co[1] - o[1]};
        float pts[2][2];
        const int n = session_line_meets_circle(o, d, sk->points[cr.p0].co, cr.radius, pts);
        for (int k = 0; k < n; k++) {
          offer(pts[k], a_line ? i : j, a_line ? j : i);
        }
      }
      else {
        const float *c0 = sk->points[a.p0].co;
        const float *c1 = sk->points[b.p0].co;
        const float dx = c1[0] - c0[0];
        const float dy = c1[1] - c0[1];
        const float d = std::hypot(dx, dy);
        const float r0 = a.radius;
        const float r1 = b.radius;
        if (d < 1.0e-6f || d > r0 + r1 + 1.0e-5f || d < std::fabs(r0 - r1) - 1.0e-5f) {
          continue;
        }
        const float along = (r0 * r0 - r1 * r1 + d * d) / (2.0f * d);
        const float h = std::sqrt(std::max(r0 * r0 - along * along, 0.0f));
        const float ux = dx / d;
        const float uy = dy / d;
        for (int side = -1; side <= 1; side += 2) {
          const float p[2] = {c0[0] + along * ux - uy * h * float(side),
                              c0[1] + along * uy + ux * h * float(side)};
          offer(p, i, j);
          if (h < 1.0e-5f) {
            break;
          }
        }
      }
    }
  }
  /* A curve extended to an axis. */
  for (const int i : curves) {
    const SketchEntity &e = sk->entities[i];
    for (int axis = 1; axis <= 2; axis++) {
      const float o[2] = {0.0f, 0.0f};
      const float d[2] = {axis == 1 ? 1.0f : 0.0f, axis == 2 ? 1.0f : 0.0f};
      float pts[2][2];
      int n = 0;
      if (e.type == SKETCH_ENT_LINE) {
        const float *a0 = sk->points[e.p0].co;
        const float da[2] = {sk->points[e.p1].co[0] - a0[0], sk->points[e.p1].co[1] - a0[1]};
        if (std::fabs(da[0] * d[1] - da[1] * d[0]) >= 0.02f * len_v2(da) && session_inf_isect(a0, da, o, d, pts[0])) {
          n = 1;
        }
      }
      else {
        n = session_line_meets_circle(o, d, sk->points[e.p0].co, e.radius, pts);
      }
      for (int k = 0; k < n; k++) {
        if (len_v2v2(pts[k], xy) > tol || session_on_drawn_span(sk, i, pts[k]) ||
            (drawing && len_v2v2(pts[k], sk->points[session->anchor].co) < 1.0e-5f))
        {
          continue;
        }
        SessionSnapPick p = session_snap_at(SNAP_RANK_VISECT, SKETCH_SNAP_VISECT, pts[k], xy, i);
        p.axis = axis;
        session_snap_consider(best, p, session, tol);
      }
    }
  }
}

/**
 * The curve whose drawn part the circle around \a c of \a radius crosses nearest to \a xy, within
 * \a tol, and the crossing in \a r_co. For the end of a center arc. -1 when none.
 */
static int session_circle_meets_curve(
    const Sketch *sk, const float c[2], float radius, const float xy[2], float tol, float r_co[2])
{
  int best = -1;
  float best_d = tol;
  auto offer = [&](int ent, const float p[2]) {
    const float d = len_v2v2(p, xy);
    if (d <= best_d && session_on_drawn_span(sk, ent, p)) {
      best_d = d;
      best = ent;
      copy_v2_v2(r_co, p);
    }
  };
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (session_ent_unsnappable(e) || !session_idx_ok(sk, e.p0)) {
      continue;
    }
    if (e.type == SKETCH_ENT_LINE && session_idx_ok(sk, e.p1)) {
      const float *o = sk->points[e.p0].co;
      const float d[2] = {sk->points[e.p1].co[0] - o[0], sk->points[e.p1].co[1] - o[1]};
      float pts[2][2];
      const int n = session_line_meets_circle(o, d, c, radius, pts);
      for (int k = 0; k < n; k++) {
        offer(i, pts[k]);
      }
    }
    else if (e.type == SKETCH_ENT_ARC && e.radius > 1.0e-6f) {
      const float *c1 = sk->points[e.p0].co;
      const float dx = c1[0] - c[0];
      const float dy = c1[1] - c[1];
      const float dist = std::hypot(dx, dy);
      if (dist < 1.0e-6f || dist > radius + e.radius || dist < std::fabs(radius - e.radius)) {
        continue;
      }
      const float along = (radius * radius - e.radius * e.radius + dist * dist) / (2.0f * dist);
      const float h = std::sqrt(std::max(radius * radius - along * along, 0.0f));
      for (int side = -1; side <= 1; side += 2) {
        const float p[2] = {c[0] + (along * dx - h * dy * float(side)) / dist,
                            c[1] + (along * dy + h * dx * float(side)) / dist};
        offer(i, p);
      }
    }
  }
  return best;
}

/** On curves and axes, inference lines, and where those cross. */
static void session_snap_inferred(const Sketch *sk,
                                  const SketchSession *session,
                                  const float xy[2],
                                  float tol,
                                  SessionSnapPick &best)
{
  Vector<SessionSnapCurve> curves;
  session_snap_curves(sk, curves);
  const bool drawing = session->phase != 0 && session_idx_ok(sk, session->anchor);
  SketchGuide guides[6];
  const int guide_num = session_collect_guides(sk, session, xy, tol, guides, 6);
  auto on_pick = [&](const SessionSnapCurve &c, const float co[2], int rank) {
    SessionSnapPick p = session_snap_at(rank, c.axis ? SKETCH_SNAP_AXIS : SKETCH_SNAP_ON, co, xy, c.axis ? -1 : c.ent);
    p.axis = c.axis;
    /* A guide along the very line the cursor is on, e.g. horizontal from the origin along the
     * X axis: both hold, and the line gets both constraints. */
    if (!c.circle) {
      float dir[2] = {c.b[0] - c.a[0], c.b[1] - c.a[1]};
      normalize_v2(dir);
      for (int i = 0; i < guide_num && p.guide_num < 2; i++) {
        const SketchGuide &g = guides[i];
        if (std::fabs(g.d[0] * dir[1] - g.d[1] * dir[0]) < 1.0e-5f &&
            session_guide_gap(g, c.a) < 1.0e-5f)
        {
          p.guides[p.guide_num++] = g;
        }
      }
    }
    return p;
  };
  for (const SessionSnapCurve &c : curves) {
    float co[2];
    /* The new line starts on the lines through the anchor; landing on one again is a mistake
     * more often than not, and a guide does that better. */
    if (drawing && !c.circle && c.ent >= 0 && session_point_lies_on(sk, session->anchor, c.ent)) {
      continue;
    }
    if (session_curve_nearest(sk, c, xy, co)) {
      session_snap_consider(best, on_pick(c, co, c.axis ? SNAP_RANK_AXIS : SNAP_RANK_ON), session, tol);
    }
  }
  /* A sketch curve crossing an axis is an intersection like any other. */
  for (const SessionSnapCurve &c : curves) {
    if (c.axis != 0) {
      continue;
    }
    for (int axis = 1; axis <= 2; axis++) {
      const float o[2] = {0.0f, 0.0f};
      const float d[2] = {axis == 1 ? 1.0f : 0.0f, axis == 2 ? 1.0f : 0.0f};
      float pts[2][2];
      const int n = session_guide_cross_curve(sk, o, d, c, pts);
      for (int k = 0; k < n; k++) {
        SessionSnapPick p = session_snap_at(SNAP_RANK_ISECT, SKETCH_SNAP_ISECT, pts[k], xy, c.ent);
        p.axis = axis;
        session_snap_consider(best, p, session, tol);
      }
    }
  }
  for (int i = 0; i < guide_num; i++) {
    const SketchGuide &g = guides[i];
    float co[2];
    session_guide_project(g, xy, co);
    SessionSnapPick p = session_snap_at(SNAP_RANK_GUIDE, SKETCH_SNAP_GUIDE, co, xy);
    p.guide_num = 1;
    p.guides[0] = g;
    session_snap_consider(best, p, session, tol);
    for (const SessionSnapCurve &c : curves) {
      /* A guide through the anchor crossing the curve the anchor is on gives the anchor back. */
      float pts[2][2];
      const int n = session_guide_cross_curve(sk, g.o, g.d, c, pts);
      for (int k = 0; k < n; k++) {
        if (drawing && len_v2v2(pts[k], sk->points[session->anchor].co) < 1.0e-5f) {
          continue;
        }
        SessionSnapPick q = on_pick(c, pts[k], SNAP_RANK_GUIDE_CROSS);
        if (q.guide_num < 2) {
          q.guides[q.guide_num++] = g;
        }
        session_snap_consider(best, q, session, tol);
      }
    }
    for (int j = i + 1; j < guide_num; j++) {
      const SketchGuide &h = guides[j];
      if (std::fabs(g.d[0] * h.d[1] - g.d[1] * h.d[0]) < 0.05f) {
        continue;
      }
      float pt[2];
      if (session_inf_isect(g.o, g.d, h.o, h.d, pt)) {
        SessionSnapPick q = session_snap_at(SNAP_RANK_GUIDE_CROSS, SKETCH_SNAP_GUIDE, pt, xy);
        q.guide_num = 2;
        q.guides[0] = g;
        q.guides[1] = h;
        session_snap_consider(best, q, session, tol);
      }
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Outside geometry
 * \{ */

/** The center of area of a closed world polyline, on its own plane. */
static bool session_poly_centroid(Span<float3> pts, float3 &r_center, float &r_area)
{
  if (pts.size() < 3) {
    return false;
  }
  float3 normal(0.0f);
  for (int i = 0; i < pts.size(); i++) {
    normal += math::cross(pts[i], pts[(i + 1) % pts.size()]);
  }
  const float len = math::length(normal);
  if (len < 1.0e-12f) {
    return false;
  }
  normal /= len;
  float3 sum(0.0f);
  float area = 0.0f;
  for (int i = 1; i + 1 < pts.size(); i++) {
    const float a = math::dot(math::cross(pts[i] - pts[0], pts[i + 1] - pts[0]), normal) * 0.5f;
    sum += (pts[0] + pts[i] + pts[i + 1]) * (a / 3.0f);
    area += a;
  }
  if (std::fabs(area) < 1.0e-12f) {
    return false;
  }
  r_center = sum / area;
  r_area = std::fabs(area);
  return true;
}

static void session_loop_points(const SheetOutlineLoop &loop, Vector<float3> &r_pts)
{
  r_pts.clear();
  for (const SheetOutlinePiece &piece : loop.pieces) {
    /* A piece ends where the next one starts, except a whole circle. */
    const int n = int(piece.pts.size());
    const int last = (piece.kind == SheetOutlinePiece::CIRCLE) ? n : n - 1;
    for (int i = 0; i < std::max(last, 1); i++) {
      r_pts.append(piece.pts[i]);
    }
  }
}

/** Gather exact outline pieces of faces that share an edge with the hit face. */
static void session_sheet_adjacent_outlines(Object *sheet,
                                            const int face_id,
                                            Vector<SheetOutlineLoop> &r_loops)
{
  r_loops.clear();
  const Curve *cu = id_cast<const Curve *>(sheet->data);
  Vector<int> adjacent_ids;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id || edge.partner_edge_id == 0) {
      continue;
    }
    for (const CurveSheetEdge &partner : cu->sheet_edges) {
      if (partner.edge_id != edge.partner_edge_id || partner.face_id == face_id ||
          std::find(adjacent_ids.begin(), adjacent_ids.end(), partner.face_id) != adjacent_ids.end())
      {
        continue;
      }
      adjacent_ids.append(partner.face_id);
      break;
    }
  }
  for (const int adjacent_id : adjacent_ids) {
    Vector<SheetOutlineLoop> loops;
    if (!ed_sheet_face_outline(sheet, adjacent_id, loops)) {
      continue;
    }
    for (SheetOutlineLoop &loop : loops) {
      r_loops.append(std::move(loop));
    }
  }
}

/** Vertices, edge midpoints, centers, the face center and edges of the sheet face under the
 * cursor. These are the exact trimmed boundary, not the display triangles. */
static void session_snap_sheet(bContext *C,
                               SketchSession *session,
                               const Sketch *sk,
                               const float mval[2],
                               float px_to_sk,
                               float tol,
                               SessionSnapPick &best)
{
  ARegion *region = session->region;
  float orig[3], dir[3];
  ED_view3d_win_to_ray(region, mval, orig, dir);
  Object *sheet = nullptr;
  int face_id = 0;
  float best_t = 1.0e30f;
  CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
    SheetFaceHit hit;
    if (ob != session->ob && ob->type == OB_SURF && ed_sheet_ray_face(ob, orig, dir, &hit) &&
        hit.t < best_t)
    {
      best_t = hit.t;
      sheet = ob;
      face_id = hit.face_id;
    }
  }
  CTX_DATA_END;
  if (sheet == nullptr) {
    return;
  }
  if (session->ext_cache_ob != sheet || session->ext_cache_face != face_id) {
    session->ext_cache.clear();
    session->ext_adj_cache.clear();
    session->ext_cache_ob = sheet;
    session->ext_cache_face = face_id;
    if (!ed_sheet_face_outline(sheet, face_id, session->ext_cache)) {
      session->ext_cache.clear();
    }
    session_sheet_adjacent_outlines(sheet, face_id, session->ext_adj_cache);
  }
  auto screen_gap = [&](const float3 &w, float *r_px) {
    float s[2];
    if (ED_view3d_project_float_global(region, w, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
      return false;
    }
    *r_px = len_v2v2(s, mval);
    return true;
  };
  auto offer = [&](int rank, int kind, const float3 &w, int loop, int piece) {
    float px = 0.0f;
    if (!screen_gap(w, &px) || px > SKETCH_SNAP_PX) {
      return;
    }
    SessionSnapPick p;
    p.rank = rank;
    p.kind = kind;
    p.d = px * px_to_sk;
    if (!session_to_xy(sk, w, p.co)) {
      return;
    }
    copy_v3_v3(p.ext, w);
    p.ext_loop = loop;
    p.ext_ob = sheet;
    p.ext_piece = piece;
    /* The loop and piece say which outside point this is, so it holds against its neighbors. */
    p.ent = -100 - loop * 1000 - piece;
    p.ent_b = kind;
    session_snap_consider(best, p, session, tol);
  };
  const Span<SheetOutlineLoop> loops = session->ext_cache;
  for (int li = 0; li < loops.size(); li++) {
    const SheetOutlineLoop &loop = loops[li];
    for (int pi = 0; pi < loop.pieces.size(); pi++) {
      const SheetOutlinePiece &piece = loop.pieces[pi];
      if (piece.pts.is_empty()) {
        continue;
      }
      if (piece.kind != SheetOutlinePiece::CIRCLE) {
        offer(SNAP_RANK_ISECT, SKETCH_SNAP_EXT_VERT, piece.pts.first(), li, pi);
      }
      if (piece.kind == SheetOutlinePiece::ARC || piece.kind == SheetOutlinePiece::CIRCLE) {
        offer(SNAP_RANK_CENTER, SKETCH_SNAP_EXT_CENTER, piece.center, li, pi);
      }
      if (piece.kind == SheetOutlinePiece::LINE) {
        offer(SNAP_RANK_MID, SKETCH_SNAP_EXT_MID, (piece.pts.first() + piece.pts.last()) * 0.5f, li, pi);
      }
      else if (piece.kind != SheetOutlinePiece::CIRCLE && piece.pts.size() >= 3) {
        offer(SNAP_RANK_MID, SKETCH_SNAP_EXT_MID, piece.pts[piece.pts.size() / 2], li, pi);
      }
      /* On the edge: the nearest point of its samples on screen. */
      const int n = int(piece.pts.size());
      const int segs = (piece.kind == SheetOutlinePiece::CIRCLE) ? n : n - 1;
      float best_px = SKETCH_SNAP_PX;
      float3 best_w(0.0f);
      bool found = false;
      for (int k = 0; k < segs; k++) {
        const float3 &w0 = piece.pts[k];
        const float3 &w1 = piece.pts[(k + 1) % n];
        float s0[2], s1[2];
        if (ED_view3d_project_float_global(region, w0, s0, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK ||
            ED_view3d_project_float_global(region, w1, s1, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK)
        {
          continue;
        }
        const float dx = s1[0] - s0[0];
        const float dy = s1[1] - s0[1];
        const float l2 = dx * dx + dy * dy;
        const float t = (l2 > 1.0e-8f) ?
                            std::clamp(((mval[0] - s0[0]) * dx + (mval[1] - s0[1]) * dy) / l2, 0.0f, 1.0f) :
                            0.0f;
        const float q[2] = {s0[0] + dx * t, s0[1] + dy * t};
        const float px = len_v2v2(q, mval);
        if (px < best_px) {
          best_px = px;
          best_w = math::interpolate(w0, w1, t);
          found = true;
        }
      }
      if (found) {
        offer(SNAP_RANK_EXT_EDGE, SKETCH_SNAP_EXT_EDGE, best_w, li, pi);
      }
    }
  }
  /* The hit face controls the ray intersection. Its neighbors contribute topology snaps, while
   * ordinary on-edge snapping stays limited to the hit face. */
  const Span<SheetOutlineLoop> adjacent = session->ext_adj_cache;
  const int adjacent_loop_base = int(loops.size());
  for (int li = 0; li < adjacent.size(); li++) {
    const SheetOutlineLoop &loop = adjacent[li];
    for (int pi = 0; pi < loop.pieces.size(); pi++) {
      const SheetOutlinePiece &piece = loop.pieces[pi];
      if (piece.pts.is_empty()) {
        continue;
      }
      const int report_loop = adjacent_loop_base + li;
      if (piece.kind != SheetOutlinePiece::CIRCLE) {
        offer(SNAP_RANK_ISECT, SKETCH_SNAP_EXT_VERT, piece.pts.first(), report_loop, pi);
      }
      if (piece.kind == SheetOutlinePiece::ARC || piece.kind == SheetOutlinePiece::CIRCLE) {
        offer(SNAP_RANK_CENTER, SKETCH_SNAP_EXT_CENTER, piece.center, report_loop, pi);
      }
      if (piece.kind == SheetOutlinePiece::LINE) {
        offer(SNAP_RANK_MID,
              SKETCH_SNAP_EXT_MID,
              (piece.pts.first() + piece.pts.last()) * 0.5f,
              report_loop,
              pi);
      }
      else if (piece.kind != SheetOutlinePiece::CIRCLE && piece.pts.size() >= 3) {
        offer(SNAP_RANK_MID,
              SKETCH_SNAP_EXT_MID,
              piece.pts[piece.pts.size() / 2],
              report_loop,
              pi);
      }
    }
  }
  /* The face center: the outer loop less the holes. */
  float3 sum(0.0f);
  float area = 0.0f;
  int outer = -1;
  Vector<float3> pts;
  for (int li = 0; li < loops.size(); li++) {
    session_loop_points(loops[li], pts);
    float3 c;
    float a = 0.0f;
    if (!session_poly_centroid(pts, c, a)) {
      continue;
    }
    if (!loops[li].hole && outer < 0) {
      outer = li;
    }
    const float sign = loops[li].hole ? -1.0f : 1.0f;
    sum += c * (a * sign);
    area += a * sign;
  }
  if (outer >= 0 && area > 1.0e-12f) {
    offer(SNAP_RANK_PERP, SKETCH_SNAP_EXT_FACE, sum / area, outer, -1);
  }
}

/** Vertices, edge midpoints, face centers and edges of meshes, through the snapping of
 * transform. A sheet hit there is its display mesh, which #session_snap_sheet does exactly. */
static void session_snap_mesh(bContext *C,
                              SketchSession *session,
                              const Sketch *sk,
                              const float mval[2],
                              float px_to_sk,
                              float tol,
                              SessionSnapPick &best)
{
  using namespace ed::transform;
  View3D *v3d = CTX_wm_view3d(C);
  if (v3d == nullptr) {
    return;
  }
  if (session->snap_context == nullptr) {
    session->snap_context = snap_object_context_create();
  }
  SnapObjectContext *sctx = static_cast<SnapObjectContext *>(session->snap_context);
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  SnapObjectParams params{};
  params.snap_target_select = SCE_SNAP_TARGET_NOT_ACTIVE;
  params.edit_mode_type = SNAP_GEOM_FINAL;
  params.occlusion_test = SNAP_OCCLUSION_AS_SEEM;
  float dist_px = SKETCH_SNAP_PX;
  float loc[3], no[3], obmat[4][4], face_nor[3];
  int index = -1;
  const Object *hit_ob = nullptr;
  const eSnapMode mode = snap_object_project_view3d_ex(
      sctx,
      depsgraph,
      session->region,
      v3d,
      eSnapMode(SCE_SNAP_TO_VERTEX | SCE_SNAP_TO_EDGE_MIDPOINT | SCE_SNAP_TO_FACE_MIDPOINT |
                SCE_SNAP_TO_EDGE),
      &params,
      nullptr,
      mval,
      nullptr,
      &dist_px,
      loc,
      no,
      &index,
      &hit_ob,
      obmat,
      face_nor);
  if (mode == SCE_SNAP_TO_NONE || hit_ob == nullptr || hit_ob->type != OB_MESH) {
    return;
  }
  int kind = SKETCH_SNAP_EXT_EDGE;
  int rank = SNAP_RANK_EXT_EDGE;
  if (mode & (SCE_SNAP_TO_POINT | SCE_SNAP_TO_EDGE_ENDPOINT)) {
    kind = SKETCH_SNAP_EXT_VERT;
    rank = SNAP_RANK_ISECT;
  }
  else if (mode & SCE_SNAP_TO_EDGE_MIDPOINT) {
    kind = SKETCH_SNAP_EXT_MID;
    rank = SNAP_RANK_MID;
  }
  else if (mode & SCE_SNAP_TO_FACE_MIDPOINT) {
    kind = SKETCH_SNAP_EXT_FACE;
    rank = SNAP_RANK_PERP;
  }
  float s[2];
  if (ED_view3d_project_float_global(session->region, loc, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
    return;
  }
  SessionSnapPick p;
  p.rank = rank;
  p.kind = kind;
  p.d = len_v2v2(s, mval) * px_to_sk;
  if (!session_to_xy(sk, loc, p.co)) {
    return;
  }
  copy_v3_v3(p.ext, loc);
  p.ent = -2;
  p.ent_b = index;
  p.ext_ob = hit_ob;
  /* The index numbers the vertices of the evaluated mesh: the original ones only without
   * modifiers. With modifiers the link keeps the evaluated vertex and the vertex count. */
  p.ext_vert = (kind == SKETCH_SNAP_EXT_VERT) ? index : -1;
  if (p.ext_vert >= 0) {
    const Mesh *eval_mesh = session_eval_mesh(depsgraph, hit_ob, nullptr);
    p.ext_vcount = (eval_mesh != nullptr) ? eval_mesh->verts_num : 0;
    if (!BLI_listbase_is_empty(&hit_ob->modifiers) && eval_mesh == nullptr) {
      p.ext_vert = -1;
    }
  }
  session_snap_consider(best, p, session, tol);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Snap the cursor
 * \{ */

/**
 * Move `xy` to the best snap near it and note it on the session. `tol` is the sketch length of
 * #SKETCH_SNAP_PX pixels at the cursor.
 */
/* Round 4, C4, in editcurve_sketch_c_snap.inc. */
static void session_c_snap(
    const bContext *C, const Sketch *sk, SketchSession *session, const float xy[2], float tol, SessionSnapPick &best);
static bool session_c_snap_bind(Sketch *sk, const SketchSession *session, int point);
static void session_c_snap_placed(SketchSession *session);

static void session_apply_snap(
    bContext *C, const Sketch *sk, SketchSession *session, const float mval[2], float xy[2], float tol)
{
  const float px_to_sk = tol / SKETCH_SNAP_PX;
  session->grid_step = session_grid_spacing(C, px_to_sk);
  /* The snap menu can turn it on and off while the sketch is open. */
  session->grid_on = session_grid_saved(C, session->grid_on);
  session->snap_off_mask = 0;
  if (wmWindowManager *wm = CTX_wm_manager(C)) {
    if (IDProperty *props = IDP_GetProperties(&wm->id)) {
      if (const IDProperty *off = IDP_GetPropertyFromGroup(props, "sketch_snap_off")) {
        session->snap_off_mask = (off->type == IDP_INT) ? IDP_int_get(off) : 0;
      }
    }
  }
  if (!session_snap_enabled(session)) {
    session_snap_clear(session);
    return;
  }
  SessionSnapPick best;
  session_snap_sketch(sk, session, xy, tol, best);
  session_snap_virtual(sk, session, xy, tol, best);
  if (best.rank > SNAP_RANK_ISECT) {
    session_snap_sheet(C, session, sk, mval, px_to_sk, tol, best);
    session_snap_mesh(C, session, sk, mval, px_to_sk, tol, best);
  }
  session_snap_inferred(sk, session, xy, tol, best);
  session_c_snap(C, sk, session, xy, tol, best);
  if (session->grid_on) {
    const float step = session->grid_step;
    if (best.kind == SKETCH_SNAP_GUIDE && best.guide_num == 1) {
      /* Slide along the guide to the grid. */
      const SketchGuide &g = best.guides[0];
      if (ELEM(g.kind, SKETCH_GUIDE_H, SKETCH_GUIDE_TRACK_H)) {
        best.co[0] = session_grid_round(best.co[0], step);
      }
      else if (ELEM(g.kind, SKETCH_GUIDE_V, SKETCH_GUIDE_TRACK_V)) {
        best.co[1] = session_grid_round(best.co[1], step);
      }
      else {
        const float t = (best.co[0] - g.o[0]) * g.d[0] + (best.co[1] - g.o[1]) * g.d[1];
        const float tq = session_grid_round(t, step);
        best.co[0] = g.o[0] + g.d[0] * tq;
        best.co[1] = g.o[1] + g.d[1] * tq;
      }
    }
    else if (best.kind == SKETCH_SNAP_AXIS && ELEM(best.axis, 1, 2)) {
      /* The axes run through grid nodes: slide along the axis to the nearest one, else the
       * axis, ranked above the grid, keeps every point on it off the grid. */
      const int i = (best.axis == 1) ? 0 : 1;
      best.co[i] = session_grid_round(best.co[i], step);
    }
    else if (best.kind == SKETCH_SNAP_NONE) {
      const float node[2] = {session_grid_round(xy[0], step), session_grid_round(xy[1], step)};
      /* The node is at most half a step away, and a step the zoom makes coarse can be far: a
       * coarse grid does not pull the point off the cursor by more than the snap radius. */
      if (len_v2v2(node, xy) <= tol) {
        best = session_snap_at(SNAP_RANK_GRID, SKETCH_SNAP_GRID, node, xy);
      }
    }
  }
  session->snap_kind = best.kind;
  session->snap_ent = best.ent;
  session->snap_ent_b = best.ent_b;
  session->snap_axis = best.axis;
  session->snap_guide_num = best.guide_num;
  for (int i = 0; i < best.guide_num; i++) {
    session->snap_guides[i] = best.guides[i];
  }
  session->ext_outline.clear();
  if (best.kind == SKETCH_SNAP_NONE) {
    return;
  }
  copy_v2_v2(xy, best.co);
  if (session_snap_is_ext(best.kind)) {
    copy_v3_v3(session->ext_world, best.ext);
    session->ext_ob = best.ext_ob;
    session->ext_vert = best.ext_vert;
    session->ext_vcount = best.ext_vcount;
    const Span<SheetOutlineLoop> loops = session->ext_cache;
    const Span<SheetOutlineLoop> adjacent = session->ext_adj_cache;
    const SheetOutlineLoop *loop = nullptr;
    if (best.ext_loop >= 0 && best.ext_loop < loops.size()) {
      loop = &loops[best.ext_loop];
    }
    else if (best.ext_loop >= loops.size() && best.ext_loop - loops.size() < adjacent.size()) {
      loop = &adjacent[best.ext_loop - loops.size()];
    }
    if (loop != nullptr) {
      if (best.ext_piece >= 0 && best.ext_piece < loop->pieces.size()) {
        const SheetOutlinePiece &piece = loop->pieces[best.ext_piece];
        session->ext_outline.extend(piece.pts);
        if (piece.kind == SheetOutlinePiece::CIRCLE && !piece.pts.is_empty()) {
          session->ext_outline.append(piece.pts.first());
        }
      }
      else {
        session_loop_points(*loop, session->ext_outline);
        if (!session->ext_outline.is_empty()) {
          session->ext_outline.append(session->ext_outline.first());
        }
      }
    }
  }
  if (session_snap_is_point(best.kind)) {
    session_track_push(session, best.co);
  }
}

/** Bind a newly placed `point` to what the cursor snapped to. Merged points need nothing. */
static void session_bind_snap(Sketch *sk, SketchSession *session, int point)
{
  if (session_c_snap_bind(sk, session, point)) {
    return;
  }
  const int kind = session->snap_kind;
  const int ent = session->snap_ent;
  const bool ent_ok = ent >= 0 && ent < sk->entities_num;
  auto on_body = [&](int curve) {
    const int pent = session_point_entity(sk, point);
    session_add_constraint(
        sk, SKETCH_CONS_COINCIDENT, pent, curve, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
    return pent;
  };
  auto on_point = [&](int ref) {
    const int pent = session_point_entity(sk, point);
    session_add_constraint(
        sk, SKETCH_CONS_COINCIDENT, pent, ref, SKETCH_SUB_P0, SKETCH_SUB_P0, 0.0f, nullptr);
  };
  if (kind == SKETCH_SNAP_MID && ent_ok) {
    if (sk->entities[ent].type == SKETCH_ENT_LINE) {
      const int pent = session_point_entity(sk, point);
      session_add_constraint(sk, SKETCH_CONS_MIDPOINT, pent, ent, SKETCH_SUB_P0, 0, 0.0f, nullptr);
    }
    else if (session_point_lies_on(sk, point, ent)) {
      on_body(ent);
    }
  }
  else if (ELEM(kind, SKETCH_SNAP_ISECT, SKETCH_SNAP_VISECT, SKETCH_SNAP_PERP, SKETCH_SNAP_ON) && ent_ok &&
           session_point_lies_on(sk, point, ent))
  {
    const int pent = on_body(ent);
    const int ent_b = session->snap_ent_b;
    if (ELEM(kind, SKETCH_SNAP_ISECT, SKETCH_SNAP_VISECT) && ent_b >= 0 && ent_b < sk->entities_num &&
        session_point_lies_on(sk, point, ent_b))
    {
      session_add_constraint(
          sk, SKETCH_CONS_COINCIDENT, pent, ent_b, SKETCH_SUB_P0, SKETCH_SUB_BODY, 0.0f, nullptr);
    }
    else if (session->snap_axis != 0) {
      session_add_constraint(sk,
                             SKETCH_CONS_COINCIDENT,
                             pent,
                             session_ref_axis(sk, session->snap_axis),
                             SKETCH_SUB_P0,
                             SKETCH_SUB_BODY,
                             0.0f,
                             nullptr);
    }
  }
  else if (kind == SKETCH_SNAP_END && ent_ok) {
    /* A new point merges with the endpoint instead. An existing point dragged here is tied to it. */
    int tip = -1;
    float best = 1.0e30f;
    const SketchEntity &e = sk->entities[ent];
    auto consider = [&](int p) {
      if (!session_idx_ok(sk, p) || p == point) {
        return;
      }
      const float d = len_v2v2(sk->points[p].co, sk->points[point].co);
      if (d < best) {
        best = d;
        tip = p;
      }
    };
    if (e.type == SKETCH_ENT_SPLINE && sk->extra_pts != nullptr && e.p0 >= 0 && e.p1 >= 2) {
      consider(sk->extra_pts[e.p0]);
      const int last = e.p0 + e.p1 - 1;
      if (last >= 0 && last < sk->extra_pts_num) {
        consider(sk->extra_pts[last]);
      }
    }
    else if (ELEM(e.type, SKETCH_ENT_LINE, SKETCH_ENT_ARC)) {
      for (const int p : {e.p0, e.p1, e.p2}) {
        consider(p);
      }
    }
    if (tip >= 0) {
      on_point(session_point_entity(sk, tip));
    }
  }
  else if (kind == SKETCH_SNAP_ORIGIN) {
    const float zero[2] = {0.0f, 0.0f};
    on_point(session_ref_point(sk, zero));
  }
  else if (kind == SKETCH_SNAP_AXIS && session->snap_axis != 0) {
    on_body(session_ref_axis(sk, session->snap_axis));
  }
  else if (session_snap_is_ext(kind)) {
    const float co[2] = {sk->points[point].co[0], sk->points[point].co[1]};
    on_point(session_ref_point(sk, co));
    session_link_add(session->ob, session->ext_ob, session->ext_vert, session->ext_vcount, session->ext_world, co);
  }
}

/**
 * A point placed on a tracking line stays level with (horizontal) or above (vertical) the point
 * the line runs through: what the snap showed becomes part of the design.
 */
static void session_bind_tracking(Sketch *sk, const SketchSession *session, int point)
{
  for (int i = 0; i < session->snap_guide_num; i++) {
    const SketchGuide &g = session->snap_guides[i];
    if (!ELEM(g.kind, SKETCH_GUIDE_TRACK_H, SKETCH_GUIDE_TRACK_V)) {
      continue;
    }
    const bool h = g.kind == SKETCH_GUIDE_TRACK_H;
    const float *p = sk->points[point].co;
    const float off = h ? p[1] - g.o[1] : p[0] - g.o[0];
    const float span = std::max({std::fabs(p[0]), std::fabs(p[1]), 1.0f});
    if (std::fabs(off) > 1.0e-5f * span) {
      continue;
    }
    int tracked = -1;
    for (int k = 0; k < sk->points_num && tracked < 0; k++) {
      if (k != point && !(sk->points[k].flag & SKETCH_POINT_REF) && len_v2v2(sk->points[k].co, g.o) < 1.0e-6f * span) {
        tracked = k;
      }
    }
    if (tracked < 0) {
      continue;
    }
    const int a = session_point_entity(sk, tracked);
    const int b = session_point_entity(sk, point);
    session_add_constraint(sk, h ? SKETCH_CONS_HORIZONTAL : SKETCH_CONS_VERTICAL, a, b, 0, 0, 0.0f, nullptr);
  }
}

static int session_place_snapped(Sketch *sk,
                                 SketchSession *session,
                                 const float xy[2],
                                 float tol,
                                 bool fix_if_first,
                                 float z,
                                 bool as_3d)
{
  /* With snapping off a click lands where it is, even next to another point. */
  const float merge = session_snap_enabled(session) && !(session->snap_off_mask & SNAP_CAT_END) ? tol : 0.0f;
  const int before = sk->points_num;
  const int id = session_place_point(sk, xy, merge, fix_if_first, z, as_3d);
  if (id == before) {
    session_bind_snap(sk, session, id);
    if (merge > 0.0f) {
      session_bind_tracking(sk, session, id);
    }
  }
  session_c_snap_placed(session);
  return id;
}

static void session_delete_constraint(Sketch *sk, int index);

/**
 * Of the relations added from \a first on (horizontal, vertical, parallel, perpendicular, two
 * points level), drop each that adds nothing: the rank of the constraints does not grow with it,
 * the others already hold it. Inferred, not typed, so nothing is lost.
 */
static void session_drop_redundant_inferred(Sketch *sk, int first)
{
  for (int i = sk->constraints_num - 1; i >= first && i >= 0; i--) {
    SketchConstraint &c = sk->constraints[i];
    if (!ELEM(c.type, SKETCH_CONS_HORIZONTAL, SKETCH_CONS_VERTICAL, SKETCH_CONS_PARALLEL, SKETCH_CONS_PERPENDICULAR) ||
        (c.flag & SKETCH_CONS_REFERENCE))
    {
      continue;
    }
    SketchSolveResult with = {};
    SketchSolveResult without = {};
    const char *err = nullptr;
    BKE_sketch_solve(sk, &with, &err);
    sk->constraints[i].flag |= SKETCH_CONS_REFERENCE;
    BKE_sketch_solve(sk, &without, &err);
    sk->constraints[i].flag &= ~SKETCH_CONS_REFERENCE;
    if (with.equations > 0 && with.rank == without.rank) {
      session_delete_constraint(sk, i);
    }
  }
}

/** Constrain a line just drawn from the anchor the way the guides through the anchor placed it. */
static void session_apply_guide_constraints(Sketch *sk, const SketchSession *session, int line)
{
  if (line < 0 || line >= sk->entities_num || sk->entities[line].type != SKETCH_ENT_LINE) {
    return;
  }
  for (int i = 0; i < session->snap_guide_num; i++) {
    const SketchGuide &g = session->snap_guides[i];
    switch (g.kind) {
      case SKETCH_GUIDE_H:
        session_add_constraint(sk, SKETCH_CONS_HORIZONTAL, line, -1, 0, 0, 0.0f, nullptr);
        break;
      case SKETCH_GUIDE_V:
        session_add_constraint(sk, SKETCH_CONS_VERTICAL, line, -1, 0, 0, 0.0f, nullptr);
        break;
      case SKETCH_GUIDE_PARALLEL:
        if (g.ent >= 0 && g.ent < sk->entities_num && g.ent != line) {
          session_add_constraint(sk, SKETCH_CONS_PARALLEL, line, g.ent, 0, 0, 0.0f, nullptr);
        }
        break;
      case SKETCH_GUIDE_PERP:
        if (g.ent >= 0 && g.ent < sk->entities_num && g.ent != line) {
          session_add_constraint(sk, SKETCH_CONS_PERPENDICULAR, line, g.ent, 0, 0, 0.0f, nullptr);
        }
        break;
      default:
        break;
    }
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Feedback
 * \{ */

static const char *session_snap_kind_name(const SketchSession *session)
{
  switch (session->snap_kind) {
    case SKETCH_SNAP_END:
      return "端点";
    case SKETCH_SNAP_MID:
      return "中点";
    case SKETCH_SNAP_CENTER:
      return "圆心";
    case SKETCH_SNAP_ISECT:
      return session->snap_axis == 1 ? "和 X 轴的交点" :
             session->snap_axis == 2 ? "和 Y 轴的交点" :
                                       "交点";
    case SKETCH_SNAP_VISECT:
      return session->snap_axis == 1 ? "延长线和 X 轴的交点" :
             session->snap_axis == 2 ? "延长线和 Y 轴的交点" :
                                       "延长线交点";
    case SKETCH_SNAP_PERP:
      return "垂足";
    case SKETCH_SNAP_QUAD:
      return "象限点";
    case SKETCH_SNAP_TAN:
      return "切点";
    case SKETCH_SNAP_ON:
      return "线上";
    case SKETCH_SNAP_ORIGIN:
      return "原点";
    case SKETCH_SNAP_AXIS:
      return session->snap_axis == 1 ? "X 轴上" : "Y 轴上";
    case SKETCH_SNAP_GRID:
      return "网格";
    case SKETCH_SNAP_EXT_VERT:
      return "模型顶点";
    case SKETCH_SNAP_EXT_MID:
      return "模型边中点";
    case SKETCH_SNAP_EXT_CENTER:
      return "模型圆心";
    case SKETCH_SNAP_EXT_FACE:
      return "面中心";
    case SKETCH_SNAP_EXT_EDGE:
      return "模型边上";
    case SKETCH_SNAP_CV:
      return "控制点";
    case SKETCH_SNAP_KNOT:
      return "节点";
    case SKETCH_SNAP_ALONG:
      return session->along_mode == 1 ? "沿线百分比" : "沿线距离";
    case SKETCH_SNAP_BETWEEN:
      return "两点之间";
    default:
      return "";
  }
}

static const char *session_guide_name(const SketchGuide &g)
{
  switch (g.kind) {
    case SKETCH_GUIDE_H:
      return "水平";
    case SKETCH_GUIDE_V:
      return "竖直";
    case SKETCH_GUIDE_PARALLEL:
      return "平行";
    case SKETCH_GUIDE_PERP:
      return "垂直";
    case SKETCH_GUIDE_TRACK_H:
      return "水平对齐";
    case SKETCH_GUIDE_TRACK_V:
      return "竖直对齐";
    case SKETCH_GUIDE_ANGLE:
      return "角度分档";
    case SKETCH_GUIDE_USER:
      return "构造线";
    default:
      return "";
  }
}

/** "端点", "水平 · 线上", ... Empty without a snap. */
static void session_snap_text(const SketchSession *session, char *buf, size_t len)
{
  buf[0] = '\0';
  if (session->snap_kind == SKETCH_SNAP_NONE) {
    return;
  }
  std::string text;
  for (int i = 0; i < session->snap_guide_num; i++) {
    if (!text.empty()) {
      text += " · ";
    }
    text += session_guide_name(session->snap_guides[i]);
  }
  const char *kind = session_snap_kind_name(session);
  if (kind[0] != '\0') {
    if (!text.empty()) {
      text += " · ";
    }
    text += kind;
  }
  BLI_strncpy(buf, text.c_str(), len);
}

static void session_dashed(uint pos, const float a[3], const float b[3], float px)
{
  const float len = len_v3v3(a, b);
  const int dashes = std::clamp(int(len / std::max(px * 10.0f, 1.0e-6f)), 1, 400);
  immBegin(GPU_PRIM_LINES, dashes * 2);
  for (int s = 0; s < dashes; s++) {
    float p0[3], p1[3];
    interp_v3_v3v3(p0, a, b, float(s) / float(dashes));
    interp_v3_v3v3(p1, a, b, (float(s) + 0.55f) / float(dashes));
    immVertex3fv(pos, p0);
    immVertex3fv(pos, p1);
  }
  immEnd();
}

/** Pixel size and screen axes at `world`, in world units. */
static float session_view_px(const RegionView3D *rv3d, const float world[3], float right[3], float up[3])
{
  const float px = (rv3d != nullptr) ? ED_view3d_pixel_size(rv3d, world) : 0.005f;
  if (rv3d != nullptr) {
    copy_v3_v3(right, rv3d->viewinv[0]);
    copy_v3_v3(up, rv3d->viewinv[1]);
  }
  else {
    right[0] = 1.0f;
    right[1] = right[2] = 0.0f;
    up[1] = 1.0f;
    up[0] = up[2] = 0.0f;
  }
  normalize_v3(right);
  normalize_v3(up);
  return px;
}

/** The axes, the origin, the grid and reference points, drawn under the sketch. */
static void session_draw_snap_under(const SketchSession *session, const Sketch *sk, const RegionView3D *rv3d, uint pos)
{
  float origin_w[3], right[3], up[3];
  session_local_to_world(sk, 0.0f, 0.0f, 0.0f, origin_w);
  float px = session_view_px(rv3d, origin_w, right, up);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_line_width(1.0f);
  if (session->grid_on && session->grid_step > 0.0f) {
    /* Around the cursor, so the lines stay near the part of the plane being drawn on. A fixed
     * spacing finer than a few pixels draws every tenth line, it still snaps to all. */
    float step = session->grid_step;
    for (int k = 0; k < 12 && step < px * 6.0f; k++) {
      step *= 10.0f;
    }
    /* Faint while snapping is off or held off: the grid is only shown then, it places nothing. */
    const float fade = session_snap_enabled(session) ? 1.0f : 0.35f;
    const int half = 30;
    const int ix = int(std::lround(session->hover[0] / step));
    const int iy = int(std::lround(session->hover[1] / step));
    /* Every tenth line is brighter, like the grid of the viewport. */
    Vector<float3> lines[2];
    for (int k = -half; k <= half; k++) {
      float3 a, b;
      session_local_to_world(sk, (ix + k) * step, (iy - half) * step, 0.0f, a);
      session_local_to_world(sk, (ix + k) * step, (iy + half) * step, 0.0f, b);
      lines[(ix + k) % 10 == 0].extend({a, b});
      session_local_to_world(sk, (ix - half) * step, (iy + k) * step, 0.0f, a);
      session_local_to_world(sk, (ix + half) * step, (iy + k) * step, 0.0f, b);
      lines[(iy + k) % 10 == 0].extend({a, b});
    }
    for (int major = 0; major < 2; major++) {
      if (lines[major].is_empty()) {
        continue;
      }
      immUniformColor4f(0.6f, 0.6f, 0.65f, (major ? 0.32f : 0.13f) * fade);
      immBegin(GPU_PRIM_LINES, uint(lines[major].size()));
      for (const float3 &p : lines[major]) {
        immVertex3fv(pos, p);
      }
      immEnd();
    }
  }
  /* The axes run off the screen; the length only has to be larger than the view. */
  const float reach = px * 4000.0f;
  float axis_col[3];
  for (int axis = 0; axis < 2; axis++) {
    ui::theme::get_color_3fv(axis == 0 ? TH_AXIS_X : TH_AXIS_Y, axis_col);
    immUniformColor4f(axis_col[0], axis_col[1], axis_col[2], 0.55f);
    float a[3], b[3];
    session_local_to_world(sk, axis == 0 ? -reach : 0.0f, axis == 1 ? -reach : 0.0f, 0.0f, a);
    session_local_to_world(sk, axis == 0 ? reach : 0.0f, axis == 1 ? reach : 0.0f, 0.0f, b);
    immBegin(GPU_PRIM_LINES, 2);
    immVertex3fv(pos, a);
    immVertex3fv(pos, b);
    immEnd();
  }
  immUniformColor4f(1.0f, 1.0f, 1.0f, 0.8f);
  immBegin(GPU_PRIM_LINE_LOOP, 16);
  for (int s = 0; s < 16; s++) {
    const float ang = float(s) / 16.0f * 6.2831853f;
    float q[3];
    madd_v3_v3v3fl(q, origin_w, right, std::cos(ang) * px * 4.0f);
    madd_v3_v3fl(q, up, std::sin(ang) * px * 4.0f);
    immVertex3fv(pos, q);
  }
  immEnd();
  /* Points projected from outside: small violet diamonds. */
  immUniformColor4f(0.75f, 0.45f, 1.0f, 1.0f);
  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.type != SKETCH_ENT_POINT || !session_ent_is_ref(e) || !session_idx_ok(sk, e.p0) ||
        len_v2(sk->points[e.p0].co) < 1.0e-6f)
    {
      continue;
    }
    float w[3];
    session_point_world(sk, e.p0, w);
    px = session_view_px(rv3d, w, right, up) * 4.0f;
    float q[4][3];
    madd_v3_v3v3fl(q[0], w, right, px);
    madd_v3_v3v3fl(q[1], w, up, px);
    madd_v3_v3v3fl(q[2], w, right, -px);
    madd_v3_v3v3fl(q[3], w, up, -px);
    immBegin(GPU_PRIM_LINE_LOOP, 4);
    for (int k = 0; k < 4; k++) {
      immVertex3fv(pos, q[k]);
    }
    immEnd();
  }
  /* Temporary construction lines: infinite, not part of the sketch. */
  if (!session->user_guides.is_empty() || session->phase == SKETCH_PHASE_GUIDE) {
    const float guide_reach = std::max(px, 1.0e-4f) * 4000.0f;
    immUniformColor4f(0.95f, 0.78f, 0.25f, 0.85f);
    auto draw_guide = [&](const float o[2], const float d[2]) {
      if (len_v2(d) < 1.0e-8f) {
        return;
      }
      float a[3], b[3];
      session_local_to_world(sk, o[0] - d[0] * guide_reach, o[1] - d[1] * guide_reach, 0.0f, a);
      session_local_to_world(sk, o[0] + d[0] * guide_reach, o[1] + d[1] * guide_reach, 0.0f, b);
      session_dashed(pos, a, b, std::max(px, 1.0e-4f));
    };
    for (const SketchGuide &g : session->user_guides) {
      draw_guide(g.o, g.d);
    }
    if (session->phase == SKETCH_PHASE_GUIDE && session->hover_ok) {
      float d[2] = {session->hover[0] - session->guide_o[0], session->hover[1] - session->guide_o[1]};
      if (normalize_v2(d) > 1.0e-8f) {
        draw_guide(session->guide_o, d);
      }
    }
  }
  GPU_blend(GPU_BLEND_NONE);
  GPU_line_width(2.0f);
}

/** Guides, the outside geometry and the mark of the snap, drawn over the sketch. */
static void session_draw_snap_over(const SketchSession *session, const Sketch *sk, const RegionView3D *rv3d, uint pos)
{
  if (!session->hover_ok || session->snap_kind == SKETCH_SNAP_NONE) {
    return;
  }
  const float z = session->use_3d ? session->hover_z : 0.0f;
  float w[3], right[3], up[3];
  session_local_to_world(sk, session->hover[0], session->hover[1], z, w);
  const float px = session_view_px(rv3d, w, right, up);
  GPU_blend(GPU_BLEND_ALPHA);
  GPU_line_width(1.0f);
  for (int i = 0; i < session->snap_guide_num; i++) {
    const SketchGuide &g = session->snap_guides[i];
    float o[3];
    session_local_to_world(sk, g.o[0], g.o[1], z, o);
    float past[3];
    sub_v3_v3v3(past, w, o);
    if (normalize_v3(past) < 1.0e-8f) {
      continue;
    }
    madd_v3_v3v3fl(past, w, past, px * 40.0f);
    if (ELEM(g.kind, SKETCH_GUIDE_TRACK_H, SKETCH_GUIDE_TRACK_V)) {
      immUniformColor4f(0.55f, 0.95f, 0.6f, 0.85f);
    }
    else if (ELEM(g.kind, SKETCH_GUIDE_PARALLEL, SKETCH_GUIDE_PERP)) {
      immUniformColor4f(1.0f, 0.62f, 0.25f, 0.9f);
    }
    else {
      immUniformColor4f(0.35f, 0.85f, 1.0f, 0.9f);
    }
    session_dashed(pos, o, past, px);
    if (ELEM(g.kind, SKETCH_GUIDE_PARALLEL, SKETCH_GUIDE_PERP) && g.ent >= 0 && g.ent < sk->entities_num) {
      /* The line it is parallel or perpendicular to. */
      const SketchEntity &ref = sk->entities[g.ent];
      float a[3], b[3];
      if (session_point_world(sk, ref.p0, a) && session_point_world(sk, ref.p1, b)) {
        GPU_line_width(4.0f);
        immUniformColor4f(1.0f, 0.62f, 0.25f, 0.6f);
        immBegin(GPU_PRIM_LINES, 2);
        immVertex3fv(pos, a);
        immVertex3fv(pos, b);
        immEnd();
        GPU_line_width(1.0f);
      }
    }
  }
  if (session->snap_kind == SKETCH_SNAP_VISECT) {
    /* The extensions, dashed from the nearer end of each curve to the crossing. */
    immUniformColor4f(1.0f, 0.95f, 0.2f, 0.8f);
    for (const int ent : {session->snap_ent, session->snap_ent_b}) {
      if (ent < 0 || ent >= sk->entities_num || session_on_drawn_span(sk, ent, session->hover)) {
        continue;
      }
      const SketchEntity &e = sk->entities[ent];
      if (e.type == SKETCH_ENT_LINE) {
        const int near = len_v2v2(sk->points[e.p0].co, session->hover) <
                                 len_v2v2(sk->points[e.p1].co, session->hover) ?
                             e.p0 :
                             e.p1;
        float a[3];
        session_point_world(sk, near, a);
        session_dashed(pos, a, w, px);
      }
      else if (e.type == SKETCH_ENT_ARC && session_idx_ok(sk, e.p1) && session_idx_ok(sk, e.p2)) {
        /* Along the circle from the nearer end of the arc, every other step drawn. */
        const float *c = sk->points[e.p0].co;
        const float ah = std::atan2(session->hover[1] - c[1], session->hover[0] - c[0]);
        float best_gap = 1.0e30f;
        float a_end = 0.0f;
        for (const int tip : {e.p1, e.p2}) {
          const float at = std::atan2(sk->points[tip].co[1] - c[1], sk->points[tip].co[0] - c[0]);
          const float gap = std::fabs(session_wrap_tau(ah - at + 3.14159265f) - 3.14159265f);
          if (gap < best_gap) {
            best_gap = gap;
            a_end = at;
          }
        }
        const float span = session_wrap_tau(ah - a_end + 3.14159265f) - 3.14159265f;
        const int steps = std::clamp(int(std::fabs(span) * e.radius / std::max(px * 6.0f, 1.0e-6f)), 2, 200);
        immBegin(GPU_PRIM_LINES, uint(steps / 2) * 2);
        for (int s = 0; s + 1 < steps; s += 2) {
          for (int k = 0; k < 2; k++) {
            const float ang = a_end + span * float(s + k) / float(steps - 1);
            float q[3];
            session_local_to_world(sk, c[0] + std::cos(ang) * e.radius, c[1] + std::sin(ang) * e.radius, z, q);
            immVertex3fv(pos, q);
          }
        }
        immEnd();
      }
    }
  }
  if (session_snap_is_ext(session->snap_kind)) {
    immUniformColor4f(0.75f, 0.45f, 1.0f, 0.95f);
    if (session->ext_outline.size() >= 2) {
      GPU_line_width(3.0f);
      immBegin(GPU_PRIM_LINE_STRIP, uint(session->ext_outline.size()));
      for (const float3 &p : session->ext_outline) {
        immVertex3fv(pos, p);
      }
      immEnd();
      GPU_line_width(1.0f);
    }
    /* From the point on the model to where it lands on the sketch plane. */
    if (len_v3v3(session->ext_world, w) > px * 2.0f) {
      session_dashed(pos, session->ext_world, w, px);
    }
  }
  GPU_line_width(2.0f);
  const float r = px * 10.0f;
  immUniformColor4f(1.0f, 0.95f, 0.2f, 1.0f);
  const int kind = session->snap_kind;
  if (ELEM(kind, SKETCH_SNAP_CENTER, SKETCH_SNAP_EXT_CENTER, SKETCH_SNAP_ORIGIN)) {
    immBegin(GPU_PRIM_LINE_LOOP, 16);
    for (int s = 0; s < 16; s++) {
      const float ang = float(s) / 16.0f * 6.2831853f;
      float q[3];
      madd_v3_v3v3fl(q, w, right, std::cos(ang) * r);
      madd_v3_v3fl(q, up, std::sin(ang) * r);
      immVertex3fv(pos, q);
    }
    immEnd();
  }
  else if (ELEM(kind, SKETCH_SNAP_MID, SKETCH_SNAP_EXT_MID)) {
    float q0[3], q1[3], q2[3];
    madd_v3_v3v3fl(q0, w, up, r);
    madd_v3_v3v3fl(q1, w, right, -r * 0.9f);
    madd_v3_v3fl(q1, up, -r * 0.6f);
    madd_v3_v3v3fl(q2, w, right, r * 0.9f);
    madd_v3_v3fl(q2, up, -r * 0.6f);
    immBegin(GPU_PRIM_LINE_LOOP, 3);
    immVertex3fv(pos, q0);
    immVertex3fv(pos, q1);
    immVertex3fv(pos, q2);
    immEnd();
  }
  else if (ELEM(kind, SKETCH_SNAP_END, SKETCH_SNAP_EXT_VERT, SKETCH_SNAP_EXT_FACE, SKETCH_SNAP_GRID)) {
    const float s = (kind == SKETCH_SNAP_GRID) ? r * 0.5f : r * 0.75f;
    float q[4][3];
    for (int k = 0; k < 4; k++) {
      madd_v3_v3v3fl(q[k], w, right, (k == 0 || k == 3) ? -s : s);
      madd_v3_v3fl(q[k], up, (k < 2) ? -s : s);
    }
    immBegin(GPU_PRIM_LINE_LOOP, 4);
    for (int k = 0; k < 4; k++) {
      immVertex3fv(pos, q[k]);
    }
    immEnd();
  }
  else if (kind == SKETCH_SNAP_PERP) {
    float qx[3], qy[3], corner[3], cx[3], cy[3];
    madd_v3_v3v3fl(qx, w, right, r);
    madd_v3_v3v3fl(qy, w, up, r);
    madd_v3_v3v3fl(cx, w, right, r * 0.45f);
    madd_v3_v3v3fl(cy, w, up, r * 0.45f);
    madd_v3_v3v3fl(corner, cx, up, r * 0.45f);
    immBegin(GPU_PRIM_LINES, 8);
    immVertex3fv(pos, w);
    immVertex3fv(pos, qx);
    immVertex3fv(pos, w);
    immVertex3fv(pos, qy);
    immVertex3fv(pos, cx);
    immVertex3fv(pos, corner);
    immVertex3fv(pos, cy);
    immVertex3fv(pos, corner);
    immEnd();
  }
  else if (ELEM(kind, SKETCH_SNAP_ON, SKETCH_SNAP_AXIS, SKETCH_SNAP_EXT_EDGE)) {
    /* An hourglass: on a curve. */
    float q[4][3];
    for (int k = 0; k < 4; k++) {
      madd_v3_v3v3fl(q[k], w, right, (k == 0 || k == 3) ? -r * 0.6f : r * 0.6f);
      madd_v3_v3fl(q[k], up, (k < 2) ? r * 0.6f : -r * 0.6f);
    }
    immBegin(GPU_PRIM_LINE_LOOP, 4);
    immVertex3fv(pos, q[0]);
    immVertex3fv(pos, q[1]);
    immVertex3fv(pos, q[3]);
    immVertex3fv(pos, q[2]);
    immEnd();
  }
  else if (kind != SKETCH_SNAP_GUIDE) {
    float q0[3], q1[3];
    immBegin(GPU_PRIM_LINES, 4);
    madd_v3_v3v3fl(q0, w, right, r);
    madd_v3_v3fl(q0, up, r);
    madd_v3_v3v3fl(q1, w, right, -r);
    madd_v3_v3fl(q1, up, -r);
    immVertex3fv(pos, q0);
    immVertex3fv(pos, q1);
    madd_v3_v3v3fl(q0, w, right, r);
    madd_v3_v3fl(q0, up, -r);
    madd_v3_v3v3fl(q1, w, right, -r);
    madd_v3_v3fl(q1, up, r);
    immVertex3fv(pos, q0);
    immVertex3fv(pos, q1);
    immEnd();
  }
  /* Tracked points the guides can align with. */
  immUniformColor4f(0.55f, 0.95f, 0.6f, 0.9f);
  GPU_line_width(1.0f);
  for (int i = 0; i < session->track_num; i++) {
    float t[3];
    session_local_to_world(sk, session->track[i][0], session->track[i][1], z, t);
    const float tp = session_view_px(rv3d, t, right, up) * 3.0f;
    float a[3], b[3];
    immBegin(GPU_PRIM_LINES, 4);
    madd_v3_v3v3fl(a, t, right, -tp);
    madd_v3_v3v3fl(b, t, right, tp);
    immVertex3fv(pos, a);
    immVertex3fv(pos, b);
    madd_v3_v3v3fl(a, t, up, -tp);
    madd_v3_v3v3fl(b, t, up, tp);
    immVertex3fv(pos, a);
    immVertex3fv(pos, b);
    immEnd();
  }
  GPU_blend(GPU_BLEND_NONE);
  GPU_line_width(2.0f);
}

/** The snap label and a live readout of what is being drawn, next to the cursor. */
static void session_draw_snap_text(const bContext *C, ARegion *region, const SketchSession *session, const Sketch *sk)
{
  if (!session->hover_ok) {
    return;
  }
  const float z = session->use_3d ? session->hover_z : 0.0f;
  float w[3], s[2];
  session_local_to_world(sk, session->hover[0], session->hover[1], z, w);
  if (ED_view3d_project_float_global(region, w, s, V3D_PROJ_TEST_NOP) != V3D_PROJ_RET_OK) {
    return;
  }
  char label[128];
  session_snap_text(session, label, sizeof(label));
  if (!session_snap_enabled(session)) {
    STRNCPY(label, session->snap_held_off ? "捕捉暂停（Ctrl）" : "捕捉关（Shift+Tab）");
  }
  std::string readout;
  const Scene *scene = CTX_data_scene(C);
  auto length = [&](float v) {
    char buf[64];
    BKE_unit_value_as_string_scaled({buf, sizeof(buf)}, double(v), 4, B_UNIT_LENGTH, scene->unit, false, true);
    return std::string(buf);
  };
  const bool drawing = session->phase != 0 && session->phase != SKETCH_PHASE_BOX &&
                       session_idx_ok(sk, session->anchor);
  if (session->edit_cons >= 0) {
    /* The open value box on the dimension shows what is typed. */
  }
  else if (hasNumInput(&session->num) && scene != nullptr) {
    char typed[NUM_STR_REP_LEN * 3];
    outputNumInput(const_cast<NumInput *>(&session->num), typed, scene->unit);
    readout = typed;
  }
  else if (drawing && scene != nullptr) {
    const float *a = sk->points[session->anchor].co;
    const float dx = session->hover[0] - a[0];
    const float dy = session->hover[1] - a[1];
    const float len = std::hypot(dx, dy);
    const bool circle_through = session->tool == SKETCH_TOOL_CIRCLE && session->shape != SKETCH_SHAPE_DEFAULT;
    if (ELEM(session->tool, SKETCH_TOOL_LINE, SKETCH_TOOL_BRIDGE) ||
        (session->tool == SKETCH_TOOL_ARC3 && session->phase == 1) ||
        ((session_is_rect3(session) || session_is_parallelogram(session) ||
          session_is_rect_center3(session) || session_is_arc_ser(session)) &&
         session->phase == 1))
    {
      char ang[32];
      SNPRINTF(ang, "  %.1f°", RAD2DEGF(std::atan2(dy, dx)));
      readout = length(len) + ang;
    }
    else if (session_is_rect_center3(session) && session_idx_ok(sk, session->second)) {
      const float *mpt = sk->points[session->second].co;
      float u[2] = {mpt[0] - a[0], mpt[1] - a[1]};
      const float half_w = normalize_v2(u);
      const float h = (session->hover[0] - a[0]) * -u[1] + (session->hover[1] - a[1]) * u[0];
      readout = length(2.0f * half_w) + " × " + length(2.0f * std::fabs(h));
    }
    else if (session_is_rect3(session) && session_idx_ok(sk, session->second)) {
      const float *b = sk->points[session->second].co;
      float u[2] = {b[0] - a[0], b[1] - a[1]};
      const float width = normalize_v2(u);
      const float h = (session->hover[0] - b[0]) * -u[1] + (session->hover[1] - b[1]) * u[0];
      readout = length(width) + " × " + length(std::fabs(h));
    }
    else if (circle_through && session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) {
      readout = "⌀ " + length(len);
    }
    else if (circle_through) {
      if (session->phase >= 2 && session_idx_ok(sk, session->second)) {
        float center[2];
        float radius = 0.0f;
        if (session_circle_through(a, sk->points[session->second].co, session->hover, center, &radius)) {
          readout = "R " + length(radius);
        }
      }
    }
    else if (ELEM(session->tool, SKETCH_TOOL_CIRCLE, SKETCH_TOOL_POLYGON, SKETCH_TOOL_SPIRAL) ||
             (session->tool == SKETCH_TOOL_ARC && session->phase == 1))
    {
      readout = "R " + length(len);
    }
    else if ((session->tool == SKETCH_TOOL_RECT && !session_is_parallelogram(session)) ||
             session->tool == SKETCH_TOOL_ELLIPSE)
    {
      const float k = (session->tool == SKETCH_TOOL_RECT && session->shape == SKETCH_SHAPE_CENTER_OR_2POINT) ? 2.0f : 1.0f;
      readout = length(std::fabs(dx) * k) + " × " + length(std::fabs(dy) * k);
    }
  }
  if (label[0] == '\0' && readout.empty()) {
    return;
  }
  const int font = BLF_default();
  BLF_size(font, 13.0f * UI_SCALE_FAC);
  BLF_enable(font, BLF_SHADOW);
  const float shadow[4] = {0.0f, 0.0f, 0.0f, 0.85f};
  BLF_shadow(font, FontShadowType::Outline, shadow);
  BLF_shadow_offset(font, 0, 0);
  const float x = s[0] + 16.0f * UI_SCALE_FAC;
  float y = s[1] + 10.0f * UI_SCALE_FAC;
  if (label[0] != '\0') {
    BLF_color4f(font, 1.0f, 0.95f, 0.45f, 1.0f);
    BLF_position(font, x, y, 0.0f);
    BLF_draw(font, label, strlen(label));
    y -= 17.0f * UI_SCALE_FAC;
  }
  if (!readout.empty()) {
    BLF_color4f(font, 0.9f, 0.9f, 0.9f, 1.0f);
    BLF_position(font, x, y, 0.0f);
    BLF_draw(font, readout.c_str(), readout.size());
  }
  BLF_disable(font, BLF_SHADOW);
}

/** \} */
