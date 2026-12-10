/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, 41.3 to 41.6: curves drawn on and taken from the model.
 *
 * - Drawing on a face: with
 *   the freehand tool set to draw on faces, a stroke that starts on a sheet, a mesh or a surface
 *   follows it, and becomes a control-point curve of 3D points.
 * - Contours: sections of the object under the cursor by planes parallel
 *   to the sketch plane, a typed distance apart, each at its height.
 * - Silhouette: the outline of the object as seen along the sketch
 *   normal, on the sketch plane.
 * - Isocurves: a 3D curve across the surface under the cursor,
 *   along U or V.
 *
 * Contours, silhouettes and isocurves are taken once: they do not follow the model. Included in
 * editcurve_sketch_round4b.inc.
 */

/* In editcurve_sketch_feature.inc and editcurve_sketch_mesh_section.inc, after this. */
static int sketch_add_face_outline(
    Sketch *sk, const float to_sketch[4][4], Span<SheetOutlineLoop> loops, bool holes, bool fit);
static bool sketch_mesh_section(const Depsgraph *depsgraph,
                                const Object *ob,
                                const float sketch_to_world[4][4],
                                Vector<SheetOutlineLoop> &r_loops,
                                Vector<int> &r_identity);

/** What a ray from the view meets first. */
struct SessionSurfaceHit {
  Object *ob = nullptr;
  float co[3] = {0.0f, 0.0f, 0.0f};
  float t = 1.0e30f;
};

/** The mesh an object is drawn with: a sheet's display mesh, a mesh's evaluated one. */
static const Mesh *session_object_mesh(const Depsgraph *depsgraph, Object *ob, float4x4 &r_world)
{
  r_world = ob->object_to_world();
  const Object *eval = (depsgraph != nullptr) ? DEG_get_evaluated(depsgraph, ob) : nullptr;
  const Mesh *mesh = nullptr;
  if (eval != nullptr) {
    mesh = (ob->type == OB_SURF) ? BKE_object_get_evaluated_mesh_no_subsurf_unchecked(eval) :
                                   BKE_object_get_evaluated_mesh(eval);
    r_world = eval->object_to_world();
  }
  if (mesh == nullptr && ob->type == OB_MESH) {
    mesh = id_cast<const Mesh *>(ob->data);
  }
  return mesh;
}

/** The first sheet face or mesh triangle the world ray meets, leaving out the sketch itself. */
static bool session_ray_surface(bContext *C, const Object *sketch_ob, const float orig[3], const float dir[3], SessionSurfaceHit &r_hit)
{
  r_hit = SessionSurfaceHit();
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  CTX_DATA_BEGIN (C, Object *, ob, visible_objects) {
    if (ob == sketch_ob || ob->data == nullptr || !ELEM(ob->type, OB_SURF, OB_MESH)) {
      continue;
    }
    if (ob->type == OB_SURF && ed_sheet_is_body(ob)) {
      SheetFaceHit hit;
      if (ed_sheet_ray_face(ob, orig, dir, &hit) && hit.t > 0.0f && hit.t < r_hit.t) {
        r_hit.t = hit.t;
        r_hit.ob = ob;
        copy_v3_v3(r_hit.co, hit.co);
      }
      continue;
    }
    float4x4 world;
    const Mesh *mesh = session_object_mesh(depsgraph, ob, world);
    if (mesh == nullptr) {
      continue;
    }
    const Span<float3> verts = mesh->vert_positions();
    const Span<int> corners = mesh->corner_verts();
    for (const int3 &tri : mesh->corner_tris()) {
      const float3 w0 = math::transform_point(world, verts[corners[tri[0]]]);
      const float3 w1 = math::transform_point(world, verts[corners[tri[1]]]);
      const float3 w2 = math::transform_point(world, verts[corners[tri[2]]]);
      float lambda = 0.0f;
      if (isect_ray_tri_v3(orig, dir, w0, w1, w2, &lambda, nullptr) && lambda > 0.0f && lambda < r_hit.t) {
        r_hit.t = lambda;
        r_hit.ob = ob;
        madd_v3_v3v3fl(r_hit.co, orig, dir, lambda);
      }
    }
  }
  CTX_DATA_END;
  return r_hit.ob != nullptr;
}

/** The ray through region pixel \a mval and what it meets. */
static bool session_pixel_surface(bContext *C, const SketchSession *session, const int mval[2], SessionSurfaceHit &r_hit)
{
  if (session->region == nullptr || mval[0] < 0) {
    return false;
  }
  float ray_s[3], ray_d[3];
  const float m[2] = {float(mval[0]), float(mval[1])};
  session_view_ray(session->region, m, ray_s, ray_d);
  return session_ray_surface(C, session->ob, ray_s, ray_d, r_hit);
}

/** World point \a world in sketch coordinates, its height above the plane in z. */
static float3 session_world_to_local(const Object *sketch_ob, const Sketch *sk, const float world[3])
{
  float placed[4][4], inv[4][4];
  session_sketch_world_matrix(sketch_ob, sk, placed);
  if (!invert_m4_m4(inv, placed)) {
    return float3(0.0f);
  }
  float q[3];
  copy_v3_v3(q, world);
  mul_m4_v3(inv, q);
  return float3(q);
}

/**
 * Fit a cubic with the fewest control points (4 to \a n_max) that keeps \a pts within \a tol, by
 * chord length, in 3D: xy and height on the same basis. \return The worst gap, negative when none
 * could be fitted.
 */
static double session_fit_3d(Span<double3> pts, const bool closed, const int n_max, const double tol, Vector<double3> &r_ctrl)
{
  const int m = int(pts.size());
  Vector<double> ts(m, 0.0);
  double run = 0.0;
  for (int i = 1; i < m; i++) {
    run += math::distance(pts[i - 1], pts[i]);
    ts[i] = run;
  }
  if (closed) {
    run += math::distance(pts.last(), pts.first());
  }
  if (!(run > 0.0)) {
    return -1.0;
  }
  for (double &t : ts) {
    t /= run;
  }
  Vector<double2> xy, zz;
  for (const double3 &p : pts) {
    xy.append(double2(p.x, p.y));
    zz.append(double2(p.z, 0.0));
  }
  double best = -1.0;
  for (int n = closed ? 5 : 4; n <= std::min(n_max, m); n++) {
    Vector<double2> cxy, cz;
    if (!session_fit_spline(xy, ts, n, closed, cxy) || !session_fit_spline(zz, ts, n, closed, cz)) {
      continue;
    }
    const SketchCurve fxy = session_even_cubic(cxy, closed);
    const SketchCurve fz = session_even_cubic(cz, closed);
    double worst = 0.0;
    for (int i = 0; i < m; i++) {
      const double2 a = fxy.eval(ts[i]);
      const double z = fz.eval(ts[i]).x;
      worst = std::max(worst, math::distance(double3(a.x, a.y, z), pts[i]));
    }
    best = worst;
    r_ctrl.clear();
    for (int k = 0; k < cxy.size(); k++) {
      r_ctrl.append(double3(cxy[k].x, cxy[k].y, cz[k].x));
    }
    if (worst <= tol) {
      break;
    }
  }
  return best;
}

/** A control-point curve of the 3D points \a ctrl. \return It, or -1. */
static int session_push_spline_3d(Sketch *sk, Span<double3> ctrl, const bool closed)
{
  Vector<int> ids;
  for (const double3 &q : ctrl) {
    ids.append(session_add_point(sk, float(q.x), float(q.y), 0, float(q.z), true));
  }
  const int sp = session_push_spline(sk, ids.data(), int(ids.size()), 4);
  if (sp >= 0 && closed) {
    sk->entities[sp].flag |= SKETCH_ENT_CYCLIC;
  }
  return sp;
}

/* -------------------------------------------------------------------- */
/** \name 41.3 Drawing on a face
 * \{ */

/** The freehand button went down: with drawing on faces on, on a face, the stroke follows it. */
static bool session_face_stroke_begin(bContext *C, SketchSession *session, const Sketch *sk, const wmEvent *event)
{
  session->free_face = false;
  SessionSurfaceHit hit;
  if (!session->free_on_face || !session_pixel_surface(C, session, event->mval, hit)) {
    return false;
  }
  const float3 q = session_world_to_local(session->ob, sk, hit.co);
  session->free_pts3.clear();
  session->free_pts3.append(q);
  session->free_pts.clear();
  session->free_pts.append(float2(q.x, q.y));
  session->free_first = -1;
  session->free_z = 0.0f;
  session->free_face = true;
  session->phase = 1;
  return true;
}

/** A sample of the stroke where the ray under the cursor meets the model, \a gap from the last. */
static void session_face_stroke_sample(bContext *C, SketchSession *session, const Sketch *sk, const wmEvent *event, const float gap)
{
  SessionSurfaceHit hit;
  if (!session_pixel_surface(C, session, event->mval, hit)) {
    return;
  }
  const float3 q = session_world_to_local(session->ob, sk, hit.co);
  if (session->free_pts3.is_empty() || math::distance(session->free_pts3.last(), q) > gap) {
    session->free_pts3.append(q);
    session->free_pts.append(float2(q.x, q.y));
  }
}

/** The button came up: the stroke on the face becomes a curve of 3D points. */
static void session_face_stroke_finish(bContext *C, SketchSession *session, Sketch *sk, const float tol)
{
  const Vector<float3> stroke = session->free_pts3;
  session->free_pts3.clear();
  session->free_pts.clear();
  session->free_face = false;
  session->phase = 0;
  session->anchor = -1;
  if (stroke.size() < 4) {
    session_note(session, "贴面手绘：拖得太短，或起笔之后离开了模型");
    return;
  }
  Vector<double3> pts;
  for (const float3 &p : stroke) {
    pts.append(double3(p));
  }
  Vector<double3> ctrl;
  const double err = session_fit_3d(pts, false, 48, double(tol) * 0.2, ctrl);
  if (err < 0.0 || ctrl.size() < 4) {
    session_note(session, "贴面手绘没有拟合成");
    return;
  }
  const int made = session_push_spline_3d(sk, ctrl, false);
  session->active_line = made;
  session_publish(C, session, sk);
  session_solve(C, session, sk, true);
  if (!session->keep_status) {
    char note[160];
    SNPRINTF(note, "已贴着模型画出控制点曲线（%d 个三维控制点，离笔迹最多 %.3g）", int(ctrl.size()), err);
    session_note(session, note);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name 41.4 Contours, 41.5 Silhouette
 * \{ */

/** The heights of the vertices of \a mesh above the sketch plane, least and most. */
static bool session_mesh_heights(const Mesh *mesh, const float4x4 &world, const float inv[4][4], float &r_lo, float &r_hi)
{
  r_lo = 1.0e30f;
  r_hi = -1.0e30f;
  for (const float3 &v : mesh->vert_positions()) {
    float q[3];
    copy_v3_v3(q, math::transform_point(world, v));
    mul_m4_v3(inv, q);
    r_lo = std::min(r_lo, q[2]);
    r_hi = std::max(r_hi, q[2]);
  }
  return r_hi >= r_lo;
}

/** Points added since \a before lifted to height \a z and let go, so the curves can be edited. */
static void session_lift_new_points(Sketch *sk, const int before, const float z)
{
  for (int p = before; p < sk->points_num; p++) {
    sk->points[p].flag &= ~SKETCH_POINT_FIXED;
    sk->points[p].flag |= SKETCH_POINT_3D;
    memcpy(&sk->points[p]._pad, &z, sizeof(z));
  }
}

/**
 * 41.4: sections of \a host by planes parallel to the sketch plane, \a spacing apart, at the
 * multiples of \a spacing between its lowest and highest point. \return How many sections.
 */
static int session_contours(bContext *C, Object *sketch_ob, Sketch *sk, Object *host, float spacing, int *r_curves)
{
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  float placed[4][4], inv[4][4];
  session_sketch_world_matrix(sketch_ob, sk, placed);
  if (!invert_m4_m4(inv, placed)) {
    return 0;
  }
  float4x4 world;
  const Mesh *mesh = session_object_mesh(depsgraph, host, world);
  float lo = 0.0f, hi = 0.0f;
  if (mesh == nullptr || !session_mesh_heights(mesh, world, inv, lo, hi)) {
    return 0;
  }
  if (!(spacing > 0.0f)) {
    spacing = std::max((hi - lo) / 8.0f, 1.0e-4f);
  }
  const int k0 = int(std::floor(lo / spacing)) + 1;
  const int k1 = int(std::ceil(hi / spacing)) - 1;
  if (k1 < k0 || k1 - k0 > 63) {
    return 0;
  }
  const float3 normal = math::normalize(float3(placed[2]));
  int sections = 0;
  const int ents_before = sk->entities_num;
  for (int k = k0; k <= k1; k++) {
    const float z = float(k) * spacing;
    float at[3] = {0.0f, 0.0f, z};
    mul_m4_v3(placed, at);
    Vector<SheetOutlineLoop> loops;
    bool ok = false;
    if (host->type == OB_SURF && ed_sheet_is_body(host)) {
      ok = ed_sheet_plane_section(host, float3(at), normal, loops);
    }
    else {
      float plane[4][4];
      copy_m4_m4(plane, placed);
      copy_v3_v3(plane[3], at);
      Vector<int> identity;
      ok = sketch_mesh_section(depsgraph, host, plane, loops, identity);
    }
    if (!ok || loops.is_empty()) {
      continue;
    }
    const int before = sk->points_num;
    if (sketch_add_face_outline(sk, inv, loops, true, true) > 0) {
      session_lift_new_points(sk, before, z);
      sections++;
    }
  }
  if (r_curves != nullptr) {
    *r_curves = sk->entities_num - ents_before;
  }
  return sections;
}

/** Split a chain of points where it turns by more than #SESSION_KINK_DEG. */
static Vector<int> session_chain_corners(Span<double2> pts, const bool closed)
{
  Vector<int> out;
  const double cos_max = std::cos(SESSION_KINK_DEG * M_PI / 180.0);
  const int n = int(pts.size());
  for (int i = closed ? 0 : 1; i < (closed ? n : n - 1); i++) {
    const double2 a = pts[(i + n - 1) % n], b = pts[i], c = pts[(i + 1) % n];
    if (math::distance(a, b) < 1.0e-12 || math::distance(b, c) < 1.0e-12) {
      continue;
    }
    if (math::dot(math::normalize(b - a), math::normalize(c - b)) < cos_max) {
      out.append(i);
    }
  }
  return out;
}

/** The run of a chain from \a a to \a b as a line when it is straight, else a fitted curve. */
static void session_add_run(Sketch *sk, Span<double2> run, const int pa, const int pb, const double tol)
{
  const double2 s = run.first(), e = run.last();
  const double len = math::distance(s, e);
  bool straight = len > 1.0e-9;
  for (const double2 &p : run) {
    const double2 w = p - s;
    straight &= !(len > 1.0e-9) || std::fabs(w.x * (e - s).y - w.y * (e - s).x) / len <= tol;
  }
  if (straight || run.size() < 4) {
    session_add_entity(sk, SKETCH_ENT_LINE, pa, pb, -1, 0.0f, 0.0f);
    return;
  }
  Vector<double3> pts;
  for (const double2 &p : run) {
    pts.append(double3(p.x, p.y, 0.0));
  }
  Vector<double3> ctrl;
  if (session_fit_3d(pts, false, 40, tol, ctrl) < 0.0 || ctrl.size() < 4) {
    session_add_entity(sk, SKETCH_ENT_LINE, pa, pb, -1, 0.0f, 0.0f);
    return;
  }
  Vector<int> ids;
  ids.append(pa);
  for (int i = 1; i + 1 < ctrl.size(); i++) {
    ids.append(session_add_point(sk, float(ctrl[i].x), float(ctrl[i].y), 0));
  }
  ids.append(pb);
  session_push_spline(sk, ids.data(), int(ids.size()), 4);
}

/** One chain of the outline into the sketch: lines and curves between its corners. */
static void session_add_chain(Sketch *sk, Span<double2> pts, const bool closed, const double tol)
{
  const int n = int(pts.size());
  if (n < 2) {
    return;
  }
  const Vector<int> corners = session_chain_corners(pts, closed);
  if (closed && corners.is_empty()) {
    Vector<double3> p3;
    for (const double2 &p : pts) {
      p3.append(double3(p.x, p.y, 0.0));
    }
    Vector<double3> ctrl;
    if (n >= 5 && session_fit_3d(p3, true, 48, tol, ctrl) >= 0.0) {
      Vector<int> ids;
      for (const double3 &q : ctrl) {
        ids.append(session_add_point(sk, float(q.x), float(q.y), 0));
      }
      const int sp = session_push_spline(sk, ids.data(), int(ids.size()), 4);
      if (sp >= 0) {
        sk->entities[sp].flag |= SKETCH_ENT_CYCLIC;
      }
    }
    return;
  }
  /* Runs between corners (and the ends of an open chain), sharing their end points. */
  Vector<int> cuts;
  if (!closed) {
    cuts.append(0);
  }
  cuts.extend(corners);
  if (!closed) {
    cuts.append(n - 1);
  }
  Vector<int> cut_pt;
  for (const int c : cuts) {
    cut_pt.append(session_add_point(sk, float(pts[c].x), float(pts[c].y), 0));
  }
  const int runs = closed ? int(cuts.size()) : int(cuts.size()) - 1;
  for (int r = 0; r < runs; r++) {
    const int a = cuts[r];
    const int b = cuts[(r + 1) % cuts.size()];
    Vector<double2> run;
    for (int i = a;; i = (i + 1) % n) {
      run.append(pts[i]);
      if (i == b) {
        break;
      }
    }
    session_add_run(sk, run, cut_pt[r], cut_pt[(r + 1) % cut_pt.size()], tol);
  }
}

/**
 * 41.5: the outline of \a host seen along the sketch normal, on the sketch plane: the edges
 * between faces turned toward the sketch and faces that are not, and the open edges.
 * \return How many chains.
 */
static int session_silhouette(bContext *C, Object *sketch_ob, Sketch *sk, Object *host, const float fit_tol)
{
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  float placed[4][4], inv[4][4];
  session_sketch_world_matrix(sketch_ob, sk, placed);
  if (!invert_m4_m4(inv, placed)) {
    return 0;
  }
  float4x4 world;
  const Mesh *mesh = session_object_mesh(depsgraph, host, world);
  if (mesh == nullptr || mesh->faces_num == 0) {
    return 0;
  }
  Vector<float3> local;
  double2 lo(1.0e300), hi(-1.0e300);
  for (const float3 &v : mesh->vert_positions()) {
    float q[3];
    copy_v3_v3(q, math::transform_point(world, v));
    mul_m4_v3(inv, q);
    local.append(float3(q));
    lo = math::min(lo, double2(q[0], q[1]));
    hi = math::max(hi, double2(q[0], q[1]));
  }
  const OffsetIndices faces = mesh->faces();
  const Span<int> corner_verts = mesh->corner_verts();
  const Span<int> corner_edges = mesh->corner_edges();
  /* Turned toward the sketch normal, by Newell's normal in sketch space. */
  Vector<bool> front(faces.size(), false);
  for (const int f : faces.index_range()) {
    float3 n(0.0f);
    const IndexRange face = faces[f];
    for (int i = 0; i < face.size(); i++) {
      const float3 &a = local[corner_verts[face[i]]];
      const float3 &b = local[corner_verts[face[(i + 1) % face.size()]]];
      n += float3((a.y - b.y) * (a.z + b.z), (a.z - b.z) * (a.x + b.x), (a.x - b.x) * (a.y + b.y));
    }
    front[f] = n.z > 1.0e-4f * math::length(n);
  }
  Array<int> offsets, indices;
  const GroupedSpan<int> edge_faces = bke::mesh::build_edge_to_face_map(
      faces, corner_edges, mesh->edges_num, offsets, indices);
  const Span<int2> edges = mesh->edges();
  Vector<int2> outline;
  for (const int e : edges.index_range()) {
    int n_front = 0;
    for (const int f : edge_faces[e]) {
      n_front += front[f] ? 1 : 0;
    }
    const int n_all = int(edge_faces[e].size());
    if (n_all == 1 || (n_front > 0 && n_front < n_all)) {
      outline.append(edges[e]);
    }
  }
  if (outline.is_empty() || outline.size() > 20000) {
    return 0;
  }
  /* Chains: from the ends of open ones first, then round the loops. */
  Map<int, Vector<int>> at_vert;
  for (const int i : outline.index_range()) {
    at_vert.lookup_or_add_default(outline[i].x).append(i);
    at_vert.lookup_or_add_default(outline[i].y).append(i);
  }
  Vector<bool> used(outline.size(), false);
  const double size = math::distance(lo, hi);
  const double tol = (fit_tol > 0.0f) ? double(fit_tol) : std::max(size * 2.0e-3, 1.0e-6);
  int chains = 0;
  auto walk = [&](const int start_vert, const int start_edge) {
    Vector<int> verts = {start_vert};
    int v = start_vert, e = start_edge;
    while (e >= 0) {
      used[e] = true;
      v = (outline[e].x == v) ? outline[e].y : outline[e].x;
      verts.append(v);
      int next = -1;
      for (const int c : at_vert.lookup(v)) {
        if (!used[c]) {
          next = c;
          break;
        }
      }
      e = next;
    }
    const bool closed = verts.size() > 3 && verts.first() == verts.last();
    if (closed) {
      verts.remove_last();
    }
    Vector<double2> pts;
    for (const int i : verts) {
      const double2 p(local[i].x, local[i].y);
      if (pts.is_empty() || math::distance(pts.last(), p) > size * 1.0e-6) {
        pts.append(p);
      }
    }
    if (closed && pts.size() > 2 && math::distance(pts.first(), pts.last()) < size * 1.0e-6) {
      pts.remove_last();
    }
    if (pts.size() >= 2) {
      session_add_chain(sk, pts, closed, tol);
      chains++;
    }
  };
  for (const auto item : at_vert.items()) {
    if (item.value.size() != 2) {
      for (const int e : item.value) {
        if (!used[e]) {
          walk(item.key, e);
        }
      }
    }
  }
  for (const int i : outline.index_range()) {
    if (!used[i]) {
      walk(outline[i].x, i);
    }
  }
  return chains;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name 41.6 Isocurves
 * \{ */

/**
 * The curve across surface \a nu of \a host at \a fraction of the other direction, along V
 * (\a along_u false) or U, in sketch coordinates with its height, within \a tol.
 * \return The new spline, or -1.
 */
static int session_isocurve(Object *sketch_ob, Sketch *sk, Object *host, const Nurb *nu, const float fraction, const bool along_u, const double tol)
{
  float placed[4][4], inv[4][4];
  session_sketch_world_matrix(sketch_ob, sk, placed);
  if (!invert_m4_m4(inv, placed)) {
    return -1;
  }
  const float4x4 to_world = host->object_to_world();
  Vector<double3> pts;
  const int m = 64;
  for (int i = 0; i <= m; i++) {
    const float f = float(i) / float(m);
    float p[3];
    if (!session_surface_at(nu, along_u ? f : fraction, along_u ? fraction : f, p)) {
      continue;
    }
    float q[3];
    copy_v3_v3(q, math::transform_point(to_world, float3(p)));
    mul_m4_v3(inv, q);
    pts.append(double3(q[0], q[1], q[2]));
  }
  if (pts.size() < 4) {
    return -1;
  }
  /* A closed direction comes back to its start. */
  const bool closed = math::distance(pts.first(), pts.last()) < tol;
  if (closed) {
    pts.remove_last();
  }
  Vector<double3> ctrl;
  if (session_fit_3d(pts, closed, 40, tol, ctrl) < 0.0) {
    return -1;
  }
  return session_push_spline_3d(sk, ctrl, closed);
}

/** \} */

static bool session_run_b_surface(bContext *C, SketchSession *session, Sketch *sk, const int cmd, const float xy[2], const float tol)
{
  if (!ELEM(cmd,
            SKETCH_KM_DRAW_ON_FACE,
            SKETCH_KM_CONTOURS,
            SKETCH_KM_SILHOUETTE,
            SKETCH_KM_ISOCURVE,
            SKETCH_KM_ISOCURVE_DIR))
  {
    return false;
  }
  const bool typed = hasNumInput(&session->num);
  const float value = typed ? float(session->num.val[0]) : 0.0f;
  session_num_reset(session);
  auto finish = [&](const char *text, const int active) {
    session_forget_picks(session);
    session->active_line = active;
    session_publish(C, session, sk);
    session_solve(C, session, sk, true);
    if (!session->keep_status) {
      session_note(session, text);
    }
  };
  const float fit_tol = (session->offset_tol > 0.0f) ? session->offset_tol : 1.0e-3f;
  switch (cmd) {
    case SKETCH_KM_DRAW_ON_FACE:
      session->free_on_face = !session->free_on_face;
      session_note(session, session->free_on_face ?
                                "手绘贴面：起笔在模型上时，笔迹贴着模型走，成一条三维控制点曲线" :
                                "手绘贴面：关（笔迹画在草图平面上）");
      return true;
    case SKETCH_KM_ISOCURVE_DIR:
      session->iso_along_u = !session->iso_along_u;
      session_note(session, session->iso_along_u ? "等参线：沿 U 方向（V 固定在打的位置）" :
                                                   "等参线：沿 V 方向（U 固定在打的位置）");
      return true;
    default:
      break;
  }
  SessionSurfaceHit hit;
  const bool on_model = session_pixel_surface(C, session, session->cursor_mval, hit);
  if (cmd == SKETCH_KM_ISOCURVE) {
    Object *host = (on_model && hit.ob->type == OB_SURF && session_first_surface(hit.ob) != nullptr) ?
                       hit.ob :
                       session_surf_under(C, session, xy);
    const Nurb *nu = session_first_surface(host);
    if (host == nullptr || nu == nullptr) {
      session_note(session, "等参线：光标下没有曲面");
      return true;
    }
    const float fraction = typed ? std::clamp(value, 0.0f, 1.0f) : 0.5f;
    const int made = session_isocurve(session->ob, sk, host, nu, fraction, session->iso_along_u, fit_tol);
    if (made < 0) {
      session_note(session, "等参线没有取样");
      return true;
    }
    char note[160];
    SNPRINTF(note, "已按公差取一条三维等参线：沿 %s，%s = %.3g（一次性，不跟着曲面变）",
             session->iso_along_u ? "U" : "V", session->iso_along_u ? "V" : "U", fraction);
    finish(note, made);
    return true;
  }
  if (!on_model) {
    session_note(session, cmd == SKETCH_KM_CONTOURS ? "等高截面：把光标放在模型上" : "轮廓线：把光标放在模型上");
    return true;
  }
  if (cmd == SKETCH_KM_CONTOURS) {
    int curves = 0;
    const int sections = session_contours(C, session->ob, sk, hit.ob, typed ? value : 0.0f, &curves);
    if (sections <= 0) {
      session_note(session, "等高截面没有做成：间距太大或太小（最多 64 层），或模型不在草图平面的上下");
      return true;
    }
    char note[160];
    SNPRINTF(note, "已切 %d 层等高截面，共 %d 条曲线，各在自己的高度（一次性）", sections, curves);
    finish(note, -1);
    return true;
  }
  const int before = sk->entities_num;
  const int chains = session_silhouette(C, session->ob, sk, hit.ob, session->offset_tol);
  if (chains <= 0) {
    session_note(session, "轮廓线没有做成");
    return true;
  }
  char note[160];
  SNPRINTF(note, "已取轮廓线：%d 段，%d 条曲线（沿草图法向看过去，一次性）", chains, sk->entities_num - before);
  finish(note, -1);
  (void)tol;
  return true;
}
