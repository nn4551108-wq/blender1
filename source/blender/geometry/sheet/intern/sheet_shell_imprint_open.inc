/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: imprint-open.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

float seg_param(const float a[3], const float b[3], const float p[3], float *r_t)
{
  float ab[3], ap[3];
  sub_v3_v3v3(ab, b, a);
  sub_v3_v3v3(ap, p, a);
  const float denom = len_squared_v3(ab);
  float t = (denom > 1.0e-12f) ? dot_v3v3(ap, ab) / denom : 0.0f;
  t = clamp_f(t, 0.0f, 1.0f);
  float q[3];
  interp_v3_v3v3(q, a, b, t);
  *r_t = t;
  return len_v3v3(q, p);
}

static float cross2(const float2 &a, const float2 &b)
{
  return a.x * b.y - a.y * b.x;
}

/**
 * The tracer stops a step short of the face boundary. Carry an open cut on along its
 * direction in the face's UV until it meets the boundary of the loop, so the cut ends
 * on the boundary and not a step before it.
 */
static void extend_cut_end(Curve *cu, const CurveSheetFace *face, const int loop_id, Vector<float> &pts, const bool at_start)
{
  Nurb *nu = nurb_at(cu, face->nu_index);
  const int n = int(pts.size() / 3);
  if (nu == nullptr || !is_face_nurb(nu) || n < 2) {
    return;
  }
  const int ie = at_start ? 0 : n - 1;
  const int iq = at_start ? 1 : n - 2;
  const float3 p(&pts[int64_t(ie) * 3]);
  const float3 q(&pts[int64_t(iq) * 3]);
  const Vector<CurveSheetEdge *> loop_edges = edges_of_loop(cu, loop_id);
  float gap = 1.0e30f;
  for (const CurveSheetEdge *edge : loop_edges) {
    gap = std::min(gap, coedge_distance(cu, edge, p));
  }
  const float tol = sheet_tol_of(cu);
  if (gap < 1.0e-6f || gap > 4.0f * tol) {
    return;
  }
  const float stol = sheet_sample_tol(cu);
  float2 up, uq;
  project_point(nu, p, nullptr, stol, up);
  project_point(nu, q, &up, stol, uq);
  float2 d = up - uq;
  const float dl = math::length(d);
  if (dl < 1.0e-9f) {
    return;
  }
  d /= dl;
  float best_s = 1.0e30f;
  for (const CurveSheetEdge *edge : loop_edges) {
    Vector<float2> uv;
    if (!coedge_uv(cu, edge, uv)) {
      continue;
    }
    for (int i = 0; i + 1 < uv.size(); i++) {
      const float2 e1 = uv[i + 1] - uv[i];
      const float den = cross2(d, e1);
      if (fabsf(den) < 1.0e-12f) {
        continue;
      }
      const float2 w = uv[i] - up;
      const float s = cross2(w, e1) / den;
      const float t = cross2(w, d) / den;
      if (s >= -1.0e-6f && t >= -1.0e-6f && t <= 1.0f + 1.0e-6f && s < best_s) {
        best_s = s;
      }
    }
  }
  if (best_s > 1.0e29f) {
    return;
  }
  const float2 hit = up + d * std::max(best_s, 0.0f);
  float x[3];
  sheet_face_point(nu, hit.x, hit.y, x);
  if (len_v3v3(x, p) > 4.0f * gap + 1.0e-5f) {
    return;
  }
  copy_v3_v3(&pts[int64_t(ie) * 3], x);
}

static bool imprint_open(Object *ob,
                         int face_id,
                         const Vector<float> &pts_in,
                         const Span<int> breaks_in,
                         const Span<int> point_vertex_ids = {},
                         SheetIntersectionTable *table = nullptr,
                         const Span<SheetIntersectionUse> segment_uses = {})
{
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr || pts_in.size() < 6) {
    return false;
  }
  const int loop_id = outer_loop_id(cu, face_id);
  Vector<CurveSheetEdge *> edges = edges_of_loop(cu, loop_id);
  if (edges.size() < 2) {
    return false;
  }
  Vector<float> pts = pts_in;
  Vector<int> breaks(breaks_in);
  if (segment_uses.is_empty()) {
    extend_cut_end(cu, face, loop_id, pts, true);
    extend_cut_end(cu, face, loop_id, pts, false);
    drop_end_kinks(cu, pts, breaks);
  }
  const float *p0 = pts.data();
  const float *p1 = &pts[pts.size() - 3];
  const float tol = std::max(sheet_tol_of(cu) * 8.0f, 1.0e-3f);
  /* The ends of the cut land on the curves of the loop, not on their chords: on a
   * round side the chord is far from where the cut actually meets it. */
  auto closest_edge = [&](const float *p, float &r_dist) {
    CurveSheetEdge *best = nullptr;
    r_dist = 1.0e20f;
    for (CurveSheetEdge *edge : edges_of_loop(cu, loop_id)) {
      const float d = coedge_distance(cu, edge, p);
      if (d < r_dist) {
        r_dist = d;
        best = edge;
      }
    }
    return best;
  };
  float best_a = 0.0f, best_b = 0.0f;
  CurveSheetEdge *hit_a = closest_edge(p0, best_a);
  if (hit_a == nullptr || best_a > tol) {
    return false;
  }
  CurveSheetEdge *check_b = closest_edge(p1, best_b);
  if (check_b == nullptr || best_b > tol) {
    return false;
  }
  const int v0 = segment_uses.is_empty() ? split_edge_at_point(cu, hit_a, p0) :
                                           point_vertex_ids.first();
  CurveSheetEdge *hit_b = closest_edge(p1, best_b);
  if (hit_b == nullptr || best_b > tol) {
    return false;
  }
  const int v1 = segment_uses.is_empty() ? split_edge_at_point(cu, hit_b, p1) :
                                           point_vertex_ids.last();
  if (v0 == 0 || v1 == 0 || v0 == v1) {
    return false;
  }
  edges = edges_of_loop(cu, loop_id);
  int i0 = -1, i1 = -1;
  for (int i = 0; i < edges.size(); i++) {
    if (edges[i]->vert_b_id == v0) {
      i0 = i;
    }
    if (edges[i]->vert_b_id == v1) {
      i1 = i;
    }
  }
  if (i0 < 0 || i1 < 0 || i0 == i1) {
    return false;
  }
  Vector<CurveSheetEdge *> chain_a;
  for (int k = 1; k <= edges.size(); k++) {
    const int idx = (i0 + k) % edges.size();
    chain_a.append(edges[idx]);
    if (idx == i1) {
      break;
    }
  }
  Vector<CurveSheetEdge *> chain_b;
  for (int k = 1; k <= edges.size(); k++) {
    const int idx = (i1 + k) % edges.size();
    chain_b.append(edges[idx]);
    if (idx == i0) {
      break;
    }
  }
  if (chain_a.is_empty() || chain_b.is_empty()) {
    return false;
  }
  Nurb *nu = nurb_at(cu, face->nu_index);
  CurveSheetFace *other = MEM_callocN<CurveSheetFace>("CurveSheetSplitFace");
  other->face_id = sheet_id(cu);
  sheet_delta_link(cu, face->face_id, other->face_id, SREL_SPLIT);
  other->nu_index = face->nu_index;
  other->tolerance = face->tolerance;
  other->carrier_id = face->carrier_id;
  other->sense = face->sense;
  other->role = face->role;
  BLI_addtail(&cu->sheet_faces, other);
  CurveSheetLoop *loop_b = MEM_callocN<CurveSheetLoop>("CurveSheetSplitLoop");
  loop_b->loop_id = sheet_id(cu);
  loop_b->face_id = other->face_id;
  loop_b->kind = CU_SHEET_LOOP_OUTER;
  BLI_addtail(&cu->sheet_loops, loop_b);
  for (CurveSheetEdge *edge : chain_b) {
    edge->face_id = other->face_id;
    edge->loop_id = loop_b->loop_id;
  }
  /* Split the cut where it passes from one face of the other body to the next and at
   * its corners. Each edge is then the intersection with one face, the same edge
   * the other body gets, so the two can sew. */
  const int count = int(pts.size() / 3);
  const Vector<int> keep = segment_uses.is_empty() ?
                               imprint_split_points(pts, breaks, false) :
                               tracked_split_points(count, segment_uses);
  Vector<int> verts;
  verts.append(v0);
  for (int k = 1; k + 1 < keep.size(); k++) {
    const int staged = point_vertex_ids.size() == pts.size() / 3 ? point_vertex_ids[keep[k]] : 0;
    verts.append(staged != 0 ? staged : vert_new(cu, &pts[int64_t(keep[k]) * 3])->vert_id);
  }
  verts.append(v1);
  for (int k = 0; k + 1 < verts.size(); k++) {
    Vector<float> uv;
    if (!segment_uses.is_empty()) {
      if (!sheet_intersection_use_uv(
              table, segment_uses, count, keep[k], keep[k + 1], face->nu_index, uv))
      {
        return false;
      }
    }
    else if (nu != nullptr) {
      for (int i = keep[k]; i <= keep[k + 1]; i++) {
        const float *co = &pts[int64_t(i) * 3];
        if (i == 0 || i == count - 1) {
          CurveSheetVertex *end = vert_by_id(cu, i == 0 ? v0 : v1);
          co = (end != nullptr) ? end->co : co;
        }
        float u = 0.0f, v = 0.0f, d = 0.0f;
        project_to_nurb(nu, co, u, v, d);
        uv.append(u);
        uv.append(v);
      }
    }
    const int pcurve = sheet_pcurve(cu, ob, nu, uv);
    CurveSheetEdge *fwd = make_span_edge(
        cu, loop_id, face->face_id, face->nu_index, verts[k], verts[k + 1], pcurve);
    CurveSheetEdge *rev = make_span_edge(
        cu, loop_b->loop_id, other->face_id, other->nu_index, verts[k + 1], verts[k], pcurve);
    Vector<float3> seg;
    for (int i = keep[k]; i <= keep[k + 1]; i++) {
      float3 co(&pts[int64_t(i) * 3]);
      if (i == keep[k] || i == keep[k + 1]) {
        if (const CurveSheetVertex *end = vert_by_id(cu, (i == keep[k]) ? verts[k] : verts[k + 1])) {
          co = float3(end->co);
        }
      }
      seg.append(co);
    }
    if (!imprint_curve(cu, nu, seg, fwd, rev, table, segment_uses, keep[k], keep[k + 1])) {
      return false;
    }
    make_share(cu, ob, fwd, rev);
  }
  (void)chain_a;
  /* Number the walks again: the cut edges go last in one loop and first in the other. */
  sheet_order_loops(cu);
  return true;
}

/**
 * The tracer stops a step short of an edge, and the end carried onto the edge leaves that
 * last step as a kink a hair long: the samples next to an end within the tolerance go, or a
 * sliver edge is split off there that the other body does not have.
 */
static void drop_end_kinks(Curve *cu,
                           Vector<float> &pts,
                           Vector<int> &breaks,
                           Vector<int> *point_vertex_ids)
{
  const float near = sheet_tol_of(cu);
  for (const bool start : {true, false}) {
    while (pts.size() > 9) {
      const int n = int(pts.size() / 3);
      const int end = start ? 0 : n - 1;
      const int next = start ? 1 : n - 2;
      if (point_vertex_ids != nullptr && point_vertex_ids->size() == n &&
          (*point_vertex_ids)[next] != 0 && (*point_vertex_ids)[next] != (*point_vertex_ids)[end])
      {
        break;
      }
      if (len_v3v3(&pts[int64_t(end) * 3], &pts[int64_t(next) * 3]) > near) {
        break;
      }
      pts.remove(int64_t(next) * 3, 3);
      if (point_vertex_ids != nullptr && next < point_vertex_ids->size()) {
        point_vertex_ids->remove(next);
      }
      for (int &b : breaks) {
        b = (b > next || (b == next && !start)) ? b - 1 : b;
      }
    }
  }
}

static void reverse_pts(Vector<float> &pts)
{
  const int n = int(pts.size() / 3);
  for (int i = 0; i < n / 2; i++) {
    const int j = n - 1 - i;
    for (int k = 0; k < 3; k++) {
      std::swap(pts[int64_t(i) * 3 + k], pts[int64_t(j) * 3 + k]);
    }
  }
}

static void append_pts(Vector<float> &dst, const Vector<float> &src)
{
  for (int i = 3; i < src.size(); i++) {
    dst.append(src[i]);
  }
}

/**
 * Before appending `b` to `a`, move the last point of `a` onto the corner where
 * the end tangents of the two pieces meet. The tracer stops each piece short of
 * the face edge, so a plain weld cuts the corner off.
 */
static void weld_corner(Vector<float> &a, const Vector<float> &b, const float weld)
{
  if (a.size() < 6 || b.size() < 6) {
    return;
  }
  const float *p = &a[a.size() - 3];
  const float *pp = &a[a.size() - 6];
  const float *q = b.data();
  const float *qn = &b[3];
  if (len_v3v3(p, q) < 1.0e-6f) {
    return;
  }
  float ta[3], tb[3];
  sub_v3_v3v3(ta, p, pp);
  sub_v3_v3v3(tb, qn, q);
  if (normalize_v3(ta) < 1.0e-8f || normalize_v3(tb) < 1.0e-8f || fabsf(dot_v3v3(ta, tb)) > 0.995f) {
    return;
  }
  float pa2[3], qb2[3], ca[3], cb[3];
  add_v3_v3v3(pa2, p, ta);
  add_v3_v3v3(qb2, q, tb);
  if (isect_line_line_v3(p, pa2, q, qb2, ca, cb) == 0 || len_v3v3(ca, cb) > weld * 0.5f) {
    return;
  }
  float corner[3];
  mid_v3_v3v3(corner, ca, cb);
  if (len_v3v3(corner, p) > 2.0f * weld || len_v3v3(corner, q) > 2.0f * weld) {
    return;
  }
  copy_v3_v3(&a[a.size() - 3], corner);
  /* The first point of `b` is dropped by #append_pts. */
}

static float cut_end_dist(const Vector<float> &a, bool a_end, const Vector<float> &b, bool b_end)
{
  const float *pa = a_end ? &a[a.size() - 3] : a.data();
  const float *pb = b_end ? &b[b.size() - 3] : b.data();
  return len_v3v3(pa, pb);
}

static int sheet_max_curve_id(const Curve *cu)
{
  int id = 0;
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    id = std::max(id, curve.curve_id);
  }
  return id;
}

static float imprint_end_gap(Curve *cu, const int face_id, const float *p)
{
  const int loop_id = outer_loop_id(cu, face_id);
  float best = 1.0e20f;
  for (CurveSheetEdge *edge : edges_of_loop(cu, loop_id)) {
    best = std::min(best, coedge_distance(cu, edge, p));
  }
  return best;
}

static const char *imprint_end_message(Curve *cu, const int face_id, const Vector<float> &local)
{
  static char buf[160];
  const float gap = std::max(imprint_end_gap(cu, face_id, local.data()),
                             imprint_end_gap(cu, face_id, &local[local.size() - 3]));
  BLI_snprintf(buf, sizeof(buf), "The curve ends %.4g from the nearest edge", gap);
  return buf;
}

int ed_sheet_imprint_polyline(Object *ob,
                              const int face_id,
                              const float *pts_world,
                              const int count,
                              const bool closed,
                              const char **r_err)
{
  if (ob == nullptr || ob->data == nullptr || pts_world == nullptr || count < (closed ? 3 : 2)) {
    if (r_err != nullptr) {
      *r_err = "A curve to press in needs two points, or three when it is closed";
    }
    return 0;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int before = sheet_max_curve_id(cu);
  if (closed) {
    const float *loop = pts_world;
    const int n = count;
    const int pressed = ed_sheet_imprint_loops_pressed(
        ob, face_id, &loop, &n, 1, r_err, nullptr, nullptr, 0);
    if (pressed >= 1) {
      sheet_note_curves_after(id_cast<Curve *>(ob->data), before);
    }
    return pressed;
  }
  const float4x4 to_local = math::invert(ob->object_to_world());
  Vector<float> local;
  local.reserve(int64_t(count) * 3);
  for (int i = 0; i < count; i++) {
    const float3 w(pts_world[i * 3], pts_world[i * 3 + 1], pts_world[i * 3 + 2]);
    const float3 p = math::transform_point(to_local, w);
    local.append(p.x);
    local.append(p.y);
    local.append(p.z);
  }
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    if (r_err != nullptr) {
      *r_err = "Could not save the sheet before imprinting";
    }
    return 0;
  }
  LoopCut cut;
  cut.pts = local;
  Vector<LoopCut> cuts = {cut};
  bool rejected = false;
  if (!imprint_loop_cuts(ob, face_id, cuts, &rejected, nullptr, true)) {
    sheet_restore(ob, snapshot);
    cu = id_cast<Curve *>(ob->data);
    CurveSheetFace *face = face_by_id(cu, face_id);
    Nurb *nu = face != nullptr ? nurb_at(cu, face->nu_index) : nullptr;
    bool seam = false;
    if (nu != nullptr && ((nu->flagu | nu->flagv) & CU_NURB_CYCLIC) != 0) {
      const float tol = std::max(sheet_tol_of(cu), 1.0e-5f);
      CurveSheetEdge *ends[2] = {nullptr, nullptr};
      for (CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id != face_id) {
          continue;
        }
        for (int e = 0; e < 2; e++) {
          const float *p = e == 0 ? local.data() : &local[local.size() - 3];
          if (coedge_distance(cu, &edge, p) <= tol) {
            ends[e] = &edge;
          }
        }
      }
      if (ends[0] != nullptr && ends[1] != nullptr && ends[0] != ends[1] &&
          face_cycles(cu, face_id) == 2)
      {
        /* A generator joins the two rims. Joining two points of one rim must use
         * the face arrangement above, which actually splits a retained region. */
        Set<int> reached = {ends[0]->vert_a_id, ends[0]->vert_b_id};
        bool grew = true;
        while (grew) {
          grew = false;
          for (const CurveSheetEdge &edge : cu->sheet_edges) {
            if (edge.face_id == face_id &&
                (reached.contains(edge.vert_a_id) || reached.contains(edge.vert_b_id)))
            {
              grew |= reached.add(edge.vert_a_id);
              grew |= reached.add(edge.vert_b_id);
            }
          }
        }
        if (reached.contains(ends[1]->vert_a_id)) {
          ends[1] = nullptr;
        }
      }
      else {
        ends[1] = nullptr;
      }
      if (ends[0] != nullptr && ends[1] != nullptr) {
        const int v0 = split_edge_at_point(cu, ends[0], local.data());
        const int v1 = split_edge_at_point(cu, ends[1], &local[local.size() - 3]);
        if (v0 != 0 && v1 != 0 && v0 != v1) {
          Vector<float3> co;
          Vector<float> uv;
          for (int i = 0; i < count; i++) {
            co.append(float3(&local[3 * i]));
            float2 at;
            project_point(nu, co.last(), nullptr, sheet_sample_tol(cu), at);
            uv.extend({at.x, at.y});
          }
          const int loop = outer_loop_id(cu, face_id);
          const int pcurve = sheet_pcurve(cu, ob, nu, uv);
          CurveSheetEdge *a = make_span_edge(cu, loop, face_id, face->nu_index, v0, v1, pcurve);
          CurveSheetEdge *b = make_span_edge(cu, loop, face_id, face->nu_index, v1, v0, pcurve);
          seam = imprint_curve(cu, nu, co, a, b);
          if (seam) {
            make_share(cu, ob, a, b);
            sheet_order_loops(cu);
          }
        }
      }
    }
    if (seam) {
      sheet_note_curves_after(cu, before);
      BKE_id_free(nullptr, snapshot);
      return 1;
    }
    sheet_restore(ob, snapshot);
    BKE_id_free(nullptr, snapshot);
    if (r_err != nullptr) {
      *r_err = imprint_end_message(id_cast<Curve *>(ob->data), face_id, local);
    }
    return 0;
  }
  sheet_note_curves_after(id_cast<Curve *>(ob->data), before);
  BKE_id_free(nullptr, snapshot);
  if (r_err != nullptr) {
    *r_err = nullptr;
  }
  return 1;
}
