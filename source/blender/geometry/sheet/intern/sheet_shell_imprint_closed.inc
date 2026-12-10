/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: imprint-closed.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

/** The curve of one imprint segment, or a directed use of the shared table. */
static bool imprint_curve(Curve *cu,
                          Nurb *nu,
                          const Span<float3> co,
                          CurveSheetEdge *fwd,
                          CurveSheetEdge *rev,
                          SheetIntersectionTable *table = nullptr,
                          const Span<SheetIntersectionUse> uses = {},
                          const int first = 0,
                          const int last = 0)
{
  if (!uses.is_empty()) {
    const SheetIntersectionUse *use = sheet_intersection_use_at(uses, first, last);
    return table != nullptr && use != nullptr &&
           sheet_intersection_emit(cu, *table, *use, fwd, rev);
  }
  CurveSheetCurve *curve = curve_new(cu, co);
  Vector<float2> uv(co.size(), float2(0.5f));
  if (nu != nullptr) {
    const float stol = sheet_sample_tol(cu);
    float2 seed(0.5f);
    for (int i = 0; i < co.size(); i++) {
      project_point(nu, co[i], (i > 0) ? &seed : nullptr, stol, uv[i]);
      seed = uv[i];
    }
  }
  curve_set_slot(curve, 0, fwd, uv, false);
  curve_set_slot(curve, 1, rev, uv, true);
  curve->vert_a_id = fwd->vert_a_id;
  curve->vert_b_id = fwd->vert_b_id;
  curve_measure(cu, curve);
  return true;
}

/**
 * Where an imprint is cut into edges: its ends, the joints between the pieces it was
 * welded from, and sharp corners. Each piece is the intersection with one face of the
 * other body, so these are the edges the other body gets from the same cut.
 */
static Vector<int> imprint_split_points(const Vector<float> &pts,
                                        const Span<int> breaks,
                                        const bool closed,
                                        const bool infer_corners = true)
{
  const int n = int(pts.size() / 3);
  Vector<int> at;
  if (!closed) {
    at.append(0);
    at.append(n - 1);
  }
  for (const int b : breaks) {
    if (b >= 0 && b < n && (closed || (b > 0 && b < n - 1))) {
      at.append(b);
    }
  }
  const float corner = cosf(DEG2RADF(40.0f));
  for (int i = closed ? 0 : 1; infer_corners && i < (closed ? n : n - 1); i++) {
    const float3 p(&pts[int64_t(i) * 3]);
    const float3 prev(&pts[int64_t((i + n - 1) % n) * 3]);
    const float3 next(&pts[int64_t((i + 1) % n) * 3]);
    const float3 d0 = p - prev;
    const float3 d1 = next - p;
    if (math::length(d0) < 1.0e-5f || math::length(d1) < 1.0e-5f) {
      continue;
    }
    if (math::dot(math::normalize(d0), math::normalize(d1)) < corner) {
      at.append(i);
    }
  }
  std::sort(at.begin(), at.end());
  at.resize(std::unique(at.begin(), at.end()) - at.begin());
  return at;
}

/** Ends of recorded intersection uses. A kink inside a use is one curve, not a new edge. */
static Vector<int> tracked_split_points(const int count, const Span<SheetIntersectionUse> uses)
{
  Vector<int> at;
  if (count < 2) {
    return at;
  }
  at.append(0);
  at.append(count - 1);
  for (const SheetIntersectionUse &use : uses) {
    if (use.first > 0 && use.first < count - 1) {
      at.append(use.first);
    }
    if (use.last > 0 && use.last < count - 1) {
      at.append(use.last);
    }
  }
  std::sort(at.begin(), at.end());
  at.resize(std::unique(at.begin(), at.end()) - at.begin());
  return at;
}

/**
 * The axis of the carrier of `nu` that the ring `uv` (pairs) winds around once, or -1. A ring
 * around a closed wall goes all the way round its cyclic axis: it bounds no disk on the wall,
 * it cuts it across into two bands.
 */
static int ring_winding_axis(const Nurb *nu, const Vector<float> &uv)
{
  if (nu == nullptr || uv.size() < 6) {
    return -1;
  }
  const int count = int(uv.size() / 2);
  for (int axis = 0; axis < 2; axis++) {
    const bool cyclic = (axis == 0) ? (nu->flagu & CU_NURB_CYCLIC) != 0 :
                                      (nu->flagv & CU_NURB_CYCLIC) != 0;
    if (!cyclic) {
      continue;
    }
    /* Each step taken the shorter way round; the sum over the closed ring is a whole turn. A
     * sample that projected onto the far side of the carrier jumps away and back: steps of
     * more than a fifth of a turn from the last kept sample are left out. */
    float turn = 0.0f;
    float last = uv[size_t(axis)];
    for (int i = 1; i <= count; i++) {
      const float b = uv[size_t(i % count) * 2 + axis];
      float d = b - last;
      d -= floorf(d + 0.5f);
      if (fabsf(d) > 0.2f && i < count) {
        continue;
      }
      turn += d;
      last = b;
    }
    if (fabsf(fabsf(turn) - 1.0f) < 0.25f) {
      return (turn > 0.0f) ? axis : axis + 2;
    }
  }
  return -1;
}

/** Where `edge` lies across the axis `other` of its carrier, as the mean of its UV samples. */
static bool coedge_mean_across(Curve *cu, Nurb *nu, const CurveSheetEdge *edge, int other, float &r_at)
{
  Vector<float2> uv;
  if (coedge_uv(cu, edge, uv) && !uv.is_empty()) {
    float sum = 0.0f;
    for (const float2 &p : uv) {
      sum += p[other];
    }
    r_at = sum / float(uv.size());
    return true;
  }
  if (nu == nullptr) {
    return false;
  }
  float mid[3];
  interp_v3_v3v3(mid, edge->a, edge->b, 0.5f);
  float u = 0.0f, v = 0.0f, d = 0.0f;
  project_to_nurb(nu, mid, u, v, d);
  r_at = (other == 0) ? u : v;
  return true;
}

/**
 * Cut the face `src` across along a ring that winds once around the cyclic axis of its
 * carrier. The part on the low side of the ring, across that axis, stays `src`, the part on
 * the high side becomes a new face; each gets the ring as a coedge of its outer loop, run so
 * that loop goes counterclockwise in UV, as its parameter sides do.
 */
static int imprint_belt(Object *ob,
                        CurveSheetFace *src,
                        Nurb *nu,
                        const Vector<float> &pts,
                        const Vector<float> &uv,
                        const Span<int> at,
                        const Span<int> verts,
                        const int pcurve,
                        const int winding,
                        SheetIntersectionTable *table = nullptr,
                        const Span<SheetIntersectionUse> segment_uses = {})
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const int axis = winding % 2;
  const int other = 1 - axis;
  const bool increasing = winding < 2;
  const int count = int(pts.size() / 3);
  float across = 0.0f;
  for (int i = 0; i < count; i++) {
    across += uv[size_t(i) * 2 + other];
  }
  across /= float(count);

  CurveSheetFace *high = MEM_callocN<CurveSheetFace>("CurveSheetBand");
  high->face_id = sheet_id(cu);
  sheet_delta_link(cu, src->face_id, high->face_id, SREL_SPLIT);
  high->nu_index = src->nu_index;
  high->tolerance = src->tolerance;
  high->carrier_id = src->carrier_id;
  high->sense = src->sense;
  high->role = src->role;
  BLI_addtail(&cu->sheet_faces, high);
  CurveSheetLoop *high_outer = MEM_callocN<CurveSheetLoop>("CurveSheetBandLoop");
  high_outer->loop_id = sheet_id(cu);
  high_outer->face_id = high->face_id;
  high_outer->kind = CU_SHEET_LOOP_OUTER;
  BLI_addtail(&cu->sheet_loops, high_outer);
  int low_outer = outer_loop_id(cu, src->face_id);
  if (low_outer == 0) {
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetBandLoop");
    loop->loop_id = sheet_id(cu);
    loop->face_id = src->face_id;
    loop->kind = CU_SHEET_LOOP_OUTER;
    BLI_addtail(&cu->sheet_loops, loop);
    low_outer = loop->loop_id;
  }
  /* The coedges of the outer loop above the ring go to the new face, a hole goes whole. */
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != src->face_id || edge.loop_id != low_outer) {
      continue;
    }
    float at_edge = 0.0f;
    if (coedge_mean_across(cu, nu, &edge, other, at_edge) && at_edge > across) {
      edge.face_id = high->face_id;
      edge.loop_id = high_outer->loop_id;
    }
  }
  for (CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id != src->face_id || loop.kind != CU_SHEET_LOOP_HOLE) {
      continue;
    }
    const Vector<CurveSheetEdge *> members = edges_of_loop(cu, loop.loop_id);
    if (members.is_empty()) {
      continue;
    }
    float at_loop = 0.0f;
    if (coedge_mean_across(cu, nu, members[0], other, at_loop) && at_loop > across) {
      loop.face_id = high->face_id;
      for (CurveSheetEdge *edge : members) {
        edge->face_id = high->face_id;
      }
    }
  }
  /* Counterclockwise in UV: along +U the band below the ring has it on its top side, so it
   * runs back; along +V it is on the right side of the band below, so it runs forward. */
  const bool low_runs_forward = (axis == 0) ? !increasing : increasing;
  const int m = int(at.size());
  for (int k = 0; k < m; k++) {
    const int i0 = at[k];
    const int i1 = at[(k + 1) % m];
    CurveSheetEdge *fwd = make_span_edge(cu,
                                         low_runs_forward ? low_outer : high_outer->loop_id,
                                         low_runs_forward ? src->face_id : high->face_id,
                                         src->nu_index,
                                         verts[k],
                                         verts[(k + 1) % m],
                                         pcurve);
    CurveSheetEdge *rev = make_span_edge(cu,
                                         low_runs_forward ? high_outer->loop_id : low_outer,
                                         low_runs_forward ? high->face_id : src->face_id,
                                         src->nu_index,
                                         verts[(k + 1) % m],
                                         verts[k],
                                         pcurve);
    Vector<float3> seg;
    for (int i = i0;; i = (i + 1) % count) {
      seg.append(float3(&pts[int64_t(i) * 3]));
      if (i == i1 && seg.size() > 1) {
        break;
      }
    }
    if (!imprint_curve(cu, nu, seg, fwd, rev, table, segment_uses, i0, i1)) {
      return 0;
    }
    if (m == 1) {
      curve_by_id(cu, fwd->curve_id)->flag |= CU_SHEET_CURVE_CLOSED;
    }
    make_share(cu, ob, fwd, rev);
  }
  return high->face_id;
}

static bool imprint_periodic_pair(Object *ob,
                                  const int nu_index,
                                  const Vector<float> &pts_a,
                                  const Vector<float> &pts_b)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  Nurb *nu = nurb_at(cu, nu_index);
  if (nu == nullptr || (nu->flagu & CU_NURB_CYCLIC) == 0 ||
      (nu->flagv & CU_NURB_CYCLIC) == 0)
  {
    return false;
  }
  CurveSheetFace *src = nullptr;
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index) {
      if (src != nullptr) {
        return false;
      }
      src = &face;
    }
  }
  if (src == nullptr) {
    return false;
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.nu_index == nu_index) {
      return false;
    }
  }
  struct Ring {
    Vector<float3> co;
    Vector<float> uv;
    float across = 0.0f;
  };
  auto make_ring = [&](const Vector<float> &pts, Ring &ring, int &r_winding) {
    const int count = int(pts.size() / 3);
    if (count < 8) {
      return false;
    }
    float2 seed(0.5f);
    for (int i = 0; i < count; i++) {
      const float3 p(&pts[int64_t(i) * 3]);
      float2 uv;
      project_point(nu, p, i == 0 ? nullptr : &seed, sheet_sample_tol(cu), uv);
      ring.co.append(p);
      ring.uv.append(uv.x);
      ring.uv.append(uv.y);
      seed = uv;
    }
    r_winding = ring_winding_axis(nu, ring.uv);
    if (r_winding < 0) {
      return false;
    }
    if (r_winding >= 2) {
      r_winding -= 2;
      std::reverse(ring.co.begin(), ring.co.end());
      ring.uv.clear();
      seed = float2(0.5f);
      for (int i = 0; i < ring.co.size(); i++) {
        float2 uv;
        project_point(nu,
                      ring.co[i],
                      i == 0 ? nullptr : &seed,
                      sheet_sample_tol(cu),
                      uv);
        ring.uv.append(uv.x);
        ring.uv.append(uv.y);
        seed = uv;
      }
    }
    const int across_axis = 1 - r_winding;
    for (int i = across_axis; i < ring.uv.size(); i += 2) {
      ring.across += ring.uv[i];
    }
    ring.across /= float(count);
    ring.across -= floorf(ring.across);
    return true;
  };
  Ring a, b;
  int winding_a = -1, winding_b = -1;
  if (!make_ring(pts_a, a, winding_a) || !make_ring(pts_b, b, winding_b) ||
      winding_a != winding_b || fabsf(a.across - b.across) < 1.0e-4f)
  {
    return false;
  }
  Ring *low = &a, *high = &b;
  if (low->across > high->across) {
    std::swap(low, high);
  }
  CurveSheetLoop *middle_outer = nullptr;
  for (CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id == src->face_id && loop.kind == CU_SHEET_LOOP_OUTER) {
      middle_outer = &loop;
      break;
    }
  }
  if (middle_outer == nullptr) {
    return false;
  }
  CurveSheetLoop *middle_hole = MEM_callocN<CurveSheetLoop>("CurveSheetPeriodicHole");
  middle_hole->loop_id = sheet_id(cu);
  middle_hole->face_id = src->face_id;
  middle_hole->kind = CU_SHEET_LOOP_HOLE;
  BLI_addtail(&cu->sheet_loops, middle_hole);
  CurveSheetFace *outside = MEM_callocN<CurveSheetFace>("CurveSheetPeriodicOutside");
  outside->face_id = sheet_id(cu);
  sheet_delta_link(cu, src->face_id, outside->face_id, SREL_SPLIT);
  outside->nu_index = src->nu_index;
  outside->tolerance = src->tolerance;
  outside->carrier_id = src->carrier_id;
  outside->sense = src->sense;
  outside->role = src->role;
  BLI_addtail(&cu->sheet_faces, outside);
  CurveSheetLoop *outside_outer = MEM_callocN<CurveSheetLoop>("CurveSheetPeriodicOuter");
  outside_outer->loop_id = sheet_id(cu);
  outside_outer->face_id = outside->face_id;
  outside_outer->kind = CU_SHEET_LOOP_OUTER;
  BLI_addtail(&cu->sheet_loops, outside_outer);
  CurveSheetLoop *outside_hole = MEM_callocN<CurveSheetLoop>("CurveSheetPeriodicHole");
  outside_hole->loop_id = sheet_id(cu);
  outside_hole->face_id = outside->face_id;
  outside_hole->kind = CU_SHEET_LOOP_HOLE;
  BLI_addtail(&cu->sheet_loops, outside_hole);
  auto add_ring = [&](Ring &ring,
                      CurveSheetLoop *forward_loop,
                      CurveSheetFace *forward_face,
                      CurveSheetLoop *reverse_loop,
                      CurveSheetFace *reverse_face)
  {
    const int vert = vert_new(cu, ring.co.first())->vert_id;
    CurveSheetEdge *forward = make_span_edge(
        cu, forward_loop->loop_id, forward_face->face_id, nu_index, vert, vert, 0);
    CurveSheetEdge *reverse = make_span_edge(
        cu, reverse_loop->loop_id, reverse_face->face_id, nu_index, vert, vert, 0);
    imprint_curve(cu, nu, ring.co, forward, reverse);
    curve_by_id(cu, forward->curve_id)->flag |= CU_SHEET_CURVE_CLOSED;
    make_share(cu, ob, forward, reverse);
  };
  add_ring(*low, middle_outer, src, outside_hole, outside);
  add_ring(*high, outside_outer, outside, middle_hole, src);
  sheet_order_loops(cu);
  return true;
}

static int imprint_closed(Object *ob,
                          int face_id,
                          const Vector<float> &pts,
                          const Span<int> breaks,
                          const Span<int> point_vertex_ids = {},
                          SheetIntersectionTable *table = nullptr,
                          const Span<SheetIntersectionUse> segment_uses = {},
                          const bool source_breaks = false)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *src = face_by_id(cu, face_id);
  if (src == nullptr || pts.size() < 9) {
    return 0;
  }
  Nurb *nu = nurb_at(cu, src->nu_index);
  const int count = int(pts.size() / 3);
  /* One vertex where the ring is split, or one where it starts when it is not. */
  Vector<int> at = imprint_split_points(pts, breaks, true, !source_breaks);
  if (at.is_empty()) {
    at.append(0);
  }
  /* An unkeyed corner match establishes identity, not a modeling-distance weld. A close
   * inset ring must retain its own vertex even if the document tolerance exceeds its gap. */
  const float identity_tolerance = sheet_vertex_identity_tol(cu);
  Vector<int> verts;
  for (const int i : at) {
    int vertex_id = 0;
    if (point_vertex_ids.size() == count) {
      vertex_id = point_vertex_ids[i];
    }
    const float3 point(&pts[int64_t(i) * 3]);
    if (vertex_id != 0) {
      const CurveSheetVertex *vertex = vert_by_id(cu, vertex_id);
      if (vertex == nullptr || math::distance(float3(vertex->co), point) > sheet_tol_of(cu)) {
        return 0;
      }
    }
    else {
      /* A closed press may meet an existing corner of this face (for example a
       * circle clipped by an earlier bevel). Keep that boundary identity instead
       * of creating a coincident used vertex. Never weld to unrelated faces or
       * choose between distinct periodic seam identities by proximity. */
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id != face_id) {
          continue;
        }
        for (const int id : {edge.vert_a_id, edge.vert_b_id}) {
          const CurveSheetVertex *vertex = vert_by_id(cu, id);
          const float tolerance = vertex && vertex->tol > 0.0 ?
                                      std::min(sheet_tol_of(cu), float(vertex->tol)) :
                                      sheet_tol_of(cu);
          if (vertex && math::distance(float3(vertex->co), point) <=
                            std::min(tolerance * 0.5f, identity_tolerance))
          {
            if (vertex_id != 0 && vertex_id != id) {
              return 0;
            }
            vertex_id = id;
          }
        }
      }
      if (vertex_id == 0) {
        vertex_id = vert_new(cu, point)->vert_id;
      }
    }
    verts.append(vertex_id);
  }
  for (int i = 0; i < verts.size(); i++) {
    if (verts.size() > 1 && verts[i] == verts[(i + 1) % verts.size()]) {
      return 0;
    }
  }
  Vector<float> ring_pts(pts);
  for (int k = 0; k < at.size(); k++) {
    const CurveSheetVertex *vertex = vert_by_id(cu, verts[k]);
    if (vertex == nullptr) {
      return 0;
    }
    copy_v3_v3(&ring_pts[int64_t(at[k]) * 3], vertex->co);
  }
  Vector<float> uv;
  if (!segment_uses.is_empty()) {
    if (!sheet_intersection_path_uv(table, segment_uses, count, src->nu_index, uv)) {
      return 0;
    }
  }
  else {
    for (int i = 0; i < count; i++) {
      if (nu == nullptr) {
        continue;
      }
      float u = 0.0f, v = 0.0f, d = 0.0f;
      project_to_nurb(nu, &ring_pts[int64_t(i) * 3], u, v, d);
      uv.append(u);
      uv.append(v);
    }
  }
  /* Each sample from the one before: on its own a sample near the seam of a closed carrier
   * can land on the far side, and a ring around the carrier then seems not to go round. */
  if (nu != nullptr && is_face_nurb(nu)) {
    Vector<float> seeded;
    const float stol = sheet_sample_tol(cu);
    float2 seed(uv[0], uv[1]);
    for (int i = 0; i < count; i++) {
      float2 r;
      if (segment_uses.is_empty()) {
        project_point(nu, float3(&ring_pts[int64_t(i) * 3]), &seed, stol, r);
      }
      else {
        r = float2(&uv[int64_t(i) * 2]);
      }
      seeded.append(r.x);
      seeded.append(r.y);
      seed = r;
    }
    const int winding = ring_winding_axis(nu, seeded);
    if (winding >= 0) {
      const int pcurve = sheet_pcurve(cu, ob, nu, seeded);
      return imprint_belt(
          ob, src, nu, ring_pts, seeded, at, verts, pcurve, winding, table, segment_uses);
    }
  }
  const int pcurve = sheet_pcurve(cu, ob, nu, uv);
  CurveSheetFace *inner = MEM_callocN<CurveSheetFace>("CurveSheetInner");
  inner->face_id = sheet_id(cu);
  sheet_delta_link(cu, src->face_id, inner->face_id, SREL_SPLIT);
  inner->nu_index = src->nu_index;
  inner->tolerance = src->tolerance;
  inner->carrier_id = src->carrier_id;
  inner->sense = src->sense;
  inner->role = src->role;
  BLI_addtail(&cu->sheet_faces, inner);
  CurveSheetLoop *outer = MEM_callocN<CurveSheetLoop>("CurveSheetInnerLoop");
  outer->loop_id = sheet_id(cu);
  outer->face_id = inner->face_id;
  outer->kind = CU_SHEET_LOOP_OUTER;
  BLI_addtail(&cu->sheet_loops, outer);
  /* A hole the face already had inside the ring is a hole of the inner face now: a bore whose
   * top or bottom is cut by a circle around it (the wall grown past its chamfer). */
  Vector<float2> ring_uv;
  for (int i = 0; i + 1 < uv.size(); i += 2) {
    ring_uv.append(float2(uv[i], uv[i + 1]));
  }
  for (CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id != src->face_id || loop.kind != CU_SHEET_LOOP_HOLE || ring_uv.size() < 3) {
      continue;
    }
    Vector<CurveSheetEdge *> edges = edges_of_loop(cu, loop.loop_id);
    Vector<float2> samples;
    if (edges.is_empty() || !coedge_uv(cu, edges.first(), samples) || samples.is_empty()) {
      continue;
    }
    if (!uv_in_polygon(ring_uv, samples[samples.size() / 2])) {
      continue;
    }
    loop.face_id = inner->face_id;
    for (CurveSheetEdge *edge : edges) {
      edge->face_id = inner->face_id;
    }
  }
  CurveSheetLoop *hole = MEM_callocN<CurveSheetLoop>("CurveSheetHole");
  hole->loop_id = sheet_id(cu);
  hole->face_id = src->face_id;
  hole->kind = CU_SHEET_LOOP_HOLE;
  BLI_addtail(&cu->sheet_loops, hole);
  const int m = int(at.size());
  for (int k = 0; k < m; k++) {
    const int i0 = at[k];
    const int i1 = at[(k + 1) % m];
    CurveSheetEdge *fwd = make_span_edge(cu,
                                         outer->loop_id,
                                         inner->face_id,
                                         inner->nu_index,
                                         verts[k],
                                         verts[(k + 1) % m],
                                         pcurve);
    CurveSheetEdge *rev = make_span_edge(cu,
                                         hole->loop_id,
                                         src->face_id,
                                         src->nu_index,
                                         verts[(k + 1) % m],
                                         verts[k],
                                         pcurve);
    fwd->loop_order = k;
    rev->loop_order = m - 1 - k;
    Vector<float3> seg;
    for (int i = i0;; i = (i + 1) % count) {
      seg.append(float3(&ring_pts[int64_t(i) * 3]));
      if (i == i1 && seg.size() > 1) {
        break;
      }
    }
    if (!imprint_curve(cu, nu, seg, fwd, rev, table, segment_uses, i0, i1)) {
      return 0;
    }
    if (m == 1) {
      curve_by_id(cu, fwd->curve_id)->flag |= CU_SHEET_CURVE_CLOSED;
    }
    make_share(cu, ob, fwd, rev);
  }
  return inner->face_id;
}
