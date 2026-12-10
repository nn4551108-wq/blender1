/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: region-probe.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

void world_points_to_local(Object *ob, const EdSSIResult *ssi, Vector<float> &pts)
{
  float mat[4][4], inv[4][4];
  BKE_object_to_mat4(ob, mat);
  if (!invert_m4_m4(inv, mat)) {
    unit_m4(inv);
  }
  for (int i = 0; i < ssi->count; i++) {
    float p[3];
    copy_v3_v3(p, ssi->points[i].co);
    mul_m4_v3(inv, p);
    pts.append(p[0]);
    pts.append(p[1]);
    pts.append(p[2]);
  }
}

/**
 * A point on the face itself, for inside tests against another body: of a grid of
 * points on the carrier, the one inside the face's loops that is farthest from every
 * curve of the face. Works for faces whose outline has no area in UV, such as a
 * closed wall bounded by two rails.
 */
void face_inside_point(Curve *cu, int face_id, float co[3])
{
  const CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (nu == nullptr || !is_face_nurb(nu)) {
    face_inside_point_scan(cu, face_id, co);
    return;
  }
  NurbRegion region;
  region_add_face(cu, region, face_id);
  Vector<const CurveSheetCurve *> curves;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face_id) {
      if (const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id)) {
        curves.append(curve);
      }
    }
  }
  /* The grid is refined around the best point found, so a face that is a narrow
   * sliver of its carrier still gets a point well inside it. */
  float best = -1.0f;
  float2 best_uv(0.5f);
  auto try_uv = [&](const float2 &uv) {
    if (uv.x < 0.0f || uv.x > 1.0f || uv.y < 0.0f || uv.y > 1.0f || !region_contains(region, uv)) {
      return;
    }
    float p[3];
    sheet_face_point(nu, uv.x, uv.y, p);
    float clear = 1.0e30f;
    for (const CurveSheetCurve *curve : curves) {
      int seg;
      float f;
      clear = std::min(clear, curve_closest(curve, float3(p), seg, f));
    }
    if (clear > best) {
      best = clear;
      best_uv = uv;
      copy_v3_v3(co, p);
    }
  };
  constexpr int N = 15;
  for (int j = 0; j < N; j++) {
    for (int i = 0; i < N; i++) {
      try_uv(float2((float(i) + 0.5f) / N, (float(j) + 0.5f) / N));
    }
  }
  /* Points inside a small face fall between the grid points: look at the samples of
   * its own loop, stepped a little inward, as candidates too. */
  for (const Vector<float2> &poly : region.faces.first().outer) {
    float2 c(0.0f);
    for (const float2 &p : poly) {
      c += p;
    }
    if (!poly.is_empty()) {
      c /= float(poly.size());
      try_uv(c);
      for (const float2 &p : poly) {
        try_uv(math::interpolate(p, c, 0.25f));
        try_uv(math::interpolate(p, c, 0.5f));
      }
    }
  }
  float win = 1.0f / N;
  for (int level = 0; level < 4 && best >= 0.0f; level++) {
    const float2 centre = best_uv;
    for (int j = -2; j <= 2; j++) {
      for (int i = -2; i <= 2; i++) {
        try_uv(centre + float2(i, j) * (win * 0.5f));
      }
    }
    win *= 0.5f;
  }
  if (best < 0.0f) {
    face_inside_point_scan(cu, face_id, co);
  }
}

/** The old inside point: the middle of the widest run of a scanline through the outline. */
static void face_inside_point_scan(Curve *cu, int face_id, float co[3])
{
  const CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  bool whole = false;
  Vector<int> ids;
  ids.append(face_id);
  const Vector<Vector<float>> loops = (nu != nullptr) ? carrier_outline(cu, nu, ids, &whole) :
                                                        Vector<Vector<float>>();
  const Vector<float> *outline = nullptr;
  for (const Vector<float> &loop : loops) {
    if (outline == nullptr || uv_loop_area(loop) > uv_loop_area(*outline)) {
      outline = &loop;
    }
  }
  if (outline == nullptr || nu->knotsu == nullptr || nu->knotsv == nullptr) {
    face_centroid(cu, face_id, co);
    return;
  }
  const int n = int(outline->size() / 2);
  float vmin = 1.0e30f, vmax = -1.0e30f;
  for (int i = 0; i < n; i++) {
    vmin = std::min(vmin, (*outline)[i * 2 + 1]);
    vmax = std::max(vmax, (*outline)[i * 2 + 1]);
  }
  /* The outline has no holes. A point in the middle of a face with a slot cut
   * out of it lands in the slot, so the scanline also crosses the hole edges.
   * Hole edges are not stored in loop order, but the crossing parity of a closed
   * boundary does not depend on order, so each edge is crossed on its own. */
  Vector<Vector<float>> hole_parts;
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id != face_id || loop.kind != CU_SHEET_LOOP_HOLE) {
      continue;
    }
    for (CurveSheetEdge *edge : edges_of_loop(cu, loop.loop_id)) {
      Vector<float> part;
      edge_to_uv(cu, nu, edge, part);
      if (part.size() >= 4) {
        hole_parts.append(std::move(part));
      }
    }
  }
  auto cross_open = [](const Vector<float> &poly, const float v, Vector<float> &xs) {
    for (int i = 0; i + 3 < int(poly.size()); i += 2) {
      const float ui = poly[i], vi = poly[i + 1];
      const float uj = poly[i + 2], vj = poly[i + 3];
      if ((vi > v) != (vj > v)) {
        xs.append(ui + (v - vi) / (vj - vi) * (uj - ui));
      }
    }
  };
  float best_u = -1.0f, best_v = 0.0f, best_w = 0.0f;
  for (const float f : {0.5f, 0.3f, 0.7f, 0.15f, 0.85f}) {
    const float v = vmin + f * (vmax - vmin);
    Vector<float> xs;
    for (int i = 0, j = n - 1; i < n; j = i++) {
      const float ui = (*outline)[i * 2], vi = (*outline)[i * 2 + 1];
      const float uj = (*outline)[j * 2], vj = (*outline)[j * 2 + 1];
      if ((vi > v) != (vj > v)) {
        xs.append(ui + (v - vi) / (vj - vi) * (uj - ui));
      }
    }
    for (const Vector<float> &part : hole_parts) {
      cross_open(part, v, xs);
    }
    std::sort(xs.begin(), xs.end());
    for (int k = 0; k + 1 < xs.size(); k += 2) {
      if (xs[k + 1] - xs[k] > best_w) {
        best_w = xs[k + 1] - xs[k];
        best_u = 0.5f * (xs[k] + xs[k + 1]);
        best_v = v;
      }
    }
  }
  if (best_u < 0.0f) {
    face_centroid(cu, face_id, co);
    return;
  }
  float umin, umax, kvmin, kvmax;
  BKE_nurbs_domain(nu, &umin, &umax, &kvmin, &kvmax);
  float du[3], dv[3], duu[3], duv[3], dvv[3];
  BKE_nurb_eval_surface(nu,
                        umin + best_u * (umax - umin),
                        kvmin + best_v * (kvmax - kvmin),
                        co,
                        du,
                        dv,
                        duu,
                        duv,
                        dvv);
}

void face_centroid(Curve *cu, int face_id, float co[3])
{
  zero_v3(co);
  int n = 0;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    /* The samples of the curves, not just the coedge starts: a face bounded by one
     * closed coedge has a single start. The last sample is the next coedge start. */
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (curve != nullptr && curve->co_num >= 2) {
      for (int i = 0; i + 1 < curve->co_num; i++) {
        add_v3_v3(co, &curve->co[size_t(i) * 3]);
        n++;
      }
      continue;
    }
    add_v3_v3(co, edge.a);
    n++;
  }
  if (n > 0) {
    mul_v3_fl(co, 1.0f / float(n));
  }
}

/**
 * The coedges of a loop as the closed chains they walk, each from its start vertex back to it.
 * A loop record can hold more than one: the uncut rim a periodic face keeps on its outer loop
 * next to the cut, like the end circle of a bore. `loop_order` sorts the record, not the chains,
 * so a rim moved into the loop can sit between two coedges of the cut. A chain continues with
 * the next coedge in that order when it starts where the last one ended, else with any unused
 * one that does. Without vertex ids the order is the only walk there is.
 */
static Vector<Vector<CurveSheetEdge *>> loop_coedge_chains(Curve *cu, const int loop_id)
{
  const Vector<CurveSheetEdge *> edges = edges_of_loop(cu, loop_id);
  Vector<Vector<CurveSheetEdge *>> chains;
  for (const CurveSheetEdge *edge : edges) {
    if (edge->vert_a_id == 0 || edge->vert_b_id == 0) {
      chains.append(edges);
      return chains;
    }
  }
  Vector<bool> used(edges.size(), false);
  for (int first = 0; first < edges.size(); first++) {
    if (used[first]) {
      continue;
    }
    Vector<CurveSheetEdge *> chain;
    int at = first;
    while (at >= 0) {
      used[at] = true;
      chain.append(edges[at]);
      const int end = edges[at]->vert_b_id;
      if (end == chain.first()->vert_a_id) {
        break;
      }
      int next = -1;
      for (int k = 1; k <= edges.size() && next < 0; k++) {
        const int candidate = (at + k) % int(edges.size());
        if (!used[candidate] && edges[candidate]->vert_a_id == end) {
          next = candidate;
        }
      }
      at = next;
    }
    chains.append(std::move(chain));
  }
  return chains;
}

void region_add_face(Curve *cu, NurbRegion &region, const int face_id)
{
  NurbRegion::Face face;
  /* Chains that wind once around a closed direction: the axis, the mean parameter across it,
   * and whether the chain is a hole loop. */
  struct Winding {
    int axis;
    float at;
    bool hole;
  };
  Vector<Winding> windings;
  const CurveSheetFace *f = face_by_id(cu, face_id);
  if (const Nurb *nu = (f != nullptr) ? nurb_at(cu, f->nu_index) : nullptr) {
    face.cyclic[0] = (nu->flagu & CU_NURB_CYCLIC) != 0;
    face.cyclic[1] = (nu->flagv & CU_NURB_CYCLIC) != 0;
  }
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id != face_id) {
      continue;
    }
    bool sides_only = true;
    for (const CurveSheetEdge *edge : edges_of_loop(cu, loop.loop_id)) {
      sides_only &= edge->side >= 0;
    }
    const bool rectangle = sides_only && loop.kind != CU_SHEET_LOOP_HOLE;
    if (!rectangle) {
      /* The face is not the whole domain once any loop is a hole or an imprint. */
      region.whole = false;
    }
    else {
      /* The parameter sides bound the whole parameter rectangle, also where the carrier is
       * closed and they only run along two of its sides. A trimmed face still uses that
       * rectangle for this loop: the two rails of a cylinder have no area of their own.
       * Their chains still say whether the loop winds. */
      face.outer.append(
          {float2(0.0f, 0.0f), float2(1.0f, 0.0f), float2(1.0f, 1.0f), float2(0.0f, 1.0f)});
    }
    for (const Vector<CurveSheetEdge *> &chain : loop_coedge_chains(cu, loop.loop_id)) {
      Vector<float2> poly;
      for (const CurveSheetEdge *edge : chain) {
        Vector<float2> uv;
        if (coedge_uv(cu, edge, uv)) {
          poly.extend(uv);
        }
      }
      /* Across the seam of a closed carrier the samples jump by a turn: each one is taken the
       * turn closest to the one before. */
      for (int i = 1; i < poly.size(); i++) {
        for (int axis = 0; axis < 2; axis++) {
          if (face.cyclic[axis]) {
            poly[i][axis] -= floorf(poly[i][axis] - poly[i - 1][axis] + 0.5f);
          }
        }
      }
      /* A short loop that closes across the seam still has its first sample on the other
       * branch. A loop that already covers most of a turn is left as it was unwrapped. */
      if (poly.size() >= 3) {
        for (int axis = 0; axis < 2; axis++) {
          if (!face.cyclic[axis]) {
            continue;
          }
          float lo = poly[0][axis];
          float hi = lo;
          for (const float2 &p : poly) {
            lo = std::min(lo, p[axis]);
            hi = std::max(hi, p[axis]);
          }
          const float gap = fabsf(poly[0][axis] - poly.last()[axis]);
          if (hi - lo < 0.75f && gap > 0.5f) {
            poly[0][axis] += floorf(poly.last()[axis] - poly[0][axis] + 0.5f);
            for (int i = 1; i < poly.size(); i++) {
              poly[i][axis] -= floorf(poly[i][axis] - poly[i - 1][axis] + 0.5f);
            }
          }
        }
      }
      if (poly.size() >= 3) {
        for (int axis = 0; axis < 2; axis++) {
          if (!face.cyclic[axis]) {
            continue;
          }
          double turns = 0.0;
          double across = 0.0;
          for (int i = 0; i < poly.size(); i++) {
            double step = double(poly[(i + 1) % poly.size()][axis]) - poly[i][axis];
            step -= std::round(step);
            turns += step;
            across += poly[i][1 - axis];
          }
          if (std::fabs(std::fabs(turns) - 1.0) < 0.25) {
            float at = float(across / poly.size());
            at -= floorf(at);
            windings.append({axis, at, loop.kind == CU_SHEET_LOOP_HOLE});
            break;
          }
        }
      }
      face.rings.append(poly);
      if (loop.kind == CU_SHEET_LOOP_HOLE) {
        face.holes.append(std::move(poly));
      }
      else if (!rectangle) {
        face.outer.append(std::move(poly));
      }
    }
  }
  /* Two chains winding around the same direction bound a band. Across a direction that is
   * not closed the inside test counts crossings of every chain, so it does not matter which
   * loop records hold them. Across a closed direction it reads which side is the outer one,
   * and only an outer loop and a hole say that. */
  if (windings.size() == 2 && windings[0].axis == windings[1].axis) {
    const int axis = windings[0].axis;
    const bool one_hole = windings[0].hole != windings[1].hole;
    if (one_hole || !face.cyclic[1 - axis]) {
      const int outer = windings[0].hole ? 1 : 0;
      face.band_axis = axis;
      face.band_outer = windings[outer].at;
      face.band_hole = windings[1 - outer].at;
    }
  }
  region.faces.append(std::move(face));
}

/** Hit of the ray on triangle `a b c`, with the barycentric weights of `b` and `c`. */
bool ray_triangle_uv(const float orig[3],
                            const float dir[3],
                            const float a[3],
                            const float b[3],
                            const float c[3],
                            float *r_t,
                            float *r_ndot,
                            float *r_wb,
                            float *r_wc)
{
  float ab[3], ac[3], pvec[3], tvec[3], qvec[3];
  sub_v3_v3v3(ab, b, a);
  sub_v3_v3v3(ac, c, a);
  cross_v3_v3v3(pvec, dir, ac);
  const float det = dot_v3v3(ab, pvec);
  *r_ndot = det;
  if (fabsf(det) < 1.0e-12f) {
    return false;
  }
  const float inv = 1.0f / det;
  sub_v3_v3v3(tvec, orig, a);
  const float u = dot_v3v3(tvec, pvec) * inv;
  if (u < 0.0f || u > 1.0f) {
    return false;
  }
  cross_v3_v3v3(qvec, tvec, ab);
  const float v = dot_v3v3(dir, qvec) * inv;
  if (v < 0.0f || u + v > 1.0f) {
    return false;
  }
  const float t = dot_v3v3(ac, qvec) * inv;
  if (t <= 1.0e-4f) {
    return false;
  }
  *r_t = t;
  *r_wb = u;
  *r_wc = v;
  return true;
}

/**
 * Times at which the ray crosses the part of the carrier its faces cover. The surface
 * is a grid of triangles fine enough for a round side, and a hit outside the loops of
 * the faces (on the trimmed away part of a cap) does not count.
 */
static void nurb_ray_hit_times_region(Nurb *nu,
                                      const NurbRegion &region,
                                      const float orig[3],
                                      const float dir[3],
                                      Vector<float> &times)
{
  if (nu == nullptr || nu->bp == nullptr) {
    return;
  }
  const bool bilinear = nu->pntsu == 2 && nu->pntsv == 2;
  const int nu_n = bilinear ? 1 : std::clamp(4 * std::max(nu->pntsu, nu->pntsv), 12, 32);
  const int nv_n = nu_n;
  Array<float3> grid((nu_n + 1) * (nv_n + 1));
  for (int j = 0; j <= nv_n; j++) {
    for (int i = 0; i <= nu_n; i++) {
      sheet_face_point(nu, float(i) / float(nu_n), float(j) / float(nv_n), grid[j * (nu_n + 1) + i]);
    }
  }
  for (int j = 0; j < nv_n; j++) {
    for (int i = 0; i < nu_n; i++) {
      const float3 &p00 = grid[j * (nu_n + 1) + i];
      const float3 &p10 = grid[j * (nu_n + 1) + i + 1];
      const float3 &p01 = grid[(j + 1) * (nu_n + 1) + i];
      const float3 &p11 = grid[(j + 1) * (nu_n + 1) + i + 1];
      const float2 u00(float(i) / nu_n, float(j) / nv_n);
      const float2 u10(float(i + 1) / nu_n, float(j) / nv_n);
      const float2 u01(float(i) / nu_n, float(j + 1) / nv_n);
      const float2 u11(float(i + 1) / nu_n, float(j + 1) / nv_n);
      float t = 0.0f, nd = 0.0f, wb = 0.0f, wc = 0.0f;
      if (ray_triangle_uv(orig, dir, p00, p10, p11, &t, &nd, &wb, &wc) && fabsf(nd) >= 1.0e-6f) {
        const float2 uv = u00 * (1.0f - wb - wc) + u10 * wb + u11 * wc;
        if (region_contains(region, uv)) {
          times.append(t);
        }
      }
      if (ray_triangle_uv(orig, dir, p00, p11, p01, &t, &nd, &wb, &wc) && fabsf(nd) >= 1.0e-6f) {
        const float2 uv = u00 * (1.0f - wb - wc) + u11 * wb + u01 * wc;
        if (region_contains(region, uv)) {
          times.append(t);
        }
      }
    }
  }
}

/**
 * Inside test against a body: the crossings of three rays with the parts of its
 * carriers that its faces cover, majority vote.
 */
bool body_contains(Curve *cu, const Vector<int> &nus, const float co[3])
{
  const float dirs[3][3] = {
      {1.0f, 0.17f, 0.03f},
      {0.13f, 1.0f, 0.21f},
      {-0.19f, 0.07f, 1.0f},
  };
  Vector<NurbRegion> regions;
  for (const int index : nus) {
    regions.append(nurb_region(cu, index));
  }
  int votes = 0;
  for (int i = 0; i < 3; i++) {
    float dir[3];
    normalize_v3_v3(dir, dirs[i]);
    float orig[3];
    copy_v3_v3(orig, co);
    madd_v3_v3fl(orig, dir, 1.0e-3f);
    Vector<float> times;
    for (int k = 0; k < nus.size(); k++) {
      nurb_ray_hit_times_region(nurb_at(cu, nus[k]), regions[k], orig, dir, times);
    }
    std::sort(times.begin(), times.end());
    /* Neighboring triangles of one surface can both report the same crossing. */
    int hits = 0;
    float last = -1.0e20f;
    for (const float t : times) {
      if (t - last > 1.0e-4f) {
        hits++;
        last = t;
      }
    }
    if (hits % 2 == 1) {
      votes++;
    }
  }
  return votes >= 2;
}

/**
 * Every part of `face_id` lies in `body`: points along its edges, a little in toward a point
 * inside it, are all in. Edges on the surface of the body do not count against it.
 */
static bool face_within_body(Curve *cu, const int face_id, const Vector<int> &body)
{
  float co[3];
  face_inside_point(cu, face_id, co);
  const float probe = std::max(4.0f * sheet_tol_of(cu), 1.0e-3f);
  Vector<float3> pts;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id || !coedge_points(cu, &edge, pts)) {
      continue;
    }
    for (int k = 0; k < 5; k++) {
      const float3 p = pts[int64_t(k) * (pts.size() - 1) / 4];
      const float3 to = float3(co) - p;
      const float len = math::length(to);
      if (len <= probe) {
        continue;
      }
      if (!body_contains(cu, body, p + to * (probe / len))) {
        return false;
      }
    }
  }
  return true;
}
