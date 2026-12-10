/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: uv-trim-sync.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

static void clear_sheet_trims(Nurb *nu)
{
  if (nu == nullptr) {
    return;
  }
  for (NurbTrim &nt_ref : listbase_typed<NurbTrim>(nu->trims).items_mutable()) {
    NurbTrim *nt = &nt_ref;
    if ((nt->flag & CU_TRIM_FROM_SHEET) == 0) {
      continue;
    }
    BLI_remlink(&nu->trims, nt);
    BKE_nurbList_free(&nt->nurb_list);
    MEM_freeN(nt);
  }
}

/**
 * A sheet trim is the polyline through the boundary samples, not a fit: the samples
 * are where the faces on either side meet, so the trim has to pass through them.
 */
static void write_sheet_trim(Nurb *nu, const Vector<float> &uv, int trim_type)
{
  /* The trimmed mesh clips a grid of the same size as #BKE_nurb_compute_trimmed_UV_mesh. A
   * trim edge that runs right along an inner grid line leaves T-junctions there that the
   * seam weld cannot close, so samples on such a line move off it by a hair. The weld puts
   * the boundary back on the shared curve. */
  const int spans[2] = {
      std::max((nu->flagu & CU_NURB_CYCLIC) ? nu->pntsu : nu->pntsu - nu->orderu + 1, 1),
      std::max((nu->flagv & CU_NURB_CYCLIC) ? nu->pntsv : nu->pntsv - nu->orderv + 1, 1),
  };
  const int grid[2] = {spans[0] * std::max(int(nu->resolu), 1),
                       spans[1] * std::max(int(nu->resolv), 1)};
  auto off_grid = [&](float x, const int axis) {
    const float g = x * float(grid[axis]);
    const float k = roundf(g);
    if (k > 0.5f && k < float(grid[axis]) - 0.5f && fabsf(g - k) < 1.0e-4f) {
      x = (k + 2.0e-4f) / float(grid[axis]);
    }
    return x;
  };
  Vector<float3> pts;
  for (int i = 0; i + 1 < int(uv.size()); i += 2) {
    const float3 co(off_grid(uv[i], 0), off_grid(uv[i + 1], 1), 0.0f);
    if (pts.is_empty() || math::distance(pts.last(), co) > 1.0e-7f) {
      pts.append(co);
    }
  }
  /* The loop closes on its own. A last sample that repeats the first up to the noise of the
   * projections would be a span of no length, which a rebuild reads as a second edge. */
  while (pts.size() > 1 && math::distance(pts.first(), pts.last()) <= 1.0e-5f) {
    pts.remove_last();
  }
  if (pts.size() < 3) {
    return;
  }
  Nurb *cnu = bke::nurbs_fit::polyline_curve(pts, true);
  if (cnu == nullptr) {
    return;
  }
  /* One sample per span: the trim tessellation then visits exactly these points. */
  cnu->resolu = 1;
  NurbTrim *nt = MEM_callocN<NurbTrim>("SheetTrimLoop");
  BLI_listbase_clear(&nt->nurb_list);
  nt->type = short(trim_type);
  nt->parent_nurb = nu;
  nt->flag = CU_TRIM_FROM_SHEET;
  BLI_addtail(&nt->nurb_list, cnu);
  BLI_addtail(&nu->trims, nt);
}

static void side_uv_at(int side, float t, float &u, float &v)
{
  switch (side) {
    case CU_SHEET_SIDE_U1:
      u = 1.0f;
      v = t;
      break;
    case CU_SHEET_SIDE_V1:
      u = 1.0f - t;
      v = 1.0f;
      break;
    case CU_SHEET_SIDE_U0:
      u = 0.0f;
      v = 1.0f - t;
      break;
    default:
      u = t;
      v = 0.0f;
      break;
  }
}

static void append_uv(Vector<float> &uv, float u, float v)
{
  if (uv.size() >= 2) {
    const float du = u - uv[uv.size() - 2];
    const float dv = v - uv[uv.size() - 1];
    if (du * du + dv * dv < 1.0e-8f) {
      return;
    }
  }
  uv.append(u);
  uv.append(v);
}

/**
 * UV samples of one sheet edge on its carrier: the samples of its curve when it has
 * one, otherwise the side span or the projected imprint.
 */
static void edge_to_uv(Curve *cu, Nurb *nu, const CurveSheetEdge *edge, Vector<float> &uv)
{
  Vector<float2> on_curve;
  if (nurb_index(cu, nu) == edge->nu_index && coedge_uv(cu, edge, on_curve)) {
    for (const float2 &p : on_curve) {
      append_uv(uv, p.x, p.y);
    }
    return;
  }
  if (edge->side >= 0) {
    float t0 = 0.0f, t1 = 1.0f;
    edge_span(edge, &t0, &t1);
    for (int k = 0; k < 4; k++) {
      const float t = t0 + (t1 - t0) * float(k) / 3.0f;
      float u = 0.0f, v = 0.0f;
      side_uv_at(edge->side, t, u, v);
      append_uv(uv, u, v);
    }
    return;
  }
  float u = 0.0f, v = 0.0f, d = 0.0f;
  if (nu != nullptr) {
    project_to_nurb(nu, edge->a, u, v, d);
    append_uv(uv, u, v);
    float mid[3];
    mid_v3_v3v3(mid, edge->a, edge->b);
    project_to_nurb(nu, mid, u, v, d);
    append_uv(uv, u, v);
    project_to_nurb(nu, edge->b, u, v, d);
    append_uv(uv, u, v);
  }
}

/**
 * On the seam of a closed carrier a point is at 0 and at 1. An edge that runs along the seam,
 * as where a cut halves the wall of a hole, has its samples at either; in a loop they belong
 * at the end the loop comes from, or the trim jumps across the whole face.
 */
static void loop_uv_onto_seam_side(const Nurb *nu, Vector<float> &uv)
{
  if (nu == nullptr || uv.size() < 4) {
    return;
  }
  const float eps = 1.0e-4f;
  const int n = int(uv.size() / 2);
  for (int axis = 0; axis < 2; axis++) {
    if (((axis == 0 ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) == 0) {
      continue;
    }
    auto on_seam = [&](const float x) { return x <= eps || x >= 1.0f - eps; };
    /* Start from a point off the seam, so there is a side to follow. */
    int start = -1;
    for (int i = 0; i < n && start < 0; i++) {
      start = on_seam(uv[size_t(i) * 2 + axis]) ? -1 : i;
    }
    if (start < 0) {
      continue;
    }
    float prev = uv[size_t(start) * 2 + axis];
    for (int k = 1; k < n; k++) {
      float &x = uv[size_t((start + k) % n) * 2 + axis];
      if (on_seam(x)) {
        x = (prev >= 0.5f) ? 1.0f : 0.0f;
      }
      prev = x;
    }
  }
}

static void loop_to_uv(Curve *cu, Nurb *nu, int loop_id, Vector<float> &uv)
{
  for (CurveSheetEdge *edge : edges_of_loop(cu, loop_id)) {
    edge_to_uv(cu, nu, edge, uv);
  }
  loop_uv_onto_seam_side(nu, uv);
}

bool face_has_hole(const Curve *cu, int face_id)
{
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id == face_id && loop.kind == CU_SHEET_LOOP_HOLE) {
      return true;
    }
  }
  return false;
}

static bool pcurve_to_uv(Curve *cu, int curve_id, Vector<float> &uv)
{
  if (curve_id == 0) {
    return false;
  }
  for (CurveOnSurf &cos : cu->curves_on_surf) {
    if (cos.curve_id != curve_id) {
      continue;
    }
    /* The UV curve can be a fitted cubic, so sample it instead of reading its control
     * points as vertices. */
    float *xy = nullptr;
    const int count = BKE_curve_on_surf_sample_uv(&cos, &xy);
    uv.clear();
    for (int i = 0; i < count; i++) {
      append_uv(uv, xy[i * 2], xy[i * 2 + 1]);
    }
    if (xy != nullptr) {
      MEM_freeN(xy);
    }
    return uv.size() >= 6;
  }
  return false;
}

static bool uv_span_small(const Vector<float> &uv)
{
  if (uv.size() < 6) {
    return true;
  }
  float umin = 1.0e9f, umax = -1.0e9f, vmin = 1.0e9f, vmax = -1.0e9f;
  for (int i = 0; i + 1 < int(uv.size()); i += 2) {
    umin = std::min(umin, uv[i]);
    umax = std::max(umax, uv[i]);
    vmin = std::min(vmin, uv[i + 1]);
    vmax = std::max(vmax, uv[i + 1]);
  }
  return (umax - umin) < 1.0e-3f && (vmax - vmin) < 1.0e-3f;
}

/** Project a hole onto one carrier using the control-corner hull. Returns the worst distance. */
static float loop_project_quad(Curve *cu, Nurb *nu, int loop_id, Vector<float> &uv)
{
  uv.clear();
  float worst = 0.0f;
  int samples = 0;
  for (CurveSheetEdge *edge : edges_of_loop(cu, loop_id)) {
    float mid[3];
    mid_v3_v3v3(mid, edge->a, edge->b);
    const float *pts[3] = {edge->a, mid, edge->b};
    for (int k = 0; k < 3; k++) {
      float u = 0.0f, v = 0.0f, d = 1.0e30f;
      if (!project_control_quad(nu, pts[k], u, v, d)) {
        d = 1.0e30f;
      }
      worst = std::max(worst, d);
      append_uv(uv, u, v);
      samples++;
    }
  }
  return (samples == 0) ? 1.0e30f : worst;
}

static bool uv_point_in_loop(const Vector<float> &loop, const float u, const float v)
{
  const int n = int(loop.size() / 2);
  bool inside = false;
  for (int i = 0, j = n - 1; i < n; j = i++) {
    const float ui = loop[i * 2], vi = loop[i * 2 + 1];
    const float uj = loop[j * 2], vj = loop[j * 2 + 1];
    if (((vi > v) != (vj > v)) && (u < (uj - ui) * (v - vi) / (vj - vi) + ui)) {
      inside = !inside;
    }
  }
  return inside;
}

static float uv_loop_area(const Vector<float> &loop)
{
  const int n = int(loop.size() / 2);
  double acc = 0.0;
  for (int i = 0; i < n; i++) {
    const int j = (i + 1) % n;
    acc += double(loop[i * 2]) * loop[j * 2 + 1] - double(loop[j * 2]) * loop[i * 2 + 1];
  }
  return float(std::abs(acc) * 0.5);
}

/**
 * On a carrier closed in one direction, a loop that runs once around it is no region by
 * itself: two of them bound the band between them. Pairs of such loops next to each other
 * across the closed direction, one of them an imprint, become the outline of their band. Two
 * parameter sides alone stay as they are, the carrier is whole between them.
 */
static void carrier_outline_bands(const Nurb *nu,
                                  Vector<Vector<float>> &loops,
                                  Vector<bool> &loop_imprint)
{
  for (int axis = 0; axis < 2; axis++) {
    if ((((axis == 0) ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) == 0) {
      continue;
    }
    const int across = 1 - axis;
    /* How far a loop goes round, each step taken the shorter way: a side sampled from 0 to 1
     * and a ring sampled across the seam both make a whole turn. */
    auto turn_of = [&](const Vector<float> &l) {
      const int n = int(l.size()) / 2;
      float turn = 0.0f;
      for (int k = 0; k + 1 < n; k++) {
        float d = l[(k + 1) * 2 + axis] - l[k * 2 + axis];
        d -= floorf(d + 0.5f);
        turn += d;
      }
      return turn;
    };
    Vector<int> around;
    for (int i = 0; i < loops.size(); i++) {
      const Vector<float> &l = loops[i];
      const int n = int(l.size()) / 2;
      if (n >= 2 && (fabsf(l[(n - 1) * 2 + axis] - l[axis]) > 0.9f || fabsf(turn_of(l)) > 0.9f)) {
        around.append(i);
      }
    }
    auto mean_across = [&](const int i) {
      float sum = 0.0f;
      const int n = int(loops[i].size()) / 2;
      for (int k = 0; k < n; k++) {
        sum += loops[i][k * 2 + across];
      }
      return sum / float(std::max(n, 1));
    };
    /* A loop around the carrier starts where its curve was split, anywhere on the turn. Start
     * it at the seam, rising from 0 to 1, with a point on either side of the seam, so two of
     * them bound their band without a twist. */
    for (const int i : around) {
      Vector<float> &l = loops[i];
      const int n = int(l.size()) / 2;
      Vector<float2> pts;
      const float turn = turn_of(l);
      const bool rising = (fabsf(turn) > 0.5f) ? turn > 0.0f : l[(n - 1) * 2 + axis] > l[axis];
      for (int k = 0; k < n; k++) {
        const int src = rising ? k : n - 1 - k;
        float2 p(l[src * 2], l[src * 2 + 1]);
        p[axis] -= floorf(p[axis]);
        pts.append(p);
      }
      /* The ends of an unwrapped turn are the same point: keep one. */
      if (pts.size() > 2 && math::distance(pts.first(), pts.last()) < 1.0e-5f) {
        pts.remove_last();
      }
      int seam = 0;
      float drop = 0.0f;
      for (int k = 0; k < pts.size(); k++) {
        const float d = pts[k][axis] - pts[(k + 1) % pts.size()][axis];
        if (d > drop) {
          drop = d;
          seam = (k + 1) % int(pts.size());
        }
      }
      if (drop < 0.5f) {
        continue;
      }
      Vector<float2> ordered;
      for (int k = 0; k < pts.size(); k++) {
        ordered.append(pts[(seam + k) % pts.size()]);
      }
      const float2 lo = ordered.first();
      const float2 hi = ordered.last();
      const float gap = (1.0f - hi[axis]) + lo[axis];
      const float f = (gap > 1.0e-9f) ? (1.0f - hi[axis]) / gap : 0.5f;
      float2 at_seam;
      at_seam[axis] = 0.0f;
      at_seam[across] = hi[across] + (lo[across] - hi[across]) * f;
      Vector<float> out;
      out.append(at_seam.x);
      out.append(at_seam.y);
      for (const float2 &p : ordered) {
        out.append(p.x);
        out.append(p.y);
      }
      at_seam[axis] = 1.0f;
      out.append(at_seam.x);
      out.append(at_seam.y);
      l = std::move(out);
    }
    std::sort(around.begin(), around.end(), [&](const int a, const int b) {
      return mean_across(a) < mean_across(b);
    });
    Vector<int> drop;
    for (int k = 0; k + 1 < around.size(); k += 2) {
      const int a = around[k], b = around[k + 1];
      if (!loop_imprint[a] && !loop_imprint[b]) {
        continue;
      }
      /* One along the closed direction, the other back. */
      auto run = [&](const Vector<float> &l, const bool up) {
        Vector<float> out;
        const int n = int(l.size()) / 2;
        const bool is_up = l[(n - 1) * 2 + axis] > l[axis];
        for (int j = 0; j < n; j++) {
          const int src = (is_up == up) ? j : n - 1 - j;
          out.append(l[src * 2]);
          out.append(l[src * 2 + 1]);
        }
        return out;
      };
      Vector<float> band = run(loops[a], true);
      band.extend(run(loops[b], false));
      loops[a] = std::move(band);
      loop_imprint[a] = true;
      drop.append(b);
    }
    std::sort(drop.begin(), drop.end());
    for (int k = int(drop.size()) - 1; k >= 0; k--) {
      loops.remove(drop[k]);
      loop_imprint.remove(drop[k]);
    }
  }
}

/** A winding boundary of a cylinder is a rim, even when stored as a hole loop. It has
 * no interior on its own: together with another rim it bounds a retained band. */
static bool loop_is_periodic_rim(Curve *cu, Nurb *nu, const int loop_id)
{
  const bool cyclic_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyclic_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  if (cyclic_u == cyclic_v) {
    return false;
  }
  Vector<float> uv;
  loop_to_uv(cu, nu, loop_id, uv);
  return ring_winding_axis(nu, uv) >= 0;
}

static Vector<Vector<float>> carrier_outline(Curve *cu,
                                             Nurb *nu,
                                             const Vector<int> &faces,
                                             bool *r_whole)
{
  Vector<const CurveSheetEdge *> edges;
  Vector<bool> is_hole;
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (!faces.contains(loop.face_id)) {
      continue;
    }
    const bool hole = loop.kind == CU_SHEET_LOOP_HOLE &&
                      !loop_is_periodic_rim(cu, nu, loop.loop_id);
    for (const CurveSheetEdge *edge : edges_of_loop(cu, loop.loop_id)) {
      edges.append(edge);
      is_hole.append(hole);
    }
  }
  const float tol = std::max(sheet_tol_of(cu) * 4.0f, 1.0e-5f);
  /* Two edges between the faces are one edge inside the outline. Ends alone do not tell: the
   * two halves of a hole cut in two, one on each face, have the same ends and bow apart. */
  auto middle = [&](const CurveSheetEdge *edge) {
    Vector<float3> pts;
    if (coedge_points(cu, edge, pts) && pts.size() > 2) {
      return pts[pts.size() / 2];
    }
    return (float3(edge->a) + float3(edge->b)) * 0.5f;
  };
  auto one_edge = [&](const CurveSheetEdge *a, const CurveSheetEdge *b) {
    if (a->partner_edge_id == b->edge_id || (a->curve_id != 0 && a->curve_id == b->curve_id)) {
      return true;
    }
    Vector<float3> pts;
    if (!coedge_points(cu, b, pts)) {
      return math::distance(middle(a), middle(b)) <= tol;
    }
    return coedge_distance(cu, b, middle(a)) <= tol;
  };
  Vector<bool> gone(edges.size(), false);
  for (int i = 0; i < edges.size(); i++) {
    for (int j = i + 1; j < edges.size() && !gone[i]; j++) {
      const bool reversed = len_v3v3(edges[i]->a, edges[j]->b) <= tol &&
                            len_v3v3(edges[i]->b, edges[j]->a) <= tol;
      const bool same = len_v3v3(edges[i]->a, edges[j]->a) <= tol &&
                        len_v3v3(edges[i]->b, edges[j]->b) <= tol;
      if (!gone[j] && edges[i]->face_id != edges[j]->face_id && (reversed || same) &&
          one_edge(edges[i], edges[j]))
      {
        gone[i] = gone[j] = true;
      }
    }
  }
  /* Contractible holes are written by the hole pass. Winding rims must stay here to
   * pair with their other boundary in carrier_outline_bands. */
  for (int i = 0; i < edges.size(); i++) {
    gone[i] = gone[i] || is_hole[i];
  }

  Vector<Vector<float>> loops;
  Vector<bool> loop_imprint;
  bool all_sides = true;
  for (int start = 0; start < edges.size(); start++) {
    if (gone[start]) {
      continue;
    }
    /* Imprint edges are not stored in loop direction, so walk either end. */
    Vector<std::pair<const CurveSheetEdge *, bool>> chain;
    chain.append({edges[start], false});
    gone[start] = true;
    const float *first = edges[start]->a;
    bool closed = false;
    /* A closed coedge (a full circle) is a loop by itself. */
    const bool self_closed = edges[start]->vert_a_id != 0 &&
                             edges[start]->vert_a_id == edges[start]->vert_b_id;
    while (true) {
      const float *end = chain.last().second ? chain.last().first->a : chain.last().first->b;
      if ((chain.size() > 1 || self_closed) && len_v3v3(end, first) <= tol) {
        closed = true;
        break;
      }
      int next = -1;
      bool next_rev = false;
      float best = tol;
      for (int k = 0; k < edges.size(); k++) {
        if (gone[k]) {
          continue;
        }
        const float da = len_v3v3(end, edges[k]->a);
        const float db = len_v3v3(end, edges[k]->b);
        if (da <= best) {
          best = da;
          next = k;
          next_rev = false;
        }
        if (db < best) {
          best = db;
          next = k;
          next_rev = true;
        }
      }
      if (next < 0) {
        break;
      }
      gone[next] = true;
      chain.append({edges[next], next_rev});
    }
    if (!closed) {
      continue;
    }
    Vector<float> uv;
    bool imprint = false;
    for (const auto &[edge, rev] : chain) {
      all_sides = all_sides && edge->side >= 0;
      imprint |= edge->side < 0;
      Vector<float> part;
      edge_to_uv(cu, nu, edge, part);
      for (int k = 0; k + 1 < int(part.size()); k += 2) {
        const int i = rev ? int(part.size()) - 2 - k : k;
        append_uv(uv, part[i], part[i + 1]);
      }
    }
    loop_uv_onto_seam_side(nu, uv);
    if (uv.size() >= 6) {
      loops.append(std::move(uv));
      loop_imprint.append(imprint);
    }
  }
  carrier_outline_bands(nu, loops, loop_imprint);
  *r_whole = loops.size() == 1 && all_sides;
  return loops;
}

/**
 * Exterior and interior trims for the outline of the faces on one carrier. A loop
 * inside an even number of other loops bounds the region from outside.
 */
static void write_outline_trims(Nurb *nu,
                                const Vector<Vector<float>> &loops,
                                const Vector<Vector<float>> &holes)
{
  /* The holes of the faces count too: a face in the hole of another face on the same carrier
   * is inside the outline and the hole, so it bounds a region from outside again. */
  Vector<int> depth(loops.size(), 0);
  for (int i = 0; i < loops.size(); i++) {
    for (int j = 0; j < loops.size(); j++) {
      if (i != j && uv_point_in_loop(loops[j], loops[i][0], loops[i][1])) {
        depth[i]++;
      }
    }
    for (const Vector<float> &hole : holes) {
      if (hole.size() >= 6 && uv_point_in_loop(hole, loops[i][0], loops[i][1])) {
        depth[i]++;
      }
    }
  }
  /* Every outer region is written. Trims of one surface are intersected one after
   * another, so a surface with several exterior trims is tessellated once per
   * exterior trim in surface evaluation. */
  bool any = false;
  for (int i = 0; i < loops.size(); i++) {
    if (depth[i] % 2 == 0 && uv_loop_area(loops[i]) > 1.0e-12f) {
      write_sheet_trim(nu, loops[i], CU_TRIM_EXTERIOR);
      any = true;
    }
  }
  if (!any) {
    return;
  }
  for (int i = 0; i < loops.size(); i++) {
    if (depth[i] % 2 == 1) {
      write_sheet_trim(nu, loops[i], CU_TRIM_INTERIOR);
    }
  }
}

/**
 * A face between two non-contractible loops on a doubly-periodic carrier is a band on a
 * torus. Its display trim must be a polygon in the square UV chart; two independent AND/SUB
 * loops do not describe which side of both periodic seams the face occupies.
 *
 * The first implementation is deliberately limited to parallel loops whose across-coordinate
 * is nearly constant. More general doubly-periodic arrangements need curve-curve nodes and a full
 * region graph before they can be represented without approximation.
 */
static bool sheet_periodic_band_outlines(Curve *cu,
                                         Nurb *nu,
                                         const int face_id,
                                         Vector<Vector<float>> &r_outlines)
{
  r_outlines.clear();
  if (nu == nullptr || (nu->flagu & CU_NURB_CYCLIC) == 0 ||
      (nu->flagv & CU_NURB_CYCLIC) == 0)
  {
    return false;
  }
  const int outer_id = outer_loop_id(cu, face_id);
  int hole_id = 0;
  int loop_count = 0;
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id != face_id) {
      continue;
    }
    loop_count++;
    if (loop.kind == CU_SHEET_LOOP_HOLE) {
      if (hole_id != 0) {
        return false;
      }
      hole_id = loop.loop_id;
    }
  }
  if (outer_id == 0 || hole_id == 0 || loop_count != 2) {
    return false;
  }
  for (const int loop_id : {outer_id, hole_id}) {
    for (const CurveSheetEdge *edge : edges_of_loop(cu, loop_id)) {
      if (edge->side >= 0) {
        return false;
      }
    }
  }

  Vector<float> outer_uv, hole_uv;
  loop_to_uv(cu, nu, outer_id, outer_uv);
  loop_to_uv(cu, nu, hole_id, hole_uv);
  const int outer_winding = ring_winding_axis(nu, outer_uv);
  const int hole_winding = ring_winding_axis(nu, hole_uv);
  if (outer_winding < 0 || hole_winding < 0 || outer_winding % 2 != hole_winding % 2) {
    return false;
  }

  const int winding_axis = outer_winding % 2;
  const int across_axis = 1 - winding_axis;
  auto mean_across = [&](const Vector<float> &uv, float &r_mean) {
    if (uv.size() < 6) {
      return false;
    }
    const float reference = uv[across_axis];
    float lo = 0.0f, hi = 0.0f, sum = 0.0f;
    for (int i = across_axis; i < uv.size(); i += 2) {
      float d = uv[i] - reference;
      d -= floorf(d + 0.5f);
      const float value = reference + d;
      if (i == across_axis) {
        lo = hi = value;
      }
      else {
        lo = std::min(lo, value);
        hi = std::max(hi, value);
      }
      sum += value;
    }
    if (hi - lo > 0.01f) {
      return false;
    }
    r_mean = sum / float(uv.size() / 2);
    r_mean -= floorf(r_mean);
    return true;
  };

  float outer = 0.0f, hole = 0.0f;
  if (!mean_across(outer_uv, outer) || !mean_across(hole_uv, hole)) {
    return false;
  }
  float width = hole - outer;
  width -= floorf(width);
  if (width < 1.0e-5f || width > 1.0f - 1.0e-5f) {
    return false;
  }

  auto point = [&](const float along, const float across) {
    return (winding_axis == 0) ? float2(along, across) : float2(across, along);
  };
  auto add_strip = [&](const float a, const float b) {
    Vector<float> uv;
    for (const float2 &p : {point(0.0f, a), point(1.0f, a), point(1.0f, b), point(0.0f, b)}) {
      uv.append(p.x);
      uv.append(p.y);
    }
    r_outlines.append(std::move(uv));
  };
  /* The band covers everything except the strip between the two rings, so it crosses the
   * seam and is written as two rectangles that meet there. Their split sides sit at
   * coordinate 0 and 1, which no boundary edge runs along, and the audit reads those corners
   * as a boundary that is not there. That is a limit of describing a seam-crossing band in a
   * rectangular chart: it wants a region graph over the doubly periodic carrier, which this
   * function does not have yet. The geometry it produces is the correct band. */
  const float end = outer + width;
  if (end <= 1.0f) {
    add_strip(outer, end);
  }
  else {
    add_strip(outer, 1.0f);
    add_strip(0.0f, end - 1.0f);
  }
  return !r_outlines.is_empty();
}

void sheet_sync_trims(Object *ob, Curve *cu)
{
  for (Nurb &nu : cu->nurb) {
    if (is_face_nurb(&nu)) {
      clear_sheet_trims(&nu);
    }
  }
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    if (!is_face_nurb(&nu)) {
      index++;
      continue;
    }
    Vector<int> faces;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.nu_index != index) {
        continue;
      }
      faces.append(face.face_id);
    }
    bool has_user_trims = false;
    for (const NurbTrim &trim : nu.trims) {
      has_user_trims |= (trim.flag & CU_TRIM_FROM_SHEET) == 0;
    }
    if (faces.size() == 1 && !has_user_trims) {
      Vector<Vector<float>> band_outlines;
      if (sheet_periodic_band_outlines(cu, &nu, faces[0], band_outlines)) {
        for (const Vector<float> &outline : band_outlines) {
          write_sheet_trim(&nu, outline, CU_TRIM_EXTERIOR);
        }
        index++;
        continue;
      }
    }
    bool any_hole = false;
    for (const int face_id : faces) {
      any_hole |= face_has_hole(cu, face_id);
    }
    /* After an imprint and a face kill the faces left on a carrier cover only
     * part of it. Their outline is the exterior trim. */
    bool whole = true;
    const Vector<Vector<float>> outline = carrier_outline(cu, &nu, faces, &whole);
    /* One face whose outer loop is parameter sides only covers its whole carrier,
     * also when the sides are split or, on a closed wall, chain into two separate
     * rails. Its holes are still written below. */
    if (faces.size() == 1) {
      const int outer = outer_loop_id(cu, faces[0]);
      bool sides_only = outer != 0;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.loop_id == outer && edge.side < 0) {
          sides_only = false;
          break;
        }
      }
      whole |= sides_only;
    }
    if (whole && !any_hole) {
      index++;
      continue;
    }
    /* Interior coedges separating two retained faces partition the carrier; they do not
     * remove material. Only an unfilled hole belongs in the carrier's union trims. */
    bool wrote = false;
    Vector<Vector<float>> holes_here;
    for (const int face_id : faces) {
      if (!face_has_hole(cu, face_id)) {
        continue;
      }
      for (const CurveSheetLoop &loop : cu->sheet_loops) {
        if (loop.face_id != face_id || loop.kind != CU_SHEET_LOOP_HOLE) {
          continue;
        }
        const Vector<CurveSheetEdge *> boundary = edges_of_loop(cu, loop.loop_id);
        const bool filled = !boundary.is_empty() &&
                            std::all_of(boundary.begin(), boundary.end(), [&](const CurveSheetEdge *e) {
                              const CurveSheetEdge *partner = edge_by_id(cu, e->partner_edge_id);
                              return partner != nullptr && partner->face_id != face_id &&
                                     faces.contains(partner->face_id);
                            });
        if (filled) {
          continue;
        }
        if (loop_is_periodic_rim(cu, &nu, loop.loop_id)) {
          continue;
        }
        Vector<float> uv;
        loop_to_uv(cu, &nu, loop.loop_id, uv);
        Nurb *dest = &nu;
        if (uv_span_small(uv)) {
          const Vector<CurveSheetEdge *> hole_edges = edges_of_loop(cu, loop.loop_id);
          for (CurveSheetEdge *edge : hole_edges) {
            if (pcurve_to_uv(cu, edge->surf_curve_id, uv)) {
              break;
            }
          }
          if (uv_span_small(uv)) {
            for (CurveSheetEdge &edge : cu->sheet_edges) {
              if (edge.face_id == face_id && pcurve_to_uv(cu, edge.surf_curve_id, uv)) {
                break;
              }
            }
          }
        }
        /* The hole can be stored on a fan whose evaluation is a single point.
         * Put the trim on the carrier the points actually lie on. */
        if (uv_span_small(uv)) {
          float best_d = 1.0e30f;
          Vector<float> best_uv;
          Nurb *best_nu = nullptr;
          for (Nurb &other : cu->nurb) {
            if (!is_face_nurb(&other)) {
              continue;
            }
            Vector<float> trial;
            const float d = loop_project_quad(cu, &other, loop.loop_id, trial);
            if (d < best_d && !uv_span_small(trial)) {
              best_d = d;
              best_uv = trial;
              best_nu = &other;
            }
          }
          if (best_nu != nullptr && best_d < 0.05f) {
            uv = best_uv;
            dest = best_nu;
          }
        }
        if (!uv_span_small(uv)) {
          write_sheet_trim(dest, uv, CU_TRIM_INTERIOR);
          wrote = true;
          if (dest == &nu) {
            holes_here.append(uv);
          }
        }
      }
    }
    if (!whole) {
      write_outline_trims(&nu, outline, holes_here);
    }
    BKE_nurb_clip_periodic_sheet_exteriors(&nu);
    (void)wrote;
    index++;
    (void)ob;
  }
}
