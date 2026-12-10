/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Collecting a boundary hole and building the patch that fills it.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

static void link_ends(const ChainLink &link, float s[3], float e[3])
{
  copy_v3_v3(s, link.rev ? link.edge->b : link.edge->a);
  copy_v3_v3(e, link.rev ? link.edge->a : link.edge->b);
}

static bool chain_closed(const Vector<ChainLink> &chain, float tol)
{
  if (chain.size() < 3) {
    return false;
  }
  float s[3], e[3], s0[3], e0[3];
  link_ends(chain.first(), s0, e0);
  link_ends(chain.last(), s, e);
  return len_v3v3(e, s0) <= tol;
}

static float chain_length(const Vector<ChainLink> &chain)
{
  float len = 0.0f;
  for (const ChainLink &link : chain) {
    len += len_v3v3(link.edge->a, link.edge->b);
  }
  return len;
}

static int chain_faces(const Vector<ChainLink> &chain)
{
  int ids[32];
  int n = 0;
  for (const ChainLink &link : chain) {
    bool seen = false;
    for (int i = 0; i < n; i++) {
      if (ids[i] == link.edge->face_id) {
        seen = true;
        break;
      }
    }
    if (!seen && n < 32) {
      ids[n++] = link.edge->face_id;
    }
  }
  return n;
}

/**
 * Edge ids of the hole a construction step patched: #collect_hole takes the loop with most of them.
 * In the kernel state; #ed_sheet_patch_cache_exit releases it before the memory leak detector runs
 * at exit.
 */
Vector<int> &patch_hole_want()
{
  return sheet_state().patch_hole_want;
}

void collect_hole(Curve *cu, Vector<ChainLink> &hole)
{
  hole.clear();
  const float tol = sheet_tol_of(cu);
  Vector<CurveSheetEdge *> laminar;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.flag & CU_SHEET_EDGE_LAMINAR) {
      laminar.append(&edge);
    }
  }
  Vector<bool> used(laminar.size(), false);
  Vector<Vector<ChainLink>> loops;
  for (int start = 0; start < laminar.size(); start++) {
    if (used[start]) {
      continue;
    }
    Vector<ChainLink> chain;
    chain.append({laminar[start], false});
    used[start] = true;
    bool grew = true;
    while (grew) {
      grew = false;
      float s[3], e[3];
      link_ends(chain.last(), s, e);
      for (int i = 0; i < laminar.size(); i++) {
        if (used[i]) {
          continue;
        }
        const float da = len_v3v3(e, laminar[i]->a);
        const float db = len_v3v3(e, laminar[i]->b);
        if (std::min(da, db) <= tol) {
          chain.append({laminar[i], db < da});
          used[i] = true;
          grew = true;
          break;
        }
      }
    }
    if (chain_closed(chain, tol) && chain_faces(chain) >= 2) {
      loops.append(chain);
    }
  }
  if (loops.is_empty()) {
    return;
  }
  /* The loop with the most of the wanted edges (a construction step's hole), then the shortest. */
  auto wanted = [&](const Vector<ChainLink> &loop) {
    int n = 0;
    for (const ChainLink &link : loop) {
      n += patch_hole_want().contains(link.edge->edge_id);
    }
    return n;
  };
  int best = 0;
  float best_len = chain_length(loops[0]);
  int best_want = wanted(loops[0]);
  for (int i = 1; i < loops.size(); i++) {
    const float len = chain_length(loops[i]);
    const int want = wanted(loops[i]);
    if (want > best_want || (want == best_want && len < best_len)) {
      best = i;
      best_len = len;
      best_want = want;
    }
  }
  hole = loops[best];
}

static void edge_sample(Curve *cu, const ChainLink &link, float t, float p[3], float cross[3], float d2[3])
{
  zero_v3(cross);
  zero_v3(d2);
  const float tt = link.rev ? (1.0f - t) : t;
  Nurb *nu = nurb_at(cu, link.edge->nu_index);
  if (nu == nullptr || link.edge->side < 0) {
    interp_v3_v3v3(p, link.edge->a, link.edge->b, tt);
    return;
  }
  float inward[3];
  side_point(nu, link.edge->side, tt, p, inward);
  if (link.edge->side >= 0) {
    float p2[3], in2[3];
    const float t2 = clamp_f(tt + 0.08f, 0.0f, 1.0f);
    side_point(nu, link.edge->side, t2, p2, in2);
    sub_v3_v3v3(d2, in2, inward);
  }
  copy_v3_v3(cross, inward);
}

/**
 * Levels chosen for single hole edges in this patch run, by edge id (the view chips on a hole):
 * they replace the overall smoothness on their edge, as far as the edge allows.
 */
Map<int, int> &patch_edge_levels()
{
  return sheet_state().patch_edge_levels;
}

static int resolved_cont(const CurveSheetEdge *edge, int smoothness, int preference)
{
  if (preference == 1) {
    return 0;
  }
  if (const int *level = patch_edge_levels().lookup_ptr(edge->edge_id)) {
    const int cap = (edge->flag & CU_SHEET_EDGE_NON_G1) ? 0 : (edge->flag & CU_SHEET_EDGE_NON_G2) ? 1 : 2;
    return std::min(*level, cap);
  }
  if (edge->flag & CU_SHEET_EDGE_NON_G1) {
    return 0;
  }
  if (smoothness >= 2 && (edge->flag & CU_SHEET_EDGE_NON_G2)) {
    return 1;
  }
  return smoothness >= 2 ? 2 : 1;
}

static bool boundary_smooth_ok(Curve *cu,
                               const Vector<ChainLink> &hole,
                               int smoothness,
                               int preference,
                               int g1_mode,
                               int g2_mode,
                               const char **r_err,
                               int *r_dropped)
{
  *r_dropped = 0;
  if (preference == 1 || smoothness < 1) {
    return true;
  }
  const float tol = sheet_tol_of(cu);
  /* A corner whose two faces disagree drops both of its edges (user, 2026-11-02): the patch
   * stays even around the hole. Every corner is judged by the levels from before any drop, so
   * where the walk starts does not matter. */
  Vector<short> drop(hole.size(), 0);
  for (int i = 0; i < hole.size(); i++) {
    const ChainLink &a = hole[i];
    const ChainLink &b = hole[(i + 1) % hole.size()];
    const int next = (i + 1) % int(hole.size());
    const int ca = resolved_cont(a.edge, smoothness, preference);
    const int cb = resolved_cont(b.edge, smoothness, preference);
    if (ca < 1 || cb < 1) {
      continue;
    }
    float pa[3], pb[3], ca_v[3], cb_v[3], d2a[3], d2b[3];
    edge_sample(cu, a, 1.0f, pa, ca_v, d2a);
    edge_sample(cu, b, 0.0f, pb, cb_v, d2b);
    float na[3], nb[3];
    float ta[3], tb[3];
    sub_v3_v3v3(ta, a.edge->b, a.edge->a);
    sub_v3_v3v3(tb, b.edge->b, b.edge->a);
    cross_v3_v3v3(na, ta, ca_v);
    cross_v3_v3v3(nb, tb, cb_v);
    if (normalize_v3(na) < 1.0e-8f || normalize_v3(nb) < 1.0e-8f) {
      continue;
    }
    const float ang = math::safe_acos(clamp_f(dot_v3v3(na, nb), -1.0f, 1.0f));
    if (ang > 0.35f) {
      if (g1_mode == 0) {
        *r_err = "Boundary is not G1. Raise tolerance or allow a non-smooth edge";
        return false;
      }
      drop[i] |= CU_SHEET_EDGE_NON_G1;
      drop[next] |= CU_SHEET_EDGE_NON_G1;
      continue;
    }
    if (ca >= 2 && cb >= 2 && len_v3v3(d2a, d2b) > std::max(tol * 4.0f, 0.05f)) {
      if (g2_mode == 0) {
        *r_err = "Boundary is not G2. The patch was not created";
        return false;
      }
      drop[i] |= CU_SHEET_EDGE_NON_G2;
      drop[next] |= CU_SHEET_EDGE_NON_G2;
    }
  }
  for (int i = 0; i < hole.size(); i++) {
    if (drop[i] != 0 && (hole[i].edge->flag & drop[i]) != drop[i]) {
      hole[i].edge->flag = short(hole[i].edge->flag | drop[i]);
      (*r_dropped)++;
    }
  }
  return true;
}

static bool hole_planar(const Vector<ChainLink> &hole, float tol, float nrm[3], float origin[3])
{
  zero_v3(origin);
  zero_v3(nrm);
  if (hole.is_empty()) {
    return false;
  }
  for (const ChainLink &link : hole) {
    add_v3_v3(origin, link.edge->a);
  }
  mul_v3_fl(origin, 1.0f / float(hole.size()));
  for (int i = 0; i < hole.size(); i++) {
    const float *a = hole[i].edge->a;
    const float *b = hole[(i + 1) % hole.size()].edge->a;
    nrm[0] += (a[1] - b[1]) * (a[2] + b[2]);
    nrm[1] += (a[2] - b[2]) * (a[0] + b[0]);
    nrm[2] += (a[0] - b[0]) * (a[1] + b[1]);
  }
  if (normalize_v3(nrm) < 1.0e-8f) {
    nrm[2] = 1.0f;
  }
  float worst = 0.0f;
  for (const ChainLink &link : hole) {
    float d[3];
    sub_v3_v3v3(d, link.edge->a, origin);
    worst = std::max(worst, fabsf(dot_v3v3(d, nrm)));
    sub_v3_v3v3(d, link.edge->b, origin);
    worst = std::max(worst, fabsf(dot_v3v3(d, nrm)));
  }
  return worst <= tol;
}

static void project_plane(float p[3], const float origin[3], const float nrm[3])
{
  float d[3];
  sub_v3_v3v3(d, p, origin);
  madd_v3_v3fl(p, nrm, -dot_v3v3(d, nrm));
}

static Nurb *make_grid(int n)
{
  const int order = (n >= 4) ? 4 : 2;
  return ed_nurb_new_surface(n, n, short(order), short(order), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
}

static Nurb *build_single_patch(Curve *cu,
                                const Vector<ChainLink> &hole,
                                int smoothness,
                                int preference,
                                bool flatten,
                                const float plane_n[3],
                                const float plane_o[3],
                                float *r_g1)
{
  /* Four natural sides can represent a many-sided hole only if their corners land on the
   * original coedge vertices. Split the loop at the nearest vertices to the four quarter points,
   * then allocate each side's control intervals among its coedges. */
  const int edge_count = int(hole.size());
  const int n = clamp_i(std::max(4, edge_count), 4, 32);
  Vector<float> prefix(edge_count + 1, 0.0f);
  for (int i = 0; i < edge_count; i++) {
    prefix[i + 1] = prefix[i] + len_v3v3(hole[i].edge->a, hole[i].edge->b);
  }
  Vector<int> cuts;
  cuts.append(0);
  if (edge_count == 3) {
    cuts.extend({1, 2, 2});
  }
  else {
    for (int side = 1; side < 4; side++) {
      const int lo = cuts.last() + 1;
      const int hi = edge_count - (3 - side);
      const float target = prefix.last() * float(side) * 0.25f;
      int best = lo;
      for (int i = lo + 1; i <= hi; i++) {
        if (fabsf(prefix[i] - target) < fabsf(prefix[best] - target)) {
          best = i;
        }
      }
      cuts.append(best);
    }
  }
  cuts.append(edge_count);
  Nurb *nu = make_grid(n);
  if (nu == nullptr) {
    return nullptr;
  }
  Vector<float> south(int64_t(n) * 3);
  Vector<float> east(int64_t(n) * 3);
  Vector<float> north(int64_t(n) * 3);
  Vector<float> west(int64_t(n) * 3);
  Vector<float> sc(int64_t(n) * 3);
  Vector<float> ec(int64_t(n) * 3);
  Vector<float> nc(int64_t(n) * 3);
  Vector<float> wc(int64_t(n) * 3);
  auto fill_side = [&](Vector<float> &pos, Vector<float> &cross, const int side) {
    const int first = cuts[side], last = cuts[side + 1];
    const int edge_num = last - first;
    if (edge_num == 0) {
      const ChainLink &link = hole[std::min(first, edge_count - 1)];
      float p[3], c[3], d2[3];
      edge_sample(cu, link, first < edge_count ? 0.0f : 1.0f, p, c, d2);
      if (flatten) {
        project_plane(p, plane_o, plane_n);
      }
      zero_v3(c);
      for (int i = 0; i < n; i++) {
        copy_v3_v3(&pos[int64_t(i) * 3], p);
        copy_v3_v3(&cross[int64_t(i) * 3], c);
      }
      return true;
    }
    Vector<int> segments(edge_num, 1);
    for (int used = edge_num; used < n - 1; used++) {
      int best = 0;
      float longest = -1.0f;
      for (int i = 0; i < edge_num; i++) {
        const float length = len_v3v3(hole[first + i].edge->a, hole[first + i].edge->b) /
                             float(segments[i]);
        if (length > longest) {
          longest = length;
          best = i;
        }
      }
      segments[best]++;
    }
    int at = 0;
    for (int i = 0; i < edge_num; i++) {
      const ChainLink &link = hole[first + i];
      const int skip = (i == 0) ? 0 : 1;
      for (int j = skip; j <= segments[i]; j++) {
        const float t = float(j) / float(segments[i]);
        float p[3], c[3], d2[3];
        edge_sample(cu, link, t, p, c, d2);
        if (flatten) {
          project_plane(p, plane_o, plane_n);
          zero_v3(c);
        }
        else {
          /* The sample points into the face across the seam: the patch goes on the other way. */
          negate_v3(c);
          if (resolved_cont(link.edge, smoothness, preference) < 1) {
            zero_v3(c);
          }
        }
        if (at >= n) {
          BKE_nurb_free(nu);
          return false;
        }
        copy_v3_v3(&pos[int64_t(at) * 3], p);
        copy_v3_v3(&cross[int64_t(at) * 3], c);
        at++;
      }
    }
    return at == n;
  };
  if (!fill_side(south, sc, 0) || !fill_side(east, ec, 1) || !fill_side(north, nc, 2) ||
      !fill_side(west, wc, 3))
  {
    return nullptr;
  }
  copy_v3_v3(&south[0], &west[int64_t(n - 1) * 3]);
  copy_v3_v3(&east[0], &south[int64_t(n - 1) * 3]);
  copy_v3_v3(&north[0], &east[int64_t(n - 1) * 3]);
  copy_v3_v3(&west[0], &north[int64_t(n - 1) * 3]);
  /* The loop runs south, east, north, west; the net wants north along +u and west along +v.
   * Used as they come, the net's sides joined opposite corners and the face folded over. */
  auto reverse_points = [&](Vector<float> &pts) {
    for (int i = 0; i < n / 2; i++) {
      for (int k = 0; k < 3; k++) {
        std::swap(pts[int64_t(i) * 3 + k], pts[int64_t(n - 1 - i) * 3 + k]);
      }
    }
  };
  reverse_points(north);
  reverse_points(nc);
  reverse_points(west);
  reverse_points(wc);
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const float u = float(i) / float(n - 1);
      const float v = float(j) / float(n - 1);
      float p[3];
      interp_v3_v3v3(p, &south[int64_t(i) * 3], &north[int64_t(i) * 3], v);
      float q[3];
      interp_v3_v3v3(q, &west[int64_t(j) * 3], &east[int64_t(j) * 3], u);
      float c00[3], c10[3], c01[3], c11[3], bilinear[3];
      interp_v3_v3v3(c00, &south[0], &north[0], 0.0f);
      copy_v3_v3(c00, &south[0]);
      copy_v3_v3(c10, &south[int64_t(n - 1) * 3]);
      copy_v3_v3(c01, &north[0]);
      copy_v3_v3(c11, &north[int64_t(n - 1) * 3]);
      float c0[3], c1[3];
      interp_v3_v3v3(c0, c00, c10, u);
      interp_v3_v3v3(c1, c01, c11, u);
      interp_v3_v3v3(bilinear, c0, c1, v);
      add_v3_v3(p, q);
      sub_v3_v3(p, bilinear);
      copy_v3_v3(nu->bp[j * n + i].vec, p);
      nu->bp[j * n + i].vec[3] = 1.0f;
    }
  }
  if (!flatten) {
    /* G1 sides: the second row leaves the boundary along the face across the seam, as far as the
     * Coons net put it. Where two such rows meet near a corner, the point takes their average. */
    Vector<float> moved(int64_t(n) * n * 3, 0.0f);
    Vector<int> hits(n * n, 0);
    auto stamp = [&](const int edge_slot, const int row_slot, const float *cross) {
      const float cl = len_v3(cross);
      if (cl < 1.0e-8f) {
        return;
      }
      const float reach = len_v3v3(nu->bp[row_slot].vec, nu->bp[edge_slot].vec);
      float p[3];
      madd_v3_v3v3fl(p, nu->bp[edge_slot].vec, cross, reach / cl);
      add_v3_v3(&moved[int64_t(row_slot) * 3], p);
      hits[row_slot]++;
    };
    for (int i = 1; i < n - 1; i++) {
      stamp(i, n + i, &sc[int64_t(i) * 3]);
      stamp((n - 1) * n + i, (n - 2) * n + i, &nc[int64_t(i) * 3]);
      stamp(i * n, i * n + 1, &wc[int64_t(i) * 3]);
      stamp(i * n + n - 1, i * n + n - 2, &ec[int64_t(i) * 3]);
    }
    for (int slot = 0; slot < n * n; slot++) {
      if (hits[slot] > 0) {
        mul_v3_v3fl(nu->bp[slot].vec, &moved[int64_t(slot) * 3], 1.0f / float(hits[slot]));
      }
    }
  }
  *r_g1 = 0.0f;
  return nu;
}

/**
 * A hole of four edges that are whole sides of their faces: the tensor patch of patch fill, its
 * four sides on those edges and the G1 / G2 rows held exactly. Null for any other hole.
 */
static Nurb *build_quad_patch(
    Object *ob, Curve *cu, const Vector<ChainLink> &hole, int smoothness, int preference, float *r_g1)
{
  if (hole.size() != 4) {
    return nullptr;
  }
  Nurb *faces[4];
  float ends[4][2][3];
  int levels[4];
  for (int i = 0; i < 4; i++) {
    const ChainLink &link = hole[i];
    faces[i] = (link.edge->side >= 0) ? nurb_at(cu, link.edge->nu_index) : nullptr;
    if (faces[i] == nullptr || faces[i]->pntsv < 2) {
      return nullptr;
    }
    link_ends(link, ends[i][0], ends[i][1]);
    mul_m4_v3(ob->object_to_world().ptr(), ends[i][0]);
    mul_m4_v3(ob->object_to_world().ptr(), ends[i][1]);
    levels[i] = resolved_cont(link.edge, smoothness, preference);
  }
  const char *err = nullptr;
  float dev[2];
  Nurb *nu = ED_patch_fill_sides(ob, faces, ends, levels, &err, dev);
  if (nu == nullptr) {
    return nullptr;
  }
  /* Its sides must be the hole's edges, or the sheet cannot sew it in. */
  if (dev[0] > 10.0f * sheet_tol_of(cu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  float inv[4][4];
  invert_m4_m4(inv, ob->object_to_world().ptr());
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    mul_m4_v3(inv, nu->bp[i].vec);
  }
  *r_g1 = 0.0f;
  return nu;
}

static void bind_hole(Object *ob, Curve *cu, int face_id, const Vector<ChainLink> &hole)
{
  int loop_id = 0;
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id == face_id) {
      loop_id = loop.loop_id;
      break;
    }
  }
  CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr || loop_id == 0) {
    return;
  }
  for (const ChainLink &link : hole) {
    if (link.edge != nullptr) {
      sheet_delta_link(cu, link.edge->edge_id, face_id, SREL_GENERATED, SROLE_PATCH);
    }
  }
  for (const ChainLink &link : hole) {
    CurveSheetEdge *edge = MEM_callocN<CurveSheetEdge>("CurveSheetBind");
    edge->edge_id = sheet_id(cu);
    edge->loop_id = loop_id;
    edge->face_id = face_id;
    edge->nu_index = face->nu_index;
    edge->side = -1;
    edge->flag = CU_SHEET_EDGE_LAMINAR;
    edge->tolerance = sheet_tol_of(cu);
    edge->continuity = link.edge->continuity;
    float s[3], e[3];
    link_ends(link, s, e);
    copy_v3_v3(edge->a, s);
    copy_v3_v3(edge->b, e);
    BLI_addtail(&cu->sheet_edges, edge);
    if (link.edge->flag & CU_SHEET_EDGE_LAMINAR) {
      make_share(cu, ob, link.edge, edge);
    }
  }
}

static Nurb *fan_quad(const float a[3], const float b[3], const float c[3], const float d[3])
{
  Nurb *nu = ed_nurb_new_surface(2, 2, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    return nullptr;
  }
  copy_v3_v3(nu->bp[0].vec, a);
  copy_v3_v3(nu->bp[1].vec, b);
  copy_v3_v3(nu->bp[2].vec, c);
  copy_v3_v3(nu->bp[3].vec, d);
  for (int i = 0; i < 4; i++) {
    nu->bp[i].vec[3] = 1.0f;
  }
  return nu;
}

static int split_hole(Object *ob, Curve *cu, const Vector<ChainLink> &hole, bool minimal)
{
  float origin[3];
  zero_v3(origin);
  for (const ChainLink &link : hole) {
    add_v3_v3(origin, link.edge->a);
  }
  mul_v3_fl(origin, 1.0f / float(std::max(int(hole.size()), 1)));
  int made = 0;
  int i = 0;
  while (i < hole.size()) {
    float a[3], b[3], c[3], d[3];
    link_ends(hole[i], a, b);
    const bool pair = minimal && (i + 1 < hole.size());
    if (pair) {
      float s2[3], e2[3];
      link_ends(hole[i + 1], s2, e2);
      copy_v3_v3(c, e2);
      interp_v3_v3v3(d, a, origin, 0.55f);
      i += 2;
    }
    else {
      interp_v3_v3v3(c, b, origin, 0.62f);
      interp_v3_v3v3(d, a, origin, 0.62f);
      i += 1;
    }
    Nurb *nu = fan_quad(a, b, c, d);
    if (nu == nullptr) {
      continue;
    }
    BLI_addtail(&cu->nurb, nu);
    made++;
  }
  if (made > 0) {
    sheet_rebuild(ob);
  }
  return made;
}

static void pull_interior(Nurb *nu, const float p[3], const float nrm[3], bool use_n)
{
  if (nu->pntsu < 3 || nu->pntsv < 3) {
    return;
  }
  int best = -1;
  float best_d = 1.0e30f;
  for (int j = 1; j < nu->pntsv - 1; j++) {
    for (int i = 1; i < nu->pntsu - 1; i++) {
      const int idx = j * nu->pntsu + i;
      const float d = len_v3v3(nu->bp[idx].vec, p);
      if (d < best_d) {
        best_d = d;
        best = idx;
      }
    }
  }
  if (best < 0) {
    return;
  }
  interp_v3_v3v3(nu->bp[best].vec, nu->bp[best].vec, p, 0.85f);
  if (!use_n) {
    return;
  }
  const int j = best / nu->pntsu;
  const int i = best - j * nu->pntsu;
  const int nxt = std::min(j + 1, nu->pntsv - 2) * nu->pntsu + i;
  if (nxt == best) {
    return;
  }
  float step[3];
  sub_v3_v3v3(step, nu->bp[nxt].vec, nu->bp[best].vec);
  const float len = std::max(len_v3(step), 1.0e-4f);
  copy_v3_v3(nu->bp[nxt].vec, nu->bp[best].vec);
  madd_v3_v3fl(nu->bp[nxt].vec, nrm, len);
}

bool curve_ends(const Nurb *nu, float a[3], float b[3])
{
  if (nu->bezt != nullptr && nu->pntsu >= 2) {
    copy_v3_v3(a, nu->bezt[0].vec[1]);
    copy_v3_v3(b, nu->bezt[nu->pntsu - 1].vec[1]);
    return true;
  }
  if (nu->bp != nullptr && nu->pntsu >= 2 && nu->pntsv <= 1) {
    copy_v3_v3(a, nu->bp[0].vec);
    copy_v3_v3(b, nu->bp[nu->pntsu - 1].vec);
    return true;
  }
  return false;
}

void curve_at(const Nurb *nu, float t, float p[3])
{
  t = clamp_f(t, 0.0f, 1.0f);
  if (nu->bezt != nullptr && nu->pntsu >= 2) {
    const float f = t * float(nu->pntsu - 1);
    const int i0 = std::min(int(floorf(f)), nu->pntsu - 2);
    interp_v3_v3v3(p, nu->bezt[i0].vec[1], nu->bezt[i0 + 1].vec[1], f - float(i0));
    return;
  }
  const float f = t * float(nu->pntsu - 1);
  const int i0 = std::min(int(floorf(f)), nu->pntsu - 2);
  interp_v3_v3v3(p, nu->bp[i0].vec, nu->bp[i0 + 1].vec, f - float(i0));
}

static bool near_any_vertex(const Vector<ChainLink> &hole, const float p[3], float tol)
{
  for (const ChainLink &link : hole) {
    if (len_v3v3(p, link.edge->a) <= tol || len_v3v3(p, link.edge->b) <= tol) {
      return true;
    }
  }
  return false;
}

/** UV of a point on the bilinear hull of the four control corners.
 * Degree-1 faces and cap fans are this hull. A grid search on a pinched fan
 * locks every sample onto the pinch, so the trim loop collapses to one UV. */
static bool project_control_quad(Nurb *nu, const float p[3], float &u, float &v, float &dist)
{
  if (nu == nullptr || nu->bp == nullptr || nu->pntsu < 2 || nu->pntsv < 2 || p == nullptr) {
    return false;
  }
  const float *c00 = nu->bp[0].vec;
  const float *c10 = nu->bp[nu->pntsu - 1].vec;
  const float *c01 = nu->bp[(nu->pntsv - 1) * nu->pntsu].vec;
  const float *c11 = nu->bp[(nu->pntsv - 1) * nu->pntsu + nu->pntsu - 1].vec;
  u = 0.5f;
  v = 0.5f;
  float q[3];
  for (int iter = 0; iter < 8; iter++) {
    const float u0 = 1.0f - u;
    const float v0 = 1.0f - v;
    for (int k = 0; k < 3; k++) {
      q[k] = u0 * v0 * c00[k] + u * v0 * c10[k] + u0 * v * c01[k] + u * v * c11[k];
    }
    float du[3], dv[3];
    for (int k = 0; k < 3; k++) {
      du[k] = v0 * (c10[k] - c00[k]) + v * (c11[k] - c01[k]);
      dv[k] = u0 * (c01[k] - c00[k]) + u * (c11[k] - c10[k]);
    }
    float r[3];
    sub_v3_v3v3(r, p, q);
    const float a = dot_v3v3(du, du);
    const float b = dot_v3v3(du, dv);
    const float c = dot_v3v3(dv, dv);
    const float d = dot_v3v3(du, r);
    const float e = dot_v3v3(dv, r);
    const float det = a * c - b * b;
    if (fabsf(det) < 1.0e-12f) {
      break;
    }
    u = std::clamp(u + (d * c - e * b) / det, 0.0f, 1.0f);
    v = std::clamp(v + (a * e - b * d) / det, 0.0f, 1.0f);
  }
  const float u0 = 1.0f - u;
  const float v0 = 1.0f - v;
  for (int k = 0; k < 3; k++) {
    q[k] = u0 * v0 * c00[k] + u * v0 * c10[k] + u0 * v * c01[k] + u * v * c11[k];
  }
  dist = len_v3v3(q, p);
  return true;
}

static bool project_to_nurb(Nurb *nu, const float p[3], float &u, float &v, float &dist)
{
  if (project_control_quad(nu, p, u, v, dist) && dist < 0.05f) {
    return true;
  }
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  dist = 1.0e30f;
  u = umin;
  v = vmin;
  constexpr int N = 18;
  for (int j = 0; j < N; j++) {
    for (int i = 0; i < N; i++) {
      const float uu = umin + (umax - umin) * float(i) / float(N - 1);
      const float vv = vmin + (vmax - vmin) * float(j) / float(N - 1);
      float q[3], du[3], dv[3], duu[3], duv[3], dvv[3];
      BKE_nurb_eval_surface(nu, uu, vv, q, du, dv, duu, duv, dvv);
      const float d = len_v3v3(q, p);
      if (d < dist) {
        dist = d;
        u = uu;
        v = vv;
      }
    }
  }
  /* A coarse cell is larger than a slot corner. Shrink around the best sample
   * so two points on the same face keep different parameters. */
  float win_u = (umax - umin) / float(N - 1);
  float win_v = (vmax - vmin) / float(N - 1);
  for (int refine = 0; refine < 4; refine++) {
    const float u0 = std::max(umin, u - win_u);
    const float u1 = std::min(umax, u + win_u);
    const float v0 = std::max(vmin, v - win_v);
    const float v1 = std::min(vmax, v + win_v);
    for (int j = 0; j < 5; j++) {
      for (int i = 0; i < 5; i++) {
        const float uu = u0 + (u1 - u0) * float(i) / 4.0f;
        const float vv = v0 + (v1 - v0) * float(j) / 4.0f;
        float q[3], du[3], dv[3], duu[3], duv[3], dvv[3];
        BKE_nurb_eval_surface(nu, uu, vv, q, du, dv, duu, duv, dvv);
        const float d = len_v3v3(q, p);
        if (d < dist) {
          dist = d;
          u = uu;
          v = vv;
        }
      }
    }
    win_u *= 0.5f;
    win_v *= 0.5f;
  }
  const float du = umax - umin;
  const float dv = vmax - vmin;
  u = (du > 1.0e-8f) ? (u - umin) / du : 0.0f;
  v = (dv > 1.0e-8f) ? (v - vmin) / dv : 0.0f;
  return dist < 1.0e29f;
}
