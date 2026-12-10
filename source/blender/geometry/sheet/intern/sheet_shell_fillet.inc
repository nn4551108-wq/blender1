/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: fillet.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

/** Normal of a face whose control points lie within `tol` of one plane. */
static bool nurb_plane(const Nurb *nu, const float tol, float3 &r_normal)
{
  if (!is_face_nurb(nu)) {
    return false;
  }
  const int n = nu->pntsu * nu->pntsv;
  const float3 o(nu->bp[0].vec);
  int far = 0;
  float far_d = 0.0f;
  for (int i = 1; i < n; i++) {
    const float d = math::distance(float3(nu->bp[i].vec), o);
    if (d > far_d) {
      far_d = d;
      far = i;
    }
  }
  const float3 a = float3(nu->bp[far].vec) - o;
  float3 best(0.0f);
  for (int i = 1; i < n; i++) {
    const float3 c = math::cross(a, float3(nu->bp[i].vec) - o);
    if (math::length_squared(c) > math::length_squared(best)) {
      best = c;
    }
  }
  if (math::length(best) < 1.0e-12f) {
    return false;
  }
  r_normal = math::normalize(best);
  for (int i = 0; i < n; i++) {
    if (fabsf(math::dot(float3(nu->bp[i].vec) - o, r_normal)) > tol) {
      return false;
    }
  }
  return true;
}

static bool fillet_face_section(const Nurb *nu,
                                const float3 &t,
                                const float3 &origin,
                                const float tol,
                                FilletFaceSection &r_fs)
{
  float3 n;
  if (nurb_plane(nu, tol, n)) {
    r_fs.round = false;
    r_fs.normal = n;
    return fabsf(math::dot(n, t)) < 1.0e-3f;
  }
  /* Samples of the face flattened along the edge must lie on one circle through the edge. */
  constexpr int N = 8;
  Vector<float3> q;
  for (int j = 0; j <= N; j++) {
    for (int i = 0; i <= N; i++) {
      float3 p;
      sheet_face_point(nu, float(i) / N, float(j) / N, p);
      p -= origin;
      q.append(p - t * math::dot(p, t));
    }
  }
  int i1 = 0;
  for (int i = 1; i < q.size(); i++) {
    if (math::distance(q[i], q[0]) > math::distance(q[i1], q[0])) {
      i1 = i;
    }
  }
  int i2 = 0;
  float best = 0.0f;
  for (int i = 1; i < q.size(); i++) {
    const float area = math::length(math::cross(q[i1] - q[0], q[i] - q[0]));
    if (area > best) {
      best = area;
      i2 = i;
    }
  }
  const float3 a = q[i1] - q[0];
  const float3 b = q[i2] - q[0];
  const float3 axb = math::cross(a, b);
  if (math::length_squared(axb) < 1.0e-14f) {
    return false;
  }
  const float3 center = q[0] + math::cross(b * math::length_squared(a) -
                                               a * math::length_squared(b),
                                           axb) /
                                   (2.0f * math::length_squared(axb));
  const float radius = math::distance(q[0], center);
  for (const float3 &p : q) {
    if (fabsf(math::distance(p, center) - radius) > tol) {
      return false;
    }
  }
  r_fs.round = true;
  r_fs.center = center;
  r_fs.radius = radius;
  /* Meaningful when `origin` is on the face, as a point of its edge is. */
  r_fs.normal = math::normalize(-center);
  return true;
}

/** Newton on `S(u, v) = orig + lambda * dir` from the given start. UV is normalized. */
static bool line_face_newton(
    const Nurb *nu, const float3 &orig, const float3 &dir, float &lambda, float2 &uv)
{
  const bool cyc[2] = {(nu->flagu & CU_NURB_CYCLIC) != 0, (nu->flagv & CU_NURB_CYCLIC) != 0};
  auto point = [&](const float2 &st) {
    float3 p;
    sheet_face_point(nu, st.x, st.y, p);
    return p;
  };
  /* Differences that stay inside an open domain. */
  auto deriv = [&](const float2 &st, const int axis) {
    const float h = 1.0e-4f;
    float lo = st[axis] - h, hi = st[axis] + h;
    if (!cyc[axis]) {
      lo = std::max(lo, 0.0f);
      hi = std::min(hi, 1.0f);
    }
    float2 a = st, b = st;
    a[axis] = wrap_or_clamp(lo, cyc[axis]);
    b[axis] = wrap_or_clamp(hi, cyc[axis]);
    return (point(b) - point(a)) / (hi - lo);
  };
  for (int iter = 0; iter < 32; iter++) {
    const float3 g = point(uv) - (orig + dir * lambda);
    if (math::length(g) <= 1.0e-6f) {
      return true;
    }
    float m[3][3], inv[3][3];
    copy_v3_v3(m[0], deriv(uv, 0));
    copy_v3_v3(m[1], deriv(uv, 1));
    negate_v3_v3(m[2], dir);
    if (!invert_m3_m3(inv, m)) {
      return false;
    }
    float ng[3], step[3];
    negate_v3_v3(ng, g);
    mul_v3_m3v3(step, inv, ng);
    uv.x = wrap_or_clamp(uv.x + step[0], cyc[0]);
    uv.y = wrap_or_clamp(uv.y + step[1], cyc[1]);
    lambda += step[2];
  }
  return math::length(point(uv) - (orig + dir * lambda)) <= 1.0e-5f;
}

/**
 * Where the line `orig + lambda * dir` meets the carrier of a face, the crossing closest
 * to `want` along the line: a triangle grid finds the crossings, Newton puts them on the
 * surface.
 */
static bool line_face_hit(const Nurb *nu,
                          const float3 &orig,
                          const float3 &dir,
                          const float want,
                          float &r_lambda,
                          float2 &r_uv)
{
  const int n = std::clamp(4 * std::max(nu->pntsu, nu->pntsv), 12, 40);
  Array<float3> grid((n + 1) * (n + 1));
  for (int j = 0; j <= n; j++) {
    for (int i = 0; i <= n; i++) {
      sheet_face_point(nu, float(i) / float(n), float(j) / float(n), grid[j * (n + 1) + i]);
    }
  }
  struct Crossing {
    float lambda;
    float2 uv;
  };
  Vector<Crossing> found;
  auto triangle = [&](const int ia,
                      const int ib,
                      const int ic,
                      const float2 ua,
                      const float2 ub,
                      const float2 uc) {
    const float3 e1 = grid[ib] - grid[ia];
    const float3 e2 = grid[ic] - grid[ia];
    const float3 pvec = math::cross(dir, e2);
    const float det = math::dot(e1, pvec);
    if (fabsf(det) < 1.0e-14f) {
      return;
    }
    const float3 tvec = orig - grid[ia];
    const float wb = math::dot(tvec, pvec) / det;
    const float3 qvec = math::cross(tvec, e1);
    const float wc = math::dot(dir, qvec) / det;
    /* A little past the triangle, so a line along the side of the carrier still counts. */
    const float eps = 1.0e-3f;
    if (wb < -eps || wc < -eps || wb + wc > 1.0f + eps) {
      return;
    }
    const float2 uv = ua * (1.0f - wb - wc) + ub * wb + uc * wc;
    found.append({math::dot(e2, qvec) / det, math::clamp(uv, float2(0.0f), float2(1.0f))});
  };
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const int i00 = j * (n + 1) + i;
      const int i10 = i00 + 1;
      const int i01 = i00 + n + 1;
      const int i11 = i01 + 1;
      const float2 u00(float(i) / n, float(j) / n);
      const float2 u10(float(i + 1) / n, float(j) / n);
      const float2 u01(float(i) / n, float(j + 1) / n);
      const float2 u11(float(i + 1) / n, float(j + 1) / n);
      triangle(i00, i10, i11, u00, u10, u11);
      triangle(i00, i11, i01, u00, u11, u01);
    }
  }
  std::sort(found.begin(), found.end(), [&](const Crossing &a, const Crossing &b) {
    return fabsf(a.lambda - want) < fabsf(b.lambda - want);
  });
  bool hit = false;
  for (int k = 0; k < std::min(int(found.size()), 8); k++) {
    float lambda = found[k].lambda;
    float2 uv = found[k].uv;
    if (!line_face_newton(nu, orig, dir, lambda, uv)) {
      continue;
    }
    if (!hit || fabsf(lambda - want) < fabsf(r_lambda - want)) {
      r_lambda = lambda;
      r_uv = uv;
      hit = true;
    }
  }
  return hit;
}

/**
 * Put `p`, a point on both faces of the curve, into its samples with its UV on each, so a
 * split at `p` lands exactly there and not on the chord between two samples.
 */
static void curve_insert_sample(Curve *cu, CurveSheetCurve *curve, const float3 &p)
{
  if (curve->co_num < 2) {
    return;
  }
  int seg;
  float f;
  curve_closest(curve, p, seg, f);
  if (math::distance(curve_co(curve, seg), p) < 1.0e-7f ||
      math::distance(curve_co(curve, seg + 1), p) < 1.0e-7f)
  {
    return;
  }
  const float stol = sheet_sample_tol(cu);
  const int n = curve->co_num;
  Vector<float3> co;
  for (int i = 0; i <= seg; i++) {
    co.append(curve_co(curve, i));
  }
  co.append(p);
  for (int i = seg + 1; i < n; i++) {
    co.append(curve_co(curve, i));
  }
  Vector<float2> uvs[2];
  CurveSheetEdge *edges[2] = {nullptr, nullptr};
  bool stale[2] = {false, false};
  for (int slot = 0; slot < 2; slot++) {
    const float *uv = curve_slot_uv(curve, slot);
    CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
    if (uv == nullptr || edge == nullptr) {
      stale[slot] = uv != nullptr;
      continue;
    }
    edges[slot] = edge;
    const float2 seed = math::interpolate(float2(&uv[seg * 2]), float2(&uv[(seg + 1) * 2]), f);
    float2 at = seed;
    Nurb *nu = nurb_at(cu, edge->nu_index);
    if (nu != nullptr && is_face_nurb(nu)) {
      project_point(nu, p, &seed, stol, at);
    }
    for (int i = 0; i <= seg; i++) {
      uvs[slot].append(float2(&uv[i * 2]));
    }
    uvs[slot].append(at);
    for (int i = seg + 1; i < n; i++) {
      uvs[slot].append(float2(&uv[i * 2]));
    }
  }
  curve_set_co(curve, co);
  for (int slot = 0; slot < 2; slot++) {
    if (edges[slot] != nullptr) {
      curve_set_slot(curve, slot, edges[slot], uvs[slot], edges[slot]->reversed != 0);
    }
    else if (stale[slot]) {
      curve_clear_slot(curve, slot);
    }
  }
}

/** The coedges of a loop from `v_from` to `v_to`. `preferred` disambiguates repeated vertices. */
static Vector<CurveSheetEdge *> loop_path(Curve *cu,
                                          const int loop_id,
                                          const int v_from,
                                          const int v_to,
                                          const CurveSheetEdge *preferred = nullptr)
{
  const Vector<CurveSheetEdge *> walk = edges_of_loop(cu, loop_id);
  const int n = int(walk.size());
  Vector<CurveSheetEdge *> fallback;
  for (int i = 0; i < n; i++) {
    if (walk[i]->vert_a_id != v_from) {
      continue;
    }
    Vector<CurveSheetEdge *> path;
    for (int k = 0; k < n; k++) {
      CurveSheetEdge *edge = walk[(i + k) % n];
      path.append(edge);
      if (edge->vert_b_id == v_to) {
        bool contains_preferred = preferred == nullptr;
        for (const CurveSheetEdge *path_edge : path) {
          contains_preferred |= path_edge == preferred;
        }
        if (contains_preferred) {
          return path;
        }
        if (fallback.is_empty()) {
          fallback = std::move(path);
        }
        break;
      }
    }
  }
  return fallback;
}

/**
 * Grow a carrier by `a` of its size on both ends of each direction in which it is linear
 * (two rows, order two), so a face on it can reach past where the carrier stopped. The
 * surface is the same map run further, so every UV on it moves by one affine map. Its
 * parameter sides are no longer its boundary: the coedges on them keep their curves and
 * become imprints.
 */
bool extend_linear_carrier(Curve *cu, const int nu_index, const float a)
{
  Nurb *nu = nurb_at(cu, nu_index);
  if (!is_face_nurb(nu)) {
    return false;
  }
  /* The #Nurb of a plane or a cylinder is run on too, also where its carrier is unbounded:
   * the fillet still solves on the #Nurb, not on the carrier. Running on along a linear
   * direction stays on the same surface, so the carrier keeps its kind. */
  const bool linear[2] = {
      nu->pntsu == 2 && nu->orderu == 2 && (nu->flagu & CU_NURB_CYCLIC) == 0,
      nu->pntsv == 2 && nu->orderv == 2 && (nu->flagv & CU_NURB_CYCLIC) == 0,
  };
  if (!linear[0] && !linear[1]) {
    return false;
  }
  /* Run on along a linear direction: each pair of points moves apart along their line.
   * That is the same surface only when the pair has one weight. */
  auto pair = [&](const int axis, const int k, BPoint *&r_p0, BPoint *&r_p1) {
    r_p0 = (axis == 0) ? &nu->bp[k * 2] : &nu->bp[k];
    r_p1 = (axis == 0) ? &nu->bp[k * 2 + 1] : &nu->bp[nu->pntsu + k];
  };
  for (int axis = 0; axis < 2; axis++) {
    const int pairs = (axis == 0) ? nu->pntsv : nu->pntsu;
    for (int k = 0; linear[axis] && k < pairs; k++) {
      BPoint *p0, *p1;
      pair(axis, k, p0, p1);
      if (p0->vec[3] != p1->vec[3]) {
        return false;
      }
    }
  }
  for (int axis = 0; axis < 2; axis++) {
    const int pairs = (axis == 0) ? nu->pntsv : nu->pntsu;
    for (int k = 0; linear[axis] && k < pairs; k++) {
      BPoint *p0, *p1;
      pair(axis, k, p0, p1);
      const float3 a0(p0->vec), a1(p1->vec);
      copy_v3_v3(p0->vec, a0 + (a0 - a1) * a);
      copy_v3_v3(p1->vec, a1 + (a1 - a0) * a);
    }
  }
  carrier_nurb_moved(cu, nu_index);
  /* Each linear direction runs on by `a` at both ends: its UV is squeezed into the middle. */
  const float scale = 1.0f / (1.0f + 2.0f * a);
  SheetPatchMap map;
  for (int axis = 0; axis < 2; axis++) {
    if (linear[axis]) {
      (axis == 0 ? map.col_u.x : map.col_v.y) = scale;
      map.b[axis] = a * scale;
    }
  }
  return sheet_patch_remap(cu, nu_index, map, SheetSideRule::ToTrim);
}

/**
 * Which way a face leaves a shared edge: across the edge tangent `t` at `mid`, normal to the
 * face normal `n`. A probe just off the edge, either way, has to land on the carrier close by
 * and inside the loops of the face. `len` is the length of the edge.
 */
bool face_inward_dir(Curve *cu,
                            const CurveSheetFace *face,
                            const Nurb *nu,
                            const float3 &n,
                            const float3 &t,
                            const float3 &mid,
                            const float len,
                            float3 &r_dir)
{
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const float flat = std::max(tol, stol);
  const float3 d = math::normalize(math::cross(n, t));
  NurbRegion region;
  region_add_face(cu, region, face->face_id);
  /* The probe has to land on the face, which can be narrower than the sheet tolerance: the
   * strip between a rounded corner and its neighbors. Shorter probes are tried until one
   * side lands and the other does not. Off a curved face a probe along the tangent plane
   * leaves the surface by about h^2 / (2 radius), so the acceptance follows the probe. */
  const float h0 = std::max(0.01f * len, 8.0f * tol);
  for (float h = h0; h >= std::max(1.0e-3f * len, 1.0e-6f); h *= 0.25f) {
    const float accept = (h == h0) ? std::max(flat, 0.5f * h) : 0.5f * h;
    bool inside[2] = {false, false};
    for (int s = 0; s < 2; s++) {
      const float3 probe = mid + d * (s == 0 ? h : -h);
      float2 uv;
      const float dd = project_point(nu, probe, nullptr, stol, uv);
      inside[s] = dd <= accept && region_contains(region, uv);
      if (getenv("CORNER_DEBUG")) {
        fprintf(stderr, "INWARD face=%d h=%g s=%d dist=%g accept=%g uv=(%g,%g) region=%d whole=%d\n", face->face_id, h, s, dd, accept, uv.x, uv.y, int(region_contains(region, uv)), int(region.whole));
      }
    }
    if (inside[0] != inside[1]) {
      r_dir = inside[0] ? d : -d;
      return true;
    }
  }
  if (getenv("CORNER_DEBUG")) {
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      if (loop.face_id != face->face_id) {
        continue;
      }
      fprintf(stderr, "LOOP %d kind=%d\n", loop.loop_id, loop.kind);
      for (CurveSheetEdge *edge : edges_of_loop(cu, loop.loop_id)) {
        Vector<float2> uv;
        coedge_uv(cu, edge, uv);
        fprintf(stderr, "  CO %d side=%d curve=%d n=%d", edge->edge_id, edge->side, edge->curve_id, int(uv.size()));
        for (const float2 &p : uv) {
          fprintf(stderr, " (%.3f,%.3f)", p.x, p.y);
        }
        fprintf(stderr, "\n");
      }
    }
  }
  return false;
}

/**
 * The section of a fillet or chamfer across a shared edge, in the plane across the edge
 * through the point the face sections are taken from. `da` and `db` are the directions in
 * which the faces leave the edge (#face_inward_dir).
 */
static bool fillet_solve_section(const FilletFaceSection &sa,
                                 const FilletFaceSection &sb,
                                 const float3 &da,
                                 const float3 &db,
                                 const float radius,
                                 const bool chamfer,
                                 FilletSection &r_sec,
                                 const char **r_err)
{
  const float theta = acosf(clamp_f(math::dot(da, db), -1.0f, 1.0f));
  if (theta < DEG2RADF(2.0f) || theta > DEG2RADF(178.0f)) {
    *r_err = "The faces of the edge are almost flat or folded onto each other";
    return false;
  }
  /* Across each face's tangent at the edge, toward the other face: the side of the fillet. */
  const float3 in_a = math::normalize(db - da * math::dot(da, db));
  const float3 in_b = math::normalize(da - db * math::dot(da, db));
  FilletSection &sec = r_sec;
  if (chamfer) {
    /* Both cuts from the edge, measured straight across. The second face can take another distance. */
    const float state_b = sheet_state().chamfer_distance_b;
    const float distance_b = (state_b > 0.0f) ? state_b : radius;
    auto cut_at = [&](const FilletFaceSection &fs, const float3 &d, const float distance) {
      if (!fs.round) {
        return d * distance;
      }
      const float angle = 2.0f * asinf(std::min(distance / (2.0f * fs.radius), 1.0f));
      return fs.center + (fs.normal * cosf(angle) + d * sinf(angle)) * fs.radius;
    };
    sec.count = 2;
    sec.off[0] = cut_at(sa, da, radius);
    sec.off[1] = cut_at(sb, db, distance_b);
    return true;
  }
  /* The fillet circle: at `radius` from both sections, on the side between the faces.
   * Newton in the plane across the edge, from the circle two planes would take. */
  auto dist = [&](const FilletFaceSection &fs, const float3 &in, const float3 &o, float3 &r_grad) {
    if (!fs.round) {
      r_grad = in;
      return math::dot(o, in) - radius;
    }
    const float3 r = o - fs.center;
    const float l = std::max(math::length(r), 1.0e-12f);
    /* With the axis on the fillet side, the fillet rolls inside the circle. */
    const bool inside = math::dot(fs.center, in) > 0.0f;
    r_grad = inside ? -r / l : r / l;
    return inside ? fs.radius - l - radius : l - fs.radius - radius;
  };
  float3 o = math::normalize(da + db) * (radius / sinf(theta * 0.5f));
  float res = 1.0e30f;
  for (int iter = 0; iter < 50; iter++) {
    float3 ga, gb;
    const float f0 = dist(sa, in_a, o, ga);
    const float f1 = dist(sb, in_b, o, gb);
    res = std::max(fabsf(f0), fabsf(f1));
    if (res < 1.0e-7f) {
      break;
    }
    const float a11 = math::dot(ga, da), a12 = math::dot(ga, in_a);
    const float a21 = math::dot(gb, da), a22 = math::dot(gb, in_a);
    const float det = a11 * a22 - a12 * a21;
    if (fabsf(det) < 1.0e-12f) {
      break;
    }
    o += da * ((a12 * f1 - a22 * f0) / det) + in_a * ((a21 * f0 - a11 * f1) / det);
  }
  auto foot = [&](const FilletFaceSection &fs, const float3 &in) {
    return fs.round ? fs.center + math::normalize(o - fs.center) * fs.radius : o - in * radius;
  };
  const float3 ta = foot(sa, in_a);
  const float3 tb = foot(sb, in_b);
  const float3 ua = math::normalize(ta - o);
  const float3 ub = math::normalize(tb - o);
  const float w = cosf(0.5f * acosf(clamp_f(math::dot(ua, ub), -1.0f, 1.0f)));
  if (res > 1.0e-5f * std::max(1.0f, radius) || math::dot(ta, da) <= 0.0f ||
      math::dot(tb, db) <= 0.0f || w < 0.05f)
  {
    *r_err = "No fillet of this radius fits between the faces of the edge";
    return false;
  }
  /* Rational quadratic: the tangent points, and where the tangents there cross. */
  sec.count = 3;
  sec.off[0] = ta;
  sec.off[1] = o + math::normalize(ua + ub) * (radius / w);
  sec.off[2] = tb;
  sec.weight[1] = w;
  sec.center = o;
  sec.radius = radius;
  return true;
}

static bool sheet_fillet_one(
    Object *ob, CurveSheetEdge *edge, const float radius, const bool chamfer, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const float flat = std::max(tol, stol);
  CurveSheetEdge *ea = edge;
  CurveSheetEdge *eb = edge_by_id(cu, ea->partner_edge_id);
  CurveSheetCurve *curve = curve_by_id(cu, ea->curve_id);
  CurveSheetFace *fa = face_by_id(cu, ea->face_id);
  CurveSheetFace *fb = (eb != nullptr) ? face_by_id(cu, eb->face_id) : nullptr;
  if (eb == nullptr || curve == nullptr || eb->curve_id != ea->curve_id || fa == nullptr ||
      fb == nullptr || curve->co_num < 2)
  {
    *r_err = "The edge is not shared by two faces";
    return false;
  }
  Nurb *na = nurb_at(cu, fa->nu_index);
  Nurb *nb = nurb_at(cu, fb->nu_index);
  /* The edge runs from X, where its coedge on A starts, to Y. */
  const int vx = ea->vert_a_id;
  const int vy = ea->vert_b_id;
  const CurveSheetVertex *cx = vert_by_id(cu, vx);
  const CurveSheetVertex *cy = vert_by_id(cu, vy);
  if (cx == nullptr || cy == nullptr || vx == vy || eb->vert_a_id != vy || eb->vert_b_id != vx) {
    *r_err = "The edge has no clear ends";
    return false;
  }
  const float3 p0(cx->co);
  const float3 p1(cy->co);
  const float len = math::distance(p0, p1);
  if (len <= 8.0f * tol) {
    *r_err = "The edge is too short to fillet";
    return false;
  }
  float3 t;
  if (!coedge_line(cu, ea, p0, p1, flat, t)) {
    *r_err = "Fillet works on straight edges so far";
    return false;
  }
  FilletSweep along;
  along.dir = t;
  along.origin = p0;
  FilletFaceSection sa, sb;
  if (!face_section(cu, fa, along, flat, sa) || !face_section(cu, fb, along, flat, sb)) {
    *r_err = "Fillet works on planes and on cylinders along the edge so far";
    return false;
  }

  /* Which way each face leaves the edge, seen from the middle of the edge. */
  const float3 mid = (p0 + p1) * 0.5f;
  float3 da, db;
  if (!face_inward_dir(cu, fa, na, sa.normal, t, mid, len, da) ||
      !face_inward_dir(cu, fb, nb, sb.normal, t, mid, len, db))
  {
    *r_err = "Could not tell which side of the edge its faces lie on";
    return false;
  }
  FilletSection sec;
  if (!fillet_solve_section(sa, sb, da, db, radius, chamfer, sec, r_err)) {
    return false;
  }

  /* The faces at the two corners: across the coedges of A and B that meet each corner. A loop
   * of two coedges is a face whose whole boundary is the edge and one other: a strip between
   * the edge and a single neighbour, as the side of a bore cut through a plate. Its "next
   * coedge" past the corner is that one neighbour, which both ends of the edge take.
   * `FILLET_STRIP=0` takes back the older answer, that only a loop of three or more could
   * carry a fillet end. It is a diagnostic, not a setting. */
  const Vector<CurveSheetEdge *> walk_a = edges_of_loop(cu, ea->loop_id);
  const Vector<CurveSheetEdge *> walk_b = edges_of_loop(cu, eb->loop_id);
  const int ia = int(walk_a.first_index_of_try(ea));
  const int ib = int(walk_b.first_index_of_try(eb));
  const int na_n = int(walk_a.size());
  const int nb_n = int(walk_b.size());
  static const bool strip_loops = []() {
    const char *env = getenv("FILLET_STRIP");
    return env == nullptr || env[0] != '0';
  }();
  const int min_loop = strip_loops ? 2 : 3;
  if (ia < 0 || ib < 0 || na_n < min_loop || nb_n < min_loop) {
    *r_err = "The edge is not on two closed loops";
    if (fillet_why_on()) {
      fprintf(stderr, "FILLET_WHY shell-loops na=%d nb=%d\n", na_n, nb_n);
    }
    return false;
  }
  FilletEnd ends[2];
  ends[0].vert = vx;
  ends[0].on_a = walk_a[(ia + na_n - 1) % na_n];
  ends[0].on_b = walk_b[(ib + 1) % nb_n];
  ends[1].vert = vy;
  ends[1].on_a = walk_a[(ia + 1) % na_n];
  ends[1].on_b = walk_b[(ib + nb_n - 1) % nb_n];
  if (ends[0].on_a->vert_b_id != vx || ends[0].on_b->vert_a_id != vx ||
      ends[1].on_a->vert_a_id != vy || ends[1].on_b->vert_b_id != vy)
  {
    *r_err = "The loops around the edge do not close at its corners";
    return false;
  }
  for (FilletEnd &end : ends) {
    const CurveSheetEdge *pa = edge_by_id(cu, end.on_a->partner_edge_id);
    const CurveSheetEdge *pb = edge_by_id(cu, end.on_b->partner_edge_id);
    if (pa == nullptr || pb == nullptr || pa->face_id != pb->face_id ||
        pa->loop_id != pb->loop_id || pa->face_id == fa->face_id || pa->face_id == fb->face_id)
    {
      *r_err = "The neighboring coedges do not share one third-face loop";
      return false;
    }
    end.face = face_by_id(cu, pa->face_id);
    end.loop_id = pa->loop_id;
    if (end.face == nullptr || !is_face_nurb(nurb_at(cu, end.face->nu_index))) {
      *r_err = "A corner of the edge has no face beyond it";
      return false;
    }
  }

  /* End sections: each point of the section, run along the edge, meets the end face. An
   * end face that grows over the corner can need more of its carrier than there is: a
   * carrier that is linear across is run further and the section tried again. */
  const int steps = chamfer ? 8 : 16;
  for (FilletEnd &end : ends) {
    const Nurb *nc = nurb_at(cu, end.face->nu_index);
    const float want = math::dot(float3(vert_by_id(cu, end.vert)->co) - p0, t);
    float lambda = want;
    float2 uv(0.5f);
    bool extended = false;
    for (int j = 0; j <= steps; j++) {
      const float v = float(j) / float(steps);
      const float3 orig = p0 + sec.at(v);
      const float last = lambda;
      bool ok = j > 0 && line_face_newton(nc, orig, t, lambda, uv) &&
                fabsf(lambda - last) < 0.25f * len;
      if (!ok) {
        ok = line_face_hit(nc, orig, t, want, lambda, uv);
      }
      if (!ok && !extended && extend_linear_carrier(cu, end.face->nu_index, SHEET_EXTEND)) {
        extended = true;
        end.co.clear();
        end.lambda.clear();
        end.v.clear();
        end.uv.clear();
        lambda = want;
        j = -1;
        continue;
      }
      if (!ok) {
        *r_err = "The fillet does not reach the face at a corner of the edge";
        return false;
      }
      end.co.append(orig + t * lambda);
      end.lambda.append(lambda);
      end.v.append(v);
      end.uv.append(uv);
    }
  }
  for (int j = 0; j <= steps; j++) {
    if (ends[0].lambda[j] >= ends[1].lambda[j] - 4.0f * tol) {
      *r_err = "The ends of the fillet cross each other";
      return false;
    }
  }
  /* Where each end section meets the faces of the edge. Mostly on the coedge of that face at
   * the corner, which is then cut there. Where the end face turns away from the edge, as at
   * the rim of a pocket, the section starts past the corner, on where that coedge would run
   * on: the end face grows over the corner and the coedge is carried on to the section. */
  enum { END_CUT, END_CARRY };
  const float near = std::max(4.0f * tol, 4.0f * stol);
  int mode[2][2];
  /* For a carried coedge: samples on the face plane and the end face, corner to section. */
  Vector<float3> carry[2][2];
  for (int e = 0; e < 2; e++) {
    const FilletEnd &end = ends[e];
    const float3 corner(vert_by_id(cu, end.vert)->co);
    const Nurb *nc = nurb_at(cu, end.face->nu_index);
    for (int s = 0; s < 2; s++) {
      const float3 p = (s == 0) ? end.co.first() : end.co.last();
      const float from_corner = math::distance(p, corner);
      if (from_corner <= tol) {
        *r_err = "The radius is too small";
        return false;
      }
      /* Past the corner the closest point of the coedge is the corner itself. */
      const float off = coedge_distance(cu, (s == 0) ? end.on_a : end.on_b, p);
      if (off <= near && off < 0.5f * from_corner) {
        mode[e][s] = END_CUT;
        continue;
      }
      mode[e][s] = END_CARRY;
      const CurveSheetFace *face = (s == 0) ? fa : fb;
      const Nurb *nu = (s == 0) ? na : nb;
      NurbRegion region;
      region_add_face(cu, region, face->face_id);
      float2 seed(0.5f), seed_f(0.5f);
      bool seeded = false;
      for (int k = 0; k <= 8; k++) {
        float3 q = math::interpolate(corner, p, float(k) / 8.0f);
        if (k > 0 && k < 8) {
          /* Alternate projections onto the end face and the face of the edge meet on both. */
          for (int iter = 0; iter < 64; iter++) {
            float2 uv;
            project_point(nc, q, seeded ? &seed : nullptr, stol, uv);
            seed = uv;
            float3 on_c;
            sheet_face_point(nc, uv.x, uv.y, on_c);
            float2 uv_f;
            project_point(nu, on_c, seeded ? &seed_f : nullptr, stol, uv_f);
            seed_f = uv_f;
            seeded = true;
            float3 next;
            sheet_face_point(nu, uv_f.x, uv_f.y, next);
            const bool done = math::distance(next, q) < 1.0e-7f;
            q = next;
            if (done) {
              break;
            }
          }
          float2 uv_c, uv_f;
          if (project_point(nc, q, &seed, stol, uv_c) > flat ||
              project_point(nu, q, nullptr, stol, uv_f) > flat || !region_contains(region, uv_f))
          {
            *r_err = "The radius is too large for the faces next to the edge";
            return false;
          }
        }
        carry[e][s].append(q);
      }
    }
    if (mode[e][0] == END_CARRY && mode[e][1] == END_CARRY) {
      *r_err = "A face at a corner of the edge turns away from both faces of the edge";
      return false;
    }
  }
  auto line_inside =
      [&](const CurveSheetFace *face, const Nurb *nu, const float3 &a, const float3 &b) {
        NurbRegion region;
        region_add_face(cu, region, face->face_id);
        for (int k = 1; k < 8; k++) {
          float2 uv;
          const float3 p = math::interpolate(a, b, float(k) / 8.0f);
          if (project_point(nu, p, nullptr, stol, uv) > flat || !region_contains(region, uv)) {
            return false;
          }
        }
        return true;
      };
  if (!line_inside(fa, na, ends[0].co.first(), ends[1].co.first()) ||
      !line_inside(fb, nb, ends[0].co.last(), ends[1].co.last()))
  {
    *r_err = "The radius is too large for the faces next to the edge";
    return false;
  }

  /* A vertex where each end section starts and stops. A cut coedge is split there, on an
   * exact sample so the vertex lies on both faces; a cut alone leaves a valid sheet, so a
   * failure below only leaves extra vertices. `walk_v` is where the walks to replace start
   * and stop: the cut, or the corner when the coedge is carried on. */
  int sec_v[2][2];
  int walk_v[2][2];
  /* `FILLET_FAR_END=0` splits next to the far end again, to measure what the snap below is
   * worth. It is a diagnostic, not a setting. */
  static const bool far_end_snap = []() {
    const char *env = getenv("FILLET_FAR_END");
    return env == nullptr || env[0] != '0';
  }();
  for (int e = 0; e < 2; e++) {
    for (int s = 0; s < 2; s++) {
      const float3 p = (s == 0) ? ends[e].co.first() : ends[e].co.last();
      if (mode[e][s] == END_CARRY) {
        sec_v[e][s] = vert_new(cu, p)->vert_id;
        walk_v[e][s] = ends[e].vert;
        continue;
      }
      CurveSheetEdge *ce = (s == 0) ? ends[e].on_a : ends[e].on_b;
      /* Within the sheet tolerance of the far end of the edge is that end: a split there
       * would leave a vertex the audit counts as a duplicate of it. A box face cut by a
       * cylinder, filleted round, puts the straight sides' fillets 0.0088 from the end of the
       * arcs' fillets at r=0.02. The whole edge is then the piece past the corner. */
      {
        const int far = (ce->vert_a_id == ends[e].vert) ? ce->vert_b_id : ce->vert_a_id;
        const CurveSheetVertex *fv = vert_by_id(cu, far);
        if (far_end_snap && far != ends[e].vert && fv != nullptr &&
            math::distance(float3(fv->co), p) <= tol)
        {
          sec_v[e][s] = walk_v[e][s] = far;
          continue;
        }
      }
      if (CurveSheetCurve *c = curve_by_id(cu, ce->curve_id)) {
        curve_insert_sample(cu, c, p);
      }
      sec_v[e][s] = walk_v[e][s] = split_edge_at_point(cu, ce, p);
      if (sec_v[e][s] == 0 || sec_v[e][s] == ends[e].vert) {
        *r_err = "Could not cut the faces next to the edge";
        return false;
      }
    }
  }
  sheet_order_loops(cu);

  /* What the new edges replace: on A the walk from X to Y through the edge, on B the same
   * backwards, and on each end face the walk around its corner. */
  const Vector<CurveSheetEdge *> paths[4] = {
      loop_path(cu, ea->loop_id, walk_v[0][0], walk_v[1][0]),
      loop_path(cu, eb->loop_id, walk_v[1][1], walk_v[0][1]),
      loop_path(cu, ends[0].loop_id, walk_v[0][1], walk_v[0][0]),
      loop_path(cu, ends[1].loop_id, walk_v[1][0], walk_v[1][1]),
  };
  auto through = [](const Vector<CurveSheetEdge *> &path, const int vert) {
    for (int i = 0; i + 1 < path.size(); i++) {
      if (path[i]->vert_b_id == vert) {
        return true;
      }
    }
    return false;
  };
  bool simple = paths[0].contains(ea) && paths[1].contains(eb);
  for (int e = 0; e < 2; e++) {
    const Vector<CurveSheetEdge *> &path = paths[2 + e];
    const bool both_cut = mode[e][0] == END_CUT && mode[e][1] == END_CUT;
    simple = simple && !path.is_empty() && (!both_cut || through(path, ends[e].vert));
  }
  Vector<CurveSheetEdge *> gone;
  for (const Vector<CurveSheetEdge *> &path : paths) {
    gone.extend(path);
  }
  for (const CurveSheetEdge *g : gone) {
    simple = simple && g->partner_edge_id != 0 &&
             gone.contains(edge_by_id(cu, g->partner_edge_id));
  }
  if (!simple) {
    *r_err = "The corners of the edge are not simple enough to fillet";
    return false;
  }

  /* The fillet face: linear along the edge, the section across. It runs a little past both
   * ends so its loop, not its sides, bounds it there. */
  float lo = 1.0e30f, hi = -1.0e30f;
  for (const FilletEnd &end : ends) {
    for (const float lambda : end.lambda) {
      lo = std::min(lo, lambda);
      hi = std::max(hi, lambda);
    }
  }
  const float margin = std::max(radius, 0.05f * len);
  lo -= margin;
  hi += margin;
  Nurb *fnu = ed_nurb_new_surface(
      2, sec.count, 2, short(sec.count), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (fnu == nullptr) {
    *r_err = "Could not make the fillet face";
    return false;
  }
  for (int j = 0; j < sec.count; j++) {
    for (int i = 0; i < 2; i++) {
      BPoint &bp = fnu->bp[j * 2 + i];
      copy_v3_v3(bp.vec, p0 + t * (i == 0 ? lo : hi) + sec.off[j]);
      bp.vec[3] = sec.weight[j];
    }
  }
  BLI_addtail(&cu->nurb, fnu);
  CurveSheetFace *ff = MEM_callocN<CurveSheetFace>("CurveSheetFillet");
  ff->face_id = sheet_id(cu);
  sheet_delta_link_edge(cu, ea->edge_id, ea->partner_edge_id, ff->face_id, chamfer ? SROLE_CHAMFER : SROLE_FILLET);
  sheet_delta_link(cu, ea->curve_id, ff->face_id, SREL_GENERATED, chamfer ? SROLE_CHAMFER : SROLE_FILLET);
  ff->nu_index = nurb_index(cu, fnu);
  ff->tolerance = tol;
  ff->flag = CU_SHEET_FACE_FILLET;
  ff->role = CU_SURF_ROLE_FILLET;
  BLI_addtail(&cu->sheet_faces, ff);
  /* The section carried along the edge: a cylinder, a plane for a chamfer. */
  carrier_set_fillet(cu, face_carrier(cu, ff), along, sec);
  CurveSheetLoop *fl = MEM_callocN<CurveSheetLoop>("CurveSheetFilletLoop");
  fl->loop_id = sheet_id(cu);
  fl->face_id = ff->face_id;
  fl->kind = CU_SHEET_LOOP_OUTER;
  BLI_addtail(&cu->sheet_loops, fl);
  auto f_uv = [&](const float lambda, const float v) {
    return float2((lambda - lo) / (hi - lo), v);
  };
  auto flat_uv = [](const Span<float2> uv) {
    Vector<float> out;
    for (const float2 &p : uv) {
      out.append(p.x);
      out.append(p.y);
    }
    return out;
  };

  /* One new edge: its coedge on `face_a` runs `v_from` to `v_to` along `co`, the one on
   * `face_b` runs back. UV on `face_b` is `uv_b` when given; otherwise each side projects
   * `co`, seeded by `seeds_a` on `face_a` when given. */
  auto add_pair = [&](const CurveSheetFace *face_a,
                      const int loop_a,
                      const CurveSheetFace *face_b,
                      const int loop_b,
                      const int v_from,
                      const int v_to,
                      Vector<float3> co,
                      const Vector<float2> *seeds_a,
                      const Vector<float2> *uv_b,
                      const char continuity) {
    co.first() = float3(vert_by_id(cu, v_from)->co);
    co.last() = float3(vert_by_id(cu, v_to)->co);
    auto project = [&](Nurb *nu, const Vector<float2> *seeds) {
      Vector<float2> uv(co.size());
      for (int i = 0; i < co.size(); i++) {
        const float2 seed = (seeds != nullptr) ? (*seeds)[i] :
                                                 (i > 0 ? uv[i - 1] : float2(0.5f));
        project_point(nu, co[i], (seeds != nullptr || i > 0) ? &seed : nullptr, stol, uv[i]);
      }
      return uv;
    };
    Nurb *nu_a = nurb_at(cu, face_a->nu_index);
    Nurb *nu_b = nurb_at(cu, face_b->nu_index);
    const Vector<float2> ua = project(nu_a, seeds_a);
    const Vector<float2> ub = (uv_b != nullptr) ? *uv_b : project(nu_b, nullptr);
    CurveSheetEdge *own = make_span_edge(
        cu, loop_a, face_a->face_id, face_a->nu_index, v_from, v_to, 0);
    CurveSheetEdge *rev = make_span_edge(
        cu, loop_b, face_b->face_id, face_b->nu_index, v_to, v_from, 0);
    own->continuity = continuity;
    rev->continuity = continuity;
    CurveSheetCurve *c = curve_new(cu, co);
    curve_set_slot(c, 0, own, ua, false);
    curve_set_slot(c, 1, rev, ub, true);
    c->vert_a_id = v_from;
    c->vert_b_id = v_to;
    curve_measure(cu, c);
    curve_set_between(cu, c);
    make_share(cu, ob, own, rev);
    own->surf_curve_id = sheet_pcurve(cu, ob, nu_a, flat_uv(ua));
    rev->surf_curve_id = sheet_pcurve(cu, ob, nu_b, flat_uv(ub));
    return c;
  };
  /* Tangent lines, sampled so the fillet face can be followed along them. */
  auto tangent_line = [&](const float3 &a,
                          const float3 &b,
                          const float v,
                          Vector<float3> &r_co,
                          Vector<float2> &r_on_fillet) {
    for (int k = 0; k <= 8; k++) {
      const float3 p = math::interpolate(a, b, float(k) / 8.0f);
      r_co.append(p);
      r_on_fillet.append(f_uv(math::dot(p - p0, t), v));
    }
  };
  {
    Vector<float3> co;
    Vector<float2> on_f;
    tangent_line(ends[0].co.first(), ends[1].co.first(), 0.0f, co, on_f);
    curve_set_spring(
        cu,
        add_pair(fa, ea->loop_id, ff, fl->loop_id, sec_v[0][0], sec_v[1][0], co, nullptr, &on_f, chamfer ? 0 : 1),
        along,
        sec,
        0.0f);
  }
  {
    Vector<float3> co;
    Vector<float2> seeds, on_f;
    for (int j = steps; j >= 0; j--) {
      co.append(ends[0].co[j]);
      seeds.append(ends[0].uv[j]);
      on_f.append(f_uv(ends[0].lambda[j], ends[0].v[j]));
    }
    add_pair(ends[0].face,
             ends[0].loop_id,
             ff,
             fl->loop_id,
             sec_v[0][1],
             sec_v[0][0],
             co,
             &seeds,
             &on_f,
             0);
  }
  {
    Vector<float3> co;
    Vector<float2> on_f;
    tangent_line(ends[1].co.last(), ends[0].co.last(), 1.0f, co, on_f);
    curve_set_spring(
        cu,
        add_pair(fb, eb->loop_id, ff, fl->loop_id, sec_v[1][1], sec_v[0][1], co, nullptr, &on_f, chamfer ? 0 : 1),
        along,
        sec,
        1.0f);
  }
  {
    Vector<float2> on_f;
    for (int j = 0; j <= steps; j++) {
      on_f.append(f_uv(ends[1].lambda[j], ends[1].v[j]));
    }
    add_pair(ends[1].face,
             ends[1].loop_id,
             ff,
             fl->loop_id,
             sec_v[1][0],
             sec_v[1][1],
             ends[1].co,
             &ends[1].uv,
             &on_f,
             0);
  }
  /* Carried coedges: A runs X to its section and on from its section to Y, B the other way;
   * the end faces take the other side. */
  for (int e = 0; e < 2; e++) {
    for (int s = 0; s < 2; s++) {
      if (mode[e][s] != END_CARRY) {
        continue;
      }
      const CurveSheetFace *face = (s == 0) ? fa : fb;
      const int loop = (s == 0) ? ea->loop_id : eb->loop_id;
      /* Out of the corner on A at X and on B at Y, into it otherwise. */
      const bool out = (s == 0) == (e == 0);
      Vector<float3> co = carry[e][s];
      if (!out) {
        std::reverse(co.begin(), co.end());
      }
      const int corner = ends[e].vert;
      add_pair(face,
               loop,
               ends[e].face,
               ends[e].loop_id,
               out ? corner : sec_v[e][s],
               out ? sec_v[e][s] : corner,
               co,
               nullptr,
               nullptr,
               0);
    }
  }

  /* The edge, its corners, and the coedges around them go. */
  for (CurveSheetEdge *g : gone) {
    curve_release(cu, g);
    sheet_unlink(cu, &cu->sheet_edges, g);
    MEM_freeN(g);
  }
  for (const int vert : {vx, vy}) {
    bool used = false;
    for (const CurveSheetEdge &it : cu->sheet_edges) {
      used |= it.vert_a_id == vert || it.vert_b_id == vert;
    }
    for (const CurveSheetCurve &it : cu->sheet_curves) {
      used |= it.vert_a_id == vert || it.vert_b_id == vert;
    }
    CurveSheetVertex *v = vert_by_id(cu, vert);
    if (v != nullptr && !used) {
      sheet_unlink(cu, &cu->sheet_verts, v);
      MEM_freeN(v);
    }
    else if (v != nullptr) {
      /* Left between a carried coedge and the one it carries on: one edge again. */
      sheet_dissolve_vertex(cu, vert);
    }
  }
  sheet_order_loops(cu);
  sheet_rebuild(ob);
  return true;
}
