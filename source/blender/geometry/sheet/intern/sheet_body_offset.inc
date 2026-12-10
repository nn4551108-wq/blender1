/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Offsetting a face along its normal, and thickening or hollowing a sheet.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

static void move_side(Nurb *nu, int side, float distance)
{
  const int nu_u = nu->pntsu;
  const int nu_v = nu->pntsv;
  for (int i = 0; i < ((side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1) ? nu_u : nu_v); i++)
  {
    int u = 0, v = 0, iu = 0, iv = 0;
    switch (side) {
      case CU_SHEET_SIDE_U1:
        u = nu_u - 1;
        v = i;
        iu = -1;
        break;
      case CU_SHEET_SIDE_V1:
        u = i;
        v = nu_v - 1;
        iv = -1;
        break;
      case CU_SHEET_SIDE_U0:
        u = 0;
        v = nu_v - 1 - i;
        iu = 1;
        break;
      default:
        u = i;
        v = 0;
        iv = 1;
        break;
    }
    float boundary[3], inner[3], dir[3];
    bp_get(nu, u, v, boundary);
    bp_get(nu, u + iu, v + iv, inner);
    sub_v3_v3v3(dir, boundary, inner);
    if (normalize_v3(dir) < 1.0e-8f) {
      continue;
    }
    madd_v3_v3fl(nu->bp[v * nu_u + u].vec, dir, distance);
  }
}

/**
 * Move the side of the face that the laminar edge `edge` is on by `distance` and rebuild, the
 * operator and its replay alike. The face is MODIFIED, and the laminar edge on that side after
 * the rebuild is made from the old one (N3): it stays the same edge for what comes after. Closes
 * the epoch at `extend.commit`. The new edge, or 0.
 */
int sheet_extend_side(Object *ob, CurveSheetEdge *edge, const float distance)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  Nurb *nu = nurb_at(cu, edge->nu_index);
  const int side = edge->side;
  const int old_edge = edge->edge_id;
  const int old_face = edge->face_id;
  move_side(nu, side, distance);
  sheet_rebuild(ob);
  cu = id_cast<Curve *>(ob->data);
  int recorded = 0;
  for (const CurveSheetEdge &it : cu->sheet_edges) {
    if (it.partner_edge_id == 0 && it.side == side && it.face_id == old_face) {
      recorded = it.edge_id;
      break;
    }
  }
  sheet_delta_link(cu, old_face, old_face, SREL_MODIFIED);
  if (recorded != 0) {
    sheet_delta_link(cu, old_edge, recorded, SREL_GENERATED);
  }
  sheet_validate(ob, "extend.commit");
  return recorded;
}

static Nurb *offset_face(const Nurb *src, float distance)
{
  Nurb *nu = BKE_nurb_duplicate(src);
  if (nu == nullptr) {
    return nullptr;
  }
  for (int v = 0; v < nu->pntsv; v++) {
    for (int u = 0; u < nu->pntsu; u++) {
      float c[3], cu0[3], cv0[3], du[3], dv[3], n[3];
      bp_get(nu, u, v, c);
      bp_get(nu, u + 1, v, cu0);
      bp_get(nu, u, v + 1, cv0);
      if (u + 1 >= nu->pntsu) {
        bp_get(nu, u - 1, v, cu0);
        sub_v3_v3v3(du, c, cu0);
      }
      else {
        sub_v3_v3v3(du, cu0, c);
      }
      if (v + 1 >= nu->pntsv) {
        bp_get(nu, u, v - 1, cv0);
        sub_v3_v3v3(dv, c, cv0);
      }
      else {
        sub_v3_v3v3(dv, cv0, c);
      }
      cross_v3_v3v3(n, du, dv);
      if (normalize_v3(n) < 1.0e-8f) {
        continue;
      }
      madd_v3_v3fl(nu->bp[v * nu->pntsu + u].vec, n, distance);
    }
  }
  return nu;
}

/**
 * Sample parameters of one open face direction, in its knot domain. A smooth direction is
 * sampled densely, with a sample on every C0 knot. An order 2 direction keeps one sample per
 * control row. `r_crease` marks the samples that sit on a crease.
 */
static void offset_dir_params(const float *knots,
                              int pnts,
                              int order,
                              Vector<float> &r_params,
                              Vector<bool> &r_crease)
{
  const int p = order - 1;
  if (order <= 2) {
    for (int i = 0; i < pnts; i++) {
      r_params.append(knots[i + 1]);
      r_crease.append(i > 0 && i < pnts - 1);
    }
    return;
  }
  const float lo = knots[p];
  const float hi = knots[pnts];
  if (!(hi > lo)) {
    return;
  }
  Vector<float> breaks = {lo};
  for (int k = p + 1; k < pnts;) {
    int mult = 1;
    while (k + mult < pnts && knots[k + mult] == knots[k]) {
      mult++;
    }
    if (mult >= p && knots[k] > lo && knots[k] < hi) {
      breaks.append(knots[k]);
    }
    k += mult;
  }
  breaks.append(hi);
  const int steps = bke::nurbs_fit::dense_sample_count(knot_spans(knots, pnts, order)) - 1;
  for (int b = 0; b + 1 < breaks.size(); b++) {
    const float a = breaks[b];
    const float e = breaks[b + 1];
    const int piece = std::max(2, int(std::round(float(steps) * (e - a) / (hi - lo))));
    for (int s = 0; s < piece; s++) {
      r_params.append(a + (e - a) * float(s) / float(piece));
      r_crease.append(s == 0 && b > 0);
    }
  }
  r_params.append(hi);
  r_crease.append(false);
}

/**
 * Unit normal of the face at domain parameters. A degenerate normal (a pole) is taken a
 * little toward the middle of the face.
 */
static bool offset_normal(const Nurb *nu, float u, float v, const float mid[2], float r_n[3])
{
  for (const float nudge : {0.0f, 1.0e-3f, 1.0e-2f}) {
    float p[3], du[3], dv[3];
    if (!face_eval_domain(
            nu, u + (mid[0] - u) * nudge, v + (mid[1] - v) * nudge, p, du, dv))
    {
      return false;
    }
    cross_v3_v3v3(r_n, du, dv);
    const float len = len_v3(r_n);
    if (len > 1.0e-6f * len_v3(du) * len_v3(dv) && len > 1.0e-20f) {
      mul_v3_fl(r_n, 1.0f / len);
      return true;
    }
  }
  return false;
}

/**
 * Exact offset of an open face that is smooth in at least one direction: dense samples of
 * S + distance * N, fitted cubic in the smooth directions. An order 2 direction keeps its
 * rows and order. Samples on a crease are mitered between the normals on both sides, so the
 * offset faces stay parallel to the source faces there.
 * \return null when the face cannot be evaluated or a fit misses the tolerance. The caller
 * then offsets the control net.
 */
static Nurb *offset_face_fit(const Nurb *src, float distance)
{
  if (!face_exact_ok(src) || (src->orderu <= 2 && src->orderv <= 2)) {
    return nullptr;
  }
  namespace fit = bke::nurbs_fit;
  Vector<float> pu, pv;
  Vector<bool> crease_u, crease_v;
  offset_dir_params(src->knotsu, src->pntsu, src->orderu, pu, crease_u);
  offset_dir_params(src->knotsv, src->pntsv, src->orderv, pv, crease_v);
  const int nu_n = int(pu.size());
  const int nv_n = int(pv.size());
  if (nu_n < 2 || nv_n < 2 || !(pu.last() > pu.first()) || !(pv.last() > pv.first())) {
    return nullptr;
  }
  Nurb *samples = ed_nurb_new_surface(nu_n, nv_n, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (samples == nullptr) {
    return nullptr;
  }
  const float ulo = pu.first(), uhi = pu.last();
  const float vlo = pv.first(), vhi = pv.last();
  const float mid[2] = {0.5f * (ulo + uhi), 0.5f * (vlo + vhi)};
  const float eps_u = 1.0e-4f * (uhi - ulo);
  const float eps_v = 1.0e-4f * (vhi - vlo);
  Vector<float3> pts;
  pts.reserve(int64_t(nu_n) * nv_n);
  for (int j = 0; j < nv_n; j++) {
    for (int i = 0; i < nu_n; i++) {
      float p[3];
      if (!face_eval_domain(src, pu[i], pv[j], p, nullptr, nullptr)) {
        BKE_nurb_free(samples);
        return nullptr;
      }
      /* One normal per side of every crease through this sample. */
      float n_side[4][3];
      int sides = 0;
      for (const int su : {-1, 1}) {
        if (su > 0 && !crease_u[i]) {
          continue;
        }
        for (const int sv : {-1, 1}) {
          if (sv > 0 && !crease_v[j]) {
            continue;
          }
          const float uu = crease_u[i] ? clamp_f(pu[i] + float(su) * eps_u, ulo, uhi) :
                                         pu[i];
          const float vv = crease_v[j] ? clamp_f(pv[j] + float(sv) * eps_v, vlo, vhi) :
                                         pv[j];
          if (!offset_normal(src, uu, vv, mid, n_side[sides])) {
            BKE_nurb_free(samples);
            return nullptr;
          }
          sides++;
        }
      }
      float n[3] = {0.0f, 0.0f, 0.0f};
      for (int k = 0; k < sides; k++) {
        add_v3_v3(n, n_side[k]);
      }
      if (normalize_v3(n) < 1.0e-8f) {
        copy_v3_v3(n, n_side[0]);
      }
      float cos_min = 1.0f;
      for (int k = 0; k < sides; k++) {
        cos_min = std::min(cos_min, dot_v3v3(n, n_side[k]));
      }
      madd_v3_v3fl(p, n, distance / std::max(cos_min, 0.25f));
      BPoint *bp = &samples->bp[j * nu_n + i];
      copy_v3_v3(bp->vec, p);
      bp->vec[3] = 1.0f;
      pts.append(float3(p));
    }
  }
  Vector<float> params_u(nu_n), params_v(nv_n);
  for (int i = 0; i < nu_n; i++) {
    params_u[i] = (uhi > ulo) ? (pu[i] - ulo) / (uhi - ulo) : 0.0f;
  }
  for (int j = 0; j < nv_n; j++) {
    params_v[j] = (vhi > vlo) ? (pv[j] - vlo) / (vhi - vlo) : 0.0f;
  }
  const float tol = fit::tolerance_from_points(pts);
  const bool smooth_u = src->orderu > 2;
  const bool smooth_v = src->orderv > 2;
  fit::FitStats stats_u, stats_v;
  Nurb *off = nullptr;
  if (smooth_u && smooth_v) {
    off = fit::fit_surface(*samples,
                           params_u,
                           params_v,
                           fit::default_order,
                           tol,
                           fit::max_fit_rows,
                           &stats_u,
                           &stats_v);
    /* A direction that missed would keep every sample row as order 2. */
    if (off != nullptr && (stats_u.rows == 0 || stats_v.rows == 0)) {
      BKE_nurb_free(off);
      off = nullptr;
    }
  }
  else if (smooth_u) {
    off = fit::fit_rows_u(
        *samples, params_u, fit::default_order, tol, fit::max_fit_rows, &stats_u);
  }
  else {
    off = fit::fit_rows_v(
        *samples, params_v, fit::default_order, tol, fit::max_fit_rows, &stats_v);
  }
  BKE_nurb_free(samples);
  if (off == nullptr) {
    return nullptr;
  }
  off->resolu = smooth_u ? short(fit::display_resolution(stats_u)) : src->resolu;
  off->resolv = smooth_v ? short(fit::display_resolution(stats_v)) : src->resolv;
  off->mat_nr = src->mat_nr;
  off->hide = src->hide;
  off->flag = src->flag;
  off->resol_trim = src->resol_trim;
  /* Both faces share the normalized parameters, so the UV trims carry over as before. */
  for (NurbTrim &nt : src->trims) {
    NurbTrim *dup = BKE_nurbTrim_duplicate(&nt);
    if (dup != nullptr) {
      dup->parent_nurb = off;
      BLI_addtail(&off->trims, dup);
    }
  }
  return off;
}

/**
 * Wall between one side of a face and the same side of its offset, ruled across the
 * thickness. Along a side that is smooth on the source it follows both boundaries: exact
 * samples, fitted cubic along the side. A polyline side or a face that cannot be evaluated
 * returns null, and the caller rules the control polygons as before.
 */
static Nurb *thicken_wall_fit(const Nurb *src, const Nurb *off, int side)
{
  namespace fit = bke::nurbs_fit;
  const bool along_u = side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1;
  if ((along_u ? src->orderu : src->orderv) <= 2 || !face_exact_ok(src) || !face_exact_ok(off)) {
    return nullptr;
  }
  const int n = fit::dense_sample_count(std::max(side_spans(src, side), side_spans(off, side)));
  Vector<float3> lo, hi;
  if (!side_samples(src, side, 0.0f, 1.0f, n, lo, nullptr) ||
      !side_samples(off, side, 0.0f, 1.0f, n, hi, nullptr))
  {
    return nullptr;
  }
  Nurb *wall = ed_nurb_new_surface(n, 2, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (wall == nullptr) {
    return nullptr;
  }
  Vector<float> params(n);
  Vector<float3> pts;
  for (int i = 0; i < n; i++) {
    params[i] = float(i) / float(n - 1);
    copy_v3_v3(wall->bp[i].vec, lo[i]);
    copy_v3_v3(wall->bp[n + i].vec, hi[i]);
    wall->bp[i].vec[3] = 1.0f;
    wall->bp[n + i].vec[3] = 1.0f;
    pts.append(lo[i]);
    pts.append(hi[i]);
  }
  fit::FitStats stats;
  Nurb *fitted = fit::fit_rows_u(*wall,
                                 params,
                                 fit::default_order,
                                 fit::tolerance_from_points(pts),
                                 fit::max_fit_rows,
                                 &stats);
  if (fitted == nullptr) {
    /* The exact rows still follow both boundaries. */
    return wall;
  }
  fitted->resolu = short(fit::display_resolution(stats));
  BKE_nurb_free(wall);
  return fitted;
}

/** Reverse the U direction of a surface: the rows of control points, and the U knots. */
static void thicken_reverse_u(Nurb *nu)
{
  for (int j = 0; j < nu->pntsv; j++) {
    BPoint *row = nu->bp + size_t(j) * nu->pntsu;
    std::reverse(row, row + nu->pntsu);
  }
  if (nu->knotsu != nullptr) {
    const int count = KNOTSU(nu);
    const float lo = nu->knotsu[0], hi = nu->knotsu[count - 1];
    std::reverse(nu->knotsu, nu->knotsu + count);
    for (int i = 0; i < count; i++) {
      nu->knotsu[i] = lo + hi - nu->knotsu[i];
    }
  }
}

/** The normal `du x dv` of a surface in the middle of its parameters. */
static float3 thicken_mid_normal(const Nurb *nu)
{
  float a[3], b[3], c[3], d[3];
  sheet_face_point(nu, 0.45f, 0.5f, a);
  sheet_face_point(nu, 0.55f, 0.5f, b);
  sheet_face_point(nu, 0.5f, 0.45f, c);
  sheet_face_point(nu, 0.5f, 0.55f, d);
  return math::cross(float3(b) - float3(a), float3(d) - float3(c));
}

/**
 * The walls between the sides of `src` named in `sides` and the same sides of `off`, which has
 * the same parameters, appended to `r_walls`. Each wall runs so its `du x dv` is on the same side
 * of the solid as that of `src`: into the solid when `into` is true, out of it otherwise. With
 * every surface pointing the same way, the orientation pass gives the shell one sense.
 * `orient` false keeps each wall as it is built.
 */
static void thicken_walls(const Nurb *src,
                          const Nurb *off,
                          const Span<int> sides,
                          const bool orient_walls,
                          const bool into,
                          Vector<Nurb *> &r_walls)
{
  auto orient = [&](Nurb *wall, const int side) {
    float p[3], inward[3];
    side_point(src, side, 0.5f, p, inward);
    const float facing = math::dot(thicken_mid_normal(wall), float3(inward));
    if (orient_walls && (facing > 0.0f) != into) {
      thicken_reverse_u(wall);
    }
    r_walls.append(wall);
  };
  for (const int side : sides) {
    if (Nurb *fitted = thicken_wall_fit(src, off, side)) {
      orient(fitted, side);
      continue;
    }
    const int count = (side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1) ? src->pntsu :
                                                                                 src->pntsv;
    if (count < 2) {
      continue;
    }
    Nurb *wall = ed_nurb_new_surface(count, 2, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
    if (wall == nullptr) {
      continue;
    }
    for (int i = 0; i < count; i++) {
      const float t = float(i) / float(count - 1);
      float p[3], q[3], inward[3];
      side_point(src, side, t, p, inward);
      side_point(off, side, t, q, inward);
      copy_v3_v3(wall->bp[i].vec, p);
      copy_v3_v3(wall->bp[count + i].vec, q);
      wall->bp[i].vec[3] = 1.0f;
      wall->bp[count + i].vec[3] = 1.0f;
    }
    orient(wall, side);
  }
}

/** The four walls between the sides of `src` and the same sides of `off`, as built. */
static void thicken_walls(const Nurb *src, const Nurb *off, Vector<Nurb *> &r_walls)
{
  const int all[4] = {0, 1, 2, 3};
  thicken_walls(src, off, Span<int>(all, 4), false, false, r_walls);
}

/**
 * Offset every face of an open sheet along its normal and close the slab with walls along its
 * open sides. -1 when the sheet has a face this cannot take (a trimmed one), before anything
 * changes; the caller checks that the result is one valid solid.
 */
static int thicken_sheet(Object *ob, float thickness, bool hollow)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  sheet_detach_shared(ob);
  sheet_rebuild(ob);
  cu = id_cast<Curve *>(ob->data);
  /* The open sides of each surface: a side shared with another face of the sheet gets no wall,
   * its offset meets the neighbor's. A trimmed face has no sides to wall. */
  Map<int, Vector<int>> open_sides;
  Set<std::pair<int, int>> shared_sides;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.side < 0) {
      return -1;
    }
    if (edge.partner_edge_id != 0) {
      shared_sides.add({edge.nu_index, edge.side});
    }
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id != 0) {
      continue;
    }
    /* A side open along one stretch and shared along another would have a wall over its
     * neighbor. */
    if (shared_sides.contains({edge.nu_index, edge.side})) {
      return -1;
    }
    Vector<int> &sides = open_sides.lookup_or_add_default(edge.nu_index);
    if (!sides.contains(edge.side)) {
      sides.append(edge.side);
    }
  }
  Vector<Nurb *> created;
  Vector<int> source_index;
  const float distance = hollow ? -fabsf(thickness) : thickness;
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    if (!is_face_nurb(&nu)) {
      index++;
      continue;
    }
    Nurb *off = offset_face_fit(&nu, distance);
    if (off == nullptr) {
      off = offset_face(&nu, distance);
    }
    if (off != nullptr) {
      /* The offset copies the parameters of its face, so its `du x dv` points the same way, out
       * of the slab where the face's points in (or the other way round). Turned, the two agree. */
      thicken_reverse_u(off);
      created.append(off);
      source_index.append(index);
    }
    index++;
  }
  const int face_count = int(created.size());
  for (int f = 0; f < face_count; f++) {
    Nurb *src = nurb_at(cu, source_index[f]);
    const Vector<int> *sides = open_sides.lookup_ptr(source_index[f]);
    if (src != nullptr && sides != nullptr) {
      /* The offset went along `du x dv` of the face for a positive distance: that normal points
       * into the slab, and the walls point in too. */
      Nurb *unturned = BKE_nurb_duplicate(created[f]);
      thicken_reverse_u(unturned);
      thicken_walls(src, unturned, *sides, true, distance > 0.0f, created);
      BKE_nurb_free(unturned);
    }
  }
  for (Nurb *nu : created) {
    BLI_addtail(&cu->nurb, nu);
  }
  const int face_count_made = int(created.size());
  cu->sheet_kind = CU_SHEET_KIND_SOLID;
  Set<int> old_faces;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    old_faces.add(face.face_id);
  }
  Map<int, int> source_face;
  for (int f = 0; f < face_count && f < source_index.size(); f++) {
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.nu_index == source_index[f]) {
        source_face.add(source_index[f], face.face_id);
      }
    }
  }
  sheet_rebuild(ob);
  cu = id_cast<Curve *>(ob->data);
  int made_i = 0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (old_faces.contains(face.face_id)) {
      continue;
    }
    const int src_nu = (made_i < source_index.size()) ? source_index[made_i] : -1;
    const int *src = source_face.lookup_ptr(src_nu);
    const bool wall = made_i >= face_count;
    sheet_delta_link(cu,
                     (src != nullptr) ? *src : 0,
                     face.face_id,
                     SREL_GENERATED,
                     wall ? SROLE_WALL : SROLE_OFFSET);
    made_i++;
  }
  return face_count_made;
}
