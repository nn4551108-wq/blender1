/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * UV trims and end clamps for a filled patch, and the guide curves across it.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

/**
 * Closed trim loop through the UV points. The points are exact samples of the
 * loop, so they are fitted rather than used as control points: sharp turns stay
 * exact corners and the loop closes on itself.
 */
void write_uv_trim(Nurb *nu, const Vector<float> &uv, int trim_type)
{
  Vector<float3> pts;
  for (int i = 0; i + 1 < int(uv.size()); i += 2) {
    const float3 co(uv[i], uv[i + 1], 0.0f);
    if (pts.is_empty() || math::distance(pts.last(), co) > 1.0e-6f) {
      pts.append(co);
    }
  }
  if (pts.size() > 1 && math::distance(pts.first(), pts.last()) <= 1.0e-6f) {
    pts.remove_last();
  }
  if (pts.size() < 3) {
    return;
  }
  Nurb *cnu = bke::nurbs_fit::fit_curve_or_polyline(
      pts, true, bke::nurbs_fit::tolerance_from_size(1.0f));
  if (cnu == nullptr) {
    return;
  }
  NurbTrim *nt = MEM_callocN<NurbTrim>("SheetTrimLoop");
  BLI_listbase_clear(&nt->nurb_list);
  nt->type = short(trim_type);
  nt->parent_nurb = nu;
  BLI_addtail(&nt->nurb_list, cnu);
  BLI_addtail(&nu->trims, nt);
}

static Nurb *find_fill_nurb(const Span<Object *> selected,
                            Object *sheet,
                            const Vector<ChainLink> &hole)
{
  for (Object *ob : selected) {
    if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || ob == sheet) {
      continue;
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    for (Nurb &nu : cu->nurb) {
      if (is_face_nurb(&nu)) {
        Nurb *dup = BKE_nurb_duplicate(&nu);
        if (dup != nullptr) {
          object_to_object(ob, sheet, dup);
          return dup;
        }
      }
    }
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  for (Nurb &nu : cu->nurb) {
    if (!is_face_nurb(&nu)) {
      continue;
    }
    const int index = nurb_index(cu, &nu);
    bool on_hole = false;
    for (const ChainLink &link : hole) {
      if (link.edge->nu_index == index) {
        on_hole = true;
        break;
      }
    }
    if (!on_hole) {
      return &nu;
    }
  }
  return nullptr;
}

void ed_surf_apply_end_clamp(Nurb *surf, int continuity, float tangent_scale)
{
  ed_surf_apply_end_clamps(surf, continuity, continuity, tangent_scale);
}

void ed_surf_apply_end_clamps(Nurb *surf, int start, int end, float tangent_scale)
{
  const int continuity = std::max(start, end);
  if (surf == nullptr || surf->bp == nullptr || continuity <= 0 || surf->pntsv < 3 ||
      (surf->flagv & CU_NURB_CYCLIC) != 0)
  {
    return;
  }
  tangent_scale = clamp_f(tangent_scale, 0.05f, 4.0f);
  const int nu = surf->pntsu;
  const int nv = surf->pntsv;
  auto clamp_end = [&](int row0, int row1, int row2, int dir, int continuity) {
    if (continuity <= 0) {
      return;
    }
    for (int u = 0; u < nu; u++) {
      BPoint *a = &surf->bp[row0 * nu + u];
      BPoint *b = &surf->bp[row1 * nu + u];
      float step[3];
      sub_v3_v3v3(step, b->vec, a->vec);
      mul_v3_fl(step, tangent_scale);
      copy_v3_v3(b->vec, a->vec);
      madd_v3_v3fl(b->vec, step, float(dir));
      if (continuity >= 2 && row2 >= 0 && row2 < nv) {
        BPoint *c = &surf->bp[row2 * nu + u];
        float linear[3];
        copy_v3_v3(linear, b->vec);
        add_v3_v3(linear, step);
        if (dir < 0) {
          sub_v3_v3v3(linear, b->vec, step);
        }
        interp_v3_v3v3(c->vec, c->vec, linear, 0.65f);
      }
    }
  };
  clamp_end(0, 1, (nv >= 4) ? 2 : -1, 1, start);
  clamp_end(nv - 1, nv - 2, (nv >= 4) ? nv - 3 : -1, 1, end);
}

/**
 * Point of control row `row` of `surf` at U parameter `u` (knot units), and the basis
 * weight of each control point of the row.
 */
static bool row_eval(const Nurb *surf, const int row, const float u, float r_co[3], Vector<float> &r_basis)
{
  const int n = surf->pntsu;
  const int order = surf->orderu;
  const int p = order - 1;
  const bool cyclic = (surf->flagu & CU_NURB_CYCLIC) != 0;
  if (surf->knotsu == nullptr || order < 2 || order > NURBS_MAX_ORDER || n < order) {
    return false;
  }
  const int npts = cyclic ? n + p : n;
  const int span = BKE_bspline_nz_basis_range(u, surf->knotsu, npts, order);
  float b[NURBS_MAX_ORDER][NURBS_MAX_ORDER] = {};
  BKE_bspline_basis_eval(u, span, surf->knotsu, npts + order, order, 0, b);
  r_basis = Vector<float>(n, 0.0f);
  double acc[4] = {0.0, 0.0, 0.0, 0.0};
  for (int j = 0; j <= p; j++) {
    int idx = span - p + j;
    if (idx < 0 || idx >= npts) {
      continue;
    }
    idx %= n;
    const BPoint &bp = surf->bp[row * n + idx];
    const double bw = double(b[0][j]) * bp.vec[3];
    for (int c = 0; c < 3; c++) {
      acc[c] += bw * bp.vec[c];
    }
    acc[3] += bw;
    r_basis[idx] += b[0][j];
  }
  if (!(fabs(acc[3]) > 1.0e-12)) {
    return false;
  }
  for (int c = 0; c < 3; c++) {
    r_co[c] = float(acc[c] / acc[3]);
  }
  return true;
}

/** Closest point of control row `row` to `p`: its U parameter, point, and basis. */
static float row_closest(const Nurb *surf, const int row, const float p[3], float r_co[3], Vector<float> &r_basis)
{
  float umin = 0.0f, umax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(surf), &umin, &umax, nullptr, nullptr);
  constexpr int N = 256;
  float best_u = umin;
  float best_d = 1.0e30f;
  float co[3];
  for (int i = 0; i <= N; i++) {
    const float u = umin + (umax - umin) * float(i) / float(N);
    if (row_eval(surf, row, u, co, r_basis) && len_v3v3(co, p) < best_d) {
      best_d = len_v3v3(co, p);
      best_u = u;
    }
  }
  /* Shrink around the best sample. */
  float lo = std::max(umin, best_u - (umax - umin) / float(N));
  float hi = std::min(umax, best_u + (umax - umin) / float(N));
  for (int it = 0; it < 30; it++) {
    const float m0 = lo + (hi - lo) / 3.0f;
    const float m1 = hi - (hi - lo) / 3.0f;
    float c0[3], c1[3];
    const bool ok0 = row_eval(surf, row, m0, c0, r_basis);
    const bool ok1 = row_eval(surf, row, m1, c1, r_basis);
    if (!ok0 || !ok1) {
      break;
    }
    if (len_v3v3(c0, p) < len_v3v3(c1, p)) {
      hi = m1;
    }
    else {
      lo = m0;
    }
  }
  best_u = 0.5f * (lo + hi);
  if (!row_eval(surf, row, best_u, r_co, r_basis)) {
    return 1.0e30f;
  }
  return len_v3v3(r_co, p);
}

bool ed_surf_apply_guides(Nurb *surf, const Vector<Nurb *> &guides, float tol, const char **r_err)
{
  if (guides.is_empty()) {
    return true;
  }
  if (surf == nullptr || surf->bp == nullptr || surf->pntsv < 2) {
    *r_err = "The surface has no rows for a guide";
    return false;
  }
  float diag = 0.0f;
  for (int i = 1; i < surf->pntsu * surf->pntsv; i++) {
    diag = std::max(diag, len_v3v3(surf->bp[0].vec, surf->bp[i].vec));
  }
  if (tol <= 0.0f) {
    tol = std::max(0.01f, 0.02f * diag);
  }
  for (Nurb *guide : guides) {
    float a[3], b[3];
    if (guide == nullptr || !curve_ends(guide, a, b)) {
      *r_err = "A guide curve is too short";
      return false;
    }
    /* The ends must lie on the first and last profile curves, not on their
     * control points. */
    float co[3];
    Vector<float> basis;
    const int last = surf->pntsv - 1;
    const float da0 = row_closest(surf, 0, a, co, basis);
    const float db0 = row_closest(surf, 0, b, co, basis);
    const float da1 = row_closest(surf, last, a, co, basis);
    const float db1 = row_closest(surf, last, b, co, basis);
    const bool forward = da0 <= tol && db1 <= tol;
    const bool backward = db0 <= tol && da1 <= tol;
    if (!forward && !backward) {
      *r_err = "A guide curve must meet the first and last profiles";
      return false;
    }
    for (int k = 1; k < 7; k++) {
      const float t = float(k) / 7.0f;
      float p[3];
      curve_at(guide, backward ? (1.0f - t) : t, p);
      const int row = clamp_i(int(std::round(t * float(surf->pntsv - 1))), 1, surf->pntsv - 2);
      /* Move the row curve 70% of the way to the guide at its closest point. The
       * move is spread over the control points by their basis weights, which is the
       * smallest control change that does it. */
      float on_row[3];
      if (row_closest(surf, row, p, on_row, basis) >= 1.0e29f) {
        continue;
      }
      float delta[3];
      sub_v3_v3v3(delta, p, on_row);
      mul_v3_fl(delta, 0.7f);
      float norm = 0.0f;
      for (const float w : basis) {
        norm += w * w;
      }
      if (!(norm > 1.0e-12f)) {
        continue;
      }
      for (int u = 0; u < surf->pntsu; u++) {
        madd_v3_v3fl(surf->bp[row * surf->pntsu + u].vec, delta, basis[u] / norm);
      }
    }
  }
  return true;
}
