/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Sheet edges as exact curves: a line, a circular arc, the exact piece of a face side, else a fit
 * through the samples. Duplicate makes curve objects of them, and the thickened planar sheet
 * (GN10b of memo/geometry_nodes_port_plan.md) builds its walls along them. Moved here from
 * editcurve_sheet_extract.inc and editcurve_sheet_body_outline_ed.inc.
 * Part of sheet_kernel.cc; included before sheet_planar.inc.
 */

/** The circle the samples lie on, within `tol`: through the first, a middle and a late one. */
bool samples_circle(
    const Span<float3> pts, const float tol, float3 &r_center, float3 &r_axis, float &r_radius)
{
  if (pts.size() < 5) {
    return false;
  }
  const float3 a = pts.first();
  const float3 b = pts[pts.size() / 3];
  const float3 c = pts[(2 * pts.size()) / 3];
  const float3 ab = b - a, ac = c - a;
  const float3 n = math::cross(ab, ac);
  const float nn = math::length_squared(n);
  if (nn < 1.0e-16f) {
    return false;
  }
  /* Circumcenter of the triangle a b c. */
  r_center = a + (math::cross(n, ab) * math::length_squared(ac) +
                  math::cross(ac, n) * math::length_squared(ab)) /
                     (2.0f * nn);
  r_axis = math::normalize(n);
  r_radius = math::distance(r_center, a);
  for (const float3 &p : pts) {
    if (std::fabs(math::distance(p, r_center) - r_radius) > tol ||
        std::fabs(math::dot(p - r_center, r_axis)) > tol)
    {
      return false;
    }
  }
  /* The axis turns the way the samples run. */
  if (math::dot(math::cross(pts[1] - r_center, pts[2] - r_center), r_axis) < 0.0f) {
    r_axis = -r_axis;
  }
  return r_radius > tol;
}

/** A NURBS curve of `pnts` points of `order`, weights 1, set up as other made curves are. */
static Nurb *extract_curve_new(const int pnts, const int order)
{
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = pnts;
  nu->pntsv = 1;
  nu->orderu = short(order);
  nu->orderv = 1;
  nu->resolu = 16;
  nu->resolv = 1;
  nu->flagu = CU_NURB_ENDPOINT;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(pnts), __func__);
  for (int i = 0; i < pnts; i++) {
    nu->bp[i].vec[3] = 1.0f;
    nu->bp[i].radius = 1.0f;
    nu->bp[i].weight = 1.0f;
    nu->bp[i].f1 = SELECT;
  }
  return nu;
}

static Nurb *extract_line(const float3 &a, const float3 &b)
{
  Nurb *nu = extract_curve_new(2, 2);
  copy_v3_v3(nu->bp[0].vec, a);
  copy_v3_v3(nu->bp[1].vec, b);
  BKE_nurb_knot_calc_u(nu);
  return nu;
}

/**
 * The circular arc around `center` and `axis` from `a`, turning `sweep` radians around the axis:
 * rational quadratic spans of at most a quarter turn, Bezier knots.
 */
static Nurb *extract_arc(const float3 &center,
                         const float3 &axis,
                         const float3 &a,
                         const float sweep)
{
  const float3 e1 = math::normalize(a - center);
  const float3 e2 = math::cross(axis, e1);
  const float r = math::distance(a, center);
  const int spans = std::max(1, int(std::ceil(std::fabs(sweep) / float(M_PI_2) - 1.0e-4f)));
  const float step = sweep / float(spans);
  const float w = std::cos(step * 0.5f);
  Nurb *nu = extract_curve_new(2 * spans + 1, 3);
  nu->flagu = CU_NURB_ENDPOINT | CU_NURB_BEZIER;
  for (int k = 0; k <= 2 * spans; k++) {
    const float ang = step * float(k) * 0.5f;
    const float rad = (k % 2 == 1) ? r / w : r;
    copy_v3_v3(nu->bp[k].vec, center + (e1 * std::cos(ang) + e2 * std::sin(ang)) * rad);
    nu->bp[k].vec[3] = (k % 2 == 1) ? w : 1.0f;
  }
  BKE_nurb_knot_calc_u(nu);
  return nu;
}

/** Homogeneous control point, for knot insertion. */
struct ExtractH {
  double x, y, z, w;
};

static ExtractH extract_h_lerp(const ExtractH &a, const ExtractH &b, const double t)
{
  return {
      a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t};
}

/** Insert `u` into the curve until it is there `want` times (The NURBS Book, A5.1, repeated). */
static void extract_insert(
    Vector<double> &knots, Vector<ExtractH> &cps, const int p, const double u, const int want)
{
  for (int guard = 0; guard < want + 1; guard++) {
    const int n = int(cps.size());
    int mult = 0;
    for (const double k : knots) {
      mult += std::fabs(k - u) < 1.0e-9;
    }
    if (mult >= want) {
      return;
    }
    /* The span: knots[s] <= u < knots[s + 1], kept inside the domain. */
    int s = p;
    while (s + 1 < n && knots[s + 1] <= u) {
      s++;
    }
    Vector<ExtractH> next;
    for (int i = 0; i <= n; i++) {
      if (i <= s - p) {
        next.append(cps[i]);
      }
      else if (i > s - mult) {
        next.append(cps[i - 1]);
      }
      else {
        const double den = knots[i + p] - knots[i];
        const double alpha = (den != 0.0) ? (u - knots[i]) / den : 0.0;
        next.append(extract_h_lerp(cps[i - 1], cps[i], alpha));
      }
    }
    knots.insert(s + 1, u);
    cps = std::move(next);
  }
}

/**
 * The part of the open curve `row` (`pntsv` 1) between its parameters `u0` < `u1`, exactly: both
 * ends inserted to full multiplicity, the control points between them kept. Custom knots.
 */
static Nurb *extract_curve_part(const Nurb *row, const double u0, const double u1)
{
  const int n = row->pntsu;
  const int order = row->orderu;
  const int p = order - 1;
  if (row->knotsu == nullptr || n < order || p < 1 || !(u1 > u0)) {
    return nullptr;
  }
  Vector<double> knots;
  for (int i = 0; i < n + order; i++) {
    knots.append(row->knotsu[i]);
  }
  Vector<ExtractH> cps;
  for (int i = 0; i < n; i++) {
    const BPoint &bp = row->bp[i];
    const double w = bp.vec[3];
    cps.append({bp.vec[0] * w, bp.vec[1] * w, bp.vec[2] * w, w});
  }
  extract_insert(knots, cps, p, u0, p);
  extract_insert(knots, cps, p, u1, p);
  /* The last of the run at u0 and the first of the run at u1. */
  int last0 = -1, first1 = -1;
  for (int i = 0; i < knots.size(); i++) {
    if (std::fabs(knots[i] - u0) < 1.0e-9) {
      last0 = i;
    }
    if (first1 < 0 && std::fabs(knots[i] - u1) < 1.0e-9) {
      first1 = i;
    }
  }
  const int start = last0 - p;
  const int count = first1 - last0 + p;
  if (last0 < 0 || first1 < 0 || start < 0 || count < order || start + count > cps.size()) {
    return nullptr;
  }
  Nurb *nu = extract_curve_new(count, order);
  nu->flagu = CU_NURB_ENDPOINT | CU_NURB_CUSTOM;
  for (int i = 0; i < count; i++) {
    const ExtractH &h = cps[start + i];
    const double w = (h.w != 0.0) ? h.w : 1.0;
    nu->bp[i].vec[0] = float(h.x / w);
    nu->bp[i].vec[1] = float(h.y / w);
    nu->bp[i].vec[2] = float(h.z / w);
    nu->bp[i].vec[3] = float(w);
  }
  nu->knotsu = MEM_calloc_arrayN<float>(size_t(count + order), __func__);
  for (int i = 0; i < order; i++) {
    nu->knotsu[i] = float(u0);
    nu->knotsu[count + i] = float(u1);
  }
  for (int i = last0 + 1; i < first1; i++) {
    nu->knotsu[order + (i - last0 - 1)] = float(knots[i]);
  }
  return nu;
}

/** Turn the open curve around: control points and knots in reverse, the same domain. */
void extract_curve_reverse(Nurb *nu)
{
  const int n = nu->pntsu;
  for (int i = 0; i < n / 2; i++) {
    std::swap(nu->bp[i], nu->bp[n - 1 - i]);
  }
  if (nu->knotsu != nullptr) {
    const int m = n + nu->orderu;
    const float lo = nu->knotsu[0], hi = nu->knotsu[m - 1];
    Vector<float> k(m);
    for (int i = 0; i < m; i++) {
      k[i] = lo + hi - nu->knotsu[m - 1 - i];
    }
    for (int i = 0; i < m; i++) {
      nu->knotsu[i] = k[i];
    }
    if ((nu->flagu & CU_NURB_BEZIER) == 0) {
      nu->flagu |= CU_NURB_CUSTOM;
    }
  }
}

/** Point of the open curve at `u` (de Boor, homogeneous). */
static float3 extract_curve_eval(const Nurb *nu, const double u)
{
  const int n = nu->pntsu;
  const int p = nu->orderu - 1;
  const float *U = nu->knotsu;
  int s = p;
  while (s + 1 < n && U[s + 1] <= u) {
    s++;
  }
  const int pp = p;
  Vector<ExtractH> d(pp + 1);
  for (int j = 0; j <= pp; j++) {
    const BPoint &bp = nu->bp[s - pp + j];
    const double w = bp.vec[3];
    d[j] = {bp.vec[0] * w, bp.vec[1] * w, bp.vec[2] * w, w};
  }
  for (int r = 1; r <= pp; r++) {
    for (int j = pp; j >= r; j--) {
      const int i = s - pp + j;
      const double den = U[i + pp - r + 1] - U[i];
      const double a = (den != 0.0) ? (u - U[i]) / den : 0.0;
      d[j] = extract_h_lerp(d[j - 1], d[j], a);
    }
  }
  const double w = (d[pp].w != 0.0) ? d[pp].w : 1.0;
  return float3(float(d[pp].x / w), float(d[pp].y / w), float(d[pp].z / w));
}

/** How far the samples `pts` lie from the open curve `nu` at most. */
static float extract_curve_miss(const Nurb *nu, const Span<float3> pts)
{
  if (nu == nullptr || nu->knotsu == nullptr || pts.is_empty()) {
    return FLT_MAX;
  }
  const int m = nu->pntsu + nu->orderu;
  const double lo = nu->knotsu[nu->orderu - 1], hi = nu->knotsu[m - nu->orderu];
  const int steps = std::clamp(16 * nu->pntsu, 64, 512);
  Vector<float3> poly;
  for (int i = 0; i <= steps; i++) {
    poly.append(extract_curve_eval(nu, lo + (hi - lo) * double(i) / double(steps)));
  }
  float worst = 0.0f;
  for (const float3 &p : pts) {
    float best = FLT_MAX;
    for (int i = 0; i + 1 < poly.size(); i++) {
      best = std::min(best, dist_to_line_segment_v3(p, poly[i], poly[i + 1]));
    }
    worst = std::max(worst, best);
  }
  /* The ends must be where the samples start and stop, not only somewhere along them. */
  worst = std::max(worst, math::distance(poly.first(), pts.first()));
  worst = std::max(worst, math::distance(poly.last(), pts.last()));
  return worst;
}

/** The side `side` of the face surface `nu` as a curve, over the whole side; null if it is not
 * one. */
static Nurb *extract_side_row(const Nurb *nu, const int side)
{
  const bool along_u = ELEM(side, CU_SHEET_SIDE_V0, CU_SHEET_SIDE_V1);
  const int na = along_u ? nu->pntsu : nu->pntsv;
  const int nc = along_u ? nu->pntsv : nu->pntsu;
  const short order = along_u ? nu->orderu : nu->orderv;
  const short cross_order = along_u ? nu->orderv : nu->orderu;
  const float *knots = along_u ? nu->knotsu : nu->knotsv;
  const float *cross = along_u ? nu->knotsv : nu->knotsu;
  const bool cyc_along = ((along_u ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0;
  const bool cyc_cross = ((along_u ? nu->flagv : nu->flagu) & CU_NURB_CYCLIC) != 0;
  if (knots == nullptr || cross == nullptr || cyc_along || cyc_cross || na < order) {
    return nullptr;
  }
  /* The boundary row is the curve only where the cross knots are clamped. */
  const bool far_end = ELEM(side, CU_SHEET_SIDE_V1, CU_SHEET_SIDE_U1);
  const int cm = nc + cross_order;
  for (int i = 1; i < cross_order; i++) {
    const int a = far_end ? cm - 1 : 0;
    const int b = far_end ? cm - 1 - i : i;
    if (std::fabs(cross[a] - cross[b]) > 1.0e-7f) {
      return nullptr;
    }
  }
  const int fixed = far_end ? nc - 1 : 0;
  Nurb *row = extract_curve_new(na, order);
  row->flagu = CU_NURB_ENDPOINT | CU_NURB_CUSTOM;
  for (int i = 0; i < na; i++) {
    const int idx = along_u ? fixed * nu->pntsu + i : i * nu->pntsu + fixed;
    copy_v4_v4(row->bp[i].vec, nu->bp[idx].vec);
  }
  row->knotsu = MEM_calloc_arrayN<float>(size_t(na + order), __func__);
  for (int i = 0; i < na + order; i++) {
    row->knotsu[i] = knots[i];
  }
  return row;
}

/**
 * The part of the side of the face that `edge` runs along, as an exact curve running the way the
 * samples `pts` do; null when it is not a plain side or does not match the samples within `tol`.
 */
static Nurb *extract_side_curve(Curve *cu,
                                const CurveSheetEdge *edge,
                                const Span<float3> pts,
                                const float tol)
{
  Nurb *nu = nurb_at(cu, edge->nu_index);
  if (edge->side < 0 || edge->side > 3 || !is_face_nurb(nu)) {
    return nullptr;
  }
  Nurb *row = extract_side_row(nu, edge->side);
  if (row == nullptr) {
    return nullptr;
  }
  const int order = row->orderu;
  const double lo = row->knotsu[order - 1], hi = row->knotsu[row->pntsu];
  const bool full = edge->t0 == 0.0f && edge->t1 == 0.0f;
  const double s0 = full ? 0.0 : std::min(edge->t0, edge->t1);
  const double s1 = full ? 1.0 : std::max(edge->t0, edge->t1);
  /* V1 and U0 count t backwards; which way is told by the samples, as the overlay does. */
  Nurb *best = nullptr;
  float best_miss = FLT_MAX;
  for (const bool backwards : {false, true}) {
    if (full && backwards) {
      break;
    }
    const double a = backwards ? 1.0 - s1 : s0;
    const double b = backwards ? 1.0 - s0 : s1;
    Nurb *part = extract_curve_part(row, lo + (hi - lo) * a, lo + (hi - lo) * b);
    if (part == nullptr) {
      continue;
    }
    for (const bool flip : {false, true}) {
      if (flip) {
        extract_curve_reverse(part);
      }
      const float miss = extract_curve_miss(part, pts);
      if (miss < best_miss) {
        if (best != nullptr && best != part) {
          BKE_nurb_free(best);
        }
        best = BKE_nurb_duplicate(part);
        best_miss = miss;
      }
    }
    BKE_nurb_free(part);
  }
  BKE_nurb_free(row);
  if (best != nullptr && best_miss > tol) {
    BKE_nurb_free(best);
    return nullptr;
  }
  return best;
}

/* #ExtractKind is in GEO_sheet_kernel.hh. */

/** Prove a rational curve lies on a circle using the Bernstein coefficients of
 * |XYZ - center W|^2 - radius^2 W^2 on every source span. */
static bool imprint_source_circle(const Nurb &nu, float3 &center, float3 &axis, float &radius)
{
  const auto source = sheet_query::prepare_curve(nu, float4x4::identity());
  if (!source.valid) {
    return false;
  }
  Vector<float3> probe;
  for (int i = 0; i < 6; i++) {
    probe.append(float3(sheet_query::evaluate_curve(source, double(i) / 6)));
  }
  if (!samples_circle(probe, 2.0e-5f, center, axis, radius)) {
    return false;
  }
  auto choose = [](int n, int k) {
    double value = 1;
    for (int i = 1; i <= k; i++) {
      value *= double(n - i + 1) / i;
    }
    return value;
  };
  const double tol = std::max(double(radius) * 2.0e-5, 1.0e-6);
  for (const auto &span : source.spans) {
    const int p = int(span.cp.size()) - 1;
    for (const auto &h : span.cp) {
      const double3 q = double3(h.x, h.y, h.z) / h.w - double3(center);
      if (fabs(math::dot(q, double3(axis))) > tol) {
        return false;
      }
    }
    for (int k = 0; k <= 2 * p; k++) {
      double residual = 0, weight = 0;
      for (int i = std::max(0, k - p); i <= std::min(p, k); i++) {
        const int j = k - i;
        const auto a = span.cp[i], b = span.cp[j];
        const double3 qa = double3(a.x, a.y, a.z) - double3(center) * a.w;
        const double3 qb = double3(b.x, b.y, b.z) - double3(center) * b.w;
        const double f = choose(p, i) * choose(p, j) / choose(2 * p, k);
        residual += f * (math::dot(qa, qb) - double(radius) * radius * a.w * b.w);
        weight += f * a.w * b.w;
      }
      if (fabs(residual) > tol * std::max(2.0 * double(radius), tol) * weight) {
        return false;
      }
    }
  }
  return true;
}

bool sheet_imprint_source_geometry(Object *body,
                                   const int face_id,
                                   const Nurb *source_world,
                                   const float3 &direction,
                                   const int first_curve_id,
                                   const char **r_error)
{
  Curve *cu = id_cast<Curve *>(body->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  KPlane plane;
  if (source_world == nullptr || source_world->bp == nullptr || face == nullptr) {
    *r_error = "The projected source or its retained face is gone";
    return false;
  }
  if (!k_read_plane(face_carrier(cu, face), plane) || plane.cylinder) {
    /* A general curved projection is not an affine image of the source wire. */
    for (CurveSheetCurve &curve : cu->sheet_curves) {
      const CurveSheetEdge *edge = edge_by_id(cu, curve.coedge_a);
      if (curve.curve_id >= first_curve_id && edge != nullptr && edge->side < 0 &&
          edge->nu_index == face->nu_index)
      {
        curve_set_free(&curve, sheet_sample_tol(cu), 0);
      }
    }
    return true;
  }
  Nurb *projected = BKE_nurb_duplicate(source_world);
  BLI_SCOPED_DEFER([&]() { BKE_nurb_free(projected); });
  const float4x4 to_local = math::invert(body->object_to_world());
  float3 along = math::transform_direction(to_local, direction);
  if (math::length_squared(along) < 1.0e-12f) {
    const float3 world_normal = math::transpose(float3x3(to_local)) * plane.n;
    along = math::transform_direction(to_local, world_normal);
  }
  const float denom = math::dot(plane.n, along);
  if (fabsf(denom) < 1.0e-9f) {
    *r_error = "The projection direction is parallel to the imprint face";
    return false;
  }
  for (int i = 0; i < projected->pntsu; i++) {
    float3 p = math::transform_point(to_local, float3(projected->bp[i].vec));
    p -= along * (math::dot(p - plane.o, plane.n) / denom);
    copy_v3_v3(projected->bp[i].vec, p);
  }
  const auto prepared = sheet_query::prepare_curve(*projected, float4x4::identity());
  if (!prepared.valid) {
    *r_error = "The source curve has no valid rational representation";
    return false;
  }
  float3 center, axis;
  float radius;
  const bool circle = imprint_source_circle(*projected, center, axis, radius);
  const float tol = std::max(sheet_tol_of(cu), 1.0e-5f);
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.curve_id < first_curve_id || curve.co_num < 2) {
      continue;
    }
    const CurveSheetEdge *edge = edge_by_id(cu, curve.coedge_a);
    if (edge == nullptr || edge->side >= 0 || edge->nu_index != face->nu_index) {
      continue;
    }
    const auto a = sheet_query::curve_closest_point(
        prepared, double3(curve_co(&curve, 0)), tol * .1, 8192);
    const auto b = sheet_query::curve_closest_point(
        prepared, double3(curve_co(&curve, curve.co_num - 1)), tol * .1, 8192);
    if (!a.valid || !b.valid || a.value > tol || b.value > tol) {
      continue; /* A split of an old boundary is not a piece of the source. */
    }
    bool matches = true;
    for (int i = 1; i + 1 < curve.co_num; i++) {
      const auto at = sheet_query::curve_closest_point(
          prepared, double3(curve_co(&curve, i)), tol * .1, 8192);
      if (!at.valid || at.value > tol) {
        matches = false;
        break;
      }
    }
    if (!matches) {
      continue;
    }
    double end = b.factor;
    if (projected->flagu & CU_NURB_CYCLIC) {
      double travel = 0.0, previous = a.factor;
      for (int i = 1; i < curve.co_num; i++) {
        const auto at = sheet_query::curve_closest_point(
            prepared, double3(curve_co(&curve, i)), tol * .1, 8192);
        double delta = at.factor - previous;
        delta -= std::round(delta);
        travel += delta;
        previous = at.factor;
      }
      end = a.factor + travel;
    }
    std::string interval_error;
    Nurb *part = sheet_query::curve_interval(*projected, a.factor, end, true, interval_error);
    if (part == nullptr) {
      *r_error = "Could not retain the exact source interval of the imprint";
      return false;
    }
    BLI_SCOPED_DEFER([&]() { BKE_nurb_free(part); });
    /* On an affine planar patch the inverse map is affine too: transfer every
     * homogeneous control point, preserving degree, weights and knots in UV. */
    const Nurb *surface = nurb_at(cu, face->nu_index);
    if (surface != nullptr && surface->pntsu == 2 && surface->pntsv == 2 && surface->orderu == 2 &&
        surface->orderv == 2)
    {
      const float3 o(surface->bp[0].vec), u = float3(surface->bp[1].vec) - o;
      const float3 v = float3(surface->bp[2].vec) - o;
      bool affine = math::distance(float3(surface->bp[3].vec), o + u + v) <= tol * .1f;
      for (int i = 1; i < 4; i++) {
        affine &= fabsf(surface->bp[i].vec[3] - surface->bp[0].vec[3]) < 1.0e-7f;
      }
      const float uu = math::dot(u, u), vv = math::dot(v, v), uv = math::dot(u, v);
      const float det = uu * vv - uv * uv;
      if (affine && det > 1.0e-20f) {
        for (CurveSheetEdge &use : cu->sheet_edges) {
          if (use.curve_id != curve.curve_id || use.nu_index != face->nu_index) {
            continue;
          }
          for (CurveOnSurf &cos : cu->curves_on_surf) {
            if (cos.curve_id != use.surf_curve_id) {
              continue;
            }
            Nurb *pcurve = BKE_nurb_duplicate(part);
            if (use.reversed) {
              extract_curve_reverse(pcurve);
            }
            for (int i = 0; i < pcurve->pntsu; i++) {
              const float3 p = float3(pcurve->bp[i].vec) - o;
              const float pu = math::dot(p, u), pv = math::dot(p, v);
              copy_v3_fl3(
                  pcurve->bp[i].vec, (pu * vv - pv * uv) / det, (pv * uu - pu * uv) / det, 0.0f);
            }
            BKE_nurbList_free(&cos.nurb_list);
            BLI_addtail(&cos.nurb_list, pcurve);
          }
        }
      }
    }
    curve_set_free(&curve, tol, 0);
    BLI_addtail(&curve.geometry, BKE_nurb_duplicate(part));
    curve.curve_t0 = 0.0;
    curve.curve_t1 = 1.0;
    if (circle) {
      curve_set_circle(&curve, center, axis, radius, tol, 0);
    }
    else {
      const float3 p = curve_co(&curve, 0), d = curve_co(&curve, curve.co_num - 1) - p;
      bool line = math::length_squared(d) > 1.0e-16f;
      for (int i = 0; line && i < part->pntsu; i++) {
        const float3 delta = float3(part->bp[i].vec) - p;
        line &= math::length(math::cross(delta, d)) <= tol * math::length(d);
      }
      if (line) {
        curve_set_line(&curve, p, d, tol, 0);
      }
    }
  }
  return true;
}

/**
 * The curve of a sheet edge in the object's space, running the way `edge` does: a line, a
 * circular arc, the exact piece of a face side, or else a fit through its samples within
 * `sheet_tol`.
 */
Nurb *sheet_edge_curve(Curve *cu, const CurveSheetEdge *edge, ExtractKind *r_kind)
{
  Vector<float3> pts;
  if (!coedge_points(cu, edge, pts)) {
    pts = {float3(edge->a), float3(edge->b)};
  }
  if (pts.size() < 2) {
    return nullptr;
  }
  /* The ends on the shared vertices, so the pieces of a chain meet exactly. */
  if (const CurveSheetVertex *va = vert_by_id(cu, edge->vert_a_id)) {
    pts.first() = float3(va->co);
  }
  if (const CurveSheetVertex *vb = vert_by_id(cu, edge->vert_b_id)) {
    pts.last() = float3(vb->co);
  }
  const float tol = sheet_tol_of(cu);
  const float fine = std::max(tol * 0.1f, sheet_sample_tol(cu));
  const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  const short kind = (curve != nullptr) ? curve->curve_kind : CU_SHEET_CURVE_KIND_UNKNOWN;
  const bool closed = math::distance(pts.first(), pts.last()) <= fine;

  if (curve != nullptr && !curve->geometry.is_empty()) {
    std::string error;
    const bool backwards = edge->reversed != 0;
    Nurb *part = sheet_query::curve_interval(*curve->geometry.first(),
                                             backwards ? curve->curve_t1 : curve->curve_t0,
                                             backwards ? curve->curve_t0 : curve->curve_t1,
                                             true,
                                             error);
    if (part != nullptr) {
      *r_kind = EXTRACT_SIDE;
      return part;
    }
  }

  bool straight = kind == CU_SHEET_CURVE_KIND_LINE;
  if (!straight && !closed && kind != CU_SHEET_CURVE_KIND_CIRCLE) {
    straight = true;
    for (const float3 &p : pts) {
      if (dist_to_line_segment_v3(p, pts.first(), pts.last()) > fine) {
        straight = false;
        break;
      }
    }
  }
  if (straight && !closed) {
    *r_kind = EXTRACT_LINE;
    return extract_line(pts.first(), pts.last());
  }

  float3 center, axis;
  float radius = 0.0f;
  bool round = false;
  if (kind == CU_SHEET_CURVE_KIND_CIRCLE) {
    center = d3f(curve->curve_origin);
    axis = math::normalize(d3f(curve->curve_dir));
    round = true;
  }
  else {
    round = samples_circle(pts, fine, center, axis, radius);
  }
  if (round) {
    const float3 e1 = math::normalize(pts.first() - center);
    const float3 e2 = math::cross(axis, e1);
    float sweep = 0.0f;
    float prev = 0.0f;
    for (int i = 1; i < pts.size(); i++) {
      const float3 d = pts[i] - center;
      const float ang = std::atan2(math::dot(d, e2), math::dot(d, e1));
      float step = ang - prev;
      if (step > float(M_PI)) {
        step -= 2.0f * float(M_PI);
      }
      else if (step < -float(M_PI)) {
        step += 2.0f * float(M_PI);
      }
      sweep += step;
      prev = ang;
    }
    if (closed) {
      sweep = (sweep < 0.0f) ? -2.0f * float(M_PI) : 2.0f * float(M_PI);
    }
    Nurb *arc = extract_arc(center, axis, pts.first(), sweep);
    if (extract_curve_miss(arc, pts) <= tol) {
      *r_kind = EXTRACT_ARC;
      return arc;
    }
    BKE_nurb_free(arc);
  }
  if (Nurb *side = extract_side_curve(cu, edge, pts, tol)) {
    *r_kind = EXTRACT_SIDE;
    return side;
  }
  *r_kind = EXTRACT_FIT;
  return bke::nurbs_fit::fit_curve_or_polyline(pts, false, tol);
}
