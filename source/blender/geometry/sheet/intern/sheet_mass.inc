/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Mass properties of a sheet solid: volume, area, centroid and inertia, from the faces and
 * not from the display mesh (K0 of `memo/solid_feature_kernel_plan.md`).
 * Part of sheet_kernel.cc.
 *
 * Divergence theorem: with `N dA = sense * (S_u x S_v) du dv` the outward area element, the
 * volume is a third of the flux of the position through the faces, and the moments follow from
 * fluxes of `x_i^2 / 2 e_i`, `x_i^3 / 3 e_i` and `x_i^2 x_j / 2 e_i`. Each face integral over
 * its trimmed domain is turned into a boundary integral by Green's theorem: the inner integral
 * across the domain is Gauss-Legendre per knot span, the boundary is walked on the exact line
 * or circle of its curve and projected onto the face, or on the stored samples where the curve
 * is neither. A face whose domain is its whole parameter rectangle needs no boundary at all.
 *
 * The positions are taken from the bounding box center of the body, so a body far from the
 * origin loses nothing to cancellation.
 */

/** Number of integrand components, see #mass_integrand. */
static constexpr int MASS_N = 14;

struct MassGauss {
  int n = 0;
  double x[16];
  double w[16];
};

/** Gauss-Legendre nodes and weights on [0, 1] of `order` points. */
static MassGauss mass_gauss_make(const int order)
{
  MassGauss g;
  g.n = order;
  for (int i = 0; i < order; i++) {
    double z = cos(M_PI * (double(i) + 0.75) / (double(order) + 0.5));
    double pp = 1.0;
    for (int it = 0; it < 100; it++) {
      double p1 = 1.0, p2 = 0.0;
      for (int j = 0; j < order; j++) {
        const double p3 = p2;
        p2 = p1;
        p1 = ((2.0 * double(j) + 1.0) * z * p2 - double(j) * p3) / double(j + 1);
      }
      pp = double(order) * (z * p1 - p2) / (z * z - 1.0);
      const double z1 = z;
      z = z1 - p1 / pp;
      if (fabs(z - z1) < 1.0e-15) {
        break;
      }
    }
    g.x[i] = 0.5 * (1.0 - z);
    g.w[i] = 1.0 / ((1.0 - z * z) * pp * pp);
  }
  return g;
}

/** Gauss-Legendre nodes and weights on [0, 1]. */
static const MassGauss &mass_gauss(const int n)
{
  /* All of them at the first use, once for every thread. */
  static const std::array<MassGauss, 17> rules = []() {
    std::array<MassGauss, 17> r{};
    for (int order = 2; order <= 16; order++) {
      r[order] = mass_gauss_make(order);
    }
    return r;
  }();
  return rules[clamp_i(n, 2, 16)];
}

/* -------------------------------------------------------------------- */
/** \name Surface evaluation in double precision
 *
 * The same surface as #BKE_nurb_eval_surface (cyclic wrap, rational weights, knots as stored),
 * with the parameter, the basis and the result kept in double: the float parameter of that
 * function moves every quadrature node by a part in 1e7 of the knot range.
 * \{ */

/** Span `i` with `U[i] <= u < U[i + 1]` of nonzero length, the nearest one at the ends. */
static int mass_span(const double u, const float *U, const int num_pts, const int order)
{
  const int p = order - 1;
  const int n = num_pts - 1;
  if (u >= double(U[n + 1])) {
    int i = n;
    while (i > p && !(U[i] < U[i + 1])) {
      i--;
    }
    return i;
  }
  if (u <= double(U[p])) {
    int i = p;
    while (i < n && !(U[i] < U[i + 1])) {
      i++;
    }
    return i;
  }
  int low = p, high = n + 1, mid = (low + high) / 2;
  while (u < double(U[mid]) || u >= double(U[mid + 1])) {
    if (u < double(U[mid])) {
      high = mid;
    }
    else {
      low = mid;
    }
    mid = (low + high) / 2;
  }
  return mid;
}

/** The `order` nonzero basis functions at `u` over span `i` and their first derivatives. */
static void mass_basis(const double u,
                       const int i,
                       const float *U,
                       const int order,
                       double r_n[NURBS_MAX_ORDER],
                       double r_d[NURBS_MAX_ORDER])
{
  const int p = order - 1;
  double left[NURBS_MAX_ORDER], right[NURBS_MAX_ORDER];
  double ndu[NURBS_MAX_ORDER][NURBS_MAX_ORDER];
  ndu[0][0] = 1.0;
  for (int j = 1; j <= p; j++) {
    left[j] = u - double(U[i + 1 - j]);
    right[j] = double(U[i + j]) - u;
    double saved = 0.0;
    for (int r = 0; r < j; r++) {
      ndu[j][r] = right[r + 1] + left[j - r];
      double temp = ndu[r][j - 1] / ndu[j][r];
      if (!std::isfinite(temp)) {
        temp = 0.0;
      }
      ndu[r][j] = saved + right[r + 1] * temp;
      saved = left[j - r] * temp;
    }
    ndu[j][j] = saved;
  }
  for (int r = 0; r <= p; r++) {
    r_n[r] = ndu[r][p];
    double d = 0.0;
    if (p >= 1) {
      if (r >= 1) {
        const double den = double(U[i + r]) - double(U[i - p + r]);
        if (den > 0.0) {
          d += ndu[r - 1][p - 1] / den;
        }
      }
      if (r <= p - 1) {
        const double den = double(U[i + r + 1]) - double(U[i - p + r + 1]);
        if (den > 0.0) {
          d -= ndu[r][p - 1] / den;
        }
      }
      d *= double(p);
    }
    r_d[r] = d;
  }
}

/** Point and the derivatives along the knot parameters, at knot parameters `u`, `v`. */
static bool mass_eval_domain(
    const Nurb *nu, double u, double v, double3 &r_p, double3 &r_du, double3 &r_dv)
{
  if (nu == nullptr || nu->bp == nullptr || nu->knotsu == nullptr || nu->knotsv == nullptr ||
      nu->orderu < 2 || nu->orderv < 2 || nu->orderu > NURBS_MAX_ORDER ||
      nu->orderv > NURBS_MAX_ORDER || nu->pntsu < nu->orderu || nu->pntsv < nu->orderv)
  {
    return false;
  }
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  const int pu = nu->orderu - 1;
  const int pv = nu->orderv - 1;
  const int npu = nu->pntsu + (cyc_u ? pu : 0);
  const int npv = nu->pntsv + (cyc_v ? pv : 0);
  const int nku = npu + nu->orderu;
  const int nkv = npv + nu->orderv;
  u = std::clamp(u, double(nu->knotsu[pu]), double(nu->knotsu[nku - pu - 1]));
  v = std::clamp(v, double(nu->knotsv[pv]), double(nu->knotsv[nkv - pv - 1]));
  const int su = mass_span(u, nu->knotsu, npu, nu->orderu);
  const int sv = mass_span(v, nu->knotsv, npv, nu->orderv);
  double Nu[NURBS_MAX_ORDER], Du[NURBS_MAX_ORDER], Nv[NURBS_MAX_ORDER], Dv[NURBS_MAX_ORDER];
  mass_basis(u, su, nu->knotsu, nu->orderu, Nu, Du);
  mass_basis(v, sv, nu->knotsv, nu->orderv, Nv, Dv);
  double A[3][3] = {};
  double W[3] = {};
  for (int l = 0; l <= pv; l++) {
    const int row = (sv - pv + l) % nu->pntsv;
    for (int k = 0; k <= pu; k++) {
      const int col = (su - pu + k) % nu->pntsu;
      const BPoint &bp = nu->bp[row * nu->pntsu + col];
      const double w = double(bp.vec[3]);
      const double b[3] = {Nu[k] * Nv[l], Du[k] * Nv[l], Nu[k] * Dv[l]};
      for (int d = 0; d < 3; d++) {
        const double bw = b[d] * w;
        W[d] += bw;
        for (int c = 0; c < 3; c++) {
          A[d][c] += bw * double(bp.vec[c]);
        }
      }
    }
  }
  if (W[0] == 0.0 || !std::isfinite(W[0])) {
    return false;
  }
  double S[3][3];
  for (int c = 0; c < 3; c++) {
    S[0][c] = A[0][c] / W[0];
    S[1][c] = (A[1][c] - W[1] * S[0][c]) / W[0];
    S[2][c] = (A[2][c] - W[2] * S[0][c]) / W[0];
  }
  r_p = double3(S[0][0], S[0][1], S[0][2]);
  r_du = double3(S[1][0], S[1][1], S[1][2]);
  r_dv = double3(S[2][0], S[2][1], S[2][2]);
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name One face
 * \{ */

struct MassFace {
  const Nurb *nu = nullptr;
  double lo[2] = {0.0, 0.0};
  double hi[2] = {1.0, 1.0};
  bool cyc[2] = {false, false};
  double sense = 1.0;
  double3 origin = double3(0.0);
  /** Knot cell boundaries of each parameter in [0, 1], with both ends. */
  Vector<double> brk[2];

  bool init(const Nurb *nurb, const double sense_in, const double3 &origin_in)
  {
    nu = nurb;
    sense = sense_in;
    origin = origin_in;
    if (!is_face_nurb(nu) || nu->knotsu == nullptr || nu->knotsv == nullptr) {
      return false;
    }
    float umin, umax, vmin, vmax;
    BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
    lo[0] = double(umin);
    hi[0] = double(umax);
    lo[1] = double(vmin);
    hi[1] = double(vmax);
    cyc[0] = (nu->flagu & CU_NURB_CYCLIC) != 0;
    cyc[1] = (nu->flagv & CU_NURB_CYCLIC) != 0;
    if (!(hi[0] > lo[0]) || !(hi[1] > lo[1])) {
      return false;
    }
    for (int axis = 0; axis < 2; axis++) {
      const float *knots = (axis == 0) ? nu->knotsu : nu->knotsv;
      const int count = (axis == 0) ? KNOTSU(nu) : KNOTSV(nu);
      const double span = hi[axis] - lo[axis];
      brk[axis].clear();
      brk[axis].append(0.0);
      for (int i = 0; i < count; i++) {
        const double s = (double(knots[i]) - lo[axis]) / span;
        if (s > 1.0e-9 && s < 1.0 - 1.0e-9 && s > brk[axis].last() + 1.0e-9) {
          brk[axis].append(s);
        }
      }
      brk[axis].append(1.0);
    }
    return true;
  }

  /** Point and derivatives along the normalized parameters, which wrap on a closed axis. */
  bool eval(double s, double t, double3 &r_p, double3 &r_su, double3 &r_sv) const
  {
    if (cyc[0]) {
      s -= floor(s);
    }
    if (cyc[1]) {
      t -= floor(t);
    }
    const double ds = hi[0] - lo[0];
    const double dt = hi[1] - lo[1];
    if (!mass_eval_domain(nu, lo[0] + ds * s, lo[1] + dt * t, r_p, r_su, r_sv)) {
      return false;
    }
    r_su *= ds;
    r_sv *= dt;
    return true;
  }

  /** The #MASS_N integrands at a point: see the file comment. */
  bool integrand(const double s, const double t, double r_out[MASS_N]) const
  {
    double3 p, su, sv;
    if (!eval(s, t, p, su, sv)) {
      return false;
    }
    p -= origin;
    const double3 n = math::cross(su, sv) * sense;
    r_out[0] = math::dot(p, n) / 3.0;
    r_out[1] = math::length(n);
    for (int i = 0; i < 3; i++) {
      r_out[2 + i] = 0.5 * p[i] * p[i] * n[i];
      r_out[5 + i] = p[i] * p[i] * p[i] * n[i] / 3.0;
      r_out[11 + i] = p[i] * r_out[1];
    }
    r_out[8] = 0.5 * p.x * p.x * p.y * n.x;
    r_out[9] = 0.5 * p.y * p.y * p.z * n.y;
    r_out[10] = 0.5 * p.z * p.z * p.x * n.z;
    return true;
  }

  /** Cell boundaries of `axis` between the normalized coordinates `a` and `b`, ends included. */
  void cuts(const int axis, const double a, const double b, Vector<double> &r_cuts) const
  {
    r_cuts.clear();
    const double from = std::min(a, b);
    const double to = std::max(a, b);
    r_cuts.append(from);
    const int k0 = int(floor(from)) - 1;
    const int k1 = int(ceil(to)) + 1;
    for (int k = k0; k <= k1; k++) {
      for (const double s : brk[axis]) {
        const double c = double(k) + s;
        if (c > from + 1.0e-12 && c < to - 1.0e-12) {
          r_cuts.append(c);
        }
      }
    }
    r_cuts.append(to);
    std::sort(r_cuts.begin(), r_cuts.end());
    /* The unit interval repeats every boundary of the next one at its start. */
    int out = 1;
    for (int i = 1; i < r_cuts.size(); i++) {
      if (r_cuts[i] > r_cuts[out - 1] + 1.0e-12) {
        r_cuts[out++] = r_cuts[i];
      }
    }
    r_cuts.resize(out);
  }

  /**
   * Integral of the integrands along `axis` at the other coordinate `other`, from 0 to `to`.
   * The cells of the axis are walked one by one: the integrand is smooth inside a knot span.
   */
  bool inner(const int axis, const double to, const double other, double r_out[MASS_N]) const
  {
    for (int i = 0; i < MASS_N; i++) {
      r_out[i] = 0.0;
    }
    if (to == 0.0) {
      return true;
    }
    Vector<double> c;
    cuts(axis, 0.0, to, c);
    const MassGauss &g = mass_gauss(8);
    const double sign = (to > 0.0) ? 1.0 : -1.0;
    double f[MASS_N];
    for (int k = 0; k + 1 < c.size(); k++) {
      const double a = c[k], width = c[k + 1] - c[k];
      for (int q = 0; q < g.n; q++) {
        const double x = a + width * g.x[q];
        const bool ok = (axis == 0) ? integrand(x, other, f) : integrand(other, x, f);
        if (!ok) {
          return false;
        }
        for (int i = 0; i < MASS_N; i++) {
          r_out[i] += sign * g.w[q] * width * f[i];
        }
      }
    }
    return true;
  }

  /** The face over its whole parameter rectangle. */
  bool whole(double r_out[MASS_N]) const
  {
    for (int i = 0; i < MASS_N; i++) {
      r_out[i] = 0.0;
    }
    const MassGauss &g = mass_gauss(8);
    double f[MASS_N];
    for (int a = 0; a + 1 < brk[0].size(); a++) {
      for (int b = 0; b + 1 < brk[1].size(); b++) {
        const double s0 = brk[0][a], ws = brk[0][a + 1] - s0;
        const double t0 = brk[1][b], wt = brk[1][b + 1] - t0;
        for (int i = 0; i < g.n; i++) {
          for (int j = 0; j < g.n; j++) {
            if (!integrand(s0 + ws * g.x[i], t0 + wt * g.x[j], f)) {
              return false;
            }
            const double w = g.w[i] * g.w[j] * ws * wt;
            for (int k = 0; k < MASS_N; k++) {
              r_out[k] += w * f[k];
            }
          }
        }
      }
    }
    return true;
  }

  /**
   * Gauss-Newton projection of `p` onto the face from the unwrapped `uv`: the normalized
   * parameters stay in the sheet of the seed. The face derivatives at the answer come back too.
   */
  bool project(const double3 &p, double2 &uv, double3 &r_su, double3 &r_sv, double &r_dist) const
  {
    double3 q;
    for (int it = 0; it < 40; it++) {
      if (!eval(uv.x, uv.y, q, r_su, r_sv)) {
        return false;
      }
      const double3 r = p - q;
      const double a = math::dot(r_su, r_su), b = math::dot(r_su, r_sv),
                   c = math::dot(r_sv, r_sv);
      const double det = a * c - b * b;
      r_dist = math::length(r);
      if (!(fabs(det) > 1.0e-18 * std::max(a * c, 1.0e-30))) {
        return r_dist < 1.0e-12;
      }
      const double d = math::dot(r_su, r), e = math::dot(r_sv, r);
      const double2 before = uv;
      uv.x += (d * c - e * b) / det;
      uv.y += (a * e - b * d) / det;
      /* A foot beyond the parameter rectangle of an open direction stays on its edge: the point
       * of a boundary is on it up to the noise of the stored floats. */
      for (int axis = 0; axis < 2; axis++) {
        if (!cyc[axis]) {
          uv[axis] = std::clamp(uv[axis], 0.0, 1.0);
        }
      }
      /* The step the rounding of the coordinates still makes: far from the origin a point on
       * the face never moves less than that, and waiting for less fails it. */
      const double reach = std::max({fabs(p.x), fabs(p.y), fabs(p.z), 1.0});
      const double noise = 16.0 * std::numeric_limits<double>::epsilon() * reach /
                           sqrt(std::max(std::min(a, c), 1.0e-30));
      if (fabs(uv.x - before.x) + fabs(uv.y - before.y) < std::max(1.0e-13, noise)) {
        eval(uv.x, uv.y, q, r_su, r_sv);
        r_dist = math::length(p - q);
        return true;
      }
    }
    return false;
  }
};

/** \} */

/* -------------------------------------------------------------------- */
/** \name Boundary of a face
 * \{ */

/** A way along a boundary: where it is in UV and how fast, for `s` in [0, 1]. */
struct MassPiece {
  bool linear = true;
  double2 uv0 = double2(0.0), uv1 = double2(0.0);
  /** Exact curve: the point and the tangent in 3D for `s` in [0, 1]. */
  std::function<void(double, double3 &, double3 &)> curve;
  /** Seeds for the projection: the stored samples of the curve in this direction. */
  Vector<double3> seed_co;
  Vector<double2> seed_uv;
  /** Sub-arcs for the quadrature. */
  int pieces = 1;
};

struct MassLoop {
  Vector<MassPiece> pieces;
  /** Whole turns around each closed parameter, from the first sample to the last. */
  int turns[2] = {0, 0};
  double area = 0.0;
  double across = 0.0;
  short kind = CU_SHEET_LOOP_OUTER;
  /** Pieces that came from stored samples, not from an exact line or circle. */
  int sampled = 0;
};

struct MassCircleFrame {
  double3 o, x, y, axis;
  double radius = 0.0;
};

static MassCircleFrame mass_circle_frame(const CurveSheetCurve *curve)
{
  MassCircleFrame f;
  f.o = double3(curve->curve_origin[0], curve->curve_origin[1], curve->curve_origin[2]);
  f.axis = math::normalize(double3(curve->curve_dir[0], curve->curve_dir[1], curve->curve_dir[2]));
  f.radius = curve->curve_radius;
  /* #circle_frame, kept in double. */
  const double3 ref = (fabs(f.axis.z) > 0.9) ? double3(1.0, 0.0, 0.0) : double3(0.0, 0.0, 1.0);
  f.x = math::normalize(math::cross(f.axis, ref));
  f.y = math::cross(f.axis, f.x);
  return f;
}

/** The angle of `p` around the circle, in the frame of #mass_circle_frame. */
static double mass_circle_angle(const MassCircleFrame &f, const double3 &p)
{
  const double3 r = p - f.o;
  return atan2(math::dot(r, f.y), math::dot(r, f.x));
}

static double3 mass_vertex(Curve *cu, const int vert_id, bool &r_ok)
{
  const CurveSheetVertex *vert = vert_by_id(cu, vert_id);
  if (vert == nullptr) {
    r_ok = false;
    return double3(0.0);
  }
  r_ok = true;
  /* Zero in old files: `co` is the position there. */
  if (vert->p[0] == 0.0 && vert->p[1] == 0.0 && vert->p[2] == 0.0) {
    return double3(double(vert->co[0]), double(vert->co[1]), double(vert->co[2]));
  }
  return double3(vert->p[0], vert->p[1], vert->p[2]);
}

/**
 * Turn the coedge into a line or a circle arc in its own direction, when its curve is one and
 * the stored samples lie on it. False leaves the samples as the boundary.
 */
static bool mass_exact_piece(Curve *cu,
                             const CurveSheetEdge *edge,
                             const CurveSheetCurve *curve,
                             const Span<double3> co,
                             MassPiece &r_piece)
{
  if (curve->curve_kind != CU_SHEET_CURVE_KIND_LINE &&
      curve->curve_kind != CU_SHEET_CURVE_KIND_CIRCLE)
  {
    return false;
  }
  if (co.size() < 2) {
    return false;
  }
  bool ok_a = false, ok_b = false;
  const double3 va = mass_vertex(cu, edge->vert_a_id, ok_a);
  const double3 vb = mass_vertex(cu, edge->vert_b_id, ok_b);
  const double tol = 5.0 * std::max(double(sheet_tol_of(cu)), curve->curve_tol);
  const double3 o(curve->curve_origin[0], curve->curve_origin[1], curve->curve_origin[2]);
  if (curve->curve_kind == CU_SHEET_CURVE_KIND_LINE) {
    const double3 d = math::normalize(
        double3(curve->curve_dir[0], curve->curve_dir[1], curve->curve_dir[2]));
    for (const double3 &p : co) {
      const double3 r = p - o;
      if (math::length(r - d * math::dot(r, d)) > tol) {
        return false;
      }
    }
    /* The vertices bound the edge exactly; the stored range is a float. */
    double t_from = math::dot(co.first() - o, d);
    double t_to = math::dot(co.last() - o, d);
    if (ok_a && ok_b) {
      t_from = math::dot(va - o, d);
      t_to = math::dot(vb - o, d);
    }
    r_piece.curve = [o, d, t_from, t_to](double s, double3 &p, double3 &dp) {
      const double t = t_from + (t_to - t_from) * s;
      p = o + d * t;
      dp = d * (t_to - t_from);
    };
    r_piece.pieces = 4;
    return true;
  }
  const MassCircleFrame f = mass_circle_frame(curve);
  if (!(f.radius > 0.0)) {
    return false;
  }
  for (const double3 &p : co) {
    const double3 r = p - f.o;
    const double radial = math::length(r - f.axis * math::dot(r, f.axis));
    if (fabs(math::dot(r, f.axis)) > tol || fabs(radial - f.radius) > tol) {
      return false;
    }
  }
  /* The turn from the first to the last stored sample, the way the samples run. */
  double sweep = 0.0;
  for (int i = 0; i + 1 < co.size(); i++) {
    double d = mass_circle_angle(f, co[i + 1]) - mass_circle_angle(f, co[i]);
    d -= 2.0 * M_PI * std::round(d / (2.0 * M_PI));
    sweep += d;
  }
  double t_from = mass_circle_angle(f, co.first());
  double delta = sweep;
  const bool closed = (curve->curve_flag & CU_SHEET_CURVE_FLAG_CLOSED) != 0 ||
                      math::distance(co.first(), co.last()) <= tol;
  if (closed && fabs(sweep) > M_PI) {
    delta = (sweep > 0.0) ? 2.0 * M_PI : -2.0 * M_PI;
  }
  else if (ok_a && ok_b && fabs(sweep) < 2.0 * M_PI - 0.2) {
    /* An arc: the angle between the vertices, in the way the samples turn. */
    t_from = mass_circle_angle(f, va);
    double t_to = mass_circle_angle(f, vb);
    double d = t_to - t_from;
    if (sweep >= 0.0) {
      while (d <= 0.0) {
        d += 2.0 * M_PI;
      }
      while (d > 2.0 * M_PI) {
        d -= 2.0 * M_PI;
      }
    }
    else {
      while (d >= 0.0) {
        d -= 2.0 * M_PI;
      }
      while (d < -2.0 * M_PI) {
        d += 2.0 * M_PI;
      }
    }
    if (fabs(d - sweep) > 0.05) {
      return false;
    }
    delta = d;
  }
  r_piece.curve = [f, t_from, delta](double s, double3 &p, double3 &dp) {
    const double t = t_from + delta * s;
    const double c = cos(t), n = sin(t);
    p = f.o + (f.x * c + f.y * n) * f.radius;
    dp = (f.y * c - f.x * n) * (f.radius * delta);
  };
  r_piece.pieces = std::max(2, int(ceil(fabs(delta) / (M_PI / 6.0))));
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Green's theorem along the boundary
 * \{ */

/** Where a boundary piece is at `s`: UV and its derivative in `s`. */
static bool mass_piece_at(const MassFace &face,
                          const MassPiece &piece,
                          const double s,
                          double2 &r_uv,
                          double2 &r_duv,
                          double2 &seed)
{
  if (piece.linear) {
    r_uv = piece.uv0 + (piece.uv1 - piece.uv0) * s;
    r_duv = piece.uv1 - piece.uv0;
    return true;
  }
  double3 p, dp;
  piece.curve(s, p, dp);
  /* The projection starts from the nearest stored sample, then stays on the sheet it finds. */
  double best = 1.0e300;
  double2 start = seed;
  for (int i = 0; i + 1 < piece.seed_co.size(); i++) {
    const double3 a = piece.seed_co[i], ab = piece.seed_co[i + 1] - a;
    const double den = math::dot(ab, ab);
    const double f = (den > 1.0e-30) ? std::clamp(math::dot(p - a, ab) / den, 0.0, 1.0) : 0.0;
    const double d = math::distance(a + ab * f, p);
    if (d < best) {
      best = d;
      start = piece.seed_uv[i] + (piece.seed_uv[i + 1] - piece.seed_uv[i]) * f;
    }
  }
  double2 uv = start;
  double3 su, sv;
  double dist = 0.0;
  if (!face.project(p, uv, su, sv, dist)) {
    if (sheet_debug_enabled()) {
      fprintf(stderr, "SHEET_MASS   projection failed at s=%g p=(%g,%g,%g) start=(%g,%g) dist=%g\n",
              s, p.x, p.y, p.z, start.x, start.y, dist);
    }
    return false;
  }
  const double a = math::dot(su, su), b = math::dot(su, sv), c = math::dot(sv, sv);
  const double det = a * c - b * b;
  if (!(fabs(det) > 1.0e-18 * std::max(a * c, 1.0e-30))) {
    return false;
  }
  const double d = math::dot(su, dp), e = math::dot(sv, dp);
  r_duv = double2((d * c - e * b) / det, (a * e - b * d) / det);
  r_uv = uv;
  seed = uv;
  return true;
}

/**
 * One boundary piece in the direction of travel, as the contour integral of Green's theorem:
 * `inner_axis` 0 integrates `G dv` with G the integral along u from 0, 1 integrates `-H du`.
 */
static bool mass_piece_integral(const MassFace &face,
                                const MassPiece &piece,
                                const int inner_axis,
                                double r_out[MASS_N])
{
  for (int i = 0; i < MASS_N; i++) {
    r_out[i] = 0.0;
  }
  const int cross = 1 - inner_axis;
  /* Break the way where it crosses a knot line of either parameter, and cut it by the
   * pieces its curve asks for: the inner integral is smooth only between knots. */
  Vector<double> breaks;
  breaks.append(0.0);
  const int samples = piece.linear ? 6 : 24;
  double2 seed(0.0), uv_prev(0.0), duv;
  auto cell_of = [&](const int axis, const double x) {
    const double w = x - floor(x);
    int cell = 0;
    for (int k = 0; k + 1 < face.brk[axis].size(); k++) {
      if (w >= face.brk[axis][k] - 1.0e-12) {
        cell = k;
      }
    }
    return std::pair<int, int>(int(floor(x)), cell);
  };
  if (!piece.linear && !piece.seed_uv.is_empty()) {
    seed = piece.seed_uv.first();
  }
  double s_prev = 0.0;
  if (!mass_piece_at(face, piece, 0.0, uv_prev, duv, seed)) {
    return false;
  }
  for (int k = 1; k <= samples; k++) {
    const double s = double(k) / double(samples);
    double2 uv;
    if (!mass_piece_at(face, piece, s, uv, duv, seed)) {
      return false;
    }
    for (int axis = 0; axis < 2; axis++) {
      if (cell_of(axis, uv_prev[axis]) == cell_of(axis, uv[axis])) {
        continue;
      }
      /* The cells of the two ends differ: bisect for the crossing. */
      double a = s_prev, b = s;
      double2 ua = uv_prev, ub = uv, dummy;
      for (int it = 0; it < 40; it++) {
        const double m = 0.5 * (a + b);
        double2 um;
        double2 sd = seed;
        if (!mass_piece_at(face, piece, m, um, dummy, sd)) {
          break;
        }
        if (cell_of(axis, um[axis]) == cell_of(axis, ua[axis])) {
          a = m;
          ua = um;
        }
        else {
          b = m;
          ub = um;
        }
      }
      breaks.append(0.5 * (a + b));
    }
    uv_prev = uv;
    s_prev = s;
  }
  breaks.append(1.0);
  std::sort(breaks.begin(), breaks.end());
  const MassGauss &g = mass_gauss(8);
  seed = piece.linear ? double2(0.0) : (piece.seed_uv.is_empty() ? double2(0.0) : piece.seed_uv.first());
  for (int k = 0; k + 1 < breaks.size(); k++) {
    const double a = breaks[k], width = breaks[k + 1] - breaks[k];
    if (width < 1.0e-12) {
      continue;
    }
    const int sub = std::max(1, piece.pieces);
    for (int m = 0; m < sub; m++) {
      const double s0 = a + width * double(m) / double(sub);
      const double sw = width / double(sub);
      for (int q = 0; q < g.n; q++) {
        const double s = s0 + sw * g.x[q];
        double2 uv, d;
        if (!mass_piece_at(face, piece, s, uv, d, seed)) {
          return false;
        }
        double inner[MASS_N];
        if (!face.inner(inner_axis, uv[inner_axis], uv[cross], inner)) {
          return false;
        }
        const double sign = (inner_axis == 0) ? 1.0 : -1.0;
        const double speed = d[cross];
        for (int i = 0; i < MASS_N; i++) {
          r_out[i] += sign * g.w[q] * sw * inner[i] * speed;
        }
      }
    }
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name The sheet
 * \{ */

/* #SheetMass is in sheet_shell_types.inc: the orientation of a solid reads it. */

/**
 * The boundary of a face as chains of pieces, each continuous in UV. A loop of a closed
 * carrier need not be one closed walk in the plane: the two rails of a cylinder are one loop,
 * joined by a seam that is not stored. A chain ends where the next coedge does not start where
 * this one stopped (up to whole turns of a closed parameter); it is closed, or it winds once
 * around a closed parameter.
 */
static bool mass_face_chains(Curve *cu,
                             const CurveSheetFace &face,
                             const MassFace &mf,
                             Vector<MassLoop> &r_chains,
                             const char *&r_why)
{
  r_chains.clear();
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id != face.face_id) {
      continue;
    }
    const Vector<CurveSheetEdge *> edges = edges_of_loop(cu, loop.loop_id);
    MassLoop chain;
    chain.kind = loop.kind;
    double2 first(0.0), last(0.0);
    bool open = false;
    /** The vertex the last coedge ended at, zero when its end was reached some other way. */
    int last_vert = 0;
    /** The vertex the first coedge of the open chain starts at. */
    int first_vert = 0;
    Vector<double2> outline;
    /* Two points on one parameter side: the same whole number in one coordinate. The stored
     * coedges leave out a side that has collapsed to a point (the corner of a patch, the pole
     * of a sphere) and the seam of a closed carrier: the gap along such a side is a straight
     * line of the parameter rectangle, and the boundary integral needs it. */
    auto on_side = [&](const double2 &a, const double2 &b) {
      for (int axis = 0; axis < 2; axis++) {
        if (fabs(a[axis] - std::round(a[axis])) < 2.0e-3 && fabs(b[axis] - a[axis]) < 2.0e-3) {
          return true;
        }
      }
      return false;
    };
    /* A gap in UV between two coedges of one vertex is harmless when it collapses in space: every
     * point of the straight bridge lies within a few tolerances of that vertex. The pcurves of
     * a patch with a collapsed corner end at different parameters of the same point. */
    auto collapses = [&](const double2 &a, const double2 &b, const int vert) {
      bool known = false;
      const double3 v = mass_vertex(cu, vert, known);
      if (!known) {
        return false;
      }
      const double reach = 4.0 * double(sheet_tol_of(cu));
      for (int i = 0; i <= 8; i++) {
        const double t = double(i) / 8.0;
        double3 p, su, sv;
        if (!mf.eval(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, p, su, sv) ||
            math::distance(p, v) > reach)
        {
          return false;
        }
      }
      return true;
    };
    auto bridge = [&](const double2 &to) {
      MassPiece piece;
      piece.uv0 = last;
      piece.uv1 = to;
      chain.pieces.append(std::move(piece));
      outline.append(to);
      last = to;
    };
    auto finish = [&]() -> bool {
      if (!open) {
        return true;
      }
      open = false;
      const double2 gap = last - first;
      double2 whole(0.0);
      for (int axis = 0; axis < 2; axis++) {
        if (mf.cyc[axis]) {
          whole[axis] = std::round(gap[axis]);
          chain.turns[axis] = int(whole[axis]);
        }
      }
      const double2 residual = gap - whole;
      if (fabs(residual.x) > 2.0e-3 || fabs(residual.y) > 2.0e-3) {
        const double2 target = last - residual;
        if (first_vert != 0 && first_vert == last_vert && collapses(last, target, first_vert)) {
          /* The loop ends at the vertex it started at: the pcurves of its first and last coedge
           * meet there up to the tolerance of the sheet. */
          chain.sampled++;
        }
        else if (!on_side(last, target)) {
          r_why = "chain does not close";
          if (sheet_debug_enabled()) {
            fprintf(stderr,
                    "SHEET_MASS   chain ends at (%g,%g), starts at (%g,%g): not on one side\n",
                    last.x, last.y, first.x, first.y);
            for (CurveSheetEdge *e : edges) {
              Vector<float2> eu;
              coedge_uv(cu, e, eu);
              fprintf(stderr,
                      "SHEET_MASS     coedge %d order=%d side=%d rev=%d verts %d->%d curve=%d "
                      "uv (%g,%g)->(%g,%g) n=%d\n",
                      e->edge_id, e->loop_order, int(e->side), int(e->reversed), e->vert_a_id,
                      e->vert_b_id, e->curve_id,
                      eu.is_empty() ? 0.0 : double(eu.first().x),
                      eu.is_empty() ? 0.0 : double(eu.first().y),
                      eu.is_empty() ? 0.0 : double(eu.last().x),
                      eu.is_empty() ? 0.0 : double(eu.last().y), int(eu.size()));
            }
          }
          return false;
        }
        bridge(target);
      }
      double area = 0.0, across = 0.0;
      for (int i = 0; i < outline.size(); i++) {
        const double2 &a = outline[i];
        const double2 &b = outline[(i + 1) % outline.size()];
        area += 0.5 * (a.x * b.y - b.x * a.y);
      }
      const int along = (chain.turns[0] != 0) ? 0 : 1;
      for (const double2 &p : outline) {
        across += p[1 - along];
      }
      chain.area = area;
      chain.across = across / double(std::max(int(outline.size()), 1));
      r_chains.append(std::move(chain));
      chain = MassLoop();
      chain.kind = loop.kind;
      outline.clear();
      return true;
    };
    for (CurveSheetEdge *edge : edges) {
      if (sheet_debug_enabled()) {
        fprintf(stderr, "SHEET_MASS   face=%d loop=%d(%d) edge=%d side=%d t=(%g,%g) rev=%d order=%d\n",
                face.face_id, loop.loop_id, int(loop.kind), edge->edge_id, int(edge->side),
                double(edge->t0), double(edge->t1), int(edge->reversed), edge->loop_order);
      }
      /* The start of this coedge: it continues the chain, or the gap is a parameter side that
       * the chain follows, or a new chain begins. */
      auto begin = [&](const double2 &raw, const int vert_a) -> bool {
        if (open) {
          double2 start = raw;
          for (int axis = 0; axis < 2; axis++) {
            if (mf.cyc[axis]) {
              start[axis] -= std::round(start[axis] - last[axis]);
            }
          }
          if (fabs(start.x - last.x) < 2.0e-3 && fabs(start.y - last.y) < 2.0e-3) {
            last_vert = 0;
            return true;
          }
          /* The same vertex ends one coedge and starts the next: the two pcurves meet there up to
           * the tolerance of the sheet, and the gap between them is closed by a straight piece. */
          if (vert_a != 0 && vert_a == last_vert && collapses(last, start, vert_a)) {
            bridge(start);
            chain.sampled++;
            return true;
          }
          if (on_side(last, start)) {
            bridge(start);
            return true;
          }
          if (!finish()) {
            return false;
          }
        }
        first = last = raw;
        first_vert = vert_a;
        open = true;
        return true;
      };
      auto place = [&](double2 p) {
        if (open) {
          for (int axis = 0; axis < 2; axis++) {
            if (mf.cyc[axis]) {
              p[axis] -= std::round(p[axis] - last[axis]);
            }
          }
        }
        return p;
      };
      Vector<double2> uv;
      MassPiece piece;
      if (edge->side >= 0) {
        /* A parameter side is a straight line in UV, walked the way its parameter runs. */
        const bool full = edge->t0 == 0.0f && edge->t1 == 0.0f;
        float su0, sv0, su1, sv1;
        side_uv_at(edge->side, full ? 0.0f : edge->t0, su0, sv0);
        side_uv_at(edge->side, full ? 1.0f : edge->t1, su1, sv1);
        const double2 raw0 = double2(double(su0), double(sv0));
        if (!begin(raw0, edge->vert_a_id)) {
          return false;
        }
        piece.uv0 = place(raw0);
        /* Only the start is placed by the nearest turn: the end keeps the side's own extent,
         * which for a whole side of a closed carrier is a full turn. */
        piece.uv1 = piece.uv0 + double2(double(su1) - double(su0), double(sv1) - double(sv0));
        last = piece.uv1;
        uv.append(piece.uv0);
        uv.append(piece.uv1);
        chain.pieces.append(std::move(piece));
      }
      else {
        Vector<float2> uvf;
        if (!coedge_uv(cu, edge, uvf) || uvf.size() < 2) {
          r_why = "edge without curve samples";
          return false;
        }
        const double2 raw0 = double2(double(uvf[0].x), double(uvf[0].y));
        if (!begin(raw0, edge->vert_a_id)) {
          return false;
        }
        for (const float2 &q : uvf) {
          const double2 p = place(double2(double(q.x), double(q.y)));
          uv.append(p);
          last = p;
        }
        const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
        Vector<double3> co;
        for (int i = 0; i < curve->co_num; i++) {
          co.append(double3(double(curve->co[i * 3]), double(curve->co[i * 3 + 1]),
                            double(curve->co[i * 3 + 2])));
        }
        if (edge->reversed) {
          std::reverse(co.begin(), co.end());
        }
        if (co.size() != uv.size()) {
          r_why = "curve and pcurve samples differ";
          return false;
        }
        piece.linear = false;
        if (mass_exact_piece(cu, edge, curve, co, piece)) {
          piece.seed_co = co;
          piece.seed_uv = uv;
          chain.pieces.append(std::move(piece));
        }
        else {
          /* Samples only: each segment is a straight piece of the boundary. */
          chain.sampled++;
          for (int i = 0; i + 1 < uv.size(); i++) {
            MassPiece seg;
            seg.uv0 = uv[i];
            seg.uv1 = uv[i + 1];
            /* A sample that landed across the seam of a closed parameter must take the short
             * way back, or the chord sweeps the whole period instead of the little hole. */
            for (int axis = 0; axis < 2; axis++) {
              if (!mf.cyc[axis]) {
                continue;
              }
              double d = seg.uv1[axis] - seg.uv0[axis];
              d -= std::round(d);
              seg.uv1[axis] = seg.uv0[axis] + d;
            }
            chain.pieces.append(std::move(seg));
          }
        }
      }
      for (const double2 &p : uv) {
        outline.append(p);
      }
      last_vert = edge->vert_b_id;
    }
    if (!finish()) {
      return false;
    }
  }
  return true;
}

/** Reverse a boundary: pieces in the opposite order, each run backwards. */
static void mass_loop_reverse(MassLoop &loop)
{
  std::reverse(loop.pieces.begin(), loop.pieces.end());
  for (MassPiece &piece : loop.pieces) {
    if (piece.linear) {
      std::swap(piece.uv0, piece.uv1);
      continue;
    }
    auto inner = piece.curve;
    piece.curve = [inner](double s, double3 &p, double3 &dp) {
      inner(1.0 - s, p, dp);
      dp = -dp;
    };
    std::reverse(piece.seed_co.begin(), piece.seed_co.end());
    std::reverse(piece.seed_uv.begin(), piece.seed_uv.end());
  }
  for (int axis = 0; axis < 2; axis++) {
    loop.turns[axis] = -loop.turns[axis];
  }
  loop.area = -loop.area;
}

/**
 * Add the Green integral of one chain's pieces to `r_out`. `lift_cross` moves the chain by whole
 * turns along `inner_axis`, the axis the band between two winding chains crosses: the inner
 * integral runs from 0 to the chain, so a band across the seam of that axis needs its far chain
 * a turn on.
 */
static bool mass_chain_add(const MassFace &mf,
                           const MassLoop &chain,
                           const int inner_axis,
                           const double lift_cross,
                           double r_out[MASS_N])
{
  for (const MassPiece &piece : chain.pieces) {
    MassPiece shifted = piece;
    if (lift_cross != 0.0) {
      if (shifted.linear) {
        shifted.uv0[inner_axis] += lift_cross;
        shifted.uv1[inner_axis] += lift_cross;
      }
      else {
        for (double2 &uv : shifted.seed_uv) {
          uv[inner_axis] += lift_cross;
        }
      }
    }
    double part[MASS_N];
    if (!mass_piece_integral(mf, shifted, inner_axis, part)) {
      return false;
    }
    for (int i = 0; i < MASS_N; i++) {
      r_out[i] += part[i];
    }
  }
  return true;
}

/** The integrals of one face over its trimmed domain. */
static bool mass_face_trimmed(const MassFace &mf,
                              Vector<MassLoop> &chains,
                              double r_out[MASS_N],
                              int &r_sampled,
                              const char *&r_why)
{
  for (int i = 0; i < MASS_N; i++) {
    r_out[i] = 0.0;
  }
  Vector<MassLoop *> winding, closed;
  int along = -1;
  for (MassLoop &chain : chains) {
    r_sampled += chain.sampled;
    const int axis = (chain.turns[0] != 0) ? 0 : (chain.turns[1] != 0 ? 1 : -1);
    if (axis < 0) {
      closed.append(&chain);
      continue;
    }
    if (abs(chain.turns[axis]) != 1 || chain.turns[1 - axis] != 0 || (along >= 0 && along != axis)) {
      r_why = "chain winds more than once, or around both parameters";
      if (sheet_debug_enabled()) {
        for (const MassLoop &c : chains) {
          fprintf(stderr, "SHEET_MASS   chain kind=%d turns=(%d,%d) pieces=%d area=%g across=%g\n",
                  int(c.kind), c.turns[0], c.turns[1], int(c.pieces.size()), c.area, c.across);
        }
      }
      return false;
    }
    along = axis;
    winding.append(&chain);
  }
  if (!winding.is_empty()) {
    if (winding.size() != 2) {
      r_why = "unpaired chains around a closed parameter";
      return false;
    }
    /* The region lies between the two chains. Green's theorem keeps it on the left: across
     * a band that runs along u the lower chain goes the way u grows, the upper one against
     * it; along v the senses swap. The inner integral crosses the band. */
    const int cross = 1 - along;
    MassLoop *a = winding[0], *b = winding[1];
    MassLoop *lower, *upper;
    if (mf.cyc[cross]) {
      /* Around a second closed parameter the band goes from the outer loop up to the hole. */
      lower = (a->kind == CU_SHEET_LOOP_OUTER) ? a : b;
      upper = (lower == a) ? b : a;
    }
    else {
      lower = (a->across <= b->across) ? a : b;
      upper = (lower == a) ? b : a;
    }
    const int lower_turn = (along == 0) ? 1 : -1;
    if (lower->turns[along] != lower_turn) {
      mass_loop_reverse(*lower);
    }
    if (upper->turns[along] != -lower_turn) {
      mass_loop_reverse(*upper);
    }
    double lift = 0.0;
    if (mf.cyc[cross]) {
      double width = upper->across - lower->across;
      width -= floor(width);
      lift = lower->across + width - upper->across;
      if (sheet_debug_enabled()) {
        fprintf(stderr,
                "SHEET_MASS_BAND along=%d lower_kind=%d lower_across=%.6f lower_turn=%d "
                "upper_kind=%d upper_across=%.6f upper_turn=%d width=%.6f\n",
                along,
                int(lower->kind),
                lower->across,
                lower->turns[along],
                int(upper->kind),
                upper->across,
                upper->turns[along],
                width);
      }
    }
    if (!mass_chain_add(mf, *lower, cross, 0.0, r_out) ||
        !mass_chain_add(mf, *upper, cross, lift, r_out))
    {
      r_why = "boundary integral failed";
      return false;
    }
  }
  /* The loop kind does not always say which chain is the outline: an extruded ring has its
   * outline and its hole as two chains of one outer loop. A face is connected, so of several
   * chains that all claim to be outer, the one enclosing the most is, and the rest are holes.
   * Between two winding chains the band is the outline, and every closed chain is a hole. */
  const MassLoop *outline = nullptr;
  bool outer_by_area = false;
  if (winding.is_empty() && closed.size() >= 2) {
    outer_by_area = true;
    for (const MassLoop *chain : closed) {
      if (chain->kind == CU_SHEET_LOOP_HOLE) {
        outer_by_area = false;
        break;
      }
      if (outline == nullptr || fabs(chain->area) > fabs(outline->area)) {
        outline = chain;
      }
    }
  }
  for (MassLoop *chain : closed) {
    /* A polygon of the plane: outer loops run counterclockwise, holes clockwise. */
    const bool want_ccw = outer_by_area      ? chain == outline :
                          !winding.is_empty() ? false :
                                                chain->kind != CU_SHEET_LOOP_HOLE;
    if ((chain->area > 0.0) != want_ccw) {
      mass_loop_reverse(*chain);
    }
    if (!mass_chain_add(mf, *chain, 0, 0.0, r_out)) {
      r_why = "boundary integral failed";
      return false;
    }
  }
  return true;
}

bool sheet_mass_compute(Curve *cu, SheetMass &r)
{
  r = SheetMass();
  r.closed = cu->sheet_kind == CU_SHEET_KIND_SOLID;
  /* The center of the control boxes of the faces: the positions are taken from there. */
  float mn[3] = {1.0e30f, 1.0e30f, 1.0e30f}, mx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  bool any = false;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const Nurb *nu = nurb_at(cu, face.nu_index);
    if (nu == nullptr || !is_face_nurb(nu)) {
      continue;
    }
    for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
      minmax_v3v3_v3(mn, mx, nu->bp[i].vec);
    }
    any = true;
  }
  if (!any) {
    return false;
  }
  const double3 origin(0.5 * (double(mn[0]) + double(mx[0])),
                       0.5 * (double(mn[1]) + double(mx[1])),
                       0.5 * (double(mn[2]) + double(mx[2])));
  double total[MASS_N] = {};
  for (const CurveSheetFace &face : cu->sheet_faces) {
    r.faces++;
    const Nurb *nu = nurb_at(cu, face.nu_index);
    MassFace mf;
    double part[MASS_N] = {};
    const char *why = nullptr;
    bool ok = nu != nullptr && mf.init(nu, (face.sense < 0) ? -1.0 : 1.0, origin);
    if (!ok) {
      why = "face is not a surface";
    }
    int sampled = 0;
    if (ok) {
      Vector<MassLoop> chains;
      ok = mass_face_chains(cu, face, mf, chains, why);
      if (ok) {
        /* No boundary at all is a closed surface in both parameters: its whole rectangle. */
        ok = chains.is_empty() ? mf.whole(part) : mass_face_trimmed(mf, chains, part, sampled, why);
        if (!ok && why == nullptr) {
          why = "integration failed";
        }
      }
    }
    if (!ok) {
      r.failed_faces++;
      if (r.failure == nullptr) {
        r.failure = why;
      }
      if (sheet_debug_enabled() || std::getenv("SEAT_MASS") != nullptr) {
        fprintf(stderr, "SHEET_MASS face=%d nu=%d not measured: %s\n",
                face.face_id, face.nu_index, why != nullptr ? why : "?");
      }
      continue;
    }
    if (std::getenv("SEAT_MASS") != nullptr) {
      fprintf(stderr, "SHEET_MASS face=%d nu=%d vol=%.6f sampled=%d\n",
              face.face_id, face.nu_index, part[0], sampled);
    }
    if (sampled > 0) {
      r.sampled_faces++;
    }
    for (int i = 0; i < MASS_N; i++) {
      total[i] += part[i];
    }
  }
  r.volume = total[0];
  r.area = total[1];
  if (r.failed_faces == 0 && std::isfinite(r.area) && r.area > 0.0) {
    r.area_centroid_valid = true;
    for (int i = 0; i < 3; i++) {
      r.area_centroid[i] = origin[i] + total[11 + i] / r.area;
      r.area_centroid_valid &= std::isfinite(r.area_centroid[i]);
    }
  }
  if (fabs(r.volume) > 0.0) {
    const double3 m(total[2], total[3], total[4]);
    const double3 c = m / r.volume;
    r.centroid[0] = origin.x + c.x;
    r.centroid[1] = origin.y + c.y;
    r.centroid[2] = origin.z + c.z;
    /* Second moments about the centroid: S - m m^T / V. */
    const double sxx = total[5] - m.x * m.x / r.volume;
    const double syy = total[6] - m.y * m.y / r.volume;
    const double szz = total[7] - m.z * m.z / r.volume;
    const double sxy = total[8] - m.x * m.y / r.volume;
    const double syz = total[9] - m.y * m.z / r.volume;
    const double szx = total[10] - m.z * m.x / r.volume;
    r.inertia[0] = syy + szz;
    r.inertia[1] = szz + sxx;
    r.inertia[2] = sxx + syy;
    r.inertia[3] = -sxy;
    r.inertia[4] = -syz;
    r.inertia[5] = -szx;
  }
  return r.failed_faces == 0;
}

/** The exact volume of `cu`, when every face could be measured. */
static bool sheet_mass_volume(Curve *cu, double &r_volume)
{
  SheetMass mass;
  if (!sheet_mass_compute(cu, mass)) {
    return false;
  }
  r_volume = mass.volume;
  return true;
}
