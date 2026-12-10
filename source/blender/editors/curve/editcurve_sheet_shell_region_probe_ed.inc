/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_region_probe.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static bool ray_triangle(const float orig[3],
                         const float dir[3],
                         const float a[3],
                         const float b[3],
                         const float c[3],
                         float *r_t,
                         float *r_ndot)
{
  float ab[3], ac[3], pvec[3], tvec[3], qvec[3];
  sub_v3_v3v3(ab, b, a);
  sub_v3_v3v3(ac, c, a);
  cross_v3_v3v3(pvec, dir, ac);
  const float det = dot_v3v3(ab, pvec);
  *r_ndot = det;
  if (fabsf(det) < 1.0e-8f) {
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
  return true;
}

static int nurb_ray_crossings(Nurb *nu, const float orig[3], const float dir[3], bool *r_tangent)
{
  if (nu == nullptr || nu->bp == nullptr) {
    return 0;
  }
  int hits = 0;
  constexpr int N = 6;
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  float grid[7][7][3];
  for (int j = 0; j <= N; j++) {
    for (int i = 0; i <= N; i++) {
      const float u = umin + (umax - umin) * float(i) / float(N);
      const float v = vmin + (vmax - vmin) * float(j) / float(N);
      float du[3], dv[3], duu[3], duv[3], dvv[3];
      BKE_nurb_eval_surface(nu, u, v, grid[j][i], du, dv, duu, duv, dvv);
    }
  }
  for (int j = 0; j < N; j++) {
    for (int i = 0; i < N; i++) {
      const float *p00 = grid[j][i];
      const float *p10 = grid[j][i + 1];
      const float *p01 = grid[j + 1][i];
      const float *p11 = grid[j + 1][i + 1];
      float t = 0.0f, nd = 0.0f;
      if (ray_triangle(orig, dir, p00, p10, p11, &t, &nd)) {
        if (fabsf(nd) < 0.08f) {
          *r_tangent = true;
        }
        else {
          hits++;
        }
      }
      if (ray_triangle(orig, dir, p00, p11, p01, &t, &nd)) {
        if (fabsf(nd) < 0.08f) {
          *r_tangent = true;
        }
        else {
          hits++;
        }
      }
    }
  }
  return hits;
}

static void nurb_ray_hit_times(Nurb *nu, const float orig[3], const float dir[3], Vector<float> &times)
{
  if (nu == nullptr || nu->bp == nullptr) {
    return;
  }
  /* Degree-1 faces are the four control corners. Sampling the evaluator
   * misses the quad, so every centroid is classified outside and a difference
   * deletes the tool without cutting the body. */
  if (nu->pntsu == 2 && nu->pntsv == 2) {
    const float *a = nu->bp[0].vec;
    const float *b = nu->bp[1].vec;
    const float *d = nu->bp[2].vec;
    const float *c = nu->bp[3].vec;
    float t = 0.0f, nd = 0.0f;
    if (ray_triangle(orig, dir, a, b, c, &t, &nd) && fabsf(nd) >= 0.08f) {
      times.append(t);
    }
    if (ray_triangle(orig, dir, a, c, d, &t, &nd) && fabsf(nd) >= 0.08f) {
      times.append(t);
    }
    return;
  }
  constexpr int N = 6;
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  float grid[7][7][3];
  for (int j = 0; j <= N; j++) {
    for (int i = 0; i <= N; i++) {
      const float u = umin + (umax - umin) * float(i) / float(N);
      const float v = vmin + (vmax - vmin) * float(j) / float(N);
      float du[3], dv[3], duu[3], duv[3], dvv[3];
      BKE_nurb_eval_surface(nu, u, v, grid[j][i], du, dv, duu, duv, dvv);
    }
  }
  for (int j = 0; j < N; j++) {
    for (int i = 0; i < N; i++) {
      const float *p00 = grid[j][i];
      const float *p10 = grid[j][i + 1];
      const float *p01 = grid[j + 1][i];
      const float *p11 = grid[j + 1][i + 1];
      float t = 0.0f, nd = 0.0f;
      if (ray_triangle(orig, dir, p00, p10, p11, &t, &nd) && fabsf(nd) >= 0.08f) {
        times.append(t);
      }
      if (ray_triangle(orig, dir, p00, p11, p01, &t, &nd) && fabsf(nd) >= 0.08f) {
        times.append(t);
      }
    }
  }
}

static bool ray_inside(Curve *cu, const Vector<int> &nus, const float co[3], const float dir[3])
{
  float orig[3];
  copy_v3_v3(orig, co);
  madd_v3_v3fl(orig, dir, 1.0e-3f);
  Vector<float> times;
  for (const int index : nus) {
    nurb_ray_hit_times(nurb_at(cu, index), orig, dir, times);
  }
  if (times.is_empty()) {
    return false;
  }
  std::sort(times.begin(), times.end());
  /* Cap fans meet at one point, so several triangles report the same hit. */
  int hits = 0;
  float last = -1.0e20f;
  for (const float t : times) {
    if (t - last > 1.0e-3f) {
      hits++;
      last = t;
    }
  }
  return (hits % 2) == 1;
}
