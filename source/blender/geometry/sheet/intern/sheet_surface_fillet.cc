/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Rolling-ball computation extracted from editcurve_ssi.cc. Output installation,
 * history, trim ownership, Main, selection and notifications stay in the caller. */

#include <cmath>
#include <utility>

#include "BKE_curve.hh"
#include "BKE_nurbs_fit.hh"
#include "BLI_math_base.hh"
#include "BLI_math_base_c.hh"
#include "BLI_math_vector_c.hh"
#include "GEO_sheet_ssi.hh"
#include "GEO_sheet_surface_fillet.hh"
#include "GEO_sheet_surface_trim.hh"
#include "MEM_guardedalloc.h"

namespace blender::surface_fillet {

/**
 * A closed UV loop that runs once around a periodic direction of `nu`, like a ring
 * on a cylinder, bounds no area in the parameter square: it is a line across the
 * domain that jumps back over the seam. Unwrapped it is an open curve from one
 * side of the seam to the other, which #ed_uv_kept_loop closes with the domain
 * edges into the band on one side of the ring. Returns false and leaves `uv`
 * alone for any other loop.
 */
static bool uv_unwrap_seam_loop(const Nurb *nu, Vector<float> &uv)
{
  const int n = int(uv.size() / 2);
  if (n < 3) {
    return false;
  }
  for (int dir = 0; dir < 2; dir++) {
    const bool cyclic = ((dir == 0 ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0;
    if (!cyclic) {
      continue;
    }
    int jumps = 0;
    int at = -1;
    for (int i = 0; i < n; i++) {
      const float a = uv[i * 2 + dir];
      const float b = uv[((i + 1) % n) * 2 + dir];
      if (fabsf(b - a) > 0.5f) {
        jumps++;
        at = i;
      }
    }
    if (jumps != 1) {
      continue;
    }
    /* Start right after the jump, so the points run from one seam side to the other. */
    const int other = 1 - dir;
    const float *p_end = &uv[at * 2];
    const float *p_start = &uv[((at + 1) % n) * 2];
    /* The jump segment, unwrapped, crosses the seam at `seam`. */
    const bool rising = p_end[dir] > p_start[dir];
    const float seam = rising ? 1.0f : 0.0f;
    const float a = p_end[dir];
    const float b = p_start[dir] + (rising ? 1.0f : -1.0f);
    const float t = (fabsf(b - a) > 1.0e-8f) ? (seam - a) / (b - a) : 0.5f;
    const float cross = p_end[other] + t * (p_start[other] - p_end[other]);
    Vector<float> out;
    auto push = [&](const float d, const float o) {
      float pt[2];
      pt[dir] = d;
      pt[other] = o;
      out.append(pt[0]);
      out.append(pt[1]);
    };
    push(1.0f - seam, cross);
    for (int k = 1; k <= n; k++) {
      const int i = (at + k) % n;
      push(uv[i * 2 + dir], uv[i * 2 + other]);
    }
    push(seam, cross);
    uv = std::move(out);
    return true;
  }
  return false;
}

static bool contact_row(const EdSSIPoint &pt,
                        float radius,
                        bool reverse,
                        bool chamfer,
                        float a[3],
                        float mid[3],
                        float b[3],
                        float &weight,
                        const char **r_err)
{
  float na[3], nb[3];
  copy_v3_v3(na, pt.n_a);
  copy_v3_v3(nb, pt.n_b);
  if (reverse) {
    negate_v3(na);
    negate_v3(nb);
  }
  if (!normals_transverse(na, nb)) {
    *r_err = "The surfaces are tangent; this version does not build a fillet there";
    return false;
  }
  const float c = dot_v3v3(na, nb);
  if (fabsf(1.0f + c) < 1.0e-3f) {
    *r_err = "The surface normals are opposite; the fillet is undefined";
    return false;
  }
  const float ang = angle_v3v3(na, nb);
  const float half = ang * 0.5f;
  weight = cosf(half);
  if (weight < 0.05f) {
    *r_err = "The angle between the surfaces is too large for one rational arc";
    return false;
  }
  const float k = radius / (1.0f + c);
  float center[3];
  copy_v3_v3(center, pt.co);
  madd_v3_v3fl(center, na, k);
  madd_v3_v3fl(center, nb, k);
  copy_v3_v3(a, center);
  madd_v3_v3fl(a, na, -radius);
  copy_v3_v3(b, center);
  madd_v3_v3fl(b, nb, -radius);
  float bis[3];
  add_v3_v3v3(bis, na, nb);
  if (normalize_v3(bis) < 1.0e-8f) {
    *r_err = "Could not build the fillet section";
    return false;
  }
  copy_v3_v3(mid, center);
  madd_v3_v3fl(mid, bis, -radius / weight);
  if (chamfer) {
    mid_v3_v3v3(mid, a, b);
    weight = 1.0f;
  }
  return true;
}

/* Project a rolling-ball contact onto the surface and return normalized UV. */
static bool contact_uv(
    const Surf &s, const float co[3], float guess_u, float guess_v, float out[2], float tol)
{
  const float accept = max_ff(tol, 1.0e-3f);
  float u = s.umin + clamp_f(guess_u, 0.0f, 1.0f) * (s.umax - s.umin);
  float v = s.vmin + clamp_f(guess_v, 0.0f, 1.0f) * (s.vmax - s.vmin);
  const float u0 = u;
  const float v0 = v;
  if (!project_uv(s, co, u, v, false, accept)) {
    u = u0;
    v = v0;
    if (!project_uv(s, co, u, v, true, accept)) {
      return false;
    }
  }
  out[0] = (fabsf(s.umax - s.umin) < 1.0e-8f) ? 0.0f : (u - s.umin) / (s.umax - s.umin);
  out[1] = (fabsf(s.vmax - s.vmin) < 1.0e-8f) ? 0.0f : (v - s.vmin) / (s.vmax - s.vmin);
  out[0] = clamp_f(out[0], 0.0f, 1.0f);
  out[1] = clamp_f(out[1], 0.0f, 1.0f);
  return true;
}

static bool uv_poly_contains(const float *xy, int count, const float test[2])
{
  bool in = false;
  for (int i = 0, j = count - 1; i < count; j = i++) {
    const float xi = xy[i * 2 + 0];
    const float yi = xy[i * 2 + 1];
    const float xj = xy[j * 2 + 0];
    const float yj = xy[j * 2 + 1];
    const bool hit = ((yi > test[1]) != (yj > test[1])) &&
                     (test[0] < (xj - xi) * (test[1] - yi) / (yj - yi + 1.0e-20f) + xi);
    if (hit) {
      in = !in;
    }
  }
  return in;
}

struct FilletSection {
  float a[3];
  float mid[3];
  float b[3];
  float w;
  float uv_a[2];
  float uv_b[2];
};

static bool uv_hits_border(const float uv[2])
{
  return uv[0] <= 0.002f || uv[0] >= 0.998f || uv[1] <= 0.002f || uv[1] >= 0.998f;
}

/* Slide a finished section along the contact until one end lies on a surface
 * border. An open rolling-ball fillet otherwise stops short of the patches. */
static bool project_section_point(
    const Surf &s, const float co[3], const float guess[2], float out_uv[2], float out_co[3])
{
  float u = s.umin + clamp_f(guess[0], 0.0f, 1.0f) * (s.umax - s.umin);
  float v = s.vmin + clamp_f(guess[1], 0.0f, 1.0f) * (s.vmax - s.vmin);
  if (!project_closest(s, co, u, v, false) && !project_closest(s, co, u, v, true)) {
    return false;
  }
  float Su[3], Sv[3], n[3];
  if (!surf_eval(s, u, v, out_co, Su, Sv, n)) {
    return false;
  }
  if (len_v3v3(out_co, co) > 0.12f) {
    return false;
  }
  out_uv[0] = (fabsf(s.umax - s.umin) < 1.0e-8f) ? 0.0f : (u - s.umin) / (s.umax - s.umin);
  out_uv[1] = (fabsf(s.vmax - s.vmin) < 1.0e-8f) ? 0.0f : (v - s.vmin) / (s.vmax - s.vmin);
  out_uv[0] = clamp_f(out_uv[0], 0.0f, 1.0f);
  out_uv[1] = clamp_f(out_uv[1], 0.0f, 1.0f);
  return true;
}

static void extend_fillet_end(const Surf &A,
                              const Surf &B,
                              Vector<FilletSection> &sections,
                              const bool front)
{
  if (sections.size() < 2) {
    return;
  }
  const FilletSection &tip = front ? sections.first() : sections.last();
  if (uv_hits_border(tip.uv_a) && uv_hits_border(tip.uv_b)) {
    return;
  }
  const FilletSection &prev = front ? sections[1] : sections[sections.size() - 2];
  float dir[3], dir_b[3];
  sub_v3_v3v3(dir, tip.a, prev.a);
  sub_v3_v3v3(dir_b, tip.b, prev.b);
  add_v3_v3(dir, dir_b);
  if (normalize_v3(dir) < 1.0e-8f) {
    return;
  }
  Vector<FilletSection> added;
  FilletSection cur = tip;
  for (int k = 0; k < 20; k++) {
    FilletSection nxt = cur;
    madd_v3_v3fl(nxt.a, dir, 0.03f);
    madd_v3_v3fl(nxt.b, dir, 0.03f);
    madd_v3_v3fl(nxt.mid, dir, 0.03f);
    float ua[2], ub[2], ca[3], cb[3];
    if (!project_section_point(A, nxt.a, cur.uv_a, ua, ca) ||
        !project_section_point(B, nxt.b, cur.uv_b, ub, cb))
    {
      break;
    }
    float old_mid[3], new_mid[3], delta[3];
    mid_v3_v3v3(old_mid, cur.a, cur.b);
    sub_v3_v3v3(delta, cur.mid, old_mid);
    copy_v3_v3(nxt.a, ca);
    copy_v3_v3(nxt.b, cb);
    mid_v3_v3v3(new_mid, ca, cb);
    add_v3_v3v3(nxt.mid, new_mid, delta);
    copy_v2_v2(nxt.uv_a, ua);
    copy_v2_v2(nxt.uv_b, ub);
    if (len_v3v3(nxt.a, cur.a) < 1.0e-4f && len_v3v3(nxt.b, cur.b) < 1.0e-4f) {
      break;
    }
    added.append(nxt);
    cur = nxt;
    if (uv_hits_border(ua) || uv_hits_border(ub)) {
      break;
    }
  }
  if (added.is_empty()) {
    return;
  }
  if (!front) {
    for (const FilletSection &s : added) {
      sections.append(s);
    }
    return;
  }
  Vector<FilletSection> merged;
  for (int i = int(added.size()) - 1; i >= 0; i--) {
    merged.append(added[i]);
  }
  for (const FilletSection &s : sections) {
    merged.append(s);
  }
  sections = std::move(merged);
}

bool compute(Object *ob_a,
             Nurb *nu_a,
             Object *ob_b,
             Nurb *nu_b,
             const float radius,
             const int profile,
             const bool reverse,
             Result &result,
             const char **r_error)
{
  Surf a, b;
  surf_init(a, ob_a, nu_a);
  surf_init(b, ob_b, nu_b);
  return compute(a, b, radius, profile, reverse, result, r_error);
}

bool compute(const Surf &surf_a,
             const Surf &surf_b,
             const float radius,
             const int profile,
             const bool reverse,
             Result &result,
             const char **r_error)
{
  Nurb *nu_a = surf_a.nu;
  Nurb *nu_b = surf_b.nu;
  const char *err = "Fillet failed";
  EdSSIResult ssi = {nullptr, 0, false};
  if (!ed_surf_ssi_trace(surf_a, surf_b, &ssi, &err)) {
    *r_error = err;
    return false;
  }
  const bool chamfer = profile == 1;
  if (radius <= 1.0e-6f) {
    ed_ssi_result_free(&ssi);
    *r_error = "Fillet radius must be positive";
    return false;
  }
  const int src_n = ssi.count;
  const short vflag = ssi.closed ? short(CU_NURB_CYCLIC) : short(CU_NURB_ENDPOINT);
  const int pntsu = chamfer ? 2 : 3;
  const short orderu = chamfer ? 2 : 3;
  const float tol = scene_tol(surf_a, surf_b);
  Vector<FilletSection> sections;
  sections.reserve(src_n);
  for (int i = 0; i < src_n; i++) {
    FilletSection row;
    if (!contact_row(ssi.points[i], radius, reverse, chamfer, row.a, row.mid, row.b, row.w, &err))
    {
      ed_ssi_result_free(&ssi);
      *r_error = err;
      return false;
    }
    if (!contact_uv(surf_a, row.a, ssi.points[i].uv_a[0], ssi.points[i].uv_a[1], row.uv_a, tol) ||
        !contact_uv(surf_b, row.b, ssi.points[i].uv_b[0], ssi.points[i].uv_b[1], row.uv_b, tol))
    {
      ed_ssi_result_free(&ssi);
      *r_error = "Could not place the fillet on the surfaces";
      return false;
    }
    /* A stalled march leaves two sections on top of each other. Relative to the
     * model: a fixed 0.015 dropped most sections of a small part. */
    if (!sections.is_empty() && len_v3v3(row.a, sections.last().a) < 10.0f * tol &&
        len_v3v3(row.b, sections.last().b) < 10.0f * tol)
    {
      continue;
    }
    sections.append(row);
  }
  if (sections.size() < 2) {
    ed_ssi_result_free(&ssi);
    *r_error = "The fillet contact curve is too short";
    return false;
  }
  if (!ssi.closed) {
    extend_fillet_end(surf_a, surf_b, sections, true);
    extend_fillet_end(surf_a, surf_b, sections, false);
  }
  const int nV = int(sections.size());
  Nurb *fillet = ed_nurb_new_surface(pntsu, nV, orderu, 2, CU_NURB_ENDPOINT, vflag);
  if (fillet == nullptr) {
    ed_ssi_result_free(&ssi);
    *r_error = "Could not allocate the fillet surface";
    return false;
  }
  /* Section U runs from surface A to B by default, so Su × Sv points out of the
   * normal wedge. Flip U once when that happens; the shape stays, the normal matches. */
  if (sections.size() >= 2) {
    const int mid = nV / 2;
    float na[3], nb[3], bis[3];
    copy_v3_v3(na, ssi.points[mid].n_a);
    copy_v3_v3(nb, ssi.points[mid].n_b);
    if (reverse) {
      negate_v3(na);
      negate_v3(nb);
    }
    add_v3_v3v3(bis, na, nb);
    bool known = false;
    bool matches = true;
    for (int i = 0; i < nV; i++) {
      const int j = (i + 1) % nV;
      if (!ssi.closed && j == 0) {
        continue;
      }
      float su[3], sv[3], nsec[3];
      sub_v3_v3v3(su, sections[i].b, sections[i].a);
      sub_v3_v3v3(sv, sections[j].a, sections[i].a);
      if (len_v3(su) < 1.0e-8f || len_v3(sv) < 1.0e-8f) {
        continue;
      }
      cross_v3_v3v3(nsec, su, sv);
      matches = dot_v3v3(nsec, bis) >= 0.0f;
      known = true;
      break;
    }
    if (known && !matches) {
      for (FilletSection &row : sections) {
        float tmp[3];
        copy_v3_v3(tmp, row.a);
        copy_v3_v3(row.a, row.b);
        copy_v3_v3(row.b, tmp);
      }
    }
  }
  Vector<float> uva;
  Vector<float> uvb;
  for (int i = 0; i < nV; i++) {
    const FilletSection &row = sections[i];
    auto write = [&](int u, const float co[3], float weight) {
      BPoint *bp = &fillet->bp[i * pntsu + u];
      copy_v3_v3(bp->vec, co);
      bp->vec[3] = weight;
      bp->f1 = SELECT;
      bp->radius = 1.0f;
      bp->weight = 1.0f;
    };
    write(0, row.a, 1.0f);
    if (chamfer) {
      write(1, row.b, 1.0f);
    }
    else {
      write(1, row.mid, row.w);
      write(2, row.b, 1.0f);
    }
    /* Trim on the contact curve, not the intersection. */
    uva.append(row.uv_a[0]);
    uva.append(row.uv_a[1]);
    uvb.append(row.uv_b[0]);
    uvb.append(row.uv_b[1]);
  }
  /* The contact rows are exact rolling ball sections. One cubic fit along the
   * spine replaces the ruled strip between them. */
  {
    bke::nurbs_fit::FitStats stats;
    Nurb *fit = bke::nurbs_fit::fit_rows_v(
        *fillet, {}, bke::nurbs_fit::default_order, tol, bke::nurbs_fit::max_fit_rows, &stats);
    if (fit != nullptr) {
      fit->resolv = short(bke::nurbs_fit::display_resolution(stats));
      BKE_nurb_free(fillet);
      fillet = fit;
    }
  }
  const bool closed = ssi.closed;
  const float test_a[2] = {ssi.points[nV / 2].uv_a[0], ssi.points[nV / 2].uv_a[1]};
  const float test_b[2] = {ssi.points[nV / 2].uv_b[0], ssi.points[nV / 2].uv_b[1]};
  const int traced = ssi.count;
  ed_ssi_result_free(&ssi);

  float *loop_a = nullptr;
  float *loop_b = nullptr;
  int na = 0, nb = 0;
  Vector<float> closed_a, closed_b;
  /* Open contact: splice onto the old boundary and keep the side that does not
   * contain the intersection, as one exterior AND. Closed contact: drop whichever
   * side of that loop contains the intersection. reverse already flipped the normals,
   * so the contact curve itself is on the requested wedge. */
  int type_a = CU_TRIM_EXTERIOR;
  int type_b = CU_TRIM_EXTERIOR;
  /* A closed contact around a cylinder is open in its parameter square. */
  const bool open_a = !closed || uv_unwrap_seam_loop(nu_a, uva);
  const bool open_b = !closed || uv_unwrap_seam_loop(nu_b, uvb);
  bool owned_a = false;
  bool owned_b = false;
  bool spliced = true;
  if (open_a) {
    spliced = surface_trim::kept_loop(
        nu_a, uva.data(), int(uva.size() / 2), test_a, false, true, &loop_a, &na, &err);
    owned_a = loop_a != nullptr;
  }
  else {
    closed_a = uva;
    loop_a = closed_a.data();
    na = int(closed_a.size() / 2);
    if (uv_poly_contains(loop_a, na, test_a)) {
      type_a = CU_TRIM_INTERIOR;
    }
  }
  if (spliced && open_b) {
    spliced = surface_trim::kept_loop(
        nu_b, uvb.data(), int(uvb.size() / 2), test_b, false, true, &loop_b, &nb, &err);
    owned_b = loop_b != nullptr;
  }
  else if (spliced) {
    closed_b = uvb;
    loop_b = closed_b.data();
    nb = int(closed_b.size() / 2);
    if (uv_poly_contains(loop_b, nb, test_b)) {
      type_b = CU_TRIM_INTERIOR;
    }
  }
  if (!spliced) {
    if (owned_a) {
      MEM_freeN(loop_a);
    }
    if (owned_b) {
      MEM_freeN(loop_b);
    }
    BKE_nurb_free(fillet);
    *r_error = err;
    return false;
  }
  result.trim_a.extend(Span<float>(loop_a, na * 2));
  result.trim_b.extend(Span<float>(loop_b, nb * 2));
  result.type_a = type_a;
  result.type_b = type_b;
  result.traced = traced;
  result.surface = fillet;
  if (owned_a) {
    MEM_freeN(loop_a);
  }
  if (owned_b) {
    MEM_freeN(loop_b);
  }
  return true;
}

}  // namespace blender::surface_fillet
