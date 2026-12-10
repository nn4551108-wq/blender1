/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Filling a hole of a sheet, or the sides given, with a four-sided NURBS patch: boundary rows from the match/blend construction, the interior from the thin-plate energy.
 * Split out of editcurve_patch.cc (GN3 of memo/geometry_nodes_port_plan.md); what
 * editcurve_patch.cc still uses of it is in GEO_sheet_patch_fill.hh.
 */

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include "DNA_curve_types.h"
#include "DNA_mesh_types.h"
#include "DNA_object_types.h"
#include "BLI_listbase.hh"
#include "BLI_math_base.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"
#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_displist.h"
#include "BKE_idprop.hh"
#include "BKE_mesh.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"
#include "DNA_ID.h"
#include "MEM_guardedalloc.h"
#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

#include "GEO_sheet.hh"
#include "GEO_sheet_patch_fill.hh"

namespace blender {

struct LoopEdge {
  int src = 0;
  int side = 0;
  bool flip = false;
  /** Generated concave arc between two constraint edges. `src` is -1. */
  bool generated = false;
  /** The other selected edge this one faces. -1 for a free arc. */
  int partner_src = -1;
  int partner_side = 0;
  float length = 0.0f;
  float start = 0.0f;
  /** Quadratic Bezier: start, control, end. Used when `generated` is set. */
  float bez[3][3] = {};
};

static bool sample_curve_local(const Nurb *nu, float t, float p[3])
{
  if (nu == nullptr || t < 0.0f) {
    return false;
  }
  t = clamp_f(t, 0.0f, 1.0f);
  if (nu->type == CU_BEZIER) {
    if (nu->bezt == nullptr || nu->pntsu < 2 || (nu->flagu & CU_NURB_CYCLIC) != 0) {
      return false;
    }
    const int segs = nu->pntsu - 1;
    float f = t * float(segs);
    int seg = int(floorf(f));
    if (t >= 1.0f) {
      seg = segs - 1;
      f = 1.0f;
    }
    seg = clamp_i(seg, 0, segs - 1);
    const float s = (t >= 1.0f) ? 1.0f : (f - float(seg));
    const float *p0 = nu->bezt[seg].vec[1];
    const float *p1 = nu->bezt[seg].vec[2];
    const float *p2 = nu->bezt[seg + 1].vec[0];
    const float *p3 = nu->bezt[seg + 1].vec[1];
    const float a = 1.0f - s;
    const float b0 = a * a * a;
    const float b1 = 3.0f * a * a * s;
    const float b2 = 3.0f * a * s * s;
    const float b3 = s * s * s;
    zero_v3(p);
    madd_v3_v3fl(p, p0, b0);
    madd_v3_v3fl(p, p1, b1);
    madd_v3_v3fl(p, p2, b2);
    madd_v3_v3fl(p, p3, b3);
    return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
  }
  if (nu->bp == nullptr || nu->pntsu < 2) {
    return false;
  }
  if (nu->type != CU_POLY && nu->knotsu != nullptr && nu->orderu >= 2 && nu->orderu <= nu->pntsu &&
      nu->orderu < NURBS_MAX_ORDER)
  {
    float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
    BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
    const float span = umax - umin;
    if (span > 1.0e-12f) {
      const float u = umin + t * span;
      BPoint out[1];
      memset(out, 0, sizeof(out));
      BKE_nurbs_curve_eval(u, nu->knotsu, nu->pntsu, nu->orderu, nu->bp, 1, 0, out);
      copy_v3_v3(p, out[0].vec);
      if (std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2])) {
        return true;
      }
    }
  }
  const int n = nu->pntsu;
  const float f = t * float(n - 1);
  int i0 = int(floorf(f));
  if (t >= 1.0f) {
    i0 = n - 2;
  }
  i0 = clamp_i(i0, 0, n - 2);
  const float s = (t >= 1.0f) ? 1.0f : (f - float(i0));
  interp_v3_v3v3(p, nu->bp[i0].vec, nu->bp[i0 + 1].vec, s);
  return std::isfinite(p[0]) && std::isfinite(p[1]) && std::isfinite(p[2]);
}

bool sample_raw(const PatchSrc &src, const int side, const float t, float p[3], float d1[3], float d2[3])
{
  zero_v3(d1);
  zero_v3(d2);
  if (src.curve) {
    if (!sample_curve_local(src.nu, t, p) || src.ob == nullptr) {
      return false;
    }
    float mat[4][4];
    BKE_object_to_mat4(src.ob, mat);
    mul_m4_v3(mat, p);
    return true;
  }
  return ED_patch_sample_side(src.ob, src.nu, side, t, p, d1, d2);
}

static bool build_cands(const PatchSrc &src, Vector<PatchCand> &cands, const char **r_err)
{
  cands.clear();
  auto push_ends = [&](const int side, const float p0[3], const float p1[3]) {
    if (len_v3v3(p0, p1) < 1.0e-8f) {
      return;
    }
    PatchCand forth;
    forth.side = side;
    forth.flip = false;
    copy_v3_v3(forth.a, p0);
    copy_v3_v3(forth.b, p1);
    cands.append(forth);
    PatchCand back;
    back.side = side;
    back.flip = true;
    copy_v3_v3(back.a, p1);
    copy_v3_v3(back.b, p0);
    cands.append(back);
  };
  if (src.curve) {
    float p0[3], p1[3], d1[3], d2[3];
    if (!sample_raw(src, 0, 0.0f, p0, d1, d2) || !sample_raw(src, 0, 1.0f, p1, d1, d2)) {
      *r_err = "Could not evaluate a boundary curve";
      return false;
    }
    push_ends(0, p0, p1);
  }
  else {
    int sides[5];
    const int n = ED_patch_list_sides(src.nu, sides, 5);
    for (int i = 0; i < n; i++) {
      float p0[3], p1[3], d1[3], d2[3];
      if (!sample_raw(src, sides[i], 0.0f, p0, d1, d2) ||
          !sample_raw(src, sides[i], 1.0f, p1, d1, d2))
      {
        continue;
      }
      push_ends(sides[i], p0, p1);
    }
  }
  if (cands.is_empty()) {
    *r_err = "Could not evaluate a boundary";
    return false;
  }
  return true;
}

static float boundary_length(const PatchSrc &src, const int side, const bool flip);

struct FacingItem {
  int src;
  int side;
  int partner_src;
  int partner_side;
  float partner_gap;
  float a[3];
  float b[3];
  float len;
};

static const PatchCand *cand_unflipped(const Vector<PatchCand> &cands, const int side)
{
  for (const PatchCand &cand : cands) {
    if (cand.side == side && !cand.flip) {
      return &cand;
    }
  }
  return nullptr;
}

/**
 * Every edge that faces another selected face, ordered so each end meets the next start.
 * One face can contribute two edges when it sits between two neighbors.
 */
void source_centroid(const PatchSrc &src, float c[3])
{
  zero_v3(c);
  if (src.nu == nullptr || src.nu->bp == nullptr) {
    return;
  }
  const int count = src.nu->pntsu * std::max(src.nu->pntsv, 1);
  if (count <= 0) {
    return;
  }
  float mat[4][4];
  unit_m4(mat);
  if (src.ob != nullptr) {
    BKE_object_to_mat4(src.ob, mat);
  }
  for (int i = 0; i < count; i++) {
    float p[3];
    copy_v3_v3(p, src.nu->bp[i].vec);
    mul_m4_v3(mat, p);
    add_v3_v3(c, p);
  }
  mul_v3_fl(c, 1.0f / float(count));
}

/** Drop an edge whose partner lies on the same side as the face body. */
/**
 * How directly the side `a b` of a face with centroid `face` looks at `hole`: the
 * cosine between its outward normal (in the face, away from the centroid) and the
 * direction to the hole.
 */
static float hole_facing(const float a[3], const float b[3], const float face[3], const float hole[3])
{
  float mid[3], along[3], out[3], to_hole[3];
  mid_v3_v3v3(mid, a, b);
  sub_v3_v3v3(along, b, a);
  if (normalize_v3(along) < 1.0e-8f) {
    return -1.0f;
  }
  sub_v3_v3v3(out, mid, face);
  madd_v3_v3fl(out, along, -dot_v3v3(out, along));
  sub_v3_v3v3(to_hole, hole, mid);
  if (normalize_v3(out) < 1.0e-8f || normalize_v3(to_hole) < 1.0e-8f) {
    return -1.0f;
  }
  return dot_v3v3(out, to_hole);
}

static void restrict_to_hole_edges(const PatchSrc *src,
                                   const int n,
                                   const int hole_side[12],
                                   const float hole[3],
                                   FacingItem *items,
                                   int &ne)
{
  if (src == nullptr || items == nullptr || ne < n || n > 12) {
    return;
  }
  float cent[12][3];
  for (int i = 0; i < n; i++) {
    source_centroid(src[i], cent[i]);
  }
  bool drop[32] = {};
  for (int i = 0; i < ne; i++) {
    const int face = items[i].src;
    if (face < 0 || face >= n) {
      drop[i] = true;
      continue;
    }
    if (items[i].side == hole_side[face]) {
      continue;
    }
    float mid[3], partner[3], to_face[3], to_partner[3];
    mid_v3_v3v3(mid, items[i].a, items[i].b);
    bool found = false;
    zero_v3(partner);
    for (int j = 0; j < ne; j++) {
      if (items[j].src != items[i].partner_src || items[j].side != items[i].partner_side) {
        continue;
      }
      mid_v3_v3v3(partner, items[j].a, items[j].b);
      found = true;
      break;
    }
    if (!found) {
      drop[i] = true;
      continue;
    }
    sub_v3_v3v3(to_face, cent[face], mid);
    sub_v3_v3v3(to_partner, partner, mid);
    drop[i] = !(dot_v3v3(to_face, to_partner) < 0.0f);
    /* The side of a face that bounds the opening looks at the middle of the
     * faces. The end sides of a strip face its neighbors, but sideways to the
     * opening, and would add a short edge per neighbor to the loop. */
    if (hole_facing(items[i].a, items[i].b, cent[face], hole) < 0.25f) {
      drop[i] = true;
    }
  }
  bool seen[12] = {};
  FacingItem kept[32];
  int nk = 0;
  for (int i = 0; i < ne; i++) {
    if (drop[i] || nk >= 32) {
      continue;
    }
    kept[nk++] = items[i];
    seen[items[i].src] = true;
  }
  for (int face = 0; face < n; face++) {
    if (!seen[face]) {
      return;
    }
  }
  if (nk < n) {
    return;
  }
  for (int i = 0; i < nk; i++) {
    items[i] = kept[i];
  }
  ne = nk;
}

static bool chain_facing_loop(const PatchSrc *src,
                              const int n,
                              Vector<LoopEdge> &loop,
                              float &gap,
                              const char ** /*r_err*/)
{
  if (n < 3 || n > 12) {
    return false;
  }
  Vector<PatchCand> cands[12];
  const char *err = nullptr;
  for (int i = 0; i < n; i++) {
    if (!build_cands(src[i], cands[i], &err)) {
      return false;
    }
  }
  FacingItem items[32];
  int ne = 0;
  for (int i = 0; i < n; i++) {
    for (int j = i + 1; j < n; j++) {
      float best = 1.0e30f;
      int si = -1;
      int sj = -1;
      for (const PatchCand &ci : cands[i]) {
        if (ci.flip) {
          continue;
        }
        for (const PatchCand &cj : cands[j]) {
          if (cj.flip) {
            continue;
          }
          float mi[3], mj[3];
          mid_v3_v3v3(mi, ci.a, ci.b);
          mid_v3_v3v3(mj, cj.a, cj.b);
          const float g = len_v3v3(mi, mj);
          if (g < best) {
            best = g;
            si = ci.side;
            sj = cj.side;
          }
        }
      }
      const PatchCand *ei = cand_unflipped(cands[i], si);
      const PatchCand *ej = cand_unflipped(cands[j], sj);
      if (ei == nullptr || ej == nullptr) {
        continue;
      }
      const float reach = max_ff(len_v3v3(ei->a, ei->b), len_v3v3(ej->a, ej->b));
      /* Facing edges can sit about one edge-length apart. Endpoint distance
       * alone dropped the longer floor pair between the first and fourth face. */
      if (!(best < 1.15f * max_ff(reach, 1.0e-4f))) {
        continue;
      }
      auto add_item = [&](const int src_i,
                          const int side,
                          const PatchCand *edge,
                          const int partner_src,
                          const int partner_side,
                          const float gap_here) {
        for (int k = 0; k < ne; k++) {
          if (items[k].src == src_i && items[k].side == side) {
            if (gap_here < items[k].partner_gap) {
              items[k].partner_src = partner_src;
              items[k].partner_side = partner_side;
              items[k].partner_gap = gap_here;
            }
            return;
          }
        }
        if (ne >= 32) {
          return;
        }
        FacingItem &it = items[ne++];
        it.src = src_i;
        it.side = side;
        it.partner_src = partner_src;
        it.partner_side = partner_side;
        it.partner_gap = gap_here;
        it.len = len_v3v3(edge->a, edge->b);
        copy_v3_v3(it.a, edge->a);
        copy_v3_v3(it.b, edge->b);
      };
      add_item(i, si, ei, j, sj, best);
      add_item(j, sj, ej, i, si, best);
    }
  }
  /* The lip of each face, the side on the opening. It is kept even when no face
   * lies across it, as on a wide ring, where the closest pairs are only the sides
   * between neighbors. */
  int hole_side[12];
  float hole[3] = {0.0f, 0.0f, 0.0f};
  {
    float cent[12][3];
    float mean[3] = {0.0f, 0.0f, 0.0f};
    for (int i = 0; i < n; i++) {
      source_centroid(src[i], cent[i]);
      madd_v3_v3fl(mean, cent[i], 1.0f / float(n));
    }
    auto nearest_corner = [&](const float p[3], const int other) {
      float d = 1.0e30f;
      for (const PatchCand &c : cands[other]) {
        d = std::min(d, std::min(len_v3v3(p, c.a), len_v3v3(p, c.b)));
      }
      return d;
    };
    const PatchCand *picks[12] = {};
    const PatchCand *by_facing[12] = {};
    const PatchCand *by_corner[12] = {};
    int nhole = 0;
    for (int i = 0; i < n; i++) {
      hole_side[i] = -1;
      /* The neighbor: the closest pair this face is in. */
      const FacingItem *gap = nullptr;
      for (int k = 0; k < ne; k++) {
        if (items[k].src == i && (gap == nullptr || items[k].partner_gap < gap->partner_gap)) {
          gap = &items[k];
        }
      }
      /* The side that looks most directly at the middle of the faces. */
      const PatchCand *facing = nullptr;
      float facing_best = -1.0f;
      for (const PatchCand &c : cands[i]) {
        if (c.flip) {
          continue;
        }
        const float f = hole_facing(c.a, c.b, cent[i], mean);
        if (f > facing_best) {
          facing_best = f;
          facing = &c;
        }
      }
      /* The side through the inner corner next to the closest neighbor. */
      const PatchCand *corner_pick = nullptr;
      if (gap != nullptr && gap->partner_src >= 0) {
        const float da = nearest_corner(gap->a, gap->partner_src);
        const float db = nearest_corner(gap->b, gap->partner_src);
        const float *corner = (da <= db) ? gap->a : gap->b;
        const float eps = 1.0e-2f * max_ff(gap->len, 1.0e-3f);
        for (const PatchCand &c : cands[i]) {
          if (c.flip || c.side == gap->side) {
            continue;
          }
          if (len_v3v3(c.a, corner) <= eps || len_v3v3(c.b, corner) <= eps) {
            corner_pick = &c;
            break;
          }
        }
      }
      by_facing[i] = (facing_best >= 0.25f) ? facing : nullptr;
      by_corner[i] = (corner_pick != nullptr) ? corner_pick : by_facing[i];
    }
    /* Two guesses for the lips. Keep the one whose lips all look at their own
     * middle: on a closed ring the faces' middle is the opening's, on a partial
     * ring it is off to one side and the inner corners give the lips. */
    auto layout_score = [&](const PatchCand *const *layout, float r_center[3], float &r_sum) {
      zero_v3(r_center);
      int count = 0;
      for (int i = 0; i < n; i++) {
        if (layout[i] != nullptr) {
          float mid[3];
          mid_v3_v3v3(mid, layout[i]->a, layout[i]->b);
          add_v3_v3(r_center, mid);
          count++;
        }
      }
      if (count > 0) {
        mul_v3_fl(r_center, 1.0f / float(count));
      }
      int valid = 0;
      r_sum = 0.0f;
      for (int i = 0; i < n; i++) {
        if (layout[i] == nullptr) {
          continue;
        }
        const float f = hole_facing(layout[i]->a, layout[i]->b, cent[i], r_center);
        r_sum += f;
        valid += (f >= 0.25f) ? 1 : 0;
      }
      return valid;
    };
    float center_f[3], center_c[3], sum_f = 0.0f, sum_c = 0.0f;
    const int valid_f = layout_score(by_facing, center_f, sum_f);
    const int valid_c = layout_score(by_corner, center_c, sum_c);
    const bool use_corner = valid_c > valid_f || (valid_c == valid_f && sum_c > sum_f + 1.0e-3f);
    for (int i = 0; i < n; i++) {
      picks[i] = use_corner ? by_corner[i] : by_facing[i];
      nhole += (picks[i] != nullptr) ? 1 : 0;
    }
    copy_v3_v3(hole, (nhole == 0) ? mean : (use_corner ? center_c : center_f));
    for (int i = 0; i < n; i++) {
      const PatchCand *pick = picks[i];
      if (pick == nullptr) {
        continue;
      }
      hole_side[i] = pick->side;
      bool have = false;
      for (int k = 0; k < ne; k++) {
        have = have || (items[k].src == i && items[k].side == pick->side);
      }
      if (have || ne >= 32) {
        continue;
      }
      /* Partner: the nearest side of another face. */
      float mid[3];
      mid_v3_v3v3(mid, pick->a, pick->b);
      float gap_best = 1.0e30f;
      int pj = -1, ps = 0;
      for (int j = 0; j < n; j++) {
        if (j == i) {
          continue;
        }
        for (const PatchCand &c : cands[j]) {
          if (c.flip) {
            continue;
          }
          float mj[3];
          mid_v3_v3v3(mj, c.a, c.b);
          if (len_v3v3(mid, mj) < gap_best) {
            gap_best = len_v3v3(mid, mj);
            pj = j;
            ps = c.side;
          }
        }
      }
      FacingItem &it = items[ne++];
      it.src = i;
      it.side = pick->side;
      it.partner_src = pj;
      it.partner_side = ps;
      it.partner_gap = gap_best;
      it.len = len_v3v3(pick->a, pick->b);
      copy_v3_v3(it.a, pick->a);
      copy_v3_v3(it.b, pick->b);
    }
  }
  if (ne < n) {
    return false;
  }
  bool seen[12] = {};
  for (int i = 0; i < ne; i++) {
    if (items[i].src >= 0 && items[i].src < n) {
      seen[items[i].src] = true;
    }
  }
  for (int i = 0; i < n; i++) {
    if (!seen[i]) {
      return false;
    }
  }
  restrict_to_hole_edges(src, n, hole_side, hole, items, ne);

  int best_order[32];
  bool best_flip[32];
  float best_score = 1.0e30f;
  for (int start = 0; start < ne; start++) {
    for (int start_flip = 0; start_flip < 2; start_flip++) {
      bool taken[32] = {};
      int ord[32];
      bool fl[32];
      ord[0] = start;
      fl[0] = start_flip != 0;
      taken[start] = true;
      float end[3];
      float start_pt[3];
      if (fl[0]) {
        copy_v3_v3(start_pt, items[start].b);
        copy_v3_v3(end, items[start].a);
      }
      else {
        copy_v3_v3(start_pt, items[start].a);
        copy_v3_v3(end, items[start].b);
      }
      float score = 0.0f;
      bool ok = true;
      for (int k = 1; k < ne; k++) {
        float nearest = 1.0e30f;
        int pick = -1;
        bool pick_flip = false;
        for (int e = 0; e < ne; e++) {
          if (taken[e]) {
            continue;
          }
          const float d0 = len_v3v3(end, items[e].a);
          const float d1 = len_v3v3(end, items[e].b);
          if (d0 < nearest) {
            nearest = d0;
            pick = e;
            pick_flip = false;
          }
          if (d1 < nearest) {
            nearest = d1;
            pick = e;
            pick_flip = true;
          }
        }
        if (pick < 0) {
          ok = false;
          break;
        }
        taken[pick] = true;
        score += nearest;
        ord[k] = pick;
        fl[k] = pick_flip;
        copy_v3_v3(end, pick_flip ? items[pick].a : items[pick].b);
      }
      if (!ok) {
        continue;
      }
      score += len_v3v3(end, start_pt);
      if (score < best_score) {
        best_score = score;
        for (int k = 0; k < ne; k++) {
          best_order[k] = ord[k];
          best_flip[k] = fl[k];
        }
      }
    }
  }
  if (!(best_score < 1.0e20f)) {
    return false;
  }
  loop.clear();
  float acc = 0.0f;
  for (int k = 0; k < ne; k++) {
    const FacingItem &it = items[best_order[k]];
    LoopEdge edge;
    edge.src = it.src;
    edge.side = it.side;
    edge.flip = best_flip[k];
    edge.generated = false;
    edge.partner_src = it.partner_src;
    edge.partner_side = it.partner_side;
    edge.length = boundary_length(src[it.src], it.side, edge.flip);
    edge.start = acc;
    acc += edge.length;
    loop.append(edge);
  }
  gap = best_score;
  return loop.size() >= 3;
}

static bool chain_sources(const PatchSrc src[4], PatchChoice out[4], float &gap, const char **r_err)
{
  Vector<PatchCand> cands[4];
  for (int i = 0; i < 4; i++) {
    if (!build_cands(src[i], cands[i], r_err)) {
      return false;
    }
  }
  int perm[4] = {0, 1, 2, 3};
  float best = 1.0e30f;
  bool found = false;
  PatchChoice best_choice[4];
  do {
    const Vector<PatchCand> *cs[4] = {&cands[perm[0]], &cands[perm[1]], &cands[perm[2]], &cands[perm[3]]};
    for (const PatchCand &c0 : *cs[0]) {
      for (const PatchCand &c1 : *cs[1]) {
        for (const PatchCand &c2 : *cs[2]) {
          for (const PatchCand &c3 : *cs[3]) {
            const float score = len_v3v3(c0.b, c1.a) + len_v3v3(c1.b, c2.a) + len_v3v3(c2.b, c3.a) +
                                len_v3v3(c3.b, c0.a);
            if (score < best) {
              best = score;
              best_choice[0] = {perm[0], c0.side, c0.flip};
              best_choice[1] = {perm[1], c1.side, c1.flip};
              best_choice[2] = {perm[2], c2.side, c2.flip};
              best_choice[3] = {perm[3], c3.side, c3.flip};
              found = true;
            }
          }
        }
      }
    }
  } while (std::next_permutation(perm, perm + 4));
  if (!found || !(best < 1.0e20f)) {
    *r_err = "Could not form a four-sided loop from the boundaries";
    return false;
  }
  for (int i = 0; i < 4; i++) {
    out[i] = best_choice[i];
  }
  gap = best;
  return true;
}

static void normalize_knots(float *knots, const int count, const int degree)
{
  if (knots == nullptr || count <= degree || degree < 1) {
    return;
  }
  const float t0 = knots[degree];
  const float t1 = knots[count - degree - 1];
  const float span = t1 - t0;
  if (!(span > 1.0e-8f)) {
    return;
  }
  for (int i = 0; i < count; i++) {
    knots[i] = (knots[i] - t0) / span;
  }
}

static float greville01(const float *knots, const int index, const int degree)
{
  float s = 0.0f;
  for (int k = 1; k <= degree; k++) {
    s += knots[index + k];
  }
  s /= float(max_ii(degree, 1));
  return clamp_f(s, 0.0f, 1.0f);
}

struct PatchEdge {
  int src = 0;
  int side = 0;
  bool flip = false;
  bool param_reverse = false;
  int continuity = 0;
  bool cross_u = false;
  bool at_end = false;
  int na = 0;
  Vector<float> pos;
  Vector<float> d1;
  Vector<float> d2;
  /** Continuity of the loop edge that owns each along-edge sample. Free arcs are 0. */
  Vector<int> sample_cont;
  Vector<int> sample_src;
  Vector<int> sample_side;
  Vector<int> sample_partner_src;
  Vector<int> sample_partner_side;
  /** 0–1 position along the constraint edge that owns the sample. */
  Vector<float> sample_t;
};

static float edge_raw_t(const PatchEdge &edge, const float t)
{
  return (edge.flip != edge.param_reverse) ? (1.0f - t) : t;
}

static bool sample_edge_points(const PatchSrc src[4],
                               PatchEdge &edge,
                               const Nurb *patch,
                               const char **r_err)
{
  const bool along_u = !edge.cross_u;
  const int degree = (along_u ? patch->orderu : patch->orderv) - 1;
  const float *knots = along_u ? patch->knotsu : patch->knotsv;
  edge.na = along_u ? patch->pntsu : patch->pntsv;
  if (edge.na < 2 || knots == nullptr || degree < 1) {
    *r_err = "The patch has no along-edge knots";
    return false;
  }
  edge.pos.resize(int64_t(edge.na) * 3);
  edge.d1.resize(int64_t(edge.na) * 3);
  edge.d2.resize(int64_t(edge.na) * 3);
  for (int j = 0; j < edge.na; j++) {
    const float t = greville01(knots, j, degree);
    float p[3], d1[3], d2[3];
    if (!sample_raw(src[edge.src], edge.side, edge_raw_t(edge, t), p, d1, d2)) {
      *r_err = "Could not evaluate a boundary";
      return false;
    }
    copy_v3_v3(&edge.pos[int64_t(j) * 3], p);
    copy_v3_v3(&edge.d1[int64_t(j) * 3], d1);
    copy_v3_v3(&edge.d2[int64_t(j) * 3], d2);
  }
  return true;
}

static float polyline_len(const float *xyz, const int n)
{
  float len = 0.0f;
  for (int i = 1; i < n; i++) {
    len += len_v3v3(xyz + int64_t(i - 1) * 3, xyz + int64_t(i) * 3);
  }
  return len;
}

static void orient_derivatives(PatchEdge edges[4])
{
  float mid[4][3];
  float centroid[3];
  zero_v3(centroid);
  for (int e = 0; e < 4; e++) {
    const int j = edges[e].na / 2;
    copy_v3_v3(mid[e], &edges[e].pos[int64_t(j) * 3]);
    add_v3_v3(centroid, mid[e]);
  }
  mul_v3_fl(centroid, 0.25f);
  for (int e = 0; e < 4; e++) {
    if (edges[e].continuity < 1) {
      continue;
    }
    const int j = edges[e].na / 2;
    const float *d1 = &edges[e].d1[int64_t(j) * 3];
    float inward[3];
    sub_v3_v3v3(inward, centroid, mid[e]);
    if (dot_v3v3(d1, inward) < 0.0f) {
      for (int k = 0; k < edges[e].na; k++) {
        negate_v3(&edges[e].d1[int64_t(k) * 3]);
      }
    }
  }
}

static void scale_derivatives(PatchEdge &edge, const float speed)
{
  if (edge.continuity < 1) {
    return;
  }
  for (int j = 0; j < edge.na; j++) {
    float *d1 = &edge.d1[int64_t(j) * 3];
    float *d2 = &edge.d2[int64_t(j) * 3];
    const float td = len_v3(d1);
    const float lambda = (td > 1.0e-8f) ? (speed / td) : 0.0f;
    mul_v3_fl(d1, lambda);
    mul_v3_fl(d2, lambda * lambda);
  }
}

/**
 * Write the rows of \a edge into the net. Near a corner the rows of two edges reach the same
 * control points: the lower row wins (the position of a boundary over the tangent row of the
 * edge beside it, a tangent row over a curvature row), and only rows of one level are averaged,
 * as at the twist point next to a corner. \a level holds the row that set each point.
 */
static void claim_rows(const PatchEdge &edge,
                       const float *rows,
                       const int pntsu,
                       const int pntsv,
                       Vector<double> &acc,
                       Vector<int> &hits,
                       Vector<int> &level)
{
  const int na = edge.na;
  for (int k = 0; k <= edge.continuity; k++) {
    for (int along = 0; along < na; along++) {
      int i = 0;
      int j = 0;
      if (edge.cross_u) {
        i = edge.at_end ? (pntsu - 1 - k) : k;
        j = along;
      }
      else {
        i = along;
        j = edge.at_end ? (pntsv - 1 - k) : k;
      }
      if (i < 0 || j < 0 || i >= pntsu || j >= pntsv) {
        continue;
      }
      const int slot = j * pntsu + i;
      if (k > level[slot]) {
        continue;
      }
      if (k < level[slot]) {
        level[slot] = k;
        acc[int64_t(slot) * 3 + 0] = 0.0;
        acc[int64_t(slot) * 3 + 1] = 0.0;
        acc[int64_t(slot) * 3 + 2] = 0.0;
        hits[slot] = 0;
      }
      const float *p = rows + (int64_t(k) * na + along) * 3;
      acc[int64_t(slot) * 3 + 0] += p[0];
      acc[int64_t(slot) * 3 + 1] += p[1];
      acc[int64_t(slot) * 3 + 2] += p[2];
      hits[slot]++;
    }
  }
}

static void hit_point(Vector<double> &acc, Vector<int> &hits, const int slot, const float p[3])
{
  acc[int64_t(slot) * 3 + 0] += p[0];
  acc[int64_t(slot) * 3 + 1] += p[1];
  acc[int64_t(slot) * 3 + 2] += p[2];
  hits[slot]++;
}

/** Knot spans used by the same row formula as a two-edge blend. */
static bool cross_row_spans(const Nurb *nu,
                            const bool cross_u,
                            const bool at_end,
                            float &s1,
                            float &den_a,
                            float &den_b,
                            int &degree)
{
  const int order = cross_u ? nu->orderu : nu->orderv;
  const float *knots = cross_u ? nu->knotsu : nu->knotsv;
  const int kn = cross_u ? KNOTSU(nu) : KNOTSV(nu);
  degree = order - 1;
  if (nu == nullptr || knots == nullptr || degree < 1 || kn < degree + 2) {
    return false;
  }
  Vector<float> reversed;
  const float *Uk = knots;
  if (at_end) {
    reversed.resize(kn);
    const float last = knots[kn - 1];
    for (int i = 0; i < kn; i++) {
      reversed[i] = last - knots[kn - 1 - i];
    }
    Uk = reversed.data();
  }
  const float denom1 = Uk[degree + 1] - Uk[1];
  if (!(denom1 > 1.0e-8f)) {
    return false;
  }
  s1 = denom1 / float(degree);
  den_a = 0.0f;
  den_b = 0.0f;
  if (degree >= 2 && kn > degree + 2) {
    den_a = Uk[degree + 1] - Uk[2];
    den_b = Uk[degree + 2] - Uk[2];
  }
  return true;
}

/**
 * Each constraint sample writes its own tangent row, scaled by the gap to the
 * edge it faces. Free-arc samples stay on the boundary, so a G2 edge is not
 * averaged with a zero-curvature arc on the same parameter side.
 */
static void stamp_facing_rows(const Nurb *nu,
                              const PatchEdge edges[4],
                              const int pu,
                              const int pv,
                              const float tangent_scale,
                              Vector<double> &acc,
                              Vector<int> &hits)
{
  const float scale = max_ff(tangent_scale, 0.01f);
  for (int e = 0; e < 4; e++) {
    const PatchEdge &edge = edges[e];
    if (edge.sample_cont.size() < edge.na || edge.sample_partner_src.size() < edge.na) {
      continue;
    }
    float s1 = 0.0f;
    float den_a = 0.0f;
    float den_b = 0.0f;
    int degree = 1;
    const bool spans = cross_row_spans(nu, edge.cross_u, edge.at_end, s1, den_a, den_b, degree);
    for (int along = 0; along < edge.na; along++) {
      const float *p = &edge.pos[int64_t(along) * 3];
      const int cont = edge.sample_cont[along];
      auto write_k = [&](const int k, const float q[3]) {
        int i = 0;
        int j = 0;
        if (edge.cross_u) {
          i = edge.at_end ? (pu - 1 - k) : k;
          j = along;
        }
        else {
          i = along;
          j = edge.at_end ? (pv - 1 - k) : k;
        }
        if (i < 0 || j < 0 || i >= pu || j >= pv) {
          return;
        }
        hit_point(acc, hits, j * pu + i, q);
      };
      write_k(0, p);
      if (cont < 1 || !spans) {
        continue;
      }
      const int partner_src = edge.sample_partner_src[along];
      const int partner_side = edge.sample_partner_side[along];
      const int self_src = edge.sample_src.size() > along ? edge.sample_src[along] : -1;
      const int self_side = edge.sample_side.size() > along ? edge.sample_side[along] : 0;
      const float my_t = edge.sample_t.size() > along ? edge.sample_t[along] : 0.5f;
      float best = 1.0e30f;
      float aim[3] = {0.0f, 0.0f, 0.0f};
      if (partner_src >= 0 && self_src >= 0) {
        float self0[3], self1[3], part0[3], part1[3];
        float self0_dt = 1.0e30f, self1_dt = 1.0e30f, part0_dt = 1.0e30f, part1_dt = 1.0e30f;
        zero_v3(self0);
        zero_v3(self1);
        zero_v3(part0);
        zero_v3(part1);
        for (int oe = 0; oe < 4; oe++) {
          const PatchEdge &other = edges[oe];
          if (other.sample_t.size() < other.na) {
            continue;
          }
          for (int k = 0; k < other.na; k++) {
            const float *q = &other.pos[int64_t(k) * 3];
            const float t = other.sample_t[k];
            if (other.sample_src[k] == self_src && other.sample_side[k] == self_side) {
              if (t < self0_dt) {
                self0_dt = t;
                copy_v3_v3(self0, q);
              }
              if ((1.0f - t) < self1_dt) {
                self1_dt = 1.0f - t;
                copy_v3_v3(self1, q);
              }
            }
            if (other.sample_src[k] == partner_src && other.sample_side[k] == partner_side) {
              if (t < part0_dt) {
                part0_dt = t;
                copy_v3_v3(part0, q);
              }
              if ((1.0f - t) < part1_dt) {
                part1_dt = 1.0f - t;
                copy_v3_v3(part1, q);
              }
            }
          }
        }
        const bool reversed = (len_v3v3(self0, part1) + len_v3v3(self1, part0)) <
                              (len_v3v3(self0, part0) + len_v3v3(self1, part1));
        float q[3];
        if (reversed) {
          interp_v3_v3v3(q, part1, part0, my_t);
        }
        else {
          interp_v3_v3v3(q, part0, part1, my_t);
        }
        sub_v3_v3v3(aim, q, p);
        best = len_v3(aim);
        const float end_gap = 0.5f * (reversed ? (len_v3v3(self0, part1) + len_v3v3(self1, part0)) :
                                                 (len_v3v3(self0, part0) + len_v3v3(self1, part1)));
        if (best > max_ff(end_gap, 1.0e-3f) * 1.75f && best > 1.0e-4f) {
          mul_v3_fl(aim, max_ff(end_gap, 1.0e-3f) / best);
          best = max_ff(end_gap, 1.0e-3f);
        }
      }
      float D1[3];
      copy_v3_v3(D1, &edge.d1[int64_t(along) * 3]);
      const float dlen = len_v3(D1);
      if (best < 1.0e20f) {
        const float gap_len = best * scale;
        if (dlen > 1.0e-8f) {
          mul_v3_fl(D1, gap_len / dlen);
          if (dot_v3v3(D1, aim) < 0.0f) {
            negate_v3(D1);
          }
        }
        else {
          copy_v3_v3(D1, aim);
          mul_v3_fl(D1, scale);
        }
      }
      else if (!(dlen > 1.0e-8f)) {
        continue;
      }
      float row[3];
      madd_v3_v3v3fl(row, p, D1, s1);
      write_k(1, row);
      if (cont < 2 || degree < 2 || !(den_a > 1.0e-8f) || !(den_b > 1.0e-8f)) {
        continue;
      }
      float D2[3];
      copy_v3_v3(D2, &edge.d2[int64_t(along) * 3]);
      if (best < 1.0e20f && dlen > 1.0e-8f) {
        const float width = dlen / scale;
        const float rel = best / max_ff(width, 1.0e-6f);
        mul_v3_fl(D2, rel * rel);
      }
      float P11[3];
      madd_v3_v3v3fl(P11, D1, D2, den_a / float(degree - 1));
      madd_v3_v3v3fl(row, row, P11, den_b / float(degree));
      write_k(2, row);
    }
  }
}

static void coons_fill(Nurb *nu, const Vector<int> &hits)
{
  const int nu_u = nu->pntsu;
  const int nu_v = nu->pntsv;
  for (int j = 0; j < nu_v; j++) {
    for (int i = 0; i < nu_u; i++) {
      if (hits[j * nu_u + i] > 0) {
        continue;
      }
      const float u = float(i) / float(nu_u - 1);
      const float v = float(j) / float(nu_v - 1);
      const float *west = nu->bp[j * nu_u].vec;
      const float *east = nu->bp[j * nu_u + (nu_u - 1)].vec;
      const float *south = nu->bp[i].vec;
      const float *north = nu->bp[(nu_v - 1) * nu_u + i].vec;
      const float *sw = nu->bp[0].vec;
      const float *se = nu->bp[nu_u - 1].vec;
      const float *nw = nu->bp[(nu_v - 1) * nu_u].vec;
      const float *ne = nu->bp[(nu_v - 1) * nu_u + (nu_u - 1)].vec;
      float p[3];
      zero_v3(p);
      madd_v3_v3fl(p, west, 1.0f - u);
      madd_v3_v3fl(p, east, u);
      madd_v3_v3fl(p, south, 1.0f - v);
      madd_v3_v3fl(p, north, v);
      madd_v3_v3fl(p, sw, -(1.0f - u) * (1.0f - v));
      madd_v3_v3fl(p, se, -u * (1.0f - v));
      madd_v3_v3fl(p, nw, -(1.0f - u) * v);
      madd_v3_v3fl(p, ne, -u * v);
      copy_v3_v3(nu->bp[j * nu_u + i].vec, p);
      nu->bp[j * nu_u + i].vec[3] = 1.0f;
    }
  }
}

/* Gauss-Legendre, 8 points on [-1, 1]. Exact through degree 15, which covers
 * a product of second derivatives up to degree 8. */
static const double gauss_xi[8] = {
    -0.96028985649753623168,
    -0.79666647741362673959,
    -0.52553240991632898582,
    -0.18343464249564980493,
    0.18343464249564980493,
    0.52553240991632898582,
    0.79666647741362673959,
    0.96028985649753623168,
};

static const double gauss_w[8] = {
    0.10122853629037625915,
    0.22238103445337447054,
    0.31370664587788728733,
    0.36268378337836198297,
    0.36268378337836198297,
    0.31370664587788728733,
    0.22238103445337447054,
    0.10122853629037625915,
};

static bool integrate_gram(const float *knots, const int npts, const int order, double *G0, double *G1, double *G2)
{
  if (knots == nullptr || G0 == nullptr || npts < 2 || order < 2 || order > npts ||
      order >= NURBS_MAX_ORDER)
  {
    return false;
  }
  const int n2 = npts * npts;
  for (int i = 0; i < n2; i++) {
    G0[i] = 0.0;
    G1[i] = 0.0;
    G2[i] = 0.0;
  }
  const int degree = order - 1;
  const int knot_count = npts + order;
  bool any = false;
  for (int span = degree; span < npts; span++) {
    const double a = knots[span];
    const double b = knots[span + 1];
    if (!(b > a + 1.0e-12)) {
      continue;
    }
    const double mid = 0.5 * (a + b);
    const double half = 0.5 * (b - a);
    for (int g = 0; g < 8; g++) {
      const float u = float(mid + half * gauss_xi[g]);
      const double w = gauss_w[g] * half;
      float ders[3][NURBS_MAX_ORDER];
      memset(ders, 0, sizeof(ders));
      const int i = BKE_bspline_nz_basis_range(u, const_cast<float *>(knots), npts, order);
      BKE_bspline_basis_eval(u, i, const_cast<float *>(knots), knot_count, order, 2, ders);
      for (int ja = 0; ja <= degree; ja++) {
        for (int jb = 0; jb <= degree; jb++) {
          const int ia = i - degree + ja;
          const int ib = i - degree + jb;
          if (ia < 0 || ib < 0 || ia >= npts || ib >= npts) {
            continue;
          }
          const int slot = ia * npts + ib;
          G0[slot] += double(ders[0][ja]) * double(ders[0][jb]) * w;
          G1[slot] += double(ders[1][ja]) * double(ders[1][jb]) * w;
          G2[slot] += double(ders[2][ja]) * double(ders[2][jb]) * w;
        }
      }
      any = true;
    }
  }
  return any;
}

double energy_coeff(const double *Gu0,
                           const double *Gu1,
                           const double *Gu2,
                           const double *Gv0,
                           const double *Gv1,
                           const double *Gv2,
                           const int nu,
                           const int nv,
                           const int i,
                           const int j,
                           const int k,
                           const int l)
{
  return Gu2[i * nu + k] * Gv0[j * nv + l] + 2.0 * Gu1[i * nu + k] * Gv1[j * nv + l] +
         Gu0[i * nu + k] * Gv2[j * nv + l];
}

static bool cholesky_factor(const double *A, const int n, double *L)
{
  for (int i = 0; i < n * n; i++) {
    L[i] = 0.0;
  }
  double scale = 0.0;
  for (int i = 0; i < n; i++) {
    scale = std::max(scale, A[i * n + i]);
  }
  const double floor = 1.0e-14 * std::max(scale, 1.0);
  for (int i = 0; i < n; i++) {
    for (int j = 0; j <= i; j++) {
      double sum = A[i * n + j];
      for (int k = 0; k < j; k++) {
        sum -= L[i * n + k] * L[j * n + k];
      }
      if (i == j) {
        if (!(sum > floor)) {
          return false;
        }
        L[i * n + i] = std::sqrt(sum);
      }
      else {
        const double diag = L[j * n + j];
        if (!(std::fabs(diag) > floor)) {
          return false;
        }
        L[i * n + j] = sum / diag;
      }
    }
  }
  return true;
}

static void cholesky_solve(const double *L, const int n, const double *b, double *x)
{
  Vector<double> y(n, 0.0);
  for (int i = 0; i < n; i++) {
    double sum = b[i];
    for (int k = 0; k < i; k++) {
      sum -= L[i * n + k] * y[k];
    }
    y[i] = sum / L[i * n + i];
  }
  for (int i = n - 1; i >= 0; i--) {
    double sum = y[i];
    for (int k = i + 1; k < n; k++) {
      sum -= L[k * n + i] * x[k];
    }
    x[i] = sum / L[i * n + i];
  }
}

static bool solve_interior(const double *Gu0,
                           const double *Gu1,
                           const double *Gu2,
                           const double *Gv0,
                           const double *Gv1,
                           const double *Gv2,
                           Nurb *nu,
                           const Vector<int> &hits)
{
  const int nu_u = nu->pntsu;
  const int nu_v = nu->pntsv;
  Vector<int> fi;
  Vector<int> fj;
  for (int j = 0; j < nu_v; j++) {
    for (int i = 0; i < nu_u; i++) {
      if (hits[j * nu_u + i] == 0) {
        fi.append(i);
        fj.append(j);
      }
    }
  }
  const int nfree = int(fi.size());
  if (nfree == 0) {
    return true;
  }
  Vector<double> Aff(int64_t(nfree) * nfree, 0.0);
  for (int a = 0; a < nfree; a++) {
    for (int b = 0; b < nfree; b++) {
      Aff[int64_t(a) * nfree + b] = energy_coeff(
          Gu0, Gu1, Gu2, Gv0, Gv1, Gv2, nu_u, nu_v, fi[a], fj[a], fi[b], fj[b]);
    }
  }
  Vector<double> L(int64_t(nfree) * nfree, 0.0);
  bool factored = cholesky_factor(Aff.data(), nfree, L.data());
  if (!factored) {
    double scale = 0.0;
    for (int a = 0; a < nfree; a++) {
      scale = std::max(scale, Aff[int64_t(a) * nfree + a]);
    }
    const double ridge = 1.0e-8 * std::max(scale, 1.0);
    for (int a = 0; a < nfree; a++) {
      Aff[int64_t(a) * nfree + a] += ridge;
    }
    factored = cholesky_factor(Aff.data(), nfree, L.data());
  }
  if (!factored) {
    return false;
  }
  for (int comp = 0; comp < 3; comp++) {
    Vector<double> rhs(nfree, 0.0);
    for (int a = 0; a < nfree; a++) {
      double sum = 0.0;
      for (int j = 0; j < nu_v; j++) {
        for (int i = 0; i < nu_u; i++) {
          if (hits[j * nu_u + i] == 0) {
            continue;
          }
          const double c = energy_coeff(Gu0, Gu1, Gu2, Gv0, Gv1, Gv2, nu_u, nu_v, fi[a], fj[a], i, j);
          sum += c * double(nu->bp[j * nu_u + i].vec[comp]);
        }
      }
      rhs[a] = -sum;
    }
    Vector<double> x(nfree, 0.0);
    cholesky_solve(L.data(), nfree, rhs.data(), x.data());
    for (int a = 0; a < nfree; a++) {
      if (!std::isfinite(x[a])) {
        return false;
      }
      nu->bp[fj[a] * nu_u + fi[a]].vec[comp] = float(x[a]);
    }
  }
  return true;
}

static void copy_points(const Nurb *nu, Vector<float> &xyz)
{
  const int n = nu->pntsu * nu->pntsv;
  xyz.resize(int64_t(n) * 3);
  for (int i = 0; i < n; i++) {
    copy_v3_v3(&xyz[int64_t(i) * 3], nu->bp[i].vec);
  }
}

static void write_points(Nurb *nu, const Vector<float> &xyz)
{
  const int n = nu->pntsu * nu->pntsv;
  for (int i = 0; i < n; i++) {
    copy_v3_v3(nu->bp[i].vec, &xyz[int64_t(i) * 3]);
    nu->bp[i].vec[3] = 1.0f;
  }
}

static float sample_kappa(const Nurb *nu, const float u, const float v, const bool along_u)
{
  float p[3], du[3], dv[3], duu[3], duv[3], dvv[3];
  BKE_nurb_eval_surface(nu, u, v, p, du, dv, duu, duv, dvv);
  float n[3];
  cross_v3_v3v3(n, du, dv);
  if (normalize_v3(n) < 1.0e-8f) {
    return 0.0f;
  }
  const float *d1 = along_u ? du : dv;
  const float *d2 = along_u ? duu : dvv;
  const float den = dot_v3v3(d1, d1);
  if (!(den > 1.0e-10f)) {
    return 0.0f;
  }
  const float kappa = dot_v3v3(d2, n) / den;
  return std::isfinite(kappa) ? kappa : 0.0f;
}

/* Variation of normal curvature, plus a penalty that keeps G2-row curvature near the
 * thin-plate value. The G2 rows themselves are free in this pass. */
static double curvature_energy(const Nurb *nu, const Vector<float> &target_k, const Vector<float> &target_uv)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  constexpr int N = 5;
  float ku[N][N];
  float kv[N][N];
  for (int j = 0; j < N; j++) {
    for (int i = 0; i < N; i++) {
      const float u = umin + (umax - umin) * (float(i) + 0.5f) / float(N);
      const float v = vmin + (vmax - vmin) * (float(j) + 0.5f) / float(N);
      ku[j][i] = sample_kappa(nu, u, v, true);
      kv[j][i] = sample_kappa(nu, u, v, false);
    }
  }
  double energy = 0.0;
  for (int j = 0; j < N; j++) {
    for (int i = 1; i < N; i++) {
      const double d = double(ku[j][i] - ku[j][i - 1]);
      energy += d * d;
    }
  }
  for (int i = 0; i < N; i++) {
    for (int j = 1; j < N; j++) {
      const double d = double(kv[j][i] - kv[j - 1][i]);
      energy += d * d;
    }
  }
  const int nt = int(target_k.size());
  for (int s = 0; s < nt; s++) {
    const float u = target_uv[int64_t(s) * 2];
    const float v = target_uv[int64_t(s) * 2 + 1];
    const double d = double(sample_kappa(nu, u, v, true) - target_k[s]);
    energy += 8.0 * d * d;
  }
  return energy;
}

static void unlock_g2_rows(const PatchEdge edges[4], const int pu, const int pv, Vector<int> &hits)
{
  for (int e = 0; e < 4; e++) {
    if (edges[e].continuity < 2) {
      continue;
    }
    const int na = edges[e].cross_u ? pv : pu;
    for (int along = 0; along < na; along++) {
      int i = 0;
      int j = 0;
      if (edges[e].cross_u) {
        i = edges[e].at_end ? (pu - 1 - 2) : 2;
        j = along;
      }
      else {
        i = along;
        j = edges[e].at_end ? (pv - 1 - 2) : 2;
      }
      if (i >= 0 && j >= 0 && i < pu && j < pv) {
        hits[j * pu + i] = 0;
      }
    }
  }
}

static void refine_curvature(Nurb *nu, Vector<int> hits, const PatchEdge edges[4])
{
  const int pu = nu->pntsu;
  const int pv = nu->pntsv;
  unlock_g2_rows(edges, pu, pv, hits);
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(nu, &umin, &umax, &vmin, &vmax);
  Vector<float> target_k;
  Vector<float> target_uv;
  const float edge_u[4] = {0.5f, umax, 0.5f, umin};
  const float edge_v[4] = {vmin, 0.5f, vmax, 0.5f};
  for (int e = 0; e < 4; e++) {
    if (edges[e].continuity < 2) {
      continue;
    }
    for (int s = 0; s < 4; s++) {
      const float t = (float(s) + 0.5f) / 4.0f;
      float u = edge_u[e];
      float v = edge_v[e];
      if (e == 0 || e == 2) {
        u = umin + (umax - umin) * t;
      }
      else {
        v = vmin + (vmax - vmin) * t;
      }
      target_k.append(sample_kappa(nu, u, v, true));
      target_uv.append(u);
      target_uv.append(v);
    }
  }
  Vector<int> slots;
  for (int slot = 0; slot < pu * pv; slot++) {
    if (hits[slot] == 0) {
      slots.append(slot);
    }
  }
  if (slots.is_empty()) {
    return;
  }
  for (int iter = 0; iter < 3; iter++) {
    const double e0 = curvature_energy(nu, target_k, target_uv);
    Vector<float> delta(int64_t(slots.size()) * 3, 0.0f);
    const float eps = 1.0e-3f;
    for (int a = 0; a < int(slots.size()); a++) {
      BPoint *bp = &nu->bp[slots[a]];
      for (int comp = 0; comp < 3; comp++) {
        const float saved = bp->vec[comp];
        bp->vec[comp] = saved + eps;
        const double ep = curvature_energy(nu, target_k, target_uv);
        bp->vec[comp] = saved - eps;
        const double em = curvature_energy(nu, target_k, target_uv);
        bp->vec[comp] = saved;
        const double g = (ep - em) / (2.0 * double(eps));
        const double h = (ep - 2.0 * e0 + em) / (double(eps) * double(eps));
        const double denom = (h > 1.0e-6) ? h : 1.0e-6;
        delta[int64_t(a) * 3 + comp] = clamp_f(float(-g / denom), -0.02f, 0.02f);
      }
    }
    for (int a = 0; a < int(slots.size()); a++) {
      for (int comp = 0; comp < 3; comp++) {
        nu->bp[slots[a]].vec[comp] += delta[int64_t(a) * 3 + comp];
      }
    }
    if (curvature_energy(nu, target_k, target_uv) > e0) {
      for (int a = 0; a < int(slots.size()); a++) {
        for (int comp = 0; comp < 3; comp++) {
          nu->bp[slots[a]].vec[comp] -= delta[int64_t(a) * 3 + comp];
        }
      }
      break;
    }
  }
}

/* Same reflection coordinate as the zebra overlay: view from +Z, stripe on R.y. */
static float zebra_variation(const Nurb *nu)
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  if (!(umax > umin) || !(vmax > vmin)) {
    return -1.0f;
  }
  constexpr int N = 12;
  float stripe[N][N];
  int ok = 0;
  const float eps_u = (umax - umin) * 1.0e-3f;
  const float eps_v = (vmax - vmin) * 1.0e-3f;
  for (int j = 0; j < N; j++) {
    for (int i = 0; i < N; i++) {
      const float u = clamp_f(umin + (umax - umin) * (float(i) + 0.5f) / float(N), umin + eps_u, umax - eps_u);
      const float v = clamp_f(vmin + (vmax - vmin) * (float(j) + 0.5f) / float(N), vmin + eps_v, vmax - eps_v);
      float p[3], du[3], dv[3], duu[3], duv[3], dvv[3];
      BKE_nurb_eval_surface(nu, u, v, p, du, dv, duu, duv, dvv);
      float n[3];
      cross_v3_v3v3(n, du, dv);
      const float nlen = normalize_v3(n);
      if (!(nlen > 1.0e-8f) || !std::isfinite(p[0])) {
        stripe[j][i] = 0.0f;
        continue;
      }
      if (n[2] < 0.0f) {
        negate_v3(n);
      }
      const float toward[3] = {0.0f, 0.0f, 1.0f};
      const float nd = dot_v3v3(toward, n);
      float R[3];
      copy_v3_v3(R, toward);
      madd_v3_v3fl(R, n, -2.0f * nd);
      stripe[j][i] = R[1];
      ok++;
    }
  }
  if (ok < (N * N) / 2) {
    return -1.0f;
  }
  float tv = 0.0f;
  for (int j = 0; j < N; j++) {
    for (int i = 1; i < N; i++) {
      tv += fabsf(stripe[j][i] - stripe[j][i - 1]);
    }
  }
  for (int i = 0; i < N; i++) {
    for (int j = 1; j < N; j++) {
      tv += fabsf(stripe[j][i] - stripe[j - 1][i]);
    }
  }
  return tv;
}

static float boundary_length(const PatchSrc &src, const int side, const bool flip)
{
  float len = 0.0f;
  float prev[3];
  zero_v3(prev);
  for (int i = 0; i < 5; i++) {
    float p[3], d1[3], d2[3];
    const float t = float(i) / 4.0f;
    const float raw = flip ? (1.0f - t) : t;
    if (!sample_raw(src, side, raw, p, d1, d2)) {
      return 1.0e-3f;
    }
    if (i > 0) {
      len += len_v3v3(prev, p);
    }
    copy_v3_v3(prev, p);
  }
  return max_ff(len, 1.0e-6f);
}

static bool loop_in_source_order(const PatchSrc *src, const int n, Vector<LoopEdge> &loop, const char **r_err)
{
  loop.clear();
  float prev[3];
  bool have_prev = false;
  for (int i = 0; i < n; i++) {
    float a[3], b[3], d1[3], d2[3];
    if (!sample_raw(src[i], 0, 0.0f, a, d1, d2) || !sample_raw(src[i], 0, 1.0f, b, d1, d2)) {
      *r_err = "Could not evaluate a boundary curve";
      return false;
    }
    LoopEdge edge;
    edge.src = i;
    edge.side = 0;
    edge.generated = false;
    edge.flip = have_prev && len_v3v3(prev, b) + 1.0e-4f < len_v3v3(prev, a);
    edge.length = boundary_length(src[i], 0, edge.flip);
    loop.append(edge);
    copy_v3_v3(prev, edge.flip ? a : b);
    have_prev = true;
  }
  return !loop.is_empty();
}

static bool chain_loop(const PatchSrc *src, const int n, Vector<LoopEdge> &loop, float &gap, const char **r_err)
{
  Vector<PatchCand> cands[16];
  for (int i = 0; i < n; i++) {
    if (!build_cands(src[i], cands[i], r_err)) {
      return false;
    }
  }
  float best = 1.0e30f;
  Vector<LoopEdge> best_loop;
  for (int start = 0; start < n; start++) {
    for (const PatchCand &first : cands[start]) {
      bool used[16] = {};
      used[start] = true;
      Vector<LoopEdge> cur;
      LoopEdge head;
      head.src = start;
      head.side = first.side;
      head.flip = first.flip;
      head.length = boundary_length(src[start], first.side, first.flip);
      cur.append(head);
      float endp[3];
      copy_v3_v3(endp, first.b);
      float score = 0.0f;
      bool ok = true;
      for (int k = 1; k < n; k++) {
        float nearest = 1.0e30f;
        int pick = -1;
        int pick_c = -1;
        for (int s = 0; s < n; s++) {
          if (used[s]) {
            continue;
          }
          for (int c = 0; c < int(cands[s].size()); c++) {
            const float d = len_v3v3(endp, cands[s][c].a);
            if (d < nearest) {
              nearest = d;
              pick = s;
              pick_c = c;
            }
          }
        }
        if (pick < 0) {
          ok = false;
          break;
        }
        used[pick] = true;
        score += nearest;
        const PatchCand &cand = cands[pick][pick_c];
        LoopEdge edge;
        edge.src = pick;
        edge.side = cand.side;
        edge.flip = cand.flip;
        edge.length = boundary_length(src[pick], cand.side, cand.flip);
        cur.append(edge);
        copy_v3_v3(endp, cand.b);
      }
      score += len_v3v3(endp, first.a);
      if (ok && score < best) {
        best = score;
        best_loop = cur;
      }
    }
  }
  if (best_loop.size() != n) {
    *r_err = "Could not form a loop from the boundaries";
    return false;
  }
  float acc = 0.0f;
  for (LoopEdge &edge : best_loop) {
    edge.start = acc;
    acc += edge.length;
  }
  loop = best_loop;
  gap = best;
  return true;
}

static bool sample_loop(const PatchSrc *src,
                        const Vector<LoopEdge> &loop,
                        const float total,
                        float s,
                        float p[3],
                        float d1[3],
                        float d2[3])
{
  s = s - 4.0f * floorf(s / 4.0f);
  if (s < 0.0f) {
    s += 4.0f;
  }
  float dist = (s / 4.0f) * total;
  const LoopEdge *hit = &loop.last();
  for (const LoopEdge &edge : loop) {
    if (dist <= edge.start + edge.length) {
      hit = &edge;
      break;
    }
  }
  const float local = clamp_f((dist - hit->start) / max_ff(hit->length, 1.0e-8f), 0.0f, 1.0f);
  if (hit->generated || hit->src < 0) {
    const float u = 1.0f - local;
    const float w0 = u * u;
    const float w1 = 2.0f * u * local;
    const float w2 = local * local;
    for (int c = 0; c < 3; c++) {
      p[c] = w0 * hit->bez[0][c] + w1 * hit->bez[1][c] + w2 * hit->bez[2][c];
    }
    zero_v3(d1);
    zero_v3(d2);
    return true;
  }
  const float raw = hit->flip ? (1.0f - local) : local;
  return sample_raw(src[hit->src], hit->side, raw, p, d1, d2);
}

static int side_continuity(const PatchSrc *src,
                           const Vector<LoopEdge> &loop,
                           const float total,
                           const float s0,
                           const float s1)
{
  const float d0 = (s0 / 4.0f) * total;
  const float d1 = (s1 / 4.0f) * total;
  int cont = 0;
  for (const LoopEdge &edge : loop) {
    const float a = edge.start;
    const float b = edge.start + edge.length;
    if (b < d0 || a > d1 || edge.generated || edge.src < 0) {
      continue;
    }
    cont = max_ii(cont, src[edge.src].continuity);
  }
  return cont;
}

static bool fill_loop_edge(const PatchSrc *src,
                           const Vector<LoopEdge> &loop,
                           const float total,
                           PatchEdge &edge,
                           const Nurb *patch,
                           const float s0,
                           const float s1,
                           const bool along_u,
                           const char **r_err)
{
  const int degree = (along_u ? patch->orderu : patch->orderv) - 1;
  const float *knots = along_u ? patch->knotsu : patch->knotsv;
  edge.na = along_u ? patch->pntsu : patch->pntsv;
  edge.continuity = side_continuity(src, loop, total, s0, s1);
  edge.pos.resize(int64_t(edge.na) * 3);
  edge.d1.resize(int64_t(edge.na) * 3);
  edge.d2.resize(int64_t(edge.na) * 3);
  edge.sample_cont.resize(edge.na);
  edge.sample_src.resize(edge.na);
  edge.sample_side.resize(edge.na);
  edge.sample_partner_src.resize(edge.na);
  edge.sample_partner_side.resize(edge.na);
  edge.sample_t.resize(edge.na);
  for (int j = 0; j < edge.na; j++) {
    const float t = greville01(knots, j, degree);
    const float s = s0 + (s1 - s0) * t;
    float p[3], d1[3], d2[3];
    if (!sample_loop(src, loop, total, s, p, d1, d2)) {
      *r_err = "Could not evaluate a boundary";
      return false;
    }
    copy_v3_v3(&edge.pos[int64_t(j) * 3], p);
    copy_v3_v3(&edge.d1[int64_t(j) * 3], d1);
    copy_v3_v3(&edge.d2[int64_t(j) * 3], d2);
    float sw = s - 4.0f * floorf(s / 4.0f);
    if (sw < 0.0f) {
      sw += 4.0f;
    }
    const float dist = (sw / 4.0f) * total;
    int cont = 0;
    int sample_src = -1;
    int sample_side = 0;
    int partner_src = -1;
    int partner_side = 0;
    float sample_t = 0.0f;
    for (const LoopEdge &piece : loop) {
      if (dist <= piece.start + piece.length + 1.0e-4f) {
        sample_t = clamp_f((dist - piece.start) / max_ff(piece.length, 1.0e-8f), 0.0f, 1.0f);
        if (!piece.generated && piece.src >= 0) {
          cont = src[piece.src].continuity;
          sample_src = piece.src;
          sample_side = piece.side;
          partner_src = piece.partner_src;
          partner_side = piece.partner_side;
        }
        break;
      }
    }
    edge.sample_cont[j] = cont;
    edge.sample_src[j] = sample_src;
    edge.sample_side[j] = sample_side;
    edge.sample_partner_src[j] = partner_src;
    edge.sample_partner_side[j] = partner_side;
    edge.sample_t[j] = sample_t;
  }
  return true;
}

static bool loop_end_point(const PatchSrc *src,
                           const LoopEdge &edge,
                           const bool at_end,
                           float p[3],
                           float travel[3])
{
  if (edge.generated || edge.src < 0) {
    copy_v3_v3(p, at_end ? edge.bez[2] : edge.bez[0]);
    sub_v3_v3v3(travel, edge.bez[2], edge.bez[0]);
    if (normalize_v3(travel) < 1.0e-8f) {
      travel[0] = 1.0f;
      travel[1] = 0.0f;
      travel[2] = 0.0f;
    }
    return true;
  }
  const float t = edge.flip ? (at_end ? 0.0f : 1.0f) : (at_end ? 1.0f : 0.0f);
  const float t_in = edge.flip ? (at_end ? 0.12f : 0.88f) : (at_end ? 0.88f : 0.12f);
  float q[3], d1[3], d2[3];
  if (!sample_raw(src[edge.src], edge.side, t, p, d1, d2) ||
      !sample_raw(src[edge.src], edge.side, t_in, q, d1, d2))
  {
    return false;
  }
  if (at_end) {
    sub_v3_v3v3(travel, p, q);
  }
  else {
    sub_v3_v3v3(travel, q, p);
  }
  if (normalize_v3(travel) < 1.0e-8f) {
    travel[0] = 1.0f;
    travel[1] = 0.0f;
    travel[2] = 0.0f;
  }
  return true;
}

/* Rays A+Ta*s and B+Tb*u, both parameters positive, meet in front of each point. */
static bool tangent_meet(const float A[3],
                         const float Ta[3],
                         const float B[3],
                         const float Tb[3],
                         float out[3])
{
  const float a = dot_v3v3(Ta, Ta);
  const float b = dot_v3v3(Ta, Tb);
  const float c = dot_v3v3(Tb, Tb);
  float W[3];
  sub_v3_v3v3(W, B, A);
  const float dta = dot_v3v3(Ta, W);
  const float dtb = dot_v3v3(Tb, W);
  const float det = a * c - b * b;
  if (!(fabsf(det) > 1.0e-8f)) {
    return false;
  }
  const float s = (c * dta - b * dtb) / det;
  const float u = (b * dta - a * dtb) / det;
  if (!(s > 0.02f && u > 0.02f)) {
    return false;
  }
  float pa[3], pb[3];
  madd_v3_v3v3fl(pa, A, Ta, s);
  madd_v3_v3v3fl(pb, B, Tb, u);
  mid_v3_v3v3(out, pa, pb);
  const float chord = max_ff(len_v3v3(A, B), 1.0e-6f);
  if (len_v3v3(pa, pb) > 0.25f * chord || len_v3v3(out, A) > 4.0f * chord) {
    return false;
  }
  return std::isfinite(out[0]) && std::isfinite(out[1]) && std::isfinite(out[2]);
}

static float bezier_length(const float a[3], const float c[3], const float b[3])
{
  float prev[3];
  copy_v3_v3(prev, a);
  float len = 0.0f;
  for (int i = 1; i <= 8; i++) {
    const float t = float(i) / 8.0f;
    const float u = 1.0f - t;
    float p[3];
    for (int k = 0; k < 3; k++) {
      p[k] = u * u * a[k] + 2.0f * u * t * c[k] + t * t * b[k];
    }
    len += len_v3v3(prev, p);
    copy_v3_v3(prev, p);
  }
  return max_ff(len, 1.0e-6f);
}

/** Insert one concave arc wherever two successive constraint edges do not meet. */
static int insert_free_arcs(const PatchSrc *src, Vector<LoopEdge> &loop)
{
  if (loop.size() < 2) {
    return 0;
  }
  float centroid[3];
  zero_v3(centroid);
  int counted = 0;
  float mean = 0.0f;
  for (const LoopEdge &edge : loop) {
    float p[3], travel[3];
    if (!loop_end_point(src, edge, true, p, travel)) {
      continue;
    }
    add_v3_v3(centroid, p);
    mean += edge.length;
    counted++;
  }
  if (counted < 2) {
    return 0;
  }
  mul_v3_fl(centroid, 1.0f / float(counted));
  mean = max_ff(mean / float(counted), 1.0e-4f);
  const float gap_min = max_ff(1.0e-4f, 0.02f * mean);
  Vector<LoopEdge> out;
  int arcs = 0;
  const int n = int(loop.size());
  for (int i = 0; i < n; i++) {
    out.append(loop[i]);
    const LoopEdge &cur = loop[i];
    const LoopEdge &nxt = loop[(i + 1) % n];
    float A[3], B[3], leave[3], enter[3];
    if (!loop_end_point(src, cur, true, A, leave) || !loop_end_point(src, nxt, false, B, enter)) {
      continue;
    }
    if (len_v3v3(A, B) <= gap_min) {
      continue;
    }
    float into_gap[3];
    negate_v3_v3(into_gap, enter);
    float control[3];
    float mid[3], away[3];
    mid_v3_v3v3(mid, A, B);
    sub_v3_v3v3(away, mid, centroid);
    if (normalize_v3(away) < 1.0e-8f) {
      away[2] = 1.0f;
    }
    /* Sag into the opening. A far tangent intersection, or one outside the hole,
     * turns the free edge into a long bow and the patch fills that bow. */
    float toward[3];
    sub_v3_v3v3(toward, centroid, mid);
    if (normalize_v3(toward) < 1.0e-8f) {
      copy_v3_v3(toward, away);
      negate_v3(toward);
    }
    const float chord = len_v3v3(A, B);
    const bool met = tangent_meet(A, leave, B, into_gap, control);
    bool use_meet = false;
    if (met) {
      float from_mid[3];
      sub_v3_v3v3(from_mid, control, mid);
      if (len_v3(from_mid) < 0.65f * chord) {
        use_meet = true;
      }
    }
    if (!use_meet) {
      madd_v3_v3v3fl(control, mid, toward, 0.18f * chord);
    }
    LoopEdge arc;
    arc.src = -1;
    arc.generated = true;
    arc.length = bezier_length(A, control, B);
    copy_v3_v3(arc.bez[0], A);
    copy_v3_v3(arc.bez[1], control);
    copy_v3_v3(arc.bez[2], B);
    out.append(arc);
    arcs++;
  }
  if (arcs > 0) {
    float acc = 0.0f;
    for (LoopEdge &edge : out) {
      edge.start = acc;
      acc += edge.length;
    }
    loop = out;
  }
  return arcs;
}

/** Same side split the control rows use, so a sample lands on the row that holds its point. */
static void boundary_uv_corners(const float s_in,
                                const float cs[4],
                                float &u,
                                float &v,
                                bool &deriv_u,
                                float &sign)
{
  const float base = cs[0];
  float s = s_in - 4.0f * floorf((s_in - base) / 4.0f);
  if (s < base) {
    s += 4.0f;
  }
  const float c1 = cs[1];
  const float c2 = cs[2];
  const float c3 = cs[3];
  const float c4 = base + 4.0f;
  auto seg = [](const float a, const float b, const float x) {
    const float d = b - a;
    if (!(fabsf(d) > 1.0e-8f)) {
      return 0.0f;
    }
    return clamp_f((x - a) / d, 0.0f, 1.0f);
  };
  if (s < c1) {
    u = seg(base, c1, s);
    v = 0.0f;
    deriv_u = false;
    sign = 1.0f;
  }
  else if (s < c2) {
    u = 1.0f;
    v = seg(c1, c2, s);
    deriv_u = true;
    sign = -1.0f;
  }
  else if (s < c3) {
    u = 1.0f - seg(c2, c3, s);
    v = 1.0f;
    deriv_u = false;
    sign = -1.0f;
  }
  else {
    u = 0.0f;
    v = 1.0f - seg(c3, c4, s);
    deriv_u = true;
    sign = 1.0f;
  }
}

static void pick_loop_corners(const PatchSrc *src,
                              const Vector<LoopEdge> &loop,
                              const float total,
                              float cs[4])
{
  cs[0] = 0.0f;
  cs[1] = 1.0f;
  cs[2] = 2.0f;
  cs[3] = 3.0f;
  if (loop.size() < 4 || !(total > 1.0e-6f)) {
    return;
  }
  struct Turn {
    float s;
    float ang;
  };
  Vector<Turn> turns;
  const int nloop = int(loop.size());
  for (int i = 0; i < nloop; i++) {
    float A[3], B[3], leave[3], enter[3];
    if (!loop_end_point(src, loop[i], true, A, leave) ||
        !loop_end_point(src, loop[(i + 1) % nloop], false, B, enter))
    {
      continue;
    }
    Turn turn;
    turn.s = 4.0f * (loop[i].start + loop[i].length) / total;
    turn.ang = angle_v3v3(leave, enter);
    if (std::isfinite(turn.ang)) {
      turns.append(turn);
    }
  }
  std::sort(turns.begin(), turns.end(), [](const Turn &a, const Turn &b) { return a.ang > b.ang; });
  Vector<float> picked;
  for (const Turn &turn : turns) {
    bool spaced = true;
    for (const float s : picked) {
      const float d = fabsf(turn.s - s);
      if (std::min(d, 4.0f - d) < 0.35f) {
        spaced = false;
        break;
      }
    }
    if (spaced) {
      picked.append(turn.s);
    }
    if (picked.size() == 4) {
      break;
    }
  }
  if (picked.size() == 4) {
    std::sort(picked.begin(), picked.end());
    for (int i = 0; i < 4; i++) {
      cs[i] = picked[i];
    }
  }
}

struct BasisTerms {
  int idx[100];
  float c0[100];
  float cdu[100];
  float cdv[100];
  float cduu[100];
  float cdvv[100];
  float cduv[100];
  int n = 0;
  bool ok = false;
};

static BasisTerms basis_terms(const Nurb *nu, const float u_in, const float v_in)
{
  BasisTerms b;
  if (nu == nullptr || nu->knotsu == nullptr || nu->knotsv == nullptr) {
    return b;
  }
  const float u = clamp_f(u_in, 0.0f, 1.0f);
  const float v = clamp_f(v_in, 0.0f, 1.0f);
  const int du = nu->orderu - 1;
  const int dv = nu->orderv - 1;
  float Nu[3][NURBS_MAX_ORDER];
  float Nv[3][NURBS_MAX_ORDER];
  memset(Nu, 0, sizeof(Nu));
  memset(Nv, 0, sizeof(Nv));
  const int iu = BKE_bspline_nz_basis_range(u, nu->knotsu, nu->pntsu, nu->orderu);
  const int iv = BKE_bspline_nz_basis_range(v, nu->knotsv, nu->pntsv, nu->orderv);
  BKE_bspline_basis_eval(u, iu, nu->knotsu, KNOTSU(nu), nu->orderu, 2, Nu);
  BKE_bspline_basis_eval(v, iv, nu->knotsv, KNOTSV(nu), nu->orderv, 2, Nv);
  for (int a = 0; a <= du; a++) {
    for (int c = 0; c <= dv; c++) {
      const int ia = iu - du + a;
      const int ic = iv - dv + c;
      if (ia < 0 || ic < 0 || ia >= nu->pntsu || ic >= nu->pntsv) {
        continue;
      }
      const int slot = b.n;
      if (slot >= 100) {
        b.ok = false;
        return b;
      }
      b.idx[slot] = ic * nu->pntsu + ia;
      b.c0[slot] = Nu[0][a] * Nv[0][c];
      b.cdu[slot] = Nu[1][a] * Nv[0][c];
      b.cdv[slot] = Nu[0][a] * Nv[1][c];
      b.cduu[slot] = Nu[2][a] * Nv[0][c];
      b.cdvv[slot] = Nu[0][a] * Nv[2][c];
      b.cduv[slot] = Nu[1][a] * Nv[1][c];
      b.n++;
    }
  }
  b.ok = b.n > 0;
  return b;
}

static void accum_penalty(double *A,
                          double *rhs0,
                          double *rhs1,
                          double *rhs2,
                          const int n,
                          const BasisTerms &b,
                          const float *coeff,
                          const double weight,
                          const float target[3])
{
  for (int a = 0; a < b.n; a++) {
    const double ca = double(coeff[a]);
    rhs0[b.idx[a]] += weight * ca * double(target[0]);
    rhs1[b.idx[a]] += weight * ca * double(target[1]);
    rhs2[b.idx[a]] += weight * ca * double(target[2]);
    for (int c = 0; c < b.n; c++) {
      A[b.idx[a] * n + b.idx[c]] += weight * ca * double(coeff[c]);
    }
  }
}

struct BoundSample {
  float u = 0.0f;
  float v = 0.0f;
  float pos[3] = {};
  float deriv[3] = {};
  float deriv2[3] = {};
  bool deriv_u = false;
  int continuity = 0;
  bool point = false;
  /** Unit direction in UV that crosses this sample into the trimmed region. */
  float eta[2] = {0.0f, 0.0f};
  /** Extra position weight at corners, where two boundary derivatives would conflict. */
  float penalty = 1.0f;
};

static bool insert_curve_knot(const float *P,
                              const int npts,
                              const float *U,
                              const int order,
                              const float u,
                              Vector<float> &Pnew,
                              Vector<float> &Unew)
{
  const int p = order - 1;
  const int nknots = npts + order;
  if (P == nullptr || U == nullptr || p < 1 || u <= U[p] + 1.0e-5f || u >= U[npts] - 1.0e-5f) {
    return false;
  }
  const int k = BKE_bspline_nz_basis_range(u, const_cast<float *>(U), npts, order);
  if (k < p) {
    return false;
  }
  const int nnew = npts + 1;
  Unew.resize(nknots + 1);
  Pnew.resize(size_t(nnew) * 4);
  for (int i = 0; i <= k; i++) {
    Unew[i] = U[i];
  }
  Unew[k + 1] = u;
  for (int i = k + 1; i < nknots; i++) {
    Unew[i + 1] = U[i];
  }
  auto pget = [&](const int i, const int comp) -> float { return P[size_t(i) * 4 + size_t(comp)]; };
  for (int i = 0; i <= k - p; i++) {
    for (int comp = 0; comp < 4; comp++) {
      Pnew[size_t(i) * 4 + size_t(comp)] = pget(i, comp);
    }
  }
  for (int i = k - p + 1; i <= k; i++) {
    const float denom = U[i + p] - U[i];
    const float alpha = (fabsf(denom) < 1.0e-12f) ? 0.0f : (u - U[i]) / denom;
    for (int comp = 0; comp < 4; comp++) {
      Pnew[size_t(i) * 4 + size_t(comp)] = alpha * pget(i, comp) + (1.0f - alpha) * pget(i - 1, comp);
    }
  }
  for (int i = k + 1; i < nnew; i++) {
    for (int comp = 0; comp < 4; comp++) {
      Pnew[size_t(i) * 4 + size_t(comp)] = pget(i - 1, comp);
    }
  }
  return true;
}

static bool patch_insert_knot(Nurb *nu, const bool along_u, const float t)
{
  if (nu == nullptr) {
    return false;
  }
  if (along_u && nu->pntsu >= 20) {
    return false;
  }
  if (!along_u && nu->pntsv >= 20) {
    return false;
  }
  const int npts = along_u ? nu->pntsu : nu->pntsv;
  const int order = along_u ? nu->orderu : nu->orderv;
  const float *knots = along_u ? nu->knotsu : nu->knotsv;
  const int rows = along_u ? nu->pntsv : nu->pntsu;
  const int stride = nu->pntsu;
  auto load_row = [&](const int row, Vector<float> &P) {
    P.resize(size_t(npts) * 4);
    for (int i = 0; i < npts; i++) {
      const int slot = along_u ? (row * stride + i) : (i * stride + row);
      copy_v4_v4(&P[size_t(i) * 4], nu->bp[slot].vec);
    }
  };
  Vector<float> P0, Unew, Pnew;
  load_row(0, P0);
  if (!insert_curve_knot(P0.data(), npts, knots, order, t, Pnew, Unew)) {
    return false;
  }
  const int nnew = npts + 1;
  BPoint *bp = MEM_calloc_arrayN<BPoint>(size_t(nnew) * size_t(rows), "patch knot insert");
  if (bp == nullptr) {
    return false;
  }
  for (int row = 0; row < rows; row++) {
    Vector<float> Pin, Pn, Un;
    load_row(row, Pin);
    if (!insert_curve_knot(Pin.data(), npts, knots, order, t, Pn, Un) || int(Pn.size()) != nnew * 4) {
      MEM_freeN(bp);
      return false;
    }
    for (int i = 0; i < nnew; i++) {
      const int slot = along_u ? (row * nnew + i) : (i * nu->pntsu + row);
      copy_v4_v4(bp[slot].vec, &Pn[size_t(i) * 4]);
      bp[slot].radius = 1.0f;
      bp[slot].weight = 1.0f;
    }
  }
  MEM_freeN(nu->bp);
  nu->bp = bp;
  if (along_u) {
    nu->pntsu = nnew;
    MEM_freeN(nu->knotsu);
    nu->knotsu = nullptr;
    BKE_nurb_knot_alloc_u(nu);
    memcpy(nu->knotsu, Unew.data(), sizeof(float) * size_t(KNOTSU(nu)));
    nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
  }
  else {
    nu->pntsv = nnew;
    MEM_freeN(nu->knotsv);
    nu->knotsv = MEM_calloc_arrayN<float>(size_t(KNOTSV(nu)) + 1, "patch knotsv");
    memcpy(nu->knotsv, Unew.data(), sizeof(float) * size_t(KNOTSV(nu)));
    nu->flagv = eNurbKnotFlag(int(nu->flagv) | int(CU_NURB_CUSTOM));
  }
  return true;
}

static void eval_sample(const Nurb *nu, const BasisTerms &b, const float *coeff, float out[3])
{
  zero_v3(out);
  for (int a = 0; a < b.n; a++) {
    madd_v3_v3fl(out, nu->bp[b.idx[a]].vec, coeff[a]);
  }
}

static bool solve_joint(Nurb *nu,
                        const Vector<BoundSample> &samples,
                        const float tension,
                        const float uv_flow,
                        const float tangent_scale,
                        const float *anchor_xyz,
                        const bool keep_cross_rows)
{
  const int n = nu->pntsu * nu->pntsv;
  if (n < 4 || n > 400) {
    return false;
  }
  Vector<double> Gu0(int64_t(nu->pntsu) * nu->pntsu, 0.0);
  Vector<double> Gu1(int64_t(nu->pntsu) * nu->pntsu, 0.0);
  Vector<double> Gu2(int64_t(nu->pntsu) * nu->pntsu, 0.0);
  Vector<double> Gv0(int64_t(nu->pntsv) * nu->pntsv, 0.0);
  Vector<double> Gv1(int64_t(nu->pntsv) * nu->pntsv, 0.0);
  Vector<double> Gv2(int64_t(nu->pntsv) * nu->pntsv, 0.0);
  if (!integrate_gram(nu->knotsu, nu->pntsu, nu->orderu, Gu0.data(), Gu1.data(), Gu2.data()) ||
      !integrate_gram(nu->knotsv, nu->pntsv, nu->orderv, Gv0.data(), Gv1.data(), Gv2.data()))
  {
    return false;
  }
  Vector<double> A(int64_t(n) * n, 0.0);
  Vector<double> rhs0(n, 0.0), rhs1(n, 0.0), rhs2(n, 0.0);
  const int pu = nu->pntsu;
  const int pv = nu->pntsv;
  for (int j = 0; j < pv; j++) {
    for (int i = 0; i < pu; i++) {
      for (int l = 0; l < pv; l++) {
        for (int k = 0; k < pu; k++) {
          const double plate = energy_coeff(
              Gu0.data(), Gu1.data(), Gu2.data(), Gv0.data(), Gv1.data(), Gv2.data(), pu, pv, i, j, k, l);
          const double membrane = Gu1[i * pu + k] * Gv0[j * pv + l] + Gu0[i * pu + k] * Gv1[j * pv + l];
          const double c = plate + double(max_ff(tension, 0.0f)) * membrane;
          if (c != 0.0) {
            A[(j * pu + i) * n + (l * pu + k)] += c;
          }
        }
      }
    }
  }
  /* Thin-plate diagonals depend on the knot spacing. Scale them to O(1)
   * before adding penalties, or the fairness term pins every point at the origin. */
  double energy_scale = 0.0;
  for (int i = 0; i < n; i++) {
    energy_scale = std::max(energy_scale, A[int64_t(i) * n + i]);
  }
  if (!(energy_scale > 1.0)) {
    energy_scale = 1.0;
  }
  for (int i = 0; i < n * n; i++) {
    A[i] /= energy_scale;
  }
  const double w_pos = 1.0e6;
  /* Keep these well below the anchor. Larger values satisfy G1 by throwing
   * control points outside the opening. */
  const double w_d1 = keep_cross_rows ? 0.0 : 8.0;
  const double w_d2 = keep_cross_rows ? 0.0 : 2.0;
  const double w_flow = (uv_flow > 0.0f) ? 1.0e3 : 0.0;
  for (const BoundSample &sample : samples) {
    const BasisTerms b = basis_terms(nu, sample.u, sample.v);
    if (!b.ok) {
      continue;
    }
    if (sample.point || sample.continuity >= 0) {
      accum_penalty(A.data(), rhs0.data(), rhs1.data(), rhs2.data(), n, b, b.c0, w_pos, sample.pos);
    }
    if (!sample.point && sample.continuity >= 1) {
      const float *coeff = sample.deriv_u ? b.cdu : b.cdv;
      accum_penalty(A.data(), rhs0.data(), rhs1.data(), rhs2.data(), n, b, coeff, w_d1, sample.deriv);
    }
    if (!sample.point && sample.continuity >= 2) {
      const float *coeff = sample.deriv_u ? b.cduu : b.cdvv;
      accum_penalty(
          A.data(), rhs0.data(), rhs1.data(), rhs2.data(), n, b, coeff, w_d2, sample.deriv2);
    }
    if (!sample.point && sample.continuity == 0 && w_flow > 0.0) {
      float pref[3];
      copy_v3_v3(pref, sample.deriv);
      mul_v3_fl(pref, max_ff(tangent_scale, 0.01f));
      const float *coeff = sample.deriv_u ? b.cdu : b.cdv;
      accum_penalty(A.data(), rhs0.data(), rhs1.data(), rhs2.data(), n, b, coeff, w_flow, pref);
    }
  }
  /* Stay near the Coons net. That net already spans the opening; the plate energy
   * only has to fair it, not rediscover the shape in an unconstrained null space. */
  if (anchor_xyz != nullptr) {
    /* Stamped cross rows already carry the local gap. Hold them; do not let
     * the plate term pull a G2 row back onto a free arc. */
    const double w_anchor = keep_cross_rows ? 2000.0 : 200.0;
    for (int i = 0; i < n; i++) {
      A[int64_t(i) * n + i] += w_anchor;
      rhs0[i] += w_anchor * double(anchor_xyz[i * 3 + 0]);
      rhs1[i] += w_anchor * double(anchor_xyz[i * 3 + 1]);
      rhs2[i] += w_anchor * double(anchor_xyz[i * 3 + 2]);
    }
  }
  double scale = 0.0;
  for (int i = 0; i < n; i++) {
    scale = std::max(scale, A[int64_t(i) * n + i]);
  }
  const double ridge = 1.0e-8 * std::max(scale, 1.0);
  for (int i = 0; i < n; i++) {
    A[int64_t(i) * n + i] += ridge;
  }
  Vector<double> L(int64_t(n) * n, 0.0);
  if (!cholesky_factor(A.data(), n, L.data())) {
    return false;
  }
  Vector<double> x0(n, 0.0), x1(n, 0.0), x2(n, 0.0);
  cholesky_solve(L.data(), n, rhs0.data(), x0.data());
  cholesky_solve(L.data(), n, rhs1.data(), x1.data());
  cholesky_solve(L.data(), n, rhs2.data(), x2.data());
  for (int i = 0; i < n; i++) {
    if (!std::isfinite(x0[i]) || !std::isfinite(x1[i]) || !std::isfinite(x2[i])) {
      return false;
    }
    nu->bp[i].vec[0] = float(x0[i]);
    nu->bp[i].vec[1] = float(x1[i]);
    nu->bp[i].vec[2] = float(x2[i]);
    nu->bp[i].vec[3] = 1.0f;
  }
  return true;
}

static void measure_samples(const Nurb *nu,
                            const Vector<BoundSample> &samples,
                            const float tol_g0,
                            const float tol_g1,
                            float &g0,
                            float &g1,
                            float &point_error,
                            int &worst,
                            Vector<float> &conflicts)
{
  g0 = 0.0f;
  g1 = 0.0f;
  point_error = 0.0f;
  worst = -1;
  float worst_over = 0.0f;
  conflicts.clear();
  for (int s = 0; s < int(samples.size()); s++) {
    const BoundSample &sample = samples[s];
    const BasisTerms b = basis_terms(nu, sample.u, sample.v);
    if (!b.ok) {
      continue;
    }
    float p[3];
    eval_sample(nu, b, b.c0, p);
    const float dist = len_v3v3(p, sample.pos);
    if (sample.point) {
      point_error = max_ff(point_error, dist);
    }
    g0 = max_ff(g0, dist);
    if (dist > tol_g0 && dist > worst_over) {
      worst_over = dist;
      worst = s;
    }
    if (dist > tol_g0 && conflicts.size() < 64 * 3) {
      conflicts.append(sample.pos[0]);
      conflicts.append(sample.pos[1]);
      conflicts.append(sample.pos[2]);
    }
    if (!sample.point && sample.continuity >= 1 && len_v3(sample.deriv) > 1.0e-6f) {
      float d[3];
      eval_sample(nu, b, sample.deriv_u ? b.cdu : b.cdv, d);
      if (len_v3(d) > 1.0e-6f) {
        const float ang = angle_v3v3(d, sample.deriv);
        if (std::isfinite(ang)) {
          g1 = max_ff(g1, ang);
          if (ang > tol_g1 && ang > worst_over && worst < 0) {
            worst = s;
          }
        }
      }
    }
  }
}

/**
 * Trim edge through exact UV samples: cubic where the fit holds, with sharp
 * samples (square corners) kept as exact C0 knots. The sample polyline otherwise.
 */
static Nurb *trim_edge_curve(const Span<float3> uv, const Span<float> params)
{
  bke::nurbs_fit::FitStats stats;
  Nurb *cnu = bke::nurbs_fit::fit_curve(uv,
                                        false,
                                        params,
                                        bke::nurbs_fit::default_order,
                                        bke::nurbs_fit::tolerance_from_size(1.0f),
                                        bke::nurbs_fit::max_fit_rows,
                                        &stats);
  if (cnu == nullptr) {
    cnu = bke::nurbs_fit::polyline_curve(uv, false);
  }
  return cnu;
}

static void write_boundary_trim(Nurb *nu,
                                const Vector<LoopEdge> &loop,
                                const float total,
                                const float cs[4])
{
  if (nu == nullptr || loop.is_empty() || !(total > 1.0e-8f)) {
    return;
  }
  NurbTrim *nt = MEM_callocN<NurbTrim>("PatchTrim");
  BLI_listbase_clear(&nt->nurb_list);
  nt->type = CU_TRIM_EXTERIOR;
  nt->parent_nurb = nu;
  for (const LoopEdge &edge : loop) {
    const float s0 = 4.0f * edge.start / total;
    const float s1 = 4.0f * (edge.start + edge.length) / total;
    /* A UV square corner inside the edge is sampled exactly, so the fit keeps it sharp. */
    Vector<float> corners;
    if (s1 - s0 > 1.0e-8f) {
      for (int k = 0; k < 4; k++) {
        for (int wrap = -1; wrap <= 1; wrap++) {
          const float c = cs[k] + 4.0f * float(wrap);
          if (c > s0 + 1.0e-5f && c < s1 - 1.0e-5f) {
            corners.append((c - s0) / (s1 - s0));
          }
        }
      }
    }
    const int steps = bke::nurbs_fit::dense_sample_count(int(corners.size()) + 1) - 1;
    Vector<float> params;
    for (int i = 0; i <= steps; i++) {
      params.append(float(i) / float(steps));
    }
    params.extend(corners);
    std::sort(params.begin(), params.end());
    Vector<float> fs;
    for (const float f : params) {
      if (fs.is_empty() || f > fs.last() + 1.0e-6f) {
        fs.append(f);
      }
    }
    Vector<float3> uv;
    for (const float f : fs) {
      const float s = s0 + (s1 - s0) * f;
      float u = 0.0f, v = 0.0f, sign = 1.0f;
      bool deriv_u = false;
      boundary_uv_corners(s, cs, u, v, deriv_u, sign);
      uv.append(float3(u, v, 0.0f));
    }
    Nurb *cnu = trim_edge_curve(uv, fs);
    if (cnu != nullptr) {
      BLI_addtail(&nt->nurb_list, cnu);
    }
  }
  BLI_addtail(&nu->trims, nt);
}

static void build_loop_samples(const PatchSrc *src,
                               const Vector<LoopEdge> &loop,
                               const float total,
                               const float tangent_scale,
                               const int uv_flow,
                               const float cs[4],
                               Vector<BoundSample> &samples)
{
  if (loop.is_empty() || !(total > 1.0e-8f)) {
    return;
  }
  float centroid[3];
  zero_v3(centroid);
  const int nprobe = int(loop.size()) * 4;
  for (int i = 0; i < nprobe; i++) {
    float p[3], d1[3], d2[3];
    const float s = 4.0f * float(i) / float(nprobe);
    if (sample_loop(src, loop, total, s, p, d1, d2)) {
      add_v3_v3(centroid, p);
    }
  }
  mul_v3_fl(centroid, 1.0f / float(std::max(nprobe, 1)));
  /* One loop normal, so every tangent points into the same side of the ordered boundary.
   * A per-point vector to the centroid flips on a concave loop and twists the patch. */
  float normal[3];
  zero_v3(normal);
  float ring[64][3];
  int nring = 0;
  for (int i = 0; i < nprobe && nring < 64; i++) {
    float p[3], d1[3], d2[3];
    const float s = 4.0f * float(i) / float(nprobe);
    if (sample_loop(src, loop, total, s, p, d1, d2)) {
      copy_v3_v3(ring[nring], p);
      nring++;
    }
  }
  for (int i = 0; i < nring; i++) {
    const int j = (i + 1) % nring;
    normal[0] += (ring[i][1] - ring[j][1]) * (ring[i][2] + ring[j][2]);
    normal[1] += (ring[i][2] - ring[j][2]) * (ring[i][0] + ring[j][0]);
    normal[2] += (ring[i][0] - ring[j][0]) * (ring[i][1] + ring[j][1]);
  }
  if (normalize_v3(normal) < 1.0e-8f) {
    normal[2] = 1.0f;
  }
  float side_acc = 0.0f;
  for (int i = 0; i < nring; i++) {
    float travel[3], side[3], inward[3];
    sub_v3_v3v3(travel, ring[(i + 1) % nring], ring[i]);
    cross_v3_v3v3(side, travel, normal);
    sub_v3_v3v3(inward, centroid, ring[i]);
    side_acc += dot_v3v3(side, inward);
  }
  if (side_acc < 0.0f) {
    negate_v3(normal);
  }
  const float speed = tangent_scale * max_ff(total / float(loop.size()), 1.0e-4f);
  for (const LoopEdge &edge : loop) {
    const int cont = (edge.generated || edge.src < 0) ? 0 : src[edge.src].continuity;
    constexpr int along = 7;
    for (int i = 0; i < along; i++) {
      const float dist = edge.start + edge.length * (float(i) / float(along - 1));
      const float s = 4.0f * dist / total;
      float u = 0.0f, v = 0.0f, sign = 1.0f;
      bool deriv_u = false;
      boundary_uv_corners(s, cs, u, v, deriv_u, sign);
      float p[3], d1[3], d2[3];
      if (!sample_loop(src, loop, total, s, p, d1, d2)) {
        continue;
      }
      float inward[3];
      float ahead[3], travel[3], side[3];
      const float s_ahead = s + 0.04f;
      if (sample_loop(src, loop, total, s_ahead, ahead, d1, d2)) {
        sub_v3_v3v3(travel, ahead, p);
        cross_v3_v3v3(side, travel, normal);
        if (normalize_v3(side) > 1.0e-8f) {
          copy_v3_v3(inward, side);
        }
        else {
          sub_v3_v3v3(inward, centroid, p);
        }
      }
      else {
        sub_v3_v3v3(inward, centroid, p);
      }
      if (!sample_loop(src, loop, total, s, p, d1, d2)) {
        continue;
      }
      if (cont >= 1 && edge.partner_src >= 0) {
        for (const LoopEdge &other : loop) {
          if (other.generated || other.src != edge.partner_src || other.side != edge.partner_side) {
            continue;
          }
          float q[3], qd1[3], qd2[3];
          const float mid = 4.0f * (other.start + 0.5f * other.length) / total;
          if (sample_loop(src, loop, total, mid, q, qd1, qd2)) {
            float aim[3];
            sub_v3_v3v3(aim, q, p);
            if (dot_v3v3(d1, aim) < 0.0f) {
              negate_v3(d1);
            }
            if (dot_v3v3(inward, aim) < 0.0f) {
              negate_v3(inward);
            }
          }
          break;
        }
      }
      if (cont >= 1 && dot_v3v3(d1, inward) < 0.0f) {
        negate_v3(d1);
      }
      const float td = len_v3(d1);
      const float lambda = (cont >= 1 && td > 1.0e-8f) ? (speed / td) : 0.0f;
      if (cont >= 1) {
        mul_v3_fl(d1, lambda);
        mul_v3_fl(d2, lambda * lambda);
        const float opening = max_ff(len_v3(inward), 1.0e-3f);
        const float cap = 0.45f * opening;
        const float dlen = len_v3(d1);
        if (dlen > cap) {
          mul_v3_fl(d1, cap / dlen);
        }
        const float cap2 = cap / opening;
        const float d2len = len_v3(d2);
        if (d2len > cap2) {
          mul_v3_fl(d2, cap2 / d2len);
        }
      }
      BoundSample sample;
      sample.u = u;
      sample.v = v;
      copy_v3_v3(sample.pos, p);
      mul_v3_v3fl(sample.deriv, d1, sign);
      copy_v3_v3(sample.deriv2, d2);
      sample.deriv_u = deriv_u;
      sample.continuity = cont;
      if (cont == 0 && !edge.generated && uv_flow > 0 && normalize_v3(inward) > 1.0e-8f) {
        float pref[3];
        copy_v3_v3(pref, inward);
        if (uv_flow >= 2) {
          const int nloop = int(loop.size());
          const int index = int(&edge - loop.data());
          const int other = (uv_flow >= 3) ? (index + 1) % nloop : (index + nloop - 1) % nloop;
          float q[3], travel[3];
          if (other >= 0 && other < nloop && loop_end_point(src, loop[other], false, q, travel)) {
            const float along = dot_v3v3(travel, inward);
            madd_v3_v3fl(travel, inward, -along);
            if (normalize_v3(travel) > 1.0e-8f) {
              copy_v3_v3(pref, travel);
            }
          }
        }
        mul_v3_v3fl(sample.deriv, pref, speed);
      }
      samples.append(sample);
    }
  }
}

/**
 * Samples of the four sides where their points are: sample j of a side at the Greville parameter
 * of control j along it, as #sample_edge_points took them. The loop parameter of #boundary_uv runs
 * north and west backwards, which put those samples on the mirrored places of their sides.
 */
static void build_edge_samples(const PatchEdge edges[4],
                               const Nurb *nu,
                               Vector<BoundSample> &samples)
{
  for (int e = 0; e < 4; e++) {
    const bool along_u = !edges[e].cross_u;
    const float *knots = along_u ? nu->knotsu : nu->knotsv;
    const int degree = (along_u ? nu->orderu : nu->orderv) - 1;
    for (int j = 0; j < edges[e].na; j++) {
      const float t = greville01(knots, j, degree);
      const float across = edges[e].at_end ? 1.0f : 0.0f;
      const float u = along_u ? t : across;
      const float v = along_u ? across : t;
      const bool deriv_u = edges[e].cross_u;
      /* The rows hold inward derivatives; at the far side the parameter runs outward. */
      const float sign = edges[e].at_end ? -1.0f : 1.0f;
      BoundSample sample;
      sample.u = u;
      sample.v = v;
      copy_v3_v3(sample.pos, &edges[e].pos[int64_t(j) * 3]);
      mul_v3_v3fl(sample.deriv, &edges[e].d1[int64_t(j) * 3], sign);
      copy_v3_v3(sample.deriv2, &edges[e].d2[int64_t(j) * 3]);
      sample.deriv_u = deriv_u;
      sample.continuity = edges[e].continuity;
      samples.append(sample);
    }
  }
}

static void add_point_samples(const Nurb *nu, const Vector<PatchPoint> &points, Vector<BoundSample> &samples)
{
  if (points.is_empty()) {
    return;
  }
  for (const PatchPoint &point : points) {
    float best = 1.0e30f;
    float bu = 0.5f, bv = 0.5f;
    for (int j = 0; j < 9; j++) {
      for (int i = 0; i < 9; i++) {
        const float u = float(i) / 8.0f;
        const float v = float(j) / 8.0f;
        const BasisTerms b = basis_terms(nu, u, v);
        if (!b.ok) {
          continue;
        }
        float p[3];
        eval_sample(nu, b, b.c0, p);
        const float d = len_v3v3(p, point.v);
        if (d < best) {
          best = d;
          bu = u;
          bv = v;
        }
      }
    }
    BoundSample sample;
    sample.u = bu;
    sample.v = bv;
    copy_v3_v3(sample.pos, point.v);
    sample.point = true;
    sample.continuity = 0;
    samples.append(sample);
  }
}

/** Three curves: two opposite rails plus the edge adjacent to one rail. */
struct CornerUV {
  bool ok = false;
  float pos[5][3] = {};
  float uvn[5][2] = {};
  int bulge = -1;
};

static bool corner_ends(const PatchSrc *src, const LoopEdge &edge, float a[3], float b[3])
{
  float travel[3];
  return loop_end_point(src, edge, false, a, travel) && loop_end_point(src, edge, true, b, travel);
}

static int corner_named(const CornerUV &map, const float p[3])
{
  int best = -1;
  float best_d = 2.0e-2f;
  for (int i = 0; i < 5; i++) {
    const float d = len_v3v3(p, map.pos[i]);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

/**
 * Edges 2 and 3 are opposite rails. Edge 1 meets edge 2 at the corner and its
 * patch edge-table runs outward from that corner, opposite the hole walk.
 */
static CornerUV corner_layout(const PatchSrc *src, const Vector<LoopEdge> &loop)
{
  CornerUV map;
  int real[4];
  int nr = 0;
  for (int i = 0; i < int(loop.size()); i++) {
    if (loop[i].generated || loop[i].src < 0) {
      continue;
    }
    if (nr >= 4) {
      return map;
    }
    real[nr++] = i;
  }
  if (nr != 3) {
    return map;
  }
  float a[3][3], b[3][3];
  for (int i = 0; i < 3; i++) {
    if (!corner_ends(src, loop[real[i]], a[i], b[i])) {
      return map;
    }
  }
  int pair_i = -1;
  int pair_j = -1;
  float best = 1.0e30f;
  for (int i = 0; i < 3; i++) {
    for (int j = i + 1; j < 3; j++) {
      const float limit = 0.75f * max_ff(len_v3v3(a[i], b[i]), len_v3v3(a[j], b[j]));
      const float same0 = len_v3v3(a[i], a[j]);
      const float same1 = len_v3v3(b[i], b[j]);
      const float flip0 = len_v3v3(a[i], b[j]);
      const float flip1 = len_v3v3(b[i], a[j]);
      auto consider = [&](const float g0, const float g1) {
        if (!(g0 > 1.0e-3f && g1 > 1.0e-3f && g0 < limit && g1 < limit)) {
          return;
        }
        if (g0 + g1 < best) {
          best = g0 + g1;
          pair_i = i;
          pair_j = j;
        }
      };
      consider(same0, same1);
      consider(flip0, flip1);
    }
  }
  if (pair_i < 0) {
    return map;
  }
  const int adj = 3 - pair_i - pair_j;
  int rail = -1;
  bool rail_start = false;
  bool adj_at_end = false;
  float corner[3];
  const float *adj_corner = nullptr;
  for (int end = 0; end < 2 && rail < 0; end++) {
    const float *ap = end ? b[adj] : a[adj];
    for (int r : {pair_i, pair_j}) {
      if (len_v3v3(ap, a[r]) < 1.0e-2f) {
        rail = r;
        rail_start = true;
        adj_at_end = end == 1;
        copy_v3_v3(corner, ap);
        adj_corner = ap;
        break;
      }
      if (len_v3v3(ap, b[r]) < 1.0e-2f) {
        rail = r;
        rail_start = false;
        adj_at_end = end == 1;
        copy_v3_v3(corner, ap);
        adj_corner = ap;
        break;
      }
    }
  }
  if (rail < 0 || adj_corner == nullptr) {
    return map;
  }
  const int other = (rail == pair_i) ? pair_j : pair_i;
  const float *far = rail_start ? b[rail] : a[rail];
  const float *other_far = nullptr;
  const float *other_near = nullptr;
  const float o0 = len_v3v3(far, a[other]);
  const float o1 = len_v3v3(far, b[other]);
  if (o0 < o1) {
    other_far = a[other];
    other_near = b[other];
  }
  else {
    other_far = b[other];
    other_near = a[other];
  }
  const float *outer = adj_at_end ? a[adj] : b[adj];
  copy_v3_v3(map.pos[0], corner);
  copy_v3_v3(map.pos[1], far);
  copy_v3_v3(map.pos[2], other_far);
  copy_v3_v3(map.pos[3], other_near);
  copy_v3_v3(map.pos[4], outer);
  /* 0 corner, 1 rail far, 2 other far, 3 other near, 4 adjacent outer.
   * +v leaves the corner along edge 1, opposite the hole walk. */
  const float uvn[5][2] = {
      {0.30f, 0.48f},
      {0.82f, 0.48f},
      {0.82f, 0.22f},
      {0.30f, 0.22f},
      {0.30f, 0.82f},
  };
  for (int i = 0; i < 5; i++) {
    map.uvn[i][0] = uvn[i][0];
    map.uvn[i][1] = uvn[i][1];
  }
  for (int e = 0; e < int(loop.size()); e++) {
    float ea[3], eb[3];
    if (!corner_ends(src, loop[e], ea, eb)) {
      return map;
    }
    const int ia = corner_named(map, ea);
    const int ib = corner_named(map, eb);
    if (ia < 0 || ib < 0 || ia == ib) {
      return map;
    }
    if (loop[e].generated && ((ia == 3 && ib == 4) || (ia == 4 && ib == 3))) {
      map.bulge = e;
    }
  }
  if (map.bulge < 0) {
    return map;
  }
  map.ok = true;
  return map;
}

static bool corner_uv_at(const PatchSrc *src,
                         const CornerUV &map,
                         const Vector<LoopEdge> &loop,
                         const int edge,
                         const float t,
                         float &u,
                         float &v)
{
  float a[3], b[3];
  if (!map.ok || !corner_ends(src, loop[edge], a, b)) {
    return false;
  }
  const int ia = corner_named(map, a);
  const int ib = corner_named(map, b);
  if (ia < 0 || ib < 0) {
    return false;
  }
  u = (1.0f - t) * map.uvn[ia][0] + t * map.uvn[ib][0];
  v = (1.0f - t) * map.uvn[ia][1] + t * map.uvn[ib][1];
  if (edge == map.bulge) {
    u -= 0.16f * sinf(t * 3.14159265f);
  }
  return true;
}

void free_nurb_chain(Nurb *nu)
{
  while (nu != nullptr) {
    Nurb *next = nu->next;
    nu->next = nullptr;
    nu->prev = nullptr;
    BKE_nurb_free(nu);
    nu = next;
  }
}

static void link_nurb(Nurb *&head, Nurb *&tail, Nurb *nu)
{
  if (nu == nullptr) {
    return;
  }
  nu->next = nullptr;
  nu->prev = nullptr;
  if (head == nullptr) {
    head = tail = nu;
    return;
  }
  tail->next = nu;
  nu->prev = tail;
  tail = nu;
}

/**
 * A structured boundary sampled at the shared stations. The source is kept so
 * that a point between two stations is evaluated exactly, not interpolated.
 */
struct Poly3 {
  Vector<float3> p;
  /** Null for a straight segment from `a` to `b`. */
  const PatchSrc *src = nullptr;
  LoopEdge edge;
  bool reversed = false;
  float3 a = float3(0.0f);
  float3 b = float3(0.0f);

  int size() const
  {
    return int(p.size());
  }
};

static bool poly_eval(const Poly3 &poly, const float t, float r[3])
{
  const float s = poly.reversed ? (1.0f - t) : t;
  if (poly.src == nullptr) {
    interp_v3_v3v3(r, poly.a, poly.b, s);
    return true;
  }
  const float raw = poly.edge.flip ? (1.0f - s) : s;
  float d1[3], d2[3];
  return sample_raw(poly.src[poly.edge.src], poly.edge.side, raw, r, d1, d2);
}

/**
 * Append the span breaks of a boundary curve in (0, 1), in the parameter
 * #sample_curve_local uses. A polyline or vector handle corner can only sit on one.
 * \return the number of breaks appended.
 */
static int curve_span_breaks(const Nurb *nu, Vector<float> &r_breaks)
{
  if (nu == nullptr || nu->pntsu < 2) {
    return 0;
  }
  int count = 0;
  if (nu->type != CU_BEZIER && nu->type != CU_POLY && nu->bp != nullptr && nu->knotsu != nullptr &&
      nu->orderu >= 2 && nu->orderu <= nu->pntsu && nu->orderu < NURBS_MAX_ORDER)
  {
    float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
    BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
    const float span = umax - umin;
    if (span > 1.0e-12f) {
      float prev = 0.0f;
      for (int k = 0; k < KNOTSU(nu); k++) {
        const float t = (nu->knotsu[k] - umin) / span;
        if (t > prev + 1.0e-6f && t < 1.0f - 1.0e-6f) {
          r_breaks.append(t);
          prev = t;
          count++;
        }
      }
      return count;
    }
  }
  const int segs = nu->pntsu - 1;
  for (int k = 1; k < segs; k++) {
    r_breaks.append(float(k) / float(segs));
    count++;
  }
  return count;
}

/**
 * Stations shared by every structured boundary: #dense_sample_count for the
 * boundary with the most spans, with each span break snapped onto its nearest
 * station so polyline corners stay exact. The list is symmetric, so a reversed
 * boundary is sampled at the same stations and sheets pair matching parameters.
 */
static Vector<float> structured_stations(const PatchSrc *src, const Vector<LoopEdge> &loop)
{
  Vector<float> breaks;
  int spans = 1;
  for (const LoopEdge &edge : loop) {
    if (edge.generated || edge.src < 0) {
      continue;
    }
    spans = max_ii(spans, curve_span_breaks(src[edge.src].nu, breaks) + 1);
  }
  const int steps = bke::nurbs_fit::dense_sample_count(spans) - 1;
  Vector<float> ts(steps + 1);
  for (int i = 0; i <= steps; i++) {
    ts[i] = float(i) / float(steps);
  }
  for (const float brk : breaks) {
    const float h = min_ff(brk, 1.0f - brk);
    const int i = int(h * float(steps) + 0.5f);
    if (i <= 0 || 2 * i > steps || (2 * i == steps && h != 0.5f)) {
      continue;
    }
    ts[i] = h;
    ts[steps - i] = 1.0f - h;
  }
  return ts;
}

static Vector<float> uniform_params(const int n)
{
  Vector<float> params(n);
  for (int i = 0; i < n; i++) {
    params[i] = (n > 1) ? float(i) / float(n - 1) : 0.0f;
  }
  return params;
}

static bool sample_poly(const PatchSrc *src, const LoopEdge &edge, const Span<float> ts, Poly3 &out)
{
  if (edge.generated || edge.src < 0 || src == nullptr) {
    return false;
  }
  out.src = src;
  out.edge = edge;
  out.reversed = false;
  out.p.resize(ts.size());
  for (int i = 0; i < int(ts.size()); i++) {
    if (!poly_eval(out, ts[i], out.p[i])) {
      return false;
    }
  }
  return true;
}

static void reverse_poly(Poly3 &poly)
{
  std::reverse(poly.p.begin(), poly.p.end());
  poly.reversed = !poly.reversed;
}

static Nurb *grid_nurb(const float *xyz, const int nu, const int nv, const int order_u, const int order_v)
{
  const int ou = clamp_i(order_u, 2, std::min(nu, NURBS_MAX_ORDER));
  const int ov = clamp_i(order_v, 2, std::min(nv, NURBS_MAX_ORDER));
  Nurb *surf = ed_nurb_new_surface(nu, nv, short(ou), short(ov), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (surf == nullptr) {
    return nullptr;
  }
  for (int j = 0; j < nv; j++) {
    for (int i = 0; i < nu; i++) {
      copy_v3_v3(surf->bp[j * nu + i].vec, &xyz[(j * nu + i) * 3]);
      surf->bp[j * nu + i].vec[3] = 1.0f;
    }
  }
  return surf;
}

/**
 * Cubic fit of an exact sheet grid, one parameter per column and per row. The
 * grid stays (and a direction that does not fit keeps its rows) otherwise.
 */
static Nurb *fit_sheet(Nurb *grid, const Span<float> params_u, const Span<float> params_v)
{
  if (grid == nullptr) {
    return nullptr;
  }
  Vector<float3> pts;
  for (int i = 0; i < grid->pntsu * grid->pntsv; i++) {
    pts.append(float3(grid->bp[i].vec));
  }
  bke::nurbs_fit::FitStats stats_u, stats_v;
  Nurb *fit = bke::nurbs_fit::fit_surface(*grid,
                                          params_u,
                                          params_v,
                                          bke::nurbs_fit::default_order,
                                          bke::nurbs_fit::tolerance_from_points(pts),
                                          bke::nurbs_fit::max_fit_rows,
                                          &stats_u,
                                          &stats_v);
  if (fit == nullptr) {
    return grid;
  }
  if (stats_u.order > 0) {
    fit->resolu = short(bke::nurbs_fit::display_resolution(stats_u));
  }
  if (stats_v.order > 0) {
    fit->resolv = short(bke::nurbs_fit::display_resolution(stats_v));
  }
  BKE_nurb_free(grid);
  return fit;
}

/** Ruled sheet. V is a line, sampled densely so the fit can make it cubic. */
static Nurb *ruled_nurb(const Poly3 &a, const Poly3 &b, const Span<float> ts)
{
  const int n = a.size();
  const int nv = bke::nurbs_fit::dense_sample_count(1);
  const Vector<float> vs = uniform_params(nv);
  Vector<float> xyz(int64_t(n) * nv * 3, 0.0f);
  for (int j = 0; j < nv; j++) {
    for (int i = 0; i < n; i++) {
      interp_v3_v3v3(&xyz[(int64_t(j) * n + i) * 3], a.p[i], b.p[i], vs[j]);
    }
  }
  return fit_sheet(grid_nurb(xyz.data(), n, nv, 2, 2), ts, vs);
}

static bool orient_from_point(const Poly3 &edge, const float point[3], Poly3 &out)
{
  if (len_v3v3(edge.p[0], point) < 0.08f) {
    out = edge;
    return true;
  }
  if (len_v3v3(edge.p.last(), point) < 0.08f) {
    out = edge;
    reverse_poly(out);
    return true;
  }
  return false;
}

/** One sheet: U follows the two rails, V continues out through the side edges. */
static Nurb *fused_pair_nurb(const Poly3 &rail_a,
                             const Poly3 &rail_b,
                             const Poly3 *wing_a,
                             const Poly3 *wing_b,
                             const Span<float> ts)
{
  const int n = rail_a.size();
  const int na = (wing_a != nullptr) ? (n - 1) : 0;
  const int nb = (wing_b != nullptr) ? (n - 1) : 0;
  const int nv = na + n + nb;
  /* V runs through the wing blocks and the rail block, one parameter interval
   * each. The stations are symmetric, so the reversed wing A row `j` sits at `ts[j]`. */
  const float blocks = float(1 + int(wing_a != nullptr) + int(wing_b != nullptr));
  const float block_a = (wing_a != nullptr) ? 1.0f : 0.0f;
  Vector<float> xyz(int64_t(nv) * n * 3, 0.0f);
  Vector<float> vs(nv, 0.0f);
  auto put = [&](const int j, const int i, const float p[3]) {
    copy_v3_v3(&xyz[(int64_t(j) * n + i) * 3], p);
  };
  if (wing_a != nullptr) {
    for (int j = 0; j < n - 1; j++) {
      const int k = n - 1 - j;
      float off[3];
      sub_v3_v3v3(off, wing_a->p[k], wing_a->p[0]);
      for (int i = 0; i < n; i++) {
        float p[3];
        madd_v3_v3v3fl(p, rail_a.p[i], off, 1.0f - ts[i]);
        put(j, i, p);
      }
      vs[j] = ts[j] / blocks;
    }
  }
  const int ja = na;
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      float p[3];
      interp_v3_v3v3(p, rail_a.p[i], rail_b.p[i], ts[j]);
      put(ja + j, i, p);
    }
    vs[ja + j] = (block_a + ts[j]) / blocks;
  }
  if (wing_b != nullptr) {
    const int jb = ja + n;
    for (int j = 1; j < n; j++) {
      float off[3];
      sub_v3_v3v3(off, wing_b->p[j], wing_b->p[0]);
      for (int i = 0; i < n; i++) {
        float p[3];
        madd_v3_v3v3fl(p, rail_b.p[i], off, 1.0f - ts[i]);
        put(jb + j - 1, i, p);
      }
      vs[jb + j - 1] = (block_a + 1.0f + ts[j]) / blocks;
    }
  }
  vs.last() = 1.0f;
  return fit_sheet(grid_nurb(xyz.data(), n, nv, 2, 2), ts, vs);
}

static Nurb *parallelogram_nurb(const Poly3 &u_edge, const Poly3 &v_edge, const Span<float> ts)
{
  const int n = u_edge.size();
  Vector<float> xyz(int64_t(n) * n * 3, 0.0f);
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      float *p = &xyz[(int64_t(j) * n + i) * 3];
      p[0] = u_edge.p[i][0] + v_edge.p[j][0] - u_edge.p[0][0];
      p[1] = u_edge.p[i][1] + v_edge.p[j][1] - u_edge.p[0][1];
      p[2] = u_edge.p[i][2] + v_edge.p[j][2] - u_edge.p[0][2];
    }
  }
  return fit_sheet(grid_nurb(xyz.data(), n, n, 2, 2), ts, ts);
}

static void segment_poly(const float a[3], const float b[3], const Span<float> ts, Poly3 &out)
{
  out.src = nullptr;
  out.reversed = false;
  out.a = float3(a);
  out.b = float3(b);
  out.p.resize(ts.size());
  for (int i = 0; i < int(ts.size()); i++) {
    interp_v3_v3v3(out.p[i], a, b, ts[i]);
  }
}

static bool share_corner(const Poly3 &edge, const Poly3 &seg, Poly3 &edge_out, Poly3 &seg_out)
{
  const float *ep[2] = {edge.p[0], edge.p.last()};
  const float *sp[2] = {seg.p[0], seg.p.last()};
  float best = 0.08f;
  int ee = -1;
  int ss = -1;
  for (int e = 0; e < 2; e++) {
    for (int s = 0; s < 2; s++) {
      const float d = len_v3v3(ep[e], sp[s]);
      if (d < best) {
        best = d;
        ee = e;
        ss = s;
      }
    }
  }
  if (ee < 0) {
    return false;
  }
  edge_out = edge;
  seg_out = seg;
  if (ee == 1) {
    reverse_poly(edge_out);
  }
  if (ss == 1) {
    reverse_poly(seg_out);
  }
  return true;
}

/**
 * Coons sheet on a loop of more than four boundaries, split into four sides of
 * equal length. The arc length comes from the dense samples, the points are
 * evaluated exactly on the boundaries.
 */
static Nurb *coons_quarters(const Vector<Poly3> &items, const Span<float> ts)
{
  if (items.size() < 2) {
    return nullptr;
  }
  Vector<Poly3> chain = items;
  if (len_v3v3(chain.first().p[0], chain.last().p.last()) > 1.0e-4f) {
    Poly3 closing;
    segment_poly(chain.last().p.last(), chain.first().p[0], ts, closing);
    chain.append(closing);
  }
  const int n = int(ts.size());
  Vector<float> acc;
  acc.append(0.0f);
  for (const Poly3 &poly : chain) {
    for (int k = 1; k < n; k++) {
      acc.append(acc.last() + len_v3v3(poly.p[k - 1], poly.p[k]));
    }
  }
  const float total = acc.last();
  if (!(total > 1.0e-5f)) {
    return nullptr;
  }
  auto walk = [&](const float target, float out[3]) {
    const int steps = int(acc.size()) - 1;
    int seg = int(std::upper_bound(acc.begin(), acc.end(), target) - acc.begin()) - 1;
    seg = clamp_i(seg, 0, steps - 1);
    const float step = acc[seg + 1] - acc[seg];
    const float f = (step > 1.0e-12f) ? clamp_f((target - acc[seg]) / step, 0.0f, 1.0f) : 0.0f;
    const Poly3 &poly = chain[seg / (n - 1)];
    const int k = seg % (n - 1);
    if (!poly_eval(poly, ts[k] + f * (ts[k + 1] - ts[k]), out)) {
      interp_v3_v3v3(out, poly.p[k], poly.p[k + 1], f);
    }
  };
  Vector<float> side(int64_t(4) * n * 3, 0.0f);
  auto side_at = [&](const int s, const int i) -> float * {
    return &side[(int64_t(s) * n + i) * 3];
  };
  for (int s = 0; s < 4; s++) {
    for (int i = 0; i < n; i++) {
      const float d = total * (float(s) + float(i) / float(n - 1)) / 4.0f;
      walk(d, side_at(s, i));
    }
  }
  /* North and west run against the boundary walk so Coons corners meet. */
  for (const int s : {2, 3}) {
    for (int i = 0; i < n / 2; i++) {
      swap_v3_v3(side_at(s, i), side_at(s, n - 1 - i));
    }
  }
  const Vector<float> us = uniform_params(n);
  Vector<float> grid(int64_t(n) * n * 3, 0.0f);
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const float u = us[i];
      const float v = us[j];
      float *p = &grid[(int64_t(j) * n + i) * 3];
      const float *south = side_at(0, i);
      const float *north = side_at(2, i);
      const float *west = side_at(3, j);
      const float *east = side_at(1, j);
      for (int c = 0; c < 3; c++) {
        p[c] = (1.0f - v) * south[c] + v * north[c] + (1.0f - u) * west[c] + u * east[c];
        p[c] -= (1.0f - u) * (1.0f - v) * side_at(0, 0)[c];
        p[c] -= u * (1.0f - v) * side_at(0, n - 1)[c];
        p[c] -= (1.0f - u) * v * side_at(2, 0)[c];
        p[c] -= u * v * side_at(2, n - 1)[c];
      }
    }
  }
  return fit_sheet(grid_nurb(grid.data(), n, n, 2, 2), us, us);
}

static void order_polys(Vector<Poly3> &items)
{
  if (items.size() <= 1) {
    return;
  }
  Vector<Poly3> ordered;
  bool used[16] = {};
  ordered.append(items[0]);
  used[0] = true;
  for (int k = 1; k < int(items.size()); k++) {
    const float *tail = ordered.last().p.last();
    float best = 1.0e30f;
    int pick = -1;
    bool rev = false;
    for (int i = 0; i < int(items.size()); i++) {
      if (used[i]) {
        continue;
      }
      const float d0 = len_v3v3(tail, items[i].p[0]);
      const float d1 = len_v3v3(tail, items[i].p.last());
      if (d0 < best) {
        best = d0;
        pick = i;
        rev = false;
      }
      if (d1 < best) {
        best = d1;
        pick = i;
        rev = true;
      }
    }
    if (pick < 0) {
      break;
    }
    used[pick] = true;
    Poly3 next = items[pick];
    if (rev) {
      reverse_poly(next);
    }
    ordered.append(next);
  }
  items = ordered;
}

/** The exact Coons grid at the stations. The caller checks its boundary before the fit. */
static Nurb *coons_sides(const Poly3 side_in[4], const Span<float> ts)
{
  Poly3 side[4] = {side_in[0], side_in[1], side_in[2], side_in[3]};
  reverse_poly(side[2]);
  reverse_poly(side[3]);
  const int n = side[0].size();
  Vector<float> grid(int64_t(n) * n * 3, 0.0f);
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const float u = ts[i];
      const float v = ts[j];
      float *p = &grid[(int64_t(j) * n + i) * 3];
      for (int c = 0; c < 3; c++) {
        p[c] = (1.0f - v) * side[0].p[i][c] + v * side[2].p[i][c] + (1.0f - u) * side[3].p[j][c] +
               u * side[1].p[j][c];
        p[c] -= (1.0f - u) * (1.0f - v) * side[0].p[0][c];
        p[c] -= u * (1.0f - v) * side[0].p[n - 1][c];
        p[c] -= (1.0f - u) * v * side[2].p[0][c];
        p[c] -= u * v * side[2].p[n - 1][c];
      }
    }
  }
  return grid_nurb(grid.data(), n, n, 2, 2);
}

static float boundary_gap(const Nurb *nu, const Vector<Poly3> &items)
{
  if (nu == nullptr || nu->bp == nullptr) {
    return 1.0e30f;
  }
  float worst = 0.0f;
  const int nu_count = nu->pntsu;
  const int nv_count = nu->pntsv;
  for (const Poly3 &item : items) {
    for (int k = 0; k < item.size(); k++) {
      float best = 1.0e30f;
      auto check = [&](const int i, const int j) {
        best = min_ff(best, len_v3v3(item.p[k], nu->bp[j * nu_count + i].vec));
      };
      for (int i = 0; i < nu_count; i++) {
        check(i, 0);
        check(i, nv_count - 1);
      }
      for (int j = 0; j < nv_count; j++) {
        check(0, j);
        check(nu_count - 1, j);
      }
      worst = max_ff(worst, best);
    }
  }
  return worst;
}

/** Open chain stays in order. A closed Coons quad would reverse the later edges and fold. */
static Nurb *open_chain_nurb(const Vector<Poly3> &items, const Span<float> ts)
{
  Vector<float> chain;
  Vector<float> us;
  const float pieces = float(std::max(int(items.size()), 1));
  for (int i = 0; i < int(items.size()); i++) {
    const int begin = (i == 0) ? 0 : 1;
    for (int k = begin; k < items[i].size(); k++) {
      chain.append(items[i].p[k][0]);
      chain.append(items[i].p[k][1]);
      chain.append(items[i].p[k][2]);
      us.append((float(i) + ts[k]) / pieces);
    }
  }
  const int nu = int(chain.size()) / 3;
  if (nu < 2) {
    return nullptr;
  }
  us.last() = 1.0f;
  /* V rules from the chain to the chord between its ends. */
  const int nv = bke::nurbs_fit::dense_sample_count(1);
  const Vector<float> vs = uniform_params(nv);
  Vector<float> xyz(int64_t(nu) * nv * 3, 0.0f);
  for (int i = 0; i < nu; i++) {
    float line[3];
    interp_v3_v3v3(line, &chain[0], &chain[(nu - 1) * 3], us[i]);
    for (int j = 0; j < nv; j++) {
      interp_v3_v3v3(&xyz[(int64_t(j) * nu + i) * 3], &chain[i * 3], line, vs[j]);
    }
  }
  return fit_sheet(grid_nurb(xyz.data(), nu, nv, 2, 2), us, vs);
}

static Nurb *uv_from_boundaries(Vector<Poly3> items, const Span<float> ts)
{
  order_polys(items);
  const int n = int(items.size());
  if (n < 2) {
    return nullptr;
  }
  if (n == 2) {
    return ruled_nurb(items[0], items[1], ts);
  }
  if (n == 3 || n == 4) {
    Poly3 side[4];
    for (int i = 0; i < n; i++) {
      side[i] = items[i];
    }
    if (n == 3) {
      segment_poly(items[2].p.last(), items[0].p[0], ts, side[3]);
    }
    Nurb *sheet = coons_sides(side, ts);
    if (sheet != nullptr && boundary_gap(sheet, items) < 0.2f) {
      return fit_sheet(sheet, ts, ts);
    }
    if (sheet != nullptr) {
      BKE_nurb_free(sheet);
    }
    return open_chain_nurb(items, ts);
  }
  return coons_quarters(items, ts);
}

/**
 * Curve boundaries are rebuilt as UV sheets of opposite pairs, V outgrowths
 * from the shared corners, and one Coons sheet on those V edges.
 */
/** Every curve of the loop starts where the one before it ends, and the last closes onto the first. */
static bool curves_close_ring(const PatchSrc *src, const Vector<LoopEdge> &loop)
{
  const int m = int(loop.size());
  if (m < 3) {
    return false;
  }
  float total = 0.0f;
  for (const LoopEdge &edge : loop) {
    total += edge.length;
  }
  const float tol = max_ff(1.0e-3f * total, 1.0e-5f);
  for (int i = 0; i < m; i++) {
    float a[3], b[3], ta[3], tb[3];
    if (!loop_end_point(src, loop[i], true, a, ta) ||
        !loop_end_point(src, loop[(i + 1) % m], false, b, tb) || len_v3v3(a, b) > tol)
    {
      return false;
    }
  }
  return true;
}

static Nurb *solve_structured_curves(const PatchSrc *src,
                                     const Vector<LoopEdge> &loop,
                                     PatchStats &stats,
                                     const char **r_err)
{
  const int m = int(loop.size());
  if (m < 2 || m > 16) {
    *r_err = "Select two to sixteen boundary curves";
    return nullptr;
  }
  /* Every boundary at the same dense stations, so the sheets below pair them
   * point for point and the fits see exact samples. */
  const Vector<float> ts = structured_stations(src, loop);
  Poly3 poly[16];
  for (int i = 0; i < m; i++) {
    if (!sample_poly(src, loop[i], ts, poly[i])) {
      *r_err = "Could not evaluate a boundary curve";
      return nullptr;
    }
  }
  struct PairCand {
    int a;
    int b;
    float score;
  };
  Vector<PairCand> cands;
  auto consider = [&](const int a, const int b) {
    const float es = len_v3v3(poly[a].p.last(), poly[b].p[0]);
    const float se = len_v3v3(poly[a].p[0], poly[b].p.last());
    const float ss = len_v3v3(poly[a].p[0], poly[b].p[0]);
    const float ee = len_v3v3(poly[a].p.last(), poly[b].p.last());
    /* Same-face corners already meet. Do not turn those into a U sheet. */
    if (es < 0.05f) {
      return;
    }
    const float len_a = len_v3v3(poly[a].p[0], poly[a].p.last());
    const float len_b = len_v3v3(poly[b].p[0], poly[b].p.last());
    const float reach = min_ff(len_a, len_b);
    auto gaps_ok = [&](const float g0, const float g1) {
      if (g0 < 0.05f || g1 < 0.05f) {
        return false;
      }
      const float glen = max_ff(g0, g1);
      const float gmin = min_ff(g0, g1);
      if (glen > 1.6f * max_ff(reach, 1.0e-4f)) {
        return false;
      }
      if (glen / gmin > 3.1f) {
        return false;
      }
      return true;
    };
    const bool anti_ok = gaps_ok(es, se);
    const bool para_ok = gaps_ok(ss, ee);
    const float anti = es + se;
    const float para = ss + ee;
    if (anti <= para) {
      if (!anti_ok) {
        return;
      }
      cands.append({a, b, anti});
    }
    else if (para_ok) {
      cands.append({a, b, para});
    }
  };
  for (int i = 0; i < m - 1; i++) {
    consider(i, i + 1);
  }
  if (m > 2) {
    consider(m - 1, 0);
  }
  std::sort(cands.begin(), cands.end(), [](const PairCand &a, const PairCand &b) {
    return a.score < b.score;
  });
  int partner[16];
  bool paired[16] = {};
  for (int i = 0; i < 16; i++) {
    partner[i] = -1;
  }
  for (const PairCand &cand : cands) {
    if (paired[cand.a] || paired[cand.b]) {
      continue;
    }
    paired[cand.a] = paired[cand.b] = true;
    partner[cand.a] = cand.b;
  }

  struct SheetEnd {
    Poly3 seg;
    float mid[3];
  };
  Vector<SheetEnd> ends;
  Vector<Poly3> saved_a;
  Vector<Poly3> saved_b;
  Nurb *head = nullptr;
  Nurb *tail = nullptr;
  int pairs = 0;
  float acc[3] = {0.0f, 0.0f, 0.0f};
  int nacc = 0;
  for (int i = 0; i < m; i++) {
    for (int k = 0; k < poly[i].size(); k++) {
      add_v3_v3(acc, poly[i].p[k]);
      nacc++;
    }
  }
  float centroid[3];
  copy_v3_v3(centroid, acc);
  if (nacc > 0) {
    mul_v3_fl(centroid, 1.0f / float(nacc));
  }

  for (int i = 0; i < m; i++) {
    if (partner[i] < 0) {
      continue;
    }
    Poly3 b = poly[partner[i]];
    if (len_v3v3(poly[i].p[0], b.p[0]) > len_v3v3(poly[i].p[0], b.p.last())) {
      reverse_poly(b);
    }
    Nurb *sheet = ruled_nurb(poly[i], b, ts);
    if (sheet == nullptr) {
      free_nurb_chain(head);
      *r_err = "Could not build an opposite-edge sheet";
      return nullptr;
    }
    link_nurb(head, tail, sheet);
    pairs++;
    saved_a.append(poly[i]);
    saved_b.append(b);
    SheetEnd end0, end1;
    segment_poly(poly[i].p[0], b.p[0], ts, end0.seg);
    segment_poly(poly[i].p.last(), b.p.last(), ts, end1.seg);
    mid_v3_v3v3(end0.mid, poly[i].p[0], b.p[0]);
    mid_v3_v3v3(end1.mid, poly[i].p.last(), b.p.last());
    ends.append(end0);
    ends.append(end1);
  }

  if (pairs == 0 && m == 2) {
    Poly3 u = poly[0];
    Poly3 v = poly[1];
    const float d_end = len_v3v3(u.p.last(), v.p[0]);
    const float d_start = len_v3v3(u.p[0], v.p.last());
    const float d_uu = len_v3v3(u.p[0], v.p[0]);
    if (d_uu <= d_end && d_uu <= d_start) {
      /* Both already leave the shared corner. */
    }
    else if (d_end <= d_start) {
      reverse_poly(u);
    }
    else {
      reverse_poly(v);
    }
    Nurb *sheet = parallelogram_nurb(u, v, ts);
    if (sheet == nullptr) {
      *r_err = "Could not build the corner sheet";
      return nullptr;
    }
    stats.g0 = 0.0f;
    stats.g1 = 0.0f;
    stats.trim_edges = m;
    stats.free_arcs = 0;
    return sheet;
  }

  if (pairs == 1) {
    free_nurb_chain(head);
    Poly3 wing_a, wing_b;
    bool has_a = false;
    bool has_b = false;
    for (int i = 0; i < m; i++) {
      if (paired[i]) {
        continue;
      }
      Poly3 oriented;
      if (!has_a && orient_from_point(poly[i], saved_a[0].p[0], oriented)) {
        wing_a = oriented;
        has_a = true;
      }
      else if (!has_b && orient_from_point(poly[i], saved_b[0].p[0], oriented)) {
        wing_b = oriented;
        has_b = true;
      }
    }
    Nurb *fused = fused_pair_nurb(
        saved_a[0], saved_b[0], has_a ? &wing_a : nullptr, has_b ? &wing_b : nullptr, ts);
    if (fused == nullptr) {
      *r_err = "Could not fuse the side edges into the opposite-edge sheet";
      return nullptr;
    }
    stats.g0 = 0.0f;
    stats.g1 = 0.0f;
    stats.trim_edges = m;
    stats.free_arcs = 1;
    return fused;
  }

  if (pairs < 2) {
    for (int i = 0; i < m; i++) {
      if (paired[i]) {
        continue;
      }
      float best = 1.0e30f;
      int pick = -1;
      Poly3 edge_o, seg_o;
      Poly3 best_edge, best_seg;
      for (int e = 0; e < int(ends.size()); e++) {
        if (!share_corner(poly[i], ends[e].seg, edge_o, seg_o)) {
          continue;
        }
        const float d = len_v3v3(edge_o.p[0], seg_o.p[0]);
        if (d < best) {
          best = d;
          pick = e;
          best_edge = edge_o;
          best_seg = seg_o;
        }
      }
      if (pick < 0) {
        continue;
      }
      Nurb *cap = parallelogram_nurb(best_seg, best_edge, ts);
      if (cap == nullptr) {
        free_nurb_chain(head);
        *r_err = "Could not attach a side edge";
        return nullptr;
      }
      link_nurb(head, tail, cap);
    }
  }
  else {
    auto touches = [&](const Poly3 &seg, const int edge) {
      Poly3 a, b;
      return share_corner(poly[edge], seg, a, b);
    };
    bool v_touch[16] = {};
    Vector<Poly3> boundary;
    for (int p = 0; p < pairs; p++) {
      const SheetEnd &e0 = ends[p * 2];
      const SheetEnd &e1 = ends[p * 2 + 1];
      bool t0 = false;
      bool t1 = false;
      for (int i = 0; i < m; i++) {
        if (paired[i]) {
          continue;
        }
        t0 = t0 || touches(e0.seg, i);
        t1 = t1 || touches(e1.seg, i);
      }
      const bool take0 = (t0 != t1) ? t0 : (len_v3v3(e0.mid, centroid) <= len_v3v3(e1.mid, centroid));
      boundary.append(take0 ? e0.seg : e1.seg);
      for (int i = 0; i < m; i++) {
        if (!paired[i] && touches(take0 ? e0.seg : e1.seg, i)) {
          v_touch[i] = true;
        }
      }
    }
    for (int i = 0; i < m; i++) {
      if (paired[i]) {
        continue;
      }
      if (v_touch[i]) {
        boundary.append(poly[i]);
        continue;
      }
      float best = 1.0e30f;
      int pick = -1;
      Poly3 edge_o, seg_o, best_edge, best_seg;
      for (int e = 0; e < int(ends.size()); e++) {
        if (!share_corner(poly[i], ends[e].seg, edge_o, seg_o)) {
          continue;
        }
        const float d = len_v3v3(edge_o.p[0], seg_o.p[0]);
        if (d < best) {
          best = d;
          pick = e;
          best_edge = edge_o;
          best_seg = seg_o;
        }
      }
      if (pick < 0) {
        boundary.append(poly[i]);
        continue;
      }
      Nurb *cap = parallelogram_nurb(best_seg, best_edge, ts);
      if (cap == nullptr) {
        free_nurb_chain(head);
        *r_err = "Could not attach a side edge";
        return nullptr;
      }
      link_nurb(head, tail, cap);
    }
    Nurb *joined = uv_from_boundaries(boundary, ts);
    if (joined == nullptr) {
      free_nurb_chain(head);
      *r_err = "Could not join the V edges into a UV sheet";
      return nullptr;
    }
    link_nurb(head, tail, joined);
  }

  if (head == nullptr) {
    *r_err = "Could not build the structured patch";
    return nullptr;
  }
  stats.g0 = 0.0f;
  stats.g1 = 0.0f;
  stats.trim_edges = m;
  stats.free_arcs = pairs;
  return head;
}

static Nurb *solve_trimmed_hole(const PatchSrc *src,
                                const Vector<LoopEdge> &loop,
                                const float total,
                                const int degree_in,
                                const int points_u_in,
                                const int points_v_in,
                                const float tangent_scale,
                                const Vector<PatchPoint> &points,
                                PatchNotes &notes,
                                PatchStats &stats,
                                const char **r_err)
{
  if (src == nullptr || loop.size() < 3 || !(total > 1.0e-6f)) {
    *r_err = "The opening does not have a closed boundary";
    return nullptr;
  }
  const int m = int(loop.size());
  const int degree = clamp_i(degree_in, 2, 5);
  const int order = degree + 1;
  const int pu = clamp_i(points_u_in, order, 16);
  const int pv = clamp_i(points_v_in, order, 16);
  float hole[3];
  zero_v3(hole);
  int nh = 0;
  for (const LoopEdge &edge : loop) {
    float p[3], travel[3];
    if (!loop_end_point(src, edge, false, p, travel)) {
      continue;
    }
    add_v3_v3(hole, p);
    nh++;
  }
  if (nh < 3) {
    *r_err = "Could not evaluate the opening";
    return nullptr;
  }
  mul_v3_fl(hole, 1.0f / float(nh));

  const float uv_radius = 0.32f;
  Vector<float> uv(int64_t(m) * 2, 0.0f);
  for (int i = 0; i < m; i++) {
    const float theta = 6.2831853f * loop[i].start / total;
    uv[int64_t(i) * 2 + 0] = 0.5f + uv_radius * cosf(theta);
    uv[int64_t(i) * 2 + 1] = 0.5f + uv_radius * sinf(theta);
  }
  const CornerUV rails = corner_layout(src, loop);

  Nurb *nu = ed_nurb_new_surface(pu, pv, short(order), short(order), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    *r_err = "Could not allocate the patch";
    return nullptr;
  }
  normalize_knots(nu->knotsu, KNOTSU(nu), degree);
  normalize_knots(nu->knotsv, KNOTSV(nu), degree);
  nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
  nu->flagv = eNurbKnotFlag(int(nu->flagv) | int(CU_NURB_CUSTOM));

  Vector<BoundSample> samples;
  for (int e = 0; e < m; e++) {
    const LoopEdge &edge = loop[e];
    const int cont = (edge.generated || edge.src < 0) ? 0 : src[edge.src].continuity;
    const float *uv0 = &uv[int64_t(e) * 2];
    const float *uv1 = &uv[int64_t((e + 1) % m) * 2];
    const float ts[] = {0.0f, 0.02f, 0.06f, 0.18f, 0.4f, 0.6f, 0.82f, 0.94f, 0.98f, 1.0f};
    for (int i = 0; i < int(sizeof(ts) / sizeof(ts[0])); i++) {
      const float t = ts[i];
      const float dist = edge.start + edge.length * t;
      const float s = 4.0f * dist / total;
      float p[3], d1[3], d2[3];
      if (!sample_loop(src, loop, total, s, p, d1, d2)) {
        continue;
      }
      float uvt[2];
      float tang[2];
      if (rails.ok && corner_uv_at(src, rails, loop, e, t, uvt[0], uvt[1])) {
        float u2, v2;
        const float t2 = (t < 0.98f) ? (t + 0.02f) : (t - 0.02f);
        const float sign = (t < 0.98f) ? 1.0f : -1.0f;
        if (!corner_uv_at(src, rails, loop, e, t2, u2, v2)) {
          u2 = uvt[0];
          v2 = uvt[1];
        }
        tang[0] = sign * (u2 - uvt[0]);
        tang[1] = sign * (v2 - uvt[1]);
      }
      else {
        interp_v2_v2v2(uvt, uv0, uv1, t);
        tang[0] = uv1[0] - uv0[0];
        tang[1] = uv1[1] - uv0[1];
      }
      float inward[2] = {-tang[1], tang[0]};
      float center[2] = {0.5f - uvt[0], 0.5f - uvt[1]};
      if (inward[0] * center[0] + inward[1] * center[1] < 0.0f) {
        inward[0] = -inward[0];
        inward[1] = -inward[1];
      }
      const float ilen = len_v2(inward);
      if (ilen > 1.0e-8f) {
        mul_v2_fl(inward, 1.0f / ilen);
      }
      const bool corner = t < 0.08f || t > 0.92f;
      if (cont >= 1 && !corner) {
        float into[3];
        sub_v3_v3v3(into, hole, p);
        if (dot_v3v3(d1, into) < 0.0f) {
          negate_v3(d1);
        }
        const float td = len_v3(d1);
        /* Per unit of UV, not divided by the small UV radius. That division
         * asked the surface to cross the opening in one short parameter step. */
        const float speed = tangent_scale * 0.35f * max_ff(len_v3(into), 1.0e-3f);
        const float lambda = (td > 1.0e-6f) ? (speed / td) : 0.0f;
        mul_v3_fl(d1, lambda);
        mul_v3_fl(d2, lambda * lambda);
        const float d2len = len_v3(d2);
        if (d2len > speed && d2len > 1.0e-8f) {
          mul_v3_fl(d2, speed / d2len);
        }
      }
      BoundSample sample;
      sample.u = uvt[0];
      sample.v = uvt[1];
      copy_v3_v3(sample.pos, p);
      copy_v3_v3(sample.deriv, d1);
      copy_v3_v3(sample.deriv2, d2);
      sample.continuity = corner ? 0 : cont;
      sample.penalty = corner ? 8.0f : 1.0f;
      sample.eta[0] = inward[0];
      sample.eta[1] = inward[1];
      samples.append(sample);
    }
  }
  if (samples.size() < 6) {
    BKE_nurb_free(nu);
    *r_err = "Could not sample the opening boundary";
    return nullptr;
  }

  for (int j = 0; j < pv; j++) {
    const float v = greville01(nu->knotsv, j, degree);
    for (int i = 0; i < pu; i++) {
      const float u = greville01(nu->knotsu, i, degree);
      float acc[3] = {0.0f, 0.0f, 0.0f};
      float wsum = 0.0f;
      for (const BoundSample &sample : samples) {
        const float du = u - sample.u;
        const float dv = v - sample.v;
        const float w = 1.0f / (du * du + dv * dv + 0.002f);
        madd_v3_v3fl(acc, sample.pos, w);
        wsum += w;
      }
      float *p = nu->bp[j * pu + i].vec;
      if (wsum > 1.0e-8f) {
        copy_v3_v3(p, acc);
        mul_v3_fl(p, 1.0f / wsum);
      }
      else {
        copy_v3_v3(p, hole);
      }
      p[3] = 1.0f;
    }
  }

  add_point_samples(nu, points, samples);

  Vector<float> shepard;
  copy_points(nu, shepard);
  float smin[3] = {1.0e30f, 1.0e30f, 1.0e30f};
  float smax[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  for (const BoundSample &sample : samples) {
    for (int c = 0; c < 3; c++) {
      smin[c] = min_ff(smin[c], sample.pos[c]);
      smax[c] = max_ff(smax[c], sample.pos[c]);
    }
  }
  float sample_span = 0.0f;
  for (int c = 0; c < 3; c++) {
    sample_span = max_ff(sample_span, smax[c] - smin[c]);
  }

  const int n = pu * pv;
  Vector<double> Gu0(int64_t(pu) * pu, 0.0);
  Vector<double> Gu1(int64_t(pu) * pu, 0.0);
  Vector<double> Gu2(int64_t(pu) * pu, 0.0);
  Vector<double> Gv0(int64_t(pv) * pv, 0.0);
  Vector<double> Gv1(int64_t(pv) * pv, 0.0);
  Vector<double> Gv2(int64_t(pv) * pv, 0.0);
  Vector<double> A(int64_t(n) * n, 0.0);
  Vector<double> rhs0(n, 0.0), rhs1(n, 0.0), rhs2(n, 0.0);
  bool solved = integrate_gram(nu->knotsu, pu, order, Gu0.data(), Gu1.data(), Gu2.data()) &&
                integrate_gram(nu->knotsv, pv, order, Gv0.data(), Gv1.data(), Gv2.data());
  if (solved) {
    for (int j = 0; j < pv; j++) {
      for (int i = 0; i < pu; i++) {
        for (int l = 0; l < pv; l++) {
          for (int k = 0; k < pu; k++) {
            const double plate = energy_coeff(Gu0.data(), Gu1.data(), Gu2.data(), Gv0.data(), Gv1.data(),
                                               Gv2.data(), pu, pv, i, j, k, l);
            if (plate != 0.0) {
              A[(j * pu + i) * n + (l * pu + k)] += plate;
            }
          }
        }
      }
    }
    double energy_scale = 0.0;
    for (int i = 0; i < n; i++) {
      energy_scale = std::max(energy_scale, A[int64_t(i) * n + i]);
    }
    if (!(energy_scale > 1.0)) {
      energy_scale = 1.0;
    }
    for (int i = 0; i < n * n; i++) {
      A[i] /= energy_scale;
    }
    const double w_pos = 1.0e6;
    const double w_d1 = 8.0;
    const double w_d2 = 0.0;
    for (const BoundSample &sample : samples) {
      const BasisTerms b = basis_terms(nu, sample.u, sample.v);
      if (!b.ok) {
        continue;
      }
      accum_penalty(A.data(), rhs0.data(), rhs1.data(), rhs2.data(), n, b, b.c0,
                    w_pos * double(max_ff(sample.penalty, 1.0f)), sample.pos);
      if (sample.continuity >= 1 && len_v2(sample.eta) > 1.0e-6f) {
        float coeff[100];
        for (int a = 0; a < b.n; a++) {
          coeff[a] = sample.eta[0] * b.cdu[a] + sample.eta[1] * b.cdv[a];
        }
        accum_penalty(A.data(), rhs0.data(), rhs1.data(), rhs2.data(), n, b, coeff, w_d1, sample.deriv);
      }
      if (sample.continuity >= 2 && len_v2(sample.eta) > 1.0e-6f) {
        float coeff[100];
        const float a = sample.eta[0];
        const float c = sample.eta[1];
        for (int k = 0; k < b.n; k++) {
          coeff[k] = a * a * b.cduu[k] + 2.0f * a * c * b.cduv[k] + c * c * b.cdvv[k];
        }
        accum_penalty(A.data(), rhs0.data(), rhs1.data(), rhs2.data(), n, b, coeff, w_d2, sample.deriv2);
      }
    }
    const double w_anchor = 200.0;
    for (int i = 0; i < n; i++) {
      A[int64_t(i) * n + i] += w_anchor;
      rhs0[i] += w_anchor * double(nu->bp[i].vec[0]);
      rhs1[i] += w_anchor * double(nu->bp[i].vec[1]);
      rhs2[i] += w_anchor * double(nu->bp[i].vec[2]);
    }
    double scale = 0.0;
    for (int i = 0; i < n; i++) {
      scale = std::max(scale, A[int64_t(i) * n + i]);
    }
    const double ridge = 1.0e-8 * std::max(scale, 1.0);
    for (int i = 0; i < n; i++) {
      A[int64_t(i) * n + i] += ridge;
    }
    Vector<double> L(int64_t(n) * n, 0.0);
    Vector<double> x0(n, 0.0), x1(n, 0.0), x2(n, 0.0);
    if (!cholesky_factor(A.data(), n, L.data())) {
      notes.singular = true;
      solved = false;
    }
    else {
      cholesky_solve(L.data(), n, rhs0.data(), x0.data());
      cholesky_solve(L.data(), n, rhs1.data(), x1.data());
      cholesky_solve(L.data(), n, rhs2.data(), x2.data());
      for (int i = 0; i < n; i++) {
        if (!std::isfinite(x0[i]) || !std::isfinite(x1[i]) || !std::isfinite(x2[i])) {
          notes.singular = true;
          solved = false;
          break;
        }
      }
      if (solved) {
        float cmin[3] = {1.0e30f, 1.0e30f, 1.0e30f};
        float cmax[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
        for (int i = 0; i < n; i++) {
          const float p[3] = {float(x0[i]), float(x1[i]), float(x2[i])};
          for (int c = 0; c < 3; c++) {
            cmin[c] = min_ff(cmin[c], p[c]);
            cmax[c] = max_ff(cmax[c], p[c]);
          }
        }
        float control_span = 0.0f;
        for (int c = 0; c < 3; c++) {
          control_span = max_ff(control_span, cmax[c] - cmin[c]);
        }
        if (control_span > max_ff(sample_span, 1.0e-3f) * 3.0f) {
          write_points(nu, shepard);
          notes.singular = true;
        }
        else {
          for (int i = 0; i < n; i++) {
            nu->bp[i].vec[0] = float(x0[i]);
            nu->bp[i].vec[1] = float(x1[i]);
            nu->bp[i].vec[2] = float(x2[i]);
            nu->bp[i].vec[3] = 1.0f;
          }
        }
      }
    }
  }
  else {
    notes.singular = true;
  }
  (void)solved;

  NurbTrim *nt = MEM_callocN<NurbTrim>("HoleTrim");
  BLI_listbase_clear(&nt->nurb_list);
  nt->type = CU_TRIM_EXTERIOR;
  nt->parent_nurb = nu;
  for (int e = 0; e < m; e++) {
    float ua = 0.0f, va = 0.0f, ub = 0.0f, vb = 0.0f;
    const bool laid = rails.ok && corner_uv_at(src, rails, loop, e, 0.0f, ua, va) &&
                      corner_uv_at(src, rails, loop, e, 1.0f, ub, vb);
    const float *uv0 = &uv[int64_t(e) * 2];
    const float *uv1 = &uv[int64_t((e + 1) % m) * 2];
    /* The same edge map the boundary samples used, bulge included, at dense stations. */
    const int steps = bke::nurbs_fit::dense_sample_count(1) - 1;
    Vector<float3> pts;
    Vector<float> params;
    for (int i = 0; i <= steps; i++) {
      const float t = float(i) / float(steps);
      float u = 0.0f, v = 0.0f;
      if (!laid) {
        u = (1.0f - t) * uv0[0] + t * uv1[0];
        v = (1.0f - t) * uv0[1] + t * uv1[1];
      }
      else if (!corner_uv_at(src, rails, loop, e, t, u, v)) {
        u = (1.0f - t) * ua + t * ub;
        v = (1.0f - t) * va + t * vb;
      }
      pts.append(float3(u, v, 0.0f));
      params.append(t);
    }
    Nurb *cnu = trim_edge_curve(pts, params);
    if (cnu != nullptr) {
      BLI_addtail(&nt->nurb_list, cnu);
    }
  }
  BLI_addtail(&nu->trims, nt);
  stats.trim_edges = m;

  stats.g0 = 0.0f;
  stats.g1 = 0.0f;
  for (const BoundSample &sample : samples) {
    const BasisTerms b = basis_terms(nu, sample.u, sample.v);
    if (!b.ok) {
      continue;
    }
    float p[3];
    eval_sample(nu, b, b.c0, p);
    stats.g0 = max_ff(stats.g0, len_v3v3(p, sample.pos));
    if (sample.continuity >= 1 && len_v3(sample.deriv) > 1.0e-6f && len_v2(sample.eta) > 1.0e-6f) {
      float coeff[100];
      for (int a = 0; a < b.n; a++) {
        coeff[a] = sample.eta[0] * b.cdu[a] + sample.eta[1] * b.cdv[a];
      }
      float d[3];
      eval_sample(nu, b, coeff, d);
      if (len_v3(d) > 1.0e-6f) {
        const float ang = angle_v3v3(d, sample.deriv);
        if (std::isfinite(ang)) {
          stats.g1 = max_ff(stats.g1, ang);
        }
      }
    }
  }
  return nu;
}

/**
 * The loop is four surface edges, each ending where the next begins, within the gap
 * #insert_free_arcs bridges: a plain four-sided opening.
 */
static bool loop_closes_quad(const PatchSrc *src, const Vector<LoopEdge> &loop)
{
  if (loop.size() != 4) {
    return false;
  }
  float mean = 0.0f;
  for (const LoopEdge &edge : loop) {
    if (edge.generated || edge.src < 0 || src[edge.src].curve || edge.side < 0 || edge.side > 3) {
      return false;
    }
    mean += edge.length * 0.25f;
  }
  const float gap_min = max_ff(1.0e-4f, 0.02f * max_ff(mean, 1.0e-4f));
  for (int i = 0; i < 4; i++) {
    float a[3], b[3], leave[3], enter[3];
    if (!loop_end_point(src, loop[i], true, a, leave) ||
        !loop_end_point(src, loop[(i + 1) % 4], false, b, enter) || len_v3v3(a, b) > gap_min)
    {
      return false;
    }
  }
  return true;
}

/* -------------------------------------------------------------------- */
/** \name One trimmed surface over a loop of any number of sides
 *
 * One rectangular cubic B-spline surface over
 * the hole, the hole's boundary a trim inside its domain, and the surface the smoothest one (thin
 * plate energy) that meets the boundary. The domain is the projection of the loop onto its plane,
 * with a margin, so the boundary does not have to follow the domain's four sides. The boundary is
 * held by hard linear constraints (Lagrange multipliers): the position at stations along it, and
 * at a G1 side the tangent plane of the face across it; between the stations a least-squares
 * term keeps it close. Knots are added until the whole boundary is within the tolerance.
 * \{ */

struct HoleStation {
  float3 p;
  /** Normal of the face across the seam; set only at a G1 station. */
  float3 n;
  bool g1 = false;
  /** The first station of a loop edge: where two sides meet. */
  bool corner = false;
  int edge = 0;
  /** Where it is along its loop edge, 0 to 1. */
  float t = 0.0f;
  /** Its share of the loop length. */
  float w = 0.0f;
  float2 q;
};

/** A point of loop edge \a edge at \a t (0 to 1 along the loop), and the cross derivative there. */
static bool loop_edge_point(const PatchSrc *src, const LoopEdge &edge, const float t, float p[3], float d1[3])
{
  float d2[3];
  if (edge.generated || edge.src < 0) {
    const float u = 1.0f - t;
    for (int c = 0; c < 3; c++) {
      p[c] = u * u * edge.bez[0][c] + 2.0f * u * t * edge.bez[1][c] + t * t * edge.bez[2][c];
    }
    zero_v3(d1);
    return true;
  }
  return sample_raw(src[edge.src], edge.side, edge.flip ? (1.0f - t) : t, p, d1, d2);
}

/** The loop sampled evenly by length; each loop edge starts with a station on its first point. */
static bool hole_stations(const PatchSrc *src, const Vector<LoopEdge> &loop, Vector<HoleStation> &st)
{
  float total = 0.0f;
  for (const LoopEdge &edge : loop) {
    total += edge.length;
  }
  if (!(total > 1.0e-7f)) {
    return false;
  }
  for (int e = 0; e < loop.size(); e++) {
    const LoopEdge &edge = loop[e];
    const bool smooth = !edge.generated && edge.src >= 0 && !src[edge.src].curve &&
                        src[edge.src].continuity > 0;
    const int count = std::max(6, int(ceilf(240.0f * edge.length / total)));
    for (int i = 0; i < count; i++) {
      const float t = float(i) / float(count);
      HoleStation s;
      float p[3], d1[3];
      if (!loop_edge_point(src, edge, t, p, d1)) {
        return false;
      }
      s.p = float3(p);
      s.edge = e;
      s.t = t;
      s.corner = i == 0;
      if (smooth && math::length(float3(d1)) > 1.0e-8f) {
        float a[3], b[3], da[3], db[3];
        loop_edge_point(src, edge, std::max(t - 0.01f, 0.0f), a, da);
        loop_edge_point(src, edge, std::min(t + 0.01f, 1.0f), b, db);
        const float3 nrm = math::cross(float3(b) - float3(a), float3(d1));
        if (math::length(nrm) > 1.0e-10f) {
          s.n = math::normalize(nrm);
          s.g1 = true;
        }
      }
      st.append(s);
    }
  }
  const int ns = int(st.size());
  float length = 0.0f;
  for (int i = 0; i < ns; i++) {
    length += math::distance(st[i].p, st[(i + 1) % ns].p);
  }
  if (!(length > 1.0e-7f)) {
    return false;
  }
  for (int i = 0; i < ns; i++) {
    st[i].w = 0.5f *
              (math::distance(st[(i + ns - 1) % ns].p, st[i].p) +
               math::distance(st[i].p, st[(i + 1) % ns].p)) /
              length;
  }
  return true;
}

/** Solve with the Cholesky factor \a L (n by n) of a symmetric positive definite matrix, in place. */
static bool spd_solve_in_place(const Vector<double> &L, const int n, double *b)
{
  Vector<double> x(n, 0.0);
  cholesky_solve(L.data(), n, b, x.data());
  for (int i = 0; i < n; i++) {
    if (!std::isfinite(x[i])) {
      return false;
    }
    b[i] = x[i];
  }
  return true;
}

static Nurb *solve_loop_trimmed(const PatchSrc *src,
                                const Vector<LoopEdge> &loop,
                                const Vector<PatchPoint> &points,
                                PatchStats &stats,
                                const char **r_err)
{
  Vector<HoleStation> st;
  if (loop.size() < 2 || !hole_stations(src, loop, st)) {
    *r_err = "Could not sample the boundary loop";
    return nullptr;
  }
  const int ns = int(st.size());

  /* The plane of the loop (Newell's normal: the loop runs counter-clockwise round it) and its
   * centre. Faces across a G1 side must look the same way within a right angle. */
  float3 m(0.0f), c(0.0f);
  for (int i = 0; i < ns; i++) {
    const float3 &a = st[i].p;
    const float3 &b = st[(i + 1) % ns].p;
    m.x += (a.y - b.y) * (a.z + b.z);
    m.y += (a.z - b.z) * (a.x + b.x);
    m.z += (a.x - b.x) * (a.y + b.y);
    c += a * st[i].w;
  }
  if (!(math::length(m) > 1.0e-12f)) {
    *r_err = "The boundary loop encloses no area";
    return nullptr;
  }
  m = math::normalize(m);
  for (HoleStation &s : st) {
    if (!s.g1) {
      continue;
    }
    if (math::dot(s.n, m) < 0.0f) {
      s.n = -s.n;
    }
    if (math::dot(s.n, m) < 0.1f) {
      *r_err = "The faces round the hole turn too far for one surface";
      return nullptr;
    }
  }
  float3 e1 = (fabsf(m.x) < 0.9f) ? float3(1.0f, 0.0f, 0.0f) : float3(0.0f, 1.0f, 0.0f);
  e1 = math::normalize(e1 - m * math::dot(e1, m));
  float3 e2 = math::cross(m, e1);
  {
    /* Domain axes along the loop's long and short directions: the tightest box. */
    double sxx = 0.0, sxy = 0.0, syy = 0.0;
    for (const HoleStation &s : st) {
      const double x = math::dot(s.p - c, e1);
      const double y = math::dot(s.p - c, e2);
      sxx += s.w * x * x;
      sxy += s.w * x * y;
      syy += s.w * y * y;
    }
    const float ang = 0.5f * float(atan2(2.0 * sxy, sxx - syy));
    e1 = math::normalize(e1 * cosf(ang) + e2 * sinf(ang));
    e2 = math::cross(m, e1);
  }
  float2 lo(1.0e30f), hi(-1.0e30f);
  for (HoleStation &s : st) {
    s.q = float2(math::dot(s.p - c, e1), math::dot(s.p - c, e2));
    lo = math::min(lo, s.q);
    hi = math::max(hi, s.q);
  }
  auto orient = [](const float2 &a, const float2 &b, const float2 &p) {
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
  };
  for (int i = 0; i < ns; i++) {
    const float2 &a = st[i].q;
    const float2 &b = st[(i + 1) % ns].q;
    for (int j = i + 2; j < ns; j++) {
      if (i == 0 && j == ns - 1) {
        continue;
      }
      const float2 &p = st[j].q;
      const float2 &q = st[(j + 1) % ns].q;
      if (((orient(a, b, p) > 0.0f) != (orient(a, b, q) > 0.0f)) &&
          ((orient(p, q, a) > 0.0f) != (orient(p, q, b) > 0.0f)))
      {
        *r_err = "Seen along its plane the hole crosses itself: no single surface covers it";
        return nullptr;
      }
    }
  }
  const float ext = std::max(hi.x - lo.x, hi.y - lo.y);
  if (!(ext > 1.0e-7f)) {
    *r_err = "The boundary loop encloses no area";
    return nullptr;
  }
  const float margin = 0.08f * ext;
  const float2 q0 = lo - float2(margin);
  const float2 qd = (hi - lo) + float2(2.0f * margin);
  const double L = double(ext);
  const double Du = double(qd.x) / L;
  const double Dv = double(qd.y) / L;
  for (HoleStation &s : st) {
    s.q = (s.q - q0) / qd;
  }
  auto inside = [&](const float2 &p) {
    bool in = false;
    for (int i = 0, j = ns - 1; i < ns; j = i++) {
      const float2 &a = st[i].q;
      const float2 &b = st[j].q;
      if (((a.y > p.y) != (b.y > p.y)) && (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x)) {
        in = !in;
      }
    }
    return in;
  };
  /* Interior points (empties) the surface goes through, where they project into the hole. */
  struct Pin {
    float2 q;
    float3 p;
  };
  Vector<Pin> pins;
  for (const PatchPoint &pt : points) {
    const float3 p(pt.v);
    const float2 q = (float2(math::dot(p - c, e1), math::dot(p - c, e2)) - q0) / qd;
    if (inside(q)) {
      pins.append({q, p});
    }
  }
  const float tol_g0 = 1.0e-3f * ext;
  const float tol_g1 = DEG2RADF(1.0f);
  /* Corners where the faces on the two sides do not share a tangent plane (beyond a degree): no
   * surface is tangent to both there, so G1 is held only from a knot span away. */
  Vector<int> bad_corners;
  for (int i = 0; i < ns; i++) {
    if (!st[i].corner) {
      continue;
    }
    const HoleStation &here = st[i];
    const HoleStation &before = st[(i + ns - 1) % ns];
    if (here.g1 && before.g1 && math::dot(here.n, before.n) > cosf(tol_g1)) {
      continue;
    }
    if (here.g1 || before.g1) {
      bad_corners.append(i);
    }
  }
  auto near_bad_corner = [&](const int i, const float span_q) {
    for (const int k : bad_corners) {
      if (math::distance(st[i].q, st[k].q) < span_q) {
        return true;
      }
    }
    return false;
  };

  struct Fit {
    Nurb *nu = nullptr;
    float g0 = 0.0f;
    float g1 = 0.0f;
    bool folded = false;
  };
  auto solve = [&](const int spans_u, const int spans_v) {
    Fit fit;
    const int pu = spans_u + 3;
    const int pv = spans_v + 3;
    Nurb *nu = ed_nurb_new_surface(pu, pv, 4, 4, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
    if (nu == nullptr) {
      return fit;
    }
    normalize_knots(nu->knotsu, KNOTSU(nu), 3);
    normalize_knots(nu->knotsv, KNOTSV(nu), 3);
    nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
    nu->flagv = eNurbKnotFlag(int(nu->flagv) | int(CU_NURB_CUSTOM));
    const int n = pu * pv;
    Vector<double> Gu0(pu * pu), Gu1(pu * pu), Gu2(pu * pu);
    Vector<double> Gv0(pv * pv), Gv1(pv * pv), Gv2(pv * pv);
    if (!integrate_gram(nu->knotsu, pu, 4, Gu0.data(), Gu1.data(), Gu2.data()) ||
        !integrate_gram(nu->knotsv, pv, 4, Gv0.data(), Gv1.data(), Gv2.data()))
    {
      BKE_nurb_free(nu);
      return fit;
    }
    /* One block of the system per coordinate, the same for x, y and z: thin plate energy in the
     * plane of the projection (not in parameter units: the domain box is not square), and a
     * least-squares pull towards every station. */
    Vector<double> H(int64_t(n) * n, 0.0);
    double plate_max = 0.0;
    const double k_uu = 1.0 / (Du * Du * Du * Du);
    const double k_uv = 2.0 / (Du * Du * Dv * Dv);
    const double k_vv = 1.0 / (Dv * Dv * Dv * Dv);
    for (int j = 0; j < pv; j++) {
      for (int i = 0; i < pu; i++) {
        for (int l = 0; l < pv; l++) {
          for (int k = 0; k < pu; k++) {
            H[int64_t(j * pu + i) * n + (l * pu + k)] = Du * Dv *
                                                         (k_uu * Gu2[i * pu + k] * Gv0[j * pv + l] +
                                                          k_uv * Gu1[i * pu + k] * Gv1[j * pv + l] +
                                                          k_vv * Gu0[i * pu + k] * Gv2[j * pv + l]);
          }
        }
        plate_max = std::max(plate_max, H[int64_t(j * pu + i) * n + (j * pu + i)]);
      }
    }
    if (!(plate_max > 0.0)) {
      plate_max = 1.0;
    }
    for (double &h : H) {
      h /= plate_max;
    }
    constexpr double w_fit = 1.0e3;
    Vector<double> rhs(int64_t(3) * n, 0.0);
    Vector<BasisTerms> terms(ns);
    for (int i = 0; i < ns; i++) {
      terms[i] = basis_terms(nu, st[i].q.x, st[i].q.y);
      const BasisTerms &bt = terms[i];
      if (!bt.ok) {
        continue;
      }
      const float3 x = (st[i].p - c) / float(L);
      const double w = w_fit * double(st[i].w);
      for (int a = 0; a < bt.n; a++) {
        for (int k = 0; k < 3; k++) {
          rhs[int64_t(k) * n + bt.idx[a]] += w * double(bt.c0[a]) * double(x[k]);
        }
        for (int b = 0; b < bt.n; b++) {
          H[int64_t(bt.idx[a]) * n + bt.idx[b]] += w * double(bt.c0[a]) * double(bt.c0[b]);
        }
      }
    }
    for (int i = 0; i < n; i++) {
      H[int64_t(i) * n + i] += 1.0e-9;
    }
    Vector<double> Lh(int64_t(n) * n, 0.0);
    if (!cholesky_factor(H.data(), n, Lh.data())) {
      BKE_nurb_free(nu);
      return fit;
    }

    /* The hard constraints, each a sparse row over the 3n unknowns (x block, y block, z block):
     * the position at stations about half a knot span apart (closer rows ask the same thing of
     * one span twice), and at G1 stations the tangent plane of the face across. */
    struct Row {
      Vector<std::pair<int, double>> c;
      double d = 0.0;
    };
    Vector<Row> rows;
    const float span_q = std::min(1.0f / float(spans_u), 1.0f / float(spans_v));
    float since = 1.0e30f;
    for (int i = 0; i < ns; i++) {
      const HoleStation &s = st[i];
      const BasisTerms &bt = terms[i];
      if (!bt.ok) {
        continue;
      }
      since += (i > 0) ? math::distance(s.q, st[i - 1].q) : 0.0f;
      if (!s.corner && since < 0.5f * span_q) {
        continue;
      }
      since = 0.0f;
      const float3 x = (s.p - c) / float(L);
      for (int k = 0; k < 3; k++) {
        Row r;
        for (int a = 0; a < bt.n; a++) {
          r.c.append({k * n + bt.idx[a], double(bt.c0[a])});
        }
        r.d = double(x[k]);
        rows.append(std::move(r));
      }
      /* Not at a corner whose two faces have different tangent planes, nor within a knot span of
       * one: a cubic cannot turn from one plane to the other in less, and rows that ask for both
       * fight, so the solve has to soften every row to stay solvable. */
      if (s.g1 && !s.corner && !near_bad_corner(i, span_q)) {
        for (int dir = 0; dir < 2; dir++) {
          const float *der = (dir == 0) ? bt.cdu : bt.cdv;
          Row r;
          for (int a = 0; a < bt.n; a++) {
            for (int k = 0; k < 3; k++) {
              r.c.append({k * n + bt.idx[a], double(der[a]) * double(s.n[k])});
            }
          }
          rows.append(std::move(r));
        }
      }
    }
    for (const Pin &pin : pins) {
      const BasisTerms bt = basis_terms(nu, pin.q.x, pin.q.y);
      if (!bt.ok) {
        continue;
      }
      const float3 x = (pin.p - c) / float(L);
      for (int k = 0; k < 3; k++) {
        Row r;
        for (int a = 0; a < bt.n; a++) {
          r.c.append({k * n + bt.idx[a], double(bt.c0[a])});
        }
        r.d = double(x[k]);
        rows.append(std::move(r));
      }
    }
    const int nr = int(rows.size());
    /* x0 = H^-1 rhs and Y = H^-1 C^T; then (C Y) lambda = C x0 - d, and x = x0 - Y lambda. */
    Vector<double> x0 = rhs;
    for (int k = 0; k < 3; k++) {
      if (!spd_solve_in_place(Lh, n, x0.data() + int64_t(k) * n)) {
        BKE_nurb_free(nu);
        return fit;
      }
    }
    Vector<double> Y(int64_t(nr) * 3 * n, 0.0);
    for (int r = 0; r < nr; r++) {
      double *y = Y.data() + int64_t(r) * 3 * n;
      bool used[3] = {false, false, false};
      for (const std::pair<int, double> &cv : rows[r].c) {
        y[cv.first] += cv.second;
        used[cv.first / n] = true;
      }
      for (int k = 0; k < 3; k++) {
        if (used[k] && !spd_solve_in_place(Lh, n, y + int64_t(k) * n)) {
          BKE_nurb_free(nu);
          return fit;
        }
      }
    }
    Vector<double> S(int64_t(nr) * nr, 0.0);
    Vector<double> g(nr, 0.0);
    double s_max = 0.0;
    for (int a = 0; a < nr; a++) {
      for (const std::pair<int, double> &cv : rows[a].c) {
        g[a] += cv.second * x0[cv.first];
      }
      g[a] -= rows[a].d;
      for (int b = 0; b <= a; b++) {
        const double *y = Y.data() + int64_t(b) * 3 * n;
        double sum = 0.0;
        for (const std::pair<int, double> &cv : rows[a].c) {
          sum += cv.second * y[cv.first];
        }
        S[int64_t(a) * nr + b] = sum;
        S[int64_t(b) * nr + a] = sum;
      }
      s_max = std::max(s_max, S[int64_t(a) * nr + a]);
    }
    /* Rows that ask nearly the same thing make the system singular: a ridge far below the
     * constraint scale keeps it solvable and leaves the rest hard. */
    Vector<double> Ls(int64_t(nr) * nr, 0.0);
    bool factored = false;
    for (const double ridge : {1.0e-10, 1.0e-7, 1.0e-4}) {
      Vector<double> Sr = S;
      for (int a = 0; a < nr; a++) {
        Sr[int64_t(a) * nr + a] += ridge * std::max(s_max, 1.0e-30);
      }
      if (cholesky_factor(Sr.data(), nr, Ls.data())) {
        factored = true;
        break;
      }
    }
    Vector<double> x = x0;
    if (factored && nr > 0) {
      Vector<double> lambda(nr, 0.0);
      cholesky_solve(Ls.data(), nr, g.data(), lambda.data());
      for (int r = 0; r < nr; r++) {
        const double l = lambda[r];
        if (l == 0.0 || !std::isfinite(l)) {
          continue;
        }
        const double *y = Y.data() + int64_t(r) * 3 * n;
        for (int i = 0; i < 3 * n; i++) {
          x[i] -= y[i] * l;
        }
      }
    }
    for (int i = 0; i < n; i++) {
      for (int k = 0; k < 3; k++) {
        const double v = double(c[k]) + L * x[int64_t(k) * n + i];
        if (!std::isfinite(v)) {
          BKE_nurb_free(nu);
          return fit;
        }
        nu->bp[i].vec[k] = float(v);
      }
      nu->bp[i].vec[3] = 1.0f;
    }
    fit.nu = nu;
    for (int i = 0; i < ns; i++) {
      const HoleStation &s = st[i];
      float p[3], du[3], dv[3], duu[3], duv[3], dvv[3];
      BKE_nurb_eval_surface(nu, s.q.x, s.q.y, p, du, dv, duu, duv, dvv);
      fit.g0 = std::max(fit.g0, math::distance(float3(p), s.p));
      if (s.g1 && !s.corner && !near_bad_corner(i, span_q)) {
        float3 nrm = math::cross(float3(du), float3(dv));
        if (math::length(nrm) > 1.0e-12f) {
          nrm = math::normalize(nrm);
          fit.g1 = std::max(fit.g1, acosf(std::min(fabsf(math::dot(nrm, s.n)), 1.0f)));
        }
      }
    }
    /* Inside the trim the surface stays a graph over the plane: a normal that tips past it is a
     * fold. */
    constexpr int probe = 48;
    for (int j = 0; j <= probe && !fit.folded; j++) {
      for (int i = 0; i <= probe; i++) {
        const float2 uv(float(i) / probe, float(j) / probe);
        if (!inside(uv)) {
          continue;
        }
        float p[3], du[3], dv[3], duu[3], duv[3], dvv[3];
        BKE_nurb_eval_surface(nu, uv.x, uv.y, p, du, dv, duu, duv, dvv);
        const float3 nrm = math::cross(float3(du), float3(dv));
        const float scale = math::length(float3(du)) * math::length(float3(dv));
        if (!(scale > 1.0e-20f) || math::dot(nrm, m) < 0.05f * scale) {
          fit.folded = true;
          break;
        }
      }
    }
    return fit;
  };

  /* Knots so that the shortest side spans a few of them, then more until the boundary is met. */
  float shortest = 1.0e30f;
  for (const LoopEdge &edge : loop) {
    shortest = std::min(shortest, edge.length);
  }
  const float knot = std::clamp(0.5f * shortest, ext / 12.0f, ext / 5.0f);
  const int base_u = std::clamp(int(ceilf(qd.x / knot)), 4, 14);
  const int base_v = std::clamp(int(ceilf(qd.y / knot)), 4, 14);
  Fit best;
  for (const float density : {1.0f, 1.5f, 2.0f}) {
    const int spans_u = std::min(int(ceilf(float(base_u) * density)), 24);
    const int spans_v = std::min(int(ceilf(float(base_v) * density)), 24);
    Fit fit = solve(spans_u, spans_v);
    if (fit.nu == nullptr) {
      continue;
    }
    auto score = [&](const Fit &f) { return f.g0 / tol_g0 + 0.25f * f.g1 / tol_g1; };
    const bool better = best.nu == nullptr || (best.folded && !fit.folded) ||
                        (best.folded == fit.folded && score(fit) < score(best));
    if (better) {
      if (best.nu != nullptr) {
        BKE_nurb_free(best.nu);
      }
      best = fit;
    }
    else {
      BKE_nurb_free(fit.nu);
    }
    if (!best.folded && best.g0 <= tol_g0 && best.g1 <= tol_g1) {
      break;
    }
  }
  if (best.nu == nullptr) {
    *r_err = "The hole could not be solved as one surface";
    return nullptr;
  }
  if (best.folded) {
    BKE_nurb_free(best.nu);
    *r_err = "One surface over this hole folds over: split the hole";
    return nullptr;
  }
  Nurb *nu = best.nu;
  /* The trim: each loop edge's stations in the domain, on to the first station of the next. */
  NurbTrim *nt = MEM_callocN<NurbTrim>("PatchTrim");
  BLI_listbase_clear(&nt->nurb_list);
  nt->type = CU_TRIM_EXTERIOR;
  nt->parent_nurb = nu;
  for (int e = 0; e < loop.size(); e++) {
    Vector<float3> uv;
    Vector<float> params;
    for (int i = 0; i < ns; i++) {
      if (st[i].edge == e) {
        uv.append(float3(st[i].q.x, st[i].q.y, 0.0f));
        params.append(st[i].t);
      }
    }
    for (int i = 0; i < ns; i++) {
      if (st[i].edge == (e + 1) % int(loop.size()) && st[i].corner) {
        uv.append(float3(st[i].q.x, st[i].q.y, 0.0f));
        params.append(1.0f);
        break;
      }
    }
    if (uv.size() < 2) {
      continue;
    }
    if (Nurb *cnu = trim_edge_curve(uv, params)) {
      BLI_addtail(&nt->nurb_list, cnu);
    }
  }
  BLI_addtail(&nu->trims, nt);
  nu->resolu = short(std::clamp(48 / std::max(nu->pntsu - 3, 1), 2, 6));
  nu->resolv = short(std::clamp(48 / std::max(nu->pntsv - 3, 1), 2, 6));
  stats.g0 = best.g0;
  stats.g1 = best.g1;
  stats.trim_edges = int(loop.size());
  return nu;
}

/**
 * The patch over the sources `src` (`nsrc` of them): the sides given (#PatchGiven) when there
 * are, else the curves and surfaces the user picked. Reads no context.
 */
Nurb *build_patch_fill_sources(PatchSrc src[16],
                                      const int nsrc,
                                      const int degree_in,
                                      const int points_u_in,
                                      const int points_v_in,
                                      const int continuity_in[16],
                                      const float tangent_scale,
                                      const float tension,
                                      const int uv_flow,
                                      const float tol_g0,
                                      const float tol_g1,
                                      const bool quad_corners,
                                      const Vector<PatchPoint> &points,
                                      const int energy_mode,
                                      PatchNotes &notes,
                                      PatchStats &stats,
                                      const char **r_err,
                                      const PatchGiven *given,
                                      const bool one_trimmed)
{
  for (int i = 0; i < nsrc; i++) {
    const int asked = continuity_in[i];
    if (src[i].curve && asked > 0) {
      notes.curve_g0 = true;
    }
  }
  PatchChoice choice[4];
  Vector<LoopEdge> loop;
  float gap = 0.0f;
  /* Whatever the inputs, one trimmed surface over the loop they chain into. A curve whose
   * ends meet no other input does not bound the hole: it is a guide the surface passes through. */
  if (one_trimmed) {
    float reach = 0.0f;
    for (int i = 0; i < nsrc; i++) {
      reach = std::max(reach, boundary_length(src[i], 0, false));
    }
    const float meet = 0.02f * std::max(reach, 1.0e-4f);
    Vector<PatchCand> cands[16];
    for (int i = 0; i < nsrc; i++) {
      if (!build_cands(src[i], cands[i], r_err)) {
        return nullptr;
      }
    }
    PatchSrc ring[16];
    int nring = 0;
    Vector<PatchPoint> pins = points;
    for (int i = 0; i < nsrc; i++) {
      bool joined_a = false, joined_b = false;
      for (const PatchCand &ci : cands[i]) {
        for (int j = 0; j < nsrc; j++) {
          if (j == i) {
            continue;
          }
          for (const PatchCand &cj : cands[j]) {
            joined_a |= std::min(len_v3v3(ci.a, cj.a), len_v3v3(ci.a, cj.b)) < meet;
            joined_b |= std::min(len_v3v3(ci.b, cj.a), len_v3v3(ci.b, cj.b)) < meet;
          }
        }
      }
      if (!src[i].curve || (joined_a && joined_b)) {
        ring[nring++] = src[i];
        continue;
      }
      for (int k = 0; k <= 16; k++) {
        float p[3], d1[3], d2[3];
        if (sample_raw(src[i], 0, float(k) / 16.0f, p, d1, d2)) {
          PatchPoint pin;
          copy_v3_v3(pin.v, p);
          pins.append(pin);
        }
      }
    }
    if (nring < 2 || !chain_loop(ring, nring, loop, gap, r_err)) {
      return nullptr;
    }
    stats.free_arcs = insert_free_arcs(ring, loop);
    if (stats.free_arcs > 0) {
      notes.bridged = true;
    }
    return solve_loop_trimmed(ring, loop, pins, stats, r_err);
  }
  bool all_curves = nsrc > 0;
  for (int i = 0; i < nsrc; i++) {
    if (!src[i].curve) {
      all_curves = false;
    }
  }
  /* Curves are already the chosen boundary edges. Face inputs still search
   * for the edges that look into the opening. */
  /* Faces and curves, four in all, whose ends meet: a four-sided opening. Each input is one side
   * (a curve side at G0), as with four faces below. The facing search pairs edges by distance and
   * took a curve across from a face for a free arc, which made a trimmed blob over the faces. */
  bool mixed_quad = false;
  if (given == nullptr && !all_curves && nsrc == 4) {
    bool any_curve = false;
    for (int i = 0; i < 4; i++) {
      any_curve |= src[i].curve;
    }
    PatchChoice c[4];
    float g = 0.0f;
    const char *quad_err = nullptr;
    if (any_curve && chain_sources(src, c, g, &quad_err)) {
      float mean = 0.0f;
      for (int e = 0; e < 4; e++) {
        mean += 0.25f * boundary_length(src[c[e].src], c[e].side, c[e].flip);
      }
      /* Bridged as four faces are (a report says so), up to half a side at each corner. */
      mixed_quad = g <= 2.0f * max_ff(mean, 1.0e-4f);
    }
  }
  bool facing = given == nullptr && !all_curves && !mixed_quad &&
                chain_facing_loop(src, nsrc, loop, gap, r_err);
  /* Four surface edges that meet end to end bound a four-sided opening: each edge becomes one
   * side of the patch, and its G1 / G2 rows sit right on that side. The trimmed patch below lays
   * the opening on a circle in its parameter square, a turned net whose boundary rows are nowhere
   * near the edges, so the continuity there could not take hold. */
  if (facing && nsrc == 4 && loop_closes_quad(src, loop)) {
    facing = false;
    loop.clear();
  }
  /* Four curves that meet end to end bound one opening with no opposite rails to
   * pair. They take the four-sided Coons and energy patch, as faces do. */
  bool curve_ring = false;
  if (all_curves) {
    if (!loop_in_source_order(src, nsrc, loop, r_err)) {
      return nullptr;
    }
    if (points.is_empty()) {
      Nurb *sheets = solve_structured_curves(src, loop, stats, r_err);
      if (sheets != nullptr || !curves_close_ring(src, loop)) {
        return sheets;
      }
      curve_ring = true;
      stats = PatchStats();
      if (nsrc == 4) {
        loop.clear();
      }
    }
  }
  const bool four_sides = nsrc == 4 && (!all_curves || (curve_ring && loop.is_empty()));
  if (!facing && loop.is_empty()) {
    if (four_sides) {
      if (given != nullptr) {
        std::copy_n(given->choice, 4, choice);
        gap = given->gap;
      }
      else if (!chain_sources(src, choice, gap, r_err)) {
        return nullptr;
      }
      float acc = 0.0f;
      for (int e = 0; e < 4; e++) {
        LoopEdge edge;
        edge.src = choice[e].src;
        edge.side = choice[e].side;
        edge.flip = choice[e].flip;
        edge.length = boundary_length(src[edge.src], edge.side, edge.flip);
        edge.start = acc;
        acc += edge.length;
        loop.append(edge);
      }
    }
    else if (!chain_loop(src, nsrc, loop, gap, r_err)) {
      return nullptr;
    }
  }
  if (!loop.is_empty()) {
    stats.free_arcs = insert_free_arcs(src, loop);
  }
  if (facing) {
    float loop_total = 0.0f;
    for (const LoopEdge &edge : loop) {
      loop_total += edge.length;
    }
    return solve_trimmed_hole(src, loop, loop_total, degree_in, points_u_in, points_v_in,
                              tangent_scale, points, notes, stats, r_err);
  }
  /* Any other count of sides (three curves, five, six ...): one trimmed surface whose boundary
   * is held exactly. The tensor patch below laid the loop on the four sides of its domain by
   * quarters of its length and pulled it there by a penalty: on a five or six sided hole its
   * edges missed the curves by nearly the hole's radius. */
  if (!four_sides && !loop.is_empty()) {
    return solve_loop_trimmed(src, loop, points, stats, r_err);
  }

  /* Loop order is south, east, north, west. North and west run against +u/+v. */
  const bool reverse[4] = {false, false, true, true};
  const bool cross_u[4] = {false, true, false, true};
  const bool at_end[4] = {false, true, true, false};
  PatchEdge edges[4];
  int cont_west = 0, cont_east = 0, cont_south = 0, cont_north = 0;
  float loop_total = 0.0f;
  for (const LoopEdge &edge : loop) {
    loop_total += edge.length;
  }
  if (four_sides && !facing) {
    for (int e = 0; e < 4; e++) {
      edges[e].src = choice[e].src;
      edges[e].side = choice[e].side;
      edges[e].flip = choice[e].flip;
      edges[e].param_reverse = reverse[e];
      edges[e].cross_u = cross_u[e];
      edges[e].at_end = at_end[e];
      edges[e].continuity = src[choice[e].src].continuity;
    }
  }
  else {
    /* Quarters of the chained loop, before samples exist. */
    cont_south = side_continuity(src, loop, loop_total, 0.0f, 1.0f);
    cont_east = side_continuity(src, loop, loop_total, 1.0f, 2.0f);
    cont_north = side_continuity(src, loop, loop_total, 2.0f, 3.0f);
    cont_west = side_continuity(src, loop, loop_total, 3.0f, 4.0f);
    for (int e = 0; e < 4; e++) {
      edges[e].cross_u = cross_u[e];
      edges[e].at_end = at_end[e];
    }
    edges[0].continuity = cont_south;
    edges[1].continuity = cont_east;
    edges[2].continuity = cont_north;
    edges[3].continuity = cont_west;
  }
  if (nsrc == 4 && !facing) {
    cont_south = edges[0].continuity;
    cont_east = edges[1].continuity;
    cont_north = edges[2].continuity;
    cont_west = edges[3].continuity;
  }

  int degree = clamp_i(degree_in, 2, 8);
  int pu = clamp_i(points_u_in, 4, 20);
  int pv = clamp_i(points_v_in, 4, 20);
  const int order = degree + 1;
  const int need_u = (cont_west + 1) + (cont_east + 1);
  const int need_v = (cont_south + 1) + (cont_north + 1);
  if (pu < order || pu < need_u || pv < order || pv < need_v) {
    notes.raised = true;
  }
  pu = max_ii(pu, max_ii(order, need_u));
  pv = max_ii(pv, max_ii(order, need_v));
  if (pu > 20 || pv > 20) {
    *r_err = "Those continuity levels need more control points than the patch can store";
    return nullptr;
  }

  Nurb *nu = ed_nurb_new_surface(pu, pv, short(order), short(order), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    *r_err = "Could not allocate the patch";
    return nullptr;
  }
  normalize_knots(nu->knotsu, KNOTSU(nu), degree);
  normalize_knots(nu->knotsv, KNOTSV(nu), degree);
  nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
  nu->flagv = eNurbKnotFlag(int(nu->flagv) | int(CU_NURB_CUSTOM));

  float side_cs[4] = {0.0f, 1.0f, 2.0f, 3.0f};
  if (four_sides && !facing) {
    /* The net corners are where the four edges meet. The boundary samples are placed
     * by arc length, so their corners go there too, not at equal quarters. */
    if (loop.size() == 4 && loop_total > 1.0e-6f) {
      for (int e = 0; e < 4; e++) {
        side_cs[e] = 4.0f * loop[e].start / loop_total;
      }
    }
    for (int e = 0; e < 4; e++) {
      if (!sample_edge_points(src, edges[e], nu, r_err)) {
        BKE_nurb_free(nu);
        return nullptr;
      }
    }
  }
  else {
    if (facing || (quad_corners && loop.size() >= 4 && loop_total > 1.0e-6f)) {
      pick_loop_corners(src, loop, loop_total, side_cs);
    }
    if (!fill_loop_edge(src, loop, loop_total, edges[0], nu, side_cs[0], side_cs[1], true, r_err) ||
        !fill_loop_edge(src, loop, loop_total, edges[1], nu, side_cs[1], side_cs[2], false, r_err) ||
        !fill_loop_edge(
            src, loop, loop_total, edges[2], nu, side_cs[3], side_cs[2], true, r_err) ||
        !fill_loop_edge(
            src, loop, loop_total, edges[3], nu, side_cs[0] + 4.0f, side_cs[3], false, r_err))
    {
      BKE_nurb_free(nu);
      return nullptr;
    }
  }
  float reach = 0.0f;
  for (int e = 0; e < 4; e++) {
    reach += polyline_len(edges[e].pos.data(), edges[e].na);
  }
  reach = max_ff(reach / 4.0f, 1.0e-6f);
  if (gap > max_ff(1.0e-3f, 0.05f * reach)) {
    notes.bridged = true;
  }

  orient_derivatives(edges);
  const int n_west = edges[3].na;
  const int n_south = edges[0].na;
  float width_u = 0.0f;
  float width_v = 0.0f;
  for (int j = 0; j < n_west; j++) {
    width_u += len_v3v3(&edges[3].pos[int64_t(j) * 3], &edges[1].pos[int64_t(j) * 3]);
  }
  width_u /= float(std::max(n_west, 1));
  for (int i = 0; i < n_south; i++) {
    width_v += len_v3v3(&edges[0].pos[int64_t(i) * 3], &edges[2].pos[int64_t(i) * 3]);
  }
  width_v /= float(std::max(n_south, 1));
  /* West and east cross U. South and north cross V. Domain length is 1. */
  scale_derivatives(edges[3], tangent_scale * max_ff(width_u, 1.0e-8f));
  scale_derivatives(edges[1], tangent_scale * max_ff(width_u, 1.0e-8f));
  scale_derivatives(edges[0], tangent_scale * max_ff(width_v, 1.0e-8f));
  scale_derivatives(edges[2], tangent_scale * max_ff(width_v, 1.0e-8f));

  const int npts = pu * pv;
  Vector<double> acc(int64_t(npts) * 3, 0.0);
  Vector<int> hits(npts, 0);
  Vector<int> level(npts, INT_MAX);
  if (facing) {
    stamp_facing_rows(nu, edges, pu, pv, tangent_scale, acc, hits);
  }
  else {
    for (int e = 0; e < 4; e++) {
      const int rows_n = edges[e].continuity + 1;
      Vector<float> rows(int64_t(rows_n) * edges[e].na * 3, 0.0f);
      if (!ED_patch_fit_cross_rows(nu, edges[e].cross_u, edges[e].at_end, edges[e].continuity,
                                   edges[e].pos.data(), edges[e].d1.data(), edges[e].d2.data(),
                                   edges[e].na, rows.data(), r_err))
      {
        BKE_nurb_free(nu);
        return nullptr;
      }
      claim_rows(edges[e], rows.data(), pu, pv, acc, hits, level);
    }
  }
  for (int slot = 0; slot < npts; slot++) {
    if (hits[slot] <= 0) {
      continue;
    }
    const float inv = 1.0f / float(hits[slot]);
    nu->bp[slot].vec[0] = float(acc[int64_t(slot) * 3 + 0] * inv);
    nu->bp[slot].vec[1] = float(acc[int64_t(slot) * 3 + 1] * inv);
    nu->bp[slot].vec[2] = float(acc[int64_t(slot) * 3 + 2] * inv);
    nu->bp[slot].vec[3] = 1.0f;
  }
  int nfree = 0;
  for (int slot = 0; slot < npts; slot++) {
    if (hits[slot] == 0) {
      nfree++;
    }
  }
  coons_fill(nu, hits);
  if (nfree == 0) {
    notes.no_free = true;
  }

  Vector<float> coons_xyz;
  copy_points(nu, coons_xyz);
  /* Four sides with their own rows: those rows are the G0 / G1 / G2 conditions, exactly. Keep them
   * as they are and fair only the free interior by thin-plate energy. The penalty solve below
   * held every point near the Coons net and weighted the tangents at a tenth of a percent of the
   * positions, so the rows were pulled back and the patch stayed flat across the opening. */
  const bool hard_rows = four_sides && !facing && !all_curves && points.is_empty() && nfree > 0;
  if (hard_rows) {
    Vector<double> Gu0(int64_t(pu) * pu, 0.0), Gu1(int64_t(pu) * pu, 0.0), Gu2(int64_t(pu) * pu, 0.0);
    Vector<double> Gv0(int64_t(pv) * pv, 0.0), Gv1(int64_t(pv) * pv, 0.0), Gv2(int64_t(pv) * pv, 0.0);
    if (integrate_gram(nu->knotsu, pu, nu->orderu, Gu0.data(), Gu1.data(), Gu2.data()) &&
        integrate_gram(nu->knotsv, pv, nu->orderv, Gv0.data(), Gv1.data(), Gv2.data()) &&
        solve_interior(Gu0.data(), Gu1.data(), Gu2.data(), Gv0.data(), Gv1.data(), Gv2.data(), nu, hits))
    {
      Vector<BoundSample> samples;
      build_edge_samples(edges, nu, samples);
      int worst = -1;
      measure_samples(nu, samples, tol_g0, tol_g1, stats.g0, stats.g1, stats.point_error, worst, stats.conflicts);
    }
    else {
      write_points(nu, coons_xyz);
      notes.singular = true;
    }
  }
  Vector<BoundSample> boundary_samples;
  if (!loop.is_empty()) {
    build_loop_samples(src, loop, loop_total, tangent_scale, uv_flow, side_cs, boundary_samples);
  }
  else {
    build_edge_samples(edges, nu, boundary_samples);
  }
  bool solved = false;
  if (facing) {
    int worst_stamp = -1;
    measure_samples(nu,
                    boundary_samples,
                    tol_g0,
                    tol_g1,
                    stats.g0,
                    stats.g1,
                    stats.point_error,
                    worst_stamp,
                    stats.conflicts);
  }
  /* Facing rows are the blend steps. The energy solve was fitting samples on a
   * different parameter split and turning those tangents around. */
  for (int attempt = 0; attempt < (hard_rows ? 0 : ((!facing || !points.is_empty()) ? 4 : 0)); attempt++) {
    Vector<BoundSample> samples = boundary_samples;
    add_point_samples(nu, points, samples);
    Vector<float> anchor_xyz;
    copy_points(nu, anchor_xyz);
    if (!solve_joint(nu, samples, tension, float(uv_flow), tangent_scale, anchor_xyz.data(), facing)) {
      if (nu->pntsu * nu->pntsv == int(coons_xyz.size() / 3)) {
        write_points(nu, coons_xyz);
      }
      notes.singular = true;
      solved = false;
      break;
    }
    solved = true;
    int worst = -1;
    measure_samples(nu,
                    samples,
                    tol_g0,
                    tol_g1,
                    stats.g0,
                    stats.g1,
                    stats.point_error,
                    worst,
                    stats.conflicts);
    if (stats.g0 <= tol_g0 && stats.g1 <= tol_g1) {
      stats.conflicts.clear();
      break;
    }
    /* The facing rows are already the blend steps. Extra knots are solved
     * without rewriting those rows, and that is what reversed the tangents. */
    if (facing && stats.g0 <= tol_g0) {
      break;
    }
    if (worst < 0 || attempt == 3) {
      break;
    }
    const BoundSample &bad = samples[worst];
    const bool along_u = (bad.v <= 0.02f || bad.v >= 0.98f);
    const float where = clamp_f(along_u ? bad.u : bad.v, 0.05f, 0.95f);
    if (!patch_insert_knot(nu, along_u, where)) {
      break;
    }
    notes.raised = true;
  }
  (void)solved;
  if (energy_mode == 1 && notes.singular) {
    refine_curvature(nu, hits, edges);
  }
  if (!loop.is_empty()) {
    write_boundary_trim(nu, loop, loop_total, side_cs);
    stats.trim_edges = int(loop.size());
  }

  const float zebra_coons_pts = [&]() {
    Vector<float> solved_xyz;
    copy_points(nu, solved_xyz);
    write_points(nu, coons_xyz);
    const float z = zebra_variation(nu);
    write_points(nu, solved_xyz);
    return z;
  }();
  const float zebra = zebra_variation(nu);
  if (zebra >= 0.0f && zebra_coons_pts >= 0.0f) {
    stats.have_zebra = true;
    stats.zebra = zebra;
    stats.zebra_coons = zebra_coons_pts;
  }

  if (!BKE_nurb_check_valid_uv(nu)) {
    BKE_nurb_free(nu);
    *r_err = "The patch is not a valid NURBS surface";
    return nullptr;
  }
  const int npts_final = nu->pntsu * nu->pntsv;
  for (int i = 0; i < npts_final; i++) {
    if (!std::isfinite(nu->bp[i].vec[0]) || !std::isfinite(nu->bp[i].vec[1]) ||
        !std::isfinite(nu->bp[i].vec[2]))
    {
      BKE_nurb_free(nu);
      *r_err = "The patch produced a non-finite control point";
      return nullptr;
    }
    nu->bp[i].vec[3] = 1.0f;
  }
  return nu;
}

Nurb *ED_patch_fill_sides(Object *ob,
                          Nurb *const faces[4],
                          const float ends[4][2][3],
                          const int levels[4],
                          const char **r_err,
                          float r_dev[2])
{
  PatchGiven given;
  for (int e = 0; e < 4; e++) {
    PatchSrc &src = given.src[e];
    src.ob = ob;
    src.nu = faces[e];
    src.curve = false;
    src.continuity = clamp_i(levels[e], 0, 2);
    /* The side of the face whose ends are this edge's, and which way it runs. */
    Vector<PatchCand> cands;
    if (faces[e] == nullptr || !build_cands(src, cands, r_err)) {
      return nullptr;
    }
    float best = FLT_MAX;
    for (const PatchCand &cand : cands) {
      const float d = len_v3v3(cand.a, ends[e][0]) + len_v3v3(cand.b, ends[e][1]);
      if (d < best) {
        best = d;
        given.choice[e] = {e, cand.side, cand.flip};
      }
    }
    given.gap += best;
  }
  int continuity[16] = {};
  PatchNotes notes;
  PatchStats stats;
  const Vector<PatchPoint> points;
  /* The sides are given: no context is read. A copy, as #build_patch_fill makes. */
  PatchSrc src[16];
  std::copy_n(given.src, 4, src);
  Nurb *nu = build_patch_fill_sources(src,
                                      4,
                                      3,
                                      7,
                                      7,
                                      continuity,
                                      1.0f,
                                      0.0f,
                                      0,
                                      0.01f,
                                      0.1f,
                                      false,
                                      points,
                                      0,
                                      notes,
                                      stats,
                                      r_err,
                                      &given,
                                      false);
  if (nu != nullptr && nu->next != nullptr) {
    free_nurb_chain(nu->next);
    nu->next = nullptr;
  }
  if (r_dev != nullptr) {
    r_dev[0] = stats.g0;
    r_dev[1] = stats.g1;
  }
  return nu;
}

Nurb *ED_patch_fill_loop(const int *counts,
                         const float *const *pos_xyz,
                         const float *const *cross_xyz,
                         const int nbounds,
                         const char **r_err,
                         float r_dev[2])
{
  if (r_dev != nullptr) {
    r_dev[0] = 0.0f;
    r_dev[1] = 0.0f;
  }
  if (r_err == nullptr) {
    return nullptr;
  }
  *r_err = "Could not make the corner patch";
  if (counts == nullptr || pos_xyz == nullptr || cross_xyz == nullptr || nbounds < 3 ||
      nbounds > 16)
  {
    return nullptr;
  }

  /* The hole as one closed polyline. Each point keeps the normal of the face across the
   * seam: the boundary tangent crossed with the direction into the hole. Only the line of
   * that normal is used below, so an into-hole direction that points the wrong way on a
   * concave stretch of the loop does no harm. */
  Vector<float3> ring_p;
  Vector<float3> ring_n;
  float shortest = 1.0e30f;
  for (int b = 0; b < nbounds; b++) {
    const int count = counts[b];
    if (count < 2 || pos_xyz[b] == nullptr || cross_xyz[b] == nullptr) {
      return nullptr;
    }
    auto pt = [&](const int i) { return float3(pos_xyz[b] + int64_t(i) * 3); };
    float len = 0.0f;
    for (int i = 0; i + 1 < count; i++) {
      len += math::distance(pt(i), pt(i + 1));
    }
    shortest = std::min(shortest, len);
    for (int i = 0; i < count; i++) {
      const float3 tang = pt(std::min(i + 1, count - 1)) - pt(std::max(i - 1, 0));
      const float3 into(cross_xyz[b] + int64_t(i) * 3);
      float3 n = math::cross(tang, into);
      const float nl = math::length(n);
      n = (nl > 1.0e-12f) ? n / nl : float3(0.0f);
      const float3 p = pt(i);
      if (!ring_p.is_empty() && math::distance(ring_p.last(), p) < 1.0e-6f) {
        /* A junction. The two faces there are tangent to each other, so either normal is
         * the patch normal; a small mismatch splits evenly. */
        if (math::length(ring_n.last()) < 0.5f) {
          ring_n.last() = n;
        }
        else if (math::length(n) > 0.5f) {
          const float3 avg = ring_n.last() + ((math::dot(n, ring_n.last()) < 0.0f) ? -n : n);
          if (math::length(avg) > 1.0e-6f) {
            ring_n.last() = math::normalize(avg);
          }
        }
        continue;
      }
      ring_p.append(p);
      ring_n.append(n);
    }
  }
  if (ring_p.size() > 1 && math::distance(ring_p.last(), ring_p.first()) < 1.0e-6f) {
    if (math::length(ring_n.first()) < 0.5f) {
      ring_n.first() = ring_n.last();
    }
    ring_p.remove_last();
    ring_n.remove_last();
  }
  const int nring = int(ring_p.size());
  if (nring < 3 || !(shortest > 1.0e-7f)) {
    return nullptr;
  }
  /* Fill unknown normals from a neighbour, then give the whole ring one orientation. */
  for (int pass = 0; pass < 2; pass++) {
    for (int i = 0; i < nring; i++) {
      if (math::length(ring_n[i]) < 0.5f) {
        ring_n[i] = ring_n[(i + nring - 1) % nring];
      }
    }
  }
  for (int i = 1; i < nring; i++) {
    if (math::dot(ring_n[i], ring_n[i - 1]) < 0.0f) {
      ring_n[i] = -ring_n[i];
    }
  }
  float total = 0.0f;
  for (int i = 0; i < nring; i++) {
    total += math::distance(ring_p[i], ring_p[(i + 1) % nring]);
  }
  if (!(total > 1.0e-6f)) {
    return nullptr;
  }

  /* Even stations around the loop, each with its share of the loop length. */
  struct Station {
    float3 p;
    float3 n;
    float w = 0.0f;
    float2 q;
  };
  Vector<Station> st;
  const float step = total / 200.0f;
  for (int i = 0; i < nring; i++) {
    const float3 &a = ring_p[i];
    const float3 &b = ring_p[(i + 1) % nring];
    const float3 &na = ring_n[i];
    const float3 &nb = ring_n[(i + 1) % nring];
    const int steps = std::max(1, int(ceilf(math::distance(a, b) / step)));
    for (int k = 0; k < steps; k++) {
      const float t = float(k) / float(steps);
      Station s;
      s.p = math::interpolate(a, b, t);
      const float3 n = math::interpolate(na, nb, t);
      s.n = (math::length(n) > 1.0e-6f) ? math::normalize(n) : na;
      st.append(s);
    }
  }
  const int ns = int(st.size());
  for (int i = 0; i < ns; i++) {
    const float back = math::distance(st[(i + ns - 1) % ns].p, st[i].p);
    const float ahead = math::distance(st[i].p, st[(i + 1) % ns].p);
    st[i].w = 0.5f * (back + ahead) / total;
  }

  /* The patch is parametrized by its projection onto the mean tangent plane of the loop.
   * Seen along that normal the hole is a plain polygon, and the corners of the hole are
   * corners of the trim, not of the surface. */
  float3 m(0.0f);
  float3 c(0.0f);
  for (const Station &s : st) {
    m += s.n * s.w;
    c += s.p * s.w;
  }
  const float mean_len = math::length(m);
  if (mean_len < 0.2f) {
    *r_err = "The corner hole turns too far for one patch";
    if (getenv("PATCH_WHY") != nullptr) {
      fprintf(stderr, "PATCH_WHY mean=%.6f stations=%d\n", double(mean_len), ns);
    }
    return nullptr;
  }
  m = math::normalize(m);
  for (const Station &s : st) {
    if (math::dot(s.n, m) < 0.1f) {
      *r_err = "The corner hole turns too far for one patch";
      if (getenv("PATCH_WHY") != nullptr) {
        fprintf(stderr, "PATCH_WHY dot=%.6f mean=%.6f at p=(%.4f,%.4f,%.4f)\n",
                double(math::dot(s.n, m)),
                double(mean_len),
                double(s.p.x),
                double(s.p.y),
                double(s.p.z));
      }
      return nullptr;
    }
  }
  float3 e1 = (fabsf(m.x) < 0.9f) ? float3(1.0f, 0.0f, 0.0f) : float3(0.0f, 1.0f, 0.0f);
  e1 = math::normalize(e1 - m * math::dot(e1, m));
  float3 e2 = math::cross(m, e1);
  {
    double sxx = 0.0, sxy = 0.0, syy = 0.0;
    for (const Station &s : st) {
      const double x = math::dot(s.p - c, e1);
      const double y = math::dot(s.p - c, e2);
      sxx += s.w * x * x;
      sxy += s.w * x * y;
      syy += s.w * y * y;
    }
    const float ang = 0.5f * float(atan2(2.0 * sxy, sxx - syy));
    e1 = math::normalize(e1 * cosf(ang) + e2 * sinf(ang));
    e2 = math::cross(m, e1);
  }
  float2 lo(1.0e30f), hi(-1.0e30f);
  for (Station &s : st) {
    s.q = float2(math::dot(s.p - c, e1), math::dot(s.p - c, e2));
    lo = math::min(lo, s.q);
    hi = math::max(hi, s.q);
  }
  auto orient = [](const float2 &a, const float2 &b, const float2 &p) {
    return (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);
  };
  for (int i = 0; i < ns; i++) {
    const float2 &a = st[i].q;
    const float2 &b = st[(i + 1) % ns].q;
    for (int j = i + 2; j < ns; j++) {
      if (i == 0 && j == ns - 1) {
        continue;
      }
      const float2 &p = st[j].q;
      const float2 &q = st[(j + 1) % ns].q;
      const float d1 = orient(a, b, p);
      const float d2 = orient(a, b, q);
      const float d3 = orient(p, q, a);
      const float d4 = orient(p, q, b);
      if (((d1 > 0.0f) != (d2 > 0.0f)) && ((d3 > 0.0f) != (d4 > 0.0f))) {
        *r_err = "The corner hole folds over itself";
        return nullptr;
      }
    }
  }

  /* Local units: the loop centre at the origin and its planar extent 1. The domain is the
   * box of the projected loop with a margin, so the trim never runs along a surface side. */
  const float ext = std::max(hi.x - lo.x, hi.y - lo.y);
  if (!(ext > 1.0e-7f)) {
    return nullptr;
  }
  const float margin = 0.08f * ext;
  const float2 q0 = lo - float2(margin);
  const float2 qd = (hi - lo) + float2(2.0f * margin);
  const double L = double(ext);
  const double Du = double(qd.x) / L;
  const double Dv = double(qd.y) / L;
  for (Station &s : st) {
    s.q = (s.q - q0) / qd;
  }
  auto inside = [&](const float2 &p) {
    bool in = false;
    for (int i = 0, j = ns - 1; i < ns; j = i++) {
      const float2 &a = st[i].q;
      const float2 &b = st[j].q;
      if (((a.y > p.y) != (b.y > p.y)) && (p.x < (b.x - a.x) * (p.y - a.y) / (b.y - a.y) + a.x))
      {
        in = !in;
      }
    }
    return in;
  };
  const float tol_g0 = 2.5e-3f * ext;
  const float tol_g1 = DEG2RADF(1.0f);

  struct Fit {
    Nurb *nu = nullptr;
    float g0 = 0.0f;
    float g1 = 0.0f;
    bool folded = false;
  };
  auto solve = [&](const int spans_u, const int spans_v, const double w_pos, const double w_g1) {
    Fit fit;
    const int pu = spans_u + 3;
    const int pv = spans_v + 3;
    Nurb *nu = ed_nurb_new_surface(pu, pv, 4, 4, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
    if (nu == nullptr) {
      return fit;
    }
    normalize_knots(nu->knotsu, KNOTSU(nu), 3);
    normalize_knots(nu->knotsv, KNOTSV(nu), 3);
    nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
    nu->flagv = eNurbKnotFlag(int(nu->flagv) | int(CU_NURB_CUSTOM));
    const int n = pu * pv;
    const int n3 = 3 * n;
    Vector<double> Gu0(pu * pu), Gu1(pu * pu), Gu2(pu * pu);
    Vector<double> Gv0(pv * pv), Gv1(pv * pv), Gv2(pv * pv);
    if (!integrate_gram(nu->knotsu, pu, 4, Gu0.data(), Gu1.data(), Gu2.data()) ||
        !integrate_gram(nu->knotsv, pv, 4, Gv0.data(), Gv1.data(), Gv2.data()))
    {
      BKE_nurb_free(nu);
      return fit;
    }
    /* Thin-plate energy in the plane of the projection, not in parameter units: the
     * domain box is not square, and a square energy would bend the long way more. */
    Vector<double> plate(int64_t(n) * n, 0.0);
    double plate_max = 0.0;
    const double k_uu = 1.0 / (Du * Du * Du * Du);
    const double k_uv = 2.0 / (Du * Du * Dv * Dv);
    const double k_vv = 1.0 / (Dv * Dv * Dv * Dv);
    for (int j = 0; j < pv; j++) {
      for (int i = 0; i < pu; i++) {
        for (int l = 0; l < pv; l++) {
          for (int k = 0; k < pu; k++) {
            const double e = Du * Dv *
                             (k_uu * Gu2[i * pu + k] * Gv0[j * pv + l] +
                              k_uv * Gu1[i * pu + k] * Gv1[j * pv + l] +
                              k_vv * Gu0[i * pu + k] * Gv2[j * pv + l]);
            plate[int64_t(j * pu + i) * n + (l * pu + k)] = e;
          }
        }
        plate_max = std::max(plate_max, plate[int64_t(j * pu + i) * n + (j * pu + i)]);
      }
    }
    if (!(plate_max > 0.0)) {
      plate_max = 1.0;
    }
    Vector<double> A(int64_t(n3) * n3, 0.0);
    Vector<double> rhs(n3, 0.0);
    for (int a = 0; a < n; a++) {
      for (int b = 0; b < n; b++) {
        const double e = plate[int64_t(a) * n + b] / plate_max;
        if (e == 0.0) {
          continue;
        }
        for (int k = 0; k < 3; k++) {
          A[int64_t(3 * a + k) * n3 + (3 * b + k)] += e;
        }
      }
    }
    for (const Station &s : st) {
      const BasisTerms bt = basis_terms(nu, s.q.x, s.q.y);
      if (!bt.ok) {
        continue;
      }
      const float3 x = (s.p - c) / float(L);
      const double wp = w_pos * double(s.w);
      for (int a = 0; a < bt.n; a++) {
        for (int k = 0; k < 3; k++) {
          rhs[3 * bt.idx[a] + k] += wp * double(bt.c0[a]) * double(x[k]);
        }
        for (int b = 0; b < bt.n; b++) {
          const double e = wp * double(bt.c0[a]) * double(bt.c0[b]);
          for (int k = 0; k < 3; k++) {
            A[int64_t(3 * bt.idx[a] + k) * n3 + (3 * bt.idx[b] + k)] += e;
          }
        }
      }
      /* G1: both surface tangents lie in the face across the seam, n . dS/dx = 0 and
       * n . dS/dy = 0. Linear in the control points, and silent about tangent length. */
      const double wg = w_g1 * double(s.w);
      for (int dir = 0; dir < 2; dir++) {
        const double scale = (dir == 0) ? 1.0 / Du : 1.0 / Dv;
        const float *der = (dir == 0) ? bt.cdu : bt.cdv;
        for (int a = 0; a < bt.n; a++) {
          for (int ka = 0; ka < 3; ka++) {
            const double ga = double(der[a]) * scale * double(s.n[ka]);
            for (int b = 0; b < bt.n; b++) {
              for (int kb = 0; kb < 3; kb++) {
                const double gb = double(der[b]) * scale * double(s.n[kb]);
                A[int64_t(3 * bt.idx[a] + ka) * n3 + (3 * bt.idx[b] + kb)] += wg * ga * gb;
              }
            }
          }
        }
      }
    }
    for (int i = 0; i < n3; i++) {
      A[int64_t(i) * n3 + i] += 1.0e-9;
    }
    Vector<double> Lm(int64_t(n3) * n3, 0.0);
    Vector<double> x(n3, 0.0);
    if (!cholesky_factor(A.data(), n3, Lm.data())) {
      BKE_nurb_free(nu);
      return fit;
    }
    cholesky_solve(Lm.data(), n3, rhs.data(), x.data());
    for (int i = 0; i < n; i++) {
      for (int k = 0; k < 3; k++) {
        const double v = double(c[k]) + L * x[3 * i + k];
        if (!std::isfinite(v)) {
          BKE_nurb_free(nu);
          return fit;
        }
        nu->bp[i].vec[k] = float(v);
      }
      nu->bp[i].vec[3] = 1.0f;
    }
    fit.nu = nu;
    for (const Station &s : st) {
      float p[3], du[3], dv[3], duu[3], duv[3], dvv[3];
      BKE_nurb_eval_surface(nu, s.q.x, s.q.y, p, du, dv, duu, duv, dvv);
      fit.g0 = std::max(fit.g0, math::distance(float3(p), s.p));
      float3 nrm = math::cross(float3(du), float3(dv));
      if (math::length(nrm) > 1.0e-12f) {
        nrm = math::normalize(nrm);
        const float cosang = std::min(fabsf(math::dot(nrm, s.n)), 1.0f);
        fit.g1 = std::max(fit.g1, acosf(cosang));
      }
    }
    /* Inside the trim the surface must stay a graph over the projection plane: a normal
     * that tips past it is a fold. */
    constexpr int probe = 48;
    for (int j = 0; j <= probe && !fit.folded; j++) {
      for (int i = 0; i <= probe; i++) {
        const float2 uv(float(i) / probe, float(j) / probe);
        if (!inside(uv)) {
          continue;
        }
        float p[3], du[3], dv[3], duu[3], duv[3], dvv[3];
        BKE_nurb_eval_surface(nu, uv.x, uv.y, p, du, dv, duu, duv, dvv);
        const float3 nrm = math::cross(float3(du), float3(dv));
        const float scale = math::length(float3(du)) * math::length(float3(dv));
        if (!(scale > 1.0e-20f) || math::dot(nrm, m) < 0.05f * scale) {
          fit.folded = true;
          break;
        }
      }
    }
    return fit;
  };

  /* Knots close enough that the shortest hole edge spans about two of them. The weights
   * leave the plate energy in charge of the inside: much stiffer seams let the inside of
   * a hole whose faces turn by a right angle along one edge fold over. More knots let the
   * patch keep closer to the loop for the same weights; the tries go from the closest fit
   * that has stayed smooth to the safest one. */
  const float knot = std::clamp(0.5f * shortest, ext / 14.0f, ext / 5.0f);
  const int base_u = std::clamp(int(ceilf(qd.x / knot)), 4, 16);
  const int base_v = std::clamp(int(ceilf(qd.y / knot)), 4, 16);
  struct Try {
    float density;
    double w_pos;
  };
  const Try tries[4] = {{2.0f, 3.0e5}, {1.5f, 3.0e6}, {1.5f, 3.0e5}, {1.0f, 3.0e5}};
  constexpr double g1_ratio = 0.01;
  Fit best;
  /* Of the fits that do not fold, the one closest to the loop: a gap the seam weld leaves
   * shows as a crease; a normal that is off by a degree does not. */
  auto score = [&](const Fit &f) { return f.g0 / tol_g0 + 0.25f * f.g1 / tol_g1; };
  for (const Try &t : tries) {
    const int spans_u = std::min(int(ceilf(float(base_u) * t.density)), 24);
    const int spans_v = std::min(int(ceilf(float(base_v) * t.density)), 24);
    Fit fit = solve(spans_u, spans_v, t.w_pos, t.w_pos * g1_ratio);
    if (fit.nu != nullptr) {
      const bool better = best.nu == nullptr || (best.folded && !fit.folded) ||
                          (best.folded == fit.folded && score(fit) < score(best));
      if (better) {
        if (best.nu != nullptr) {
          BKE_nurb_free(best.nu);
        }
        best = fit;
      }
      else {
        BKE_nurb_free(fit.nu);
      }
    }
    if (best.nu != nullptr && !best.folded && best.g0 <= tol_g0 && best.g1 <= tol_g1) {
      break;
    }
  }
  if (best.nu == nullptr) {
    return nullptr;
  }
  if (r_dev != nullptr) {
    r_dev[0] = best.g0;
    r_dev[1] = best.g1;
  }
  if (best.folded) {
    BKE_nurb_free(best.nu);
    *r_err = "The corner patch folds over";
    return nullptr;
  }
  /* About 48 mesh rows across the patch. Finer rows cut slivers out of the cells along the
   * trim that are thin enough to turn over. */
  best.nu->resolu = short(std::clamp(48 / std::max(best.nu->pntsu - 3, 1), 2, 6));
  best.nu->resolv = short(std::clamp(48 / std::max(best.nu->pntsv - 3, 1), 2, 6));
  *r_err = nullptr;
  return best.nu;
}

}  // namespace blender
