/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Collecting the tangent chain through a seed edge, and building the fillet face for one segment of it.
 * Part of sheet_chain.inc; included there in the order the code ran in.
 */
/**
 * The tangent chain through `seed`: the coedges on side A of its edges, each ending where
 * the next one starts. The face on side A stays the same across a vertex, or the face on
 * side B does; the edge between the two faces that change there is not part of the chain.
 * `r_closed` is set when the chain comes back to `seed`. With `over_rounds` it also runs on
 * over the edges of rounds already there, which otherwise end it.
 */
void fillet_chain_collect(Curve *cu,
                                 CurveSheetEdge *seed,
                                 Vector<CurveSheetEdge *> &r_chain,
                                 bool &r_closed,
                                 const bool over_rounds)
{
  r_chain.clear();
  r_chain.append(seed);
  r_closed = false;
  auto listed = [&](const CurveSheetEdge *edge) {
    for (const CurveSheetEdge *c : r_chain) {
      if (c == edge || c->partner_edge_id == edge->edge_id) {
        return true;
      }
    }
    return false;
  };
  /* The coedge on side A that carries on from `ea` at its end, or leads into it at its start. */
  auto neighbor = [&](CurveSheetEdge *ea, const bool forward) -> CurveSheetEdge * {
    CurveSheetEdge *eb = edge_by_id(cu, ea->partner_edge_id);
    CurveSheetEdge *candidates[2] = {nullptr, nullptr};
    /* The face on A stays: the next coedge of its loop. */
    candidates[0] = loop_step(cu, ea, forward ? 1 : -1);
    /* The face on B stays: the coedge of its loop on the other side of the vertex, seen
     * from its partner on A. */
    if (CurveSheetEdge *nb = (eb != nullptr) ? loop_step(cu, eb, forward ? -1 : 1) : nullptr) {
      candidates[1] = edge_by_id(cu, nb->partner_edge_id);
    }
    for (CurveSheetEdge *c : candidates) {
      if (c == nullptr || c == ea || !coedge_is_shared(cu, c)) {
        continue;
      }
      /* The chain only carries a section along straight and circular edges. Where it would
       * run on along another curve, as along where a round meets the fillet next to it, the
       * chain ends there and the next face is its end face. */
      /* Nor along an edge whose faces the section cannot follow, as where a round runs on
       * between a fillet already there and the face it meets: there the chain ends, and that
       * fillet is its end face. Between two faces that are no fillets the ball rolls on where
       * no analytic section fits. */
      {
        const CurveSheetEdge *cp = edge_by_id(cu, c->partner_edge_id);
        const CurveSheetFace *f0 = face_by_id(cu, c->face_id);
        const CurveSheetFace *f1 = (cp != nullptr) ? face_by_id(cu, cp->face_id) : nullptr;
        const Nurb *n0 = (f0 != nullptr) ? nurb_at(cu, f0->nu_index) : nullptr;
        const Nurb *n1 = (f1 != nullptr) ? nurb_at(cu, f1->nu_index) : nullptr;
        if (!is_face_nurb(n0) || !is_face_nurb(n1)) {
          continue;
        }
        const float flat = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
        FilletSweep sw;
        FilletFaceSection s0, s1;
        const bool fit = coedge_sweep(cu, c, sw) && face_section(cu, f0, sw, flat, s0) &&
                         face_section(cu, f1, sw, flat, s1);
        /* A fillet face the ball rolled is no end face of a chain: the ball rolls on along
         * its edges too. */
        auto rolled_or_not_fillet = [&](const CurveSheetFace *f) {
          if ((f->flag & CU_SHEET_FACE_FILLET) == 0) {
            return true;
          }
          const CurveSheetCarrier *carrier = face_carrier(cu, f);
          return carrier != nullptr && carrier->kind == CU_SHEET_CARRIER_NURBS;
        };
        const bool rolls = over_rounds || (rolled_or_not_fillet(f0) && rolled_or_not_fillet(f1));
        if (!fit && !rolls) {
          continue;
        }
      }
      const int vert = forward ? ea->vert_b_id : ea->vert_a_id;
      if ((forward ? c->vert_a_id : c->vert_b_id) != vert) {
        continue;
      }
      if (forward ? chain_continues(cu, ea, c) : chain_continues(cu, c, ea)) {
        return c;
      }
    }
    return nullptr;
  };
  constexpr int max_links = 256;
  for (CurveSheetEdge *cur = seed; r_chain.size() < max_links;) {
    CurveSheetEdge *next = neighbor(cur, true);
    if (next == nullptr) {
      break;
    }
    if (next == seed) {
      r_closed = true;
      return;
    }
    if (listed(next)) {
      break;
    }
    r_chain.append(next);
    cur = next;
  }
  for (CurveSheetEdge *cur = seed; r_chain.size() < max_links;) {
    CurveSheetEdge *prev = neighbor(cur, false);
    if (prev == nullptr || listed(prev)) {
      break;
    }
    r_chain.insert(0, prev);
    cur = prev;
  }
}

/** The faces of an edge turn tangent to each other at `p`, one of its ends. */
static bool chain_faces_touch(const Nurb *na, const Nurb *nb, const float3 &p, const float stol)
{
  float3 n_a, n_b;
  if (!carrier_normal_at(na, p, stol, n_a) || !carrier_normal_at(nb, p, stol, n_b)) {
    return false;
  }
  return fabsf(math::dot(n_a, n_b)) > cosf(DEG2RADF(1.0f));
}

/** One edge of a chain while it is filleted. */
struct ChainSeg {
  CurveSheetEdge *ea = nullptr;
  CurveSheetEdge *eb = nullptr;
  CurveSheetFace *fa = nullptr;
  CurveSheetFace *fb = nullptr;
  Nurb *na = nullptr;
  Nurb *nb = nullptr;
  FilletSweep sw;
  FilletSection sec;
  /**
   * Set where no analytic section fits the edge and its faces: the ball rolls along the edge
   * instead, its stations measured by arc length from the start of the edge.
   */
  std::shared_ptr<RollRail> roll;
  /** Largest distance of the fitted fillet face from the rolling ball. */
  float fit_error = 0.0f;
  /** Stations of the start and the end vertex of the edge. */
  float s0 = 0.0f;
  float s1 = 0.0f;
  float len = 0.0f;
  /** Stations the fillet face spans, and its rational spans around a circular edge. */
  float lo = 0.0f;
  float hi = 1.0f;
  int spans = 1;
  CurveSheetFace *ff = nullptr;
  CurveSheetLoop *fl = nullptr;

  /** Point of the section at `v` (0 on A, 1 on B) carried to station `s`. */
  float3 at(const float v, const float s) const
  {
    if (roll) {
      return roll->point(v, s);
    }
    return sw.carry(sw.origin + sec.at(v), s);
  }

  /** The path of the point at `v` of the section along the edge. */
  FilletPath path(const float v) const
  {
    FilletPath p;
    if (roll) {
      p.roll = roll.get();
      p.v = v;
    }
    else {
      p.sw = &sw;
      p.p = sw.origin + sec.at(v);
    }
    return p;
  }

  /** Normalized parameter along the fillet face of station `s`. */
  float u_of(const float s) const
  {
    if (roll || !sw.turn) {
      return (s - lo) / (hi - lo);
    }
    /* A rational quadratic arc of half angle `a` reaches the angle `phi` from its middle at
     * the parameter where tan(phi / 2) = (2t - 1) tan(a / 2). */
    const float delta = (hi - lo) / float(spans);
    const int k = std::clamp(int(floorf((s - lo) / delta)), 0, spans - 1);
    const float phi = (s - lo) - (float(k) + 0.5f) * delta;
    const float t = 0.5f + 0.5f * tanf(0.5f * phi) / tanf(0.25f * delta);
    return (float(k) + t) / float(spans);
  }
};

/** The fillet face of one chain edge over the stations `lo` to `hi`. */
static Nurb *chain_fillet_nurb(ChainSeg &seg)
{
  if (seg.roll) {
    const char *err = nullptr;
    return roll_fillet_nurb(*seg.roll, seg.lo, seg.hi, seg.fit_error, &err);
  }
  const FilletSection &sec = seg.sec;
  if (!seg.sw.turn) {
    Nurb *nu = ed_nurb_new_surface(
        2, sec.count, 2, short(sec.count), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
    if (nu == nullptr) {
      return nullptr;
    }
    for (int j = 0; j < sec.count; j++) {
      for (int i = 0; i < 2; i++) {
        BPoint &bp = nu->bp[j * 2 + i];
        copy_v3_v3(bp.vec, seg.sw.carry(seg.sw.origin + sec.off[j], i == 0 ? seg.lo : seg.hi));
        bp.vec[3] = sec.weight[j];
      }
    }
    return nu;
  }
  /* Each section control point turns on a rational circle: on-curve points at the span
   * ends, the corner of their tangents between them. */
  const float sweep = seg.hi - seg.lo;
  seg.spans = (sweep <= 0.75f * float(M_PI)) ? 1 : int(ceilf(sweep / (0.5f * float(M_PI))));
  const int spans = seg.spans;
  const float delta = sweep / float(spans);
  const float wm = cosf(0.5f * delta);
  const int pntsu = 2 * spans + 1;
  Nurb *nu = ed_nurb_new_surface(
      pntsu, sec.count, 3, short(sec.count), CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (nu == nullptr) {
    return nullptr;
  }
  if (spans > 1) {
    /* Double inner knots: each span is one exact arc. */
    float *knots = nu->knotsu;
    int k = 0;
    for (int i = 0; i < 3; i++) {
      knots[k++] = 0.0f;
    }
    for (int i = 1; i < spans; i++) {
      knots[k++] = float(i);
      knots[k++] = float(i);
    }
    for (int i = 0; i < 3; i++) {
      knots[k++] = float(spans);
    }
    BLI_assert(k == KNOTSU(nu));
    nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
  }
  for (int j = 0; j < sec.count; j++) {
    const float3 p = seg.sw.origin + sec.off[j];
    const float3 axis_point = seg.sw.center + seg.sw.dir * math::dot(p - seg.sw.center, seg.sw.dir);
    for (int k = 0; k <= spans; k++) {
      BPoint &bp = nu->bp[j * pntsu + 2 * k];
      copy_v3_v3(bp.vec, seg.sw.carry(p, seg.lo + float(k) * delta));
      bp.vec[3] = sec.weight[j];
    }
    for (int k = 0; k < spans; k++) {
      const float3 q = seg.sw.carry(p, seg.lo + (float(k) + 0.5f) * delta);
      BPoint &bp = nu->bp[j * pntsu + 2 * k + 1];
      copy_v3_v3(bp.vec, axis_point + (q - axis_point) / wm);
      bp.vec[3] = sec.weight[j] * wm;
    }
  }
  return nu;
}

