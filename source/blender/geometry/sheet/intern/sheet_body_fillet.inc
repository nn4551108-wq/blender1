/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The Edge Fillet operator: chain collection, one edge, the whole selection, and the other surface
 * operators beside it. Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

/** `FILLET_WHY=1` prints which check rejected a chain. Silent otherwise. */
static bool fillet_why_on()
{
  const char *env = getenv("FILLET_WHY");
  return env != nullptr && env[0] != '\0' && env[0] != '0';
}

static FilletCornerKind fillet_corner_kind(const int ends, const int valence)
{
  if (ends < 2) {
    return FILLET_CORNER_END;
  }
  return (ends == 2 && valence == 3) ? FILLET_CORNER_MITER : FILLET_CORNER_BLEND;
}

static const char *fillet_corner_kind_name(const FilletCornerKind kind)
{
  switch (kind) {
    case FILLET_CORNER_END:
      return "end";
    case FILLET_CORNER_MITER:
      return "miter";
    case FILLET_CORNER_BLEND:
      return "blend";
  }
  return "end";
}

/** "miter 2/3 x+v": kind, chains over shared edges, and the edges convex (x), concave (v) or
 * not told (?). */
static std::string fillet_corner_label(const FilletCorner &c)
{
  std::string label = fillet_corner_kind_name(c.kind);
  label += " " + std::to_string(c.ends) + "/" + std::to_string(c.valence) + " ";
  label += std::string(size_t(c.convex), 'x') + std::string(size_t(c.concave), 'v') +
           std::string(size_t(c.unknown), '?');
  return label;
}

/**
 * The coedges the fillet starts from: `want` (an edge or a shared edge id), else every
 * selected shared edge, else the first one. Ids, not pointers: each fillet removes the
 * coedges around the edge it rounds.
 */
Vector<int> fillet_todo(Curve *cu, const int want)
{
  Vector<int> todo;
  bool any_selected = false;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.flag & CU_SHEET_EDGE_SELECT) {
      any_selected = true;
      break;
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id == 0) {
      continue;
    }
    if (edge.edge_id > edge.partner_edge_id) {
      continue;
    }
    /* An edge is named by either of its coedges. */
    if (want != 0 && edge.edge_id != want && edge.partner_edge_id != want &&
        edge.shared_edge_id != want)
    {
      continue;
    }
    if (want == 0 && any_selected && (edge.flag & CU_SHEET_EDGE_SELECT) == 0) {
      CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      if (partner == nullptr || (partner->flag & CU_SHEET_EDGE_SELECT) == 0) {
        continue;
      }
    }
    todo.append(edge.edge_id);
    if (want == 0 && !any_selected) {
      break;
    }
  }
  return todo;
}

static int sheet_open_edges(const Curve *cu)
{
  int open = 0;
  const float tol = sheet_tol_of(cu);
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id != 0) {
      continue;
    }
    /* A natural pole is a parameter boundary collapsed to one point, not an opening.
     * Keep this criterion identical to the solid validator's missing-partner check. */
    const CurveSheetCurve *curve = curve_by_id(const_cast<Curve *>(cu), edge.curve_id);
    const bool pole = curve != nullptr && curve->co != nullptr && curve->co_num >= 2 &&
                      curve_length(curve) <= tol * 0.5f && edge.vert_a_id != 0 &&
                      edge.vert_a_id == edge.vert_b_id;
    open += !pole;
  }
  return open;
}

/** A copy of the sheet of `ob` to go back to: #BKE_curve_sheet_swap it in, then free it. */
Curve *sheet_snapshot(Object *ob)
{
  Curve *snap = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, static_cast<ID *>(ob->data), nullptr, LIB_ID_COPY_LOCALIZE));
  /* Where the topology log was, so that going back also takes back what the log learned. */
  sheet_delta_snapshot_mark(snap, id_cast<Curve *>(ob->data));
  return snap;
}

/** Put the sheet of `snap` back on `ob`, keeping `snap` for another time. */
void sheet_restore(Object *ob, const Curve *snap)
{
  if (ob == nullptr || ob->data == nullptr || snap == nullptr) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Curve *again = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &snap->id, nullptr, LIB_ID_COPY_LOCALIZE));
  /* A failed copy used to be passed straight into the swap, which reads the curve at a null
   * pointer. Leave the sheet as it is instead. */
  if (again == nullptr) {
    return;
  }
  BKE_curve_sheet_swap(cu, again);
  BKE_id_free(nullptr, again);
  sheet_delta_snapshot_rewind(snap, cu);
}

/** Round one chain. */
static bool sheet_fillet_one_chain(Object *ob,
                                   const int id,
                                   Vector<CurveSheetEdge *> &chain,
                                   const bool closed,
                                   const FilletOpts &o,
                                   const char **r_why,
                                   FilletBlend *blend = nullptr,
                                   const bool in_group = false,
                                   FilletStage *r_stage = nullptr)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetEdge *edge = chain.first();
  const int links = int(chain.size());
  /* Only the chain fillet stops short of a vertex blend. */
  if (blend != nullptr && !closed) {
    return sheet_fillet_chain(
        ob, chain, closed, o.radius, o.chamfer, o.numeric, r_why, blend, in_group, r_stage);
  }
  /* One edge: a whole circle, a straight edge, or an arc, which only the chain fillet
   * rounds. */
  const bool single = links == 1 && !closed;
  const bool ring = single && edge->vert_a_id == edge->vert_b_id;
  if (ring) {
    return sheet_fillet_ring(ob, edge, o.radius, o.chamfer, o.numeric, r_why);
  }
  if (single && !o.numeric && !coedge_is_arc(cu, edge)) {
    bool ok = sheet_fillet_one(ob, edge, o.radius, o.chamfer, r_why);
    /* The chain fillet finds where the fillet meets an end face that is tangent to a face
     * of the edge, as a fillet already there is, which the single edge fillet misses, and
     * rolls the ball where the edge or its faces have no analytic section. Both are found
     * before anything changes, so only then is a second try made. */
    const bool retry = STREQ(*r_why, "Fillet works on straight edges so far") ||
                       STREQ(*r_why,
                             "Fillet works on planes and on cylinders along the edge so "
                             "far") ||
                       (o.tangent_chain &&
                        STREQ(*r_why,
                              "The fillet does not reach the face at a corner of the edge"));
    if (!ok && retry) {
      if (CurveSheetEdge *again = edge_by_id(cu, id)) {
        const char *why_chain = *r_why;
        ok = sheet_fillet_chain(ob,
                                {again},
                                false,
                                o.radius,
                                o.chamfer,
                                false,
                                &why_chain,
                                nullptr,
                                in_group,
                                r_stage);
        if (!ok) {
          *r_why = why_chain;
        }
      }
    }
    return ok;
  }
  return sheet_fillet_chain(
      ob, chain, closed, o.radius, o.chamfer, o.numeric, r_why, nullptr, in_group, r_stage);
}

/**
 * Round the chains through `todo`, one at a time. A chain that fails, or that leaves a closed
 * sheet open, is undone before the next one: a fillet can fail after it has cut faces back.
 */
FilletResult sheet_fillet_apply(Object *ob, const Span<int> todo, const FilletOpts &o)
{
  FilletResult res;
  /* The corner constructors leave what they tried here; see CornerTrace. */
  Vector<CornerTrace> traces;
  SheetKernelState &state = sheet_state();
  Vector<CornerTrace> *outer_traces = state.corner_traces;
  state.corner_traces = &traces;
  BLI_SCOPED_DEFER([&]() { state.corner_traces = outer_traces; });
  Curve *cu = id_cast<Curve *>(ob->data);
  /* The chamfer's second distance reaches the section solver through the state. */
  const float outer_distance_b = state.chamfer_distance_b;
  state.chamfer_distance_b = o.distance_b;
  BLI_SCOPED_DEFER([&]() { state.chamfer_distance_b = outer_distance_b; });
  const bool profile = sheet_profile_enabled();
  const double profile_start = profile ? BLI_time_now_seconds() : 0.0;
  const double plan_start = profile_start;
  double plan_ms = 0.0, lookup_ms = 0.0, snapshot_ms = 0.0, fillet_ms = 0.0;
  double blend_close_ms = 0.0, rollback_ms = 0.0, audit_ms = 0.0;
  int group_attempts = 0, group_fallbacks = 0;
  /* Every chain is found on the sheet as it is now, before any fillet. Collected after one,
   * a chain would run on over the rounds just made, and the result would depend on which edge
   * came first. A link is kept as its samples: a fillet cuts the edges next to it back and
   * gives the pieces new ids, and the edge still to round is the one through the old middle,
   * running the same way. */
  struct Link {
    Vector<float3> pts;
    float3 mid;
    float3 dir;
    /** The shared edge as it was when the chain was planned, before later fillets gave it a new
     * id. */
    int edge_id = 0;
    int partner_edge_id = 0;
  };
  struct Planned {
    float radius = 0;
    Vector<Link> links;
    bool closed = false;
    float len = 0.0f;
    /** The end vertices of an open chain, as they are now, and where they are. */
    int end_vert[2] = {0, 0};
    float3 end_co[2];
    /**
     * How far the fillet reaches across each face from the edge, at each end, for a unit
     * radius: `2 cos^2(a / 2)` with `a` the angle between the faces there. Negative when the
     * faces could not be read. Orders the two chains of a miter: see `miter_order`.
     */
    float end_reach[2] = {-1.0f, -1.0f};
    /** +1 where the edge is convex at that end, -1 concave, 0 when it could not be told. */
    int end_convex[2] = {0, 0};
  };
  struct EndShape {
    float reach = -1.0f;
    int convex = 0;
  };
  /* The faces of `c` near its end at `at_end` (0: its start): how far a fillet reaches across
   * them, and whether the edge is convex there. Convex where face B leaves the edge against
   * the outward normal of face A, as the side of a box leaves its top going down. */
  auto end_shape_of = [&](const CurveSheetEdge *c, const bool at_end) -> EndShape {
    EndShape shape;
    const CurveSheetEdge *p = edge_by_id(cu, c->partner_edge_id);
    const CurveSheetFace *fa = face_by_id(cu, c->face_id);
    const CurveSheetFace *fb = (p != nullptr) ? face_by_id(cu, p->face_id) : nullptr;
    const Nurb *na = (fa != nullptr) ? nurb_at(cu, fa->nu_index) : nullptr;
    const Nurb *nb = (fb != nullptr) ? nurb_at(cu, fb->nu_index) : nullptr;
    Vector<float3> pts;
    if (na == nullptr || nb == nullptr || !coedge_points(cu, c, pts) || pts.size() < 2) {
      return shape;
    }
    if (at_end) {
      std::reverse(pts.begin(), pts.end());
    }
    float len = 0.0f;
    for (int i = 0; i + 1 < pts.size(); i++) {
      len += math::distance(pts[i], pts[i + 1]);
    }
    /* A point a tenth of the way in from the end: near the vertex, not on it, where the
     * probes of face_inward_dir would land on the faces beyond. */
    const float want = 0.1f * len;
    float walked = 0.0f;
    float3 q = pts.first();
    float3 t = pts[1] - pts[0];
    for (int i = 0; i + 1 < pts.size(); i++) {
      const float step = math::distance(pts[i], pts[i + 1]);
      if (walked + step >= want && step > 0.0f) {
        q = math::interpolate(pts[i], pts[i + 1], (want - walked) / step);
        t = pts[i + 1] - pts[i];
        break;
      }
      walked += step;
    }
    if (math::length(t) < 1.0e-12f) {
      return shape;
    }
    t = math::normalize(t);
    const float stol = sheet_sample_tol(cu);
    float3 n_a, n_b, d_a, d_b;
    if (!carrier_normal_at(na, q, stol, n_a) || !carrier_normal_at(nb, q, stol, n_b) ||
        !face_inward_dir(cu, fa, na, n_a, t, q, len, d_a) ||
        !face_inward_dir(cu, fb, nb, n_b, t, q, len, d_b))
    {
      return shape;
    }
    const float c_ab = std::clamp(math::dot(d_a, d_b), -1.0f, 1.0f);
    const float half = 0.5f * acosf(c_ab);
    shape.reach = 2.0f * cosf(half) * cosf(half);
    if (fa->sense != 0) {
      const float bend = math::dot(n_a * float(fa->sense), d_b);
      shape.convex = (bend < -1.0e-4f) ? 1 : (bend > 1.0e-4f) ? -1 : 0;
    }
    return shape;
  };
  Vector<Planned> plan;
  /** Per planned chain: it was made, alone or with its group. Sized once the plan is final. */
  Vector<bool> plan_made;
  {
    Vector<int> done;
    for (const int id : todo) {
      if (done.contains(id)) {
        continue;
      }
      CurveSheetEdge *edge = edge_by_id(cu, id);
      if (edge == nullptr || edge->partner_edge_id == 0) {
        res.skipped++;
        continue;
      }
      Vector<CurveSheetEdge *> chain = {edge};
      Planned p;
      p.radius = o.radius;
      auto radius_of = [&](const CurveSheetEdge &link) -> std::optional<float> {
        for (const auto &[id, radius] : o.edge_radii) {
          if (id == link.edge_id || id == link.partner_edge_id) {
            return radius;
          }
        }
        return std::nullopt;
      };
      if (const auto radius = radius_of(*edge)) {
        p.radius = *radius;
      }
      if (!(p.radius > 0 && std::isfinite(p.radius))) {
        res.why = "Every selected edge radius must be finite and positive";
        return res;
      }
      if (o.tangent_chain) {
        fillet_chain_collect(cu, edge, chain, p.closed);
      }
      for (const CurveSheetEdge *link : chain) {
        if (const auto radius = radius_of(*link)) {
          if (std::abs(*radius - p.radius) > 1e-6f * std::max(1.0f, p.radius)) {
            res.why = "A tangent chain has conflicting per-edge radii";
            return res;
          }
        }
        done.append(link->edge_id);
        done.append(link->partner_edge_id);
        Link l;
        if (!coedge_points(cu, link, l.pts) || l.pts.size() < 2) {
          continue;
        }
        for (int i = 0; i + 1 < l.pts.size(); i++) {
          p.len += math::distance(l.pts[i], l.pts[i + 1]);
        }
        /* Half way along, not the middle sample: a piece split off a circle keeps its samples
         * bunched toward one end, and a fillet next to it that cuts that end back then takes
         * the point the edge is found again by. */
        {
          float len = 0.0f;
          for (int i = 0; i + 1 < l.pts.size(); i++) {
            len += math::distance(l.pts[i], l.pts[i + 1]);
          }
          float walked = 0.0f;
          l.mid = l.pts.first();
          for (int i = 0; i + 1 < l.pts.size(); i++) {
            const float step = math::distance(l.pts[i], l.pts[i + 1]);
            if (walked + step >= 0.5f * len && step > 0.0f) {
              l.mid = math::interpolate(l.pts[i], l.pts[i + 1], (0.5f * len - walked) / step);
              break;
            }
            walked += step;
          }
        }
        l.dir = l.pts.last() - l.pts.first();
        if (math::length_squared(l.dir) < 1.0e-18f) {
          /* A whole circle: the way round at its middle. */
          const int m = int(l.pts.size()) / 2;
          l.dir = l.pts[std::min(m + 1, int(l.pts.size()) - 1)] - l.pts[std::max(m - 1, 0)];
        }
        l.edge_id = link->edge_id;
        l.partner_edge_id = link->partner_edge_id;
        p.links.append(std::move(l));
      }
      if (!p.closed) {
        const int ends[2] = {chain.first()->vert_a_id, chain.last()->vert_b_id};
        for (int e = 0; e < 2; e++) {
          if (const CurveSheetVertex *v = vert_by_id(cu, ends[e])) {
            p.end_vert[e] = ends[e];
            p.end_co[e] = float3(v->co);
          }
        }
        for (int e = 0; e < 2; e++) {
          const EndShape shape = end_shape_of((e == 0) ? chain.first() : chain.last(), e == 1);
          p.end_reach[e] = shape.reach;
          p.end_convex[e] = shape.convex;
        }
      }
      if (!p.links.is_empty()) {
        plan.append(std::move(p));
      }
    }
  }
  Map<int, int> ends_at;
  for (const Planned &p : plan) {
    if (p.end_vert[0] != 0) {
      ends_at.lookup_or_add(p.end_vert[0], 0)++;
    }
    if (p.end_vert[1] != 0 && p.end_vert[1] != p.end_vert[0]) {
      ends_at.lookup_or_add(p.end_vert[1], 0)++;
    }
  }
  /* Shared edges at each vertex, before any fillet. */
  Map<int, int> valence;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id != 0 && edge.edge_id < edge.partner_edge_id &&
        edge.vert_a_id != edge.vert_b_id)
    {
      valence.lookup_or_add(edge.vert_a_id, 0)++;
      valence.lookup_or_add(edge.vert_b_id, 0)++;
    }
  }
  /* Unequal radii may meet at a two-chain miter of a trivalent vertex. The first round must
   * contain the complete second end section (ordered below). Vertex blend patches still need
   * equal radii; reject those whole tables before any mutation. */
  for (const Planned &a : plan) {
    for (const Planned &b : plan) {
      if (&a == &b || std::abs(a.radius - b.radius) < 1e-6f) {
        continue;
      }
      for (const int va : a.end_vert) {
        for (const int vb : b.end_vert) {
          if (va != 0 && va == vb) {
            if (ends_at.lookup_default(va, 0) != 2 || valence.lookup_default(va, 0) != 3 ||
                o.chamfer)
            {
              res.why = "Unequal radii at a shared corner require a two-edge trivalent miter";
              return res;
            }
          }
        }
      }
    }
  }
  /* Long chains first, then by place: the same edges give the same result in any order. */
  std::stable_sort(plan.begin(), plan.end(), [](const Planned &a, const Planned &b) {
    if (fabsf(a.len - b.len) > 1.0e-5f * std::max(a.len, b.len)) {
      return a.len > b.len;
    }
    const float3 &ma = a.links.first().mid;
    const float3 &mb = b.links.first().mid;
    if (ma.x != mb.x) {
      return ma.x < mb.x;
    }
    if (ma.y != mb.y) {
      return ma.y < mb.y;
    }
    return ma.z < mb.z;
  });
  if (profile) {
    plan_ms = (BLI_time_now_seconds() - plan_start) * 1000.0;
  }
  auto pairs_of = [](const Planned &p) {
    Vector<float3> pairs;
    for (const Link &l : p.links) {
      for (int i = 0; i + 1 < l.pts.size(); i++) {
        pairs.append(l.pts[i]);
        pairs.append(l.pts[i + 1]);
      }
    }
    return pairs;
  };
  /* The coedge that the planned edge became. The delta (and the tags it already committed)
   * names it; the old middle only confirms the piece. Two different edges both within tolerance
   * is a miss, not a nearer-one guess. */
  auto find_again = [&](const Link &l) -> CurveSheetEdge * {
    const float tol = std::max(4.0f * sheet_sample_tol(cu), 1.0e-5f);
    Vector<int> ids;
    sheet_delta_lineage(cu, l.edge_id, ids);
    sheet_delta_lineage(cu, l.partner_edge_id, ids);
    CurveSheetEdge *verified = nullptr;
    int verified_shared = 0;
    auto distance_to = [&](const CurveSheetEdge *edge) {
      Vector<float3> pts;
      float best = 1.0e30f;
      if (!coedge_points(cu, edge, pts)) {
        return best;
      }
      for (int i = 0; i + 1 < pts.size(); i++) {
        float3 closest;
        closest_to_line_segment_v3(closest, l.mid, pts[i], pts[i + 1]);
        best = std::min(best, math::distance(closest, l.mid));
      }
      return best;
    };
    for (const int id : ids) {
      CurveSheetEdge *edge = edge_by_id(cu, id);
      if (edge == nullptr || edge->partner_edge_id == 0 || edge->edge_id > edge->partner_edge_id) {
        continue;
      }
      if (distance_to(edge) > tol) {
        continue;
      }
      const int shared = std::min(edge->edge_id, edge->partner_edge_id);
      if (verified != nullptr && shared != verified_shared) {
        return nullptr;
      }
      verified = edge;
      verified_shared = shared;
    }
    if (verified == nullptr) {
      return nullptr;
    }
    Vector<float3> pts;
    coedge_points(cu, verified, pts);
    float3 dir = pts.last() - pts.first();
    if (math::length_squared(dir) < 1.0e-18f && pts.size() >= 3) {
      const int m = int(pts.size()) / 2;
      dir = pts[m + 1] - pts[m - 1];
    }
    return (math::dot(dir, l.dir) < 0.0f) ? edge_by_id(cu, verified->partner_edge_id) : verified;
  };

  auto chain_again = [&](const Planned &p) {
    const double lookup_start = profile ? BLI_time_now_seconds() : 0.0;
    Vector<CurveSheetEdge *> chain;
    for (const Link &l : p.links) {
      if (CurveSheetEdge *edge = find_again(l)) {
        chain.append(edge);
      }
    }
    if (profile) {
      lookup_ms += (BLI_time_now_seconds() - lookup_start) * 1000.0;
    }
    return chain;
  };
  /* FILLET_WHY: the open coedges a fillet left, before it is taken back. */
  auto print_open_edges = [&]() {
    if (!fillet_why_on()) {
      return;
    }
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.partner_edge_id != 0) {
        continue;
      }
      const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
      const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
      const CurveSheetFace *f = face_by_id(cu, edge.face_id);
      fprintf(stderr,
              "FILLET_WHY open e=%d face=%d fillet=%d corner=%d loop=%d curve=%d %d->%d "
              "(%.4f,%.4f,%.4f)->(%.4f,%.4f,%.4f)\n",
              edge.edge_id,
              edge.face_id,
              int(f != nullptr && (f->flag & CU_SHEET_FACE_FILLET) != 0),
              int(f != nullptr && (f->flag & CU_SHEET_FACE_CORNER) != 0),
              edge.loop_id,
              edge.curve_id,
              edge.vert_a_id,
              edge.vert_b_id,
              va ? double(va->co[0]) : 0.0,
              va ? double(va->co[1]) : 0.0,
              va ? double(va->co[2]) : 0.0,
              vb ? double(vb->co[0]) : 0.0,
              vb ? double(vb->co[1]) : 0.0,
              vb ? double(vb->co[2]) : 0.0);
    }
  };
  auto run_single = [&](const Planned &p, const bool in_group = false) {
    const int links = int(p.links.size());
    Vector<CurveSheetEdge *> chain = chain_again(p);
    Vector<float3> chain_pts = pairs_of(p);
    if (chain.size() != p.links.size()) {
      res.skipped += links;
      res.why = "The edge is gone: a fillet next to it took it away";
      FilletSkip skip;
      skip.pairs = std::move(chain_pts);
      skip.stage = FILLET_STAGE_CHAIN;
      skip.why = res.why;
      skip.end_vert[0] = p.end_vert[0];
      skip.end_vert[1] = p.end_vert[1];
      res.skipped_edges.append(std::move(skip));
      return;
    }
    const int open_before = sheet_open_edges(cu);
    const double snapshot_start = profile ? BLI_time_now_seconds() : 0.0;
    Curve *snap = sheet_snapshot(ob);
    if (profile) {
      snapshot_ms += (BLI_time_now_seconds() - snapshot_start) * 1000.0;
    }
    const char *why = res.why;
    FilletStage stage = FILLET_STAGE_CHAIN;
    const double fillet_start = profile ? BLI_time_now_seconds() : 0.0;
    FilletOpts options = o;
    options.radius = p.radius;
    bool ok = sheet_fillet_one_chain(
        ob, chain.first()->edge_id, chain, p.closed, options, &why, nullptr, in_group, &stage);
    if (profile) {
      fillet_ms += (BLI_time_now_seconds() - fillet_start) * 1000.0;
    }
    const double audit_start = profile ? BLI_time_now_seconds() : 0.0;
    if (ok && sheet_open_edges(cu) > open_before) {
      ok = false;
      why = "The fillet left the solid open";
      stage = FILLET_STAGE_COMMIT;
      print_open_edges();
    }
    if (ok) {
      sheet_validate(ob, "fillet.commit");
      res.made += links;
      plan_made[&p - plan.data()] = true;
      if (profile) {
        audit_ms += (BLI_time_now_seconds() - audit_start) * 1000.0;
      }
    }
    else {
      if (profile) {
        audit_ms += (BLI_time_now_seconds() - audit_start) * 1000.0;
      }
      const double rollback_start = profile ? BLI_time_now_seconds() : 0.0;
      sheet_restore(ob, snap);
      cu = id_cast<Curve *>(ob->data);
      sheet_validate(ob, "fillet.rollback");
      if (profile) {
        rollback_ms += (BLI_time_now_seconds() - rollback_start) * 1000.0;
      }
      res.skipped += links;
      res.why = why;
      if (fillet_why_on()) {
        const float3 &mid = p.links.first().mid;
        fprintf(stderr,
                "FILLET_WHY single-fail edge=%d mid=(%.4f,%.4f,%.4f) in_group=%d stage=%s %s\n",
                chain.first()->edge_id,
                double(mid.x),
                double(mid.y),
                double(mid.z),
                int(in_group),
                fillet_stage_name(stage),
                (why != nullptr) ? why : "");
      }
      FilletSkip skip;
      skip.pairs = std::move(chain_pts);
      skip.stage = stage;
      skip.why = (why != nullptr) ? why : "";
      skip.end_vert[0] = p.end_vert[0];
      skip.end_vert[1] = p.end_vert[1];
      res.skipped_edges.append(std::move(skip));
    }
    BKE_id_free(nullptr, snap);
  };
  /* Vertex blends: vertices where separate selected chains meet. The chains through them are
   * made together, joined into one group where a chain runs from one such vertex to another. */
  const int plan_num = int(plan.size());
  plan_made = Vector<bool>(plan_num, false);
  /* Two fillets that meet where a third edge stays sharp are mitred, as in other modelers: the
   * second is made after the first and ends on its face, along the curve where the two meet.
   * No patch belongs there, and the one a vertex blend tries leaves a crease it cannot follow.
   * Only where three or more selected chains meet, or more edges run into the corner, is the
   * corner a blend.
   *
   * The corner table: every vertex where chains end gets one row, read from how many chains
   * end there, how many shared edges meet there, and which of the filleted edges are convex.
   * The row decides how the corner is made; the label names it in reports and the corner log
   * (FILLET_CORNER_LOG), so a survey can count outcomes per kind of corner rather than per
   * message. */
  Map<int, FilletCorner> corners;
  for (const auto item : ends_at.items()) {
    FilletCorner c;
    c.vert = item.key;
    c.ends = item.value;
    c.valence = valence.lookup_default(item.key, 0);
    for (const Planned &p : plan) {
      for (int e = 0; e < 2; e++) {
        if (p.end_vert[e] != c.vert) {
          continue;
        }
        c.co = p.end_co[e];
        if (p.end_convex[e] > 0) {
          c.convex++;
        }
        else if (p.end_convex[e] < 0) {
          c.concave++;
        }
        else {
          c.unknown++;
        }
      }
    }
    c.kind = fillet_corner_kind(c.ends, c.valence);
    corners.add(c.vert, c);
  }
  auto is_blend = [&](const int v) {
    const FilletCorner *c = (v != 0) ? corners.lookup_ptr(v) : nullptr;
    return c != nullptr && c->kind == FILLET_CORNER_BLEND;
  };
  /* Miter vertices: two chains end there and a third edge stays sharp. The chain made second
   * carries its end section along its edge onto the first fillet, and that is a miter only
   * when every point of the section lands on it. Across the face the two edges share, a
   * fillet reaches 2 r cos^2(a / 2) from its edge, `a` the angle between its faces; the second
   * section spans the reach of its own fillet. So the chain that reaches further - the
   * sharper edge - goes first, and the blunter one lands on it whole. The other way round the
   * section runs off the first fillet onto the face beyond, misses, and the chain falls back
   * to stopping short and a thin-plate patch: the four-sided gap of a bore through a plate
   * (fail2.blend) filled at a small radius and badly, and refused at the default one. Equal
   * reaches (the orthogonal box corner) keep the order they had: both land whole.
   * `FILLET_MITER_ORDER=0` keeps the plain order, to measure what this is worth. It is a
   * diagnostic, not a setting. */
  static const bool miter_order = []() {
    const char *env = getenv("FILLET_MITER_ORDER");
    return env == nullptr || env[0] != '0';
  }();
  if (miter_order) {
    const int count = int(plan.size());
    Vector<Vector<int>> after(count);
    Vector<int> indegree(count, 0);
    for (const auto item : corners.items()) {
      const int v = item.key;
      if (item.value.kind != FILLET_CORNER_MITER) {
        continue;
      }
      int at[2] = {-1, -1};
      int end_of[2] = {0, 0};
      int found = 0;
      for (int i = 0; i < count && found < 2; i++) {
        for (int e = 0; e < 2; e++) {
          if (plan[i].end_vert[e] == v) {
            at[found] = i;
            end_of[found] = e;
            found++;
            break;
          }
        }
      }
      if (found != 2 || at[0] == at[1]) {
        continue;
      }
      const float r0 = plan[at[0]].radius * plan[at[0]].end_reach[end_of[0]];
      const float r1 = plan[at[1]].radius * plan[at[1]].end_reach[end_of[1]];
      if (r0 < 0.0f || r1 < 0.0f || fabsf(r0 - r1) <= 0.02f * std::max(r0, r1)) {
        continue;
      }
      const int first = (r0 > r1) ? at[0] : at[1];
      const int second = (r0 > r1) ? at[1] : at[0];
      after[first].append(second);
      indegree[second]++;
      if (fillet_why_on()) {
        fprintf(stderr,
                "FILLET_WHY miter-order vert=%d first=%d (reach %.3f) second=%d (reach %.3f)\n",
                v,
                first,
                double(std::max(r0, r1)),
                second,
                double(std::min(r0, r1)));
      }
    }
    /* The order they had, as far as the miters allow; a cycle of miters keeps it. */
    Vector<int> order;
    Vector<bool> placed(count, false);
    while (order.size() < count) {
      int pick = -1;
      for (int i = 0; i < count; i++) {
        if (!placed[i] && indegree[i] == 0) {
          pick = i;
          break;
        }
      }
      if (pick < 0) {
        if (!o.edge_radii.is_empty()) {
          res.why = "Miter radius constraints form a cyclic solve order";
          return res;
        }
        for (int i = 0; i < count; i++) {
          if (!placed[i]) {
            pick = i;
            break;
          }
        }
      }
      placed[pick] = true;
      order.append(pick);
      for (const int j : after[pick]) {
        indegree[j]--;
      }
    }
    Vector<Planned> sorted;
    for (const int i : order) {
      sorted.append(std::move(plan[i]));
    }
    plan = std::move(sorted);
  }
  if (fillet_why_on()) {
    for (int i = 0; i < plan.size(); i++) {
      const float3 &mid = plan[i].links.first().mid;
      fprintf(stderr,
              "FILLET_WHY plan %d mid=(%.4f,%.4f,%.4f) links=%d ends=%d,%d reach=%.3f,%.3f\n",
              i,
              double(mid.x),
              double(mid.y),
              double(mid.z),
              int(plan[i].links.size()),
              plan[i].end_vert[0],
              plan[i].end_vert[1],
              double(plan[i].end_reach[0]),
              double(plan[i].end_reach[1]));
    }
  }
  Vector<int> group(plan_num);
  for (int i = 0; i < plan_num; i++) {
    group[i] = (is_blend(plan[i].end_vert[0]) || is_blend(plan[i].end_vert[1])) ? i : -1;
  }
  auto root = [&](int i) {
    while (group[i] != i) {
      i = group[i];
    }
    return i;
  };
  for (int i = 0; i < plan_num; i++) {
    for (int j = i + 1; j < plan_num; j++) {
      if (group[i] < 0 || group[j] < 0) {
        continue;
      }
      bool share = false;
      for (const int a : plan[i].end_vert) {
        for (const int b : plan[j].end_vert) {
          share |= a == b && is_blend(a);
        }
      }
      if (share) {
        group[root(j)] = root(i);
      }
    }
  }
  const float vert_tol = std::max(4.0f * sheet_sample_tol(cu), 1.0e-5f);
  auto vert_at = [&](const float3 &co) {
    int best = 0;
    float best_d = vert_tol;
    for (const CurveSheetVertex &v : cu->sheet_verts) {
      const float d = math::distance(float3(v.co), co);
      if (d <= best_d) {
        best_d = d;
        best = v.vert_id;
      }
    }
    return best;
  };
  /* All the chains of a group, and then the corners at its vertex blends. A corner that does
   * not close comes back as the chains without it, for the caller to keep if rounding the
   * chains one at a time leaves more behind than that. `FILLET_DEGRADE=0` takes this back to
   * the older answer, that a corner which does not close takes its chains with it, so the two
   * can be measured against each other. It is a diagnostic, not a setting. */
  static const bool degrade = []() {
    const char *env = getenv("FILLET_DEGRADE");
    return env == nullptr || env[0] != '0';
  }();
  enum GroupOutcome { GROUP_OK, GROUP_FAILED, GROUP_CORNER_OPEN };
  auto run_group_at = [&](const Span<int> members,
                          const float scale,
                          const char **r_why,
                          FilletStage *r_stage,
                          Vector<int> &degraded,
                          int &r_made,
                          Curve **r_kept) -> GroupOutcome {
    group_attempts++;
    *r_kept = nullptr;
    r_made = 0;
    const int open_before = sheet_open_edges(cu);
    const double snapshot_start = profile ? BLI_time_now_seconds() : 0.0;
    Curve *snap = sheet_snapshot(ob);
    if (profile) {
      snapshot_ms += (BLI_time_now_seconds() - snapshot_start) * 1000.0;
    }
    *r_stage = FILLET_STAGE_CHAIN;
    FilletBlend blend;
    blend.scale = scale;
    blend.setback_fixed = o.setback;
    blend.chamfer = o.chamfer;
    for (const int i : members) {
      for (int e = 0; e < 2; e++) {
        if (is_blend(plan[i].end_vert[e])) {
          const int v = vert_at(plan[i].end_co[e]);
          if (v != 0 && !blend.verts.contains(v)) {
            blend.verts.append(v);
          }
        }
      }
    }
    bool ok = !blend.verts.is_empty();
    int made = 0;
    const double fillet_start = profile ? BLI_time_now_seconds() : 0.0;
    for (const int i : members) {
      if (!ok) {
        break;
      }
      Vector<CurveSheetEdge *> chain = chain_again(plan[i]);
      if (chain.size() != plan[i].links.size()) {
        *r_why = "The edge is gone: a fillet next to it took it away";
        ok = false;
        break;
      }
      FilletOpts options = o;
      options.radius = plan[i].radius;
      ok = sheet_fillet_one_chain(ob,
                                  chain.first()->edge_id,
                                  chain,
                                  plan[i].closed,
                                  options,
                                  r_why,
                                  &blend,
                                  true,
                                  r_stage);
      made += int(plan[i].links.size());
    }
    /* The chains are in. A copy here is what a corner that does not close goes back to: the
     * fillets stay, whatever the corner had begun to cut does not. */
    Curve *snap_chains = nullptr;
    if (ok) {
      const double blend_start = profile ? BLI_time_now_seconds() : 0.0;
      snap_chains = sheet_snapshot(ob);
      ok = sheet_fillet_blend_close(ob, blend, r_why);
      if (!ok) {
        /* The chains are made; the corner between them is what did not close. */
        *r_stage = FILLET_STAGE_CORNER;
      }
      if (profile) {
        blend_close_ms += (BLI_time_now_seconds() - blend_start) * 1000.0;
      }
    }
    if (profile) {
      fillet_ms += (BLI_time_now_seconds() - fillet_start) * 1000.0;
    }
    const double audit_start = profile ? BLI_time_now_seconds() : 0.0;
    if (ok && sheet_open_edges(cu) > open_before) {
      ok = false;
      *r_why = "The fillet left the solid open";
      *r_stage = FILLET_STAGE_COMMIT;
      print_open_edges();
    }
    if (ok) {
      sheet_validate(ob, "fillet-blend.commit");
      res.made += made;
      for (const int i : members) {
        plan_made[i] = true;
      }
      if (profile) {
        audit_ms += (BLI_time_now_seconds() - audit_start) * 1000.0;
      }
      if (snap_chains != nullptr) {
        BKE_id_free(nullptr, snap_chains);
      }
      BKE_id_free(nullptr, snap);
      r_made = made;
      return GROUP_OK;
    }
    if (fillet_why_on()) {
      fprintf(stderr,
              "FILLET_WHY group-fail scale=%.3g stage=%s made=%d %s\n",
              double(scale),
              fillet_stage_name(*r_stage),
              made,
              (*r_why != nullptr) ? *r_why : "");
    }
    if (profile) {
      audit_ms += (BLI_time_now_seconds() - audit_start) * 1000.0;
    }
    /* The chains are made and only the corner between them is open. Hand the chains back as
     * they were before the corner was tried, and let the caller decide: rounding the chains
     * one at a time may still leave the body closed. */
    if (degrade && *r_stage == FILLET_STAGE_CORNER && made > 0 && snap_chains != nullptr) {
      *r_kept = snap_chains;
      r_made = made;
      sheet_restore(ob, snap);
      cu = id_cast<Curve *>(ob->data);
      sheet_validate(ob, "fillet-blend.corner-open");
      for (const int vert : blend.verts) {
        degraded.append(vert);
      }
      BKE_id_free(nullptr, snap);
      return GROUP_CORNER_OPEN;
    }
    if (snap_chains != nullptr) {
      BKE_id_free(nullptr, snap_chains);
    }
    {
      const double rollback_start = profile ? BLI_time_now_seconds() : 0.0;
      sheet_restore(ob, snap);
      cu = id_cast<Curve *>(ob->data);
      sheet_validate(ob, "fillet-blend.rollback");
      if (profile) {
        rollback_ms += (BLI_time_now_seconds() - rollback_start) * 1000.0;
      }
    }
    BKE_id_free(nullptr, snap);
    return GROUP_FAILED;
  };
  /* One attempt at the plain setback. Wider setbacks were tried when a corner failed, to leave
   * the patch more room, and never rescued a group: every group that commits does so at the
   * plain setback, where the patch already fits. They only cost a rollback and a retry each.
   *
   * `FILLET_RETRY=1` puts the three-step ladder back (`{1.0, 1.5, 2.0}`) so the two can be
   * measured against each other. It is a diagnostic, not a setting: no code reads it, and the
   * operator's result is the one-attempt result unless the variable is set in the environment
   * the Blender process was started with. Measured on the 2026-11-06 corpus, the ladder is
   * worth one group out of 416 (one `radius too large` partial becomes a commit) and costs two
   * extra rollbacks and retries at every corner that fails. `FILLET_WHY=1` and
   * `CHAIN_PARTITION` are the same kind of switch, and `FILLET_WHY` is what tells the two runs
   * apart. */
  static const bool retry_ladder = []() {
    const char *env = getenv("FILLET_RETRY");
    return env != nullptr && env[0] == '1';
  }();
  auto run_group = [&](const Span<int> members,
                       const char **r_why,
                       Curve **r_kept,
                       int &r_made,
                       Vector<int> &r_degraded) -> GroupOutcome {
    FilletStage stage = FILLET_STAGE_CHAIN;
    Vector<int> degraded;
    Curve *kept = nullptr;
    int made = 0;
    GroupOutcome outcome = GROUP_FAILED;
    Curve *pending = nullptr;
    for (const float scale : (retry_ladder ? std::array<float, 3>{1.0f, 1.5f, 2.0f} :
                                             std::array<float, 3>{1.0f, 0.0f, 0.0f}))
    {
      if (scale <= 0.0f) {
        break;
      }
      degraded.clear();
      kept = nullptr;
      made = 0;
      stage = FILLET_STAGE_CHAIN;
      outcome = run_group_at(members, scale, r_why, &stage, degraded, made, &pending);
      if (outcome != GROUP_FAILED) {
        kept = pending;
        break;
      }
    }
    r_degraded = std::move(degraded);
    r_made = made;
    *r_kept = kept;
    if (outcome == GROUP_FAILED) {
      group_fallbacks++;
    }
    return outcome;
  };
  Vector<bool> done(plan_num, false);
  for (int i = 0; i < plan_num; i++) {
    if (done[i]) {
      continue;
    }
    if (group[i] < 0) {
      done[i] = true;
      run_single(plan[i]);
      continue;
    }
    Vector<int> members;
    for (int j = i; j < plan_num; j++) {
      if (!done[j] && group[j] >= 0 && root(j) == root(i)) {
        members.append(j);
        done[j] = true;
      }
    }
    const char *why = "Could not close the corner where the fillets meet";
    Curve *kept = nullptr;
    int group_made = 0;
    Vector<int> degraded;
    if (run_group(members, &why, &kept, group_made, degraded) == GROUP_OK) {
      continue;
    }
    /* The fillets one at a time, as far as they go without the vertex blend. Still part of a
     * group: the corner needs the patch, not an end folded onto the vertex. */
    const int skipped_before = res.skipped;
    const int open_before_fallback = sheet_open_edges(cu);
    for (const int j : members) {
      run_single(plan[j], true);
    }
    const bool fallback_closed = sheet_open_edges(cu) <= open_before_fallback;
    if (res.skipped > skipped_before) {
      res.why = why;
      /* Some chain could not be rounded on its own either, and the body is open where it
       * stopped. Rather than leave those with nothing, go back to the chains that were made
       * together and keep them, with the corner open and marked: a fillet that is there beats
       * none. A fallback that still leaves the body closed keeps what it made. */
      if (kept != nullptr && !fallback_closed) {
        sheet_restore(ob, kept);
        cu = id_cast<Curve *>(ob->data);
        for (const int vert : degraded) {
          if (CurveSheetVertex *v = vert_by_id(cu, vert)) {
            v->flag = short(v->flag | CU_SHEET_VERT_DEGRADED);
            res.degraded_verts.append(vert);
          }
        }
        res.made += group_made;
        for (const int j : members) {
          plan_made[j] = true;
        }
        sheet_validate(ob, "fillet-blend.degraded");
      }
    }
    if (kept != nullptr) {
      BKE_id_free(nullptr, kept);
    }
  }
  /* What became of each corner: every chain ending there made, and a corner face next to it.
   * A corner face counts for the vertex it lies within a few radii of. */
  {
    Vector<float3> patch_pts;
    for (const CurveSheetFace &f : cu->sheet_faces) {
      if ((f.flag & CU_SHEET_FACE_CORNER) == 0) {
        continue;
      }
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id != f.face_id) {
          continue;
        }
        if (const CurveSheetVertex *v = vert_by_id(cu, edge.vert_a_id)) {
          patch_pts.append(float3(v->co));
        }
      }
    }
    const float near_patch = 4.0f * o.radius;
    for (const auto item : corners.items()) {
      FilletCorner c = item.value;
      c.made = true;
      for (int i = 0; i < plan.size(); i++) {
        if (plan[i].end_vert[0] == c.vert || plan[i].end_vert[1] == c.vert) {
          c.made &= plan_made[i];
        }
      }
      for (const float3 &q : patch_pts) {
        c.patched |= math::distance(q, c.co) <= near_patch;
      }
      for (const CornerTrace &t : traces) {
        if (math::distance(t.co, c.co) > near_patch) {
          continue;
        }
        c.steps.extend(t.steps);
        if (!t.built.empty()) {
          c.built = t.built;
        }
      }
      for (const FilletSkip &skip : res.skipped_edges) {
        if (skip.end_vert[0] == c.vert || skip.end_vert[1] == c.vert) {
          c.fails.append(std::string(fillet_stage_name(skip.stage)) + ": " + skip.why);
        }
      }
      res.corners.append(c);
    }
    std::sort(res.corners.begin(),
              res.corners.end(),
              [](const FilletCorner &a, const FilletCorner &b) { return a.vert < b.vert; });
    /* The steps as a JSON list; a quote or backslash in a reason becomes an apostrophe. */
    auto steps_json = [](const Span<std::string> steps) {
      std::string out;
      for (const std::string &step : steps) {
        std::string clean = step;
        for (char &ch : clean) {
          if (ch == '"' || ch == '\\') {
            ch = '\'';
          }
        }
        out += (out.empty() ? "\"" : ", \"") + clean + "\"";
      }
      return out;
    };
    if (const char *log_path = getenv("FILLET_CORNER_LOG")) {
      if (FILE *log = BLI_fopen(log_path, "a")) {
        for (const FilletCorner &c : res.corners) {
          fprintf(log,
                  "{\"vert\": %d, \"co\": [%.6f, %.6f, %.6f], \"label\": \"%s\", "
                  "\"kind\": \"%s\", \"ends\": %d, \"valence\": %d, \"convex\": %d, "
                  "\"concave\": %d, \"unknown\": %d, \"made\": %s, \"patched\": %s, "
                  "\"radius\": %.6f, \"built\": \"%s\", \"steps\": [%s], \"fails\": [%s]}\n",
                  c.vert,
                  double(c.co.x),
                  double(c.co.y),
                  double(c.co.z),
                  fillet_corner_label(c).c_str(),
                  fillet_corner_kind_name(c.kind),
                  c.ends,
                  c.valence,
                  c.convex,
                  c.concave,
                  c.unknown,
                  c.made ? "true" : "false",
                  c.patched ? "true" : "false",
                  double(o.radius),
                  c.built.c_str(),
                  steps_json(c.steps).c_str(),
                  steps_json(c.fails).c_str());
        }
        fclose(log);
      }
    }
    if (fillet_why_on()) {
      for (const FilletCorner &c : res.corners) {
        fprintf(stderr,
                "FILLET_WHY corner vert=%d %s made=%d patched=%d built=%s\n",
                c.vert,
                fillet_corner_label(c).c_str(),
                int(c.made),
                int(c.patched),
                c.built.empty() ? "-" : c.built.c_str());
        for (const std::string &step : c.steps) {
          fprintf(stderr, "  %s\n", step.c_str());
        }
        for (const std::string &fail : c.fails) {
          fprintf(stderr, "  skipped %s\n", fail.c_str());
        }
      }
    }
  }
  if (profile) {
    fprintf(stderr,
            "SHEET_PROFILE fillet_apply todo=%d plans=%d made=%d skipped=%d plan_ms=%.3f "
            "lookup_ms=%.3f snapshot_ms=%.3f fillet_ms=%.3f blend_close_ms=%.3f "
            "group_attempts=%d group_fallbacks=%d audit_ms=%.3f rollback_ms=%.3f "
            "total_ms=%.3f\n",
            int(todo.size()),
            plan_num,
            res.made,
            res.skipped,
            plan_ms,
            lookup_ms,
            snapshot_ms,
            fillet_ms,
            blend_close_ms,
            group_attempts,
            group_fallbacks,
            audit_ms,
            rollback_ms,
            (BLI_time_now_seconds() - profile_start) * 1000.0);
  }
  return res;
}
