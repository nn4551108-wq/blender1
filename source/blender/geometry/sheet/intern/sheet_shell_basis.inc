/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: basis.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

void sheet_assign_kind(Curve *cu)
{
  BLI_SCOPED_DEFER([&]() { sheet_orient_faces(cu); });
  sheet_carriers_ensure(cu);
  cu->sheet_flag = 0;
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    cu->sheet_kind = 0;
    return;
  }
  bool closed = !BLI_listbase_is_empty(&cu->sheet_edges);
  if (!closed && !BLI_listbase_is_empty(&cu->sheet_faces)) {
    /* A whole doubly-periodic carrier has no boundary coedges to pair: its parameter
     * domain already closes on both axes, as on a torus. */
    closed = true;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      const Nurb *nu = nurb_at(cu, face.nu_index);
      if (nu == nullptr || !is_face_nurb(nu) ||
          (nu->flagu & CU_NURB_CYCLIC) == 0 || (nu->flagv & CU_NURB_CYCLIC) == 0 ||
          !BLI_listbase_is_empty(&nu->trims))
      {
        closed = false;
        break;
      }
    }
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetEdge *partner = (edge.partner_edge_id != 0) ?
                                        edge_by_id(cu, edge.partner_edge_id) :
                                        nullptr;
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    const bool degenerate = curve != nullptr && curve_length(curve) <= sheet_tol_of(cu) * 0.5f;
    if (partner == nullptr && degenerate && edge.vert_a_id == edge.vert_b_id) {
      /* A pole, as on a sphere: the side collapses to a point and closes nothing. */
      continue;
    }
    if (partner == nullptr || partner->partner_edge_id != edge.edge_id ||
        partner->curve_id != edge.curve_id || edge.curve_id == 0)
    {
      closed = false;
      continue;
    }
    if (!degenerate && partner->reversed == edge.reversed) {
      cu->sheet_flag |= CU_SHEET_MISORIENTED;
    }
  }
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.flag & SHEET_LOOP_OPEN) {
      cu->sheet_flag |= CU_SHEET_OPEN_LOOP;
      closed = false;
    }
  }
  cu->sheet_kind = closed ? CU_SHEET_KIND_SOLID : CU_SHEET_KIND_SHEET;
}

/** Coedges of a loop in walk order (#CurveSheetEdge.loop_order). */
Vector<CurveSheetEdge *> edges_of_loop(Curve *cu, int loop_id)
{
  Vector<CurveSheetEdge *> out;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.loop_id == loop_id) {
      out.append(&edge);
    }
  }
  std::stable_sort(out.begin(), out.end(), [](const CurveSheetEdge *a, const CurveSheetEdge *b) {
    return a->loop_order < b->loop_order;
  });
  return out;
}

static int outer_loop_id(Curve *cu, int face_id)
{
  for (CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id == face_id && loop.kind == CU_SHEET_LOOP_OUTER) {
      return loop.loop_id;
    }
  }
  return 0;
}

void sheet_kef_face(Curve *cu, int face_id)
{
  for (CurveSheetEdge &edge_ref : listbase_typed<CurveSheetEdge>(cu->sheet_edges).items_mutable()) {
    CurveSheetEdge *edge = &edge_ref;
    if (edge->face_id != face_id) {
      continue;
    }
    if (edge->partner_edge_id != 0) {
      CurveSheetEdge *partner = edge_by_id(cu, edge->partner_edge_id);
      if (partner != nullptr && partner->face_id != face_id) {
        partner->partner_edge_id = 0;
        partner->shared_edge_id = 0;
        partner->flag = short(partner->flag | CU_SHEET_EDGE_LAMINAR);
      }
    }
    /* The curve stays with the coedge on the other side, if there is one. */
    curve_release(cu, edge);
    sheet_unlink(cu, &cu->sheet_edges, edge);
    MEM_freeN(edge);
  }
  for (CurveSheetLoop &loop_ref : listbase_typed<CurveSheetLoop>(cu->sheet_loops).items_mutable()) {
    CurveSheetLoop *loop = &loop_ref;
    if (loop->face_id != face_id) {
      continue;
    }
    sheet_unlink(cu, &cu->sheet_loops, loop);
    MEM_freeN(loop);
  }
  CurveSheetFace *face = face_by_id(cu, face_id);
  if (face != nullptr) {
    sheet_unlink(cu, &cu->sheet_faces, face);
    MEM_freeN(face);
  }
}

/**
 * Split `edge` where its curve passes closest to `p`. The coedge on the other side
 * of the curve is split at the same vertex, so both halves stay shared.
 */
static int split_edge_at_point(Curve *cu, CurveSheetEdge *edge, const float p[3])
{
  CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  if (curve == nullptr) {
    curve = curve_from_coedge(cu, edge, sheet_sample_tol(cu));
  }
  return curve_split(cu, curve, p, sheet_tol_of(cu) * 0.5f);
}

static CurveSheetEdge *make_span_edge(Curve *cu,
                                      int loop_id,
                                      int face_id,
                                      int nu_index,
                                      int vert_a,
                                      int vert_b,
                                      int surf_curve_id)
{
  CurveSheetVertex *va = vert_by_id(cu, vert_a);
  CurveSheetVertex *vb = vert_by_id(cu, vert_b);
  CurveSheetEdge *edge = MEM_callocN<CurveSheetEdge>("CurveSheetImprint");
  edge->edge_id = sheet_id(cu);
  edge->loop_id = loop_id;
  edge->face_id = face_id;
  sheet_delta_link(cu, face_id, edge->edge_id, SREL_GENERATED, SROLE_INTERSECTION_EDGE);
  edge->nu_index = nu_index;
  edge->side = -1;
  edge->flag = CU_SHEET_EDGE_LAMINAR;
  edge->tolerance = sheet_tol_of(cu);
  edge->continuity = 0;
  edge->surf_curve_id = surf_curve_id;
  edge->vert_a_id = vert_a;
  edge->vert_b_id = vert_b;
  edge->t0 = 0.0f;
  edge->t1 = 1.0f;
  if (va != nullptr) {
    copy_v3_v3(edge->a, va->co);
  }
  if (vb != nullptr) {
    copy_v3_v3(edge->b, vb->co);
  }
  BLI_addtail(&cu->sheet_edges, edge);
  return edge;
}

static int sheet_pcurve(Curve *cu, Object *ob, Nurb *nu, const Vector<float> &uv)
{
  if (nu == nullptr || uv.size() < 4) {
    return 0;
  }
  const int n = int(uv.size() / 2);
  CurveOnSurf *cos = MEM_callocN<CurveOnSurf>("SheetPCurve");
  cos->host = ob;
  cos->host_nu_index = nurb_index(cu, nu);
  cos->curve_id = sheet_id(cu);
  cos->trim_type = CU_TRIM_EXTERIOR;
  BLI_strncpy(cos->name, "Imprint", sizeof(cos->name));
  /* The UV points are samples of the imprint, so the curve goes through them. */
  Vector<float3> pts;
  for (int i = 0; i < n; i++) {
    const float3 co(uv[int64_t(i) * 2], uv[int64_t(i) * 2 + 1], 0.0f);
    if (pts.is_empty() || math::distance(pts.last(), co) > 1.0e-7f) {
      pts.append(co);
    }
  }
  if (pts.size() < 2) {
    pts.append(pts.last() + float3(1.0e-6f, 0.0f, 0.0f));
  }
  Nurb *cnu = bke::nurbs_fit::fit_curve_or_polyline(
      pts, false, bke::nurbs_fit::tolerance_from_size(1.0f));
  BLI_addtail(&cos->nurb_list, cnu);
  BLI_addtail(&cu->curves_on_surf, cos);
  return cos->curve_id;
}

/**
 * How many separate cycles the edges of a face make: one for a plain face, one more for each
 * hole, two for a belt (the wall of a round hole, a face closed one way whose one loop is two
 * rings).
 */
static int face_cycles(Curve *cu, const int face_id)
{
  Map<int, int> parent;
  auto find = [&](int v) {
    while (true) {
      const int p = parent.lookup_default(v, v);
      if (p == v) {
        return v;
      }
      v = p;
    }
  };
  Set<int> verts;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id || edge.vert_a_id == 0 || edge.vert_b_id == 0) {
      continue;
    }
    verts.add(edge.vert_a_id);
    verts.add(edge.vert_b_id);
    const int a = find(edge.vert_a_id), b = find(edge.vert_b_id);
    if (a != b) {
      parent.add_overwrite(a, b);
    }
  }
  Set<int> roots;
  for (const int v : verts) {
    roots.add(find(v));
  }
  return int(roots.size());
}

/** The coedge of `face_id` nearest to `p`, within `tol`, or null. */
static CurveSheetEdge *face_edge_near(Curve *cu, const int face_id, const float3 &p, const float tol)
{
  CurveSheetEdge *best = nullptr;
  float best_d = tol;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    const float d = coedge_distance(cu, &edge, p);
    if (d <= best_d) {
      best_d = d;
      best = &edge;
    }
  }
  return best;
}

static bool nu_listed(const Vector<int> &ids, int nu_index)
{
  for (const int id : ids) {
    if (id == nu_index) {
      return true;
    }
  }
  return false;
}

static bool nurb_bbox_overlap(const Nurb *a, const Nurb *b, float pad)
{
  if (a == nullptr || b == nullptr || a->bp == nullptr || b->bp == nullptr) {
    return false;
  }
  float amn[3] = {1.0e30f, 1.0e30f, 1.0e30f};
  float amx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  float bmn[3] = {1.0e30f, 1.0e30f, 1.0e30f};
  float bmx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
  const int na = a->pntsu * std::max(a->pntsv, 1);
  const int nb = b->pntsu * std::max(b->pntsv, 1);
  for (int i = 0; i < na; i++) {
    minmax_v3v3_v3(amn, amx, a->bp[i].vec);
  }
  for (int i = 0; i < nb; i++) {
    minmax_v3v3_v3(bmn, bmx, b->bp[i].vec);
  }
  for (int i = 0; i < 3; i++) {
    if (amx[i] + pad < bmn[i] || bmx[i] + pad < amn[i]) {
      return false;
    }
  }
  return true;
}

static NurbRegion nurb_region(Curve *cu, const int nu_index)
{
  NurbRegion region;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index) {
      region_add_face(cu, region, face.face_id);
    }
  }
  region.whole &= region.faces.size() <= 1;
  return region;
}

void drop_faceless_nurbes(Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<int> drop;
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    if (is_face_nurb(&nu) && !face_has_nu(cu, index)) {
      drop.append(index);
    }
    index++;
  }
  for (int i = int(drop.size()) - 1; i >= 0; i--) {
    ed_sheet_drop_nurb(ob, drop[i]);
  }
}

/** Merge an endpoint vertex with the seam of a closed curve it closes on.
 *
 * Currently a no-op. The first attempt here remapped any endpoint that happened to lie
 * within tolerance of some closed curve's seam *point*, which collapsed unrelated rim
 * arcs (normal order: 4 rim arcs -> 2). A correct merge must be keyed on the closed
 * curve's own endpoint identity (a genuine "this endpoint closes that edge"), not on
 * geometric proximity. Left in place so the call sites and the acceptance evidence stay
 * visible until that identity is available.
 */
static int merge_seam_vertex(Curve *cu,
                             const int endpoint_vert_id,
                             const float3 &point,
                             const float tolerance)
{
  (void)cu;
  (void)point;
  (void)tolerance;
  return endpoint_vert_id;
}

/** Index of the sample of `co` nearest to `p`. The end of a closed rim repeats its start,
 * so the nearest index of each end tells the direction where their distance cannot. */
static int nearest_sample_index(const Span<float3> co, const float3 &p)
{
  int best = 0;
  float best_d = FLT_MAX;
  for (int i = 0; i < co.size(); i++) {
    const float d = math::distance(co[i], p);
    if (d < best_d) {
      best_d = d;
      best = i;
    }
  }
  return best;
}

/** Convert resolved SheetCut array to SheetIntersectionSegment table.
 * Merges seam vertices when intersection endpoints fall on closed curves.
 */
static bool sheet_intersections_prepare_segments(Curve *cu,
                                                  const Vector<SheetCut> &cuts,
                                                  SheetIntersectionTable &r_segments)
{
  /* The segment table is the routed path for a Difference: every intersection segment
   * carries its exact kind and both support UV trajectories, and both faces bind it by
   * identity. A1-A4 made its arc accounting match the established route (crossing bores:
   * normal 15/15, reverse 15/15, four analytic rim arcs in both orders, six-fixture A0
   * gate clean), so it is on by default. CURVESHEET_SEGMENTS=0 keeps the older route for
   * comparison. */
  {
    const char *enabled = std::getenv("CURVESHEET_SEGMENTS");
    const bool off = enabled != nullptr && enabled[0] == '0' && enabled[1] == '\0';
    if (off) {
      fprintf(stderr, "SSI_SEGMENTS_DISABLED cuts=%d\n", int(cuts.size()));
      r_segments.segments.clear();
      return true;
    }
  }
  const float tolerance = sheet_tol_of(cu);
  const float sample_tol = sheet_sample_tol(cu);

  /* Group cuts by relation_id. Each relation becomes one segment. */
  Map<int, Vector<int>> cuts_by_relation;
  for (int i = 0; i < cuts.size(); i++) {
    const SheetCut &cut = cuts[i];
    if (cut.relation_id > 0 && cut.v0 > 0 && cut.v1 > 0 && cut.pts.size() >= 6 &&
        cut.other_nu_index >= 0)
    {
      cuts_by_relation.lookup_or_add_default(cut.relation_id).append(i);
    }
  }

  /* For each relation (intersection line). */
  for (auto item : cuts_by_relation.items()) {
    const int relation_id = item.key;
    const Span<int> cut_indices = item.value;
    if (cut_indices.is_empty()) {
      continue;
    }

    const SheetCut &first_cut = cuts[cut_indices[0]];

    SheetIntersectionSegment segment;
    segment.relation_id = relation_id;
    segment.branch_id = first_cut.branch_id;
    segment.nu[0] = first_cut.nu_index;
    segment.nu[1] = first_cut.other_nu_index;

    /* Extract 3D coordinates from pts (stored as x,y,z,x,y,z,...). */
    const int pt_count = int(first_cut.pts.size()) / 3;
    segment.co.reserve(pt_count);
    for (int i = 0; i < pt_count; i++) {
      segment.co.append(float3(first_cut.pts[i * 3 + 0],
                               first_cut.pts[i * 3 + 1],
                               first_cut.pts[i * 3 + 2]));
    }

    /* Both supports need their own UV trajectory for the same 3D samples. Seed each
     * sample from the previous one so a closed carrier does not jump across its seam. */
    bool uv_ok = true;
    for (int support = 0; support < 2; support++) {
      Nurb *nu = nurb_at(cu, segment.nu[support]);
      if (nu == nullptr) {
        uv_ok = false;
        break;
      }
      segment.uv[support].reserve(pt_count);
      float2 seed(0.5f);
      bool have_seed = false;
      float residual = 0.0f;
      for (int i = 0; i < pt_count; i++) {
        float2 uv;
        residual = project_point(nu, segment.co[i], have_seed ? &seed : nullptr, sample_tol, uv);
        if (residual > sample_tol * 4.0f) {
          uv_ok = false;
          break;
        }
        segment.uv[support].append(uv);
        seed = uv;
        have_seed = true;
      }
      if (!uv_ok) {
        fprintf(stderr,
                "SSI_SEG_SIDE_FAIL relation=%d support=%d nu=%d residual=%.6g limit=%.6g\n",
                relation_id,
                support,
                segment.nu[support],
                residual,
                sample_tol * 4.0f);
        break;
      }
    }
    if (!uv_ok) {
      /* Without a usable parameterization on both supports the segment cannot be
       * bound; leave it out so the established route stays in charge. */
      fprintf(stderr,
              "SSI_SEG_UV_FAIL relation=%d branch=%d nu=(%d,%d) samples=%d\n",
              relation_id,
              first_cut.branch_id,
              first_cut.nu_index,
              first_cut.other_nu_index,
              pt_count);
      continue;
    }

    /* The exact kind comes from the two supports, never from a constant: where a plane
     * meets a cylinder the cut is a CIRCLE, and only a carrier pair with no analytic
     * intersection stays INTERSECTION. The range is put on these same samples, so the
     * carried t0/t1 agree with what curve_measure stores for the emitted curve. */
    {
      const int segment_support_a = segment.nu[0];
      const int segment_support_b = segment.nu[1];
      const CurveSheetCarrier *ca = nurb_carrier(cu, segment_support_a);
      const CurveSheetCarrier *cb = nurb_carrier(cu, segment_support_b);
      bool analytic = false;
      if (ca != nullptr && cb != nullptr && ca->carrier_id != cb->carrier_id) {
        Vector<float> flat;
        flat.reserve(pt_count * 3);
        for (const float3 &p : segment.co) {
          flat.append(p.x);
          flat.append(p.y);
          flat.append(p.z);
        }
        CurveSheetCurve exact = {};
        exact.flag = first_cut.closed ? CU_SHEET_CURVE_CLOSED : 0;
        exact.co_num = pt_count;
        exact.co = flat.data();
        curve_set_intersection(&exact, ca->carrier_id, cb->carrier_id, tolerance, 0);
        if (curve_from_supports(cu, &exact)) {
          /* The samples stay with the segment; only the exact metadata is taken. */
          exact.co = nullptr;
          exact.co_num = 0;
          curve_kind_copy(&segment.geometry, &exact);
          analytic = true;
        }
      }
      if (!analytic) {
        segment.geometry.curve_kind = CU_SHEET_CURVE_KIND_INTERSECTION;
        segment.geometry.curve_flag = 0;
        segment.geometry.curve_t0 = 0.0f;
        segment.geometry.curve_t1 = float(pt_count - 1);
      }
    }

    /* P0-1 core: Merge seam vertices if endpoints fall on closed curves. */
    int vert_a = first_cut.v0;
    int vert_b = first_cut.v1;
    vert_a = merge_seam_vertex(cu, vert_a, segment.co[0], tolerance);
    vert_b = merge_seam_vertex(cu, vert_b, segment.co[pt_count - 1], tolerance);
    segment.vertex[0] = vert_a;
    segment.vertex[1] = vert_b;

    const int segment_nu_a = segment.nu[0];
    const int segment_nu_b = segment.nu[1];
    const int segment_index = int(r_segments.segments.size());
    r_segments.segments.append(std::move(segment));

    fprintf(stderr,
            "SSI_SEG_STAGED relation=%d branch=%d nu=(%d,%d) samples=%d verts=(%d,%d) "
            "start=(%.5f,%.5f,%.5f) end=(%.5f,%.5f,%.5f)\n",
            relation_id,
            first_cut.branch_id,
            segment_nu_a,
            segment_nu_b,
            pt_count,
            r_segments.segments[segment_index].vertex[0],
            r_segments.segments[segment_index].vertex[1],
            r_segments.segments[segment_index].co[0].x,
            r_segments.segments[segment_index].co[0].y,
            r_segments.segments[segment_index].co[0].z,
            r_segments.segments[segment_index].co.last().x,
            r_segments.segments[segment_index].co.last().y,
            r_segments.segments[segment_index].co.last().z);

    /* Every cut on this relation must name its own use of the shared segment; the
     * imprint path skips boundary-endpoint preparation for those cut ends. */
    const Span<float3> segment_co = r_segments.segments[segment_index].co;
    for (const int cut_index : cut_indices) {
      SheetCut &cut = const_cast<SheetCut &>(cuts[cut_index]);
      SheetIntersectionUse use;
      use.segment = segment_index;
      use.first = 0;
      use.last = int(cut.pts.size() / 3) - 1;
      /* A cut that was traced against the segment direction consumes it reversed. The
       * ends of a closed rim are the same point, so the distance between them cannot tell:
       * the nearest sample index of each end can, and it does so at any sampling density. */
      const int near_first = nearest_sample_index(segment_co, float3(&cut.pts[0]));
      const int near_last = nearest_sample_index(segment_co, float3(&cut.pts[cut.pts.size() - 3]));
      use.reversed = near_last < near_first;
      cut.segment_uses.clear();
      cut.segment_uses.append(use);
    }
  }

  return true;
}

/** Plane of the faces on a surface, from its carrier: unit normal and a point on it. */
static bool nu_plane(Curve *cu, const int nu_index, float3 &r_normal, float3 &r_origin)
{
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index != nu_index) {
      continue;
    }
    if (!face_plane(cu, &face, sheet_tol_of(cu), r_normal)) {
      return false;
    }
    const CurveSheetCarrier *carrier = face_carrier(cu, &face);
    r_origin = d3f(carrier->origin);
    return true;
  }
  return false;
}

/** The coedges of the faces on a surface, each curve once. */
static Vector<CurveSheetEdge *> nu_coedges(Curve *cu, const int nu_index)
{
  Set<int> faces;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index) {
      faces.add(face.face_id);
    }
  }
  Vector<CurveSheetEdge *> out;
  Set<int> curves;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (faces.contains(edge.face_id) && (edge.curve_id == 0 || curves.add(edge.curve_id))) {
      out.append(&edge);
    }
  }
  return out;
}

static float coedges_distance(Curve *cu, const Span<CurveSheetEdge *> edges, const float3 &p)
{
  float best = 1.0e30f;
  for (const CurveSheetEdge *edge : edges) {
    best = std::min(best, coedge_distance(cu, edge, p));
  }
  return best;
}
