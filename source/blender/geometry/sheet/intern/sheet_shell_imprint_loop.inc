/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: imprint-loop.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

/**
 * Imprint open SSI branches on a face with a planar UV chart. The arrangement is built and
 * classified before its loops are committed; the snapshot also covers boundary-edge splits.
 */
static bool imprint_loop_cuts_arranged(Object *ob,
                                       const int face_id,
                                       Vector<LoopCut> &cuts,
                                       bool *r_attempted,
                                       SheetIntersectionTable *table,
                                       const bool allow_single_branch)
{
  if (r_attempted != nullptr) {
    *r_attempted = false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  const bool cyclic[2] = {nu != nullptr && (nu->flagu & CU_NURB_CYCLIC) != 0,
                          nu != nullptr && (nu->flagv & CU_NURB_CYCLIC) != 0};
  if (face == nullptr || nu == nullptr || cuts.is_empty() || (cyclic[0] && cyclic[1])) {
    return false;
  }
  if (!cyclic[0] && !cyclic[1] && face_cycles(cu, face_id) <= 1) {
    Set<int> branches;
    for (const LoopCut &cut : cuts) {
      for (const int branch_id : cut.branch_ids) {
        branches.add(branch_id);
      }
    }
    /* A single branch on a single boundary cycle used to keep the pre-arrangement route.
     * It now goes through the arrangement as well, so every Difference face is cut by one
     * mechanism. A caller that must keep the older route passes `allow_single_branch`
     * false and gets it from the same function. */
    if (branches.size() < 2 && !allow_single_branch) {
      return false;
    }
  }
  if (r_attempted != nullptr) {
    *r_attempted = true;
  }
  const bool profile = sheet_profile_enabled();
  const double profile_start = profile ? BLI_time_now_seconds() : 0.0;
  double snapshot_ms = 0.0;
  double rollback_ms = 0.0;
  bool committed = false;
  BLI_SCOPED_DEFER([&]() {
    if (profile) {
      fprintf(stderr,
              "SHEET_PROFILE arrangement face=%d cuts=%d committed=%d snapshot_ms=%.3f "
              "rollback_ms=%.3f total_ms=%.3f\n",
              face_id,
              int(cuts.size()),
              int(committed),
              snapshot_ms,
              rollback_ms,
              (BLI_time_now_seconds() - profile_start) * 1000.0);
    }
  });
  if (sheet_debug_enabled()) {
    fprintf(stderr,
            "ARR_ENTER face=%d cuts=%d cycles=%d\n",
            face_id,
            int(cuts.size()),
            face_cycles(cu, face_id));
  }
  const double snapshot_start = profile ? BLI_time_now_seconds() : 0.0;
  Curve *snapshot = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &cu->id, nullptr, LIB_ID_COPY_LOCALIZE));
  if (profile) {
    snapshot_ms = (BLI_time_now_seconds() - snapshot_start) * 1000.0;
  }
  sheet_delta_snapshot_mark(snapshot, cu);
  if (snapshot == nullptr) {
    return false;
  }
  const char *stage = "prepare endpoints";
  auto rollback = [&]() {
    if (sheet_debug_enabled()) {
      fprintf(stderr, "ARR_ROLLBACK face=%d cuts=%d stage=%s\n", face_id, int(cuts.size()), stage);
    }
    const double rollback_start = profile ? BLI_time_now_seconds() : 0.0;
    BKE_curve_sheet_swap(cu, snapshot);
    sheet_delta_snapshot_rewind(snapshot, cu);
    BKE_id_free(nullptr, snapshot);
    if (profile) {
      rollback_ms += (BLI_time_now_seconds() - rollback_start) * 1000.0;
    }
    return false;
  };

  const float tol = std::max(sheet_tol_of(cu) * 8.0f, 1.0e-3f);
  const float uv_tol = 1.0e-5f;
  for (LoopCut &cut : cuts) {
    if (cut.segment_uses.is_empty()) {
      drop_end_kinks(cu, cut.pts, cut.breaks, &cut.point_vertex_ids);
    }
    if (cut.pts.size() < 6) {
      return rollback();
    }
    for (const bool start : {true, false}) {
      if (!cut.segment_uses.is_empty()) {
        continue;
      }
      const float3 p(&cut.pts[start ? 0 : cut.pts.size() - 3]);
      if (CurveSheetEdge *edge = face_edge_near(cu, face_id, p, tol)) {
        extend_cut_end(cu, face, edge->loop_id, cut.pts, start);
        if (sheet_debug_enabled()) {
          const float3 q(&cut.pts[start ? 0 : cut.pts.size() - 3]);
          fprintf(stderr,
                  "ARR_END start=%d edge=%d before=(%.9g,%.9g,%.9g) after=(%.9g,%.9g,%.9g)\n",
                  start,
                  edge->edge_id,
                  p.x,
                  p.y,
                  p.z,
                  q.x,
                  q.y,
                  q.z);
        }
      }
    }
  }
  auto vertex_near = [&](const float3 &p) {
    int best = 0;
    float best_d = std::max(sheet_tol_of(cu) * 0.05f, 1.0e-5f);
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      for (const int id : {edge.vert_a_id, edge.vert_b_id}) {
        const CurveSheetVertex *vert = vert_by_id(cu, id);
        if (vert != nullptr && math::distance(float3(vert->co), p) <= best_d) {
          best = id;
          best_d = math::distance(float3(vert->co), p);
        }
      }
    }
    return best;
  };
  for (LoopCut &cut : cuts) {
    for (const bool start : {true, false}) {
      const int sample = start ? 0 : int(cut.pts.size() / 3) - 1;
      float *p = &cut.pts[int64_t(sample) * 3];
      const int expected_id = cut.point_vertex_ids.size() == cut.pts.size() / 3 ?
                                  cut.point_vertex_ids[sample] :
                                  0;
      int id = expected_id;
      if (id != 0) {
        const CurveSheetVertex *expected = vert_by_id(cu, id);
        if (expected == nullptr || math::distance(float3(expected->co), float3(p)) > tol) {
          return rollback();
        }
        copy_v3_v3(p, vert_by_id(cu, id)->co);
        /* The table hands over the crossing vertex the other face already has. It lies on
         * this face's boundary only when the same crossing was imprinted here too; when the
         * other order cut this face differently the vertex can sit in the middle of a
         * boundary edge, and a cut ending there would dangle inside the face with no edge to
         * separate. Split the boundary at it, keeping the shared identity. */
        bool on_boundary = false;
        for (const CurveSheetEdge &edge : cu->sheet_edges) {
          if (edge.face_id == face_id && (edge.vert_a_id == id || edge.vert_b_id == id)) {
            on_boundary = true;
            break;
          }
        }
        /* A face on the same plane as another can have split its boundary at this point already,
         * with a vertex of its own: two coplanar faces each cut there, each made one. They are
         * the same point; it keeps the identity the other face expects. */
        if (!on_boundary) {
          const int twin = vertex_near(float3(p));
          if (twin != 0 && twin != id) {
            vert_merge(cu, twin, id);
            on_boundary = true;
          }
        }
        if (!on_boundary) {
          CurveSheetEdge *edge = face_edge_near(cu, face_id, float3(p), tol);
          CurveSheetCurve *split_curve = (edge != nullptr) ? curve_by_id(cu, edge->curve_id) :
                                                              nullptr;
          int split_vert = (split_curve != nullptr) ?
                               curve_split(cu, split_curve, p, sheet_tol_of(cu) * 0.5f, id) :
                               0;
          /* A tangent vertex can sit just off a coarse chord while still on the edge. */
          if (split_vert == 0 && split_curve != nullptr) {
            int seg = 0;
            float fraction = 0.0f;
            const float gap = curve_closest(split_curve, float3(p), seg, fraction);
            const CurveSheetVertex *vertex = vert_by_id(cu, id);
            if (vertex != nullptr && gap <= tol &&
                math::distance(curve_sample_point(split_curve, seg, fraction),
                               float3(vertex->co)) <= tol)
            {
              split_vert = curve_split_at(
                  cu, split_curve, seg, fraction, float3(vertex->co), id);
            }
          }
          if (edge == nullptr || split_vert == 0)
          {
            if (std::getenv("SHEET_ARR_ENDS") != nullptr) {
              fprintf(stderr,
                      "ARR_CUT_END_OFF_BOUNDARY face=%d vertex=%d edge=%d\n",
                      face_id,
                      id,
                      edge != nullptr ? edge->edge_id : 0);
            }
            return rollback();
          }
        }
      }
      else {
        id = vertex_near(float3(p));
        if (id != 0) {
          copy_v3_v3(p, vert_by_id(cu, id)->co);
        }
        else if (CurveSheetEdge *edge = face_edge_near(cu, face_id, float3(p), tol)) {
          id = split_edge_at_point(cu, edge, p);
        }
      }
      if (id == 0) {
        return rollback();
      }
      if (std::getenv("SHEET_ARR_ENDS") != nullptr) {
        const CurveSheetVertex *vert = vert_by_id(cu, id);
        fprintf(stderr,
                "ARR_CUT_END face=%d v0=%d v1=%d expected=%d start=%d sample=%d id=%d "
                "co=(%.9g,%.9g,%.9g)\n",
                face_id,
                cut.v0,
                cut.v1,
                expected_id,
                int(start),
                sample,
                id,
                vert != nullptr ? vert->co[0] : 0.0f,
                vert != nullptr ? vert->co[1] : 0.0f,
                vert != nullptr ? vert->co[2] : 0.0f);
      }
      if (cut.point_vertex_ids.size() == cut.pts.size() / 3) {
        cut.point_vertex_ids[sample] = id;
      }
      (start ? cut.v0 : cut.v1) = id;
    }
  }

  if (sheet_debug_enabled()) {
    for (const LoopCut &cut : cuts) {
      const float *a = vert_by_id(cu, cut.v0)->co;
      const float *b = vert_by_id(cu, cut.v1)->co;
      fprintf(stderr,
              "ARR_PERIODIC_CUT verts=(%d,%d) co=(%.9g,%.9g,%.9g)/(%.9g,%.9g,%.9g)\n",
              cut.v0,
              cut.v1,
              a[0],
              a[1],
              a[2],
              b[0],
              b[1],
              b[2]);
    }
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id == face_id) {
        fprintf(stderr,
                "ARR_PERIODIC_EDGE id=%d curve=%d verts=(%d,%d)\n",
                edge.edge_id,
                edge.curve_id,
                edge.vert_a_id,
                edge.vert_b_id);
        const float *a = vert_by_id(cu, edge.vert_a_id)->co;
        const float *b = vert_by_id(cu, edge.vert_b_id)->co;
        fprintf(stderr,
                "ARR_PERIODIC_VERTS co=(%.9g,%.9g,%.9g)/(%.9g,%.9g,%.9g)\n",
                a[0],
                a[1],
                a[2],
                b[0],
                b[1],
                b[2]);
      }
    }
  }
  stage = "collect boundary and cut paths";
  struct BoundarySpan {
    float t0, t1;
    CurveSheetEdge *edge;
  };
  struct Source {
    bool boundary = false;
    CurveSheetEdge *edge = nullptr;
    Vector<float3> co;
    /* Map filtered path samples back to samples in the original coedge direction. */
    Vector<float> sample_parameters;
    Vector<BoundarySpan> spans;
    Vector<SheetIntersectionUse> segment_uses;
  };
  Vector<Source> sources;
  Vector<SheetArrangementPath> paths;
  Vector<int> collapsed_edges;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    Vector<float2> boundary_uv;
    if (!coedge_uv(cu, &edge, boundary_uv) || boundary_uv.size() < 2) {
      /* A trim made during this boolean can be on the face before its pcurve is stored.
       * Project it onto the carrier; a chord that leaves the surface still fails. */
      const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      const float accept = std::max(sheet_tol_of(cu) * 8.0f, 1.0e-3f);
      boundary_uv.clear();
      if (curve != nullptr && curve->co_num >= 2) {
        float2 seed(0.5f);
        bool seeded = false;
        for (int i = 0; i < curve->co_num; i++) {
          float2 uv;
          const float gap = project_point(nu,
                                           curve_co(curve, i),
                                           seeded ? &seed : nullptr,
                                           sheet_sample_tol(cu),
                                           uv);
          if (gap > accept) {
            boundary_uv.clear();
            break;
          }
          seed = uv;
          seeded = true;
          if (boundary_uv.is_empty() || math::distance(boundary_uv.last(), uv) > 1.0e-5f) {
            boundary_uv.append(uv);
          }
        }
      }
      if (boundary_uv.size() < 2) {
        if (sheet_debug_enabled()) {
          fprintf(stderr,
                  "ARR_BOUNDARY_UV face=%d edge=%d curve=%d side=%d n=%d\n",
                  face_id,
                  edge.edge_id,
                  edge.curve_id,
                  edge.side,
                  curve != nullptr ? curve->co_num : 0);
        }
        return rollback();
      }
    }
    Source source;
    source.boundary = true;
    source.edge = &edge;
    const int source_id = int(sources.size());
    SheetArrangementPath path;
    path.source_id = source_id;
    path.boundary = true;
    path.vertex_a_id = edge.vert_a_id;
    path.vertex_b_id = edge.vert_b_id;
    for (int i = 0; i < boundary_uv.size(); i++) {
      const float2 p = boundary_uv[i];
      if (path.points.is_empty() || math::distance(path.points.last(), p) > uv_tol) {
        path.points.append(p);
        source.sample_parameters.append(float(i));
      }
      else if (i == boundary_uv.size() - 1) {
        path.points.last() = p;
        source.sample_parameters.last() = float(i);
      }
    }
    if (path.points.size() < 2) {
      const CurveSheetCurve *collapsed_curve = curve_by_id(cu, edge.curve_id);
      const bool collapsed = edge.vert_a_id != 0 && edge.vert_a_id == edge.vert_b_id &&
                             (collapsed_curve == nullptr ||
                              curve_length(collapsed_curve) <= sheet_tol_of(cu));
      if (collapsed) {
        /* A corner was named twice and the span between the two ids has no
         * length. It is not a boundary path. Drop it after this walk. */
        if (sheet_debug_enabled()) {
          fprintf(stderr, "ARR_BOUNDARY_COLLAPSE face=%d edge=%d\n", face_id, edge.edge_id);
        }
        collapsed_edges.append(edge.edge_id);
        continue;
      }
      if (sheet_debug_enabled()) {
        fprintf(stderr, "ARR_BOUNDARY_SHORT face=%d edge=%d\n", face_id, edge.edge_id);
      }
      return rollback();
    }
    sheet_arrangement_unwrap_path(path, cyclic);
    sources.append(std::move(source));
    paths.append(std::move(path));
  }
  for (const int edge_id : collapsed_edges) {
    CurveSheetEdge *edge = edge_by_id(cu, edge_id);
    if (edge == nullptr) {
      continue;
    }
    if (edge->partner_edge_id != 0) {
      CurveSheetEdge *partner = edge_by_id(cu, edge->partner_edge_id);
      if (partner != nullptr) {
        partner->partner_edge_id = 0;
        partner->shared_edge_id = 0;
        const CurveSheetCurve *partner_curve = curve_by_id(cu, partner->curve_id);
        const bool partner_collapsed = partner->vert_a_id != 0 &&
                                       partner->vert_a_id == partner->vert_b_id &&
                                       (partner_curve == nullptr ||
                                        curve_length(partner_curve) <= sheet_tol_of(cu));
        if (partner_collapsed) {
          curve_release(cu, partner);
          sheet_unlink(cu, &cu->sheet_edges, partner);
          MEM_freeN(partner);
        }
        else {
          partner->flag = short(partner->flag | CU_SHEET_EDGE_LAMINAR);
        }
      }
    }
    curve_release(cu, edge);
    sheet_unlink(cu, &cu->sheet_edges, edge);
    MEM_freeN(edge);
  }
  auto boundary_uv_at_vertex = [&](const int vertex_id, const float2 &near_uv, float2 &r_uv) {
    float best_distance = FLT_MAX;
    bool found = false;
    for (int path_id = 0; path_id < paths.size(); path_id++) {
      const SheetArrangementPath &path = paths[path_id];
      if (!path.boundary || path.points.is_empty()) {
        continue;
      }
      const CurveSheetEdge *edge = sources[path.source_id].edge;
      if (edge == nullptr) {
        continue;
      }
      auto consider = [&](const float2 &endpoint) {
        float2 candidate = endpoint;
        for (int axis = 0; axis < 2; axis++) {
          if (cyclic[axis]) {
            candidate[axis] += roundf(near_uv[axis] - candidate[axis]);
          }
        }
        const float distance = math::distance(candidate, near_uv);
        if (distance < best_distance) {
          best_distance = distance;
          r_uv = candidate;
          found = true;
        }
      };
      if (edge->vert_a_id == vertex_id) {
        consider(path.points.first());
      }
      if (edge->vert_b_id == vertex_id) {
        consider(path.points.last());
      }
    }
    return found;
  };
  for (int cut_index = 0; cut_index < cuts.size(); cut_index++) {
    const LoopCut &cut = cuts[cut_index];
    const Vector<int> keep = cut.segment_uses.is_empty() ?
                                 imprint_split_points(cut.pts, cut.breaks, false) :
                                 tracked_split_points(int(cut.pts.size() / 3), cut.segment_uses);
    for (int k = 0; k + 1 < keep.size(); k++) {
      const int i0 = keep[k], i1 = keep[k + 1];
      if (i1 <= i0) {
        continue;
      }
      Source source;
      Vector<float> staged_uv;
      if (!cut.segment_uses.is_empty()) {
        const int cut_count = int(cut.pts.size() / 3);
        const SheetIntersectionUse *use = sheet_intersection_use_at(cut.segment_uses, i0, i1);
        if (use == nullptr ||
            !sheet_intersection_use_uv(
                table, cut.segment_uses, cut_count, i0, i1, face->nu_index, staged_uv))
        {
          if (sheet_debug_enabled()) {
            fprintf(stderr,
                    "ARR_USE_UV face=%d cut=%d span=%d..%d count=%d uses=%d nu=%d\n",
                    face_id,
                    cut_index,
                    i0,
                    i1,
                    cut_count,
                    int(cut.segment_uses.size()),
                    face->nu_index);
          }
          return rollback();
        }
        source.segment_uses.append(*use);
      }
      Vector<float3> cut_co;
      Vector<int> cut_vertex_ids;
      for (int i = i0; i <= i1; i++) {
        float3 p(&cut.pts[int64_t(i) * 3]);
        int vertex_id = (cut.point_vertex_ids.size() == cut.pts.size() / 3) ?
                            cut.point_vertex_ids[i] :
                            0;
        if (i == i0 && i0 == 0) {
          p = float3(vert_by_id(cu, cut.v0)->co);
          vertex_id = cut.v0;
        }
        if (i == i1 && i1 == int(cut.pts.size() / 3) - 1) {
          p = float3(vert_by_id(cu, cut.v1)->co);
          vertex_id = cut.v1;
        }
        cut_co.append(p);
        cut_vertex_ids.append(vertex_id);
      }
      SheetArrangementPath path;
      float2 projection_seed(0.5f);
      bool have_projection_seed = false;
      for (int sample = 0; sample < cut_co.size(); sample++) {
        const float3 &p = cut_co[sample];
        if (!have_projection_seed && cut_vertex_ids[sample] != 0) {
          float2 endpoint_uv;
          have_projection_seed = boundary_uv_at_vertex(
              cut_vertex_ids[sample], projection_seed, endpoint_uv);
          if (have_projection_seed) {
            projection_seed = endpoint_uv;
          }
        }
        float2 uv;
        const float distance = staged_uv.is_empty() ?
                                   project_point(nu,
                                                 p,
                                                 have_projection_seed ? &projection_seed : nullptr,
                                                 sheet_sample_tol(cu),
                                                 uv) :
                                   0.0f;
        if (!staged_uv.is_empty()) {
          if (staged_uv.size() != cut_co.size() * 2) {
            if (sheet_debug_enabled()) {
              fprintf(stderr,
                      "ARR_UV_COUNT face=%d cut=%d uv=%d co=%d\n",
                      face_id,
                      cut_index,
                      int(staged_uv.size() / 2),
                      int(cut_co.size()));
            }
            return rollback();
          }
          uv = float2(&staged_uv[int64_t(sample) * 2]);
        }
        if (distance > tol * 2.0f) {
          if (sheet_debug_enabled()) {
            fprintf(stderr,
                    "ARR_PROJECT face=%d cut=%d sample=%d dist=%.6g tol=%.6g\n",
                    face_id,
                    cut_index,
                    sample,
                    distance,
                    tol * 2.0f);
          }
          return rollback();
        }
        projection_seed = uv;
        have_projection_seed = true;
        if (path.points.is_empty() || math::distance(path.points.last(), uv) > uv_tol) {
          path.points.append(uv);
          path.point_vertex_ids.append(cut_vertex_ids[sample]);
          source.co.append(p);
        }
        else if (cut_vertex_ids[sample] != 0) {
          if (path.point_vertex_ids.last() != 0 &&
              path.point_vertex_ids.last() != cut_vertex_ids[sample])
          {
            if (sheet_debug_enabled()) {
              fprintf(stderr,
                      "ARR_UV_VERTS face=%d cut=%d ids=%d/%d\n",
                      face_id,
                      cut_index,
                      path.point_vertex_ids.last(),
                      cut_vertex_ids[sample]);
            }
            return rollback();
          }
          path.point_vertex_ids.last() = cut_vertex_ids[sample];
          source.co.last() = p;
        }
      }
      if (path.points.size() < 2) {
        if (sheet_debug_enabled()) {
          fprintf(stderr, "ARR_CUT_SHORT face=%d cut=%d samples=%d\n", face_id, cut_index, int(cut_co.size()));
        }
        return rollback();
      }
      if (getenv("SSI_CUT_CROSS_DEBUG")) {
        fprintf(stderr,
                "SSI_CUT_PATH face=%d cut=%d branch_ids=%d vertices=(%d,%d) samples=%d "
                "start=(%.9g,%.9g,%.9g) end=(%.9g,%.9g,%.9g)\n",
                face_id,
                cut_index,
                int(cut.branch_ids.size()),
                path.point_vertex_ids.first(),
                path.point_vertex_ids.last(),
                int(path.points.size()),
                source.co.first().x,
                source.co.first().y,
                source.co.first().z,
                source.co.last().x,
                source.co.last().y,
                source.co.last().z);
      }
      path.vertex_a_id = (i0 == 0) ? cut.v0 : 0;
      path.vertex_b_id = (i1 == int(cut.pts.size() / 3) - 1) ? cut.v1 : 0;
      if (i0 == 0) {
        float2 endpoint_uv;
        if (boundary_uv_at_vertex(cut.v0, path.points[1], endpoint_uv)) {
          path.points.first() = endpoint_uv;
        }
      }
      if (i1 == int(cut.pts.size() / 3) - 1) {
        float2 endpoint_uv;
        if (boundary_uv_at_vertex(cut.v1, path.points[path.points.size() - 2], endpoint_uv)) {
          path.points.last() = endpoint_uv;
        }
      }
      sheet_arrangement_unwrap_path(path, cyclic);
      path.source_id = int(sources.size());
      sources.append(std::move(source));
      paths.append(std::move(path));
    }
  }

  stage = "build half-edge arrangement";
  if (std::getenv("SHEET_ARR_PATHS") != nullptr) {
    for (int i = 0; i < paths.size(); i++) {
      const SheetArrangementPath &path = paths[i];
      fprintf(stderr,
              "ARR_PATH id=%d source=%d boundary=%d points=%d first=(%.9g,%.9g) "
              "last=(%.9g,%.9g) va=%d vb=%d starts=%d ends=%d\n",
              i,
              path.source_id,
              path.boundary,
              int(path.points.size()),
              path.points.first().x,
              path.points.first().y,
              path.points.last().x,
              path.points.last().y,
              path.vertex_a_id,
              path.vertex_b_id,
              path.point_vertex_ids.is_empty() ? 0 : path.point_vertex_ids.first(),
              path.point_vertex_ids.is_empty() ? 0 : path.point_vertex_ids.last());
    }
  }
  SheetArrangement arrangement;
  const char *arrangement_error = nullptr;
  if (!sheet_arrangement_build(paths, uv_tol, cyclic, arrangement, &arrangement_error)) {
    if (sheet_debug_enabled()) {
      fprintf(stderr,
              "ARR_BUILD_FAIL face=%d paths=%d reason=%s\n",
              face_id,
              int(paths.size()),
              arrangement_error != nullptr ? arrangement_error : "unspecified");
    }
    return rollback();
  }
  if (getenv("SSI_CUT_CROSS_DEBUG")) {
    for (int node = 0; node < arrangement.nodes.size(); node++) {
      if (arrangement.vertex_ids[node] != 0) {
        fprintf(stderr,
                "SSI_CUT_NODE face=%d node=%d vertex=%d uv=(%.9g,%.9g)\n",
                face_id,
                node,
                arrangement.vertex_ids[node],
                arrangement.nodes[node].x,
                arrangement.nodes[node].y);
      }
    }
  }
  stage = "classify regions";
  if (sheet_debug_enabled()) {
    for (int cycle_id = 0; cycle_id < arrangement.cycles.size(); cycle_id++) {
      const SheetArrangementCycle &cycle = arrangement.cycles[cycle_id];
      for (const SheetArrangementUse &use : cycle.uses) {
        const SheetArrangementEdge &edge = arrangement.edges[use.edge];
        fprintf(stderr,
                "ARR_PERIODIC_USE cycle=%d edge=%d path=%d boundary=%d t=[%.4g,%.4g] "
                "nodes=(%d,%d) reversed=%d\n",
                cycle_id,
                use.edge,
                edge.path,
                paths[edge.path].boundary,
                edge.t0,
                edge.t1,
                edge.node_a,
                edge.node_b,
                use.reversed);
      }
    }
  }
  auto classify_fail = [&](const char *reason) {
    if (sheet_debug_enabled()) {
      fprintf(stderr,
              "ARR_CLASSIFY_FAIL face=%d cuts=%d cycles=%d reason=%s\n",
              face_id,
              int(cuts.size()),
              int(arrangement.cycles.size()),
              reason);
    }
    return rollback();
  };
  NurbRegion original_region;
  region_add_face(cu, original_region, face_id);
  auto original_contains = [&](const float2 &point) {
    for (int axis = 0; axis < 2; axis++) {
      if (!cyclic[axis] && (point[axis] < -uv_tol || point[axis] > 1.0f + uv_tol)) {
        return false;
      }
    }
    return region_contains(original_region, point);
  };
  auto left_sample = [&](const SheetArrangementCycle &cycle, float2 &r_sample) {
    if (cycle.polygon.size() < 3 || cycle.uses.size() != cycle.polygon.size()) {
      return false;
    }
    const bool plain_single_loop = !cyclic[0] && !cyclic[1] && face_cycles(cu, face_id) <= 1;
    if (!plain_single_loop) {
      const float2 a = cycle.polygon[0];
      const float2 b = cycle.polygon[1];
      const float2 d = b - a;
      const float length = math::length(d);
      if (length <= uv_tol) {
        return false;
      }
      const float2 normal(-d.y / length, d.x / length);
      for (const float scale : {0.01f, 0.001f, 0.0001f}) {
        const float2 sample = (a + b) * 0.5f + normal * (length * scale);
        if (original_contains(sample)) {
          r_sample = sample;
          return true;
        }
      }
      r_sample = (a + b) * 0.5f + normal * uv_tol;
      return true;
    }
    int longest = -1;
    float longest_sq = 0.0f;
    for (int i = 0; i < cycle.polygon.size(); i++) {
      const float2 d = cycle.polygon[(i + 1) % cycle.polygon.size()] - cycle.polygon[i];
      const float length_sq = math::length_squared(d);
      if (length_sq > longest_sq) {
        longest = i;
        longest_sq = length_sq;
      }
    }
    if (longest < 0 || longest_sq <= 64.0f * uv_tol * uv_tol) {
      if (sheet_debug_enabled()) {
        fprintf(stderr,
                "ARR_WITNESS_SHORT area=%.9g longest=%.9g verts=%d\n",
                cycle.area,
                std::sqrt(std::max(longest_sq, 0.0f)),
                int(cycle.polygon.size()));
      }
      return false;
    }
    const float2 a = cycle.polygon[longest];
    const float2 b = cycle.polygon[(longest + 1) % cycle.polygon.size()];
    const float2 d = b - a;
    const float length = std::sqrt(longest_sq);
    const float2 normal(-d.y / length, d.x / length);
    const float2 midpoint = (a + b) * 0.5f;
    const int own_edge = cycle.uses[longest].edge;
    for (const float scale : {0.0005f, 0.001f, 0.005f, 0.01f, 0.02f}) {
      const float2 sample = midpoint + normal * (length * scale);
      if (math::distance(sample, midpoint) < uv_tol * 8.0f) {
        continue;
      }
      float clearance = FLT_MAX;
      for (int edge_index = 0; edge_index < arrangement.edges.size(); edge_index++) {
        if (edge_index == own_edge) {
          continue;
        }
        const SheetArrangementEdge &edge = arrangement.edges[edge_index];
        const SheetArrangementPath &path = paths[edge.path];
        const float2 p0 = sheet_arrangement_path_point(path, edge.t0);
        const float2 p1 = sheet_arrangement_path_point(path, edge.t1);
        float2 segment_mid = (p0 + p1) * 0.5f;
        float2 shift(0.0f);
        for (int axis = 0; axis < 2; axis++) {
          if (cyclic[axis]) {
            shift[axis] = roundf(sample[axis] - segment_mid[axis]);
          }
        }
        const float2 q0 = p0 + shift;
        const float2 q1 = p1 + shift;
        const float2 segment = q1 - q0;
        const float segment_sq = math::length_squared(segment);
        const float t = segment_sq > 0.0f ?
                            clamp_f(math::dot(sample - q0, segment) / segment_sq, 0.0f, 1.0f) :
                            0.0f;
        clearance = std::min(clearance, math::distance(sample, q0 + segment * t));
      }
      if (clearance >= uv_tol * 8.0f) {
        r_sample = sample;
        return true;
      }
    }
    if (sheet_debug_enabled()) {
      fprintf(stderr,
              "ARR_WITNESS_THIN area=%.9g longest=%.9g\n",
              cycle.area,
              std::sqrt(longest_sq));
    }
    return false;
  };
  Vector<int> face_cycles, hole_cycles, hole_owners;
  Vector<float2> cycle_samples(arrangement.cycles.size());
  auto cycle_contains = [&](const SheetArrangementCycle &cycle, const float2 &point) {
    for (int du = cyclic[0] ? -1 : 0; du <= (cyclic[0] ? 1 : 0); du++) {
      for (int dv = cyclic[1] ? -1 : 0; dv <= (cyclic[1] ? 1 : 0); dv++) {
        if (uv_in_polygon(cycle.polygon, point + float2(float(du), float(dv)))) {
          return true;
        }
      }
    }
    return false;
  };
  for (int i = 0; i < arrangement.cycles.size(); i++) {
    const SheetArrangementCycle &cycle = arrangement.cycles[i];
    if (!left_sample(cycle, cycle_samples[i])) {
      /* A triangle thinner than the witness step is the crack between two samplings
       * of one edge, not a region. A real face is larger and still has to be present. */
      if (std::fabs(cycle.area) < 1.0e-5) {
        continue;
      }
      return classify_fail("could not find a cycle witness away from arrangement edges");
    }
    const bool inside = original_contains(cycle_samples[i]);
    if (sheet_debug_enabled()) {
      fprintf(stderr,
              "ARR_CLASSIFY_CYCLE face=%d index=%d area=%.9g sample=(%.7g,%.7g) inside=%d\n",
              face_id,
              i,
              cycle.area,
              cycle_samples[i].x,
              cycle_samples[i].y,
              inside);
    }
    if (cycle.area > double(uv_tol) * uv_tol) {
      if (inside) {
        face_cycles.append(i);
      }
    }
    else if (inside && std::fabs(cycle.area) >= 1.0e-5) {
      hole_cycles.append(i);
    }
  }
  if (face_cycles.is_empty()) {
    return classify_fail("no positive cycle lies in the original face");
  }
  /* The polygon is unwrapped along the walk, so a loop that goes once around the closed
   * axis ends a turn away from where it started. That loop does not bound a disk. */
  auto winds_once = [&](const SheetArrangementCycle &cycle) {
    if (cyclic[0] == cyclic[1] || cycle.polygon.size() < 3) {
      return false;
    }
    const int axis = cyclic[0] ? 0 : 1;
    const float turn = cycle.polygon.last()[axis] - cycle.polygon.first()[axis];
    return fabsf(fabsf(turn) - 1.0f) < 0.25f;
  };
  /* A clockwise cycle has its own region on the right of the walk. The witness taken on
   * the left falls in the neighbouring band, and a containment test then calls this band
   * a hole of that neighbour. */
  auto interior_in_original = [&](const SheetArrangementCycle &cycle) {
    for (int i = 0; i < cycle.polygon.size(); i++) {
      const float2 a = cycle.polygon[i];
      const float2 b = cycle.polygon[(i + 1) % cycle.polygon.size()];
      const float2 d = b - a;
      const float length = math::length(d);
      if (length <= uv_tol) {
        continue;
      }
      const float2 right(d.y / length, -d.x / length);
      for (const float scale : {0.002f, 0.01f, 0.05f}) {
        if (original_contains((a + b) * 0.5f + right * (length * scale))) {
          return true;
        }
      }
    }
    return false;
  };
  Vector<int> kept_holes;
  for (const int hole_cycle : hole_cycles) {
    const SheetArrangementCycle &cycle = arrangement.cycles[hole_cycle];
    if (winds_once(cycle)) {
      if (interior_in_original(cycle)) {
        face_cycles.append(hole_cycle);
      }
      continue;
    }
    int owner = -1;
    double owner_area = 1.0e100;
    for (int f = 0; f < face_cycles.size(); f++) {
      const SheetArrangementCycle &outer = arrangement.cycles[face_cycles[f]];
      const bool contains = cycle_contains(outer, cycle_samples[hole_cycle]);
      if (sheet_debug_enabled()) {
        fprintf(stderr,
                "ARR_CLASSIFY_OWNER face=%d hole=%d candidate=%d area=%.9g sample=(%.7g,%.7g) "
                "contains=%d\n",
                face_id,
                hole_cycle,
                face_cycles[f],
                outer.area,
                cycle_samples[hole_cycle].x,
                cycle_samples[hole_cycle].y,
                contains);
      }
      if (fabs(outer.area) < owner_area && contains) {
        owner = f;
        owner_area = fabs(outer.area);
      }
    }
    if (owner < 0) {
      /* A periodic face split by a cut that does not nest: the other piece winds
       * backwards and is a face of its own, not a hole missing its owner. */
      face_cycles.append(hole_cycle);
      continue;
    }
    kept_holes.append(hole_cycle);
    hole_owners.append(owner);
  }
  hole_cycles = std::move(kept_holes);

  stage = "split boundary edges at arrangement nodes";
  if (arrangement.vertex_ids.size() != arrangement.nodes.size()) {
    return rollback();
  }
  Vector<int> node_vertices(arrangement.vertex_ids);
  auto assign_vertex = [&](const int node, const int vertex) {
    int &resolved = node_vertices[node];
    if (vertex == 0 || (resolved != 0 && resolved != vertex)) {
      return false;
    }
    resolved = vertex;
    return true;
  };
  Vector<bool> cut_nodes(arrangement.nodes.size(), false);
  Vector<Vector<int>> boundary_edges_by_path(paths.size());
  for (int e = 0; e < arrangement.edges.size(); e++) {
    const SheetArrangementEdge &edge = arrangement.edges[e];
    if (!sources[paths[edge.path].source_id].boundary) {
      cut_nodes[edge.node_a] = true;
      cut_nodes[edge.node_b] = true;
    }
    else {
      boundary_edges_by_path[edge.path].append(e);
    }
  }
  for (int path_id = 0; path_id < paths.size(); path_id++) {
    if (!paths[path_id].boundary) {
      continue;
    }
    Source &source = sources[paths[path_id].source_id];
    Vector<int> &edge_ids = boundary_edges_by_path[path_id];
    if (edge_ids.is_empty()) {
      if (sheet_debug_enabled()) {
        fprintf(stderr, "ARR_SPLIT_EMPTY path=%d\n", path_id);
      }
      return rollback();
    }
    std::sort(edge_ids.begin(), edge_ids.end(), [&](const int a, const int b) {
      return arrangement.edges[a].t0 < arrangement.edges[b].t0;
    });
    const SheetArrangementEdge &first = arrangement.edges[edge_ids.first()];
    const SheetArrangementEdge &last = arrangement.edges[edge_ids.last()];
    if (!assign_vertex(first.node_a, source.edge->vert_a_id) ||
        !assign_vertex(last.node_b, source.edge->vert_b_id))
    {
      if (sheet_debug_enabled()) {
        fprintf(stderr,
                "ARR_SPLIT_VERTEX path=%d node_a=%d vert_a=%d have_a=%d node_b=%d vert_b=%d have_b=%d\n",
                path_id,
                first.node_a,
                source.edge->vert_a_id,
                node_vertices[first.node_a],
                last.node_b,
                source.edge->vert_b_id,
                node_vertices[last.node_b]);
      }
      return rollback();
    }
    struct Split {
      float t;
      int node;
    };
    Vector<Split> splits;
    for (int i = 1; i < edge_ids.size(); i++) {
      const SheetArrangementEdge &edge = arrangement.edges[edge_ids[i]];
      if (cut_nodes[edge.node_a]) {
        splits.append({edge.t0, edge.node_a});
      }
    }
    float remaining_t = last.t1;
    float remaining_sample = source.sample_parameters.last();
    /* Descending splits retain the original coedge as the prefix. The resulting
     * child intervals identify their coedges directly, including reversed uses. */
    for (int i = int(splits.size()) - 1; i >= 0; i--) {
      const Split &split = splits[i];
      const int sample_index = std::min(int(std::floor(split.t)),
                                        int(source.sample_parameters.size()) - 2);
      const float sample = math::interpolate(source.sample_parameters[sample_index],
                                             source.sample_parameters[sample_index + 1],
                                             split.t - float(sample_index));
      float local_sample = sample;
      const float tail = std::floor(remaining_sample);
      if (sample > tail && remaining_sample > tail) {
        local_sample = tail + (sample - tail) / (remaining_sample - tail);
      }
      CurveSheetCurve *curve = curve_by_id(cu, source.edge->curve_id);
      if (curve == nullptr || curve->co_num < 2) {
        if (sheet_debug_enabled()) {
          fprintf(stderr, "ARR_SPLIT_CURVE path=%d\n", path_id);
        }
        return rollback();
      }
      if (source.edge->reversed) {
        local_sample = float(curve->co_num - 1) - local_sample;
      }
      const int seg = std::clamp(int(std::floor(local_sample)), 0, curve->co_num - 2);
      const float fraction = local_sample - float(seg);
      if (fraction < 0.0f || fraction > 1.0f || sample <= 0.0f || sample >= remaining_sample) {
        if (sheet_debug_enabled()) {
          fprintf(stderr,
                  "ARR_SPLIT_PARAM path=%d sample=%.6g remaining=%.6g fraction=%.6g\n",
                  path_id,
                  sample,
                  remaining_sample,
                  fraction);
        }
        return rollback();
      }
      float3 co = curve_sample_point(curve, seg, fraction);
      const int resolved = node_vertices[split.node];
      if (resolved != 0) {
        const float3 existing(vert_by_id(cu, resolved)->co);
        if (math::distance(existing, co) > sheet_tol_of(cu)) {
          if (sheet_debug_enabled()) {
            fprintf(stderr,
                    "ARR_SPLIT_MOVE path=%d dist=%.6g tol=%.6g\n",
                    path_id,
                    math::distance(existing, co),
                    sheet_tol_of(cu));
          }
          return rollback();
        }
        co = existing;
      }
      CurveSheetEdge *old_next = source.edge->next;
      const int vertex = curve_split_at(cu, curve, seg, fraction, co, resolved);
      CurveSheetEdge *child = source.edge->next;
      if (child == old_next || !assign_vertex(split.node, vertex)) {
        if (sheet_debug_enabled()) {
          fprintf(stderr, "ARR_SPLIT_CHILD path=%d vertex=%d\n", path_id, vertex);
        }
        return rollback();
      }
      source.spans.append({split.t, remaining_t, child});
      remaining_t = split.t;
      remaining_sample = sample;
    }
    source.spans.append({0.0f, remaining_t, source.edge});
  }

  stage = "prepare face and loop commit";
  const int old_outer = outer_loop_id(cu, face_id);
  Vector<CurveSheetEdge *> boundary_edge_by_arrangement_edge(arrangement.edges.size(), nullptr);
  for (int e = 0; e < arrangement.edges.size(); e++) {
    const SheetArrangementEdge &edge = arrangement.edges[e];
    const Source &source = sources[paths[edge.path].source_id];
    if (!source.boundary) {
      continue;
    }
    for (const BoundarySpan &span : source.spans) {
      if (edge.t0 >= span.t0 && edge.t1 <= span.t1) {
        boundary_edge_by_arrangement_edge[e] = span.edge;
        break;
      }
    }
    if (boundary_edge_by_arrangement_edge[e] == nullptr) {
      return rollback();
    }
  }
  for (CurveSheetLoop &loop_ref : listbase_typed<CurveSheetLoop>(cu->sheet_loops).items_mutable())
  {
    if (loop_ref.face_id == face_id) {
      sheet_unlink(cu, &cu->sheet_loops, &loop_ref);
      MEM_freeN(&loop_ref);
    }
  }
  for (CurveSheetEdge &edge_ref : listbase_typed<CurveSheetEdge>(cu->sheet_edges).items_mutable())
  {
    if (edge_ref.face_id == face_id) {
      edge_ref.loop_id = 0;
    }
  }
  Vector<int> face_ids, outer_ids;
  for (int f = 0; f < face_cycles.size(); f++) {
    if (f == 0) {
      face_ids.append(face_id);
      outer_ids.append(old_outer != 0 ? old_outer : sheet_id(cu));
      continue;
    }
    CurveSheetFace *other = MEM_callocN<CurveSheetFace>("CurveSheetArrangementFace");
    other->face_id = sheet_id(cu);
    sheet_delta_link(cu, face_id, other->face_id, SREL_SPLIT);
    other->nu_index = face->nu_index;
    other->tolerance = face->tolerance;
    other->carrier_id = face->carrier_id;
    other->sense = face->sense;
    other->role = face->role;
    BLI_addtail(&cu->sheet_faces, other);
    face_ids.append(other->face_id);
    outer_ids.append(sheet_id(cu));
  }
  Vector<int> loop_id_by_cycle(arrangement.cycles.size(), 0);
  Vector<int> cycle_owner(arrangement.cycles.size(), -1);
  for (int f = 0; f < face_cycles.size(); f++) {
    const int loop_id = outer_ids[f];
    loop_id_by_cycle[face_cycles[f]] = loop_id;
    cycle_owner[face_cycles[f]] = f;
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetArrangementOuter");
    loop->loop_id = loop_id;
    loop->face_id = face_ids[f];
    loop->kind = CU_SHEET_LOOP_OUTER;
    BLI_addtail(&cu->sheet_loops, loop);
  }
  for (int h = 0; h < hole_cycles.size(); h++) {
    const int cycle_index = hole_cycles[h];
    const int owner = hole_owners[h];
    const int loop_id = sheet_id(cu);
    loop_id_by_cycle[cycle_index] = loop_id;
    cycle_owner[cycle_index] = owner;
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetArrangementHole");
    loop->loop_id = loop_id;
    loop->face_id = face_ids[owner];
    loop->kind = CU_SHEET_LOOP_HOLE;
    BLI_addtail(&cu->sheet_loops, loop);
  }
  stage = "assign boundary and cut regions";
  Vector<int> cut_cycle_forward(arrangement.edges.size(), -1);
  Vector<int> cut_cycle_reverse(arrangement.edges.size(), -1);
  auto assign_cycle = [&](const int cycle_index, const int owner) {
    const SheetArrangementCycle &cycle = arrangement.cycles[cycle_index];
    const int loop_id = loop_id_by_cycle[cycle_index];
    for (const SheetArrangementUse &use : cycle.uses) {
      const SheetArrangementEdge &edge = arrangement.edges[use.edge];
      const Source &source = sources[paths[edge.path].source_id];
      if (source.boundary) {
        CurveSheetEdge *boundary_edge = boundary_edge_by_arrangement_edge[use.edge];
        if (boundary_edge == nullptr ||
            (boundary_edge->loop_id != 0 &&
             (boundary_edge->loop_id != loop_id || boundary_edge->face_id != face_ids[owner])))
        {
          if (sheet_debug_enabled()) {
            fprintf(stderr,
                    "ARR_BOUNDARY_ASSIGN_FAIL face=%d cycle=%d arrangement_edge=%d path=%d "
                    "source=%d t=[%.7g,%.7g] nodes=(%d,%d) reversed=%d edge_id=%d "
                    "edge_face=%d edge_loop=%d target_face=%d target_loop=%d\n",
                    face_id,
                    cycle_index,
                    use.edge,
                    edge.path,
                    paths[edge.path].source_id,
                    edge.t0,
                    edge.t1,
                    edge.node_a,
                    edge.node_b,
                    use.reversed,
                    boundary_edge != nullptr ? boundary_edge->edge_id : 0,
                    boundary_edge != nullptr ? boundary_edge->face_id : 0,
                    boundary_edge != nullptr ? boundary_edge->loop_id : 0,
                    face_ids[owner],
                    loop_id);
          }
          return false;
        }
        /* The kept piece can walk an original edge backwards. Turn the coedge
         * to match that walk the first time it is claimed. */
        if (use.reversed && boundary_edge->loop_id == 0) {
          boundary_edge->reversed = !boundary_edge->reversed;
          std::swap(boundary_edge->vert_a_id, boundary_edge->vert_b_id);
          float tmp[3];
          copy_v3_v3(tmp, boundary_edge->a);
          copy_v3_v3(boundary_edge->a, boundary_edge->b);
          copy_v3_v3(boundary_edge->b, tmp);
        }
        boundary_edge->face_id = face_ids[owner];
        boundary_edge->loop_id = loop_id;
      }
      else {
        int &slot = use.reversed ? cut_cycle_reverse[use.edge] : cut_cycle_forward[use.edge];
        if (slot >= 0 && slot != cycle_index) {
          if (sheet_debug_enabled()) {
            fprintf(stderr,
                    "ARR_CUT_ASSIGN_CONFLICT face=%d cycle=%d edge=%d reversed=%d old_owner=%d "
                    "new_cycle=%d\n",
                    face_id,
                    cycle_index,
                    use.edge,
                    use.reversed,
                    slot,
                    cycle_index);
          }
          return false;
        }
        slot = cycle_index;
      }
    }
    return true;
  };
  for (int f = 0; f < face_cycles.size(); f++) {
    if (!assign_cycle(face_cycles[f], f)) {
      return classify_fail("failed to assign an outer boundary or cut edge");
    }
  }
  for (int h = 0; h < hole_cycles.size(); h++) {
    if (!assign_cycle(hole_cycles[h], hole_owners[h])) {
      return classify_fail("failed to assign a hole boundary or cut edge");
    }
  }
  for (Source &source : sources) {
    if (source.boundary && source.edge != nullptr && source.edge->loop_id == 0) {
      /* A numerical crack kept this edge out of the sampled region. With one retained
       * face it is still that face's boundary. */
      if (face_ids.size() == 1) {
        source.edge->face_id = face_ids[0];
        source.edge->loop_id = outer_ids[0];
        continue;
      }
      /* A closed boundary the cut never touches, such as the far circle of a cylinder,
       * stays a loop of the piece that still reaches it. */
      if (source.edge->vert_a_id == source.edge->vert_b_id && nu != nullptr &&
          cyclic[0] != cyclic[1])
      {
        /* Around a periodic face the circle and the piece's other loop both wind once, so
         * neither is a polygon that contains the band between them. The piece is the region
         * the circle looks into: go from the circle along the axis to the first arrangement
         * edge, and take the cycle on the near side of it. */
        const int source_index = int(&source - sources.begin());
        const int along = cyclic[0] ? 1 : 0;
        const int around = 1 - along;
        const SheetArrangementPath *own = nullptr;
        for (const SheetArrangementPath &path : paths) {
          if (path.source_id == source_index && path.points.size() >= 2) {
            own = &path;
            break;
          }
        }
        Vector<int> forward_cycle(arrangement.edges.size(), -1);
        Vector<int> reverse_cycle(arrangement.edges.size(), -1);
        for (int c = 0; c < arrangement.cycles.size(); c++) {
          for (const SheetArrangementUse &use : arrangement.cycles[c].uses) {
            (use.reversed ? reverse_cycle : forward_cycle)[use.edge] = c;
          }
        }
        int reached = -1;
        bool agreed = own != nullptr;
        const int segments = (own != nullptr) ? int(own->points.size()) - 1 : 0;
        for (const float fraction : {0.17f, 0.5f, 0.83f}) {
          if (!agreed) {
            break;
          }
          const int segment = std::clamp(int(fraction * float(segments)), 0, segments - 1);
          const float2 base = (own->points[segment] + own->points[segment + 1]) * 0.5f;
          float side = 0.0f;
          for (const float sign : {1.0f, -1.0f}) {
            float2 probe = base;
            probe[along] += sign * 1.0e-3f;
            if (original_contains(probe)) {
              side = sign;
              break;
            }
          }
          float nearest = FLT_MAX;
          int hit_edge = -1;
          bool near_side_left = false;
          for (int e = 0; side != 0.0f && e < arrangement.edges.size(); e++) {
            const SheetArrangementEdge &edge = arrangement.edges[e];
            const SheetArrangementPath &path = paths[edge.path];
            if (path.source_id == source_index) {
              continue;
            }
            /* Forward runs from t0 to t1; the cycle on its left walks it forward. */
            Vector<float> ts = {edge.t0};
            for (float t = std::floor(edge.t0) + 1.0f; t < edge.t1; t += 1.0f) {
              ts.append(t);
            }
            ts.append(edge.t1);
            for (int k = 0; k + 1 < ts.size(); k++) {
              float2 p0 = sheet_arrangement_path_point(path, ts[k]);
              float2 p1 = sheet_arrangement_path_point(path, ts[k + 1]);
              const float shift = roundf(base[around] - (p0[around] + p1[around]) * 0.5f);
              p0[around] += shift;
              p1[around] += shift;
              const float run = p1[around] - p0[around];
              if (fabsf(run) <= 1.0e-9f) {
                continue;
              }
              const float t = (base[around] - p0[around]) / run;
              if (t < 0.0f || t > 1.0f) {
                continue;
              }
              const float distance = (p0[along] + (p1[along] - p0[along]) * t - base[along]) *
                                     side;
              if (distance <= uv_tol || distance >= nearest) {
                continue;
              }
              nearest = distance;
              hit_edge = e;
              float2 back(0.0f);
              back[along] = -side;
              near_side_left = sheet_arrangement_cross(p1 - p0, back) > 0.0f;
            }
          }
          const int cycle = (hit_edge < 0) ? -1 :
                            near_side_left ? forward_cycle[hit_edge] :
                                             reverse_cycle[hit_edge];
          int piece = -1;
          for (int f = 0; cycle >= 0 && f < face_cycles.size(); f++) {
            if (face_cycles[f] == cycle) {
              piece = f;
            }
          }
          for (int h = 0; cycle >= 0 && h < hole_cycles.size(); h++) {
            if (hole_cycles[h] == cycle) {
              piece = hole_owners[h];
            }
          }
          if (sheet_debug_enabled()) {
            fprintf(stderr,
                    "ARR_PERIODIC_KEPT_BOUNDARY edge=%d base=(%.6g,%.6g) side=%g hit=%d "
                    "distance=%.6g cycle=%d piece=%d\n",
                    source.edge->edge_id,
                    base.x,
                    base.y,
                    side,
                    hit_edge,
                    nearest,
                    cycle,
                    piece);
          }
          if (piece < 0 || (reached >= 0 && reached != piece)) {
            agreed = false;
            break;
          }
          reached = piece;
        }
        if (agreed && reached >= 0) {
          /* The circle is the other rail of the band it faces, the same way a bore keeps
           * its end circle on the outer loop. A hole would drop it from the outline and
           * the two cut circles would be paired across the slot. */
          source.edge->face_id = face_ids[reached];
          source.edge->loop_id = outer_ids[reached];
          continue;
        }
      }
      else if (source.edge->vert_a_id == source.edge->vert_b_id && nu != nullptr) {
        float2 uv;
        if (project_point(nu, source.edge->a, nullptr, sheet_sample_tol(cu), uv) <= tol) {
          /* Step off the circle into the face it bounds, less than half way to the nearest other
           * edge: a cut circle close around it (a bore grown past its chamfer) leaves a ring
           * narrower than any fixed step, and a step across the ring lands in the wrong piece. */
          const int source_index = int(&source - sources.begin());
          float clearance = 0.1f;
          for (const SheetArrangementEdge &edge : arrangement.edges) {
            const SheetArrangementPath &path = paths[edge.path];
            if (path.source_id == source_index) {
              continue;
            }
            Vector<float> ts = {edge.t0};
            for (float t = std::floor(edge.t0) + 1.0f; t < edge.t1; t += 1.0f) {
              ts.append(t);
            }
            ts.append(edge.t1);
            for (int k = 0; k + 1 < ts.size(); k++) {
              const float2 p0 = sheet_arrangement_path_point(path, ts[k]);
              const float2 d = sheet_arrangement_path_point(path, ts[k + 1]) - p0;
              const float len2 = math::length_squared(d);
              const float s = len2 > 0.0f ? clamp_f(math::dot(uv - p0, d) / len2, 0.0f, 1.0f) :
                                            0.0f;
              clearance = std::min(clearance, math::distance(uv, p0 + d * s));
            }
          }
          const float reach = std::max(0.4f * clearance, 4.0f * uv_tol);
          int reached = -1;
          const float2 steps[4] = {float2(0.0f, -reach),
                                   float2(0.0f, reach),
                                   float2(-reach, 0.0f),
                                   float2(reach, 0.0f)};
          for (const float2 &step : steps) {
            if (!original_contains(uv + step)) {
              continue;
            }
            for (int f = 0; f < face_cycles.size(); f++) {
              if (cycle_contains(arrangement.cycles[face_cycles[f]], uv + step)) {
                reached = f;
                break;
              }
            }
            if (reached >= 0) {
              break;
            }
          }
          if (reached >= 0) {
            const int loop_id = sheet_id(cu);
            CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetArrangementKeptBoundary");
            loop->loop_id = loop_id;
            loop->face_id = face_ids[reached];
            loop->kind = CU_SHEET_LOOP_HOLE;
            BLI_addtail(&cu->sheet_loops, loop);
            source.edge->face_id = face_ids[reached];
            source.edge->loop_id = loop_id;
            continue;
          }
        }
      }
      /* The walk left a boundary span out. If only one retained face already meets
       * it at a corner, the span is that face's. */
      int owner = -1;
      bool ambiguous = false;
      for (int f = 0; f < face_ids.size(); f++) {
        bool uses = false;
        for (const CurveSheetEdge &edge : cu->sheet_edges) {
          if (edge.face_id != face_ids[f] || edge.loop_id != outer_ids[f]) {
            continue;
          }
          if (edge.vert_a_id == source.edge->vert_a_id || edge.vert_b_id == source.edge->vert_a_id ||
              edge.vert_a_id == source.edge->vert_b_id || edge.vert_b_id == source.edge->vert_b_id)
          {
            uses = true;
            break;
          }
        }
        if (uses) {
          ambiguous = owner >= 0;
          owner = f;
        }
      }
      if (owner >= 0 && !ambiguous) {
        source.edge->face_id = face_ids[owner];
        source.edge->loop_id = outer_ids[owner];
        continue;
      }
      if (sheet_debug_enabled()) {
        fprintf(stderr,
                "ARR_ORPHAN_BOUNDARY edge=%d verts=%d,%d faces=%d owner=%d ambiguous=%d\n",
                source.edge->edge_id,
                source.edge->vert_a_id,
                source.edge->vert_b_id,
                int(face_ids.size()),
                owner,
                ambiguous ? 1 : 0);
      }
      return classify_fail("an original boundary edge is not in a retained region");
    }
  }

  stage = "commit shared cut edges";
  Vector<Vector<int>> edges_at_node(arrangement.nodes.size());
  Vector<Vector<int>> cut_edges_by_path(paths.size());
  for (int e = 0; e < arrangement.edges.size(); e++) {
    const SheetArrangementEdge &edge = arrangement.edges[e];
    edges_at_node[edge.node_a].append(e);
    edges_at_node[edge.node_b].append(e);
    const Source &source = sources[paths[edge.path].source_id];
    if (!source.boundary) {
      cut_edges_by_path[edge.path].append(e);
    }
  }
  auto commit_cut_span = [&](const int path_id, const Vector<int> &edge_ids) {
    if (edge_ids.is_empty()) {
      return false;
    }
    const bool span_debug = std::getenv("SHEET_SPAN_DEBUG") != nullptr;
    const SheetArrangementEdge &first = arrangement.edges[edge_ids.first()];
    const SheetArrangementEdge &last = arrangement.edges[edge_ids.last()];
    const Source &source = sources[paths[path_id].source_id];
    const int fwd_cycle = cut_cycle_forward[edge_ids.first()];
    const int back_cycle = cut_cycle_reverse[edge_ids.first()];
    const int fwd = (fwd_cycle >= 0) ? cycle_owner[fwd_cycle] : -1;
    const int back = (back_cycle >= 0) ? cycle_owner[back_cycle] : -1;
    for (int i = 0; i < edge_ids.size(); i++) {
      const int edge_id = edge_ids[i];
      if (cut_cycle_forward[edge_id] != fwd_cycle || cut_cycle_reverse[edge_id] != back_cycle ||
          (i > 0 &&
           arrangement.edges[edge_ids[i - 1]].node_b != arrangement.edges[edge_id].node_a))
      {
        if (span_debug) {
          fprintf(stderr,
                  "SPAN_FAIL path=%d edge=%d index=%d reason=%s fwd=%d/%d back=%d/%d "
                  "prev_b=%d node_a=%d\n",
                  path_id,
                  edge_id,
                  i,
                  (i > 0 && arrangement.edges[edge_ids[i - 1]].node_b !=
                                arrangement.edges[edge_id].node_a) ?
                      "disconnected" :
                      "cycle",
                  cut_cycle_forward[edge_id],
                  fwd_cycle,
                  cut_cycle_reverse[edge_id],
                  back_cycle,
                  i > 0 ? arrangement.edges[edge_ids[i - 1]].node_b : -1,
                  arrangement.edges[edge_id].node_a);
        }
        return false;
      }
    }
    if (fwd < 0 || back < 0 || fwd == back) {
      if (span_debug) {
        fprintf(stderr,
                "SPAN_FAIL path=%d reason=owners fwd=%d back=%d fwd_cycle=%d back_cycle=%d "
                "edges=%d t=[%.9g,%.9g] nodes=(%d,%d)\n",
                path_id,
                fwd,
                back,
                fwd_cycle,
                back_cycle,
                int(edge_ids.size()),
                first.t0,
                last.t1,
                first.node_a,
                last.node_b);
        for (const int edge_id : edge_ids) {
          const SheetArrangementEdge &edge = arrangement.edges[edge_id];
          fprintf(stderr,
                  "SPAN_FAIL_EDGE id=%d path=%d nodes=(%d,%d) t=[%.9g,%.9g] fwd=%d back=%d "
                  "uv=(%.9g,%.9g)-(%.9g,%.9g)\n",
                  edge_id,
                  edge.path,
                  edge.node_a,
                  edge.node_b,
                  edge.t0,
                  edge.t1,
                  cut_cycle_forward[edge_id],
                  cut_cycle_reverse[edge_id],
                  arrangement.nodes[edge.node_a].x,
                  arrangement.nodes[edge.node_a].y,
                  arrangement.nodes[edge.node_b].x,
                  arrangement.nodes[edge.node_b].y);
        }
      }
      return false;
    }
    auto resolve_node = [&](const int node, const float t) {
      int &vertex = node_vertices[node];
      if (vertex == 0) {
        const int sample = std::min(int(std::floor(t)), int(source.co.size()) - 2);
        const float3 co = math::interpolate(
            source.co[sample], source.co[sample + 1], t - float(sample));
        vertex = vert_new(cu, co)->vert_id;
      }
      return vertex;
    };
    const int vert_a = resolve_node(first.node_a, first.t0);
    const int vert_b = resolve_node(last.node_b, last.t1);
    const float3 co_a(vert_by_id(cu, vert_a)->co);
    const float3 co_b(vert_by_id(cu, vert_b)->co);
    if (vert_a == vert_b) {
      return false;
    }
    Vector<float3> seg;
    const float t0 = first.t0, t1 = last.t1;
    seg.append(
        math::interpolate(source.co[int(std::floor(t0))],
                          source.co[std::min(int(std::floor(t0)) + 1, int(source.co.size()) - 1)],
                          t0 - std::floor(t0)));
    for (int i = int(std::floor(t0)) + 1; i < int(std::ceil(t1)); i++) {
      if (i >= 0 && i < source.co.size()) {
        seg.append(source.co[i]);
      }
    }
    seg.append(
        math::interpolate(source.co[std::min(int(std::floor(t1)), int(source.co.size()) - 1)],
                          source.co[std::min(int(std::floor(t1)) + 1, int(source.co.size()) - 1)],
                          t1 - std::floor(t1)));
    if (seg.size() < 2) {
      return false;
    }
    seg.first() = co_a;
    seg.last() = co_b;
    Vector<float> uv;
    if (source.segment_uses.is_empty()) {
      for (const float3 &p : seg) {
        float u = 0.0f, v = 0.0f, distance = 0.0f;
        project_to_nurb(nu, p, u, v, distance);
        uv.append(u);
        uv.append(v);
      }
    }
    else if (!sheet_intersection_use_uv(table,
                                        source.segment_uses,
                                        int(source.co.size()),
                                        source.segment_uses.first().first,
                                        source.segment_uses.first().last,
                                        face->nu_index,
                                        uv))
    {
      return false;
    }
    const int pcurve = sheet_pcurve(cu, ob, nu, uv);
    CurveSheetEdge *forward = make_span_edge(
        cu, loop_id_by_cycle[fwd_cycle], face_ids[fwd], face->nu_index, vert_a, vert_b, pcurve);
    CurveSheetEdge *reverse = make_span_edge(
        cu, loop_id_by_cycle[back_cycle], face_ids[back], face->nu_index, vert_b, vert_a, pcurve);
    if (!imprint_curve(cu,
                       nu,
                       seg,
                       forward,
                       reverse,
                       table,
                       source.segment_uses,
                       source.segment_uses.is_empty() ? 0 : source.segment_uses.first().first,
                       source.segment_uses.is_empty() ? 0 : source.segment_uses.first().last))
    {
      return false;
    }
    make_share(cu, ob, forward, reverse);
    return true;
  };
  auto can_join_cut_edges = [&](const int first_id, const int next_id) {
    const SheetArrangementEdge &first = arrangement.edges[first_id];
    const SheetArrangementEdge &next = arrangement.edges[next_id];
    if (first.path != next.path || first.node_b != next.node_a ||
        edges_at_node[first.node_b].size() != 2 ||
        cut_cycle_forward[first_id] != cut_cycle_forward[next_id] ||
        cut_cycle_reverse[first_id] != cut_cycle_reverse[next_id])
    {
      return false;
    }
    const Vector<int> &fan = edges_at_node[first.node_b];
    return (fan[0] == first_id && fan[1] == next_id) || (fan[1] == first_id && fan[0] == next_id);
  };
  for (int path_id = 0; path_id < cut_edges_by_path.size(); path_id++) {
    Vector<int> &edge_ids = cut_edges_by_path[path_id];
    if (edge_ids.is_empty()) {
      continue;
    }
    std::sort(edge_ids.begin(), edge_ids.end(), [&](const int a, const int b) {
      return arrangement.edges[a].t0 < arrangement.edges[b].t0;
    });
    Vector<int> span;
    span.append(edge_ids.first());
    for (int i = 1; i < edge_ids.size(); i++) {
      if (can_join_cut_edges(edge_ids[i - 1], edge_ids[i])) {
        span.append(edge_ids[i]);
      }
      else {
        if (!commit_cut_span(path_id, span)) {
          return classify_fail("failed to commit a cut span between two regions");
        }
        span.clear();
        span.append(edge_ids[i]);
      }
    }
    if (!commit_cut_span(path_id, span)) {
      return classify_fail("failed to commit the final cut span between two regions");
    }
  }
  sheet_order_loops(cu);
  if (sheet_debug_enabled()) {
    fprintf(stderr,
            "ARR_COMMIT face=%d cuts=%d faces=%d edges=%d\n",
            face_id,
            int(cuts.size()),
            BLI_listbase_count(&cu->sheet_faces),
            BLI_listbase_count(&cu->sheet_edges));
  }
  BKE_id_free(nullptr, snapshot);
  committed = true;
  return true;
}

/**
 * Cuts into a face whose edges make more than one cycle: a face with holes, or a belt. A cut
 * from one cycle to another does not split the face, it joins the two cycles, and the next
 * one splits it: the plain imprint, which walks one outer loop, cannot do this. Here all the
 * cuts go in at once. The cycles are split at the ends of the cuts, and the new boundaries
 * are walked: along an edge of the face into the cut that starts or ends where it arrives,
 * along a cut onto the edge of the face that leaves where the cut arrives. Each walk with a
 * cut in it is a face; a hole no cut reaches goes to the face around it. False when the walk
 * is not one this can tell, as a cut run both ways in one walk; the edges of the face may
 * then be split at the ends of the cuts, and it is otherwise unchanged.
 */
static bool imprint_loop_cuts(Object *ob,
                              const int face_id,
                              Vector<LoopCut> &cuts,
                              bool *r_rejected,
                              SheetIntersectionTable *table,
                              const bool allow_single_branch)
{
  if (r_rejected != nullptr) {
    *r_rejected = false;
  }
  bool arrangement_attempted = false;
  const bool arrangement_committed = imprint_loop_cuts_arranged(
      ob, face_id, cuts, &arrangement_attempted, table, allow_single_branch);
  if (arrangement_attempted) {
    if (!arrangement_committed && r_rejected != nullptr) {
      *r_rejected = true;
    }
    return arrangement_committed;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (face == nullptr || nu == nullptr || cuts.is_empty()) {
    return false;
  }
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0 || (nu->flagv & CU_NURB_CYCLIC) != 0;
  const float tol = std::max(sheet_tol_of(cu) * 8.0f, 1.0e-3f);
  /* The ends onto the edges, and the edges split there. */
  for (LoopCut &cut : cuts) {
    for (const bool start : {true, false}) {
      if (!cut.segment_uses.is_empty()) {
        continue;
      }
      const float3 p(&cut.pts[start ? 0 : cut.pts.size() - 3]);
      if (CurveSheetEdge *edge = face_edge_near(cu, face_id, p, tol)) {
        extend_cut_end(cu, face, edge->loop_id, cut.pts, start);
      }
    }
  }
  /* An end next to a vertex of the face takes that vertex: the other body's cut along the
   * next face ends there too, and a second split a hair away leaves a sliver edge. */
  auto vertex_near = [&](const float3 &p) {
    int best = 0;
    float best_d = sheet_tol_of(cu);
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      for (const int v : {edge.vert_a_id, edge.vert_b_id}) {
        const CurveSheetVertex *vert = vert_by_id(cu, v);
        if (vert != nullptr && math::distance(float3(vert->co), p) <= best_d) {
          best_d = math::distance(float3(vert->co), p);
          best = v;
        }
      }
    }
    return best;
  };
  for (LoopCut &cut : cuts) {
    if (cut.segment_uses.is_empty()) {
      drop_end_kinks(cu, cut.pts, cut.breaks);
    }
  }
  Set<int> ends;
  for (LoopCut &cut : cuts) {
    for (const bool start : {true, false}) {
      float *p = &cut.pts[start ? 0 : cut.pts.size() - 3];
      const int sample = start ? 0 : int(cut.pts.size() / 3) - 1;
      int v = cut.segment_uses.is_empty() ? vertex_near(float3(p)) : cut.point_vertex_ids[sample];
      if (v != 0) {
        copy_v3_v3(p, vert_by_id(cu, v)->co);
      }
      else if (CurveSheetEdge *edge = face_edge_near(cu, face_id, float3(p), tol)) {
        v = split_edge_at_point(cu, edge, p);
      }
      if (v == 0 || !ends.add(v)) {
        return false;
      }
      (start ? cut.v0 : cut.v1) = v;
    }
  }
  /* The edges of the face, by the vertex they leave. */
  Map<int, CurveSheetEdge *> out;
  Vector<CurveSheetEdge *> boundary;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    if (!out.add(edge.vert_a_id, &edge)) {
      return false;
    }
    boundary.append(&edge);
  }
  Map<const CurveSheetEdge *, int> boundary_index;
  for (int i = 0; i < boundary.size(); i++) {
    boundary_index.add(boundary[i], i);
  }
  /* Where a cut starts (forward, 2 j) or ends (backward, 2 j + 1). */
  Map<int, int> cut_at;
  for (int j = 0; j < cuts.size(); j++) {
    cut_at.add(cuts[j].v0, 2 * j);
    cut_at.add(cuts[j].v1, 2 * j + 1);
  }
  /* Walks. An element is an edge of the face (>= 0, its index in `boundary`) or a way along
   * a cut (< 0: -1 - (2 j + backward)). */
  constexpr int none = INT_MIN;
  auto edge_from = [&](const int v) {
    CurveSheetEdge *const *e = out.lookup_ptr(v);
    return (e != nullptr) ? boundary_index.lookup(*e) : none;
  };
  auto next_of = [&](const int elem) {
    if (elem >= 0) {
      const int v = boundary[elem]->vert_b_id;
      const int *c = cut_at.lookup_ptr(v);
      return (c != nullptr) ? -1 - *c : edge_from(v);
    }
    const int c = -1 - elem;
    return edge_from((c % 2 == 0) ? cuts[c / 2].v1 : cuts[c / 2].v0);
  };
  Vector<bool> used_edge(boundary.size(), false), used_cut(2 * cuts.size(), false);
  auto is_used = [&](const int elem) {
    return (elem >= 0) ? bool(used_edge[elem]) : bool(used_cut[-1 - elem]);
  };
  auto mark = [&](const int elem) {
    if (elem >= 0) {
      used_edge[elem] = true;
    }
    else {
      used_cut[-1 - elem] = true;
    }
  };
  struct Walk {
    Vector<int> elems;
    bool has_cut = false;
  };
  auto run_walk = [&](const int first, Walk &r_walk) {
    int elem = first;
    for (int guard = 0; guard <= boundary.size() + 2 * cuts.size(); guard++) {
      if (elem == none) {
        return false;
      }
      if (is_used(elem)) {
        return elem == first;
      }
      mark(elem);
      r_walk.elems.append(elem);
      r_walk.has_cut |= elem < 0;
      elem = next_of(elem);
    }
    return false;
  };
  Vector<Walk> walks;
  for (int i = 0; i < boundary.size(); i++) {
    if (!used_edge[i]) {
      Walk walk;
      if (!run_walk(i, walk)) {
        return false;
      }
      walks.append(std::move(walk));
    }
  }
  for (int c = 0; c < 2 * cuts.size(); c++) {
    if (!used_cut[c]) {
      Walk walk;
      if (!run_walk(-1 - c, walk)) {
        return false;
      }
      walks.append(std::move(walk));
    }
  }
  /* A walk that takes a cut both ways is a slit, not a face. */
  for (const Walk &walk : walks) {
    Set<int> seen;
    for (const int elem : walk.elems) {
      if (elem < 0 && !seen.add((-1 - elem) / 2)) {
        return false;
      }
    }
  }
  /* The walk in UV, for which way round it runs and what it holds. */
  auto walk_uv = [&](const Walk &walk) {
    Vector<float2> poly;
    for (const int elem : walk.elems) {
      if (elem >= 0) {
        Vector<float2> uv;
        if (coedge_uv(cu, boundary[elem], uv)) {
          poly.extend(uv);
        }
        continue;
      }
      const int c = -1 - elem;
      const Vector<float> &pts = cuts[c / 2].pts;
      const int n = int(pts.size() / 3);
      for (int k = 0; k < n; k++) {
        const int i = (c % 2 == 0) ? k : n - 1 - k;
        float u = 0.0f, v = 0.0f, d = 0.0f;
        project_to_nurb(nu, &pts[int64_t(i) * 3], u, v, d);
        poly.append(float2(u, v));
      }
    }
    return poly;
  };
  auto area_of = [](const Vector<float2> &poly) {
    double a = 0.0;
    for (int i = 0; i < poly.size(); i++) {
      const float2 &p = poly[i];
      const float2 &q = poly[(i + 1) % poly.size()];
      a += 0.5 * (double(p.x) * q.y - double(q.x) * p.y);
    }
    return a;
  };
  Vector<int> face_walks, hole_walks;
  for (int w = 0; w < walks.size(); w++) {
    (walks[w].has_cut ? face_walks : hole_walks).append(w);
  }
  if (face_walks.is_empty()) {
    return false;
  }
  const bool cyc_u = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (nu->flagv & CU_NURB_CYCLIC) != 0;
  /* Turns of a walk around a surface closed one way. */
  auto turns_of = [&](const Vector<float2> &poly) {
    const int axis = cyc_u ? 0 : 1;
    double t = 0.0;
    for (int i = 0; i < poly.size(); i++) {
      double d = double(poly[(i + 1) % poly.size()][axis]) - double(poly[i][axis]);
      d -= std::round(d);
      t += d;
    }
    return t;
  };
  Vector<Vector<float2>> face_polys;
  for (const int w : face_walks) {
    face_polys.append(walk_uv(walks[w]));
    if (!cyclic && area_of(face_polys.last()) <= 0.0) {
      return false;
    }
  }
  /* An untouched cycle is a hole in one of the new faces. On a plane it is the face whose UV
   * outline holds it. On a belt it is the other ring, and goes with the face that still runs
   * around: the cut ended on one ring and cut a patch off the side of the belt. */
  Vector<int> hole_owner;
  for (const int w : hole_walks) {
    const Vector<float2> poly = walk_uv(walks[w]);
    if (poly.is_empty()) {
      return false;
    }
    int owner = -1;
    if (cyclic) {
      if (cyc_u == cyc_v || fabs(turns_of(poly)) < 0.5) {
        return false;
      }
      for (int f = 0; f < face_polys.size(); f++) {
        if (fabs(turns_of(face_polys[f])) >= 0.5) {
          if (owner >= 0) {
            return false;
          }
          owner = f;
        }
      }
    }
    else {
      if (area_of(poly) >= 0.0) {
        return false;
      }
      for (int f = 0; f < face_polys.size(); f++) {
        if (uv_in_polygon(face_polys[f], poly[0])) {
          owner = f;
        }
      }
    }
    if (owner < 0) {
      return false;
    }
    hole_owner.append(owner);
  }
  /* Faces and loops: the first walk keeps the face and its outer loop. */
  const int old_outer = outer_loop_id(cu, face_id);
  Vector<int> face_of, loop_of;
  for (int f = 0; f < face_walks.size(); f++) {
    if (f == 0) {
      face_of.append(face_id);
      loop_of.append(old_outer);
      continue;
    }
    CurveSheetFace *other = MEM_callocN<CurveSheetFace>("CurveSheetSplitFace");
    other->face_id = sheet_id(cu);
    sheet_delta_link(cu, face_id, other->face_id, SREL_SPLIT);
    other->nu_index = face->nu_index;
    other->tolerance = face->tolerance;
    other->carrier_id = face->carrier_id;
    other->sense = face->sense;
    other->role = face->role;
    BLI_addtail(&cu->sheet_faces, other);
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetSplitLoop");
    loop->loop_id = sheet_id(cu);
    loop->face_id = other->face_id;
    loop->kind = CU_SHEET_LOOP_OUTER;
    BLI_addtail(&cu->sheet_loops, loop);
    face_of.append(other->face_id);
    loop_of.append(loop->loop_id);
  }
  /* A hole no cut reached moves whole to the face around it. */
  Set<int> kept_loops = {old_outer};
  for (int h = 0; h < hole_walks.size(); h++) {
    const Walk &walk = walks[hole_walks[h]];
    const int loop_id = boundary[walk.elems[0]]->loop_id;
    const int owner = hole_owner[h];
    if (loop_id == old_outer) {
      /* The other ring of a belt was in the outer loop: it stays in the outer loop of the
       * face that runs around. */
      for (const int elem : walk.elems) {
        boundary[elem]->face_id = face_of[owner];
        boundary[elem]->loop_id = loop_of[owner];
      }
      continue;
    }
    kept_loops.add(loop_id);
    for (CurveSheetLoop &loop : cu->sheet_loops) {
      if (loop.loop_id == loop_id) {
        loop.face_id = face_of[owner];
      }
    }
    for (const int elem : walk.elems) {
      boundary[elem]->face_id = face_of[owner];
    }
  }
  /* Edges of the face go to the face of their walk; each way along a cut too. */
  Vector<int> cut_face(2 * cuts.size(), -1);
  for (int f = 0; f < face_walks.size(); f++) {
    for (const int elem : walks[face_walks[f]].elems) {
      if (elem >= 0) {
        boundary[elem]->face_id = face_of[f];
        boundary[elem]->loop_id = loop_of[f];
      }
      else {
        cut_face[-1 - elem] = f;
      }
    }
  }
  /* The hole loops a cut reached are outlines now, and have no edges left. */
  for (CurveSheetLoop &loop_ref : listbase_typed<CurveSheetLoop>(cu->sheet_loops).items_mutable())
  {
    if (loop_ref.face_id == face_id && !kept_loops.contains(loop_ref.loop_id)) {
      sheet_unlink(cu, &cu->sheet_loops, &loop_ref);
      MEM_freeN(&loop_ref);
    }
  }
  /* The cuts, split where they pass from one face of the other body to the next. */
  for (int j = 0; j < cuts.size(); j++) {
    const Vector<float> &pts = cuts[j].pts;
    const Vector<int> keep = cuts[j].segment_uses.is_empty() ?
                                 imprint_split_points(pts, cuts[j].breaks, false) :
                                 tracked_split_points(int(pts.size() / 3), cuts[j].segment_uses);
    Vector<int> verts = {cuts[j].v0};
    for (int k = 1; k + 1 < keep.size(); k++) {
      const int staged = cuts[j].point_vertex_ids.size() == pts.size() / 3 ?
                             cuts[j].point_vertex_ids[keep[k]] :
                             0;
      verts.append(staged != 0 ? staged : vert_new(cu, &pts[int64_t(keep[k]) * 3])->vert_id);
    }
    verts.append(cuts[j].v1);
    const int f_fwd = cut_face[2 * j];
    const int f_back = cut_face[2 * j + 1];
    for (int k = 0; k + 1 < verts.size(); k++) {
      Vector<float> uv;
      Vector<float3> seg;
      for (int i = keep[k]; i <= keep[k + 1]; i++) {
        float3 co(&pts[int64_t(i) * 3]);
        if (i == keep[k] || i == keep[k + 1]) {
          if (const CurveSheetVertex *end = vert_by_id(cu,
                                                       (i == keep[k]) ? verts[k] : verts[k + 1]))
          {
            co = float3(end->co);
          }
        }
        seg.append(co);
        if (cuts[j].segment_uses.is_empty()) {
          float u = 0.0f, v = 0.0f, d = 0.0f;
          project_to_nurb(nu, co, u, v, d);
          uv.append(u);
          uv.append(v);
        }
      }
      if (!cuts[j].segment_uses.is_empty() && !sheet_intersection_use_uv(table,
                                                                         cuts[j].segment_uses,
                                                                         int(pts.size() / 3),
                                                                         keep[k],
                                                                         keep[k + 1],
                                                                         face->nu_index,
                                                                         uv))
      {
        return false;
      }
      const int pcurve = sheet_pcurve(cu, ob, nu, uv);
      CurveSheetEdge *fwd = make_span_edge(
          cu, loop_of[f_fwd], face_of[f_fwd], face->nu_index, verts[k], verts[k + 1], pcurve);
      CurveSheetEdge *back = make_span_edge(
          cu, loop_of[f_back], face_of[f_back], face->nu_index, verts[k + 1], verts[k], pcurve);
      if (!imprint_curve(
              cu, nu, seg, fwd, back, table, cuts[j].segment_uses, keep[k], keep[k + 1]))
      {
        return false;
      }
      make_share(cu, ob, fwd, back);
    }
  }
  sheet_order_loops(cu);
  return true;
}

static int imprint_points(Object *ob,
                          int face_id,
                          const Vector<float> &pts,
                          bool closed,
                          const Span<int> breaks,
                          const Span<int> point_vertex_ids = {},
                          SheetIntersectionTable *table = nullptr,
                          const Span<SheetIntersectionUse> segment_uses = {},
                          const bool source_breaks = false)
{
  const int count = int(pts.size() / 3);
  bool is_closed = closed && count >= 3;
  if (!is_closed && count >= 3 && segment_uses.is_empty()) {
    /* Ends close together only make a ring when they are close for the length of the
     * cut: a short arc across a corner has its ends close too. */
    const float *a = pts.data();
    const float *b = &pts[pts.size() - 3];
    float length = 0.0f;
    for (int i = 0; i + 1 < count; i++) {
      length += len_v3v3(&pts[int64_t(i) * 3], &pts[int64_t(i + 1) * 3]);
    }
    const float gap = len_v3v3(a, b);
    is_closed = gap <= std::max(sheet_tol_of(id_cast<Curve *>(ob->data)) * 4.0f, 1.0e-4f) &&
                gap <= 0.1f * length;
  }
  if (is_closed) {
    Vector<float> ring = pts;
    Vector<int> ring_breaks(breaks);
    /* Source joints are explicit: a short final span is not a duplicate closure sample. */
    const float gap = len_v3v3(pts.data(), &pts[pts.size() - 3]);
    const bool repeated_end = count > 3 && (source_breaks ? gap == 0.0f : gap <= 1.0e-5f);
    if (repeated_end) {
      ring.resize(ring.size() - 3);
      for (int &b : ring_breaks) {
        b = (b == count - 1) ? 0 : b;
      }
    }
    Vector<int> ring_vertex_ids;
    if (point_vertex_ids.size() == count) {
      ring_vertex_ids = point_vertex_ids;
      if (repeated_end) {
        ring_vertex_ids.resize(count - 1);
      }
    }
    return imprint_closed(
        ob, face_id, ring, ring_breaks, ring_vertex_ids, table, segment_uses, source_breaks);
  }
  return imprint_open(ob, face_id, pts, breaks, point_vertex_ids, table, segment_uses) ? face_id :
                                                                                         0;
}

int ed_sheet_imprint_loops_pressed(Object *ob,
                                   int face_id,
                                   const float *const *loops,
                                   const int *counts,
                                   int loop_num,
                                   const char **r_err,
                                   Vector<int> *r_inner_faces,
                                   const Vector<int> *loop_breaks,
                                   const int step_id)
{
  if (r_inner_faces != nullptr) {
    r_inner_faces->clear();
  }
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || loop_num < 1) {
    if (r_err != nullptr) {
      *r_err = "Nothing to press into the face";
    }
    return 0;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (face == nullptr || nu == nullptr) {
    if (r_err != nullptr) {
      *r_err = "The face is not on the sheet";
    }
    return 0;
  }
  const float4x4 to_local = math::invert(ob->object_to_world());
  const float stol = sheet_sample_tol(cu);
  const float flat = std::max(sheet_tol_of(cu), stol);
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    if (r_err != nullptr) {
      *r_err = "Could not save the sheet before imprinting";
    }
    return 0;
  }
  auto fail = [&](const char *message) {
    sheet_restore(ob, snapshot);
    BKE_id_free(nullptr, snapshot);
    if (r_inner_faces != nullptr) {
      r_inner_faces->clear();
    }
    if (r_err != nullptr) {
      *r_err = message;
    }
    return 0;
  };
  int pressed = 0;
  for (int l = 0; l < loop_num; l++) {
    const int count = counts[l];
    if (loops[l] == nullptr || count < 3) {
      return fail("A loop has too few points to imprint");
    }
    if (loop_breaks != nullptr) {
      for (const int start : loop_breaks[l]) {
        if (start < 0 || start >= count) {
          return fail("A source span is outside the imprint loop");
        }
      }
    }
    face = face_by_id(cu, face_id);
    nu = face != nullptr ? nurb_at(cu, face->nu_index) : nullptr;
    if (nu == nullptr) {
      return fail("The imprint host face is missing");
    }
    /* The loop on the face, and that it is on the face at all. */
    Vector<float3> local;
    float2 seed(0.5f, 0.5f);
    bool on_face = true;
    for (int i = 0; i < count; i++) {
      const float3 p = math::transform_point(to_local, float3(&loops[l][int64_t(i) * 3]));
      if (project_point(nu, p, &seed, stol, seed) > flat) {
        on_face = false;
        break;
      }
      local.append(p);
    }
    if (!on_face || local.size() < 3) {
      return fail("The loop is not on the face");
    }
    Vector<float> pts;
    for (const float3 &p : local) {
      pts.append(p.x);
      pts.append(p.y);
      pts.append(p.z);
    }
    /* #imprint_points closes the ring and also accepts a repeated first point. */
    const Span<int> breaks = loop_breaks != nullptr ? loop_breaks[l].as_span() : Span<int>();
    /* With a step, what the cut makes is named after it and the loop, as a replay makes it. */
    std::optional<SheetDeltaOp> source;
    if (step_id != 0) {
      source.emplace(cu, step_id, CU_SHEET_SRC_SKETCH, l + 1);
    }
    const int inner = imprint_points(
        ob, face_id, pts, true, breaks, {}, nullptr, {}, loop_breaks != nullptr);
    source.reset();
    if (inner != 0) {
      pressed++;
      if (r_inner_faces != nullptr) {
        /* The region the cut left inside the loop: the face the loop became. */
        r_inner_faces->append(inner);
      }
    }
    else {
      return fail("The loop could not be cut into the face");
    }
  }
  BKE_id_free(nullptr, snapshot);
  /* A step's press is a commit of its own: the stage writes the tags the cuts were named with,
   * before another operation starts the next one. */
  if (step_id != 0) {
    sheet_validate(ob, "imprint.commit");
  }
  return pressed;
}

int imprint_on_nu(Object *ob,
                         int nu_index,
                         const Vector<float> &pts,
                         bool closed,
                         const Span<int> breaks,
                         const Span<int> point_vertex_ids,
                         SheetIntersectionTable *table,
                         const Span<SheetIntersectionUse> segment_uses)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const int count = int(pts.size() / 3);
  if (count < 2) {
    return 0;
  }
  const float *p0 = pts.data();
  float mid[3];
  zero_v3(mid);
  for (int i = 0; i < count; i++) {
    add_v3_v3(mid, &pts[int64_t(i) * 3]);
  }
  mul_v3_fl(mid, 1.0f / float(count));
  /* A closed cut goes into the face it lies in. Concentric rings have the same centroid, so
   * the faces that contain most of a few samples of the cut come first. */
  Vector<float2> cut_uv;
  Nurb *carrier = nurb_at(cu, nu_index);
  if (closed && carrier != nullptr) {
    const float stol = sheet_sample_tol(cu);
    for (int k = 0; k < 8; k++) {
      float2 uv;
      project_point(carrier, &pts[int64_t(k * count / 8) * 3], nullptr, stol, uv);
      cut_uv.append(uv);
    }
  }
  int best = 0;
  int best_in = -1;
  float best_d = 1.0e20f;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index != nu_index) {
      continue;
    }
    float d = 1.0e20f;
    int in = 0;
    if (closed) {
      float c[3];
      face_centroid(cu, face.face_id, c);
      d = len_v3v3(c, mid);
      NurbRegion region;
      region_add_face(cu, region, face.face_id);
      for (const float2 &uv : cut_uv) {
        in += region_contains(region, uv) ? 1 : 0;
      }
      if (in < best_in || (in == best_in && d >= best_d)) {
        continue;
      }
      best_in = in;
      best_d = d;
      best = face.face_id;
      continue;
    }
    else {
      const float *p1 = &pts[pts.size() - 3];
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id != face.face_id) {
          continue;
        }
        float t = 0.0f;
        d = std::min(d, seg_param(edge.a, edge.b, p0, &t));
        d = std::min(d, seg_param(edge.a, edge.b, p1, &t));
      }
    }
    if (d < best_d) {
      best_d = d;
      best = face.face_id;
    }
  }
  if (best == 0) {
    return 0;
  }
  return imprint_points(ob, best, pts, closed, breaks, point_vertex_ids, table, segment_uses);
}

/** Weld pieces of one intersection so a curve that crosses several faces becomes one imprint. */
static int imprint_cuts(Object *ob,
                        Vector<SheetCut> &cuts,
                        SheetIntersectionTable *table = nullptr)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  /* Pieces from neighboring faces of the other body meet where the tracer reached
   * the shared border of those faces, within a few tracing steps of tolerance. A
   * fixed weld of 0.2 joined the pieces of a sliver 0.03 long to the wrong
   * neighbors. */
  const float weld = std::max(sheet_tol_of(cu) * 2.0f, 1.0e-3f);
  Vector<int> nus;
  for (const SheetCut &cut : cuts) {
    if (!nu_listed(nus, cut.nu_index)) {
      nus.append(cut.nu_index);
    }
  }
  /* A welded cut remembers where its pieces join: each piece is the intersection
   * with one face of the other body, so each becomes its own edge. */
  struct Piece {
    Vector<float> pts;
    Vector<int> breaks;
    Vector<int> branch_ids;
    Vector<int> point_vertex_ids;
    Vector<SheetIntersectionUse> segment_uses;
    /** The surfaces of the other body this piece is the intersection with. */
    Vector<int> others;
    /** The exact curves of the other body's edges this piece was copied from. */
    Vector<SheetCutSource> sources;
  };
  auto count_of = [](const Piece &p) { return int(p.pts.size() / 3); };
  auto reverse_piece = [&](Piece &p) {
    const int n = count_of(p);
    reverse_pts(p.pts);
    std::reverse(p.point_vertex_ids.begin(), p.point_vertex_ids.end());
    for (int &b : p.breaks) {
      b = n - 1 - b;
    }
    for (SheetIntersectionUse &use : p.segment_uses) {
      const int old_first = use.first;
      use.first = n - 1 - use.last;
      use.last = n - 1 - old_first;
      use.reversed = !use.reversed;
    }
  };
  /* Append `b` to `a` after the corner weld: the joint is the last point of `a`. */
  auto join = [&](Piece &a, Piece &b) {
    if (a.point_vertex_ids.is_empty() || b.point_vertex_ids.is_empty() ||
        (a.point_vertex_ids.last() != 0 && b.point_vertex_ids.first() != 0 &&
         a.point_vertex_ids.last() != b.point_vertex_ids.first()))
    {
      return false;
    }
    const int shared_vertex = a.point_vertex_ids.last() != 0 ? a.point_vertex_ids.last() :
                                                               b.point_vertex_ids.first();
    if (a.segment_uses.is_empty() && b.segment_uses.is_empty()) {
      weld_corner(a.pts, b.pts, weld);
    }
    else if (a.segment_uses.is_empty() || b.segment_uses.is_empty()) {
      return false;
    }
    if (shared_vertex != 0) {
      a.point_vertex_ids.last() = shared_vertex;
      if (const CurveSheetVertex *vertex = vert_by_id(cu, shared_vertex)) {
        copy_v3_v3(&a.pts[a.pts.size() - 3], vertex->co);
      }
    }
    for (const int branch_id : b.branch_ids) {
      if (!a.branch_ids.contains(branch_id)) {
        a.branch_ids.append(branch_id);
      }
    }
    for (const int other : b.others) {
      if (!a.others.contains(other)) {
        a.others.append(other);
      }
    }
    a.sources.extend(b.sources);
    const int base = count_of(a) - 1;
    for (SheetIntersectionUse use : b.segment_uses) {
      use.first += base;
      use.last += base;
      a.segment_uses.append(use);
    }
    a.breaks.append(base);
    for (const int k : b.breaks) {
      if (k > 0) {
        a.breaks.append(base + k);
      }
    }
    append_pts(a.pts, b.pts);
    for (int i = 1; i < b.point_vertex_ids.size(); i++) {
      a.point_vertex_ids.append(b.point_vertex_ids[i]);
    }
    return true;
  };
  int imprinted = 0;
  for (const int nu : nus) {
    Vector<Piece> open;
    Vector<int> closed_cuts;
    for (int cut_index = 0; cut_index < cuts.size(); cut_index++) {
      SheetCut &cut = cuts[cut_index];
      if (cut.nu_index != nu || cut.pts.size() < 6) {
        continue;
      }
      if (cut.closed) {
        closed_cuts.append(cut_index);
      }
      else {
        Piece piece;
        piece.pts = std::move(cut.pts);
        piece.point_vertex_ids = std::move(cut.point_vertex_ids);
        piece.breaks = cut.breaks;
        piece.segment_uses = cut.segment_uses;
        if (piece.point_vertex_ids.is_empty()) {
          piece.point_vertex_ids.resize(int(piece.pts.size() / 3), 0);
        }
        if (piece.point_vertex_ids.size() != piece.pts.size() / 3) {
          return -1;
        }
        if (cut.branch_id != 0) {
          piece.branch_ids.append(cut.branch_id);
        }
        if (cut.other_nu_index >= 0) {
          piece.others.append(cut.other_nu_index);
        }
        if (cut.source.kind != 0) {
          piece.sources.append(cut.source);
        }
        open.append(std::move(piece));
      }
    }
    const bool periodic_pair = closed_cuts.size() == 2 &&
                               imprint_periodic_pair(
                                   ob, nu, cuts[closed_cuts[0]].pts, cuts[closed_cuts[1]].pts);
    if (periodic_pair) {
      imprinted += 2;
    }
    else {
      for (const int cut_index : closed_cuts) {
        const SheetCut &cut = cuts[cut_index];
        if (imprint_on_nu(ob,
                          nu,
                          cut.pts,
                          true,
                          cut.breaks,
                          cut.point_vertex_ids,
                          table,
                          cut.segment_uses) != 0)
        {
          imprinted++;
        }
        else if (!cut.segment_uses.is_empty()) {
          return -1;
        }
      }
    }
    bool grew = true;
    while (grew) {
      grew = false;
      for (int i = 0; i < open.size() && !grew; i++) {
        for (int j = i + 1; j < open.size(); j++) {
          const bool ee = cut_end_dist(open[i].pts, true, open[j].pts, true) <= weld;
          const bool es = cut_end_dist(open[i].pts, true, open[j].pts, false) <= weld;
          const bool ss = cut_end_dist(open[i].pts, false, open[j].pts, false) <= weld;
          const bool se = cut_end_dist(open[i].pts, false, open[j].pts, true) <= weld;
          if (!(ee || es || se || ss)) {
            continue;
          }
          const int joint_a = (ss || se) ? open[i].point_vertex_ids.first() :
                                           open[i].point_vertex_ids.last();
          const int joint_b = (ee || se) ? open[j].point_vertex_ids.last() :
                                           open[j].point_vertex_ids.first();
          if (joint_a != 0 && joint_b != 0 && joint_a != joint_b) {
            continue;
          }
          if (es) {
            if (!join(open[i], open[j])) {
              continue;
            }
          }
          else if (ee) {
            reverse_piece(open[j]);
            if (!join(open[i], open[j])) {
              reverse_piece(open[j]);
              continue;
            }
          }
          else if (ss) {
            reverse_piece(open[i]);
            if (!join(open[i], open[j])) {
              reverse_piece(open[i]);
              continue;
            }
          }
          else {
            if (!join(open[j], open[i])) {
              continue;
            }
            open[i] = std::move(open[j]);
          }
          open.remove(j);
          grew = true;
          break;
        }
      }
    }
    /* A traced ring can stop a few samples short of its own start. Close that gap when
     * it is small next to the ring and both ends are the same corner. A short sliver
     * is left open: welding one of those to the wrong neighbor was the old failure. */
    const float close_gap = std::max(sheet_sample_tol(cu) * 8.0f, sheet_tol_of(cu) * 8.0f);
    for (Piece &piece : open) {
      const int n = count_of(piece);
      if (n < 4 || piece.segment_uses.is_empty()) {
        continue;
      }
      const float gap = cut_end_dist(piece.pts, false, piece.pts, true);
      float length = 0.0f;
      for (int k = 1; k < n; k++) {
        length += len_v3v3(&piece.pts[size_t(k - 1) * 3], &piece.pts[size_t(k) * 3]);
      }
      if (length < 1.0f || gap > close_gap || gap > length * 0.05f) {
        if (sheet_debug_enabled() && gap < 1.0f && n >= 8) {
          fprintf(stderr,
                  "IMPRINT_CLOSE_SKIP n=%d ids=%d gap=%.4g len=%.4g close=%.4g\n",
                  n,
                  int(piece.point_vertex_ids.size()),
                  gap,
                  length,
                  close_gap);
        }
        continue;
      }
      if (piece.point_vertex_ids.size() != n) {
        const int keep_start = piece.point_vertex_ids.is_empty() ? 0 :
                                                                  piece.point_vertex_ids.first();
        const int keep_end = piece.point_vertex_ids.is_empty() ? keep_start :
                                                                 piece.point_vertex_ids.last();
        piece.point_vertex_ids.resize(n, 0);
        piece.point_vertex_ids.first() = keep_start;
        piece.point_vertex_ids.last() = keep_end;
      }
      const int start_id = piece.point_vertex_ids.first();
      const int end_id = piece.point_vertex_ids.last();
      if (start_id != 0 && end_id != 0 && start_id != end_id) {
        const CurveSheetVertex *start_vertex = vert_by_id(cu, start_id);
        const CurveSheetVertex *end_vertex = vert_by_id(cu, end_id);
        if (start_vertex != nullptr && end_vertex != nullptr &&
            math::distance(float3(start_vertex->co), float3(end_vertex->co)) <= sheet_tol_of(cu))
        {
          vert_merge(cu, end_id, start_id);
        }
      }
      /* The short end keeps the corner already on the boundary. The other id, if it
       * sits off that corner, stays where it is and is not welded into it. */
      const int keep = start_id != 0 ? start_id : end_id;
      if (keep == 0) {
        copy_v3_v3(&piece.pts[piece.pts.size() - 3], piece.pts.data());
      }
      else if (const CurveSheetVertex *vertex = vert_by_id(cu, keep)) {
        piece.point_vertex_ids.first() = keep;
        piece.point_vertex_ids.last() = keep;
        copy_v3_v3(piece.pts.data(), vertex->co);
        copy_v3_v3(&piece.pts[piece.pts.size() - 3], vertex->co);
      }
    }
    /* Arrange every affected non-periodic face together. Plain faces also need this when
     * several open SSI branches cross inside their boundary. */
    {
      const float tol = std::max(sheet_tol_of(cu) * 8.0f, 1.0e-3f);
      Vector<int> affected;
      for (const CurveSheetFace &face : cu->sheet_faces) {
        if (face.nu_index == nu) {
          affected.append(face.face_id);
        }
      }
      for (const int face_id : affected) {
        Vector<LoopCut> into;
        Vector<int> taken;
        /* A cut that lies on the face boundary is that edge's coincidence interval.
         * Split the existing edge at its ends and do not feed a second polyline to the
         * arrangement. */
        auto boundary_gap = [&](const Vector<float> &pts) {
          float gap = 0.0f;
          const int n = int(pts.size() / 3);
          for (int k = 0; k < n; k++) {
            const float3 p(&pts[size_t(k) * 3]);
            float best = 1.0e30f;
            for (const CurveSheetEdge &edge : cu->sheet_edges) {
              if (edge.face_id != face_id) {
                continue;
              }
              best = std::min(best, coedge_distance(cu, &edge, p));
            }
            gap = std::max(gap, best);
          }
          return gap;
        };
        /* Near the boundary is not enough. A feature keeps its tool a clearance away from
         * a face it would touch, and offsetting a face into a wall leaves a strip that thin:
         * either way the real cut runs that clearance from an edge, which is about this
         * band. The samples cannot tell: those of an arc are off it by their sag, which is
         * about this band too. What can tell is the curve the cut came from. */
        auto lies_on_boundary = [&](const Piece &piece) {
          const Vector<float> &pts = piece.pts;
          const int n = int(pts.size() / 3);
          if (n < 2 || boundary_gap(pts) > tol) {
            return false;
          }
          /* Copied from the other body's edges on a shared plane: this boundary where such
           * an edge and the boundary edge are one exact line or circle. Without exact kinds
           * the samples have to coincide. */
          if (piece.others.is_empty()) {
            const float on = sheet_tol_of(cu);
            if (piece.sources.is_empty()) {
              return boundary_gap(pts) <= on;
            }
            for (int k = 0; k < n; k++) {
              const float3 p(&pts[size_t(k) * 3]);
              bool same = false;
              for (const CurveSheetEdge &edge : cu->sheet_edges) {
                if (edge.face_id != face_id || coedge_distance(cu, &edge, p) > tol) {
                  continue;
                }
                const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
                for (const SheetCutSource &source : piece.sources) {
                  same |= curve != nullptr && cut_source_is_curve(source, *curve, on);
                }
                if (same) {
                  break;
                }
              }
              if (!same) {
                return false;
              }
            }
            return true;
          }
          /* Traced: an edge retraced lies on the surface the cut was traced against. */
          const float on = sheet_tol_of(cu);
          const float stol = sheet_sample_tol(cu);
          Vector<float3> edge_pts;
          int along = 0;
          for (const CurveSheetEdge &edge : cu->sheet_edges) {
            if (edge.face_id != face_id || !coedge_points(cu, &edge, edge_pts)) {
              continue;
            }
            for (const float3 &q : edge_pts) {
              /* Only the part of the edge the cut runs along. */
              float near = 1.0e30f;
              for (int k = 0; k + 1 < n; k++) {
                float t = 0.0f;
                near = std::min(near, seg_param(&pts[size_t(k) * 3], &pts[size_t(k + 1) * 3], q, &t));
              }
              if (near > tol) {
                continue;
              }
              along++;
              bool on_other = false;
              for (const int other : piece.others) {
                float2 uv;
                if (project_point(nurb_at(cu, other), q, nullptr, stol, uv) <= on) {
                  on_other = true;
                  break;
                }
              }
              if (!on_other) {
                return false;
              }
            }
          }
          if (along == 0) {
            return false;
          }
          /* The edge samples near the cut can be only the cut's own ends: a short cut across a
           * corner of the face (a moved plane cutting a corner off a tool's cap) has no other
           * sample within the band. Between its samples the cut has to run along the boundary
           * too: there the nearest point of the boundary lies on the surface it was traced
           * against. */
          for (int k = 0; k + 1 < n; k++) {
            const float3 mid = (float3(&pts[size_t(k) * 3]) + float3(&pts[size_t(k + 1) * 3])) *
                               0.5f;
            float best = 1.0e30f;
            float3 foot = mid;
            for (const CurveSheetEdge &edge : cu->sheet_edges) {
              const CurveSheetCurve *curve = (edge.face_id == face_id) ?
                                                 curve_by_id(cu, edge.curve_id) :
                                                 nullptr;
              if (curve == nullptr || curve->co == nullptr || curve->co_num < 2) {
                continue;
              }
              int seg = 0;
              float fraction = 0.0f;
              const float d = curve_closest(curve, mid, seg, fraction);
              if (d < best) {
                best = d;
                foot = curve_sample_point(curve, seg, fraction);
              }
            }
            bool on_other = false;
            for (const int other : piece.others) {
              float2 uv;
              on_other |= project_point(nurb_at(cu, other), foot, nullptr, stol, uv) <= on;
            }
            if (!on_other) {
              return false;
            }
          }
          return true;
        };
        int consumed = 0;
        float into_gap = 0.0f;
        for (int i = 0; i < open.size(); i++) {
          /* Tracked intersection intervals must still be imprinted: the segment
           * table names their result coedges. An untracked cut on the boundary
           * is the edge itself, so it is not drawn again and it is not split at
           * every sample of the retrace. */
          if (open[i].segment_uses.is_empty() && lies_on_boundary(open[i])) {
            taken.append(i);
            consumed++;
            continue;
          }
          const float3 a(&open[i].pts[0]);
          const float3 b(&open[i].pts[open[i].pts.size() - 3]);
          if (math::distance(a, b) > tol && face_edge_near(cu, face_id, a, tol) != nullptr &&
              face_edge_near(cu, face_id, b, tol) != nullptr)
          {
            into_gap = std::max(into_gap, boundary_gap(open[i].pts));
            LoopCut cut;
            cut.pts = open[i].pts;
            cut.breaks = open[i].breaks;
            cut.point_vertex_ids = open[i].point_vertex_ids;
            cut.branch_ids = open[i].branch_ids;
            cut.segment_uses = open[i].segment_uses;
            into.append(std::move(cut));
            taken.append(i);
          }
        }
        if (std::getenv("COINCIDE_DEBUG") != nullptr && (consumed != 0 || !into.is_empty())) {
          fprintf(stderr,
                  "IMPRINT face=%d consumed=%d into=%d into_gap=%.4g tol=%.4g\n",
                  face_id,
                  consumed,
                  int(into.size()),
                  into_gap,
                  tol);
        }
        for (int i = int(taken.size()) - 1; i >= 0; i--) {
          open.remove(taken[i]);
        }
        if (into.is_empty()) {
          continue;
        }
        bool arrangement_rejected = false;
        if (!imprint_loop_cuts(ob, face_id, into, &arrangement_rejected, table)) {
          if (arrangement_rejected || !into.first().segment_uses.is_empty()) {
            return -1;
          }
          continue;
        }
        imprinted++;
      }
    }
    for (Piece &piece : open) {
      Vector<float> &pts = piece.pts;
      const int count = int(pts.size() / 3);
      bool closed = false;
      if (count >= 4 && len_v3v3(pts.data(), &pts[pts.size() - 3]) <= weld &&
          (piece.segment_uses.is_empty() ||
           piece.point_vertex_ids.first() == piece.point_vertex_ids.last()))
      {
        closed = true;
        /* The last piece joins the first where the ring starts: weld that corner too
         * and drop the duplicate end. */
        if (!piece.breaks.is_empty() && piece.segment_uses.is_empty()) {
          Vector<float> head(pts.as_span().take_front(6));
          weld_corner(pts, head, weld);
          copy_v3_v3(&pts[0], &pts[pts.size() - 3]);
          piece.breaks.append(0);
        }
        pts.resize(pts.size() - 3);
        if (piece.point_vertex_ids.size() == count) {
          piece.point_vertex_ids.resize(count - 1);
        }
        for (int &b : piece.breaks) {
          b = (b >= count - 1) ? 0 : b;
        }
        for (SheetIntersectionUse &use : piece.segment_uses) {
          if (use.last == count - 1) {
            use.last = 0;
          }
        }
      }
      const int got = imprint_on_nu(
          ob, nu, pts, closed, piece.breaks, piece.point_vertex_ids, table, piece.segment_uses);
      if (got != 0) {
        imprinted++;
      }
      else if (!piece.segment_uses.is_empty()) {
        if (sheet_debug_enabled()) {
          const float3 a(piece.pts.data());
          const float3 b(&piece.pts[piece.pts.size() - 3]);
          fprintf(stderr,
                  "IMPRINT_LEFTOVER nu=%d n=%d uses=%d start=(%.3f,%.3f,%.3f) "
                  "end=(%.3f,%.3f,%.3f)\n",
                  nu,
                  int(piece.pts.size() / 3),
                  int(piece.segment_uses.size()),
                  a.x,
                  a.y,
                  a.z,
                  b.x,
                  b.y,
                  b.z);
        }
        return -1;
      }
    }
  }
  return imprinted;
}
