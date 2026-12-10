/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Pairing the coedges of two sheets into one body.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

/**
 * Pair the coedges of the sheet. A pair that still lies on one curve within the sheet
 * tolerance stays a pair. Laminar coedges pair when their curves trace the same 3D
 * boundary, and then share one curve. Ends with the loops walked in order.
 *
 * `bound` names the coedges a segment table already bound to a shared intersection
 * interval. They are never split, joined or re-paired here: the table fixed their
 * partner, endpoints, curve and both UV trajectories before the sew, and a sew that
 * rewrote any of them would leave the table describing a different edge.
 */
int sheet_sew(Object *ob, const Span<int> bound)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  auto is_bound = [&bound](const int edge_id) {
    return edge_id != 0 && bound.contains(edge_id);
  };
  sheet_curves_ensure(cu, stol);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (is_bound(edge.edge_id)) {
      continue;
    }
    if (edge.partner_edge_id == 0) {
      continue;
    }
    CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    bool keep = partner != nullptr && partner != &edge &&
                partner->partner_edge_id == edge.edge_id && edge.curve_id != 0 &&
                edge.curve_id == partner->curve_id &&
                (edge.face_id != partner->face_id || sheet_same_face_seam(cu, &edge, partner));
    if (keep) {
      keep = curve_measure(cu, curve_by_id(cu, edge.curve_id)) <= tol;
      if (!keep && std::getenv("FILLET_WHY") != nullptr && edge.edge_id < partner->edge_id) {
        CurveSheetCurve *c = curve_by_id(cu, edge.curve_id);
        fprintf(stderr,
                "FILLET_WHY sew-unpair e=%d/%d faces=%d/%d curve=%d gap=%.9g tol=%.9g n=%d\n",
                edge.edge_id,
                partner->edge_id,
                edge.face_id,
                partner->face_id,
                edge.curve_id,
                double(c ? c->tolerance : -1.0f),
                double(tol),
                c ? c->co_num : 0);
        for (int slot = 0; c != nullptr && slot < 2; slot++) {
          const float *uv = curve_slot_uv(c, slot);
          CurveSheetEdge *se = edge_by_id(cu, curve_slot_coedge(c, slot));
          Nurb *snu = (se != nullptr) ? nurb_at(cu, se->nu_index) : nullptr;
          if (uv == nullptr || snu == nullptr) {
            continue;
          }
          for (int i = 0; i < c->co_num; i++) {
            float p[3];
            sheet_face_point(snu, uv[i * 2], uv[i * 2 + 1], p);
            const float d = len_v3v3(p, &c->co[size_t(i) * 3]);
            if (d > 0.25f * tol) {
              fprintf(stderr,
                      "  slot=%d face=%d i=%d d=%.6g co=(%.4f,%.4f,%.4f) uv=(%.4f,%.4f) "
                      "on_face=(%.4f,%.4f,%.4f)\n",
                      slot,
                      se->face_id,
                      i,
                      double(d),
                      double(c->co[i * 3]),
                      double(c->co[i * 3 + 1]),
                      double(c->co[i * 3 + 2]),
                      double(uv[i * 2]),
                      double(uv[i * 2 + 1]),
                      double(p[0]),
                      double(p[1]),
                      double(p[2]));
            }
          }
        }
      }
    }
    if (!keep) {
      sheet_unpair(cu, &edge, partner, stol);
    }
  }
  clear_sheet_shares(cu);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    CurveSheetEdge *partner = (edge.partner_edge_id != 0) ? edge_by_id(cu, edge.partner_edge_id) :
                                                            nullptr;
    if (partner != nullptr && edge.edge_id < partner->edge_id) {
      make_share(cu, ob, &edge, partner);
    }
  }
  /* Imprints made on two different supports can describe the same intersection interval
   * with different endpoints. Split the longer laminar coedge at the shorter coedge's
   * vertices before matching; comparing only whole curves leaves a T-junction unsewn. A
   * vertex is propagated only when the entire candidate curve follows the target curve,
   * with consistent parameter direction and tangent, not from endpoint proximity alone. */
  auto split_contained_span = [&](CurveSheetEdge *outer_edge,
                                  CurveSheetEdge *inner_edge) -> bool {
    const bool debug = std::getenv("SSI_SEW_SPLIT_DEBUG") != nullptr;
    if (outer_edge == nullptr || inner_edge == nullptr || outer_edge->face_id == inner_edge->face_id ||
        (outer_edge->flag & CU_SHEET_EDGE_LAMINAR) == 0 ||
        (inner_edge->flag & CU_SHEET_EDGE_LAMINAR) == 0)
    {
      return false;
    }
    CurveSheetCurve *outer = curve_by_id(cu, outer_edge->curve_id);
    CurveSheetCurve *inner = curve_by_id(cu, inner_edge->curve_id);
    if (outer == nullptr || inner == nullptr || outer == inner || outer->co_num < 2 ||
        inner->co_num < 2 || (outer->flag & CU_SHEET_CURVE_CLOSED) != 0 ||
        (inner->flag & CU_SHEET_CURVE_CLOSED) != 0)
    {
      return false;
    }
    const float outer_length = curve_length(outer);
    const float inner_length = curve_length(inner);
    const float min_span = 1.25f * tol;
    if (inner_length < min_span || inner_length > outer_length + 4.0f * tol) {
      if (debug) {
        fprintf(stderr,
                "SEW_SPAN_REJECT edge=%d candidate=%d reason=length outer=%.9g inner=%.9g "
                "tol=%.9g\n",
                outer_edge->edge_id,
                inner_edge->edge_id,
                outer_length,
                inner_length,
                tol);
      }
      return false;
    }
    float parameter_direction = 0.0f;
    float previous_parameter = 0.0f;
    bool have_parameter = false;
    int sample_index = 0;
    auto sample_on_outer = [&](const float3 &point, const float3 *tangent) {
      int segment = 0;
      float fraction = 0.0f;
      const float distance = curve_closest(outer, point, segment, fraction);
      if (distance > tol) {
        if (debug) {
          fprintf(stderr,
                  "SEW_SPAN_REJECT edge=%d candidate=%d reason=distance sample=%d "
                  "distance=%.9g tol=%.9g\n",
                  outer_edge->edge_id,
                  inner_edge->edge_id,
                  sample_index,
                  distance,
                  tol);
        }
        return false;
      }
      const float parameter = float(segment) + fraction;
      if (have_parameter) {
        const float delta = parameter - previous_parameter;
        if (fabsf(delta) > 1.0e-3f) {
          if (parameter_direction == 0.0f) {
            parameter_direction = delta > 0.0f ? 1.0f : -1.0f;
          }
          else if (delta * parameter_direction < -0.05f) {
            if (debug) {
              fprintf(stderr,
                      "SEW_SPAN_REJECT edge=%d candidate=%d reason=parameter sample=%d "
                      "delta=%.9g direction=%.0f\n",
                      outer_edge->edge_id,
                      inner_edge->edge_id,
                      sample_index,
                      delta,
                      parameter_direction);
            }
            return false;
          }
        }
      }
      previous_parameter = parameter;
      have_parameter = true;
      if (tangent != nullptr) {
        const float3 outer_tangent = curve_co(outer, segment + 1) - curve_co(outer, segment);
        if (math::length_squared(*tangent) > 1.0e-16f &&
            math::length_squared(outer_tangent) > 1.0e-16f &&
            fabsf(math::dot(math::normalize(*tangent), math::normalize(outer_tangent))) < 0.98f)
        {
          if (debug) {
            fprintf(stderr,
                    "SEW_SPAN_REJECT edge=%d candidate=%d reason=tangent sample=%d "
                    "dot=%.9g\n",
                    outer_edge->edge_id,
                    inner_edge->edge_id,
                    sample_index,
                    fabsf(math::dot(math::normalize(*tangent), math::normalize(outer_tangent))));
          }
          return false;
        }
      }
      sample_index++;
      return true;
    };
    for (int i = 0; i + 1 < inner->co_num; i++) {
      const float3 a = curve_co(inner, i);
      const float3 b = curve_co(inner, i + 1);
      const float3 tangent = b - a;
      if (!sample_on_outer(a, &tangent) ||
          !sample_on_outer((a + b) * 0.5f, &tangent) ||
          !sample_on_outer(b, &tangent))
      {
        return false;
      }
    }
    if (parameter_direction == 0.0f) {
      if (debug) {
        fprintf(stderr,
                "SEW_SPAN_REJECT edge=%d candidate=%d reason=direction\n",
                outer_edge->edge_id,
                inner_edge->edge_id);
      }
      return false;
    }
    struct SpanEnd {
      float parameter;
      int vertex;
      float3 co;
    };
    SpanEnd ends[2];
    const int inner_vertices[2] = {inner_edge->vert_a_id, inner_edge->vert_b_id};
    for (int i = 0; i < 2; i++) {
      const CurveSheetVertex *vertex = vert_by_id(cu, inner_vertices[i]);
      if (vertex == nullptr) {
        if (debug) {
          fprintf(stderr,
                  "SEW_SPAN_REJECT edge=%d candidate=%d reason=missing_vertex id=%d\n",
                  outer_edge->edge_id,
                  inner_edge->edge_id,
                  inner_vertices[i]);
        }
        return false;
      }
      int segment = 0;
      float fraction = 0.0f;
      const float distance = curve_closest(outer, float3(vertex->co), segment, fraction);
      if (distance > tol) {
        if (debug) {
          fprintf(stderr,
                  "SEW_SPAN_REJECT edge=%d candidate=%d reason=endpoint_distance vertex=%d "
                  "distance=%.9g tol=%.9g\n",
                  outer_edge->edge_id,
                  inner_edge->edge_id,
                  inner_vertices[i],
                  distance,
                  tol);
        }
        return false;
      }
      ends[i] = {float(segment) + fraction, inner_vertices[i], float3(vertex->co)};
    }
    if (fabsf(ends[0].parameter - ends[1].parameter) <= 1.0e-3f ||
        math::distance(ends[0].co, ends[1].co) < min_span)
    {
      if (debug) {
        fprintf(stderr,
                "SEW_SPAN_REJECT edge=%d candidate=%d reason=short_span t=(%.9g,%.9g) "
                "length=%.9g\n",
                outer_edge->edge_id,
                inner_edge->edge_id,
                ends[0].parameter,
                ends[1].parameter,
                math::distance(ends[0].co, ends[1].co));
      }
      return false;
    }
    Vector<SpanEnd> splits;
    for (const SpanEnd &end : ends) {
      const float3 first = curve_co(outer, 0);
      const float3 last = curve_co(outer, outer->co_num - 1);
      if (end.parameter > 1.0e-3f && end.parameter < float(outer->co_num - 1) - 1.0e-3f &&
          math::distance(end.co, first) > min_span &&
          math::distance(end.co, last) > min_span)
      {
        splits.append(end);
      }
    }
    if (splits.is_empty()) {
      if (debug) {
        fprintf(stderr,
                "SEW_SPAN_REJECT edge=%d candidate=%d reason=no_interior_split t=(%.9g,%.9g)\n",
                outer_edge->edge_id,
                inner_edge->edge_id,
                ends[0].parameter,
                ends[1].parameter);
      }
      return false;
    }
    std::sort(splits.begin(), splits.end(), [](const SpanEnd &a, const SpanEnd &b) {
      return a.parameter > b.parameter;
    });
    for (const SpanEnd &split : splits) {
      if (curve_split(cu, outer, split.co, tol, split.vertex) == 0) {
        if (debug) {
          fprintf(stderr,
                  "SEW_SPAN_REJECT edge=%d candidate=%d reason=split vertex=%d t=%.9g\n",
                  outer_edge->edge_id,
                  inner_edge->edge_id,
                  split.vertex,
                  split.parameter);
        }
        return false;
      }
    }
    if (debug) {
      fprintf(stderr,
              "SEW_SPAN_SPLIT edge=%d candidate=%d endpoints=(%d,%d) count=%d\n",
              outer_edge->edge_id,
              inner_edge->edge_id,
              ends[0].vertex,
              ends[1].vertex,
              int(splits.size()));
    }
    return true;
  };
  for (int pass = 0; pass < 256; pass++) {
    Vector<CurveSheetEdge *> laminar;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (is_bound(edge.edge_id)) {
        continue;
      }
      if ((edge.flag & CU_SHEET_EDGE_LAMINAR) != 0 && edge.partner_edge_id == 0) {
        laminar.append(&edge);
      }
    }
    bool split = false;
    for (int i = 0; i < laminar.size() && !split; i++) {
      CurveSheetEdge *a = laminar[i];
      CurveSheetCurve *ca = curve_by_id(cu, a->curve_id);
      if (ca == nullptr) {
        continue;
      }
      for (int j = i + 1; j < laminar.size(); j++) {
        CurveSheetEdge *b = laminar[j];
        if (a->face_id == b->face_id) {
          continue;
        }
        CurveSheetCurve *cb = curve_by_id(cu, b->curve_id);
        if (cb == nullptr || cb == ca || !curve_bounds_touch(ca, cb, tol) ||
            curve_shape_match(ca, cb, tol))
        {
          continue;
        }
        split = split_contained_span(a, b) || split_contained_span(b, a);
        if (split) {
          break;
        }
      }
    }
    if (!split) {
      break;
    }
  }
  Vector<CurveSheetEdge *> edges;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    edges.append(&edge);
  }
  auto edge_geom_match = [&](const CurveSheetEdge *a, const CurveSheetEdge *b, const float tol) {
    if (a->face_id == b->face_id) {
      return false;
    }
    const CurveSheetCurve *ca = curve_by_id(cu, a->curve_id);
    const CurveSheetCurve *cb = curve_by_id(cu, b->curve_id);
    if (ca == nullptr || cb == nullptr || ca == cb || !curve_bounds_touch(ca, cb, tol)) {
      return false;
    }
    /* Two closed rims on one circle can disagree about the seam vertex and the
     * closed flag after a copy. The samples still have to lie on each other. */
    if (a->vert_a_id != 0 && a->vert_a_id == a->vert_b_id && b->vert_a_id != 0 &&
        b->vert_a_id == b->vert_b_id &&
        curve_shape_gap(ca, cb) <= std::max(tol * 8.0f, 1.0e-3f))
    {
      return true;
    }
    return curve_shape_match(ca, cb, tol);
  };
  int joined = 0;
  auto pair_pass = [&](bool fillet_only) {
    for (int i = 0; i < edges.size(); i++) {
      CurveSheetEdge *a = edges[i];
      if (is_bound(a->edge_id)) {
        continue;
      }
      if ((a->flag & CU_SHEET_EDGE_LAMINAR) == 0) {
        continue;
      }
      const bool a_fillet = face_is_fillet(cu, a->face_id);
      if (fillet_only && !a_fillet) {
        continue;
      }
      CurveSheetEdge *best = nullptr;
      float best_gap = 1.0e30f;
      for (int j = 0; j < edges.size(); j++) {
        if (i == j) {
          continue;
        }
        CurveSheetEdge *b = edges[j];
        if (is_bound(b->edge_id)) {
          continue;
        }
        if ((b->flag & CU_SHEET_EDGE_LAMINAR) == 0) {
          continue;
        }
        const bool b_fillet = face_is_fillet(cu, b->face_id);
        if (fillet_only && b_fillet == a_fillet) {
          continue;
        }
        if (!fillet_only && (a_fillet || b_fillet)) {
          continue;
        }
        if (edge_geom_match(a, b, tol)) {
          /* The closest one, not the first: a boss lower than the tolerance has the boundary of
           * the region on top of it and the ring around it both within reach of a wall rail,
           * and pairing the rail with the one across the face would join two sides of one
           * wall, leaving the wall open. */
          const float gap = curve_shape_gap(curve_by_id(cu, a->curve_id),
                                            curve_by_id(cu, b->curve_id));
          if (gap < best_gap) {
            best_gap = gap;
            best = b;
          }
        }
      }
      if (best != nullptr) {
        sheet_join(cu, ob, a, best, stol);
        joined++;
      }
    }
  };
  pair_pass(true);
  pair_pass(false);
  sheet_curves_sync(cu);
  sheet_order_loops(cu);
  /* After the loops are ordered: turning a loop flips both of its coedges, which would
   * undo a closed pair that was just set to run against itself. */
  sheet_closed_seams(cu);
  sheet_curves_sync(cu);
  return joined;
}
