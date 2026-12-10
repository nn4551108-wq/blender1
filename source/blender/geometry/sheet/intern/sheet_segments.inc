/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Operation-local intersection segments. A segment owns its 3D curve and both
 * support parameterizations; face builders only record directed uses of it.
 * Region removal selects the surviving uses before their two coedges are bound.
 */

/**
 * A face path must name its source interval; geometry proximity is not a key.
 *
 * Exact match only: the arrangement passes the use's own ends, and a span that is not one
 * of them has no UV trajectory of its own yet.
 */
static const SheetIntersectionUse *sheet_intersection_use_at(const Span<SheetIntersectionUse> uses,
                                                             const int first,
                                                             const int last)
{
  for (const SheetIntersectionUse &use : uses) {
    if (use.first == first && use.last == last) {
      return &use;
    }
  }
  if (first == last && uses.size() == 1 && uses[0].first == first) {
    return &uses[0]; /* One complete ring returns to its named seam. */
  }
  return nullptr;
}

static bool sheet_intersection_use_uv(const SheetIntersectionTable *table,
                                      const Span<SheetIntersectionUse> uses,
                                      const int count,
                                      const int first,
                                      const int last,
                                      const int nu_index,
                                      Vector<float> &r_uv)
{
  const SheetIntersectionUse *use = sheet_intersection_use_at(uses, first, last);
  if (table == nullptr || use == nullptr || use->segment < 0 ||
      use->segment >= table->segments.size())
  {
    return false;
  }
  const SheetIntersectionSegment &segment = table->segments[use->segment];
  const int support = nu_index == segment.nu[0] ? 0 : nu_index == segment.nu[1] ? 1 : -1;
  if (support < 0) {
    return false;
  }
  const int samples = int(segment.co.size());
  if (samples < 2 || count < 2) {
    return false;
  }
  /* Both the span and the use are intervals of the path's samples, and either can run
   * across the seam of a closed path, where the end is stored as 0. The wrapped lengths
   * are what the UV trajectory has to cover. */
  const int use_span = (use->last >= use->first) ? use->last - use->first :
                                                   use->last + count - use->first;
  const int span = last == first ? count : (last > first) ? last - first : last + count - first;
  if (use_span <= 0 || span < 0) {
    return false;
  }
  /* The segment has its own sample density; a cut of one relation can have been sampled
   * at another. Positions map by fraction, so the same density in both — the common case
   * — maps exactly. */
  r_uv.clear();
  for (int i = 0; i <= span; i++) {
    const int sample_index = (first + i) % count;
    const int offset = segment.vertex[0] == segment.vertex[1] ?
                           (first - use->first + count) % count + i :
                           (sample_index - use->first + count) % count;
    const float local = float(offset) / float(use_span);
    const float t = use->reversed ? 1.0f - local : local;
    const float pos = t * float(samples - 1);
    const int s0 = std::clamp(int(std::floor(pos)), 0, samples - 1);
    const int s1 = std::min(s0 + 1, samples - 1);
    const float f = pos - float(s0);
    const float2 a = segment.uv[support][s0];
    const float2 b = segment.uv[support][s1];
    r_uv.append(a.x + (b.x - a.x) * f);
    r_uv.append(a.y + (b.y - a.y) * f);
  }
  return true;
}

static bool sheet_intersection_path_uv(const SheetIntersectionTable *table,
                                       const Span<SheetIntersectionUse> uses,
                                       const int count,
                                       const int nu_index,
                                       Vector<float> &r_uv)
{
  if (table == nullptr || uses.is_empty() || count < 2) {
    return false;
  }
  Vector<bool> assigned(count, false);
  r_uv.resize(count * 2);
  for (const SheetIntersectionUse &use : uses) {
    Vector<float> uv;
    if (!sheet_intersection_use_uv(table, uses, count, use.first, use.last, nu_index, uv)) {
      return false;
    }
    /* The use names an interval of the path's samples. A ring's last sample is the same
     * point as its first and the ring is stored without it, so `use.last` can be one past
     * the last sample `count` holds, or wrap to 0: the index wraps, as it always has. */
    const int intervals = use.last >= use.first ? use.last - use.first :
                                                  use.last + count - use.first;
    if (intervals <= 0 || uv.size() != (intervals + 1) * 2) {
      return false;
    }
    for (int i = 0; i <= intervals; i++) {
      const int sample = (use.first + i) % count;
      if (!assigned[sample]) {
        r_uv[sample * 2] = uv[i * 2];
        r_uv[sample * 2 + 1] = uv[i * 2 + 1];
        assigned[sample] = true;
      }
    }
  }
  return !assigned.contains(false);
}

static bool sheet_intersection_emit(Curve *cu,
                                    SheetIntersectionTable &table,
                                    const SheetIntersectionUse &use,
                                    CurveSheetEdge *forward,
                                    CurveSheetEdge *reverse)
{
  if (use.segment < 0 || use.segment >= table.segments.size()) {
    return false;
  }
  SheetIntersectionSegment &segment = table.segments[use.segment];
  const int support = forward->nu_index == segment.nu[0] ? 0 :
                      forward->nu_index == segment.nu[1] ? 1 :
                                                           -1;
  const int va = segment.vertex[use.reversed ? 1 : 0];
  const int vb = segment.vertex[use.reversed ? 0 : 1];
  if (support < 0 || reverse->nu_index != forward->nu_index || forward->vert_a_id != va ||
      forward->vert_b_id != vb || reverse->vert_a_id != vb || reverse->vert_b_id != va)
  {
    return false;
  }
  /* Four uses can exist while both supports still contain both regions. Each
   * face needs a temporary pair for its loop walks, with the table's geometry.
   * The retained pair is selected by ID after region removal, never by sew. */
  CurveSheetCurve *curve = curve_new(cu, segment.co);
  curve->vert_a_id = segment.vertex[0];
  curve->vert_b_id = segment.vertex[1];
  if (segment.vertex[0] == segment.vertex[1]) {
    curve->flag |= CU_SHEET_CURVE_CLOSED;
  }
  curve_kind_copy(curve, &segment.geometry);
  curve_set_slot(curve, 0, forward, segment.uv[support], use.reversed);
  curve_set_slot(curve, 1, reverse, segment.uv[support], !use.reversed);
  curve_measure(cu, curve);
  segment.emitted_coedges.append(forward->edge_id);
  segment.emitted_coedges.append(reverse->edge_id);
  return true;
}

/** Bind the two retained support uses without comparing or fitting their shapes. */
static bool sheet_intersections_bind(Curve *cu, SheetIntersectionTable &table)
{
  for (SheetIntersectionSegment &segment : table.segments) {
    if (segment.emitted_coedges.size() != 4) {
      fprintf(stderr,
              "SSI_SEGMENT_EMIT_FAIL relation=%d branch=%d coedges=%d\n",
              segment.relation_id,
              segment.branch_id,
              int(segment.emitted_coedges.size()));
      return false;
    }
    Vector<CurveSheetEdge *> kept;
    for (const int edge_id : segment.emitted_coedges) {
      if (CurveSheetEdge *edge = edge_by_id(cu, edge_id)) {
        kept.append(edge);
      }
    }
    if (kept.is_empty()) {
      continue;
    }
    const bool same_ends = kept.size() == 2 && kept[0]->vert_a_id == kept[1]->vert_a_id &&
                           kept[0]->vert_b_id == kept[1]->vert_b_id;
    const bool reversed_ends = kept.size() == 2 && kept[0]->vert_a_id == kept[1]->vert_b_id &&
                               kept[0]->vert_b_id == kept[1]->vert_a_id;
    if (kept.size() != 2 || kept[0]->nu_index == kept[1]->nu_index ||
        (!same_ends && !reversed_ends) ||
        !ELEM(kept[0]->vert_a_id, segment.vertex[0], segment.vertex[1]) ||
        !ELEM(kept[0]->vert_b_id, segment.vertex[0], segment.vertex[1]))
    {
      fprintf(stderr,
              "SSI_SEGMENT_BIND_FAIL relation=%d branch=%d uses=%d vertices=(%d,%d)\n",
              segment.relation_id,
              segment.branch_id,
              int(kept.size()),
              segment.vertex[0],
              segment.vertex[1]);
      for (const CurveSheetEdge *edge : kept) {
        fprintf(stderr,
                "SSI_SEGMENT_RETAINED relation=%d edge=%d face=%d nu=%d vertices=(%d,%d) "
                "curve=%d reversed=%d\n",
                segment.relation_id,
                edge->edge_id,
                edge->face_id,
                edge->nu_index,
                edge->vert_a_id,
                edge->vert_b_id,
                edge->curve_id,
                edge->reversed);
      }
      return false;
    }
    for (CurveSheetEdge *edge : kept) {
      curve_release(cu, edge);
    }
    CurveSheetCurve *curve = curve_new(cu, segment.co);
    curve->vert_a_id = segment.vertex[0];
    curve->vert_b_id = segment.vertex[1];
    const bool closed = segment.vertex[0] == segment.vertex[1];
    if (closed) {
      curve->flag |= CU_SHEET_CURVE_CLOSED;
    }
    curve_kind_copy(curve, &segment.geometry);
    for (int i = 0; i < 2; i++) {
      CurveSheetEdge *edge = kept[i];
      const int support = edge->nu_index == segment.nu[0] ? 0 : 1;
      const bool reversed = closed ? edge->reversed != 0 : edge->vert_a_id == segment.vertex[1];
      curve_set_slot(curve, i, edge, segment.uv[support], reversed);
      edge->partner_edge_id = kept[1 - i]->edge_id;
      edge->shared_edge_id = 0;
      edge->flag = short(edge->flag & ~CU_SHEET_EDGE_LAMINAR);
      segment.result_coedges[i] = edge->edge_id;
    }
    curve_measure(cu, curve);
    segment.result_curve = curve->curve_id;
  }
  return true;
}

/** Sewing must leave every explicitly bound intersection interval intact. */
static bool sheet_intersections_check_bound(Curve *cu,
                                            SheetIntersectionTable &table,
                                            const bool seal = false)
{
  int paired = 0;
  for (SheetIntersectionSegment &segment : table.segments) {
    if (segment.result_curve == 0) {
      continue;
    }
    const CurveSheetCurve *curve = curve_by_id(cu, segment.result_curve);
    const CurveSheetEdge *a = edge_by_id(cu, segment.result_coedges[0]);
    const CurveSheetEdge *b = edge_by_id(cu, segment.result_coedges[1]);
    if (seal && a != nullptr && b != nullptr) {
      segment.result_reversed[0] = a->reversed != 0;
      segment.result_reversed[1] = b->reversed != 0;
    }
    if (curve == nullptr || a == nullptr || b == nullptr || a->curve_id != curve->curve_id ||
        b->curve_id != curve->curve_id || a->partner_edge_id != b->edge_id ||
        b->partner_edge_id != a->edge_id || a->reversed == b->reversed ||
        bool(a->reversed) != segment.result_reversed[0] ||
        bool(b->reversed) != segment.result_reversed[1] || a->vert_a_id != b->vert_b_id ||
        a->vert_b_id != b->vert_a_id || curve->vert_a_id != segment.vertex[0] ||
        curve->vert_b_id != segment.vertex[1] || curve->co_num != segment.co.size() ||
        curve->curve_kind != segment.geometry.curve_kind ||
        curve->curve_t0 != segment.geometry.curve_t0 ||
        curve->curve_t1 != segment.geometry.curve_t1)
    {
      return false;
    }
    for (int i = 0; i < curve->co_num; i++) {
      if (curve_co(curve, i) != segment.co[i]) {
        return false;
      }
    }
    if (curve->coedge_a != a->edge_id || curve->coedge_b != b->edge_id) {
      return false;
    }
    for (int slot = 0; slot < 2; slot++) {
      const CurveSheetEdge *edge = slot == 0 ? a : b;
      const int support = edge->nu_index == segment.nu[0] ? 0 : 1;
      const float *uv = curve_slot_uv(curve, slot);
      if (uv == nullptr) {
        return false;
      }
      for (int i = 0; i < curve->co_num; i++) {
        if (float2(&uv[i * 2]) != segment.uv[support][i]) {
          return false;
        }
      }
    }
    paired++;
  }
  if (!seal && !table.segments.is_empty()) {
    fprintf(stderr,
            "SSI_SEGMENTS_BOUND segments=%d paired=%d sew_unchanged=1\n",
            int(table.segments.size()),
            paired);
  }
  return true;
}
