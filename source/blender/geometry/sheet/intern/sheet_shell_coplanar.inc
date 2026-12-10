/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: coplanar.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

static Vector<CoplanarPair> coplanar_pairs(Curve *cu,
                                           const Vector<int> &body_a,
                                           const Vector<int> &body_b)
{
  const float tol = sheet_tol_of(cu);
  Vector<CoplanarPair> out;
  for (const int ia : body_a) {
    float3 na, oa;
    if (!nu_plane(cu, ia, na, oa)) {
      continue;
    }
    for (const int ib : body_b) {
      float3 nb, ob;
      if (!nurb_bbox_overlap(nurb_at(cu, ia), nurb_at(cu, ib), 2.0f * tol) ||
          !nu_plane(cu, ib, nb, ob) || fabsf(math::dot(na, nb)) < 1.0f - 5.0e-7f)
      {
        continue;
      }
      /* Every edge of the faces of `ib` lies on the plane of `ia`. */
      bool on = fabsf(math::dot(ob - oa, na)) <= tol;
      Vector<float3> pts;
      for (const CurveSheetEdge *edge : nu_coedges(cu, ib)) {
        if (!on) {
          break;
        }
        coedge_points(cu, edge, pts);
        for (const float3 &p : pts) {
          on &= fabsf(math::dot(p - oa, na)) <= tol;
        }
      }
      if (on) {
        out.append({ia, ib});
      }
    }
  }
  return out;
}

/**
 * The parts of the edges of the faces on `from_nu` that run inside the faces on `onto_nu`,
 * away from their edges, as cuts for `onto_nu`. The two surfaces are on one plane. A part
 * ends where its edge leaves the faces or runs onto one of their edges, and that end goes on
 * the edge it meets.
 */
static void coplanar_cuts(Curve *cu, const int from_nu, const int onto_nu, Vector<SheetCut> &cuts)
{
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const Nurb *onto = nurb_at(cu, onto_nu);
  const NurbRegion region = nurb_region(cu, onto_nu);
  const Vector<CurveSheetEdge *> border = nu_coedges(cu, onto_nu);
  /* The distance to the border is asked for every sample of every edge, so the curve of each
   * border edge is looked up once here rather than searched for on every call. */
  struct BorderLine {
    const CurveSheetCurve *curve;
    const CurveSheetEdge *edge;
  };
  Vector<BorderLine> border_lines;
  border_lines.reserve(border.size());
  for (const CurveSheetEdge *edge : border) {
    const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    border_lines.append({(curve != nullptr && curve->co_num >= 2) ? curve : nullptr, edge});
  }
  auto border_distance = [&](const float3 &p) {
    float best = 1.0e30f;
    for (const BorderLine &line : border_lines) {
      if (line.curve != nullptr) {
        int seg;
        float f;
        best = std::min(best, curve_closest(line.curve, p, seg, f));
      }
      else {
        float t = 0.0f;
        best = std::min(best, seg_param(line.edge->a, line.edge->b, p, &t));
      }
      if (best <= tol) {
        return best;
      }
    }
    return best;
  };
  /* The samples walk along one edge, so the foot of the last one is a good start for the
   * next: the global search is only paid where that foot is no foot at all. */
  float2 uv_seed(0.5f);
  bool cop_seeded = false;
  const bool cop_profile = std::getenv("SHEET_CLIP_PROFILE") != nullptr;
  double cop_inside_ms = 0.0, cop_dense_ms = 0.0;
  int cop_inside_calls = 0, cop_dense_points = 0;
  BLI_SCOPED_DEFER([&]() {
    if (cop_profile) {
      fprintf(stderr,
              "SHEET_COPLANAR_CUTS from=%d onto=%d border=%d samples=%d inside_calls=%d "
              "dense_ms=%.3f inside_ms=%.3f\n",
              from_nu,
              onto_nu,
              int(border.size()),
              cop_dense_points,
              cop_inside_calls,
              cop_dense_ms,
              cop_inside_ms);
    }
  });
  auto inside = [&](const float3 &p) {
    cop_inside_calls++;
    const double t_in = cop_profile ? BLI_time_now_seconds() : 0.0;
    float2 uv = uv_seed;
    /* The walk only asks whether the sample is on the face. Once it has a foot to start
     * from, a foot that lands far answers that question, and the coarse search is not
     * paid for it. The first sample of an edge has no foot to start from and searches. */
    const float d = project_point(onto, p, &uv_seed, stol, uv, cop_seeded);
    uv_seed = uv;
    cop_seeded = true;
    const bool in = d <= tol && region_contains(region, uv) && border_distance(p) > tol;
    if (cop_profile) {
      cop_inside_ms += (BLI_time_now_seconds() - t_in) * 1000.0;
    }
    return in;
  };
  /* The point of the border nearest to `p`. */
  auto onto_border = [&](const float3 &p) {
    float3 best_p = p;
    float best = 1.0e30f;
    Vector<float3> pts;
    for (const CurveSheetEdge *edge : border) {
      coedge_points(cu, edge, pts);
      for (int i = 0; i + 1 < pts.size(); i++) {
        float3 q;
        closest_to_line_segment_v3(q, p, pts[i], pts[i + 1]);
        const float d = math::distance(p, q);
        if (d < best) {
          best = d;
          best_p = q;
        }
      }
    }
    return best_p;
  };
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (int i = 0; i < onto->pntsu * onto->pntsv; i++) {
    lo = math::min(lo, float3(onto->bp[i].vec));
    hi = math::max(hi, float3(onto->bp[i].vec));
  }
  /* Steps short enough to see an edge go through a narrow part of the faces. */
  const float step = std::max(math::distance(lo, hi) / 256.0f, 0.5f * tol);
  Vector<Vector<float3>> border_pts;
  for (const CurveSheetEdge *edge : border) {
    Vector<float3> edge_pts;
    if (coedge_points(cu, edge, edge_pts) && edge_pts.size() >= 2) {
      border_pts.append(std::move(edge_pts));
    }
  }
  Vector<float3> pts;
  for (const CurveSheetEdge *edge : nu_coedges(cu, from_nu)) {
    if (!coedge_points(cu, edge, pts)) {
      continue;
    }
    SheetCutSource source;
    if (const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id)) {
      if (ELEM(curve->curve_kind, CU_SHEET_CURVE_KIND_LINE, CU_SHEET_CURVE_KIND_CIRCLE)) {
        source.kind = curve->curve_kind;
        copy_v3_v3_db(source.origin, curve->curve_origin);
        copy_v3_v3_db(source.dir, curve->curve_dir);
        source.radius = curve->curve_radius;
      }
    }    Vector<float3> dense;
    const double t_dense = cop_profile ? BLI_time_now_seconds() : 0.0;
    for (int i = 0; i + 1 < pts.size(); i++) {
      const int n = std::max(1, int(ceilf(math::distance(pts[i], pts[i + 1]) / step)));
      for (int k = 0; k < n; k++) {
        dense.append(math::interpolate(pts[i], pts[i + 1], float(k) / float(n)));
      }
    }
    dense.append(pts.last());
    cop_dense_points += int(dense.size());
    if (cop_profile) {
      cop_dense_ms += (BLI_time_now_seconds() - t_dense) * 1000.0;
    }
    Vector<float> run;
    auto flush = [&]() {
      if (run.size() >= 6) {
        SheetCut cut;
        cut.nu_index = onto_nu;
        cut.pts = std::move(run);
        cut.closed = false;
        cut.source = source;
        if (std::getenv("SSI_COPLANAR_DEBUG") != nullptr) {
          const int n = int(cut.pts.size() / 3);
          fprintf(stderr,
                  "SSI_COPLANAR_CUT from=%d onto=%d samples=%d start=(%.6f,%.6f,%.6f) "
                  "end=(%.6f,%.6f,%.6f) start_on_border=%d end_on_border=%d\n",
                  from_nu,
                  onto_nu,
                  n,
                  cut.pts[0],
                  cut.pts[1],
                  cut.pts[2],
                  cut.pts[cut.pts.size() - 3],
                  cut.pts[cut.pts.size() - 2],
                  cut.pts[cut.pts.size() - 1],
                  int(coedges_distance(cu, border, float3(&cut.pts[0])) <= tol),
                  int(coedges_distance(cu, border, float3(&cut.pts[cut.pts.size() - 3])) <= tol));
        }
        cuts.append(std::move(cut));
      }
      run.clear();
    };
    auto add = [&](const float3 &p) {
      run.append(p.x);
      run.append(p.y);
      run.append(p.z);
    };
    /* Where the state changes between `a` (inside) and `b`, or the other way. */
    auto crossing = [&](float3 a, float3 b) {
      for (int it = 0; it < 24; it++) {
        const float3 m = (a + b) * 0.5f;
        if (inside(m)) {
          a = m;
        }
        else {
          b = m;
        }
      }
      return onto_border(a);
    };
    /* `inside` stops a tolerance short of the border, so `crossing` finds the edge of that
     * band. Projecting it onto the border is only right for an edge that meets the border at
     * a right angle; at a slant it lands `tol` times the cotangent of the angle away, beside
     * the vertex where the faces' edges actually meet. Walk on from the last inside sample
     * towards the outside and take the first place the edge reaches the border. */
    auto border_crossing = [&](const int last_inside, const int dir) {
      const float3 band = crossing(dense[last_inside], dense[last_inside + dir]);
      const int reach = int(ceilf(4.0f * tol / step)) + 2;
      for (int k = last_inside, n = 0; n < reach && k + dir >= 0 && k + dir < dense.size();
           k += dir, n++)
      {
        float best = stol;
        float3 hit;
        bool found = false;
        for (const Vector<float3> &line : border_pts) {
          for (int j = 0; j + 1 < line.size(); j++) {
            float s, t;
            float3 p, q;
            sheet_cut_segment_closest(dense[k], dense[k + dir], line[j], line[j + 1], s, t, p, q);
            const float d = math::distance(p, q);
            if (d <= best) {
              best = d;
              hit = q;
              found = true;
            }
          }
        }
        if (found) {
          return hit;
        }
      }
      return band;
    };
    bool was_in = inside(dense[0]);
    if (was_in) {
      add(dense[0]);
    }
    for (int i = 1; i < dense.size(); i++) {
      const bool in = inside(dense[i]);
      if (in && !was_in) {
        add(border_crossing(i, -1));
      }
      if (in) {
        add(dense[i]);
      }
      else if (was_in) {
        add(border_crossing(i - 1, 1));
        flush();
      }
      was_in = in;
    }
    flush();
  }
}

/**
 * Insert a probe between every crossing of a traced segment and a planar face boundary.
 * SSI samples describe curvature, not trim topology: a straight segment can cross both
 * sides of a thin rim without a single sample inside it. Uniform refinement would still
 * depend on the size of the untrimmed tool. Boundary events make every interval observable.
 */
static Vector<float> planar_cut_region_probes(Curve *cu,
                                              const int nu_index,
                                              const Vector<float> &pts)
{
  float3 normal, origin;
  if (pts.size() < 6 || !nu_plane(cu, nu_index, normal, origin)) {
    return pts;
  }
  int omit = 0;
  for (int axis = 1; axis < 3; axis++) {
    if (fabsf(normal[axis]) > fabsf(normal[omit])) {
      omit = axis;
    }
  }
  const int x = (omit + 1) % 3, y = (omit + 2) % 3;
  auto cross = [&](const float3 &a, const float3 &b) {
    return double(a[x]) * double(b[y]) - double(a[y]) * double(b[x]);
  };
  Vector<Vector<float3>> boundaries;
  for (const CurveSheetEdge *edge : nu_coedges(cu, nu_index)) {
    Vector<float3> line;
    if (coedge_points(cu, edge, line) && line.size() >= 2) {
      boundaries.append(std::move(line));
    }
  }
  Vector<float> probes;
  auto append = [&](const float3 &p) { probes.extend({p.x, p.y, p.z}); };
  append(float3(pts.data()));
  for (int i = 0; i + 5 < pts.size(); i += 3) {
    const float3 a(&pts[i]), b(&pts[i + 3]), delta = b - a;
    Vector<float> events = {0.0f, 1.0f};
    for (const Vector<float3> &line : boundaries) {
      for (int j = 0; j + 1 < line.size(); j++) {
        const float3 edge = line[j + 1] - line[j];
        const double det = cross(delta, edge);
        if (std::abs(det) <= 1.0e-12 * double(math::length(delta)) * math::length(edge)) {
          continue;
        }
        const float3 offset = line[j] - a;
        const double t = cross(offset, edge) / det;
        const double s = cross(offset, delta) / det;
        if (t > 0.0 && t < 1.0 && s >= 0.0 && s <= 1.0) {
          events.append(float(t));
        }
      }
    }
    std::sort(events.begin(), events.end());
    if (events.size() > 2) {
      for (int j = 0; j + 1 < events.size(); j++) {
        if (events[j + 1] - events[j] > 1.0e-6f) {
          append(math::interpolate(a, b, 0.5f * (events[j] + events[j + 1])));
        }
      }
    }
    append(b);
  }
  return probes;
}

/**
 * The parts of a traced cut that lie on the faces of `nu_index`. The tracer follows the
 * carriers, also across a hole in a face: there the cut is no edge, and the parts on either
 * side end on the edge of the hole. A cut entirely within `tol` of the faces stays whole.
 * When it crosses a boundary, locate the crossing on the region itself, not its tolerance
 * band. A closed cut that leaves the faces opens where it does.
 */
static Vector<Vector<float>> clip_cut_to_faces(Curve *cu,
                                               const int nu_index,
                                               const Vector<float> &input,
                                               bool &r_closed,
                                               const bool check_domain,
                                               const bool probe_intervals)
{
  const NurbRegion region = nurb_region(cu, nu_index);
  if (region.whole && !check_domain) {
    return {input};
  }
  const Vector<float> pts = probe_intervals ? planar_cut_region_probes(cu, nu_index, input) :
                                              input;
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const Nurb *nu = nurb_at(cu, nu_index);
  const CurveSheetCarrier *carrier = check_domain ? nurb_carrier(cu, nu_index) : nullptr;
  const Vector<CurveSheetEdge *> border = nu_coedges(cu, nu_index);
  auto inside = [&](const float3 &p) {
    float3 on = p;
    if (carrier != nullptr && carrier->kind == CU_SHEET_CARRIER_CYLINDER) {
      /* The input can be sampled from a circular trim's chords. Remove their radial sag
       * before testing the finite domain, without changing height or angular position. */
      const float3 axis = math::normalize(d3f(carrier->axis));
      const float3 delta = p - d3f(carrier->origin);
      const float3 radial = delta - axis * math::dot(delta, axis);
      const float length = math::length(radial);
      if (length > 1.0e-9f) {
        on += radial * (float(carrier->radius) / length - 1.0f);
      }
    }
    float2 uv;
    const float distance = project_point(nu, on, nullptr, stol, uv);
    /* A coincident carrier may have a different finite domain. In particular, the rim of
     * a taller cylinder projects to the short cylinder's end; it is not on that face. */
    if (check_domain && distance > tol) {
      return false;
    }
    return region_contains(region, uv);
  };
  const int n = int(pts.size() / 3);
  Vector<bool> in(n);
  int out_at = -1;
  bool all_on = true;
  for (int i = 0; i < n; i++) {
    const float3 p(&pts[int64_t(i) * 3]);
    in[i] = inside(p);
    all_on &= in[i] || coedges_distance(cu, border, p) <= tol;
    if (!in[i] && out_at < 0) {
      out_at = i;
    }
  }
  if (all_on) {
    return {pts};
  }
  /* A closed cut starts at a sample off the faces, so each part is one run. */
  Vector<int> order;
  if (r_closed) {
    for (int k = 0; k <= n; k++) {
      order.append((out_at + k) % n);
    }
  }
  else {
    for (int i = 0; i < n; i++) {
      order.append(i);
    }
  }
  r_closed = false;
  /* The point of the edges of the faces nearest to `p`. */
  auto onto_border = [&](const float3 &p) {
    float3 best_p = p;
    float best = 1.0e30f;
    Vector<float3> line;
    for (const CurveSheetEdge *edge : border) {
      coedge_points(cu, edge, line);
      for (int i = 0; i + 1 < line.size(); i++) {
        float3 q;
        closest_to_line_segment_v3(q, p, line[i], line[i + 1]);
        if (math::distance(p, q) < best) {
          best = math::distance(p, q);
          best_p = q;
        }
      }
    }
    return best_p;
  };
  auto crossing = [&](float3 a_in, float3 b_out) {
    /* The distance band accepts samples near a boundary, but is not that boundary.
     * Bisecting the band moves the cut along a curved edge and makes neighboring
     * support pairs generate different vertices for the same intersection. */
    for (int it = 0; it < 24; it++) {
      const float3 m = (a_in + b_out) * 0.5f;
      if (inside(m)) {
        a_in = m;
      }
      else {
        b_out = m;
      }
    }
    return onto_border(a_in);
  };
  Vector<Vector<float>> runs;
  Vector<float> run;
  auto add = [&](const float3 &p) {
    run.append(p.x);
    run.append(p.y);
    run.append(p.z);
  };
  auto flush = [&]() {
    /* A sample next to the edge counts as on the faces, and the crossing is put on the edge
     * past it: drop it, or it leaves a kink a hair long at the end. */
    Vector<int> no_breaks;
    drop_end_kinks(cu, run, no_breaks);
    if (run.size() >= 6) {
      runs.append(std::move(run));
    }
    run.clear();
  };
  for (int k = 0; k < order.size(); k++) {
    const int i = order[k];
    const float3 p(&pts[int64_t(i) * 3]);
    if (k > 0) {
      const int j = order[k - 1];
      const float3 q(&pts[int64_t(j) * 3]);
      if (in[i] && !in[j]) {
        add(crossing(p, q));
      }
      else if (!in[i] && in[j]) {
        add(crossing(q, p));
        flush();
      }
    }
    if (in[i]) {
      add(p);
    }
  }
  flush();
  return runs;
}

/**
 * The point of the cut between two of its samples. The cut lies on both faces, and the chord
 * between the samples does not where the cut bends: along a rim traced every ten degrees the
 * chord misses the rim by a percent of the radius. Projecting onto one face and then the other
 * comes back to their common curve. A point that does not settle on both, or settles away from
 * the samples, is no better than the chord.
 */
static float3 cut_span_middle(Curve *cu,
                              const int nu_index,
                              const int other_nu,
                              const float3 &a,
                              const float3 &b)
{
  const float3 chord = (a + b) * 0.5f;
  const Nurb *nus[2] = {nurb_at(cu, nu_index), nurb_at(cu, other_nu)};
  if (nus[0] == nullptr || nus[1] == nullptr) {
    return chord;
  }
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  float2 seeds[2];
  bool seeded[2] = {false, false};
  float3 p = chord;
  for (int round = 0; round < 8; round++) {
    float worst = 0.0f;
    for (int k = 0; k < 2; k++) {
      float2 uv;
      const float distance = project_point(nus[k], p, seeded[k] ? &seeds[k] : nullptr, stol, uv);
      seeds[k] = uv;
      seeded[k] = true;
      worst = std::max(worst, distance);
      sheet_face_point(nus[k], uv.x, uv.y, p);
    }
    if (worst <= tol * 0.1f) {
      break;
    }
  }
  for (int k = 0; k < 2; k++) {
    float2 uv;
    if (project_point(nus[k], p, &seeds[k], stol, uv) > tol) {
      return chord;
    }
  }
  if (math::distance(p, chord) > 0.5f * math::distance(a, b)) {
    return chord;
  }
  return p;
}

/**
 * A cut traced between two faces that only runs along an edge of `nu_index` is no new edge
 * there: the faces touch along it. With `check_spans` the cut between its samples must lie on
 * the edges too; `other_nu`, the face the cut was traced against, says where that is.
 */
static bool cut_on_border(Curve *cu,
                          const int nu_index,
                          const Vector<float> &pts,
                          const bool check_spans,
                          const int other_nu)
{
  const float tol = sheet_tol_of(cu);
  const Vector<CurveSheetEdge *> border = nu_coedges(cu, nu_index);
  for (int i = 0; i < pts.size(); i += 3) {
    if (coedges_distance(cu, border, float3(&pts[i])) > tol) {
      return false;
    }
    if (check_spans && i + 5 < pts.size()) {
      const float3 a(&pts[i]), b(&pts[i + 3]);
      const float3 middle = other_nu >= 0 ? cut_span_middle(cu, nu_index, other_nu, a, b) :
                                            (a + b) * 0.5f;
      if (coedges_distance(cu, border, middle) > tol) {
        /* Endpoints on two different edges do not make the interval between them a
         * boundary. A short cross-cut may have no other interior tracing sample. */
        return false;
      }
    }
  }
  return true;
}

/**
 * A circular section can coincide with only part of a cap's boundary. That part already
 * exists; the complement is an open cut ending at the existing arc's vertices. Imprinting
 * the entire circle as a hole would duplicate the shared arc and strand both cap regions.
 */
static Vector<Vector<float>> circle_cut_off_border(Curve *cu,
                                                   const int nu_index,
                                                   const SheetCutSource &source,
                                                   const Vector<float> &pts,
                                                   bool &r_closed)
{
  if (!r_closed || source.kind != CU_SHEET_CURVE_KIND_CIRCLE || pts.size() < 9) {
    return {pts};
  }
  const CurveSheetCarrier *carrier = nurb_carrier(cu, nu_index);
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE) {
    return {pts};
  }
  const float tol = sheet_tol_of(cu);
  const float3 origin = d3f(source.origin);
  const float3 axis = math::normalize(d3f(source.dir));
  const float3 x = math::normalize(float3(pts.data()) - origin);
  const float3 y = math::cross(axis, x);
  const float turn = 2.0f * float(M_PI);
  const float angular_tol = std::min(tol / float(source.radius), 1.0e-3f);
  auto angle = [&](const float3 &p) {
    const float3 d = p - origin;
    return atan2f(math::dot(d, y), math::dot(d, x));
  };
  Vector<float2> intervals;
  Vector<float3> endpoints;
  Vector<float3> edge_pts;
  for (const CurveSheetEdge *edge : nu_coedges(cu, nu_index)) {
    const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    if (curve == nullptr || !cut_source_is_curve(source, *curve, tol) ||
        !coedge_points(cu, edge, edge_pts) || edge_pts.size() < 2)
    {
      continue;
    }
    for (const int id : {edge->vert_a_id, edge->vert_b_id}) {
      if (const CurveSheetVertex *vertex = vert_by_id(cu, id)) {
        endpoints.append(float3(vertex->co));
      }
    }
    float first = angle(edge_pts.first()), last = first;
    for (int i = 1; i < edge_pts.size(); i++) {
      const float at = angle(edge_pts[i]);
      last += at - last - turn * roundf((at - last) / turn);
    }
    float lo = std::min(first, last), hi = std::max(first, last);
    if (hi - lo >= turn - angular_tol) {
      return {};
    }
    const float shift = turn * floorf(lo / turn);
    lo -= shift;
    hi -= shift;
    if (hi > turn) {
      intervals.append(float2(0.0f, hi - turn));
      hi = turn;
    }
    intervals.append(float2(lo, hi));
  }
  if (intervals.is_empty()) {
    return {pts};
  }
  std::sort(intervals.begin(), intervals.end(), [](const float2 &a, const float2 &b) {
    return a.x < b.x;
  });
  Vector<float2> covered;
  for (const float2 &interval : intervals) {
    if (!covered.is_empty() && interval.x <= covered.last().y + angular_tol) {
      covered.last().y = std::max(covered.last().y, interval.y);
    }
    else {
      covered.append(interval);
    }
  }
  Vector<Vector<float>> runs;
  for (int i = 0; i < covered.size(); i++) {
    const float a = covered[i].y;
    const float b = i + 1 < covered.size() ? covered[i + 1].x : covered.first().x + turn;
    if (b - a <= angular_tol) {
      continue;
    }
    const int steps = std::max(4, int(ceilf((b - a) / turn * float(pts.size() / 3))));
    Vector<float> run;
    for (int k = 0; k <= steps; k++) {
      const float t = a + (b - a) * float(k) / float(steps);
      const float3 p = origin + float(source.radius) * (x * cosf(t) + y * sinf(t));
      run.extend({p.x, p.y, p.z});
    }
    for (const int offset : {0, int(run.size() - 3)}) {
      float best = tol;
      float3 at(&run[offset]);
      for (const float3 &endpoint : endpoints) {
        const float distance = math::distance(at, endpoint);
        if (distance <= best) {
          best = distance;
          copy_v3_v3(&run[offset], endpoint);
        }
      }
    }
    runs.append(std::move(run));
  }
  r_closed = false;
  return runs;
}

/** Same analytic cylinder: axis and radius agree, origins lie on that axis. */
static bool same_cylinder(Curve *cu, const int ia, const int ib, const float tol)
{
  const CurveSheetCarrier *a = nurb_carrier(cu, ia);
  const CurveSheetCarrier *b = nurb_carrier(cu, ib);
  if (a == nullptr || b == nullptr || a->kind != CU_SHEET_CARRIER_CYLINDER ||
      b->kind != CU_SHEET_CARRIER_CYLINDER || fabs(a->radius - b->radius) > double(tol))
  {
    return false;
  }
  const float3 axis_a = math::normalize(d3f(a->axis));
  const float3 axis_b = math::normalize(d3f(b->axis));
  if (fabsf(fabsf(math::dot(axis_a, axis_b)) - 1.0f) > 1.0e-5f) {
    return false;
  }
  const float3 delta = d3f(b->origin) - d3f(a->origin);
  return math::length(delta - axis_a * math::dot(delta, axis_a)) <= tol;
}

/** Outward orientation relative to the cylinder's radial direction, independent of its UV seam. */
static int cylinder_outward_sign(Curve *cu, const int nu_index)
{
  const CurveSheetCarrier *carrier = nurb_carrier(cu, nu_index);
  Nurb *nu = nurb_at(cu, nu_index);
  float3 normal, point;
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_CYLINDER ||
      !carrier_normal_uv(nu, float2(0.5f), normal))
  {
    return 0;
  }
  sheet_face_point(nu, 0.5f, 0.5f, point);
  const float3 axis = math::normalize(d3f(carrier->axis));
  const float3 delta = point - d3f(carrier->origin);
  const float3 radial = delta - axis * math::dot(delta, axis);
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index && face.sense != 0) {
      return math::dot(normal, radial) * float(face.sense) > 0.0f ? 1 : -1;
    }
  }
  return 0;
}

/**
 * An edge of `from_nu` already lies on the border of `onto_nu`: the overlap is that
 * interval, not a new curve. Split `onto_nu`'s border at the interval's ends and reuse
 * `from_nu`'s vertices, so both bodies name the same corners before imprint.
 * \return true when such an interval was found.
 */
static bool cylinder_pave_shared_border(Curve *cu, const int from_nu, const int onto_nu)
{
  const float tol = sheet_tol_of(cu);
  struct End {
    float3 co;
    int vertex;
  };
  Vector<End> ends;
  bool shared = false;
  for (const CurveSheetEdge *edge : nu_coedges(cu, from_nu)) {
    Vector<float3> pts;
    if (!coedge_points(cu, edge, pts) || pts.size() < 2) {
      continue;
    }
    Vector<float> flat;
    flat.reserve(pts.size() * 3);
    for (const float3 &p : pts) {
      flat.append(p.x);
      flat.append(p.y);
      flat.append(p.z);
    }
    if (!cut_on_border(cu, onto_nu, flat)) {
      continue;
    }
    shared = true;
    for (const int id : {edge->vert_a_id, edge->vert_b_id}) {
      const CurveSheetVertex *vertex = vert_by_id(cu, id);
      if (vertex != nullptr) {
        ends.append({float3(vertex->co), id});
      }
    }
  }
  for (const End &end : ends) {
    const Vector<CurveSheetEdge *> border = nu_coedges(cu, onto_nu);
    for (CurveSheetEdge *edge : border) {
      if (coedge_distance(cu, edge, end.co) > tol) {
        continue;
      }
      bool at_vertex = false;
      for (const int id : {edge->vert_a_id, edge->vert_b_id}) {
        const CurveSheetVertex *vertex = vert_by_id(cu, id);
        if (vertex != nullptr && math::distance(float3(vertex->co), end.co) <= tol) {
          at_vertex = true;
          if (id != end.vertex) {
            vert_merge(cu, id, end.vertex);
          }
          break;
        }
      }
      if (at_vertex) {
        break;
      }
      CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
      if (curve != nullptr) {
        const int split = curve_split(cu, curve, end.co, tol, end.vertex);
        if (std::getenv("COINCIDE_DEBUG") != nullptr) {
          fprintf(stderr,
                  "CYL_PAVE onto=%d from_vert=%d split=%d co=(%.2f,%.2f,%.2f)\n",
                  onto_nu,
                  end.vertex,
                  split,
                  end.co.x,
                  end.co.y,
                  end.co.z);
        }
      }
      break;
    }
  }
  return shared;
}

/**
 * Edges of `from_nu` that lie on `onto_nu` and are not already its border. Two faces on one
 * cylinder meet along these curves; the traced intersection only samples them.
 */
static void cylinder_edge_cuts(Curve *cu,
                               const int from_nu,
                               const int onto_nu,
                               Vector<SheetCut> &cuts,
                               int &next_relation,
                               int &next_branch,
                               const bool coincident_regions)
{
  for (const CurveSheetEdge *edge : nu_coedges(cu, from_nu)) {
    const CurveSheetCurve *source_curve = curve_by_id(cu, edge->curve_id);
    SheetCutSource source;
    if (source_curve != nullptr &&
        ELEM(source_curve->curve_kind, CU_SHEET_CURVE_KIND_LINE, CU_SHEET_CURVE_KIND_CIRCLE))
    {
      source.kind = source_curve->curve_kind;
      copy_v3_v3_db(source.origin, source_curve->curve_origin);
      copy_v3_v3_db(source.dir, source_curve->curve_dir);
      source.radius = source_curve->curve_radius;
    }
    auto on_border = [&](const Vector<float> &run) {
      if (cut_on_border(cu, onto_nu, run)) {
        return true;
      }
      if (!coincident_regions || source.kind != CU_SHEET_CURVE_KIND_CIRCLE) {
        return false;
      }
      /* Different sampling of the same rim can differ by more than the sewing tolerance.
       * Use its exact angular interval, so a boundary is not imprinted as an interior cut. */
      const Vector<CurveSheetEdge *> border = nu_coedges(cu, onto_nu);
      const float angular_tol = sheet_tol_of(cu) / float(source.radius);
      for (int i = 0; i < run.size(); i += 3) {
        bool found = false;
        for (const CurveSheetEdge *rim : border) {
          const CurveSheetCurve *curve = curve_by_id(cu, rim->curve_id);
          if (curve == nullptr || !cut_source_is_curve(source, *curve, sheet_tol_of(cu))) {
            continue;
          }
          const float middle = float((curve->curve_t0 + curve->curve_t1) * 0.5);
          float angle = circle_angle(curve, float3(&run[i]));
          angle += 2.0f * float(M_PI) * roundf((middle - angle) / (2.0f * float(M_PI)));
          if (angle >= curve->curve_t0 - angular_tol && angle <= curve->curve_t1 + angular_tol) {
            found = true;
            break;
          }
        }
        if (!found) {
          return false;
        }
      }
      return true;
    };
    Vector<float3> pts;
    if (!coedge_points(cu, edge, pts) || pts.size() < 2) {
      continue;
    }
    Vector<float> flat;
    flat.reserve(pts.size() * 3);
    for (const float3 &p : pts) {
      flat.append(p.x);
      flat.append(p.y);
      flat.append(p.z);
    }
    if (on_border(flat)) {
      continue;
    }
    /* A traced cut already on this edge is the same interval. Do not draw it twice. */
    const float tube = std::max(sheet_tol_of(cu) * 8.0f, 1.0e-3f);
    auto on_this_edge = [&](const Vector<float> &run) {
      const int n = int(run.size() / 3);
      if (n < 2) {
        return false;
      }
      for (int i = 0; i < n; i++) {
        const float3 p(&run[size_t(i) * 3]);
        float best = 1.0e30f;
        for (int j = 0; j + 1 < pts.size(); j++) {
          float t = 0.0f;
          best = std::min(best, seg_param(pts[j], pts[j + 1], p, &t));
        }
        if (best > tube) {
          return false;
        }
      }
      return true;
    };
    bool already = false;
    for (const SheetCut &cut : cuts) {
      if (cut.nu_index != onto_nu) {
        continue;
      }
      bool covered = false;
      if (coincident_regions && source_curve != nullptr &&
          cut_source_is_curve(cut.source, *source_curve, sheet_tol_of(cu)))
      {
        covered = cut.pts.size() >= 6;
        for (const float3 &p : pts) {
          float best = 1.0e30f;
          for (int j = 0; j + 5 < cut.pts.size(); j += 3) {
            float t = 0.0f;
            best = std::min(best, seg_param(float3(&cut.pts[j]), float3(&cut.pts[j + 3]), p, &t));
          }
          if (best > std::max(sheet_tol_of(cu), 2.0f * sheet_sample_tol(cu))) {
            covered = false;
            break;
          }
        }
      }
      if (covered || on_this_edge(cut.pts)) {
        already = true;
        break;
      }
    }
    if (already) {
      continue;
    }
    bool closed = false;
    for (Vector<float> &run : clip_cut_to_faces(cu, onto_nu, flat, closed, coincident_regions)) {
      if (int(run.size() / 3) < 2 || on_border(run)) {
        continue;
      }
      /* A short cylinder's circular rim splits the longer wall into bands, even though the
       * surfaces coincide. Imprint it as a winding ring, not an open cut with equal ends. */
      const bool ring = closed || len_v3v3(run.data(), &run[run.size() - 3]) <= sheet_tol_of(cu);
      /* Disjoint sketch regions use their existing open wall boundaries. Closed sections
       * are needed by overlapping regions in the general Union path. */
      if (!coincident_regions && len_v3v3(run.data(), &run[run.size() - 3]) <= tube) {
        continue;
      }
      float length = 0.0f;
      for (int k = 1; k < int(run.size() / 3); k++) {
        length += len_v3v3(&run[size_t(k) * 3], &run[size_t(k - 1) * 3]);
      }
      if (length <= sheet_tol_of(cu) * 2.0f) {
        continue;
      }
      SheetCut cut;
      cut.nu_index = onto_nu;
      cut.other_nu_index = from_nu;
      cut.relation_id = next_relation++;
      cut.branch_id = next_branch++;
      cut.pts = std::move(run);
      cut.closed = coincident_regions && ring;
      if (coincident_regions) {
        cut.source = source;
      }
      if (std::getenv("COINCIDE_DEBUG") != nullptr) {
        const float3 a(cut.pts.data());
        const float3 b(&cut.pts[cut.pts.size() - 3]);
        fprintf(stderr,
                "CYL_CUT onto=%d from=%d n=%d start=(%.2f,%.2f,%.2f) end=(%.2f,%.2f,%.2f)\n",
                onto_nu,
                from_nu,
                int(cut.pts.size() / 3),
                a.x,
                a.y,
                a.z,
                b.x,
                b.y,
                b.z);
      }
      cuts.append(std::move(cut));
    }
  }
}

/** A point of `p` lies in a face of `nu`, and `nu` is the same cylinder as `mine`. */
static bool point_on_same_cylinder(Curve *cu,
                                   const int mine,
                                   const int nu,
                                   const float3 &p,
                                   const float tol)
{
  if (!same_cylinder(cu, mine, nu, tol)) {
    return false;
  }
  float2 uv;
  if (project_point(nurb_at(cu, nu), p, nullptr, sheet_sample_tol(cu), uv) > tol) {
    return false;
  }
  const NurbRegion region = nurb_region(cu, nu);
  return region.whole || region_contains(region, uv);
}

/**
 * `face_id` lies entirely on cylinder faces of `other`, all with the same material side.
 * Opposite outward orientations bound an internal interface. Equal orientations describe
 * duplicate exterior skin and a Union must retain one copy. Partial coverage is not enough.
 */
static bool cylinder_face_covered(
    Curve *cu, const int face_id, const Vector<int> &other, const float tol, bool &r_same)
{
  const CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr) {
    return false;
  }
  bool matches = false;
  for (const int nu : other) {
    if (same_cylinder(cu, face->nu_index, nu, tol)) {
      matches = true;
      break;
    }
  }
  if (!matches) {
    return false;
  }
  const int own_sign = cylinder_outward_sign(cu, face->nu_index);
  if (own_sign == 0) {
    return false;
  }
  int other_sign = 0;
  float inside[3];
  face_inside_point(cu, face_id, inside);
  /* A probe stepped along a chord leaves the cylinder by the sag of that chord, about the
   * tolerance at these steps. Put it back on the cylinder before asking. */
  const CurveSheetCarrier *own = nurb_carrier(cu, face->nu_index);
  const float3 own_origin = d3f(own->origin);
  const float3 own_axis = math::normalize(d3f(own->axis));
  auto onto_own = [&](const float3 &p) {
    const float3 d = p - own_origin;
    const float along = math::dot(d, own_axis);
    const float3 radial = d - own_axis * along;
    const float len = math::length(radial);
    return (len > 1.0e-9f) ? own_origin + own_axis * along + radial * (float(own->radius) / len) :
                             p;
  };
  auto covered = [&](const float3 &p) {
    const float3 on = onto_own(p);
    for (const int nu : other) {
      if (point_on_same_cylinder(cu, face->nu_index, nu, on, tol)) {
        const int sign = cylinder_outward_sign(cu, nu);
        if (sign == 0 || (other_sign != 0 && sign != other_sign)) {
          return false;
        }
        other_sign = sign;
        return true;
      }
    }
    return false;
  };
  if (!covered(float3(inside))) {
    return false;
  }
  const float probe = std::max(4.0f * sheet_tol_of(cu), 1.0e-3f);
  Vector<float3> pts;
  int tested = 0;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id || !coedge_points(cu, &edge, pts) || pts.size() < 2) {
      continue;
    }
    const float3 mid = pts[pts.size() / 2];
    const float3 to = float3(inside) - mid;
    const float len = math::length(to);
    const float3 p = (len <= probe) ? mid : mid + to * (probe / len);
    tested++;
    if (!covered(p)) {
      return false;
    }
  }
  r_same = own_sign == other_sign;
  return tested > 0;
}

/**
 * Whether `face_id` overlaps a face of the other body on its plane, and then whether the two
 * point the same way out of their bodies. The face has been cut where the other's edges run,
 * so a point inside it tells for all of it.
 */
static bool coplanar_overlap(Curve *cu,
                             const int face_id,
                             const Span<CoplanarPair> pairs,
                             const Vector<int> &body_a,
                             const Vector<int> &body_b,
                             bool &r_same)
{
  const CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr) {
    return false;
  }
  const bool in_a = nu_listed(body_a, face->nu_index);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  float co[3];
  face_inside_point(cu, face_id, co);
  /* Out of a body along `n` from its face at `co`, or against it. */
  const float probe = std::max(4.0f * tol, 1.0e-3f);
  auto outward = [&](const Vector<int> &body, const float3 &n) {
    const float3 p = float3(co) + n * probe;
    return body_contains(cu, body, p) ? -n : n;
  };
  for (const CoplanarPair &pair : pairs) {
    const int mine = in_a ? pair.nu_a : pair.nu_b;
    const int other = in_a ? pair.nu_b : pair.nu_a;
    if (mine != face->nu_index) {
      continue;
    }
    float2 uv;
    const NurbRegion region = nurb_region(cu, other);
    if (project_point(nurb_at(cu, other), co, nullptr, stol, uv) > tol ||
        !region_contains(region, uv) ||
        coedges_distance(cu, nu_coedges(cu, other), float3(co)) <= tol)
    {
      continue;
    }
    float3 n, o;
    if (!nu_plane(cu, mine, n, o)) {
      continue;
    }
    const float3 out_mine = outward(in_a ? body_a : body_b, n);
    const float3 out_other = outward(in_a ? body_b : body_a, n);
    r_same = math::dot(out_mine, out_other) > 0.0f;
    return true;
  }
  return false;
}

/**
 * A ring imprinted in this boolean that cut a face out of another face on the same surface,
 * where both stayed, as the print of a box only standing on the face cut from it: the ring
 * goes and the two are one face again. Both on one surface, the inner face's outline and
 * the outer face's hole are the same curve, which the trims could not tell apart.
 */
static void heal_kept_rings(Curve *cu, const int first_id)
{
  bool again = true;
  while (again) {
    again = false;
    for (CurveSheetFace &inner : cu->sheet_faces) {
      const Vector<CurveSheetEdge *> ring = edges_of_loop(cu, outer_loop_id(cu, inner.face_id));
      if (ring.is_empty()) {
        continue;
      }
      int outer = 0, hole = 0;
      bool ok = true;
      for (const CurveSheetEdge *edge : ring) {
        const CurveSheetEdge *partner = (edge->partner_edge_id != 0) ?
                                            edge_by_id(cu, edge->partner_edge_id) :
                                            nullptr;
        const CurveSheetFace *face = (partner != nullptr) ? face_by_id(cu, partner->face_id) :
                                                            nullptr;
        if (edge->curve_id < first_id || face == nullptr || face->face_id == inner.face_id ||
            face->nu_index != inner.nu_index || (outer != 0 && face->face_id != outer) ||
            (hole != 0 && partner->loop_id != hole))
        {
          ok = false;
          break;
        }
        outer = face->face_id;
        hole = partner->loop_id;
      }
      if (!ok || hole == outer_loop_id(cu, outer) ||
          edges_of_loop(cu, hole).size() != ring.size())
      {
        continue;
      }
      sheet_kef_face(cu, inner.face_id);
      for (CurveSheetEdge *edge : edges_of_loop(cu, hole)) {
        curve_release(cu, edge);
        sheet_unlink(cu, &cu->sheet_edges, edge);
        MEM_freeN(edge);
      }
      for (CurveSheetLoop &loop : cu->sheet_loops) {
        if (loop.loop_id == hole) {
          sheet_unlink(cu, &cu->sheet_loops, &loop);
          MEM_freeN(&loop);
          break;
        }
      }
      again = true;
      break;
    }
  }
}

/** Unit normal out of the body of a plane face, and a point on its plane. */
static bool face_out_plane(Curve *cu, CurveSheetFace *face, float3 &r_normal, float3 &r_origin)
{
  if ((face->flag & CU_SHEET_FACE_FILLET) != 0 || face->sense == 0 ||
      !face_plane(cu, face, sheet_tol_of(cu), r_normal))
  {
    return false;
  }
  const CurveSheetCarrier *carrier = face_carrier(cu, face);
  if (carrier == nullptr || (carrier->flag & CU_SHEET_CARRIER_CORNER) != 0) {
    return false;
  }
  r_normal = math::normalize(r_normal) * float(face->sense);
  r_origin = d3f(carrier->origin);
  return true;
}

/**
 * Make the surface of `nu_index` a plane patch that covers its faces and `extra`, in the plane
 * it is on and turned the same way, and put the coedges on it on the new patch: a side of the
 * old patch is an imprint on the new one. `extra` are coedges that move onto it.
 */
static bool grow_plane_patch(Curve *cu,
                             const int nu_index,
                             const float3 &plane_n,
                             const Span<CurveSheetEdge *> extra)
{
  Nurb *nu = nurb_at(cu, nu_index);
  if (nu == nullptr || !is_face_nurb(nu)) {
    return false;
  }
  /* The normal of the patch, dU x dV, from its corners: the new patch keeps it. */
  float3 p00, p10, p01;
  sheet_face_point(nu, 0.0f, 0.0f, p00);
  sheet_face_point(nu, 1.0f, 0.0f, p10);
  sheet_face_point(nu, 0.0f, 1.0f, p01);
  float3 n = math::normalize(math::cross(p10 - p00, p01 - p00));
  if (math::dot(n, plane_n) < 0.0f) {
    n = -plane_n;
  }
  else {
    n = plane_n;
  }
  const float3 ax = math::normalize(math::cross(n, fabsf(n.x) < 0.9f ? float3(1, 0, 0) : float3(0, 1, 0)));
  const float3 ay = math::cross(n, ax);
  Vector<CurveSheetEdge *> moving(extra);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetFace *face = face_by_id(cu, edge.face_id);
    if (face != nullptr && face->nu_index == nu_index && !moving.contains(&edge)) {
      moving.append(&edge);
    }
  }
  float2 lo(1.0e30f), hi(-1.0e30f);
  Vector<float3> pts;
  for (CurveSheetEdge *edge : moving) {
    if (!coedge_points(cu, edge, pts)) {
      return false;
    }
    for (const float3 &p : pts) {
      const float2 q(math::dot(p - p00, ax), math::dot(p - p00, ay));
      lo = math::min(lo, q);
      hi = math::max(hi, q);
    }
  }
  const float pad = std::max(0.02f * math::length(hi - lo), 4.0f * sheet_tol_of(cu));
  lo -= float2(pad);
  hi += float2(pad);
  const float2 size = hi - lo;
  Nurb *patch = ed_nurb_new_surface(2, 2, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
  if (patch == nullptr) {
    return false;
  }
  for (int j = 0; j < 2; j++) {
    for (int i = 0; i < 2; i++) {
      const float3 p = p00 + ax * (lo.x + size.x * float(i)) + ay * (lo.y + size.y * float(j));
      copy_v3_v3(patch->bp[j * 2 + i].vec, p);
    }
  }
  /* Swap the new control net into the surface; everything else about it stays. */
  std::swap(nu->bp, patch->bp);
  std::swap(nu->knotsu, patch->knotsu);
  std::swap(nu->knotsv, patch->knotsv);
  std::swap(nu->pntsu, patch->pntsu);
  std::swap(nu->pntsv, patch->pntsv);
  std::swap(nu->orderu, patch->orderu);
  std::swap(nu->orderv, patch->orderv);
  std::swap(nu->flagu, patch->flagu);
  std::swap(nu->flagv, patch->flagv);
  BKE_nurb_free(patch);
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  auto uv_of = [&](const float3 &p) {
    return float2((math::dot(p - p00, ax) - lo.x) / size.x, (math::dot(p - p00, ay) - lo.y) / size.y);
  };
  for (CurveSheetEdge *edge : moving) {
    edge->nu_index = nu_index;
    edge->side = -1;
    edge->surf_curve_id = 0;
    CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    const int slot = (curve != nullptr) ? curve_slot_of(curve, edge->edge_id) : -1;
    if (slot < 0) {
      continue;
    }
    Vector<float2> uv;
    for (int i = 0; i < curve->co_num; i++) {
      uv.append(uv_of(curve_co(curve, i)));
    }
    curve_set_slot(curve, slot, edge, uv, edge->reversed != 0);
  }
  return true;
}

/**
 * The coedges of a plane face as closed walks, from one end vertex to the next. The walk with
 * the largest area is its outline, the others are holes.
 */
static void face_rebuild_loops(Curve *cu, CurveSheetFace *face, const float3 &out_n)
{
  Vector<CurveSheetEdge *> edges;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face->face_id) {
      edges.append(&edge);
    }
  }
  Vector<bool> used(edges.size(), false);
  Vector<Vector<CurveSheetEdge *>> walks;
  for (int s = 0; s < edges.size(); s++) {
    if (used[s]) {
      continue;
    }
    Vector<CurveSheetEdge *> walk = {edges[s]};
    used[s] = true;
    int at = edges[s]->vert_b_id;
    while (at != edges[s]->vert_a_id) {
      int next = -1;
      for (int k = 0; k < edges.size() && next < 0; k++) {
        if (!used[k] && edges[k]->vert_a_id == at) {
          next = k;
        }
      }
      if (next < 0) {
        break;
      }
      used[next] = true;
      walk.append(edges[next]);
      at = edges[next]->vert_b_id;
    }
    walks.append(std::move(walk));
  }
  auto area_of = [&](const Vector<CurveSheetEdge *> &walk) {
    Vector<float3> poly, pts;
    for (const CurveSheetEdge *edge : walk) {
      if (coedge_points(cu, edge, pts)) {
        poly.extend(pts);
      }
    }
    float3 sum(0.0f);
    for (int i = 0; i < poly.size(); i++) {
      sum += math::cross(poly[i], poly[(i + 1) % poly.size()]);
    }
    return 0.5f * math::dot(sum, out_n);
  };
  /* On a plane the outline holds the holes, so it has the largest area. Which way it turns is
   * not known yet here: the sense of the faces is found again after the merge. */
  int outer = 0;
  float best = -1.0f;
  for (int w = 0; w < walks.size(); w++) {
    const float a = fabsf(area_of(walks[w]));
    if (a > best) {
      best = a;
      outer = w;
    }
  }
  for (CurveSheetLoop &loop_ref : listbase_typed<CurveSheetLoop>(cu->sheet_loops).items_mutable()) {
    if (loop_ref.face_id == face->face_id) {
      sheet_unlink(cu, &cu->sheet_loops, &loop_ref);
      MEM_freeN(&loop_ref);
    }
  }
  for (int w = 0; w < walks.size(); w++) {
    CurveSheetLoop *loop = MEM_callocN<CurveSheetLoop>("CurveSheetMergedLoop");
    loop->loop_id = sheet_id(cu);
    loop->face_id = face->face_id;
    loop->kind = (w == outer) ? CU_SHEET_LOOP_OUTER : CU_SHEET_LOOP_HOLE;
    BLI_addtail(&cu->sheet_loops, loop);
    int order = 0;
    for (CurveSheetEdge *edge : walks[w]) {
      edge->loop_id = loop->loop_id;
      edge->loop_order = order++;
    }
  }
}

/**
 * Faces next to each other on one plane that point the same way are one face: a boolean of
 * bodies with coplanar faces leaves the overlap and the rest of each as separate faces, and
 * the edges between them are flat, which a fillet cannot take and which make the corners of
 * the real edges around them meet too many faces. Returns how many faces went.
 */
static int merge_coplanar_faces(Object *ob, const int selected_edge, const bool same_carrier_only)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  sheet_curves_ensure(cu, sheet_sample_tol(cu));
  int merged = 0;
  bool again = true;
  while (again) {
    again = false;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (selected_edge != 0 && edge.edge_id != selected_edge &&
          edge.partner_edge_id != selected_edge)
      {
        continue;
      }
      CurveSheetEdge *partner = (edge.partner_edge_id != 0) ? edge_by_id(cu, edge.partner_edge_id) :
                                                              nullptr;
      CurveSheetFace *f1 = face_by_id(cu, edge.face_id);
      CurveSheetFace *f2 = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
      if (f1 == nullptr || f2 == nullptr || f1 == f2) {
        continue;
      }
      float3 n1, o1, n2, o2;
      if (!face_out_plane(cu, f1, n1, o1) || !face_out_plane(cu, f2, n2, o2) ||
          math::dot(n1, n2) < 1.0f - 1.0e-5f || fabsf(math::dot(o2 - o1, n1)) > tol)
      {
        continue;
      }
      if (same_carrier_only && f1->nu_index != f2->nu_index) {
        const CurveSheetCarrier *c1 = face_carrier(cu, f1);
        const CurveSheetCarrier *c2 = face_carrier(cu, f2);
        if (c1 == nullptr || c2 == nullptr || c1->kind != CU_SHEET_CARRIER_PLANE ||
            c2->kind != CU_SHEET_CARRIER_PLANE || (c1->flag & CU_SHEET_CARRIER_GUESSED) != 0 ||
            (c2->flag & CU_SHEET_CARRIER_GUESSED) != 0 ||
            math::dot(math::normalize(d3f(c1->normal)), math::normalize(d3f(c2->normal))) <
                1.0f - 1.0e-5f ||
            fabsf(math::dot(d3f(c2->origin) - d3f(c1->origin), n1)) > tol)
        {
          continue;
        }
      }
      /* Every edge between the two goes; the rest of the second face moves to the first. */
      Vector<CurveSheetEdge *> between, rest;
      for (CurveSheetEdge &e : cu->sheet_edges) {
        CurveSheetEdge *p = (e.partner_edge_id != 0) ? edge_by_id(cu, e.partner_edge_id) : nullptr;
        const bool f1_f2 = p != nullptr && ((e.face_id == f1->face_id && p->face_id == f2->face_id) ||
                                            (e.face_id == f2->face_id && p->face_id == f1->face_id));
        if (f1_f2) {
          between.append(&e);
        }
        else if (e.face_id == f2->face_id) {
          rest.append(&e);
        }
      }
      if (selected_edge != 0) {
        int shared_segments = 0;
        for (const CurveSheetEdge *e : between) {
          shared_segments += e->edge_id < e->partner_edge_id;
        }
        if (shared_segments != 1) {
          continue;
        }
      }
      if (f1->nu_index != f2->nu_index) {
        const float3 carrier_n = math::normalize(n1) * float(f1->sense);
        if (!grow_plane_patch(cu, f1->nu_index, carrier_n, rest)) {
          continue;
        }
      }
      for (CurveSheetEdge *e : between) {
        curve_release(cu, e);
        sheet_unlink(cu, &cu->sheet_edges, e);
        MEM_freeN(e);
      }
      const int gone = f2->face_id;
      /* An edge the second face brought this epoch had that face as its source. On the first
       * face, which is older, it keeps that source. */
      const SheetDeltaState *epoch = sheet_delta_of(cu);
      for (CurveSheetEdge *e : rest) {
        if (epoch != nullptr && !epoch->baseline.contains(e->edge_id)) {
          sheet_delta_link(cu, gone, e->edge_id, SREL_GENERATED);
        }
        e->face_id = f1->face_id;
        e->nu_index = f1->nu_index;
      }
      /* The second face goes into the first, which keeps its id; the edges between them go. */
      sheet_delta_link(cu, gone, f1->face_id, SREL_MERGED);
      for (CurveSheetLoop &loop_ref : listbase_typed<CurveSheetLoop>(cu->sheet_loops).items_mutable()) {
        if (loop_ref.face_id == gone) {
          sheet_unlink(cu, &cu->sheet_loops, &loop_ref);
          MEM_freeN(&loop_ref);
        }
      }
      sheet_unlink(cu, &cu->sheet_faces, f2);
      MEM_freeN(f2);
      face_rebuild_loops(cu, f1, n1);
      merged++;
      if (selected_edge != 0) {
        break;
      }
      again = true;
      break;
    }
  }
  if (merged == 0) {
    return 0;
  }
  if (selected_edge != 0) {
    return merged;
  }
  /* Vertices no edge uses any more go; one between two pieces of one edge joins them. */
  Set<int> used;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    used.add(edge.vert_a_id);
    used.add(edge.vert_b_id);
  }
  for (CurveSheetVertex &vert_ref : listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable()) {
    if (!used.contains(vert_ref.vert_id)) {
      sheet_unlink(cu, &cu->sheet_verts, &vert_ref);
      MEM_freeN(&vert_ref);
    }
  }
  bool joined = true;
  while (joined) {
    joined = false;
    for (const CurveSheetVertex &vert : cu->sheet_verts) {
      if (sheet_dissolve_vertex(cu, vert.vert_id)) {
        joined = true;
        break;
      }
    }
  }
  return merged;
}

/**
 * Join the two edges at `vert` into one when nothing else meets there and both run between
 * the same two faces, then drop the vertex. Returns false and changes nothing otherwise.
 */
static bool sheet_dissolve_vertex(Curve *cu, const int vert)
{
  Vector<CurveSheetEdge *> at;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.vert_a_id == vert || edge.vert_b_id == vert) {
      at.append(&edge);
    }
  }
  if (at.size() != 4) {
    return false;
  }
  /* c1 comes into the vertex and c2 leaves it on one face; d1 and d2 are their partners. */
  CurveSheetEdge *c1 = nullptr;
  for (CurveSheetEdge *edge : at) {
    if (edge->vert_b_id == vert && edge->vert_a_id != vert) {
      c1 = edge;
      break;
    }
  }
  if (c1 == nullptr) {
    return false;
  }
  CurveSheetEdge *c2 = nullptr;
  for (CurveSheetEdge *edge : at) {
    if (edge != c1 && edge->vert_a_id == vert && edge->loop_id == c1->loop_id) {
      c2 = edge;
    }
  }
  CurveSheetEdge *d1 = edge_by_id(cu, c1->partner_edge_id);
  CurveSheetEdge *d2 = (c2 != nullptr) ? edge_by_id(cu, c2->partner_edge_id) : nullptr;
  if (c2 == nullptr || d1 == nullptr || d2 == nullptr || d1->loop_id != d2->loop_id ||
      d1->vert_a_id != vert || d2->vert_b_id != vert || c1->nu_index != c2->nu_index ||
      d1->nu_index != d2->nu_index || c1->curve_id == 0 || c1->curve_id != d1->curve_id ||
      c2->curve_id == 0 || c2->curve_id != d2->curve_id)
  {
    return false;
  }
  Vector<float3> co;
  Vector<float2> uv_c, uv_d;
  for (CurveSheetEdge *c : {c1, c2}) {
    CurveSheetCurve *curve = curve_by_id(cu, c->curve_id);
    CurveSheetEdge *d = (c == c1) ? d1 : d2;
    Vector<float2> uc, ud;
    if (curve == nullptr || !coedge_uv(cu, c, uc) || !coedge_uv(cu, d, ud) ||
        uc.size() != curve->co_num || ud.size() != curve->co_num)
    {
      return false;
    }
    std::reverse(ud.begin(), ud.end());
    for (int i = (c == c1) ? 0 : 1; i < curve->co_num; i++) {
      const int k = c->reversed ? curve->co_num - 1 - i : i;
      co.append(curve_co(curve, k));
      uv_c.append(uc[i]);
      uv_d.append(ud[i]);
    }
  }
  const int v_from = c1->vert_a_id;
  const int v_to = c2->vert_b_id;
  /* The kinds of the two pieces, before their curves go. */
  CurveSheetCurve kind_1 = *curve_by_id(cu, c1->curve_id);
  CurveSheetCurve kind_2 = *curve_by_id(cu, c2->curve_id);
  kind_1.geometry = {nullptr, nullptr};
  kind_2.geometry = {nullptr, nullptr};
  BKE_nurbList_duplicate(&kind_1.geometry, &curve_by_id(cu, c1->curve_id)->geometry);
  BKE_nurbList_duplicate(&kind_2.geometry, &curve_by_id(cu, c2->curve_id)->geometry);
  BLI_SCOPED_DEFER([&]() {
    BKE_nurbList_free(&kind_1.geometry);
    BKE_nurbList_free(&kind_2.geometry);
  });
  /* c2 and d2 go into c1 and d1, which keep their ids, and the two curves into a new one. */
  sheet_delta_link(cu, c2->edge_id, c1->edge_id, SREL_MERGED);
  sheet_delta_link(cu, d2->edge_id, d1->edge_id, SREL_MERGED);
  curve_release(cu, c1);
  curve_release(cu, d1);
  curve_release(cu, c2);
  curve_release(cu, d2);
  sheet_unlink(cu, &cu->sheet_edges, c2);
  MEM_freeN(c2);
  sheet_unlink(cu, &cu->sheet_edges, d2);
  MEM_freeN(d2);
  for (CurveSheetEdge *c : {c1, d1}) {
    c->side = -1;
    c->t0 = 0.0f;
    c->t1 = 1.0f;
    c->surf_curve_id = 0;
  }
  c1->vert_b_id = v_to;
  d1->vert_a_id = v_to;
  CurveSheetCurve *curve = curve_new(cu, co);
  sheet_delta_link(cu, kind_1.curve_id, curve->curve_id, SREL_MERGED);
  sheet_delta_link(cu, kind_2.curve_id, curve->curve_id, SREL_MERGED);
  curve_set_slot(curve, 0, c1, uv_c, false);
  curve_set_slot(curve, 1, d1, uv_d, true);
  curve->vert_a_id = v_from;
  curve->vert_b_id = v_to;
  curve_kind_join(cu, curve, kind_1, kind_2);
  copy_v3_v3(c1->a, co.first());
  copy_v3_v3(c1->b, co.last());
  copy_v3_v3(d1->a, co.last());
  copy_v3_v3(d1->b, co.first());
  curve_measure(cu, curve);
  if (CurveSheetVertex *v = vert_by_id(cu, vert)) {
    sheet_unlink(cu, &cu->sheet_verts, v);
    MEM_freeN(v);
  }
  return true;
}
