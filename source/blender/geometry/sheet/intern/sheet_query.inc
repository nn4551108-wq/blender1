/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Read-only queries. Included after sheet_mass.inc to share its trimmed-face quadrature.
 * Legacy lookup / mass helpers take Curve * but only read it; the const_casts below are confined
 * to those helpers. In particular, never call ensure/sew/rebuild or topology logging here.
 */

namespace sheet_query {

Vector<int> resolve_refs(const Curve &body, const Span<CurveHistRef> refs, int &r_lost)
{
  Vector<int> result;
  r_lost = 0;
  for (const CurveHistRef &ref : refs) {
    Vector<int> ids;
    if (sheet_ref_resolve(const_cast<Curve *>(&body), ref, ids) == SREF_LOST) {
      r_lost++;
    }
    for (const int id : ids) {
      result.append_non_duplicates(id);
    }
  }
  return result;
}

static bool finite_transform(const float4x4 &matrix)
{
  for (int c = 0; c < 4; c++) {
    for (int r = 0; r < 4; r++) {
      if (!std::isfinite(matrix[c][r])) {
        return false;
      }
    }
  }
  return matrix[0][3] == 0.0f && matrix[1][3] == 0.0f && matrix[2][3] == 0.0f &&
         matrix[3][3] == 1.0f;
}

static double3 direction(const float4x4 &matrix, const double3 &v)
{
  double3 result;
  for (int i = 0; i < 3; i++) {
    result[i] = double(matrix[0][i]) * v.x + double(matrix[1][i]) * v.y +
                double(matrix[2][i]) * v.z;
  }
  return result;
}

static double similarity_scale(const float4x4 &matrix)
{
  if (!finite_transform(matrix) || !bke::sheet::transform_is_similarity(matrix)) {
    return 0.0;
  }
  return math::length(direction(matrix, double3(1.0, 0.0, 0.0)));
}

static Measure edge_length(const Curve &body, const CurveSheetEdge &edge, const float4x4 &matrix)
{
  Measure result;
  if (!finite_transform(matrix)) {
    return result;
  }
  Curve *legacy = const_cast<Curve *>(&body);
  const CurveSheetCurve *curve = curve_by_id(legacy, edge.curve_id);
  if (curve != nullptr && curve->co != nullptr && curve->co_num >= 2) {
    Vector<double3> points;
    for (int i = 0; i < curve->co_num; i++) {
      points.append(double3(curve_co(curve, i)));
    }
    if (edge.reversed) {
      std::reverse(points.begin(), points.end());
    }
    MassPiece piece;
    if (mass_exact_piece(legacy, &edge, curve, points, piece)) {
      const MassGauss &g = mass_gauss(16);
      for (int k = 0; k < piece.pieces; k++) {
        for (int q = 0; q < g.n; q++) {
          double3 p, dp;
          piece.curve((double(k) + g.x[q]) / piece.pieces, p, dp);
          result.value += g.w[q] * math::length(direction(matrix, dp)) / piece.pieces;
        }
      }
      result.sampled = (curve->curve_flag & CU_SHEET_CURVE_FLAG_GUESSED) != 0;
      result.valid = std::isfinite(result.value) && result.value >= 0.0;
      return result;
    }
  }
  /* A carrier side retains its parameter range, including closed sides and split spans. */
  if (edge.side >= 0) {
    const Nurb *nu = nurb_at(legacy, edge.nu_index);
    if (nu != nullptr && is_face_nurb(nu)) {
      const bool full = edge.t0 == 0.0f && edge.t1 == 0.0f;
      float u0, v0, u1, v1;
      side_uv_at(edge.side, full ? 0.0f : edge.t0, u0, v0);
      side_uv_at(edge.side, full ? 1.0f : edge.t1, u1, v1);
      MassFace face;
      if (!face.init(nu, 1.0, double3(0.0))) {
        return result;
      }
      const MassGauss &g = mass_gauss(16);
      /* Integrate separately on each knot span, including nonuniform and repeated knots. */
      const int axis = u0 == u1 ? 1 : 0;
      Vector<double> cuts;
      face.cuts(axis, axis == 0 ? u0 : v0, axis == 0 ? u1 : v1, cuts);
      const double from = axis == 0 ? u0 : v0;
      const double extent = axis == 0 ? u1 - u0 : v1 - v0;
      if (extent == 0.0) {
        return {};
      }
      for (int k = 0; k + 1 < cuts.size(); k++) {
        const double width = cuts[k + 1] - cuts[k];
        for (int q = 0; q < g.n; q++) {
          const double t = (cuts[k] + width * g.x[q] - from) / extent;
          double3 p, du, dv;
          if (!face.eval(u0 + (u1 - u0) * t, v0 + (v1 - v0) * t, p, du, dv)) {
            return {};
          }
          result.value += g.w[q] *
                          math::length(direction(matrix, du * (u1 - u0) + dv * (v1 - v0))) /
                          std::abs(extent) * width;
        }
      }
      result.valid = std::isfinite(result.value) && result.value >= 0.0;
      return result;
    }
  }
  /* Unknown intersection curves are measured as stored polylines, explicitly flagged. */
  if (curve != nullptr && curve->co != nullptr && curve->co_num >= 2) {
    for (int i = 0; i + 1 < curve->co_num; i++) {
      result.value += math::length(
          direction(matrix, double3(curve_co(curve, i + 1)) - double3(curve_co(curve, i))));
    }
    result.sampled = true;
    result.valid = std::isfinite(result.value) && result.value >= 0.0;
  }
  return result;
}

static Measure face_area(const Curve &body, const CurveSheetFace &face, const double scale)
{
  if (!(scale > 0.0)) {
    return {};
  }
  Curve *legacy = const_cast<Curve *>(&body);
  const Nurb *nu = nurb_at(legacy, face.nu_index);
  MassFace mf;
  if (nu == nullptr || !mf.init(nu, face.sense < 0 ? -1.0 : 1.0, double3(0.0))) {
    return {};
  }
  Vector<MassLoop> chains;
  const char *why = nullptr;
  double part[MASS_N] = {};
  int sampled = 0;
  if (!mass_face_chains(legacy, face, mf, chains, why) ||
      !(chains.is_empty() ? mf.whole(part) : mass_face_trimmed(mf, chains, part, sampled, why)))
  {
    return {};
  }
  const double area = part[1] * scale * scale;
  return {area, std::isfinite(area) && area > 0.0, sampled > 0};
}

Topology topology(const Curve &body,
                  const float4x4 &to_space,
                  const bool measure_edges,
                  const bool measure_faces)
{
  Topology result;
  Curve *legacy = const_cast<Curve *>(&body);
  Map<int, const CurveSheetEdge *> coedges;
  for (const CurveSheetEdge &edge : body.sheet_edges) {
    coedges.add(edge.edge_id, &edge);
  }
  Set<int> visited;
  Set<int> used_vertices;
  for (const CurveSheetEdge &edge : body.sheet_edges) {
    used_vertices.add(edge.vert_a_id);
    used_vertices.add(edge.vert_b_id);
    if (!visited.add(edge.edge_id)) {
      continue;
    }
    const CurveSheetEdge *partner = coedges.lookup_default(edge.partner_edge_id, nullptr);
    /* A stale one-way reference is not a shared edge. Never merge merely by curve_id. */
    if (partner != nullptr && (partner == &edge || partner->partner_edge_id != edge.edge_id)) {
      partner = nullptr;
    }
    Edge item;
    item.id = edge.edge_id;
    item.vertex_a = edge.vert_a_id;
    item.vertex_b = edge.vert_b_id;
    item.face_a = edge.face_id;
    /* Match the kernel's closed-body test: a collapsed pole has no face across it, but
     * does not bound a hole. Equal endpoint IDs alone are not sufficient: a full circle
     * also returns to its start and must remain a boundary when unpaired. */
    const CurveSheetCurve *curve = curve_by_id(legacy, edge.curve_id);
    const bool collapsed_pole = edge.partner_edge_id == 0 && edge.vert_a_id != 0 &&
                                edge.vert_a_id == edge.vert_b_id && curve != nullptr &&
                                curve->co != nullptr && curve->co_num >= 2 &&
                                curve_length(curve) <= sheet_tol_of(legacy) * 0.5f;
    item.boundary = partner == nullptr && !collapsed_pole;
    if (partner != nullptr) {
      visited.add(partner->edge_id);
      item.partner_id = partner->edge_id;
      item.face_b = partner->face_id;
      item.seam = edge.face_id == partner->face_id;
    }
    if (measure_edges) {
      item.length = edge_length(body, edge, to_space);
    }
    result.edges.append(item);
  }
  const double scale = measure_faces ? similarity_scale(to_space) : 0.0;
  for (const CurveSheetFace &face : body.sheet_faces) {
    result.faces.append({face.face_id, measure_faces ? face_area(body, face, scale) : Measure()});
  }
  for (const CurveSheetVertex &vertex : body.sheet_verts) {
    /* Retired vertices can remain in storage after editing, but are not current topology. */
    if (used_vertices.contains(vertex.vert_id)) {
      result.vertices.append(
          {vertex.vert_id, direction(to_space, double3(vertex.p)) + double3(to_space.location())});
    }
  }
  return result;
}

Mass mass(const Curve &body, const float4x4 &to_space)
{
  Mass result;
  result.closed = body.sheet_kind == CU_SHEET_KIND_SOLID;
  for (const Edge &edge : topology(body, to_space, false, false).edges) {
    result.closed &= !edge.boundary;
  }
  const double scale = similarity_scale(to_space);
  if (!(scale > 0.0)) {
    return result;
  }
  SheetMass measured;
  if (!sheet_mass_compute(const_cast<Curve *>(&body), measured) || measured.faces == 0) {
    return result;
  }
  const bool sampled = measured.sampled_faces > 0;
  const double area = measured.area * scale * scale;
  result.area = {area, std::isfinite(area) && area > 0.0, sampled};
  if (result.area.valid && measured.area_centroid_valid) {
    const double3 local(
        measured.area_centroid[0], measured.area_centroid[1], measured.area_centroid[2]);
    result.area_centroid = direction(to_space, local) + double3(to_space.location());
    result.area_centroid_valid = std::isfinite(result.area_centroid.x) &&
                                 std::isfinite(result.area_centroid.y) &&
                                 std::isfinite(result.area_centroid.z);
  }
  /* An advertised solid with a nondegenerate unpaired edge is not a valid closed volume. Seams
   * omitted from topology need no invented boundary edges. */
  const double volume = std::abs(measured.volume) * scale * scale * scale;
  result.volume = {result.closed ? volume : 0.0,
                   result.closed && std::isfinite(volume) && volume > 0.0,
                   sampled};
  if (result.volume.valid) {
    const double3 local(measured.centroid[0], measured.centroid[1], measured.centroid[2]);
    result.centroid = direction(to_space, local) + double3(to_space.location());
    result.centroid_valid = std::isfinite(result.centroid.x) && std::isfinite(result.centroid.y) &&
                            std::isfinite(result.centroid.z);
  }
  return result;
}

Nurb *edge_curve(const Curve &body, const int edge_id, int &r_kind, bool &r_sampled)
{
  Curve *legacy = const_cast<Curve *>(&body);
  const CurveSheetEdge *edge = edge_by_id(legacy, edge_id);
  if (!edge)
    return nullptr;
  ExtractKind kind = EXTRACT_FIT;
  Nurb *curve = sheet_edge_curve(legacy, edge, &kind);
  const CurveSheetCurve *stored = curve_by_id(legacy, edge->curve_id);
  r_kind = int(kind);
  r_sampled = kind == EXTRACT_FIT ||
              (stored && (stored->curve_flag & CU_SHEET_CURVE_FLAG_GUESSED));
  return curve;
}

Curve *extract_faces(const Curve &body, const Span<int> ids, std::string &r_error)
{
  if (ids.is_empty())
    return nullptr;
  for (const int id : ids) {
    if (!face_by_id(const_cast<Curve *>(&body), id)) {
      r_error = "A selected face is not on this body";
      return nullptr;
    }
  }
  Curve *copy = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &body.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
  sheet_op::Body target;
  target.cu = copy;
  sheet_op::Context context;
  context.in_node = true;
  const sheet_op::Result result = sheet_op::run(
      target, context, [&](Object *host, sheet_op::Result &r) {
        ed_sheet_keep_faces(host, ids);
        r.ok = !BLI_listbase_is_empty(&copy->sheet_faces);
      });
  if (!result.ok) {
    r_error = result.why.empty() ? "The selected faces could not be extracted" : result.why;
    BKE_id_free(nullptr, copy);
    return nullptr;
  }
  return copy;
}

bool face_edit_supported(const Curve &body,
                         const int face_id,
                         const bool moving,
                         std::string &r_error)
{
  Curve *cu = const_cast<Curve *>(&body);
  CurveSheetFace *face = face_by_id(cu, face_id);
  if (!face || !nurb_at(cu, face->nu_index)) {
    r_error = "The face has no surface";
    return false;
  }
  const float flat = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  float3 normal;
  const bool planar = face_plane(cu, face, flat, normal);
  if (moving && !planar) {
    r_error = "Move Face requires a planar face";
    return false;
  }
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    if (moving) {
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id == face_id && edge.partner_edge_id != 0) {
          r_error = "Move Face on an open sheet requires an isolated face";
          return false;
        }
      }
    }
    return true;
  }
  if (!planar) {
    const CurveSheetCarrier *carrier = face_carrier(cu, face);
    if (!carrier || carrier->kind != CU_SHEET_CARRIER_CYLINDER) {
      r_error = "Push Face supports planar faces and cylinders on solids";
      return false;
    }
    return true;
  }
  if (moving || face_neighbors_coplanar(cu, face, flat)) {
    return true;
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetFace *neighbor = partner ? face_by_id(cu, partner->face_id) : nullptr;
    if (!neighbor || !face_runs_along(cu, neighbor, normal, flat)) {
      r_error = "The neighboring faces cannot follow this normal pull";
      return false;
    }
  }
  return true;
}

static Vector<bke::sheet::FaceChartLoop> bke_face_chart(const Curve &body, const int face_id)
{
  Curve *cu = const_cast<Curve *>(&body);
  const CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = face ? nurb_at(cu, face->nu_index) : nullptr;
  Vector<bke::sheet::FaceChartLoop> result;
  if (!nu) {
    return result;
  }
  auto append = [&](const Vector<float> &uv, const bool hole) {
    bke::sheet::FaceChartLoop loop;
    loop.hole = hole;
    for (int i = 0; i + 1 < uv.size(); i += 2) {
      const float2 p(uv[i], uv[i + 1]);
      if (loop.uv.is_empty() || math::distance_squared(loop.uv.last(), p) > 1e-14f) {
        loop.uv.append(p);
      }
    }
    if (loop.uv.size() > 2 && math::distance_squared(loop.uv.first(), loop.uv.last()) < 1e-12f) {
      loop.uv.remove_last();
    }
    if (loop.uv.size() >= 3) {
      result.append(std::move(loop));
    }
  };
  Vector<Vector<float>> bands;
  if (sheet_periodic_band_outlines(cu, nu, face_id, bands)) {
    for (const Vector<float> &uv : bands) {
      append(uv, false);
    }
    return result;
  }
  bool whole = false;
  const Vector<Vector<float>> outlines = carrier_outline(cu, nu, {face_id}, &whole);
  const int outer = outer_loop_id(cu, face_id);
  bool sides_only = outer != 0;
  for (const CurveSheetEdge *edge : edges_of_loop(cu, outer)) {
    sides_only &= edge->side >= 0;
  }
  if (whole || sides_only) {
    append({0, 0, 1, 0, 1, 1, 0, 1}, false);
  }
  else {
    for (const Vector<float> &uv : outlines) {
      append(uv, false);
    }
  }
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id == face_id && loop.kind == CU_SHEET_LOOP_HOLE &&
        !loop_is_periodic_rim(cu, nu, loop.loop_id))
    {
      Vector<float> uv;
      loop_to_uv(cu, nu, loop.loop_id, uv);
      append(uv, true);
    }
  }
  return result;
}

/** A body may have an outer shell and several disconnected cavity shells. */
Vector<Vector<int>> bodies(const Curve &body)
{
  Curve *cu = const_cast<Curve *>(&body);
  Vector<Vector<int>> shells;
  Map<int, int> shell_of;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (shell_of.contains(face.face_id)) {
      continue;
    }
    const int index = shells.size();
    Vector<int> component = {face.face_id};
    shell_of.add(face.face_id, index);
    for (int next = 0; next < component.size(); next++) {
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        const CurveSheetEdge *partner = edge.partner_edge_id ?
                                            edge_by_id(cu, edge.partner_edge_id) :
                                            nullptr;
        if (edge.face_id == component[next] && partner && !shell_of.contains(partner->face_id)) {
          component.append(partner->face_id);
          shell_of.add(partner->face_id, index);
        }
      }
    }
    shells.append(std::move(component));
  }
  if (shells.size() < 2) {
    return shells;
  }
  Vector<Curve *> copies;
  Vector<sheet_query::Mass> masses;
  Vector<float3> samples;
  for (const Vector<int> &shell : shells) {
    std::string error;
    Curve *copy = sheet_query::extract_faces(*cu, shell, error);
    copies.append(copy);
    masses.append(copy ? sheet_query::mass(*copy, float4x4::identity()) : sheet_query::Mass{});
    float3 point(0.0f);
    face_inside_point_scan(cu, shell.first(), point);
    samples.append(point);
  }
  Vector<int> parents(shells.size(), -1);
  for (const int child : shells.index_range()) {
    if (!masses[child].closed) {
      continue;
    }
    double nearest = DBL_MAX;
    for (const int outer : shells.index_range()) {
      if (outer == child || !copies[outer] || !masses[outer].closed ||
          !masses[outer].volume.valid || !masses[child].volume.valid ||
          std::abs(masses[outer].volume.value) <= std::abs(masses[child].volume.value))
      {
        continue;
      }
      const auto contains = sheet_query::contains_point(
          *copies[outer], float4x4::identity(), double3(samples[child]), sheet_tol_of(cu));
      if (contains.valid && contains.inside && !contains.on_boundary &&
          std::abs(masses[outer].volume.value) < nearest)
      {
        nearest = std::abs(masses[outer].volume.value);
        parents[child] = outer;
      }
    }
  }
  auto body_of = [&](int shell) {
    int depth = 0;
    for (int p = parents[shell]; p != -1; p = parents[p]) {
      depth++;
    }
    return depth % 2 ? parents[shell] : shell;
  };
  Vector<Vector<int>> result;
  Map<int, int> groups;
  for (const int i : shells.index_range()) {
    const int root = body_of(i);
    const int group = groups.lookup_or_add_cb(root, [&]() {
      result.append(Vector<int>{});
      return int(result.size() - 1);
    });
    result[group].extend(shells[i]);
    if (copies[i]) {
      BKE_id_free(nullptr, copies[i]);
    }
  }
  return result;
}

Nurb *curve_interval(
    const Nurb &curve, double start, double end, const bool normalized, std::string &error)
{
  if (curve.type != CU_NURBS || !curve.knotsu || !curve.bp || curve.pntsv > 1 ||
      !std::isfinite(start) || !std::isfinite(end))
  {
    error = "Exact trimming requires a rational NURBS curve with valid knots";
    return nullptr;
  }
  const double lo = curve.knotsu[curve.orderu - 1];
  const double hi = curve.knotsu[KNOTSU(&curve) - curve.orderu];
  if (normalized) {
    start = lo + (hi - lo) * start;
    end = lo + (hi - lo) * end;
  }
  const bool reverse = end < start;
  if (reverse) {
    std::swap(start, end);
  }
  const double period = hi - lo;
  const bool cyclic = (curve.flagu & CU_NURB_CYCLIC) != 0;
  if (!(period > 0.0 && end > start) || (!cyclic && !(start >= lo && end <= hi)) ||
      (cyclic && end - start > period * (1.0 + 1.0e-7)))
  {
    error = "Trim requires a nonempty interval within one curve traversal";
    return nullptr;
  }
  if (!cyclic) {
    Nurb *result = extract_curve_part(&curve, start, end);
    if (result != nullptr && reverse) {
      extract_curve_reverse(result);
    }
    return result;
  }
  const double shift = std::floor((start - lo) / period) * period;
  start -= shift;
  end -= shift;
  /* Expand the implicit wrapped control points. Knot count is unchanged. */
  Nurb *unrolled = BKE_nurb_duplicate(&curve);
  MEM_SAFE_FREE(unrolled->bp);
  const int cycles = end > hi ? 2 : 1;
  const int count = cycles * curve.pntsu + curve.orderu - 1;
  unrolled->bp = MEM_calloc_arrayN<BPoint>(count, __func__);
  for (int i = 0; i < count; i++) {
    unrolled->bp[i] = curve.bp[i % curve.pntsu];
  }
  unrolled->pntsu = count;
  unrolled->flagu = CU_NURB_CUSTOM;
  MEM_SAFE_FREE(unrolled->knotsu);
  unrolled->knotsu = MEM_calloc_arrayN<float>(KNOTSU(unrolled), __func__);
  for (int i = 0; i < KNOTSU(unrolled); i++) {
    unrolled->knotsu[i] = float(double(curve.knotsu[i % curve.pntsu]) +
                                double(i / curve.pntsu) * period);
  }
  Nurb *result = extract_curve_part(unrolled, start, end);
  BKE_nurb_free(unrolled);
  if (!result) {
    error = "The exact interval could not be extracted";
  }
  else if (reverse) {
    extract_curve_reverse(result);
  }
  return result;
}

bool split_face(const Curve &body,
                const int face_id,
                const Span<Vector<float3>> cuts,
                const Span<bool> closed,
                const double2 keep_uv,
                const double tolerance,
                Curve *&kept,
                Curve *&remainder,
                std::string &error,
                int *r_coincident_cutters)
{
  kept = remainder = nullptr;
  if (r_coincident_cutters) {
    *r_coincident_cutters = 0;
  }
  const CurveSheetFace *source = face_by_id(const_cast<Curve *>(&body), face_id);
  if (!source || cuts.is_empty() || cuts.size() != closed.size() ||
      !(tolerance > 0 && std::isfinite(tolerance)) ||
      !evaluate_face(body, face_id, float4x4::identity(), keep_uv).valid)
  {
    error = "Split needs a retained face, cuts, positive tolerance and an interior keep UV";
    return false;
  }
  /* Validate every cut before the first mutation. Numerical projection never silently replaces
   * a distant or out-of-trim curve with a different boundary. */
  for (const auto &cut : cuts) {
    if (cut.size() < 2) {
      error = "A cut has fewer than two points";
      return false;
    }
    for (const auto &p : cut) {
      const auto nearest = closest_point(
          body, float4x4::identity(), double3(p), tolerance, face_id);
      if (!nearest.valid || nearest.distance > tolerance) {
        error = "A cut leaves the retained face or exceeds the projection tolerance";
        return false;
      }
    }
  }
  auto on_boundary = [&](const float3 &p) {
    for (const CurveSheetEdge &edge : body.sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      const auto *curve = curve_by_id(const_cast<Curve *>(&body), edge.curve_id);
      int segment = 0;
      float t = 0;
      const float gap = curve && curve->co && curve->co_num >= 2 ?
                            curve_closest(curve, p, segment, t) :
                            seg_param(edge.a, edge.b, p, &t);
      if (gap <= tolerance * .125) {
        return true;
      }
    }
    return false;
  };
  Vector<int> active_cuts;
  for (const int i : cuts.index_range()) {
    const auto &cut = cuts[i];
    bool coincident = true;
    for (const int j : cut.index_range()) {
      if (!on_boundary(cut[j]) || ((closed[i] || j + 1 < cut.size()) &&
                                   !on_boundary((cut[j] + cut[(j + 1) % cut.size()]) * .5f)))
      {
        coincident = false;
        break;
      }
    }
    if (coincident) {
      if (r_coincident_cutters) {
        (*r_coincident_cutters)++;
      }
    }
    else {
      active_cuts.append(i);
    }
  }
  if (active_cuts.is_empty()) {
    error =
        "All cutters coincide with existing face boundaries; there is no distinct split region";
    return false;
  }
  Curve *copy = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &body.id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
  sheet_op::Body target;
  target.cu = copy;
  sheet_op::Context context;
  context.in_node = true;
  const int carrier = source->nu_index;
  Set<int> untouched_faces;
  for (const CurveSheetFace &face : body.sheet_faces) {
    if (face.face_id != face_id) {
      untouched_faces.add(face.face_id);
    }
  }
  const auto result = sheet_op::run(target, context, [&](Object *host, sheet_op::Result &r) {
    /* Two open cuts can connect an outer loop to a hole without either one
     * separating the face alone. Arrange the entire set before installing topology. */
    Vector<LoopCut> open_cuts;
    for (const int i : active_cuts) {
      if (closed[i]) {
        continue;
      }
      LoopCut cut;
      for (const float3 &p : cuts[i]) {
        cut.pts.extend({p.x, p.y, p.z});
      }
      open_cuts.append(std::move(cut));
    }
    if (!open_cuts.is_empty()) {
      bool rejected = false;
      if (!imprint_loop_cuts(host, face_id, open_cuts, &rejected, nullptr, true)) {
        r.why =
            "The open cut arrangement could not split the retained face; the whole operation was "
            "rolled back";
        return;
      }
    }
    for (const int i : active_cuts) {
      if (!closed[i]) {
        continue;
      }
      Vector<float> points;
      for (const float3 &p : cuts[i]) {
        points.extend({p.x, p.y, p.z});
      }
      if (!imprint_on_nu(host, carrier, points, closed[i], {}, {}, nullptr, {})) {
        r.why = "The cut could not split the retained face; the whole operation was rolled back";
        return;
      }
    }
    r.ok = sheet_validate(host, "node.split_face");
    if (!r.ok) {
      r.why = "Split topology validation failed";
    }
  });
  if (!result.ok) {
    error = result.why;
    BKE_id_free(nullptr, copy);
    return false;
  }
  Vector<int> first, second;
  int contains_seed = 0;
  for (const CurveSheetFace &face : copy->sheet_faces) {
    if (untouched_faces.contains(face.face_id)) {
      first.append(face.face_id);
      continue;
    }
    if (evaluate_face(*copy, face.face_id, float4x4::identity(), keep_uv).valid) {
      first.append(face.face_id);
      contains_seed++;
    }
    else {
      second.append(face.face_id);
    }
  }
  if (contains_seed != 1 || second.is_empty()) {
    error = "Cut did not separate the face, or keep UV lies on an ambiguous split boundary";
    BKE_id_free(nullptr, copy);
    return false;
  }
  kept = extract_faces(*copy, first, error);
  remainder = extract_faces(*copy, second, error);
  BKE_id_free(nullptr, copy);
  if (!kept || !remainder) {
    if (kept) {
      BKE_id_free(nullptr, kept);
    }
    if (remainder) {
      BKE_id_free(nullptr, remainder);
    }
    kept = remainder = nullptr;
    return false;
  }
  return true;
}

}  // namespace sheet_query

Vector<bke::sheet::FaceChartLoop> bke::sheet::face_chart(const Curve &curve, const int face_id)
{
  return sheet_query::bke_face_chart(curve, face_id);
}

Vector<Vector<int>> bke::sheet::bodies(const Curve &curve)
{
  return sheet_query::bodies(curve);
}
