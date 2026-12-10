/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The local operations as pure functions (GN2 of memo/geometry_nodes_port_plan.md): offset,
 * pull and move, draft, shell and thicken, extend, the geometric delete-face, the mirror, and the
 * sheet patch.
 * The frame (#sheet_op::Call, #sheet_op::Result) is in `sheet_op.inc`.
 * Part of sheet_kernel.cc; included after it.
 */

namespace sheet_op {

/** The faces `refs` name, all of them: false (with `r.lost_refs`) when one is gone. */
static bool resolve_all(Curve *cu, const Span<CurveHistRef> refs, Vector<int> &r_ids, Result &r)
{
  r.lost_refs = resolve(cu, refs, r_ids);
  return r.lost_refs == 0 && !r_ids.is_empty();
}

Vector<CurveHistRef> step_refs(const CurveHistStep &step)
{
  Vector<CurveHistRef> refs;
  for (const CurveHistRef &ref : listbase_typed<CurveHistRef>(step.refs)) {
    refs.append(ref);
  }
  return refs;
}

OffsetParams offset_params_from_step(const CurveHistStep &step, const float distance)
{
  OffsetParams p;
  p.distance = distance;
  p.with_tangent = step.param_operation != 0;
  p.radius_grows = (step.flag & CU_HIST_OFFSET_OUTWARD) == 0;
  return p;
}

/** Move the faces `refs` name by the distance; on failure the body is as it was. */
Result offset(Body &body,
                     const Span<CurveHistRef> refs,
                     const OffsetParams &p,
                     const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  Vector<int> faces;
  if (!resolve_all(body.cu, refs, faces, r)) {
    r.why = "the offset face is gone";
    call.finish(r);
    return r;
  }
  const char *why = "Offset failed";
  r.ok = sheet_offset_faces(
      host, faces, p.distance, p.with_tangent, &why, p.radius_grows, p.face_distances);
  if (!r.ok) {
    r.why = why;
  }
  call.finish(r);
  return r;
}

PullParams pull_params_from_step(const CurveHistStep &step, const float distance)
{
  PullParams p;
  p.distance = distance;
  const float3 dir(step.extrude_dir);
  if (step.param_operation == 1 && math::length_squared(dir) > 1.0e-12f) {
    p.move_dir = dir;
  }
  return p;
}

/**
 * Pull the face `refs` names first (or with no references, the face `face_id`) along its normal,
 * or move it within its plane. On failure the body is as it was.
 */
Result pull(Body &body,
                   const Span<CurveHistRef> refs,
                   const int face_id,
                   const PullParams &p,
                   const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  Vector<int> faces;
  if (!refs.is_empty()) {
    if (!resolve_all(body.cu, refs, faces, r)) {
      r.why = "the pulled face is gone";
      call.finish(r);
      return r;
    }
  }
  else if (face_id != 0) {
    if (face_by_id(body.cu, face_id) == nullptr) {
      r.why = "The face id is not on the body";
      call.finish(r);
      return r;
    }
    faces.append(face_id);
  }
  if (faces.is_empty()) {
    r.why = "No face to pull";
    call.finish(r);
    return r;
  }
  const char *why = "Pull failed";
  const bool moved = math::length_squared(p.move_dir) > 1.0e-12f;
  r.ok = moved ? sheet_move_apply(host, faces[0], p.move_dir, p.distance, &why) :
                 sheet_pull_apply(host, faces[0], p.distance, &why);
  if (!r.ok) {
    r.why = why;
  }
  call.finish(r);
  return r;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Draft (#CU_HIST_SHEET_DRAFT)
 * \{ */

/**
 * Tilt the faces `refs` names after the first by `angle` about where they meet the first, the
 * neutral face. The tilted faces keep their tags as drafted faces. On failure the body is as it
 * was.
 */
Result draft(Body &body,
             const Span<CurveHistRef> refs,
             const float angle,
             const Context &ctx,
             const Span<std::pair<int, float>> face_angles)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  Vector<int> faces;
  if (!resolve_all(body.cu, refs, faces, r) || faces.size() < 2) {
    r.why = "the drafted face is gone";
    call.finish(r);
    return r;
  }
  const int neutral = faces[0];
  faces.remove(0);
  const char *why = "Draft failed";
  if (!sheet_draft_faces(host, faces, neutral, angle, &why, nullptr, face_angles)) {
    r.why = why;
    call.finish(r);
    return r;
  }
  /* The same role as the operator gave them, and the epoch closed as it closes there, so the
   * steps after this one find these faces by the tags they were recorded with. */
  Curve *cu = id_cast<Curve *>(host->data);
  for (const int id : faces) {
    if (face_by_id(cu, id) != nullptr) {
      sheet_delta_link(cu, id, id, SREL_MODIFIED, SROLE_DRAFT);
    }
  }
  sheet_validate(host, "draft.commit");
  r.ok = true;
  call.finish(r);
  return r;
}

/**
 * Thicken a sheet into a solid, hollow it, or shell a solid: open at the face `refs` names, or
 * closed. On failure the body is as it was.
 */
Result shell(Body &body,
             const Span<CurveHistRef> refs,
             const ShellParams &parameters,
             const Context &ctx)
{
  ShellParams p = parameters;
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  if (!p.face_thicknesses.is_empty()) {
    Vector<int> openings;
    if (p.mode == 1 && !resolve_all(body.cu, refs, openings, r)) {
      call.finish(r);
      return r;
    }
    bool uniform = true;
    float thickness = p.thickness;
    bool first = true;
    for (const auto &[id, value] : p.face_thicknesses) {
      if (openings.contains(id)) {
        continue;
      }
      if (!(value > 0 && std::isfinite(value)) || !face_by_id(body.cu, id)) {
        r.why = "Every shell wall needs a finite positive thickness on an input face";
        call.finish(r);
        return r;
      }
      if (first) {
        thickness = value;
        first = false;
      }
      uniform &= std::abs(value - thickness) <= 1e-7f * std::max(1.0f, thickness);
    }
    if (!uniform) {
      if (!ELEM(p.mode, 1, 2, 3)) {
        r.why = "Different face thicknesses require Shell or Hollow mode";
      }
      else {
        const char *why =
            "Different face thicknesses require planar polygons or a full capped "
            "cylinder/cone; arbitrary freeform shells are unsupported";
        int status = sheet_shell_analytic_faces(
            host, openings, thickness, p.face_thicknesses, &why);
        if (status == 0) {
          status = sheet_shell_planar_faces(host, openings, thickness, p.face_thicknesses, &why);
        }
        r.ok = status > 0;
        r.why = r.ok ? "" : why;
      }
      if (r.ok) {
        sheet_validate(host, p.mode == 2 ? "hollow.commit" : "shell.commit");
      }
      call.finish(r);
      return r;
    }
    p.thickness = thickness;
    p.face_thicknesses.clear();
  }
  if (ELEM(p.mode, 1, 3)) {
    const char *why = "Shell failed";
    const bool closed = p.mode == 3;
    Vector<int> faces;
    if (!closed && !resolve_all(body.cu, refs, faces, r)) {
      call.finish(r);
      return r;
    }
    if (closed || faces.size() == 1) {
      r.ok = sheet_shell_body(host, closed ? 0 : faces[0], p.thickness, &why);
    }
    else {
      int status = sheet_shell_analytic_faces(host, faces, p.thickness, {}, &why);
      if (status == 0) {
        status = sheet_shell_planar_faces(host, faces, p.thickness, {}, &why);
      }
      r.ok = status > 0;
    }
    if (!r.ok) {
      r.why = why;
    }
  }
  else {
    int made = 0;
    const char *why = "Thicken failed";
    r.ok = sheet_thicken_body(host, p.thickness, p.mode == 2, &made, &why);
    if (!r.ok) {
      r.why = why;
    }
  }
  /* The kernel's forced checks only read the topology. Close its delta epoch as the live
   * operators do, so new cavity faces, edges and vertices keep their tags on cold replay. */
  if (r.ok) {
    sheet_validate(host,
                   p.mode == 0 ? "thicken.commit" :
                   p.mode == 2 ? "hollow.commit" : "shell.commit");
  }
  call.finish(r);
  return r;
}

ExtendParams extend_params_from_step(const CurveHistStep &step, const float distance)
{
  ExtendParams p;
  p.distance = distance;
  /* A step from before A4 kept the side in its first reference. */
  p.side_plus_one = step.sheet_extend_side;
  if (p.side_plus_one == 0) {
    for (const CurveHistRef &item : listbase_typed<CurveHistRef>(step.refs)) {
      p.side_plus_one = item._pad;
      break;
    }
  }
  return p;
}

/** Move the side of the face that the laminar edge `refs` names is on, by the distance. */
Result extend(Body &body, const Span<CurveHistRef> refs, const ExtendParams &p, const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Curve *cu = body.cu;
  Result r;
  Vector<int> edges;
  bool tagged = false;
  for (const CurveHistRef &ref : refs) {
    tagged |= sheet_ref_has_source(ref, 0) || sheet_ref_has_source(ref, 1);
  }
  /* Old histories only recorded an edge number and the patch side. Rebuilding a sheet can
   * reuse that number for a different side, so the recorded side takes priority over an
   * untagged number. Real source references still take priority over the side fallback. */
  const bool resolved = resolve_all(cu, refs, edges, r);
  if (p.side_plus_one > 0 && (!tagged || !resolved || edges.size() != 1)) {
    edges.clear();
    for (const CurveSheetEdge &it : cu->sheet_edges) {
      if (it.partner_edge_id == 0 && it.side == p.side_plus_one - 1) {
        edges.append(it.edge_id);
        r.lost_refs = 0;
        break;
      }
    }
  }
  else if (!resolved || edges.size() != 1) {
    edges.clear();
  }
  r.why = "the extended edge is gone";
  if (edges.is_empty()) {
    call.finish(r);
    return r;
  }
  CurveSheetEdge *edge = edge_by_id(cu, edges[0]);
  /* The side is checked, not trusted (#15 of the side audit, memo/local_edit_core_plan.md): an
   * edge no longer on a side of its patch cannot be moved with it. */
  if (edge == nullptr || nurb_at(cu, edge->nu_index) == nullptr || edge->side < 0 ||
      !coedge_side_uv_holds(cu, edge))
  {
    call.finish(r);
    return r;
  }
  sheet_extend_side(host, edge, p.distance);
  r.ok = true;
  r.why.clear();
  call.finish(r);
  return r;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Geometric delete-face (#CU_HIST_SHEET_DELETE_FACE naming no feature)
 * \{ */

/** Delete the faces `refs` name and heal the opening from the faces around it. */
Result heal(Body &body, const Span<CurveHistRef> refs, const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  Vector<int> faces;
  if (!resolve_all(body.cu, refs, faces, r)) {
    r.why = "the faces it deleted are gone";
    call.finish(r);
    return r;
  }
  const char *why = "Delete face failed";
  r.ok = sheet_heal_faces(host, faces, &why);
  if (!r.ok) {
    r.why = why;
  }
  else {
    sheet_validate(host, "delete-face.commit");
  }
  call.finish(r);
  return r;
}

/* -------------------------------------------------------------------- */
/** \name Local CurveSheet Euler edits
 * \{ */

/** Exact offset of a straight closed coedge loop in a plane. The generated loop is then committed
 * by the same sheet imprint path used by projected curves, which creates both coedges, the face
 * loops and their pcurves on the retained carrier. */
static bool sheet_topology_loop_offset(Object *ob,
                                       const int face_id,
                                       const int loop_id,
                                       const Span<int> selected_edges,
                                       const float distance,
                                       std::string &r_error)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  CurveSheetLoop *loop = nullptr;
  for (CurveSheetLoop &it : cu->sheet_loops) {
    if (it.loop_id == loop_id && it.face_id == face_id) {
      loop = &it;
      break;
    }
  }
  if (face == nullptr || loop == nullptr || (loop->flag & SHEET_LOOP_OPEN) != 0 ||
      !std::isfinite(distance) || fabsf(distance) <= sheet_tol_of(cu))
  {
    r_error = "Inset and edge-loop offset need a closed loop and a distance above tolerance";
    return false;
  }
  const Vector<CurveSheetEdge *> edges = edges_of_loop(cu, loop_id);
  if (edges.size() < 3 || (!selected_edges.is_empty() && edges.size() != selected_edges.size())) {
    r_error = "The selected edges do not make one complete closed loop";
    return false;
  }
  for (const CurveSheetEdge *edge : edges) {
    const bool selected = std::find(selected_edges.begin(), selected_edges.end(), edge->edge_id) !=
                          selected_edges.end();
    if (edge->face_id != face_id || (!selected_edges.is_empty() && !selected)) {
      r_error = "The selected edges do not make one complete loop on one face";
      return false;
    }
  }

  float3 normal;
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  if (!face_plane(cu, face, tol, normal)) {
    r_error = "Exact loop offset currently needs a planar face";
    return false;
  }

  Vector<float3> vertices;
  vertices.reserve(edges.size());
  for (int i = 0; i < edges.size(); i++) {
    const CurveSheetEdge *edge = edges[i];
    const CurveSheetEdge *next = edges[(i + 1) % edges.size()];
    const CurveSheetVertex *a = vert_by_id(cu, edge->vert_a_id);
    const CurveSheetVertex *b = vert_by_id(cu, edge->vert_b_id);
    if (a == nullptr || b == nullptr || edge->vert_b_id != next->vert_a_id ||
        math::distance(float3(b->co), float3(next->a)) > tol)
    {
      r_error = "The selected boundary loop is not a closed coedge walk";
      return false;
    }
    const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    if (curve == nullptr || curve->co_num < 2 ||
        !ELEM(curve->curve_kind, CU_SHEET_CURVE_KIND_LINE, CU_SHEET_CURVE_KIND_UNKNOWN))
    {
      r_error = "Exact planar loop offset needs straight boundary curves";
      return false;
    }
    const float3 start(a->co), end(b->co);
    const float3 chord = end - start;
    const float chord_squared = math::length_squared(chord);
    if (chord_squared <= tol * tol) {
      r_error = "The boundary loop contains a collapsed edge";
      return false;
    }
    for (int j = 0; j < curve->co_num; j++) {
      const float3 sample = curve_co(curve, j);
      const float t = std::clamp(math::dot(sample - start, chord) / chord_squared, 0.0f, 1.0f);
      const float gap = math::distance(sample, start + chord * t);
      if (gap > tol) {
        r_error = "A boundary edge is not a straight segment on the face";
        return false;
      }
    }
    vertices.append(float3(a->co));
  }

  const float3 origin = vertices[0];
  float3 axis_x = vertices[1] - origin;
  if (math::length_squared(axis_x) <= tol * tol) {
    r_error = "The loop contains a collapsed edge";
    return false;
  }
  axis_x = math::normalize(axis_x);
  const float3 axis_y = math::normalize(math::cross(math::normalize(normal), axis_x));
  Vector<double2> polygon;
  polygon.reserve(vertices.size());
  for (const float3 &p : vertices) {
    const float3 d = p - origin;
    polygon.append(double2(math::dot(d, axis_x), math::dot(d, axis_y)));
  }
  auto cross2 = [](const double2 &a, const double2 &b) { return a.x * b.y - a.y * b.x; };
  double area2 = 0.0;
  for (int i = 0; i < polygon.size(); i++) {
    area2 += cross2(polygon[i], polygon[(i + 1) % polygon.size()]);
  }
  if (fabs(area2) <= double(tol) * tol) {
    r_error = "The boundary loop has no stable planar area";
    return false;
  }

  Vector<double2> shifted;
  shifted.reserve(polygon.size());
  const double winding = area2 > 0.0 ? 1.0 : -1.0;
  for (int i = 0; i < polygon.size(); i++) {
    const double2 p = polygon[i];
    const double2 prev = polygon[(i + polygon.size() - 1) % polygon.size()];
    const double2 next = polygon[(i + 1) % polygon.size()];
    const double2 in_prev = p - prev;
    const double2 in_next = next - p;
    const double len_prev = math::length(in_prev);
    const double len_next = math::length(in_next);
    if (len_prev <= tol || len_next <= tol) {
      r_error = "The boundary loop contains a collapsed edge";
      return false;
    }
    const double2 d0 = in_prev / len_prev;
    const double2 d1 = in_next / len_next;
    const double2 n0(-d0.y * winding, d0.x * winding);
    const double2 n1(-d1.y * winding, d1.x * winding);
    const double2 a = p + n0 * double(distance);
    const double2 b = p + n1 * double(distance);
    const double det = cross2(d0, d1);
    double2 q;
    if (fabs(det) <= 1.0e-10) {
      const double2 bisector = n0 + n1;
      const double length = math::length(bisector);
      if (length <= 1.0e-10) {
        r_error = "The loop offset is singular at a reversing corner";
        return false;
      }
      q = p + bisector * (double(distance) / length);
    }
    else {
      q = a + d0 * (cross2(b - a, d1) / det);
    }
    if (!std::isfinite(q.x) || !std::isfinite(q.y) ||
        math::distance(q, p) > std::max(100.0 * fabs(double(distance)), double(tol) * 4.0))
    {
      r_error = "The loop offset has an unbounded corner miter";
      return false;
    }
    shifted.append(q);
  }

  /* Reject crossings before asking the imprint kernel to commit. */
  auto orient = [&](const double2 &a, const double2 &b, const double2 &c) {
    return cross2(b - a, c - a);
  };
  for (int i = 0; i < shifted.size(); i++) {
    const double2 a = shifted[i], b = shifted[(i + 1) % shifted.size()];
    for (int j = i + 1; j < shifted.size(); j++) {
      if (j == i || j == (i + 1) % shifted.size() || (j + 1) % shifted.size() == i) {
        continue;
      }
      const double2 c = shifted[j], d = shifted[(j + 1) % shifted.size()];
      const double o0 = orient(a, b, c), o1 = orient(a, b, d);
      const double o2 = orient(c, d, a), o3 = orient(c, d, b);
      if (((o0 > tol && o1 < -tol) || (o0 < -tol && o1 > tol)) &&
          ((o2 > tol && o3 < -tol) || (o2 < -tol && o3 > tol)))
      {
        r_error = "The offset loop crosses itself";
        return false;
      }
    }
  }
  double shifted_area2 = 0.0;
  Vector<float> world;
  world.reserve(int64_t(shifted.size()) * 3);
  for (int i = 0; i < shifted.size(); i++) {
    shifted_area2 += cross2(shifted[i], shifted[(i + 1) % shifted.size()]);
    const float3 p = origin + axis_x * float(shifted[i].x) + axis_y * float(shifted[i].y);
    const float3 w = math::transform_point(ob->object_to_world(), p);
    world.extend({w.x, w.y, w.z});
  }
  if (shifted_area2 * area2 <= 0.0) {
    r_error = "The offset loop collapsed or reversed direction";
    return false;
  }
  const char *why = nullptr;
  if (ed_sheet_imprint_polyline(ob, face_id, world.data(), int(shifted.size()), true, &why) < 1) {
    r_error = (why != nullptr) ? why : "The offset loop could not split the face";
    return false;
  }
  return true;
}

Result topology(Body &body,
                const Span<CurveHistRef> refs,
                const TopologyParams &p,
                const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Curve *cu = body.cu;
  Result r;
  Vector<int> ids;
  int lost = 0;
  for (const CurveHistRef &ref : refs) {
    /* A live operator just recorded the selected element's ID and its construction lineage.
     * Prefer that exact selection. During replay, use the fallback only while its geometric
     * probe still matches; otherwise resolve it through its lineage. */
    const int direct_id = ref.fallback_id;
    const CurveSheetVertex *fallback_vert = (ref.elem_kind == CU_SHEET_TAG_VERT) ?
                                                vert_by_id(cu, direct_id) :
                                                nullptr;
    const bool direct_exists = (ref.elem_kind == CU_SHEET_TAG_FACE &&
                                face_by_id(cu, direct_id) != nullptr) ||
                               (ref.elem_kind == CU_SHEET_TAG_EDGE &&
                                edge_by_id(cu, direct_id) != nullptr) ||
                               fallback_vert != nullptr;
    const float probe_tolerance = std::max(4.0f * sheet_tol_of(cu), 1.0e-4f);
    float current_probe[3] = {0.0f, 0.0f, 0.0f};
    if (direct_exists) {
      sheet_ref_probe(cu, direct_id, ref.elem_kind, current_probe);
    }
    const bool replay_element_match = direct_exists &&
                                      math::distance(float3(current_probe), float3(ref.probe)) <=
                                          probe_tolerance;
    const bool direct = direct_exists && (!ctx.replaying || replay_element_match);
    if (direct) {
      if (!ids.contains(direct_id)) {
        ids.append(direct_id);
      }
      continue;
    }
    Vector<int> resolved;
    lost += resolve(cu, Span<CurveHistRef>(&ref, 1), resolved);
    for (const int id : resolved) {
      if (!ids.contains(id)) {
        ids.append(id);
      }
    }
  }
  if (lost != 0 || refs.is_empty()) {
    r.lost_refs = lost;
    r.why = "A topology edit input can no longer be found";
    call.finish(r);
    return r;
  }
  Curve *snapshot = sheet_snapshot(host);
  if (snapshot == nullptr) {
    r.why = "Could not save the sheet before the topology edit";
    call.finish(r);
    return r;
  }
  auto fail = [&](const char *why) {
    sheet_restore(host, snapshot);
    r.ok = false;
    r.why = why;
  };
  bool ok = false;
  switch (p.operation) {
    case CU_SHEET_TOPOLOGY_SPLIT_EDGE: {
      CurveSheetEdge *edge = (ids.size() == 1) ? edge_by_id(cu, ids[0]) : nullptr;
      if (edge == nullptr || !std::isfinite(p.fraction) || p.fraction <= 1.0e-4f ||
          p.fraction >= 1.0f - 1.0e-4f)
      {
        r.why = "Split Edge needs one edge and a parameter strictly inside 0..1";
        break;
      }
      CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
      if (curve == nullptr) {
        curve = curve_from_coedge(cu, edge, sheet_sample_tol(cu));
      }
      if (curve == nullptr || curve->co_num < 2) {
        r.why = "The selected edge has no curve to split";
        break;
      }
      const float along_curve = edge->reversed ? 1.0f - p.fraction : p.fraction;
      const float sample = along_curve * float(curve->co_num - 1);
      const int seg = std::min(int(sample), curve->co_num - 2);
      const float f = sample - float(seg);
      const float3 point = curve_sample_point(curve, seg, f);
      ok = curve_split(cu, curve, point, sheet_tol_of(cu) * 0.5f) != 0;
      if (!ok) {
        r.why = "The selected edge could not be split at that parameter";
      }
      break;
    }
    case CU_SHEET_TOPOLOGY_CONNECT_VERTICES: {
      if (ids.size() != 2) {
        r.why = "Connect Vertices needs exactly two selected vertices";
        break;
      }
      const CurveSheetVertex *a = vert_by_id(cu, ids[0]);
      const CurveSheetVertex *b = vert_by_id(cu, ids[1]);
      if (a == nullptr || b == nullptr || a == b) {
        r.why = "The selected vertices are no longer on this sheet";
        break;
      }
      int face_id = 0, loop_id = 0, common = 0;
      for (const CurveSheetLoop &loop : cu->sheet_loops) {
        bool has_a = false, has_b = false;
        for (const CurveSheetEdge &edge : cu->sheet_edges) {
          if (edge.loop_id == loop.loop_id) {
            has_a |= edge.vert_a_id == ids[0] || edge.vert_b_id == ids[0];
            has_b |= edge.vert_a_id == ids[1] || edge.vert_b_id == ids[1];
          }
        }
        if (has_a && has_b) {
          face_id = loop.face_id;
          loop_id = loop.loop_id;
          common++;
        }
      }
      CurveSheetFace *face = face_by_id(cu, face_id);
      float3 normal;
      if (common != 1 || face == nullptr || !face_plane(cu, face, sheet_sample_tol(cu), normal)) {
        r.why = "Connect Vertices needs two vertices on one planar face loop";
        break;
      }
      bool adjacent = false;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        adjacent |= edge.loop_id == loop_id &&
                    ((edge.vert_a_id == ids[0] && edge.vert_b_id == ids[1]) ||
                     (edge.vert_a_id == ids[1] && edge.vert_b_id == ids[0]));
      }
      if (adjacent) {
        r.why = "The selected vertices already share an edge";
        break;
      }
      const float3 wa = math::transform_point(host->object_to_world(), float3(a->co));
      const float3 wb = math::transform_point(host->object_to_world(), float3(b->co));
      const float points[6] = {wa.x, wa.y, wa.z, wb.x, wb.y, wb.z};
      const char *why = nullptr;
      ok = ed_sheet_imprint_polyline(host, face_id, points, 2, false, &why) > 0;
      if (!ok) {
        r.why = (why != nullptr) ? why : "The new edge could not split the face";
      }
      break;
    }
    case CU_SHEET_TOPOLOGY_MERGE_FACES: {
      if (ids.size() != 1 || edge_by_id(cu, ids[0]) == nullptr) {
        r.why = "Merge Faces needs one selected shared edge";
        break;
      }
      ok = merge_coplanar_faces(host, ids[0], true) == 1;
      if (!ok) {
        r.why = "The selected edge does not join two faces on the same planar carrier";
      }
      break;
    }
    case CU_SHEET_TOPOLOGY_DISSOLVE_VERTEX:
      if (ids.size() == 1 && vert_by_id(cu, ids[0]) != nullptr) {
        ok = sheet_dissolve_vertex(cu, ids[0]);
      }
      if (!ok) {
        r.why = "Dissolve Vertex needs a two-valent vertex on one shared analytic boundary";
      }
      break;
    case CU_SHEET_TOPOLOGY_INSET_REGION: {
      CurveSheetFace *face = (ids.size() == 1) ? face_by_id(cu, ids[0]) : nullptr;
      int outer = 0;
      int loop_count = 0;
      for (const CurveSheetLoop &loop : cu->sheet_loops) {
        if (face != nullptr && loop.face_id == face->face_id) {
          loop_count++;
          if (loop.kind == CU_SHEET_LOOP_OUTER) {
            outer = loop.loop_id;
          }
        }
      }
      if (face == nullptr || loop_count != 1 || !(p.distance > sheet_tol_of(cu))) {
        r.why = "Inset Region needs one hole-free face and a positive inset distance";
        break;
      }
      std::string error;
      ok = sheet_topology_loop_offset(host, face->face_id, outer, {}, p.distance, error);
      if (!ok) {
        r.why = error;
      }
      break;
    }
    case CU_SHEET_TOPOLOGY_OFFSET_LOOP: {
      if (ids.size() < 3) {
        r.why = "Offset Edge Loop needs the complete selection of at least three edges";
        break;
      }
      CurveSheetEdge *first = edge_by_id(cu, ids[0]);
      if (first == nullptr) {
        r.why = "The selected edge loop is gone";
        break;
      }
      std::string error;
      ok = sheet_topology_loop_offset(
          host, first->face_id, first->loop_id, ids, p.distance, error);
      if (!ok) {
        r.why = error;
      }
      break;
    }
    default:
      r.why = "Unknown CurveSheet topology edit";
      break;
  }
  if (ok) {
    ok = sheet_validate(host, "topology.edit");
    if (!ok) {
      r.why = "The topology edit failed the CurveSheet coedge audit";
    }
  }
  if (!ok) {
    const std::string error = r.why;
    fail(error.c_str());
  }
  else {
    r.ok = true;
    r.why.clear();
  }
  BKE_id_free(nullptr, snapshot);
  call.finish(r);
  return r;
}

/** \} */

MirrorParams mirror_params_from_step(const CurveHistStep &step)
{
  MirrorParams p;
  p.normal = float3(step.extrude_dir);
  if (math::length_squared(p.normal) >= 1.0e-12f) {
    p.normal = math::normalize(p.normal);
  }
  p.origin = float3(step.revolve_center);
  p.unite = step.param_operation != 0;
  p.cut_down = (step.param_reverse & CU_HIST_MIRROR_CUT_DOWN) != 0;
  p.make_instances = (step.param_keep_original & CU_HIST_MIRROR_INSTANCE) != 0;
  p.world_space = (step.param_reverse & CU_HIST_MIRROR_WORLD_SPACE) != 0;
  return p;
}

/**
 * The mirror image of the sheet of `source` across the plane, united with `body` or put in its
 * place. The image is made of the source's data where it lies in its own space, not where the
 * source object is: what the step has always done. On failure the body is as it was.
 */
Result mirror(Body &body, const Tool &source, const MirrorParams &p, const Context &ctx)
{
  if (math::length_squared(p.normal) < 1.0e-12f) {
    return Result::failed("the mirror plane is missing");
  }
  Call call(ctx);
  Object *host = call.body(body);
  Curve *image_cu = id_cast<Curve *>(BKE_id_copy_ex(
      nullptr, &source.cu->id, nullptr, LIB_ID_COPY_LOCALIZE | LIB_ID_COPY_NO_ANIMDATA));
  Object *image = call.scratch(image_cu, "MirrorReplay", source.to_world);
  if (p.use_data_transform) {
    k_transform_curve(image_cu, p.data_transform);
  }
  else {
    k_reflect_curve(image_cu, p.origin, p.normal);
  }
  sheet_rebuild(image);
  image_cu = id_cast<Curve *>(image->data);
  sheet_assign_kind(image_cu);
  Result r;
  if (p.unite) {
    const char *msg = "Mirror union failed";
    r.ok = ed_sheet_boolean_tool(host, image, 0, &msg) >= 0;
    if (!r.ok) {
      r.why = msg;
    }
    call.finish(r);
    return r;
  }
  Curve *dst = body.cu;
  BKE_curve_sheet_swap(dst, image_cu);
  sheet_delta_begin(dst);
  sheet_assign_kind(dst);
  r.ok = true;
  call.finish(r);
  return r;
}

PatchParams patch_params_from_step(const CurveHistStep &step)
{
  PatchParams p;
  p.smoothness = step.param_profile;
  p.preference = step.param_operation;
  p.topology = step.param_reverse;
  p.g1_mode = step.param_count;
  p.g2_mode = step.patch_degree;
  p.tol = step.patch_tol_g0;
  for (const CurveHistInput &in : listbase_typed<CurveHistInput>(step.inputs)) {
    if (in.role == ED_HIST_ROLE_SHEET_FACE) {
      p.face_ids.append(in.nu_index);
    }
    else {
      p.edge_ids.append(in.nu_index);
      p.levels.append(in.continuity);
    }
  }
  for (const CurveHistRef &ref : listbase_typed<CurveHistRef>(step.refs)) {
    if (ref.elem_kind == CU_SHEET_TAG_FACE) {
      p.face_refs.append(ref);
    }
    else {
      p.edge_refs.append(ref);
    }
  }
  p.rerun = (step.flag & CU_HIST_RERUN) != 0;
  return p;
}

/**
 * Patch the hole `p` names in `body`. While the faces it made before are all there (and no rerun
 * is asked for) the patch stands as it is; else they come out and the hole is filled again. A
 * hole edge that is gone leaves the body as it is, with `lost_refs` set.
 */
Result patch(Body &body, const PatchParams &p, const Context &ctx, PatchMade &r_made)
{
  Call call(ctx);
  Object *sheet = call.body(body);
  Curve *cu = body.cu;
  Result r;
  /* The hole is named by its tags. A set is the pieces one edge was cut into. Old steps that
   * stored only an id still resolve through fallback_id. */
  Vector<int> edges = p.edge_ids;
  Vector<int> levels = p.levels;
  if (!p.edge_refs.is_empty()) {
    Vector<int> resolved, resolved_levels;
    for (int i = 0; i < p.edge_refs.size(); i++) {
      Vector<int> ids;
      if (sheet_ref_resolve(cu, p.edge_refs[i], ids) == SREF_LOST) {
        r.lost_refs = 1;
        r.why = "a hole edge can no longer be found, so the patch was kept as it was";
        call.finish(r);
        return r;
      }
      const int level = (i < p.levels.size()) ? p.levels[i] : 1;
      for (const int id : ids) {
        if (!resolved.contains(id)) {
          resolved.append(id);
          resolved_levels.append(level);
        }
      }
    }
    edges = resolved;
    levels = resolved_levels;
  }
  /* The faces it made, by their tags. While they are still there and nothing asked for a rerun,
   * the patch stands. */
  bool all_there = !p.face_refs.is_empty() || !p.face_ids.is_empty();
  if (!p.face_refs.is_empty()) {
    for (const CurveHistRef &ref : p.face_refs) {
      Vector<int> ids;
      all_there &= sheet_ref_resolve(cu, ref, ids) != SREF_LOST;
    }
  }
  else {
    for (const int face_id : p.face_ids) {
      all_there &= face_by_id(cu, face_id) != nullptr;
    }
  }
  if (all_there && !p.rerun) {
    r_made.stood = true;
    r.ok = true;
    call.finish(r);
    return r;
  }
  /* Take out what it made last time: the hole is open again, along the same edges, with the
   * non-G1 / non-G2 marks they had before it. */
  for (const int face_id : p.face_ids) {
    if (const CurveSheetFace *face = face_by_id(cu, face_id)) {
      ed_sheet_drop_nurb(sheet, face->nu_index);
    }
  }
  for (int i = 0; i < edges.size(); i++) {
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.edge_id != edges[i]) {
        continue;
      }
      edge.flag &= short(~(CU_SHEET_EDGE_NON_G1 | CU_SHEET_EDGE_NON_G2));
      edge.flag |= short(((levels[i] & ED_HIST_SHEET_NON_G1) ? CU_SHEET_EDGE_NON_G1 : 0) |
                         ((levels[i] & ED_HIST_SHEET_NON_G2) ? CU_SHEET_EDGE_NON_G2 : 0));
    }
  }
  SheetPatchSettings s;
  s.method = 0;
  s.smoothness = p.smoothness;
  s.preference = p.preference;
  s.topology = p.topology;
  s.g1_mode = p.g1_mode;
  s.g2_mode = p.g2_mode;
  s.tol = p.tol;
  std::fill_n(s.edges, 16, -1);
  s.hole_ids = edges;
  s.hole_levels = levels;
  s.use_selection = false;
  const Set<int> before = sheet_face_ids(cu);
  SheetPatchNote note;
  if (!sheet_patch_fill(sheet, s, {}, &r_made.hole_ids, &r_made.hole_levels, note)) {
    r.why = note.err;
    call.finish(r);
    return r;
  }
  r_made.info = note.info;
  /* The new faces, for the next time. */
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (!before.contains(face.face_id)) {
      r_made.faces.append(face.face_id);
    }
  }
  r.ok = true;
  call.finish(r);
  return r;
}

/** \} */

}  // namespace sheet_op
