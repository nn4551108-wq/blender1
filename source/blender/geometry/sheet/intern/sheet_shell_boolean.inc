/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: boolean.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

/** \} */

/* -------------------------------------------------------------------- */
/** \name Extrusions of one sketch
 * \{ */

/**
 * The sketch that the extrude step `step_id` of `cu` read. Extrusion tags carry step 0: then it
 * is the sketch of every feature step of `cu`, and null when they read different sketches. In a
 * replay, only the steps before the one replayed count: the later ones were not made yet when it
 * was, and a sketch they read must not change what it does.
 */
static const Object *profile_sketch(const Curve *cu, const int step_id)
{
  const int now = sheet_state().replay_step;
  const Object *found = nullptr;
  for (const CurveHistStep &step : cu->hist_steps) {
    if (!ELEM(step.type, CU_HIST_SHEET_FEATURE, CU_HIST_SHEET_PLANAR) ||
        (step_id != 0 && step.step_id != step_id)) {
      continue;
    }
    if (now != 0 && step.step_id >= now) {
      continue;
    }
    const CurveHistInput *in = step.inputs.first();
    const Object *sketch = (in != nullptr) ? in->ob : nullptr;
    if (sketch == nullptr || (found != nullptr && found != sketch)) {
      return nullptr;
    }
    found = sketch;
  }
  return found;
}

/**
 * The sketch of the face numbered `number` in the tool body `tcu`, by the tool's own tags: a
 * wall swept from sketch curve `number`, or a cap (-1 the start, -2 the end).
 */
static const Object *tool_face_sketch(const Curve *tcu, const int number)
{
  for (const CurveSheetTag &row : tcu->sheet_tags) {
    if (row.elem_kind != CU_SHEET_TAG_FACE || row.source_key != number) {
      continue;
    }
    const bool wall = number > 0 && row.role == CU_SHEET_ROLE_SIDE &&
                      row.source_kind == CU_SHEET_SRC_SKETCH;
    const bool cap = number < 0 && ELEM(row.role, CU_SHEET_ROLE_CAP_START, CU_SHEET_ROLE_CAP_END);
    if (wall || cap) {
      return profile_sketch(tcu, row.step_id);
    }
  }
  return nullptr;
}

/**
 * A face an earlier Boolean copied in has the source "tool `key / 4096` of step `step_id`",
 * with the number it had in that tool in `key % 4096 - 2048`. The tool is still an input of the
 * step, and its own tags say which sketch it was extruded from.
 */
static SheetProfileSource tool_profile_source(const Curve *cu, const CurveSheetTag &row)
{
  SheetProfileSource src;
  if (row.source_key < 0) {
    return src;
  }
  const int tool = row.source_key / 4096;
  const int number = row.source_key % 4096 - 2048;
  for (const CurveHistStep &step : cu->hist_steps) {
    if (step.type != CU_HIST_SHEET_BOOLEAN || step.step_id != row.step_id) {
      continue;
    }
    int i = 0;
    for (const CurveHistInput &in : step.inputs) {
      if (i++ != tool) {
        continue;
      }
      if (in.ob == nullptr || in.ob->type != OB_SURF || in.ob->data == nullptr) {
        return src;
      }
      const Curve *tcu = id_cast<Curve *>(in.ob->data);
      if (number > 0 && row.role == CU_SHEET_ROLE_SIDE) {
        src.uid = number;
        src.sketch = tool_face_sketch(tcu, number);
      }
      else if (number < 0 && ELEM(row.role, CU_SHEET_ROLE_CAP_START, CU_SHEET_ROLE_CAP_END)) {
        src.cap = true;
        src.sketch = tool_face_sketch(tcu, number);
      }
      return src;
    }
  }
  return src;
}

/**
 * Add what each face surface of `cu` was extruded from, by the tags of its faces. A surface
 * already in `sources` keeps its entry. A surface whose faces disagree, or a face that is not a
 * side wall or a cap of an extrude, gets an entry with no sketch.
 */
static void profile_sources_add(Curve *cu, SheetProfileSources &sources)
{
  SheetProfileSources found;
  Vector<const CurveSheetTag *> rows;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const Nurb *nu = nurb_at(cu, face.nu_index);
    if (nu == nullptr || sources.contains(nu)) {
      continue;
    }
    SheetProfileSource src;
    sheet_tags_of(cu, face.face_id, rows);
    /* A face merged from two keeps a row for each: it is not one extruded wall. */
    if (rows.size() == 1) {
      const CurveSheetTag &row = *rows[0];
      if (row.role == CU_SHEET_ROLE_SIDE && row.source_kind == CU_SHEET_SRC_SKETCH &&
          row.source_key > 0)
      {
        src.uid = row.source_key;
        src.sketch = profile_sketch(cu, row.step_id);
      }
      else if (row.source_kind == CU_SHEET_SRC_TOOL) {
        src = tool_profile_source(cu, row);
      }
      else if (ELEM(row.role, CU_SHEET_ROLE_CAP_START, CU_SHEET_ROLE_CAP_END)) {
        src.cap = true;
        src.sketch = profile_sketch(cu, row.step_id);
      }
    }
    const SheetProfileSource *seen = found.lookup_ptr(nu);
    if (seen == nullptr) {
      found.add(nu, src);
    }
    else if (seen->sketch != src.sketch || seen->uid != src.uid || seen->cap != src.cap) {
      found.add_overwrite(nu, SheetProfileSource());
    }
  }
  for (const auto item : found.items()) {
    sources.add(item.key, item.value);
  }
}

/**
 * Both bodies are extrusions of regions of one sketch along one axis: the tags say so and the
 * carriers agree. The regions of one sketch do not overlap, so such bodies meet only where a
 * wall of each was swept from the same sketch curve, or where their caps share a plane. Every
 * edge of that contact is an edge one of them already has, and no pair of faces needs tracing.
 * A body that was moved, or a sketch edited between the extrudes, fails the carrier check.
 */
static bool same_sketch_prisms(Curve *cu,
                               const Vector<int> &body_a,
                               const Vector<int> &body_b,
                               const SheetProfileSources &sources,
                               const Span<CoplanarPair> coplanar,
                               const char **r_why)
{
  const float tol = sheet_tol_of(cu);
  auto source_of = [&](const int nu) { return sources.lookup_ptr(nurb_at(cu, nu)); };
  const Object *sketch = nullptr;
  float3 axis(0.0f);
  bool have_axis = false;
  /* Every face comes from the one sketch, and the caps fix the axis. */
  for (const Vector<int> *body : {&body_a, &body_b}) {
    for (const int nu : *body) {
      const SheetProfileSource *src = source_of(nu);
      if (src == nullptr || src->sketch == nullptr) {
        *r_why = "a face is not a wall or cap of a sketch extrude";
        return false;
      }
      if (sketch != nullptr && src->sketch != sketch) {
        *r_why = "the faces come from different sketches";
        return false;
      }
      sketch = src->sketch;
      if (!src->cap) {
        continue;
      }
      const CurveSheetCarrier *carrier = nurb_carrier(cu, nu);
      if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE) {
        *r_why = "a cap is not planar";
        return false;
      }
      const float3 n = math::normalize(d3f(carrier->normal));
      if (!have_axis) {
        axis = n;
        have_axis = true;
      }
      else if (fabsf(fabsf(math::dot(axis, n)) - 1.0f) > 1.0e-5f) {
        *r_why = "the caps are not parallel";
        return false;
      }
    }
  }
  if (!have_axis) {
    *r_why = "no cap fixes the extrude direction";
    return false;
  }
  /* The walls stand along that axis, on carriers whose overlap the Boolean handles. */
  for (const Vector<int> *body : {&body_a, &body_b}) {
    for (const int nu : *body) {
      if (source_of(nu)->cap) {
        continue;
      }
      const CurveSheetCarrier *carrier = nurb_carrier(cu, nu);
      if (carrier == nullptr) {
        *r_why = "a wall has no carrier";
        return false;
      }
      if (carrier->kind == CU_SHEET_CARRIER_PLANE) {
        if (fabsf(math::dot(math::normalize(d3f(carrier->normal)), axis)) > 1.0e-5f) {
          *r_why = "a planar wall is not along the axis";
          return false;
        }
      }
      else if (carrier->kind == CU_SHEET_CARRIER_CYLINDER) {
        if (fabsf(fabsf(math::dot(math::normalize(d3f(carrier->axis)), axis)) - 1.0f) > 1.0e-5f)
        {
          *r_why = "a cylindrical wall is not along the axis";
          return false;
        }
      }
      else {
        *r_why = "a wall is neither a plane nor a cylinder";
        return false;
      }
    }
  }
  /* Walls swept from one sketch curve have to be on one surface, or the bodies moved. */
  auto is_coplanar = [&](const int ia, const int ib) {
    for (const CoplanarPair &pair : coplanar) {
      if (pair.nu_a == ia && pair.nu_b == ib) {
        return true;
      }
    }
    return false;
  };
  for (const int ia : body_a) {
    const SheetProfileSource *a = source_of(ia);
    if (a->cap) {
      continue;
    }
    for (const int ib : body_b) {
      const SheetProfileSource *b = source_of(ib);
      if (b->cap || b->uid != a->uid) {
        continue;
      }
      if (!is_coplanar(ia, ib) && !same_cylinder(cu, ia, ib, tol)) {
        *r_why = "walls from one sketch curve are not on one surface";
        return false;
      }
      /* One sketch may be extruded repeatedly, or a picked region may already include
       * another region. Equal outward sides are overlapping material, not the opposite
       * sides of the disjoint regions this shortcut and its additive volume guard require. */
      if (same_cylinder(cu, ia, ib, tol)) {
        const int sign_a = cylinder_outward_sign(cu, ia);
        const int sign_b = cylinder_outward_sign(cu, ib);
        if (sign_a == 0 || sign_b == 0 || sign_a == sign_b) {
          *r_why = "shared cylindrical walls do not bound disjoint sketch regions";
          return false;
        }
      }
    }
  }
  return true;
}

/** \} */

/**
 * Whether `run`, on face surface `nu`, has the face inside `other` on one side of it and
 * outside on the other. A run along an edge of the other body can lie on the face without
 * the body passing through it: the edge of a box resting on a cylinder its side is tangent
 * to, or a box's corner edge lying along a wall. Then the face is the same on both sides and
 * the run divides nothing. When no side could be probed the run is taken to divide.
 */
static bool run_separates(Curve *cu, const int nu, const Vector<float> &run, const Vector<int> &other)
{
  const int count = int(run.size() / 3);
  Nurb *surface = nurb_at(cu, nu);
  if (count < 2 || surface == nullptr) {
    return true;
  }
  const bool cyc_u = (surface->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = (surface->flagv & CU_NURB_CYCLIC) != 0;
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  /* Far enough from the run to be read on its side, near enough to stay by it. */
  const float probe = std::max(4.0f * tol, 2.0f * stol);
  const NurbRegion region = nurb_region(cu, nu);
  int tested = 0;
  for (const float at : {0.25f, 0.5f, 0.75f}) {
    const int k = std::clamp(int(at * float(count - 1)), 0, count - 2);
    float2 uv0, uv1;
    if (project_point(surface, &run[size_t(k) * 3], nullptr, stol, uv0) > tol ||
        project_point(surface, &run[size_t(k + 1) * 3], &uv0, stol, uv1) > tol)
    {
      continue;
    }
    float2 along = uv1 - uv0;
    if (cyc_u) {
      along.x -= floorf(along.x + 0.5f);
    }
    if (cyc_v) {
      along.y -= floorf(along.y + 0.5f);
    }
    if (math::length(along) <= 1.0e-9f) {
      continue;
    }
    /* Across the run in UV, scaled so the step is `probe` long on the face. */
    const float2 across = math::normalize(float2(-along.y, along.x));
    const float h0 = 1.0e-3f;
    float p0[3], ph[3];
    sheet_face_point(surface, uv0.x, uv0.y, p0);
    sheet_face_point(surface,
                     wrap_or_clamp(uv0.x + across.x * h0, cyc_u),
                     wrap_or_clamp(uv0.y + across.y * h0, cyc_v),
                     ph);
    const float unit = len_v3v3(p0, ph) / h0;
    if (unit <= 1.0e-9f) {
      continue;
    }
    const float h = probe / unit;
    int sides[2];
    bool both = true;
    for (int side = 0; side < 2; side++) {
      const float sign = side == 0 ? 1.0f : -1.0f;
      const float2 uv(wrap_or_clamp(uv0.x + across.x * h * sign, cyc_u),
                      wrap_or_clamp(uv0.y + across.y * h * sign, cyc_v));
      if (!region_contains(region, uv)) {
        both = false;
        break;
      }
      float q[3];
      sheet_face_point(surface, uv.x, uv.y, q);
      sides[side] = body_contains(cu, other, q) ? 1 : 0;
    }
    if (!both) {
      continue;
    }
    tested++;
    if (sides[0] != sides[1]) {
      return true;
    }
  }
  return tested == 0;
}

/** Ray classification without a separating cut is meaningful only for closed input regions.
 * Check each region separately: the copied tool may be open even when the source is solid. */
static bool boolean_region_closed(Curve *cu, const Vector<int> &surfaces)
{
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    const CurveSheetFace *face = face_by_id(cu, loop.face_id);
    if (face && nu_listed(surfaces, face->nu_index) && (loop.flag & SHEET_LOOP_OPEN)) {
      return false;
    }
  }
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (!nu_listed(surfaces, face.nu_index)) {
      continue;
    }
    bool has_boundary = false;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face.face_id) {
        continue;
      }
      has_boundary = true;
      const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      if (!partner && curve && edge.vert_a_id == edge.vert_b_id &&
          curve_length(curve) <= sheet_tol_of(cu) * 0.5f)
      {
        continue;
      }
      if (!partner || partner->partner_edge_id != edge.edge_id ||
          partner->curve_id != edge.curve_id || !nu_listed(surfaces, partner->nu_index))
      {
        return false;
      }
    }
    if (!has_boundary) {
      const Nurb *nu = nurb_at(cu, face.nu_index);
      if (!nu || !(nu->flagu & CU_NURB_CYCLIC) || !(nu->flagv & CU_NURB_CYCLIC) ||
          !BLI_listbase_is_empty(&nu->trims))
      {
        return false;
      }
    }
  }
  return !surfaces.is_empty();
}

/** A separating control-hull plane proves there is no common solid interior, including
 * external face/edge/point contact. Positive rational weights are essential to the hull
 * bound. Plane normals also cover rotated polyhedra; failure to find one proves nothing. */
/** A regularized empty solid must not retain the former boundary's isolated vertices. */
static void boolean_remove_empty_vertices(Curve *cu)
{
  if (!BLI_listbase_is_empty(&cu->sheet_faces) || !BLI_listbase_is_empty(&cu->sheet_edges)) {
    return;
  }
  for (CurveSheetVertex &vertex :
       listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable())
  {
    sheet_unlink(cu, &cu->sheet_verts, &vertex);
    MEM_freeN(&vertex);
  }
}

static bool boolean_disjoint_interiors(Curve *cu,
                                      const Vector<int> &body_a,
                                      const Vector<int> &body_b)
{
  Vector<double3> points[2];
  for (const int side : {0, 1}) {
    for (const int index : side == 0 ? body_a : body_b) {
      const Nurb *nu = nurb_at(cu, index);
      if (!nu || !nu->bp) {
        return false;
      }
      for (const BPoint &point : Span(nu->bp, nu->pntsu * std::max(nu->pntsv, 1))) {
        if (!(point.vec[3] > 0.0f) || !is_finite_v4(point.vec)) {
          return false;
        }
        points[side].append(double3(point.vec[0], point.vec[1], point.vec[2]));
      }
    }
    if (points[side].is_empty()) {
      return false;
    }
  }
  const double3 origin = points[0][0];
  /* Use a small fraction of the operation tolerance to absorb transformed contact's
   * rounding, without declaring overlaps at the modelling tolerance to be empty. */
  const double contact_tol = double(sheet_tol_of(cu)) * 0.01;
  auto separated = [&](const double3 &normal) {
    double lo[2] = {DBL_MAX, DBL_MAX};
    double hi[2] = {-DBL_MAX, -DBL_MAX};
    for (const int side : {0, 1}) {
      for (const double3 &point : points[side]) {
        const double projection = math::dot(point - origin, normal);
        lo[side] = std::min(lo[side], projection);
        hi[side] = std::max(hi[side], projection);
      }
    }
    return hi[0] <= lo[1] + contact_tol || hi[1] <= lo[0] + contact_tol;
  };
  for (const double3 &axis : {double3(1, 0, 0), double3(0, 1, 0), double3(0, 0, 1)}) {
    if (separated(axis)) {
      return true;
    }
  }
  for (const int index : body_a) {
    float3 normal, point;
    if (nu_plane(cu, index, normal, point) && separated(double3(normal))) {
      return true;
    }
  }
  for (const int index : body_b) {
    float3 normal, point;
    if (nu_plane(cu, index, normal, point) && separated(double3(normal))) {
      return true;
    }
  }
  return false;
}

static bool sheet_slice_regions(Object *shell,
                                Object *inside,
                                const Vector<int> &body_a,
                                const Vector<int> &body_b,
                                SheetIntersectionTable &segments,
                                const Map<int, short> &cutter_senses,
                                const char **r_error);

int sheet_boolean_bodies(Object *shell,
                         const Vector<int> &body_a,
                         const Vector<int> &body_b,
                         int op_type,
                         const char **r_msg,
                         const bool require_closed_result,
                         const SheetProfileSources *profiles,
                         bool *r_prisms,
                         Object *slice_inside)
{
  /* Slice shares the Difference's trimmed trace and arrangement stages. Its two
   * outputs are selected from that one arrangement before ordinary classification. */
  if (slice_inside != nullptr) {
    op_type = 1;
  }
  Curve *cu = id_cast<Curve *>(shell->data);
  Map<int, short> cutter_senses;
  if (slice_inside != nullptr) {
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (body_b.contains(face.nu_index)) {
        cutter_senses.add_overwrite(face.nu_index, face.sense);
      }
    }
  }
  if (body_a.is_empty() || body_b.is_empty()) {
    *r_msg = "Boolean needs two bodies";
    return -1;
  }
  Vector<SheetCut> cuts;
  const bool profile = sheet_profile_enabled();
  enum ProfilePhase {
    REBUILD,
    TRACE,
    RECONCILE,
    SEGMENTS,
    IMPRINT,
    CLASSIFY,
    FINALIZE,
    PHASE_COUNT
  };
  double phase_ms[PHASE_COUNT] = {};
  int phase = REBUILD;
  const double profile_start = profile ? BLI_time_now_seconds() : 0.0;
  double phase_start = profile_start;
  double ssi_ms = 0.0, sew_ms = 0.0;
  double faces_ms = 0.0, clip_ms = 0.0, border_ms = 0.0, coplanar_ms = 0.0;
  int pair_count = 0, ssi_count = 0, branch_count = 0;
  auto next_phase = [&](const ProfilePhase next) {
    if (profile) {
      const double now = BLI_time_now_seconds();
      phase_ms[phase] += (now - phase_start) * 1000.0;
      phase_start = now;
    }
    phase = next;
  };
  BLI_SCOPED_DEFER([&]() {
    if (!profile) {
      return;
    }
    phase_ms[phase] += (BLI_time_now_seconds() - phase_start) * 1000.0;
    fprintf(stderr,
            "SHEET_PROFILE boolean op=%d bodies=%d,%d pairs=%d ssi=%d branches=%d cuts=%d "
            "faces=%d rebuild_ms=%.3f trace_ms=%.3f reconcile_ms=%.3f segments_ms=%.3f "
            "imprint_ms=%.3f classify_ms=%.3f finalize_ms=%.3f ssi_ms=%.3f sew_ms=%.3f "
            "faces_ms=%.3f border_ms=%.3f clip_ms=%.3f coplanar_ms=%.3f total_ms=%.3f\n",
            op_type,
            int(body_a.size()),
            int(body_b.size()),
            pair_count,
            ssi_count,
            branch_count,
            int(cuts.size()),
            BLI_listbase_count(&cu->sheet_faces),
            phase_ms[REBUILD],
            phase_ms[TRACE],
            phase_ms[RECONCILE],
            phase_ms[SEGMENTS],
            phase_ms[IMPRINT],
            phase_ms[CLASSIFY],
            phase_ms[FINALIZE],
            ssi_ms,
            sew_ms,
            faces_ms,
            border_ms,
            clip_ms,
            coplanar_ms,
            (BLI_time_now_seconds() - profile_start) * 1000.0);
  });
  if (std::getenv("COINCIDE_DEBUG") != nullptr) {
    fprintf(stderr,
            "BOOLEAN_BEGIN kind=%d require_closed=%d\n",
            cu->sheet_kind,
            require_closed_result ? 1 : 0);
  }
  sheet_rebuild(shell);
  if (op_type != 0 && require_closed_result && boolean_region_closed(cu, body_a) &&
      boolean_region_closed(cu, body_b) && boolean_disjoint_interiors(cu, body_a, body_b))
  {
    /* Regularized Difference keeps A and Intersect is empty. Do not trace tangent
     * carriers or sew unrelated contact edges for identities proved by a hull bound. */
    Vector<int> removed;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (op_type == 2 || nu_listed(body_b, face.nu_index)) {
        removed.append(face.face_id);
      }
    }
    for (const int id : removed) {
      sheet_kef_face(cu, id);
    }
    drop_faceless_nurbes(shell);
    boolean_remove_empty_vertices(cu);
    sheet_assign_kind(cu);
    sheet_sync_trims(shell, cu);
    *r_msg = op_type == 2 ? "Boolean result is empty" : "Difference kept the disjoint body";
    return 0;
  }
  next_phase(TRACE);
  /* Curves made from here on that run between the bodies are where they cut each other. */
  const int first_id = cu->sheet_next_id;
  const char *trace_err = nullptr;
  bool paved_common = false;
  const float pad = std::max(sheet_tol_of(cu) * 4.0f, 1.0e-3f);
  int next_relation_id = 1;
  int next_branch_id = 1;
  /* Faces on one plane: their edges clipped to each other, in place of tracing. */
  const double coplanar_start = profile ? BLI_time_now_seconds() : 0.0;
  const Vector<CoplanarPair> coplanar = coplanar_pairs(cu, body_a, body_b);
  if (slice_inside != nullptr && !coplanar.is_empty()) {
    *r_msg = "The finite cutter overlaps a target face; move it off the coincident face";
    return -1;
  }
  if (profile) {
    coplanar_ms += (BLI_time_now_seconds() - coplanar_start) * 1000.0;
  }
  /* Extrusions of one sketch touch only on the walls and planes they share. */
  const char *prism_why = nullptr;
  const bool prisms = profiles != nullptr &&
                      same_sketch_prisms(cu, body_a, body_b, *profiles, coplanar, &prism_why);
  if (r_prisms != nullptr) {
    *r_prisms = prisms;
  }
  if (profiles != nullptr && std::getenv("COINCIDE_DEBUG") != nullptr) {
    fprintf(stderr,
            "PRISM_HINT used=%d why=%s\n",
            prisms ? 1 : 0,
            prisms ? "-" : (prism_why != nullptr ? prism_why : "?"));
  }
  const double pair_start = profile ? BLI_time_now_seconds() : 0.0;
  auto is_coplanar = [&](const int ia, const int ib) {
    for (const CoplanarPair &pair : coplanar) {
      if (pair.nu_a == ia && pair.nu_b == ib) {
        return true;
      }
    }
    return false;
  };
  /* A traced cut along an edge of a face on the plane of `nu`: that face's cut has it. */
  auto on_coplanar_border = [&](const int nu, const Vector<float> &pts) {
    for (const CoplanarPair &pair : coplanar) {
      const int other = (pair.nu_a == nu) ? pair.nu_b : (pair.nu_b == nu) ? pair.nu_a : -1;
      if (other >= 0 && cut_on_border(cu, other, pts)) {
        return true;
      }
    }
    return false;
  };
  for (const CoplanarPair &pair : coplanar) {
    const double cut_start = profile ? BLI_time_now_seconds() : 0.0;
    coplanar_cuts(cu, pair.nu_b, pair.nu_a, cuts);
    coplanar_cuts(cu, pair.nu_a, pair.nu_b, cuts);
    if (profile) {
      coplanar_ms += (BLI_time_now_seconds() - cut_start) * 1000.0;
    }
  }
  /* Keep the existing coarse pruning for operations with their own coincidence handling.
   * Difference instead clips every branch against trim events, including thin intervals. */
  const float stol = sheet_sample_tol(cu);
  Map<int, NurbRegion> regions;
  auto on_faces = [&](const int nu_index, const Vector<float> &pts) {
    if (op_type == 1) {
      return true;
    }
    const NurbRegion &region = regions.lookup_or_add_cb(
        nu_index, [&]() { return nurb_region(cu, nu_index); });
    if (region.whole) {
      return true;
    }
    Nurb *nu = nurb_at(cu, nu_index);
    const int count = int(pts.size() / 3);
    for (int k = 0; k < 12; k++) {
      float2 uv;
      project_point(nu, &pts[int64_t(k * count / 12) * 3], nullptr, stol, uv);
      if (region_contains(region, uv)) {
        return true;
      }
    }
    return false;
  };
  for (const int ia : body_a) {
    Nurb *na = nurb_at(cu, ia);
    for (const int ib : body_b) {
      Nurb *nb = nurb_at(cu, ib);
      if (!nurb_bbox_overlap(na, nb, pad)) {
        continue;
      }
      pair_count++;
      const char *err = nullptr;
      EdSSIResult ssi = {nullptr, 0, false, nullptr};
      if (prisms || is_coplanar(ia, ib) || same_cylinder(cu, ia, ib, sheet_tol_of(cu))) {
        continue;
      }
      ssi_count++;
      const double ssi_start = profile ? BLI_time_now_seconds() : 0.0;
      const bool traced = ed_surf_ssi_trace(shell, na, shell, nb, &ssi, &err);
      if (profile) {
        ssi_ms += (BLI_time_now_seconds() - ssi_start) * 1000.0;
      }
      if (!traced) {
        if (err != nullptr && (trace_err == nullptr || trace_err[0] == 'N')) {
          trace_err = err;
        }
        ed_ssi_result_free(&ssi);
        continue;
      }
      for (EdSSIResult *cur = &ssi; cur != nullptr; cur = cur->next) {
        if (cur->count < 2) {
          continue;
        }
        Vector<float> pts;
        world_points_to_local(shell, cur, pts);
        SheetCutSource source;
        if (op_type == 0) {
          const CurveSheetCarrier *ca = nurb_carrier(cu, ia);
          const CurveSheetCarrier *cb = nurb_carrier(cu, ib);
          if (ca != nullptr && cb != nullptr) {
            CurveSheetCurve exact = {};
            exact.co = pts.data();
            exact.co_num = int(pts.size() / 3);
            exact.flag = cur->closed ? CU_SHEET_CURVE_CLOSED : 0;
            curve_set_intersection(&exact, ca->carrier_id, cb->carrier_id, sheet_tol_of(cu), 0);
            if (curve_from_supports(cu, &exact) && exact.curve_kind == CU_SHEET_CURVE_KIND_CIRCLE)
            {
              source.kind = exact.curve_kind;
              copy_v3_v3_db(source.origin, exact.curve_origin);
              copy_v3_v3_db(source.dir, exact.curve_dir);
              source.radius = exact.curve_radius;
            }
          }
        }
        if (op_type == 0 && cur->closed && source.kind == CU_SHEET_CURVE_KIND_CIRCLE) {
          /* The trace's chord tolerance can exceed the sewing tolerance. An exact circular
           * intersection is known from its supports; sample it finely enough that two
           * independently split copies still describe the same boundary within tolerance. */
          const float3 origin = d3f(source.origin);
          const float3 axis = math::normalize(d3f(source.dir));
          const float3 radial = float3(pts.data()) - origin;
          const float3 x = math::normalize(radial - axis * math::dot(radial, axis));
          const float3 y = math::cross(axis, x);
          const float radius = float(source.radius);
          const float sag = std::min(sheet_tol_of(cu) * 0.1f, radius * 0.01f);
          const int count = std::max(int(pts.size() / 3),
                                     int(ceilf(float(M_PI) / sqrtf(2.0f * sag / radius))));
          pts.clear();
          for (int i = 0; i <= count; i++) {
            const float angle = 2.0f * float(M_PI) * float(i) / float(count);
            const float3 p = origin + radius * (x * cosf(angle) + y * sinf(angle));
            pts.extend({p.x, p.y, p.z});
          }
        }
        const double faces_start = profile ? BLI_time_now_seconds() : 0.0;
        const bool keep_on_a = on_faces(ia, pts);
        const bool keep_on_b = keep_on_a && on_faces(ib, pts);
        if (profile) {
          faces_ms += (BLI_time_now_seconds() - faces_start) * 1000.0;
        }
        if (!keep_on_a || !keep_on_b) {
          continue;
        }
        const double border_start = profile ? BLI_time_now_seconds() : 0.0;
        /* Along an edge of a face it is no new edge there; along an edge of a face on the
         * plane of this one, the coplanar cuts have it already. */
        const bool keep_a = !cut_on_border(cu, ia, pts, op_type == 1, ib) &&
                            !on_coplanar_border(ia, pts);
        const bool keep_b = !cut_on_border(cu, ib, pts, op_type == 1, ia) &&
                            !on_coplanar_border(ib, pts);
        const double clip_start = profile ? BLI_time_now_seconds() : 0.0;
        /* An edge only where both faces are: the parts on the faces of one, then of those the
         * parts on the faces of the other. Both bodies get the same pieces. Do not reject a
         * trace from a few inside tests before clipping: a narrow retained interval can lie
         * entirely between the tracer's samples. */
        bool closed = cur->closed;
        const int branch_id = next_branch_id++;
        branch_count++;
        Vector<Vector<float>> runs;
        for (Vector<float> &run_a : clip_cut_to_faces(cu, ia, pts, closed, false, op_type == 1)) {
          bool closed_b = closed;
          for (Vector<float> &run :
               clip_cut_to_faces(cu, ib, run_a, closed_b, false, op_type == 1))
          {
            runs.append(std::move(run));
          }
          closed = closed_b;
        }
        if (profile) {
          border_ms += (clip_start - border_start) * 1000.0;
          clip_ms += (BLI_time_now_seconds() - clip_start) * 1000.0;
        }
        for (const Vector<float> &run : runs) {
          /* A run of no length is a point of contact, not an edge: a disc touching a wall at
           * one point traces three samples at the same place. */
          float run_length = 0.0f;
          for (int k = 1; k < int(run.size() / 3); k++) {
            run_length += len_v3v3(&run[size_t(k) * 3], &run[size_t(k - 1) * 3]);
          }
          if (run_length <= sheet_tol_of(cu) * 2.0f) {
            continue;
          }
          const int relation_id = next_relation_id++;
          for (const int nu : {ia, ib}) {
            if (!(nu == ia ? keep_a : keep_b)) {
              continue;
            }
            /* A cap can share only part of this circle with its existing border. Keep the
             * complete winding cut on the cylinder so subsequent axial cuts have endpoints
             * on a boundary, while imprinting only the new arcs on the planar support. */
            bool face_closed = closed;
            const Vector<Vector<float>> face_runs = op_type == 0 ?
                                                        circle_cut_off_border(
                                                            cu, nu, source, run, face_closed) :
                                                        Vector<Vector<float>>{run};
            for (const Vector<float> &face_run : face_runs) {
              /* Clipping can leave a piece that is only the border the whole curve was not. */
              const int other_nu = (nu == ia) ? ib : ia;
              if (cut_on_border(cu, nu, face_run, op_type == 1, other_nu)) {
                continue;
              }
              /* Along an edge of the other body, the face is only cut where that body passes
               * through it. */
              if (cut_on_border(cu, other_nu, face_run, op_type == 1, nu) &&
                  !run_separates(cu, nu, face_run, (nu == ia) ? body_b : body_a))
              {
                if (std::getenv("COINCIDE_DEBUG") != nullptr) {
                  fprintf(stderr,
                          "TOUCH_RUN nu=%d other=%d n=%d start=(%.2f,%.2f,%.2f)\n",
                          nu,
                          other_nu,
                          int(face_run.size() / 3),
                          face_run[0],
                          face_run[1],
                          face_run[2]);
                }
                continue;
              }
              SheetCut cut;
              cut.nu_index = nu;
              /* Endpoint reconciliation shares identities only between identical intervals.
               * A cap arc and a complete cylinder ring have different endpoints. */
              cut.relation_id = face_closed == closed ? relation_id : next_relation_id++;
              cut.branch_id = branch_id;
              cut.other_nu_index = (nu == ia) ? ib : ia;
              cut.pts = face_run;
              cut.closed = face_closed;
              cut.source = source;
              if (std::getenv("COINCIDE_DEBUG") != nullptr) {
                float z0 = 1.0e30f, z1 = -1.0e30f;
                for (int k = 2; k < cut.pts.size(); k += 3) {
                  z0 = std::min(z0, cut.pts[k]);
                  z1 = std::max(z1, cut.pts[k]);
                }
                const float3 a(cut.pts.data());
                fprintf(stderr,
                        "CUT rel=%d nu=%d other=%d n=%d closed=%d z=%.2f..%.2f "
                        "start=(%.2f,%.2f,%.2f)\n",
                        relation_id,
                        nu,
                        cut.other_nu_index,
                        int(cut.pts.size() / 3),
                        face_closed ? 1 : 0,
                        z0,
                        z1,
                        a.x,
                        a.y,
                        a.z);
              }
              cuts.append(std::move(cut));
            }
          }
        }
      }
      ed_ssi_result_free(&ssi);
    }
  }
  /* Faces on one cylinder: the overlap boundary is the other face's edges, not a new
   * intersection. Imprint those edges so only the shared patch can be removed. */
  for (const int ia : body_a) {
    for (const int ib : body_b) {
      if (!same_cylinder(cu, ia, ib, sheet_tol_of(cu))) {
        continue;
      }
      const bool coincident_regions = op_type == 0 && !prisms;
      cylinder_edge_cuts(cu, ib, ia, cuts, next_relation_id, next_branch_id, coincident_regions);
      cylinder_edge_cuts(cu, ia, ib, cuts, next_relation_id, next_branch_id, coincident_regions);
      paved_common |= cylinder_pave_shared_border(cu, ib, ia);
      paved_common |= cylinder_pave_shared_border(cu, ia, ib);
    }
  }
  if (profile) {
    border_ms += (BLI_time_now_seconds() - pair_start) * 1000.0;
  }
  next_phase(RECONCILE);
  if (!sheet_intersections_resolve(cu, cuts, slice_inside != nullptr)) {
    *r_msg = "Could not reconcile shared intersection endpoints";
    return -1;
  }
  next_phase(SEGMENTS);
  SheetIntersectionTable segments;
  /* The table is the routed path for a Difference with no coplanar overlap. A coplanar
   * overlap needs its runs cut with relation, endpoint and source curve identity before
   * it can be staged; until that is in place it keeps the established route. */
  if (op_type == 1 && coplanar.is_empty() &&
      !sheet_intersections_prepare_segments(cu, cuts, segments))
  {
    *r_msg = "Could not stage shared intersection intervals";
    return -1;
  }
  next_phase(IMPRINT);
  const int imprinted = imprint_cuts(shell, cuts, &segments);
  if (imprinted < 0) {
    *r_msg = "A face arrangement could not be committed safely";
    if (slice_inside != nullptr) {
      for (const SheetCut &cut : cuts) {
        if (cut.closed || cut.pts.size() < 6) {
          continue;
        }
        for (const int offset : {0, int(cut.pts.size()) - 3}) {
          const float *at = &cut.pts[offset];
          static char message[224];
          BLI_snprintf(message,
                       sizeof(message),
                       "The finite sheet does not close the cut near (%.6g, %.6g, %.6g); "
                       "extend its boundary beyond the target",
                       double(at[0]),
                       double(at[1]),
                       double(at[2]));
          *r_msg = message;
          break;
        }
        break;
      }
    }
    return -1;
  }
  next_phase(CLASSIFY);
  if (slice_inside != nullptr) {
    return sheet_slice_regions(
               shell, slice_inside, body_a, body_b, segments, cutter_senses, r_msg) ? 1 : -1;
  }
  /* Faces that only touch on a plane cut nothing, and still overlap there. Planes alone are
   * not enough: a cylinder's cap can lie on the plane of a box's side and meet it at one
   * point, while its wall rests on the box along a line. Nothing was cut and no face covers
   * another, so the bodies only touch. */
  bool overlap = imprinted > 0 || paved_common;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (overlap || coplanar.is_empty()) {
      break;
    }
    bool same = false;
    overlap = (nu_listed(body_a, face.nu_index) || nu_listed(body_b, face.nu_index)) &&
              coplanar_overlap(cu, face.face_id, coplanar, body_a, body_b, same);
  }
  /* Disjoint and nested solids have no separating intersection curve. Their retained faces
   * still follow exactly the same inside/outside rules below. Never reinterpret a failed
   * carrier trace or an open input as a certified empty intersection. */
  const bool classify_uncut = !overlap && trace_err == nullptr && require_closed_result &&
                             boolean_region_closed(cu, body_a) &&
                             boolean_region_closed(cu, body_b);
  if (!overlap && !classify_uncut) {
    if (op_type == 0) {
      const double sew_start = profile ? BLI_time_now_seconds() : 0.0;
      const int joined = sheet_sew(shell);
      if (profile) {
        sew_ms += (BLI_time_now_seconds() - sew_start) * 1000.0;
      }
      sheet_assign_kind(cu);
      sheet_sync_trims(shell, cu);
      if (joined > 0 && trace_err == nullptr) {
        *r_msg = "Sewed meeting edges; the faces do not intersect";
        return 0;
      }
    }
    *r_msg = (trace_err != nullptr) ? trace_err : "The faces do not intersect";
    return -1;
  }
  Vector<int> drop_faces;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const bool in_a = nu_listed(body_a, face.nu_index);
    const bool in_b = nu_listed(body_b, face.nu_index);
    if (!in_a && !in_b) {
      continue;
    }
    /* Where both bodies have a face, one of them stays when the result has a face there:
     * A's, against the air on the side both point to, or against the cut away part of B. */
    bool same = false;
    if (coplanar_overlap(cu, face.face_id, coplanar, body_a, body_b, same) ||
        (op_type == 0 &&
         cylinder_face_covered(cu, face.face_id, in_a ? body_b : body_a, sheet_tol_of(cu), same)))
    {
      const bool keep = in_a && (same ? op_type != 1 : op_type == 1);
      if (!keep) {
        if (std::getenv("COINCIDE_DEBUG") != nullptr) {
          fprintf(stderr,
                  "DROP face=%d nu=%d coplanar same=%d\n",
                  face.face_id,
                  face.nu_index,
                  same ? 1 : 0);
        }
        drop_faces.append(face.face_id);
      }
      continue;
    }
    float co[3];
    face_inside_point(cu, face.face_id, co);
    const bool inside = body_contains(cu, in_a ? body_b : body_a, co);
    bool drop = false;
    if (op_type == 0) {
      drop = inside;
    }
    else if (op_type == 1) {
      drop = in_a ? inside : !inside;
    }
    else {
      drop = !inside;
    }
    /* An unsplit face whose witness happens to lie in the other body is the whole
     * face, not the overlap. Only a face the imprint actually cut may be removed, or one
     * that lies in the other body all over. */
    if (drop && (op_type == 0 || (op_type == 1 && in_a))) {
      bool has_imprint = false;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id == face.face_id && edge.side < 0) {
          has_imprint = true;
          break;
        }
      }
      const Vector<int> &other = in_a ? body_b : body_a;
      if (!has_imprint && !face_within_body(cu, face.face_id, other)) {
        drop = false;
      }
    }
    if (drop) {
      if (std::getenv("COINCIDE_DEBUG") != nullptr) {
        fprintf(stderr,
                "DROP face=%d nu=%d inside=%d co=(%.2f,%.2f,%.2f)\n",
                face.face_id,
                face.nu_index,
                inside ? 1 : 0,
                co[0],
                co[1],
                co[2]);
      }
      drop_faces.append(face.face_id);
    }
  }
  for (const int face_id : drop_faces) {
    sheet_kef_face(cu, face_id);
  }
  next_phase(FINALIZE);
  /* A closed circle cut twice can keep the seam vertex of the first cut next to the
   * crossing vertices of the second, so one rim shows more arcs than it needs. Dissolve
   * such a leftover vertex before the coedges are bound, one at a time, re-checking the
   * sheet each round. Pilot switch: opt-in until the rim-arc regression passes both
   * orders. */
  {
    const char *enabled = std::getenv("CURVESHEET_SEAM_REMOVE");
    const bool disabled = enabled != nullptr && enabled[0] == '0' && enabled[1] == '\0';
    if (!disabled) {
      for (int round = 0; round < 16; round++) {
        Vector<int> candidates;
        circle_seam_candidates(cu, candidates);
        fprintf(stderr,
                "SHEET_SEAM_CANDIDATES round=%d count=%d first=%d\n",
                round,
                int(candidates.size()),
                candidates.is_empty() ? 0 : candidates[0]);
        if (candidates.is_empty()) {
          break;
        }
        int dissolved = 0;
        for (const int vert_id : candidates) {
          if (sheet_dissolve_vertex(cu, vert_id)) {
            dissolved++;
            break;
          }
        }
        if (dissolved == 0) {
          break;
        }
        fprintf(stderr, "SHEET_SEAM_DISSOLVED round=%d vert=%d\n", round, candidates[0]);
      }
    }
  }
  if (!sheet_intersections_bind(cu, segments)) {
    *r_msg = "Retained regions do not agree on shared intersection intervals";
    return -1;
  }
  if (!segments.segments.is_empty()) {
    /* Resolve whole loop directions over the explicit adjacency before sew. */
    sheet_order_loops(cu);
    if (!sheet_intersections_check_bound(cu, segments, true)) {
      *r_msg = "Shared intersection uses could not be oriented consistently";
      return -1;
    }
  }
  if (!coplanar.is_empty()) {
    heal_kept_rings(cu, first_id);
  }
  /* The coedges the table bound are not the sew's to split or re-pair. */
  Vector<int> bound_coedges;
  for (const SheetIntersectionSegment &segment : segments.segments) {
    if (segment.result_coedges[0] != 0) {
      bound_coedges.append(segment.result_coedges[0]);
    }
    if (segment.result_coedges[1] != 0) {
      bound_coedges.append(segment.result_coedges[1]);
    }
  }
  const double sew_start = profile ? BLI_time_now_seconds() : 0.0;
  sheet_sew(shell, bound_coedges);
  if (profile) {
    sew_ms += (BLI_time_now_seconds() - sew_start) * 1000.0;
  }
  if (!sheet_intersections_check_bound(cu, segments)) {
    *r_msg = "Sew changed a shared intersection interval";
    return -1;
  }
  /* The faces the sew paired across a plane the bodies shared are one face each. */
  if (!coplanar.is_empty() && merge_coplanar_faces(shell) > 0) {
    const double merge_sew_start = profile ? BLI_time_now_seconds() : 0.0;
    sheet_sew(shell, bound_coedges);
    if (profile) {
      sew_ms += (BLI_time_now_seconds() - merge_sew_start) * 1000.0;
    }
  }
  if (op_type == 0 && merge_cylindrical_faces(shell) > 0) {
    sheet_sew(shell, bound_coedges);
  }
  sheet_assign_kind(cu);
  sheet_kind_cut_curves(cu, first_id, body_a, body_b);
  sheet_sync_trims(shell, cu);
  drop_faceless_nurbes(shell);
  boolean_remove_empty_vertices(cu);
  sheet_assign_kind(cu);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    /* Regularized solids have a valid empty intersection/difference. All carriers and
     * topology have already been removed; callers must not restore the input on this case. */
    *r_msg = "Boolean result is empty";
    return 0;
  }
  if (require_closed_result && cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    int unpaired = 0;
    int open_loops = 0;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      if (partner == nullptr || partner->partner_edge_id != edge.edge_id ||
          partner->curve_id != edge.curve_id)
      {
        unpaired++;
      }
    }
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      if (loop.flag & SHEET_LOOP_OPEN) {
        open_loops++;
      }
    }
    fprintf(stderr,
            "BOOLEAN_OPEN kind=%d flag=%d faces=%d edges=%d unpaired=%d open_loops=%d\n",
            cu->sheet_kind,
            cu->sheet_flag,
            BLI_listbase_count(&cu->sheet_faces),
            BLI_listbase_count(&cu->sheet_edges),
            unpaired,
            open_loops);
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      if (partner == nullptr || partner->partner_edge_id != edge.edge_id ||
          partner->curve_id != edge.curve_id)
      {
        fprintf(stderr,
                "BOOLEAN_OPEN_EDGE id=%d face=%d loop=%d verts=%d,%d partner=%d curve=%d\n",
                edge.edge_id,
                edge.face_id,
                edge.loop_id,
                edge.vert_a_id,
                edge.vert_b_id,
                edge.partner_edge_id,
                edge.curve_id);
        for (const int v : {edge.vert_a_id, edge.vert_b_id}) {
          if (const CurveSheetVertex *vert = vert_by_id(cu, v)) {
            fprintf(stderr,
                    "BOOLEAN_OPEN_VERT id=%d co=(%.6f,%.6f,%.6f)\n",
                    v,
                    vert->co[0],
                    vert->co[1],
                    vert->co[2]);
          }
        }
        const CurveSheetCurve *edge_curve = curve_by_id(cu, edge.curve_id);
        if (edge_curve != nullptr && edge_curve->co_num >= 2) {
          for (const CurveSheetEdge &candidate : cu->sheet_edges) {
            if (candidate.face_id == edge.face_id || candidate.edge_id == edge.edge_id) {
              continue;
            }
            const CurveSheetCurve *candidate_curve = curve_by_id(cu, candidate.curve_id);
            if (candidate_curve == nullptr || candidate_curve->co_num < 2) {
              continue;
            }
            float edge_to_candidate = 0.0f;
            float candidate_to_edge = 0.0f;
            for (int sample = 0; sample <= 8; sample++) {
              const int edge_index = sample * (edge_curve->co_num - 1) / 8;
              const int candidate_index = sample * (candidate_curve->co_num - 1) / 8;
              edge_to_candidate = std::max(
                  edge_to_candidate,
                  coedge_distance(cu, &candidate, curve_co(edge_curve, edge_index)));
              candidate_to_edge = std::max(
                  candidate_to_edge,
                  coedge_distance(cu, &edge, curve_co(candidate_curve, candidate_index)));
            }
            const bool same_vertices = (edge.vert_a_id == candidate.vert_a_id &&
                                        edge.vert_b_id == candidate.vert_b_id) ||
                                       (edge.vert_a_id == candidate.vert_b_id &&
                                        edge.vert_b_id == candidate.vert_a_id);
            if (same_vertices || edge_to_candidate < sheet_tol_of(cu) * 16.0f ||
                candidate_to_edge < sheet_tol_of(cu) * 16.0f)
            {
              fprintf(
                  stderr,
                  "BOOLEAN_OPEN_CANDIDATE edge=%d candidate=%d faces=%d,%d verts=%d,%d/%d,%d "
                  "curves=%d,%d samples=%d,%d partner=%d flags=%d,%d "
                  "spans=%.7g,%.7g/%.7g,%.7g dist=%.7g,%.7g ends=%.7g,%.7g/%.7g,%.7g "
                  "same_vertices=%d\n",
                  edge.edge_id,
                  candidate.edge_id,
                  edge.face_id,
                  candidate.face_id,
                  edge.vert_a_id,
                  edge.vert_b_id,
                  candidate.vert_a_id,
                  candidate.vert_b_id,
                  edge.curve_id,
                  candidate.curve_id,
                  edge_curve->co_num,
                  candidate_curve->co_num,
                  candidate.partner_edge_id,
                  edge.flag,
                  candidate.flag,
                  edge.t0,
                  edge.t1,
                  candidate.t0,
                  candidate.t1,
                  edge_to_candidate,
                  candidate_to_edge,
                  coedge_distance(cu, &candidate, curve_co(edge_curve, 0)),
                  coedge_distance(cu, &candidate, curve_co(edge_curve, edge_curve->co_num - 1)),
                  coedge_distance(cu, &edge, curve_co(candidate_curve, 0)),
                  coedge_distance(
                      cu, &edge, curve_co(candidate_curve, candidate_curve->co_num - 1)),
                  same_vertices);
            }
          }
        }
      }
    }
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      if (loop.flag & SHEET_LOOP_OPEN) {
        fprintf(stderr,
                "BOOLEAN_OPEN_LOOP id=%d face=%d kind=%d\n",
                loop.loop_id,
                loop.face_id,
                loop.kind);
      }
    }
    *r_msg = "Boolean result did not sew into a closed solid";
    return -1;
  }
  *r_msg = (op_type == 1) ? "Difference kept the outside and the cut walls" :
           (op_type == 2) ? "Intersection kept the overlap" :
                            "Union imprinted every branch and removed the overlap";
  return 0;
}

/**
 * Reverse one parameter direction of a face so its normal points the other way: the
 * control points, the knots of that direction, and its trims, which are mirrored and
 * walked backwards so they keep their winding. A closed U is left alone and V is
 * reversed instead: reversing a periodic direction moves its seam, and a hole next to
 * the old seam then straddles the new one.
 */
void flip_face_nurb(Nurb *nu)
{
  const bool along_v = (nu->flagu & CU_NURB_CYCLIC) != 0 && (nu->flagv & CU_NURB_CYCLIC) == 0;
  const int n = nu->pntsu;
  if (along_v) {
    for (int v = 0; v < nu->pntsv / 2; v++) {
      std::swap_ranges(nu->bp + v * n, nu->bp + (v + 1) * n, nu->bp + (nu->pntsv - 1 - v) * n);
    }
  }
  else {
    for (int v = 0; v < nu->pntsv; v++) {
      std::reverse(nu->bp + v * n, nu->bp + (v + 1) * n);
    }
  }
  float *knots = along_v ? nu->knotsv : nu->knotsu;
  if (knots != nullptr) {
    const int k = along_v ? KNOTSV(nu) : KNOTSU(nu);
    const float sum = knots[0] + knots[k - 1];
    std::reverse(knots, knots + k);
    for (int i = 0; i < k; i++) {
      knots[i] = sum - knots[i];
    }
  }
  const int axis = along_v ? 1 : 0;
  for (NurbTrim &nt : nu->trims) {
    for (Nurb &cnu : nt.nurb_list) {
      for (int i = 0; i < cnu.pntsu * std::max(cnu.pntsv, 1); i++) {
        cnu.bp[i].vec[axis] = 1.0f - cnu.bp[i].vec[axis];
      }
      BKE_nurb_direction_switch(&cnu);
    }
  }
}

/**
 * Signed area in UV of the outer loops of the faces on one carrier, walked in loop
 * order. Positive when they run counterclockwise, the way the parameter sides of a
 * whole face run: then the faces point along the surface normal dU x dV.
 */
static float carrier_loop_area(Curve *cu, const int nu_index)
{
  /* On a carrier closed in one direction a loop can be a ring around it, as the two ends of
   * the wall of an emboss: one ring has no area of its own, a band between two does. There
   * every loop of the face counts, with the steps across the seam unwrapped: -v du for a
   * closed U, u dv for a closed V. Around a loop that does not go round, that is the area
   * the shoelace gives. */
  const Nurb *carrier_nu = nurb_at(cu, nu_index);
  const bool cyc_u = carrier_nu != nullptr && (carrier_nu->flagu & CU_NURB_CYCLIC) != 0;
  const bool cyc_v = carrier_nu != nullptr && (carrier_nu->flagv & CU_NURB_CYCLIC) != 0;
  const bool rings = cyc_u != cyc_v;
  auto loop_poly = [&](const int loop_id, bool &r_sides_only) {
    Vector<float2> poly;
    r_sides_only = true;
    for (CurveSheetEdge *edge : edges_of_loop(cu, loop_id)) {
      r_sides_only &= edge->side >= 0;
      Vector<float2> uv;
      if (coedge_uv(cu, edge, uv)) {
        poly.extend(uv);
      }
    }
    return poly;
  };
  double area = 0.0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index != nu_index) {
      continue;
    }
    bool sides_only = true;
    const int outer_id = outer_loop_id(cu, face.face_id);
    const Vector<float2> outer = loop_poly(outer_id, sides_only);
    /* A whole face goes round its patch counterclockwise when its coedges walk the sides the
     * way they run, also when its UV outline has no area (two rails of a closed wall). On a
     * patch turned over under the face they walk them backwards. */
    if (sides_only) {
      int with = 0;
      for (const CurveSheetEdge *edge : edges_of_loop(cu, outer_id)) {
        float t0 = 0.0f, t1 = 1.0f;
        edge_span(edge, &t0, &t1);
        with += (t1 >= t0) ? 1 : -1;
      }
      area += (with >= 0) ? 1.0 : -1.0;
      continue;
    }
    if (!rings) {
      for (int i = 0; i < outer.size(); i++) {
        const float2 &p = outer[i];
        const float2 &q = outer[(i + 1) % outer.size()];
        area += 0.5 * (double(p.x) * q.y - double(q.x) * p.y);
      }
      continue;
    }
    const int axis = cyc_u ? 0 : 1;
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      if (loop.face_id != face.face_id) {
        continue;
      }
      /* Along each edge only: the edges of a loop meet end to end, and where two rings
       * make one loop the step from one to the other is no part of the boundary. Half way
       * round, its unwrapping could go either way. */
      for (CurveSheetEdge *edge : edges_of_loop(cu, loop.loop_id)) {
        Vector<float2> uv;
        if (!coedge_uv(cu, edge, uv)) {
          continue;
        }
        for (int i = 0; i + 1 < uv.size(); i++) {
          const float2 &p = uv[i];
          const float2 &q = uv[i + 1];
          double d = double(q[axis]) - double(p[axis]);
          d -= std::round(d);
          const double other = 0.5 * (double(p[1 - axis]) + double(q[1 - axis]));
          area += cyc_u ? -other * d : other * d;
        }
      }
    }
  }
  return float(area);
}

/**
 * Volume the faces enclose with each carrier's normal turned by `sense`: a third of the flux
 * of the position through them, integrated on a grid of each carrier's UV over the part its
 * faces cover. The grid misses slivers along the trims, which only shrinks the number, not
 * its sign: a closed body whose faces point out of it has a positive volume.
 */
static double sheet_signed_volume(Curve *cu, const Span<int> sense)
{
  constexpr int N = 48;
  double volume = 0.0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    Nurb *nu = nurb_at(cu, face.nu_index);
    if (nu == nullptr || !is_face_nurb(nu) || face.nu_index >= sense.size() ||
        sense[face.nu_index] == 0)
    {
      continue;
    }
    NurbRegion region;
    region_add_face(cu, region, face.face_id);
    const float h = 1.0f / float(N);
    for (int j = 0; j < N; j++) {
      for (int i = 0; i < N; i++) {
        const float2 uv((float(i) + 0.5f) * h, (float(j) + 0.5f) * h);
        if (!region_contains(region, uv)) {
          continue;
        }
        float3 p, a, b;
        sheet_face_point(nu, uv.x, uv.y, p);
        sheet_face_point(nu, uv.x + 0.25f * h, uv.y, b);
        sheet_face_point(nu, uv.x - 0.25f * h, uv.y, a);
        const float3 du = (b - a) * 2.0f;
        sheet_face_point(nu, uv.x, uv.y + 0.25f * h, b);
        sheet_face_point(nu, uv.x, uv.y - 0.25f * h, a);
        const float3 dv = (b - a) * 2.0f;
        /* `du` and `dv` span one cell, so the cross product is the area of the cell. */
        volume += double(sense[face.nu_index]) * double(math::dot(p, math::cross(du, dv))) / 3.0;
      }
    }
  }
  return volume;
}

static void sheet_orient_faces(Curve *cu)
{
  const int nurbs_num = BLI_listbase_count(&cu->nurb);
  Vector<int> sense(nurbs_num, 0);
  Vector<short> held_sense(nurbs_num, 0);
  Vector<int> carriers;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index < 0 || face.nu_index >= nurbs_num || face.sense == 0) {
      continue;
    }
    const CurveSheetCarrier *carrier = face_carrier(cu, &face);
    if (carrier != nullptr && (carrier->flag & CU_SHEET_CARRIER_CORNER) != 0) {
      held_sense[face.nu_index] = face.sense;
    }
  }
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index >= 0 && face.nu_index < nurbs_num && sense[face.nu_index] == 0 &&
        held_sense[face.nu_index] == 0)
    {
      const float area = carrier_loop_area(cu, face.nu_index);
      sense[face.nu_index] = (area < 0.0f) ? -1 : 1;
      carriers.append(face.nu_index);
    }
  }
  int global = 1;
  if (cu->sheet_kind == CU_SHEET_KIND_SOLID && !carriers.is_empty()) {
    float mn[3] = {1.0e30f, 1.0e30f, 1.0e30f}, mx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
    for (const int index : carriers) {
      Nurb *nu = nurb_at(cu, index);
      for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
        minmax_v3v3_v3(mn, mx, nu->bp[i].vec);
      }
    }
    /* The enclosed volume decides when it is clear: unlike probes off the faces, it does not
     * depend on rays that graze an edge or start in a sliver face. */
    const float size = len_v3v3(mn, mx);
    const double volume = sheet_signed_volume(cu, sense);
    const bool by_volume = fabs(volume) > 1.0e-4 * double(size) * double(size) * double(size);
    const float step = std::max(size * 1.0e-3f, sheet_tol_of(cu) * 2.0f);
    int out = 0, in = 0;
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (by_volume) {
        break;
      }
      Nurb *nu = nurb_at(cu, face.nu_index);
      if (nu == nullptr || !is_face_nurb(nu)) {
        continue;
      }
      float co[3];
      face_inside_point(cu, face.face_id, co);
      float2 uv;
      if (project_point(nu, co, nullptr, sheet_sample_tol(cu), uv) > step) {
        continue;
      }
      const float h = 1.0e-3f;
      float pu0[3], pu1[3], pv0[3], pv1[3];
      sheet_face_point(nu, std::max(uv.x - h, 0.0f), uv.y, pu0);
      sheet_face_point(nu, std::min(uv.x + h, 1.0f), uv.y, pu1);
      sheet_face_point(nu, uv.x, std::max(uv.y - h, 0.0f), pv0);
      sheet_face_point(nu, uv.x, std::min(uv.y + h, 1.0f), pv1);
      float du[3], dv[3], n[3];
      sub_v3_v3v3(du, pu1, pu0);
      sub_v3_v3v3(dv, pv1, pv0);
      cross_v3_v3v3(n, du, dv);
      if (normalize_v3(n) < 1.0e-12f) {
        continue;
      }
      mul_v3_fl(n, float(sense[face.nu_index]));
      float probe[3];
      madd_v3_v3v3fl(probe, co, n, step);
      if (body_contains(cu, carriers, probe)) {
        in++;
      }
      else {
        out++;
      }
    }
    global = by_volume ? ((volume < 0.0) ? -1 : 1) : ((in > out) ? -1 : 1);
  }
  if (global < 0) {
    cu->sheet_flag |= CU_SHEET_INVERTED;
  }
  else {
    cu->sheet_flag &= ~CU_SHEET_INVERTED;
  }
  /* A trimmed face on a carrier closed in both directions (a band of a torus between two rings)
   * has no signed area in UV: each of its loops winds around once and does not close there, and
   * the shoelace of it means nothing. Its sense is read off the solid instead: a step off the
   * face along the surface normal leaves the solid or enters it. That is absolute, so it is held
   * like a corner's and the volume checks below leave it. */
  if (cu->sheet_kind == CU_SHEET_KIND_SOLID && !carriers.is_empty()) {
    float mn[3] = {1.0e30f, 1.0e30f, 1.0e30f}, mx[3] = {-1.0e30f, -1.0e30f, -1.0e30f};
    for (const int index : carriers) {
      Nurb *nu = nurb_at(cu, index);
      for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
        minmax_v3v3_v3(mn, mx, nu->bp[i].vec);
      }
    }
    const float step = std::max(len_v3v3(mn, mx) * 1.0e-3f, sheet_tol_of(cu) * 2.0f);
    for (const CurveSheetFace &face : cu->sheet_faces) {
      Nurb *nu = nurb_at(cu, face.nu_index);
      if (nu == nullptr || !is_face_nurb(nu) || held_sense[face.nu_index] != 0 ||
          (nu->flagu & CU_NURB_CYCLIC) == 0 || (nu->flagv & CU_NURB_CYCLIC) == 0 ||
          !face_has_hole(cu, face.face_id))
      {
        continue;
      }
      float co[3];
      face_inside_point(cu, face.face_id, co);
      float2 uv;
      project_point(nu, co, nullptr, sheet_sample_tol(cu), uv);
      const float h = 1.0e-3f;
      auto at = [&](const float u, const float v) {
        float p[3];
        sheet_face_point(nu, u - floorf(u), v - floorf(v), p);
        return float3(p);
      };
      const float3 p = at(uv.x, uv.y);
      float3 n = math::cross(at(uv.x + h, uv.y) - at(uv.x - h, uv.y),
                             at(uv.x, uv.y + h) - at(uv.x, uv.y - h));
      if (math::length_squared(n) < 1.0e-24f) {
        continue;
      }
      n = math::normalize(n);
      const bool in = body_contains(cu, carriers, p + n * step);
      const bool back_in = body_contains(cu, carriers, p - n * step);
      if (in != back_in) {
        held_sense[face.nu_index] = in ? -1 : 1;
      }
    }
  }
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index >= 0 && face.nu_index < nurbs_num && held_sense[face.nu_index] != 0) {
      face.sense = held_sense[face.nu_index];
    }
    else if (face.nu_index >= 0 && face.nu_index < nurbs_num && sense[face.nu_index] != 0) {
      face.sense = short(sense[face.nu_index] * global);
    }
  }
  /* The grid estimate above takes a cell only when its centre is inside the trim, so a face cut
   * thin by a slanted plane can drop out and turn the sign. The exact volume of the faces as
   * they now point settles it: a solid has to enclose a positive one. */
  if (cu->sheet_kind == CU_SHEET_KIND_SOLID && !carriers.is_empty()) {
    SheetMass mass;
    if (sheet_mass_compute(cu, mass) && mass.failed_faces == 0 && mass.volume < 0.0) {
      for (CurveSheetFace &face : cu->sheet_faces) {
        if (face.nu_index >= 0 && face.nu_index < nurbs_num && held_sense[face.nu_index] == 0) {
          face.sense = short(-face.sense);
        }
      }
      cu->sheet_flag ^= CU_SHEET_INVERTED;
    }
  }
  sheet_sense_to_draw(cu);
}

/**
 * #CU_NURB_FACE_REVERSED from the sense of the faces on each surface, for the mesh the surface
 * is drawn with. Only drawing reads the flag; the sheet goes by #CurveSheetFace.sense.
 */
static void sheet_sense_to_draw(Curve *cu)
{
  const int nurbs_num = BLI_listbase_count(&cu->nurb);
  Vector<int> sense(nurbs_num, 0);
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index >= 0 && face.nu_index < nurbs_num && face.sense != 0) {
      sense[face.nu_index] = face.sense;
    }
  }
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    if (sense[index] < 0) {
      nu.flag |= CU_NURB_FACE_REVERSED;
    }
    else if (sense[index] > 0) {
      nu.flag &= ~CU_NURB_FACE_REVERSED;
    }
    index++;
  }
}

/**
 * The faces just copied from the tool body `from` are roots of the tool the running operation
 * takes its faces from: each has the number its face had in the tool, and the role it had
 * there, so that "the side wall of the tool" is the same face whenever the Boolean is run again.
 */
static void sheet_boolean_name_tool_faces(Curve *cu,
                                          const Curve *from,
                                          const Span<int> new_indices,
                                          const Span<int> source_of)
{
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const int at = new_indices.first_index_try(face.nu_index);
    if (at < 0 || at >= source_of.size()) {
      continue;
    }
    for (const CurveSheetFace &src : from->sheet_faces) {
      if (src.nu_index != source_of[at]) {
        continue;
      }
      Vector<const CurveSheetTag *> rows;
      sheet_tags_of(from, src.face_id, rows);
      if (!rows.is_empty()) {
        sheet_delta_root_number(cu, face.face_id, rows[0]->source_key, char(rows[0]->role));
      }
      break;
    }
  }
}

static int copy_body(Object *sheet,
                     Object *src,
                     Vector<int> &new_indices,
                     const bool flip,
                     const bool preserve_topology,
                     const bool finite_sheet)
{
  Curve *cu = id_cast<Curve *>(sheet->data);
  Curve *from = id_cast<Curve *>(src->data);
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    (void)nu;
    index++;
  }
  float src_m[4][4], dst_m[4][4], dst_inv[4][4], xform[4][4];
  BKE_object_to_mat4(src, src_m);
  BKE_object_to_mat4(sheet, dst_m);
  if (!invert_m4_m4(dst_inv, dst_m)) {
    unit_m4(dst_inv);
  }
  mul_m4_m4m4(xform, dst_inv, src_m);
  int added = 0;
  int src_index = -1;
  /* What each copied surface was for: its faces take it, and not the role of the sheet they
   * are copied into. */
  Vector<std::pair<int, int>> roles;
  Vector<int> source_of;
  for (Nurb &nu : from->nurb) {
    src_index++;
    if (!is_face_nurb(&nu)) {
      continue;
    }
    Nurb *dup = BKE_nurb_duplicate(&nu);
    if (dup == nullptr) {
      continue;
    }
    object_to_object(src, sheet, dup);
    if (flip) {
      flip_face_nurb(dup);
    }
    roles.append({index, bke::nurbs_quality::role_get(nullptr, src, src_index)});
    BLI_addtail(&cu->nurb, dup);
    /* The copy lies on the same kind of surface, moved with it. The faces made for it below
     * take this carrier. */
    if (const CurveSheetCarrier *from_carrier = nurb_carrier(from, src_index)) {
      CurveSheetCarrier *carrier = carrier_new(cu, index);
      carrier_kind_copy(carrier, from_carrier);
      carrier_transform(carrier, xform);
      if (flip) {
        carrier_flip(carrier);
      }
    }
    new_indices.append(index);
    source_of.append(src_index);
    index++;
    added++;
  }
  if (added > 0) {
    /* Rebuilding a smooth cap outline from trim samples loses its tangent line/arc
     * junctions. Copy the tool's established vertices, coedges and loops when its
     * parameterization is unchanged, including multiple faces on one carrier. */
    if (flip || !preserve_topology || (!finite_sheet && !body_has_tangent_trim_junctions(from)) ||
        !copy_body_topology(cu, from, source_of, new_indices, xform))
    {
      if (finite_sheet) {
        /* A finite cutter's retained holes and trim loops must survive the copy.
         * The Slice transaction restores any surfaces already copied above. */
        return -1;
      }
      sheet_rebuild(sheet);
    }
    else if (!finite_sheet) {
      sheet_assign_kind(cu);
    }
    for (const std::pair<int, int> &item : roles) {
      for (CurveSheetFace &face : cu->sheet_faces) {
        if (face.nu_index == item.first) {
          face.role = char(item.second);
        }
      }
    }
    sheet_boolean_name_tool_faces(cu, from, new_indices, source_of);
    /* The rebuild made the edges of the copy from their samples, with no kind. Where its
     * carriers fix the kind, as the lines between the planes of a box or the circles where a
     * cylinder meets its caps, the copy gets the exact curve its source had: the endpoint
     * reconciliation of a Boolean only refines on exact curves, so without it the result
     * depended on which body was active. */
    for (CurveSheetCurve &curve : cu->sheet_curves) {
      const CurveSheetEdge *ea = edge_by_id(cu, curve.coedge_a);
      const CurveSheetEdge *eb = edge_by_id(cu, curve.coedge_b);
      if (curve.curve_kind != CU_SHEET_CURVE_KIND_UNKNOWN || ea == nullptr || eb == nullptr ||
          !new_indices.contains(ea->nu_index) || !new_indices.contains(eb->nu_index))
      {
        continue;
      }
      curve_set_between(cu, &curve);
      if (!ELEM(curve.curve_kind, CU_SHEET_CURVE_KIND_LINE, CU_SHEET_CURVE_KIND_CIRCLE)) {
        curve_kind_clear(&curve);
      }
    }
  }
  return added;
}

/** The face surfaces of `cu`. With `with_faces`, only those that still have a face. */
Vector<int> sheet_face_nurbs(Curve *cu, const bool with_faces)
{
  Vector<int> base;
  int index = 0;
  for (Nurb &nu : cu->nurb) {
    if (is_face_nurb(&nu) && (!with_faces || face_has_nu(cu, index))) {
      base.append(index);
    }
    index++;
  }
  return base;
}

/**
 * Boolean of the faces `base` of `sheet` with the body of `tool`, which is copied in. The two
 * bodies have to agree which way their loops run, or the edges where they meet join faces
 * whose loops contradict each other. A body whose loops run into it (#CU_SHEET_INVERTED) is
 * turned around. What is kept of the tool in a difference bounds the outside of the tool, so
 * there it turns around once more.
 */
static int sheet_boolean_with(Object *sheet,
                              Object *tool,
                              const Vector<int> &base,
                              const int op_type,
                              const char **r_msg,
                              SheetProfileSources *carry)
{
  Curve *cu = id_cast<Curve *>(sheet->data);
  if (base.is_empty() && op_type != 0) {
    *r_msg = "Boolean kept the empty result";
    return 0;
  }
  sheet_assign_kind(cu);
  const bool require_closed = cu->sheet_kind == CU_SHEET_KIND_SOLID;
  const bool base_inverted = (cu->sheet_flag & CU_SHEET_INVERTED) != 0;
  bool tool_inverted = false;
  Curve *tcu = id_cast<Curve *>(tool->data);
  if (!ID_IS_LINKED(tool) && !ID_IS_LINKED(tcu)) {
    if (BLI_listbase_is_empty(&tcu->sheet_faces)) {
      sheet_rebuild(tool);
    }
    sheet_assign_kind(tcu);
  }
  tool_inverted = (tcu->sheet_flag & CU_SHEET_INVERTED) != 0;
  /* Where the faces came from. Faces an earlier tool of this run brought in have no tag rows
   * until the step ends, so the run hands their sources on. */
  SheetProfileSources sources;
  if (carry != nullptr) {
    for (const Nurb &nu : cu->nurb) {
      if (const SheetProfileSource *src = carry->lookup_ptr(&nu)) {
        sources.add(&nu, *src);
      }
    }
  }
  profile_sources_add(cu, sources);
  SheetProfileSources tool_sources;
  profile_sources_add(tcu, tool_sources);
  const bool flip = (base_inverted != tool_inverted) != (op_type == 1);
  Vector<int> tool_nus;
  if (copy_body(sheet, tool, tool_nus, flip, op_type == 0) <= 0) {
    *r_msg = "The other object has no face";
    return -1;
  }
  /* The copies are made in the order of the tool's face surfaces. */
  {
    int i = 0;
    for (const Nurb &nu : tcu->nurb) {
      if (!is_face_nurb(&nu) || i >= tool_nus.size()) {
        continue;
      }
      if (const SheetProfileSource *src = tool_sources.lookup_ptr(&nu)) {
        sources.add_overwrite(nurb_at(cu, tool_nus[i]), *src);
      }
      i++;
    }
  }
  if (carry != nullptr) {
    *carry = sources;
  }
  if (base.is_empty()) {
    /* Empty union tool is the tool. This also lets a sequential operation continue after
     * an earlier tool removed the entire source. The ordinary copy preserves provenance. */
    sheet_sew(sheet);
    sheet_assign_kind(cu);
    sheet_sync_trims(sheet, cu);
    *r_msg = "Union copied the tool into the empty result";
    return 0;
  }
  /* Only a Union of solids takes the shortcut: it is the only result that is more than one of
   * the bodies when they do not overlap. */
  if (op_type != 0 || !require_closed) {
    return sheet_boolean_bodies(sheet, base, tool_nus, op_type, r_msg, require_closed);
  }
  /* The shortcut relies on the bodies not overlapping. Then the Union keeps all of both, and its
   * volume is the sum of theirs; anything else goes back and takes the traced route. */
  double volume_before = 0.0;
  const bool measured = sheet_mass_volume(cu, volume_before);
  Curve *snap = id_cast<Curve *>(BKE_id_copy_ex(nullptr, &cu->id, nullptr, LIB_ID_COPY_LOCALIZE));
  sheet_delta_snapshot_mark(snap, cu);
  bool prisms = false;
  int status = sheet_boolean_bodies(
      sheet, base, tool_nus, op_type, r_msg, require_closed, &sources, &prisms);
  if (prisms) {
    double volume_after = 0.0;
    const bool kept = status >= 0 && measured && sheet_mass_volume(cu, volume_after) &&
                      fabs(volume_after - volume_before) <=
                          1.0e-5 * std::max(fabs(volume_before), 1.0);
    if (std::getenv("COINCIDE_DEBUG") != nullptr) {
      fprintf(stderr,
              "PRISM_CHECK status=%d measured=%d before=%.6f after=%.6f kept=%d\n",
              status,
              measured ? 1 : 0,
              volume_before,
              volume_after,
              kept ? 1 : 0);
    }
    if (kept) {
      *r_msg = "Union joined extrusions of one sketch along the walls they share";
    }
    else if (snap != nullptr) {
      BKE_curve_sheet_swap(cu, snap);
      sheet_delta_snapshot_rewind(snap, cu);
      /* The surfaces are the snapshot's copies now. The next tool reads tags only. */
      if (carry != nullptr) {
        carry->clear();
      }
      status = sheet_boolean_bodies(sheet, base, tool_nus, op_type, r_msg, require_closed);
    }
  }
  if (snap != nullptr) {
    BKE_id_free(nullptr, snap);
  }
  return status;
}

int ed_sheet_boolean_tool(Object *sheet, Object *tool, const int op_type, const char **r_msg)
{
  if (sheet == nullptr || tool == nullptr || sheet == tool || tool->type != OB_SURF ||
      tool->data == nullptr || sheet->type != OB_SURF || sheet->data == nullptr)
  {
    *r_msg = "Boolean needs two bodies";
    return -1;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    sheet_rebuild(sheet);
  }
  /* A boolean that fails part way leaves the copied tool faces behind. Go back to before it. */
  Curve *snap = id_cast<Curve *>(BKE_id_copy_ex(nullptr, &cu->id, nullptr, LIB_ID_COPY_LOCALIZE));
  sheet_delta_snapshot_mark(snap, cu);
  const int status = sheet_boolean_with(sheet, tool, sheet_face_nurbs(cu, false), op_type, r_msg);
  if (status < 0 && snap != nullptr) {
    BKE_curve_sheet_swap(cu, snap);
    sheet_delta_snapshot_rewind(snap, cu);
  }
  if (snap != nullptr) {
    BKE_id_free(nullptr, snap);
  }
  sheet_validate(sheet, status < 0 ? "boolean-tool.rollback" : "boolean-tool.commit");
  return status;
}

bool ed_sheet_contains_world(Object *sheet, const float co[3])
{
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces)) {
    return false;
  }
  float mat[4][4], inv[4][4], local[3];
  BKE_object_to_mat4(sheet, mat);
  if (!invert_m4_m4(inv, mat)) {
    return false;
  }
  mul_v3_m4v3(local, inv, co);
  return body_contains(cu, sheet_face_nurbs(cu, true), local);
}

/**
 * The Boolean of `sheet` with `tools`, one after the other. The faces each tool brings are
 * named by its number here and by `step_id`, the history step that runs this: the same step run
 * again on a rebuilt sheet names them the same, which is how a later step finds them. The tools
 * are left as they are: hiding them is the caller's.
 */
int sheet_boolean_run(Object *sheet,
                             const Span<Object *> tools,
                             const int op_type,
                             const int step_id,
                             const char **r_msg)
{
  Curve *cu = id_cast<Curve *>(sheet->data);
  Vector<int> base = sheet_face_nurbs(cu, false);
  const char *msg = "Boolean needs two bodies";
  int status = -1;
  SheetProfileSources carry;
  for (int i = 0; i < tools.size(); i++) {
    {
      SheetDeltaOp source(cu, step_id, CU_SHEET_SRC_TOOL, i);
      status = sheet_boolean_with(sheet, tools[i], base, op_type, &msg, &carry);
    }
    if (status < 0) {
      break;
    }
    cu = id_cast<Curve *>(sheet->data);
    base = sheet_face_nurbs(cu, true);
  }
  *r_msg = msg;
  return status;
}
