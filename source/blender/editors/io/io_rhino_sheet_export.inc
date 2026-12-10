/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/* Included from io_rhino_ops.cc. Export evaluated geometry, with explicit failure rather than
 * silently exporting control hulls, untrimmed carriers, or an unevaluated source object. */

static ON_Xform rhino_transform(const float4x4 &matrix)
{
  ON_Xform result;
  for (int r = 0; r < 4; r++) {
    for (int c = 0; c < 4; c++) {
      result.m_xform[r][c] = matrix[c][r];
    }
  }
  return result;
}

static std::unique_ptr<ON_NurbsCurve> rhino_curve(const Nurb &nu)
{
  if (!nu.bp || nu.pntsu < 2 || !ELEM(nu.type, CU_NURBS, CU_POLY)) {
    return nullptr;
  }
  const bool poly = nu.type == CU_POLY;
  const int order = poly ? 2 : nu.orderu;
  const int extra = (nu.flagu & CU_NURB_CYCLIC) ? (poly ? 1 : order - 1) : 0;
  const int original_count = nu.pntsu + extra;
  int first = 0, count = original_count;
  if (!poly) {
    if (!nu.knotsu || order < 2 || order > nu.pntsu || KNOTSU(&nu) != original_count + order) {
      return nullptr;
    }
    /* Cyclic Bezier sketches may pad a zero-width first or last active span. The end CV then
     * has no support inside the active domain, even if it contributes to the periodic extension.
     * OpenNURBS requires nonzero end spans. Remove only these unused CVs and their outer knots;
     * the equality below guarantees that the active domain endpoints remain identical. */
    while (count > order && nu.knotsu[first + order - 1] == nu.knotsu[first + order]) {
      first++;
      count--;
    }
    while (count > order && nu.knotsu[first + count - 1] == nu.knotsu[first + count]) {
      count--;
    }
  }
  auto result = std::make_unique<ON_NurbsCurve>(3, !poly, order, count);
  for (int i = 0; i < result->CVCount(); i++) {
    const BPoint &p = nu.bp[(first + i) % nu.pntsu];
    const double w = poly ? 1.0 : p.vec[3];
    if (!std::isfinite(w) || w <= 0 || !std::isfinite(p.vec[0] + p.vec[1] + p.vec[2])) {
      return nullptr;
    }
    result->SetCV(i, ON_4dPoint(p.vec[0] * w, p.vec[1] * w, p.vec[2] * w, w));
  }
  if (poly) {
    result->MakeClampedUniformKnotVector();
  }
  else {
    for (int i = 0; i < result->KnotCount(); i++) {
      result->SetKnot(i, nu.knotsu[first + i + 1]);
    }
  }
  return result->IsValid() ? std::move(result) : nullptr;
}

static std::unique_ptr<ON_NurbsSurface> rhino_surface(const Nurb &nu)
{
  if (!nu.bp || nu.type != CU_NURBS || nu.pntsu < 2 || nu.pntsv < 2 || !nu.knotsu || !nu.knotsv) {
    return nullptr;
  }
  const int u = nu.pntsu + ((nu.flagu & CU_NURB_CYCLIC) ? nu.orderu - 1 : 0);
  const int v = nu.pntsv + ((nu.flagv & CU_NURB_CYCLIC) ? nu.orderv - 1 : 0);
  auto result = std::make_unique<ON_NurbsSurface>(3, true, nu.orderu, nu.orderv, u, v);
  for (int j = 0; j < v; j++) {
    for (int i = 0; i < u; i++) {
      const BPoint &p = nu.bp[(j % nu.pntsv) * nu.pntsu + (i % nu.pntsu)];
      const double w = p.vec[3];
      if (!std::isfinite(w) || w <= 0 || !std::isfinite(p.vec[0] + p.vec[1] + p.vec[2])) {
        return nullptr;
      }
      result->SetCV(i, j, ON_4dPoint(p.vec[0] * w, p.vec[1] * w, p.vec[2] * w, w));
    }
  }
  for (int axis = 0; axis < 2; axis++) {
    const float *knots = axis ? nu.knotsv : nu.knotsu;
    const int count = axis ? KNOTSV(&nu) : KNOTSU(&nu);
    if (result->KnotCount(axis) != count - 2) {
      return nullptr;
    }
    for (int i = 0; i < result->KnotCount(axis); i++) {
      result->SetKnot(axis, i, knots[i + 1]);
    }
  }
  return result->IsValid() ? std::move(result) : nullptr;
}

static ON_2dPoint rhino_side_uv(const int side, const double t, const ON_Surface &surface)
{
  double u = 0, v = 0;
  switch (side) {
    case CU_SHEET_SIDE_V0:
      u = t;
      break;
    case CU_SHEET_SIDE_U1:
      u = 1;
      v = t;
      break;
    case CU_SHEET_SIDE_V1:
      u = 1 - t;
      v = 1;
      break;
    case CU_SHEET_SIDE_U0:
      v = 1 - t;
      break;
  }
  return ON_2dPoint(surface.Domain(0).ParameterAt(u), surface.Domain(1).ParameterAt(v));
}

static std::unique_ptr<ON_Curve> rhino_pcurve(const Curve &body,
                                              const CurveSheetEdge &edge,
                                              const ON_Surface &surface,
                                              const ON_Xform &placement,
                                              bool &approximate)
{
  std::unique_ptr<ON_Curve> result;
  if (edge.side >= 0 && edge.side <= 3) {
    const bool full = edge.t0 == 0 && edge.t1 == 0;
    result = std::make_unique<ON_LineCurve>(rhino_side_uv(edge.side, full ? 0 : edge.t0, surface),
                                            rhino_side_uv(edge.side, full ? 1 : edge.t1, surface));
  }
  else {
    const CurveSheetCurve *stored = nullptr;
    for (const CurveSheetCurve &item : body.sheet_curves) {
      if (item.curve_id == edge.curve_id) {
        stored = &item;
        break;
      }
    }
    const float *uv = stored ? (stored->coedge_a == edge.edge_id ? stored->uv_a :
                                stored->coedge_b == edge.edge_id ? stored->uv_b :
                                                                   nullptr) :
                               nullptr;
    if (!uv || stored->co_num < 2 || stored->co_num > 1000000) {
      return nullptr;
    }
    ON_3dPointArray points;
    for (int i = 0; i < stored->co_num; i++) {
      points.Append(ON_3dPoint(surface.Domain(0).ParameterAt(uv[2 * i]),
                               surface.Domain(1).ParameterAt(uv[2 * i + 1]),
                               0));
    }
    auto poly = std::make_unique<ON_PolylineCurve>(points);
    poly->ChangeDimension(2);
    result = std::move(poly);
    approximate = true;
  }
  const auto first = result->PointAtStart(), last = result->PointAtEnd();
  const ON_3dPoint start = surface.PointAt(first.x, first.y);
  const ON_3dPoint end = surface.PointAt(last.x, last.y);
  const ON_3dPoint a = placement * ON_3dPoint(edge.a);
  if (end.DistanceTo(a) < start.DistanceTo(a)) {
    result->Reverse();
  }
  return result;
}

/* Preserve the stored UV boundary. A sampled circle trim is a polygon; replacing only
 * its 3D edge with a rational circle would make an inconsistent Brep. */
static std::unique_ptr<ON_Curve> rhino_lift_boundary(const ON_Surface &surface,
                                                     std::unique_ptr<ON_Curve> &pcurve,
                                                     const double tolerance)
{
  const int count = pcurve->SpanCount();
  if (count <= 0 || count > 100000) {
    return nullptr;
  }
  std::vector<double> spans(count + 1);
  if (!pcurve->GetSpanVector(spans.data())) {
    return nullptr;
  }
  ON_3dPointArray points, uvs;
  auto uv_at = [&](const double t) { return pcurve->PointAt(t); };
  auto point_at = [&](const ON_3dPoint &uv) { return surface.PointAt(uv.x, uv.y); };
  struct Interval {
    double a, b;
    int depth;
  };
  Vector<Interval> todo;
  uvs.Append(uv_at(spans[0]));
  points.Append(point_at(uvs[0]));
  for (int span = 0; span < count; span++) {
    todo.append({spans[span], spans[span + 1], 0});
    while (!todo.is_empty()) {
      const auto interval = todo.pop_last();
      const auto a = point_at(uv_at(interval.a)), b = point_at(uv_at(interval.b));
      double miss = 0;
      for (int i = 1; i <= 3; i++) {
        const double f = i / 4.0;
        const auto p = point_at(uv_at(interval.a + (interval.b - interval.a) * f));
        if (!p.IsValid()) {
          return nullptr;
        }
        miss = std::max(miss, p.DistanceTo((1 - f) * a + f * b));
      }
      if (miss > tolerance * .125) {
        if (interval.depth >= 20 || points.Count() + todo.size() >= 100000) {
          return nullptr;
        }
        const double mid = (interval.a + interval.b) * .5;
        todo.append({mid, interval.b, interval.depth + 1});
        todo.append({interval.a, mid, interval.depth + 1});
      }
      else {
        uvs.Append(uv_at(interval.b));
        points.Append(b);
      }
    }
  }
  auto trim = std::make_unique<ON_PolylineCurve>(uvs);
  trim->ChangeDimension(2);
  pcurve = std::move(trim);
  return std::make_unique<ON_PolylineCurve>(points);
}

/* Bounded numerical search for export consistency, not a global nearest-point certificate. */
static double rhino_boundary_distance(const ON_Curve &curve, const ON_3dPoint &p)
{
  const int count = curve.SpanCount();
  if (count <= 0 || count > 100000) {
    return DBL_MAX;
  }
  std::vector<double> spans(count + 1);
  if (!curve.GetSpanVector(spans.data())) {
    return DBL_MAX;
  }
  double best = DBL_MAX, parameter = curve.Domain().Min();
  for (int span = 0; span < count; span++) {
    for (int i = 0; i < 8; i++) {
      const double a = spans[span] + (spans[span + 1] - spans[span]) * i / 8;
      const double b = spans[span] + (spans[span + 1] - spans[span]) * (i + 1) / 8;
      const auto start = curve.PointAt(a), end = curve.PointAt(b);
      const ON_3dVector direction = end - start;
      const double length2 = direction.LengthSquared();
      const double f = length2 > 0 ? std::clamp(((p - start) * direction) / length2, 0.0, 1.0) : 0;
      const double t = a + (b - a) * f;
      const double distance = p.DistanceTo(curve.PointAt(t));
      if (distance < best) {
        best = distance;
        parameter = t;
      }
    }
  }
  for (int i = 0; i < 16; i++) {
    ON_3dPoint q;
    ON_3dVector first, second;
    if (!curve.Ev2Der(parameter, q, first, second)) {
      break;
    }
    const double denominator = first.LengthSquared() + (q - p) * second;
    if (std::abs(denominator) < 1e-24) {
      break;
    }
    const double next = std::clamp(
        parameter - ((q - p) * first) / denominator, curve.Domain().Min(), curve.Domain().Max());
    best = std::min(best, p.DistanceTo(curve.PointAt(next)));
    if (std::abs(next - parameter) < 1e-14 * curve.Domain().Length()) {
      break;
    }
    parameter = next;
  }
  return best;
}

static std::unique_ptr<ON_Brep> rhino_body(const Curve &body,
                                           const float4x4 &matrix,
                                           const double tolerance,
                                           bool &approximate,
                                           std::string &error)
{
  auto brep = std::make_unique<ON_Brep>();
  const auto placement = rhino_transform(matrix);
  Map<int, int> faces, vertices, edges;
  for (const CurveSheetFace &face : body.sheet_faces) {
    const Nurb *nu = static_cast<const Nurb *>(BLI_findlink(&body.nurb, face.nu_index));
    auto surface = nu ? rhino_surface(*nu) : nullptr;
    if (!surface || !surface->Transform(placement)) {
      error = "The face has no valid rational surface representation";
      return nullptr;
    }
    const int fi = brep->NewFace(brep->AddSurface(surface.release())).m_face_index;
    brep->m_F[fi].m_bRev = (face.sense < 0) != (math::determinant(matrix) < 0);
    faces.add_new(face.face_id, fi);
  }
  if (faces.is_empty()) {
    error = "The evaluated Sheet has no face topology";
    return nullptr;
  }
  auto vertex = [&](const int id, const ON_3dPoint &p) {
    if (id && vertices.contains(id)) {
      return vertices.lookup(id);
    }
    const int vi = brep->NewVertex(p, tolerance).m_vertex_index;
    if (id)
      vertices.add_new(id, vi);
    return vi;
  };
  for (const CurveSheetLoop &loop : body.sheet_loops) {
    const int fi = faces.lookup_default(loop.face_id, -1);
    if (fi < 0) {
      error = "A loop references a missing face";
      return nullptr;
    }
    const int li = brep->NewLoop(loop.kind == CU_SHEET_LOOP_HOLE ? ON_BrepLoop::inner :
                                                                   ON_BrepLoop::outer,
                                 brep->m_F[fi])
                       .m_loop_index;
    Vector<const CurveSheetEdge *> coedges;
    for (const CurveSheetEdge &edge : body.sheet_edges) {
      if (edge.loop_id == loop.loop_id)
        coedges.append(&edge);
    }
    std::sort(coedges.begin(), coedges.end(), [](const auto *a, const auto *b) {
      return a->loop_order < b->loop_order;
    });
    if (coedges.is_empty()) {
      error = "A Sheet loop has no boundary edges";
      return nullptr;
    }
    const ON_Surface &surface = *brep->m_F[fi].SurfaceOf();
    for (const CurveSheetEdge *edge : coedges) {
      auto pcurve = rhino_pcurve(body, *edge, surface, placement, approximate);
      if (!pcurve) {
        error =
            "A trim edge has no stored UV boundary; output an editable surface before exporting";
        return nullptr;
      }
      const int key = edge->partner_edge_id ? std::min(edge->edge_id, edge->partner_edge_id) :
                                              edge->edge_id;
      int ei = edges.lookup_default(key, -1);
      bool reverse = false;
      if (ei < 0) {
        std::unique_ptr<ON_Curve> curve;
        if (edge->side >= 0 && edge->side <= 3) {
          const bool along_u = ELEM(edge->side, CU_SHEET_SIDE_V0, CU_SHEET_SIDE_V1);
          const auto start = pcurve->PointAtStart(), end = pcurve->PointAtEnd();
          curve.reset(surface.IsoCurve(along_u ? 0 : 1, along_u ? start.y : start.x));
          const double a = along_u ? start.x : start.y, b = along_u ? end.x : end.y;
          if (curve && !curve->Trim(ON_Interval(std::min(a, b), std::max(a, b)))) {
            curve.reset();
          }
        }
        else {
          curve = rhino_lift_boundary(surface, pcurve, tolerance);
          approximate = true;
        }
        if (!curve || !curve->IsValid()) {
          error = "The boundary has no valid curve representation";
          return nullptr;
        }
        const ON_3dPoint a = placement * ON_3dPoint(edge->a), b = placement * ON_3dPoint(edge->b);
        if (curve->PointAtEnd().DistanceTo(a) < curve->PointAtStart().DistanceTo(a))
          curve->Reverse();
        const int va = vertex(edge->vert_a_id, a), vb = vertex(edge->vert_b_id, b);
        ei = brep->NewEdge(brep->m_V[va],
                           brep->m_V[vb],
                           brep->AddEdgeCurve(curve.release()),
                           nullptr,
                           tolerance)
                 .m_edge_index;
        edges.add_new(key, ei);
      }
      else {
        const ON_3dPoint start = placement * ON_3dPoint(edge->a);
        reverse = brep->m_E[ei].PointAtEnd().DistanceTo(start) <
                  brep->m_E[ei].PointAtStart().DistanceTo(start);
      }
      const int ci = brep->AddTrimCurve(pcurve.release());
      ON_BrepTrim &trim = brep->NewTrim(brep->m_E[ei], reverse, brep->m_L[li], ci);
      trim.m_tolerance[0] = trim.m_tolerance[1] = tolerance;
    }
    const int direction = brep->LoopDirection(brep->m_L[li]);
    if (direction == 0) {
      error = "The exported trim loop is not a continuous closed walk";
      return nullptr;
    }
    if ((direction < 0) != (loop.kind == CU_SHEET_LOOP_HOLE))
      brep->FlipLoop(brep->m_L[li]);
  }
  /* Sheet UV endpoints use float storage. Close only gaps already within the
   * requested world tolerance, before OpenNURBS applies its stricter UV closure rule. */
  for (const int li : IndexRange(brep->m_L.Count())) {
    const ON_BrepLoop &loop = brep->m_L[li];
    const ON_Surface &surface = *brep->m_F[loop.m_fi].SurfaceOf();
    for (const int i : IndexRange(loop.m_ti.Count())) {
      const auto a = brep->m_T[loop.m_ti[i]].PointAtEnd();
      const auto b = brep->m_T[loop.m_ti[(i + 1) % loop.m_ti.Count()]].PointAtStart();
      if (surface.PointAt(a.x, a.y).DistanceTo(surface.PointAt(b.x, b.y)) > tolerance) {
        error = "A trim loop endpoint gap exceeds the requested tolerance";
        return nullptr;
      }
    }
  }
  brep->MatchTrimEnds();
  brep->Compact();
  /* The public OpenNURBS edge tolerance calculator is a stub that replaces a valid
   * tolerance with ON_UNSET_VALUE. Keep the requested bound and verify the stored
   * boundary correspondence below. This finite check is not a global certificate. */
  brep->SetTolerancesBoxesAndFlags(false, true, false);
  int64_t samples = 0;
  int64_t comparisons = 0;
  for (const int ti : IndexRange(brep->m_T.Count())) {
    const ON_BrepTrim &trim = brep->m_T[ti];
    const ON_BrepEdge &edge = brep->m_E[trim.m_ei];
    const ON_Surface &surface = *trim.SurfaceOf();
    const ON_Curve *curve = &trim;
    {
      const int count = curve->SpanCount();
      comparisons += int64_t(count) * 17 * edge.SpanCount() * 8;
      if (count <= 0 || samples + int64_t(count) * 17 > 1000000 || comparisons > 10000000) {
        error = "3DM boundary validation exceeds its sampling budget";
        return nullptr;
      }
      std::vector<double> spans(count + 1);
      if (!curve->GetSpanVector(spans.data())) {
        error = "A boundary has no valid parameter spans";
        return nullptr;
      }
      for (int span = 0; span < count; span++) {
        for (int i = 0; i <= 16; i++, samples++) {
          const double t = spans[span] + (spans[span + 1] - spans[span]) * i / 16;
          const ON_3dPoint uv = trim.PointAt(t);
          const ON_3dPoint p = surface.PointAt(uv.x, uv.y);
          const double residual = rhino_boundary_distance(edge, p);
          if (!p.IsValid() || !std::isfinite(residual) || residual > tolerance) {
            error =
                "3DM boundary correspondence exceeds the requested tolerance (sample residual " +
                std::to_string(residual) + ")";
            return nullptr;
          }
        }
      }
    }
  }
  for (const int vi : IndexRange(brep->m_V.Count())) {
    const ON_BrepVertex &vertex = brep->m_V[vi];
    if (!(vertex.m_tolerance >= 0 && vertex.m_tolerance <= tolerance)) {
      error = "3DM boundary endpoints exceed the requested tolerance";
      return nullptr;
    }
  }
  ON_wString text;
  ON_TextLog log(text);
  if (!brep->IsValid(&log)) {
    error = "OpenNURBS rejected the exported Brep: " + std::string(ON_String(text).Array());
    return nullptr;
  }
  if (body.sheet_kind == CU_SHEET_KIND_SOLID && !brep->IsSolid()) {
    error = "The exported solid would lose its closed topology";
    return nullptr;
  }
  return brep;
}

static wmOperatorStatus rhino_export_exec(bContext *C, wmOperator *op)
{
  const std::string filepath = RNA_string_get(op->ptr, "filepath");
  if (filepath.empty()) {
    BKE_report(op->reports, RPT_ERROR, "No filename given");
    return OPERATOR_CANCELLED;
  }
  ONX_Model model;
  model.m_settings.m_ModelUnitsAndTolerances.m_unit_system.SetCustomUnitSystem(
      L"BlenderUnit", CTX_data_scene(C)->unit.scale_length);
  const double tolerance = RNA_float_get(op->ptr, "tolerance");
  model.m_settings.m_ModelUnitsAndTolerances.m_absolute_tolerance = tolerance;
  Depsgraph *depsgraph = CTX_data_ensure_evaluated_depsgraph(C);
  int exported = 0, approximated = 0;
  std::string error;
  auto add = [&](const ON_Geometry &geometry, const char *name, const bool approximate) {
    ON_3dmObjectAttributes attr;
    attr.m_name = name;
    attr.SetUserString(L"blender_representation",
                       approximate ? L"Sampled boundary; no global error certificate" :
                                     L"Rational NURBS and parameter boundaries");
    model.AddModelGeometryComponent(&geometry, &attr, true);
    exported++;
    approximated += approximate;
  };
  CTX_DATA_BEGIN (C, Object *, ob, selected_objects) {
    if (!error.empty())
      break;
    const Object *evaluated = DEG_get_evaluated(depsgraph, ob);
    const auto geometry = bke::object_get_evaluated_geometry_set(*evaluated);
    if (geometry.has_instances()) {
      error = "Realize instances before 3DM export so every placement is explicit";
      break;
    }
    if (const auto *sheet = geometry.get_component<bke::SheetComponent>()) {
      for (const int body : IndexRange(sheet->bodies_num())) {
        if (!sheet->get(body))
          continue;
        bool approximate = false;
        auto brep = rhino_body(*sheet->get(body),
                               evaluated->object_to_world() * sheet->transform(body),
                               tolerance,
                               approximate,
                               error);
        if (!brep)
          break;
        add(*brep, ob->id.name + 2, approximate);
      }
    }
    else if (evaluated->type == OB_SURF && evaluated->data) {
      const Curve &source = *id_cast<const Curve *>(evaluated->data);
      Curve *body = sheet_surface_body_copy(source, evaluated->object_to_world());
      bool approximate = false;
      auto brep = rhino_body(*body, evaluated->object_to_world(), tolerance, approximate, error);
      BKE_id_free(nullptr, body);
      if (brep)
        add(*brep, ob->id.name + 2, approximate);
    }
    if (const Curves *curves = geometry.get_curves();
        error.empty() && curves && evaluated->type != OB_SURF)
    {
      Curve *legacy = sheet_curves_to_legacy(curves->geometry.wrap());
      if (BLI_listbase_count(&legacy->nurb) != curves->geometry.wrap().curves_num()) {
        error = "Convert unsupported curve types explicitly before 3DM export";
      }
      for (const Nurb &nu : legacy->nurb) {
        Nurb *working = sheet_surface_working_curve(
            {legacy, &nu, nullptr, evaluated->object_to_world()});
        auto curve = working ? rhino_curve(*working) : nullptr;
        if (working)
          BKE_nurb_free(working);
        if (!curve) {
          error = "A curve has an invalid rational representation";
          break;
        }
        add(*curve, ob->id.name + 2, false);
      }
      BKE_id_free(nullptr, legacy);
    }
  }
  CTX_DATA_END;
  if (!error.empty() || exported == 0) {
    BKE_report(op->reports,
               RPT_ERROR,
               error.empty() ? "No selected exact curves or Sheet bodies to export" :
                               error.c_str());
    return OPERATOR_CANCELLED;
  }
  if (!model.Write(filepath.c_str(), 0, nullptr)) {
    BKE_reportf(op->reports, RPT_ERROR, "OpenNURBS could not write \"%s\"", filepath.c_str());
    return OPERATOR_CANCELLED;
  }
  BKE_reportf(op->reports,
              RPT_INFO,
              "Exported %d evaluated geometries; %d use sampled boundaries",
              exported,
              approximated);
  return OPERATOR_FINISHED;
}
