/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_mass.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/** \} */

bool ED_curve_sheet_mass(Curve *cu, EdSheetMass *r_mass)
{
  SheetMass mass;
  const bool ok = (cu != nullptr) && sheet_mass_compute(cu, mass);
  if (r_mass != nullptr) {
    r_mass->volume = mass.volume;
    r_mass->area = mass.area;
    for (int i = 0; i < 3; i++) {
      r_mass->centroid[i] = mass.centroid[i];
    }
    for (int i = 0; i < 6; i++) {
      r_mass->inertia[i] = mass.inertia[i];
    }
    r_mass->closed = mass.closed;
    r_mass->faces = mass.faces;
    r_mass->sampled_faces = mass.sampled_faces;
    r_mass->failed_faces = mass.failed_faces;
    r_mass->failure = mass.failure;
  }
  return ok;
}

/* -------------------------------------------------------------------- */
/** \name Distance and interference between two bodies
 *
 * The distance is searched on samples of the faces (inside their trims) and of the edge curves,
 * pruned by the bounding boxes of the elements, and each of the closest candidate pairs is then
 * refined by alternating closest-point projection: onto the carrier of a face while the foot
 * point stays inside the face, onto its boundary curves where it leaves it, and onto the polyline
 * of an edge. Like the volume, it works in the local space of each body and is a world distance
 * for rigid motion and uniform scale.
 * \{ */

namespace {

struct MeasureElem {
  /** Curve id of an edge, face id of a face. */
  int id = 0;
  bool is_curve = false;
  Vector<float3> world;
  Vector<float2> uv;
  float3 lo = float3(1.0e30f), hi = float3(-1.0e30f);
  /** Faces: the part of the carrier the face covers. */
  NurbRegion region;
  const Nurb *nu = nullptr;
};

struct MeasureBody {
  Object *ob = nullptr;
  Curve *cu = nullptr;
  float mat[4][4], inv[4][4];
  Vector<MeasureElem> elems;
};
}  // namespace

static void measure_body_build(MeasureBody &body, const int grid, const float stride)
{
  Curve *cu = body.cu;
  BKE_object_to_mat4(body.ob, body.mat);
  if (!invert_m4_m4(body.inv, body.mat)) {
    unit_m4(body.inv);
  }
  auto grow = [](MeasureElem &e, const float3 &p) {
    e.lo = math::min(e.lo, p);
    e.hi = math::max(e.hi, p);
  };
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const Nurb *nu = nurb_at(cu, face.nu_index);
    if (nu == nullptr || !is_face_nurb(nu)) {
      continue;
    }
    MeasureElem e;
    e.id = face.face_id;
    e.nu = nu;
    region_add_face(cu, e.region, face.face_id);
    for (int j = 0; j < grid; j++) {
      for (int i = 0; i < grid; i++) {
        const float2 uv((float(i) + 0.5f) / float(grid), (float(j) + 0.5f) / float(grid));
        if (!region_contains(e.region, uv)) {
          continue;
        }
        float p[3], w[3];
        sheet_face_point(nu, uv.x, uv.y, p);
        mul_v3_m4v3(w, body.mat, p);
        e.world.append(float3(w));
        e.uv.append(uv);
        grow(e, float3(w));
      }
    }
    if (!e.world.is_empty()) {
      body.elems.append(std::move(e));
    }
  }
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.co_num < 2) {
      continue;
    }
    MeasureElem e;
    e.id = curve.curve_id;
    e.is_curve = true;
    for (int i = 0; i + 1 < curve.co_num; i++) {
      const float3 a = curve_co(&curve, i), b = curve_co(&curve, i + 1);
      const int parts = std::max(1, int(std::ceil(math::distance(a, b) / stride)));
      for (int k = 0; k < parts; k++) {
        const float3 p = math::interpolate(a, b, float(k) / float(parts));
        float w[3];
        mul_v3_m4v3(w, body.mat, p);
        e.world.append(float3(w));
        grow(e, float3(w));
      }
    }
    float w[3];
    mul_v3_m4v3(w, body.mat, curve_co(&curve, curve.co_num - 1));
    e.world.append(float3(w));
    grow(e, float3(w));
    body.elems.append(std::move(e));
  }
}

/**
 * Closest point of an element to `p` (local space of its body). A face is projected onto its
 * carrier from `uv`; where the foot lies outside the face, the closest of its boundary curves
 * takes over.
 */
static float measure_closest(
    Curve *cu, const MeasureElem &e, const float3 &p, float2 &uv, float3 &r_q)
{
  if (e.is_curve) {
    const CurveSheetCurve *curve = curve_by_id(cu, e.id);
    int seg;
    float t;
    curve_closest(curve, p, seg, t);
    r_q = curve_sample_point(curve, seg, t);
    return math::distance(r_q, p);
  }
  float2 foot = uv;
  const float on_carrier = project_point(e.nu, p, &uv, 1.0e-6f, foot, false);
  float q[3];
  sheet_face_point(e.nu, foot.x, foot.y, q);
  if (region_contains(e.region, foot)) {
    uv = foot;
    r_q = float3(q);
    return on_carrier;
  }
  float best = 1.0e30f;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != e.id) {
      continue;
    }
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (curve == nullptr || curve->co_num < 2) {
      continue;
    }
    int seg;
    float t;
    curve_closest(curve, p, seg, t);
    const float3 c = curve_sample_point(curve, seg, t);
    const float dc = math::distance(c, p);
    if (dc < best) {
      best = dc;
      r_q = c;
    }
  }
  if (best > 1.0e29f) {
    r_q = float3(q);
    return on_carrier;
  }
  return best;
}

struct SheetDistance {
  double distance = 1.0e300;
  float3 a = float3(0.0f), b = float3(0.0f);
};

static bool sheet_min_distance(Object *oa, Object *ob, SheetDistance &r)
{
  r = SheetDistance();
  if (oa == nullptr || ob == nullptr || oa->type != OB_SURF || ob->type != OB_SURF ||
      oa->data == nullptr || ob->data == nullptr)
  {
    return false;
  }
  MeasureBody A, B;
  A.ob = oa;
  A.cu = id_cast<Curve *>(oa->data);
  B.ob = ob;
  B.cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&A.cu->sheet_faces) || BLI_listbase_is_empty(&B.cu->sheet_faces)) {
    return false;
  }
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (const Curve *cu : {A.cu, B.cu}) {
    for (const CurveSheetVertex &v : cu->sheet_verts) {
      lo = math::min(lo, float3(v.co));
      hi = math::max(hi, float3(v.co));
    }
  }
  const float size = std::max(math::distance(lo, hi), 1.0e-6f);
  const int faces = int(std::min(BLI_listbase_count(&A.cu->sheet_faces) +
                                     BLI_listbase_count(&B.cu->sheet_faces),
                                 200));
  const int grid = std::max(8, 48 - faces / 6);
  measure_body_build(A, grid, size / 32.0f);
  measure_body_build(B, grid, size / 32.0f);
  struct Candidate {
    double d;
    int a, b, ia, ib;
  };
  Vector<Candidate> found;
  double best = 1.0e300;
  for (int ia = 0; ia < A.elems.size(); ia++) {
    for (int ib = 0; ib < B.elems.size(); ib++) {
      const MeasureElem &ea = A.elems[ia], &eb = B.elems[ib];
      float3 gap(0.0f);
      for (int k = 0; k < 3; k++) {
        gap[k] = std::max({ea.lo[k] - eb.hi[k], eb.lo[k] - ea.hi[k], 0.0f});
      }
      if (double(math::length(gap)) > best + 0.1 * double(size)) {
        continue;
      }
      double pair_best = 1.0e300;
      int ka = 0, kb = 0;
      for (int i = 0; i < ea.world.size(); i++) {
        for (int j = 0; j < eb.world.size(); j++) {
          const double d = double(math::distance_squared(ea.world[i], eb.world[j]));
          if (d < pair_best) {
            pair_best = d;
            ka = i;
            kb = j;
          }
        }
      }
      pair_best = std::sqrt(pair_best);
      best = std::min(best, pair_best);
      found.append({pair_best, ia, ib, ka, kb});
    }
  }
  std::sort(found.begin(), found.end(), [](const Candidate &x, const Candidate &y) {
    return x.d < y.d;
  });
  const int keep = std::min(int(found.size()), 12);
  for (int c = 0; c < keep; c++) {
    const Candidate &cand = found[c];
    if (cand.d > best + 0.2 * double(size)) {
      break;
    }
    const MeasureElem &ea = A.elems[cand.a], &eb = B.elems[cand.b];
    float3 pa_w = ea.world[cand.ia], pb_w = eb.world[cand.ib];
    float2 uva = ea.is_curve ? float2(0.0f) : ea.uv[cand.ia];
    float2 uvb = eb.is_curve ? float2(0.0f) : eb.uv[cand.ib];
    double d = math::distance(pa_w, pb_w);
    for (int it = 0; it < 60; it++) {
      float loc[3], w[3];
      float3 q;
      mul_v3_m4v3(loc, A.inv, pb_w);
      measure_closest(A.cu, ea, float3(loc), uva, q);
      mul_v3_m4v3(w, A.mat, q);
      const float3 na(w);
      mul_v3_m4v3(loc, B.inv, na);
      measure_closest(B.cu, eb, float3(loc), uvb, q);
      mul_v3_m4v3(w, B.mat, q);
      const float3 nb(w);
      const double nd = math::distance(na, nb);
      const bool done = std::fabs(d - nd) < 1.0e-12 * std::max(1.0, d);
      if (nd <= d + 1.0e-9) {
        pa_w = na;
        pb_w = nb;
        d = nd;
      }
      if (done) {
        break;
      }
    }
    if (d < r.distance) {
      r.distance = d;
      r.a = pa_w;
      r.b = pb_w;
    }
  }
  return r.distance < 1.0e299;
}

bool ED_curve_sheet_distance(Object *a, Object *b, double *r_distance, float r_a[3], float r_b[3])
{
  SheetDistance d;
  const bool ok = sheet_min_distance(a, b, d);
  if (r_distance != nullptr) {
    *r_distance = ok ? d.distance : 0.0;
  }
  if (ok && r_a != nullptr) {
    copy_v3_v3(r_a, d.a);
  }
  if (ok && r_b != nullptr) {
    copy_v3_v3(r_b, d.b);
  }
  return ok;
}

bool ED_curve_sheet_interference(Object *a, Object *b, double *r_volume, const char **r_msg)
{
  *r_volume = 0.0;
  *r_msg = nullptr;
  if (a == nullptr || b == nullptr || a == b || a->type != OB_SURF || b->type != OB_SURF ||
      a->data == nullptr || b->data == nullptr)
  {
    *r_msg = "Interference needs two different surface bodies";
    return false;
  }
  Curve *cu_a = id_cast<Curve *>(a->data);
  Curve *cu_b = id_cast<Curve *>(b->data);
  if (cu_a->sheet_kind != CU_SHEET_KIND_SOLID || cu_b->sheet_kind != CU_SHEET_KIND_SOLID) {
    *r_msg = "Interference needs two closed solids";
    return false;
  }
  SheetDistance gap;
  const bool measured = sheet_min_distance(a, b, gap);
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (const CurveSheetVertex &v : cu_a->sheet_verts) {
    lo = math::min(lo, float3(v.co));
    hi = math::max(hi, float3(v.co));
  }
  const double size = std::max(double(math::distance(lo, hi)), 1.0e-6);
  if (measured && gap.distance > 1.0e-6 * size) {
    /* The boundaries are apart. The solids still share a volume when one lies in the other:
     * a point on the surface of one tells. */
    auto world_volume = [](Object *ob) {
      Curve *cu = id_cast<Curve *>(ob->data);
      EdSheetMass mass;
      ED_curve_sheet_mass(cu, &mass);
      float mat[4][4];
      BKE_object_to_mat4(ob, mat);
      return std::fabs(mass.volume) * std::fabs(double(determinant_m4(mat)));
    };
    auto surface_point_in = [](Object *on, Object *in) {
      Curve *cu = id_cast<Curve *>(on->data);
      for (const CurveSheetFace &face : cu->sheet_faces) {
        float local[3], mat[4][4], world[3];
        face_inside_point(cu, face.face_id, local);
        BKE_object_to_mat4(on, mat);
        mul_v3_m4v3(world, mat, local);
        return ed_sheet_contains_world(in, world);
      }
      return false;
    };
    if (surface_point_in(b, a)) {
      *r_volume = world_volume(b);
    }
    else if (surface_point_in(a, b)) {
      *r_volume = world_volume(a);
    }
    return true;
  }
  /* The solids touch or overlap, or one lies in the other. Intersect the first with the second,
   * measure what is left, and put the first back the way it was: the same snapshot and restore
   * a failed boolean uses, so neither solid is changed. */
  Curve *snapshot = sheet_snapshot(a);
  if (snapshot == nullptr) {
    *r_msg = "Could not save the first solid";
    return false;
  }
  const char *msg = "Intersect failed";
  int status;
  {
    /* The Intersect is not a stage of this sheet: it is put back below. */
    SheetDeltaQuiet quiet;
    status = ed_sheet_boolean_tool(a, b, 2, &msg);
  }
  bool ok = status >= 0;
  if (ok) {
    EdSheetMass mass;
    ok = ED_curve_sheet_mass(cu_a, &mass);
    float mat[4][4];
    BKE_object_to_mat4(a, mat);
    *r_volume = std::fabs(mass.volume) * std::fabs(double(determinant_m4(mat)));
    if (!ok) {
      *r_msg = "The overlap has faces that could not be measured";
    }
  }
  else {
    *r_msg = msg;
  }
  sheet_restore(a, snapshot);
  BKE_id_free(nullptr, snapshot);
  return ok;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Measure operator
 * \{ */

static wmOperatorStatus sheet_measure_exec(bContext *C, wmOperator *op)
{
  const char *err = "Measure needs a sheet body";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err, false) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  EdSheetMass mass;
  const bool ok = ED_curve_sheet_mass(cu, &mass);
  float mat[4][4], centroid[3];
  BKE_object_to_mat4(ob, mat);
  mul_v3_m4v3(centroid, mat, float3(float(mass.centroid[0]), float(mass.centroid[1]),
                                    float(mass.centroid[2])));
  const double det = std::fabs(double(determinant_m4(mat)));
  const double scale2 = std::pow(det, 2.0 / 3.0);
  if (!mass.closed) {
    BKE_reportf(op->reports,
                RPT_INFO,
                "%s is an open sheet: area %.6g, no volume",
                ob->id.name + 2,
                mass.area * scale2);
    return OPERATOR_FINISHED;
  }
  BKE_reportf(op->reports,
              ok ? RPT_INFO : RPT_WARNING,
              "%s: volume %.6g, area %.6g, centroid (%.5g, %.5g, %.5g), inertia about the "
              "centroid %.5g %.5g %.5g%s",
              ob->id.name + 2,
              std::fabs(mass.volume) * det,
              mass.area * scale2,
              double(centroid[0]),
              double(centroid[1]),
              double(centroid[2]),
              mass.inertia[0] * det * scale2,
              mass.inertia[1] * det * scale2,
              mass.inertia[2] * det * scale2,
              ok ? "" : ", and some faces could not be measured");
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_measure(wmOperatorType *ot)
{
  ot->name = "Measure Solid";
  ot->idname = "SURFACE_OT_sheet_measure";
  ot->description =
      "Report the exact volume, area, center of volume and inertia of the active sheet solid, "
      "from its faces and not from the display mesh";
  ot->exec = sheet_measure_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER;
}

/** \} */
