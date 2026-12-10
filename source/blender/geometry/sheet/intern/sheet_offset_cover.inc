/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The ruled neighbors of an offset face, after its edges moved (L2 of
 * memo/local_edit_core_plan.md). The loops of a face bound it; its patch only has to cover them.
 * - A moved edge that left the parameter side it lay on becomes a trim: the face got narrower.
 * - A moved edge past the side of the patch: the patch runs on along its lines to hold it, the
 *   same surface further, and the face got wider.
 * - A moved edge that reaches or crosses the edge across the face from it: the face would vanish
 *   or turn over. That changes the topology, and the offset is refused.
 * The chamfer of a bore rim is the case: a patch made free, ruled along its lines.
 * Part of sheet_offset.inc; included there after the intent check, whose patch distance
 * it uses.
 */

/**
 * Where `q` is along the lines of the ruled `nu`: the parameter of `q` on the line through the
 * point of the patch nearest it. False when `q` is not on that line within `tol`.
 */
static bool k_ruled_reach(const Nurb *nu, const int axis, const float3 &q, const float tol, float &r_t)
{
  float2 uv;
  project_point(nu, q, nullptr, tol, uv);
  float3 p0, p1;
  k_ruled_line(nu, axis, (axis == 1) ? uv.x : uv.y, p0, p1);
  const float3 d = p1 - p0;
  const float len2 = math::length_squared(d);
  if (len2 < 1.0e-20f) {
    return false;
  }
  r_t = math::dot(q - p0, d) / len2;
  return math::distance(p0 + d * r_t, q) <= tol;
}

/** How far the samples of one edge of a ruled face reach along its lines. */
struct KRuledReach {
  CurveSheetEdge *edge = nullptr;
  CurveSheetCurve *curve = nullptr;
  /** The edge is shared with an offset face: it moved. */
  bool moved = false;
  float lo = 1.0e30f;
  float hi = -1.0e30f;
  float mean = 0.0f;
  /** For a moved edge, where it was. */
  float was = 0.0f;
};

static bool k_ruled_curve_reach(const Nurb *nu,
                                const int axis,
                                const CurveSheetCurve *curve,
                                const float tol,
                                KRuledReach &r)
{
  if (curve == nullptr || curve->co == nullptr || curve->co_num < 1) {
    return false;
  }
  double sum = 0.0;
  for (int i = 0; i < curve->co_num; i++) {
    float t;
    if (!k_ruled_reach(nu, axis, curve_co(curve, i), tol, t)) {
      return false;
    }
    r.lo = std::min(r.lo, t);
    r.hi = std::max(r.hi, t);
    sum += t;
  }
  r.mean = float(sum / curve->co_num);
  return true;
}

static KStage k_cover_ruled_face(
    KOffset &ko, Curve *before, CurveSheetFace *face, const int axis, const char **r_err)
{
  Curve *cu = ko.cu;
  const float tol = ko.tol;
  Nurb *nu = nurb_at(cu, face->nu_index);
  Vector<KRuledReach> reach;
  float lo = 0.0f, hi = 1.0f;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    KRuledReach r;
    r.edge = &edge;
    r.curve = curve_by_id(cu, edge.curve_id);
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    r.moved = partner != nullptr && ko.faces.contains(partner->face_id);
    /* An edge off the lines of the patch: nothing to say here, the intent check measures it. */
    if (!k_ruled_curve_reach(nu, axis, r.curve, tol, r)) {
      return KStage::Next;
    }
    r.was = r.mean;
    if (r.moved) {
      KRuledReach then;
      if (k_ruled_curve_reach(nu, axis, curve_by_id(before, edge.curve_id), tol, then)) {
        r.was = then.mean;
      }
    }
    lo = std::min(lo, r.lo);
    hi = std::max(hi, r.hi);
    reach.append(r);
  }
  float3 p0, p1;
  k_ruled_line(nu, axis, 0.5f, p0, p1);
  const float length = math::distance(p0, p1);
  /* Only edges across the lines (a rim of a band) have one place along them to compare. */
  auto across = [&](const KRuledReach &r) { return (r.hi - r.lo) * length <= 4.0f * tol; };
  for (const KRuledReach &m : reach) {
    if (!m.moved || !across(m)) {
      continue;
    }
    for (const KRuledReach &o : reach) {
      if (o.moved || !across(o)) {
        continue;
      }
      const float was = m.was - o.mean;
      /* The narrowest the face gets, along the moved edge: where it comes closest to the other
       * edge on the side it was on. Gone or turned over there: the face vanishes, all round or
       * along part of the rim, a change of topology (L4 routes it). Still there but narrower than
       * the tolerance: a face no sheet can hold, and no topology to change. */
      const float now = (was >= 0.0f) ? m.lo - o.mean : m.hi - o.mean;
      const bool vanishes = was * now <= 0.0f || fabsf(now) * length <= 0.1f * tol;
      if (!vanishes && fabsf(now) * length <= tol) {
        *r_err = "The offset would leave a face next to it thinner than the tolerance";
        return KStage::Failed;
      }
      if (vanishes) {
        const int edges[2] = {m.edge->edge_id, o.edge->edge_id};
        *r_err = ko.event.raise(KTopologyEvent::Kind::FaceVanishes,
                                0,
                                face->face_id,
                                Span<int>(edges, int64_t(std::size(edges))),
                                "The offset would remove a face next to it",
                                ko.ob);
        return KStage::Failed;
      }
    }
  }
  /* A moved edge that left the side across the lines it lay on is a trim now. */
  for (KRuledReach &m : reach) {
    const int side = m.edge->side;
    if (!m.moved || side < 0) {
      continue;
    }
    const bool holds = (axis == 1) ? ELEM(side, CU_SHEET_SIDE_V0, CU_SHEET_SIDE_V1) :
                                     ELEM(side, CU_SHEET_SIDE_U0, CU_SHEET_SIDE_U1);
    const float value = ELEM(side, CU_SHEET_SIDE_U1, CU_SHEET_SIDE_V1) ? 1.0f : 0.0f;
    if (holds && (fabsf(m.lo - value) > 1.0e-4f || fabsf(m.hi - value) > 1.0e-4f)) {
      m.edge->side = -1;
      m.edge->t0 = 0.0f;
      m.edge->t1 = 1.0f;
    }
  }
  /* The patch runs on along its lines to hold every edge, with a margin. */
  if (lo < -1.0e-4f || hi > 1.0f + 1.0e-4f) {
    const float a = std::max(-lo, hi - 1.0f) + 0.02f;
    if (!extend_linear_carrier(cu, face->nu_index, a)) {
      *r_err = "The face next to the offset cannot grow to its moved edge";
      return KStage::Failed;
    }
    for (const KRuledReach &r : reach) {
      k_reproject_curve(cu, r.curve);
    }
  }
  return KStage::Next;
}

static KStage k_offset_ruled_neighbors(KOffset &ko, Curve *before, const char **r_err)
{
  Curve *cu = ko.cu;
  Set<int> seen;
  for (const int face_id : ko.faces) {
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      const CurveSheetEdge *partner = (edge.face_id == face_id) ?
                                          edge_by_id(cu, edge.partner_edge_id) :
                                          nullptr;
      CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
      if (other == nullptr || ko.faces.contains(other->face_id) || !seen.add(other->face_id)) {
        continue;
      }
      /* A plane grows by #k_offset_cover_planes. */
      const CurveSheetCarrier *carrier = face_carrier(cu, other);
      const int axis = k_ruled_axis(nurb_at(cu, other->nu_index));
      if (axis < 0 || (carrier != nullptr && carrier->kind == CU_SHEET_CARRIER_PLANE)) {
        continue;
      }
      const KStage stage = k_cover_ruled_face(ko, before, other, axis, r_err);
      if (stage != KStage::Next) {
        return stage;
      }
    }
  }
  return KStage::Next;
}

/**
 * Every patch whose control net the offset changed, its corners pinned to moved vertices or
 * moved to where the planes now meet, has new parameters: the UV of every curve on it goes
 * stale, also of an edge that did not move (the far edge of a side whose corner a chamfer cut
 * off). They all go onto it again, and whether they lie on its sides is measured. R3 of
 * memo/local_edit_core_plan.md. CURVESHEET_OFFSET_NO_SETTLE=1 skips this, so that a test can see
 * #k_offset_intent refuse the stale parameters.
 */
static void k_offset_settle_pcurves(KOffset &ko, Curve *before)
{
  const char *skip = std::getenv("CURVESHEET_OFFSET_NO_SETTLE");
  if (skip != nullptr && skip[0] == '1') {
    return;
  }
  /* An edge that moved on a patch the offset left alone is measured too: the side line of a
   * fillet that a moved plane now cuts inside its quarter turn is no side any more. */
  sheet_settle_pcurves(ko.cu, before);
}
