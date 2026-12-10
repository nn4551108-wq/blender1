/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Edge helpers the chain runs on: sample points, the next edge round a loop, the frame at an end, and whether an edge is shared.
 * Part of sheet_chain.inc; included there in the order the code ran in.
 */
/** The edge of a coedge is a circular arc: #sheet_fillet_one only takes straight edges. */
static bool coedge_is_arc(Curve *cu, const CurveSheetEdge *edge)
{
  FilletSweep sw;
  return coedge_sweep(cu, edge, sw) && sw.turn;
}

/** Samples of the curve of a coedge, running the way the coedge does. */
bool coedge_points(Curve *cu, const CurveSheetEdge *edge, Vector<float3> &r_pts)
{
  r_pts.clear();
  const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  if (curve == nullptr || curve->co_num < 2) {
    return false;
  }
  for (int i = 0; i < curve->co_num; i++) {
    r_pts.append(curve_co(curve, i));
  }
  if (edge->reversed) {
    std::reverse(r_pts.begin(), r_pts.end());
  }
  return true;
}

/** The coedge after `edge` in its loop, or before it. */
CurveSheetEdge *loop_step(Curve *cu, const CurveSheetEdge *edge, const int step)
{
  const Vector<CurveSheetEdge *> walk = edges_of_loop(cu, edge->loop_id);
  const int i = int(walk.first_index_of_try(const_cast<CurveSheetEdge *>(edge)));
  if (i < 0 || walk.size() < 2) {
    return nullptr;
  }
  const int n = int(walk.size());
  return walk[((i + step) % n + n) % n];
}

/** A shared edge at one of its ends: along the coedge on A, and into face A and face B. */
struct ChainFrame {
  float3 t;
  float3 da;
  float3 db;
};

/** #ChainFrame of the edge of coedge `ea` at its start or at its end. */
static bool chain_frame(Curve *cu, const CurveSheetEdge *ea, const bool at_end, ChainFrame &r)
{
  const CurveSheetEdge *eb = edge_by_id(cu, ea->partner_edge_id);
  if (eb == nullptr || eb->curve_id != ea->curve_id || ea->curve_id == 0) {
    return false;
  }
  const CurveSheetFace *fa = face_by_id(cu, ea->face_id);
  const CurveSheetFace *fb = face_by_id(cu, eb->face_id);
  const Nurb *na = (fa != nullptr) ? nurb_at(cu, fa->nu_index) : nullptr;
  const Nurb *nb = (fb != nullptr) ? nurb_at(cu, fb->nu_index) : nullptr;
  if (!is_face_nurb(na) || !is_face_nurb(nb)) {
    return false;
  }
  Vector<float3> pts;
  if (!coedge_points(cu, ea, pts)) {
    return false;
  }
  float len = 0.0f;
  for (int i = 0; i + 1 < pts.size(); i++) {
    len += math::distance(pts[i], pts[i + 1]);
  }
  /* UV of every sample on each face, in the coedge's own direction. */
  Vector<float2> uv_a, uv_b;
  if (!coedge_uv(cu, ea, uv_a) || !coedge_uv(cu, eb, uv_b) || uv_a.size() != pts.size() ||
      uv_b.size() != pts.size())
  {
    return false;
  }
  /* The partner runs the other way. */
  std::reverse(uv_b.begin(), uv_b.end());
  const int count = int(pts.size());
  /* Direction of the samples at `i`: from the samples around it that are apart. A split puts
   * a sample on top of an end, so the neighbors can coincide. */
  auto tangent_at = [&](const int i) {
    for (int k = 1; k < count; k++) {
      const float3 d = pts[std::min(i + k, count - 1)] - pts[std::max(i - k, 0)];
      if (math::length_squared(d) > 1.0e-18f) {
        return math::normalize(d);
      }
    }
    return float3(0.0f);
  };
  /* Which way round each face leaves the edge, seen from the middle of the edge, where a
   * probe across the edge is far from the faces around its ends. The sign makes
   * `sign * cross(n, t)` point into the face. */
  const int m = count / 2;
  float3 n_a, n_b, d_a, d_b;
  if (!carrier_normal_uv(na, uv_a[m], n_a) || !carrier_normal_uv(nb, uv_b[m], n_b) ||
      !face_inward_dir(cu, fa, na, n_a, tangent_at(m), pts[m], len, d_a) ||
      !face_inward_dir(cu, fb, nb, n_b, tangent_at(m), pts[m], len, d_b))
  {
    return false;
  }
  /* Point both normals the way that makes the inward direction `cross(n, t)`, then carry
   * them sample by sample to the end: the normal of a smooth face turns little between
   * neighboring samples, so keeping it on the same side as the last one never flips it,
   * not on a closed carrier nor along an edge that turns half way round. */
  if (math::dot(d_a, math::cross(n_a, tangent_at(m))) < 0.0f) {
    n_a = -n_a;
  }
  if (math::dot(d_b, math::cross(n_b, tangent_at(m))) < 0.0f) {
    n_b = -n_b;
  }
  const int end = at_end ? count - 1 : 0;
  const int step = at_end ? 1 : -1;
  for (int i = m + step; i != end + step; i += step) {
    float3 a, b;
    if (!carrier_normal_uv(na, uv_a[i], a) || !carrier_normal_uv(nb, uv_b[i], b)) {
      return false;
    }
    n_a = (math::dot(a, n_a) < 0.0f) ? -a : a;
    n_b = (math::dot(b, n_b) < 0.0f) ? -b : b;
  }
  /* At the end itself the tangent is where the tangent planes of the faces meet, which is
   * exact where the samples of a round edge only give a chord. */
  float3 t = math::cross(n_a, n_b);
  if (math::length(t) < 1.0e-3f) {
    return false;
  }
  t = math::normalize(t);
  if (math::dot(t, tangent_at(end)) < 0.0f) {
    t = -t;
  }
  r.t = t;
  r.da = math::normalize(math::cross(n_a, t));
  r.db = math::normalize(math::cross(n_b, t));
  return true;
}

/** Whether the edge of `next` carries on the edge of `prev` tangentially at their vertex. */
static bool chain_continues(Curve *cu, const CurveSheetEdge *prev, const CurveSheetEdge *next)
{
  const float cos_max = cosf(DEG2RADF(3.0f));
  ChainFrame f0, f1;
  if (!chain_frame(cu, prev, true, f0) || !chain_frame(cu, next, false, f1)) {
    return false;
  }
  return math::dot(f0.t, f1.t) > cos_max && math::dot(f0.da, f1.da) > cos_max &&
         math::dot(f0.db, f1.db) > cos_max;
}

/** A coedge whose edge two faces share on one curve. */
static bool coedge_is_shared(Curve *cu, const CurveSheetEdge *edge)
{
  const CurveSheetEdge *partner = (edge != nullptr && edge->partner_edge_id != 0) ?
                                      edge_by_id(cu, edge->partner_edge_id) :
                                      nullptr;
  return partner != nullptr && partner->partner_edge_id == edge->edge_id &&
         partner->curve_id == edge->curve_id && edge->curve_id != 0 &&
         edge->vert_a_id != edge->vert_b_id;
}

