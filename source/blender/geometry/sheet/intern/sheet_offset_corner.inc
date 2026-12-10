/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The corners of an offset (L3.2 of memo/local_edit_core_plan.md): where the carriers around a
 * vertex meet after the move. A corner ends in one of three states:
 * - Ready: one point on every carrier around the vertex, within the tolerance.
 * - TopologyEvent: four or more carriers that meet three at a time but not in one point. The
 *   vertex has to split into an edge, which is the region rebuild's job (L4).
 * - Failed: the carriers do not meet near the corner, or meet only where they are tangent.
 * Each one says how many carriers it had and candidates it tried, the rank of the carriers'
 * normals at the point, and the largest distance from them.
 *
 * A line across a cylinder meets it twice, and where the line was tangent to it (a plane beside
 * a fillet) both points are as far from the old corner. The point kept is the one that keeps
 * every edge at the corner as convex or as concave as it was. An edge that was tangent has no
 * angle to keep; it is read a little way into its faces, where the fillet's curvature gives it
 * one: an outer fillet turns convex, an inner one concave.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

static const char *k_corner_state_name(const KCornerState state)
{
  switch (state) {
    case KCornerState::Ready:
      return "ready";
    case KCornerState::TopologyEvent:
      return "topology-event";
    default:
      return "failed";
  }
}

/** A carrier around a corner, before and after the offset, and its outward side. */
struct KAround {
  KPlane was;
  KPlane now;
  /** A plane's outward normal. */
  float3 outward{0.0f};
  /** A cylinder or a cone: +1 when the outward normal points away from the axis, -1 to it. */
  float axial_sign = 1.0f;
  int face_id = 0;

  float3 normal(const KPlane &law, const float3 &p) const
  {
    return law.cylinder ? k_law_axial_normal(law, p) * axial_sign : outward;
  }
};

struct KCorner {
  int vert_id = 0;
  KCornerState state = KCornerState::Failed;
  /** Why it is not Ready. */
  const char *why = "";
  float3 from{0.0f};
  float3 to{0.0f};
  int carriers = 0;
  int candidates = 0;
  /** The rank of the outward normals of the carriers at `to`, and the largest distance of `to`
   * from them. For a corner that failed, at the nearest place tried. */
  int rank = 0;
  float residual = 0.0f;
  /** Edges at the corner whose convexity the point kept does not keep. */
  int flips = 0;
  Vector<int> edge_ids;
};

/** How many of `normals` point in independent directions, 0 to 3. */
static int k_normals_rank(const Span<float3> normals)
{
  constexpr float eps = 1.0e-2f;
  if (normals.is_empty()) {
    return 0;
  }
  const float3 a = math::normalize(normals[0]);
  float3 plane(0.0f);
  for (const float3 &n : normals) {
    const float3 c = math::cross(a, math::normalize(n));
    if (math::length(c) > eps) {
      plane = math::normalize(c);
      break;
    }
  }
  if (math::length_squared(plane) == 0.0f) {
    return 1;
  }
  for (const float3 &n : normals) {
    if (fabsf(math::dot(math::normalize(n), plane)) > eps) {
      return 3;
    }
  }
  return 2;
}

/** The sample of `curve` next to the end at `vert_id`, and the direction from that end into it. */
static bool k_curve_leaves(const CurveSheetCurve *curve,
                           const int vert_id,
                           float3 &r_next,
                           float3 &r_dir)
{
  if (curve == nullptr || curve->co == nullptr || curve->co_num < 2 ||
      curve->vert_a_id == curve->vert_b_id)
  {
    return false;
  }
  const bool at_a = curve->vert_a_id == vert_id;
  if (!at_a && curve->vert_b_id != vert_id) {
    return false;
  }
  const float3 end = curve_co(curve, at_a ? 0 : curve->co_num - 1);
  r_next = curve_co(curve, at_a ? 1 : curve->co_num - 2);
  const float3 d = r_next - end;
  if (math::length_squared(d) < 1.0e-20f) {
    return false;
  }
  r_dir = math::normalize(d);
  return true;
}

/**
 * One edge at a corner, with its two faces among the carriers there: the direction it leaves the
 * corner, and points of each face a little way from the corner, off the edge.
 */
struct KCornerEdge {
  int edge_id = 0;
  int f = -1;
  int g = -1;
  float3 dir{0.0f};
  float3 near_f{0.0f};
  float3 near_g{0.0f};
  /** The sign of its convexity before the offset, 0 when it has none to keep. */
  float sign = 0.0f;
};

/** Convexity of an edge with outward normals `nf`, `ng` that leaves the corner along `dir`. */
static float k_edge_convexity(const float3 &nf, const float3 &ng, const float3 &dir)
{
  return math::dot(math::cross(nf, ng), dir);
}

/** The carriers around `vert_id`, each one once, and the edges there between two of them. */
static void k_corner_gather(const KOffset &ko,
                            const int vert_id,
                            Vector<KAround> &r_around,
                            Vector<KCornerEdge> &r_edges,
                            Vector<int> &r_edge_ids)
{
  Curve *cu = ko.cu;
  Map<int, int> by_face;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.vert_a_id != vert_id && edge.vert_b_id != vert_id) {
      continue;
    }
    const CurveSheetFace *face = face_by_id(cu, edge.face_id);
    const CurveSheetCarrier *carrier = (face != nullptr) ? face_carrier(cu, face) : nullptr;
    KAround a;
    if (face == nullptr || !k_read_law(carrier, a.was) || !ko.plane_of_face(face, a.now)) {
      continue;
    }
    int index = -1;
    for (int i = 0; i < r_around.size(); i++) {
      if (r_around[i].was.carrier_id == a.was.carrier_id) {
        index = i;
      }
    }
    if (index < 0) {
      a.face_id = face->face_id;
      if (a.was.cylinder) {
        a.axial_sign = k_axial_outward(cu, face, a.was);
      }
      else {
        a.outward = k_outward(cu, face, a.was.n);
      }
      index = int(r_around.size());
      r_around.append(a);
    }
    by_face.add(face->face_id, index);
  }
  Set<int> curves;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if ((edge.vert_a_id != vert_id && edge.vert_b_id != vert_id) || !curves.add(edge.curve_id)) {
      continue;
    }
    r_edge_ids.append(edge.edge_id);
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    KCornerEdge e;
    e.edge_id = edge.edge_id;
    e.f = by_face.lookup_default(edge.face_id, -1);
    e.g = (partner != nullptr) ? by_face.lookup_default(partner->face_id, -1) : -1;
    float3 next;
    if (e.f < 0 || e.g < 0 || e.f == e.g ||
        !k_curve_leaves(curve_by_id(cu, edge.curve_id), vert_id, next, e.dir))
    {
      continue;
    }
    /* A point of each face off this edge: the next sample of another edge of that face here. */
    const CurveSheetVertex *vert = vert_by_id(cu, vert_id);
    e.near_f = e.near_g = float3(vert->co);
    for (const CurveSheetEdge &other : cu->sheet_edges) {
      if (other.curve_id == edge.curve_id ||
          (other.vert_a_id != vert_id && other.vert_b_id != vert_id))
      {
        continue;
      }
      float3 at, dir;
      if (!k_curve_leaves(curve_by_id(cu, other.curve_id), vert_id, at, dir)) {
        continue;
      }
      if (other.face_id == edge.face_id) {
        e.near_f = at;
      }
      else if (partner != nullptr && other.face_id == partner->face_id) {
        e.near_g = at;
      }
    }
    const KAround &f = r_around[e.f];
    const KAround &g = r_around[e.g];
    const float before = k_edge_convexity(
        f.normal(f.was, e.near_f), g.normal(g.was, e.near_g), e.dir);
    e.sign = (fabsf(before) > 1.0e-4f) ? ((before > 0.0f) ? 1.0f : -1.0f) : 0.0f;
    r_edges.append(e);
  }
}

/** Every point where three of the carriers meet after the offset. */
static void k_corner_candidates(const Span<KAround> around,
                                const float tol,
                                Vector<float3> &r_points,
                                float &r_gap)
{
  r_gap = 1.0e30f;
  auto add = [&](const float3 &p) {
    for (const float3 &q : r_points) {
      if (math::distance(p, q) <= tol) {
        return;
      }
    }
    r_points.append(p);
  };
  for (int i = 0; i < around.size(); i++) {
    for (int j = i + 1; j < around.size(); j++) {
      for (int k = j + 1; k < around.size(); k++) {
        const KPlane *laws[3] = {&around[i].now, &around[j].now, &around[k].now};
        const KPlane *axial = nullptr;
        const KPlane *flat[2] = {nullptr, nullptr};
        int flats = 0;
        bool two_axial = false;
        for (const KPlane *law : laws) {
          if (law->cylinder) {
            two_axial |= axial != nullptr;
            axial = law;
          }
          else {
            flat[flats++] = law;
          }
        }
        if (two_axial) {
          continue;
        }
        if (axial == nullptr) {
          float3 p;
          if (k_planes_meet(*laws[0], *laws[1], *laws[2], p)) {
            add(p);
            r_gap = 0.0f;
          }
          continue;
        }
        Vector<float3> points;
        float gap;
        k_two_planes_axial_roots(*flat[0], *flat[1], *axial, points, &gap);
        r_gap = std::min(r_gap, gap);
        for (const float3 &p : points) {
          add(p);
        }
      }
    }
  }
}

/**
 * The two-carrier rules: a closed rim's vertex stays at its azimuth on the moved wall and the
 * face across it; with two round carriers (a bore under its chamfer) the moved one is met. A
 * moved carrier beside a free face meets it where the edge between them runs (#k_meet_free).
 */
static bool k_corner_two_carriers(const KOffset &ko,
                                  const int vert_id,
                                  const Span<KAround> around,
                                  const float3 &from,
                                  float3 &r_to,
                                  const char **r_why)
{
  Curve *cu = ko.cu;
  const KPlane *cyl = nullptr;
  const KPlane *flat = nullptr;
  const KPlane *moved = nullptr;
  for (const KAround &a : around) {
    if (a.now.cylinder && (cyl == nullptr || ko.planes.contains(a.now.carrier_id))) {
      cyl = &a.now;
    }
    else {
      flat = &a.now;
    }
    if (ko.planes.contains(a.now.carrier_id)) {
      moved = &a.now;
    }
  }
  if (cyl != nullptr && flat != nullptr && k_on_cylinder_plane(*cyl, *flat, from, r_to)) {
    return true;
  }
  /* The edge from a moved face to a free one at this vertex: the meeting along it. */
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (moved == nullptr || (edge.vert_a_id != vert_id && edge.vert_b_id != vert_id)) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetFace *face = face_by_id(cu, edge.face_id);
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    KPlane law;
    if (partner == nullptr || face == nullptr || curve == nullptr || curve->co_num < 2 ||
        ko.faces.contains(face->face_id) || !ko.faces.contains(partner->face_id) ||
        k_read_law(face_carrier(cu, face), law))
    {
      continue;
    }
    const int i = (curve->vert_a_id == vert_id) ? 0 : curve->co_num - 1;
    const KSlice s = k_meet_free(*moved,
                                 nurb_at(cu, face->nu_index),
                                 from,
                                 k_curve_tangent(curve, i),
                                 k_curve_uv_on(curve, &edge, i),
                                 ko.tol);
    if (s.state == KSliceState::Ready) {
      r_to = s.point;
      return true;
    }
    *r_why = (s.state == KSliceState::Tangent) ?
                 "The moved face only touches the face beside it at the corner" :
                 "The moved face does not meet the face beside it at the corner";
  }
  if (cyl == nullptr) {
    return false;
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.vert_a_id != vert_id && edge.vert_b_id != vert_id) {
      continue;
    }
    const CurveSheetFace *face = face_by_id(cu, edge.face_id);
    if (face == nullptr || ko.faces.contains(face->face_id)) {
      continue;
    }
    if (k_on_cylinder_nurb(*cyl, nurb_at(cu, face->nu_index), from, ko.tol, r_to)) {
      return true;
    }
  }
  return false;
}

/** The new place of `vert_id` after the carriers moved, in one of the three states. */
static KCorner k_corner_solve(const KOffset &ko, const int vert_id)
{
  KCorner c;
  c.vert_id = vert_id;
  const CurveSheetVertex *vert = vert_by_id(ko.cu, vert_id);
  if (vert == nullptr) {
    c.why = "A corner of the face is missing";
    return c;
  }
  c.from = c.to = float3(vert->co);
  Vector<KAround> around;
  Vector<KCornerEdge> edges;
  k_corner_gather(ko, vert_id, around, edges, c.edge_ids);
  c.carriers = int(around.size());
  auto measure = [&](const float3 &p, int &r_rank, float &r_residual) {
    Vector<float3> normals;
    r_residual = 0.0f;
    for (const KAround &a : around) {
      normals.append(a.normal(a.now, p));
      r_residual = std::max(r_residual, k_law_distance(a.now, p));
    }
    r_rank = k_normals_rank(normals);
  };
  if (around.size() < 3) {
    c.why = "The corner is not the meeting of three carriers";
    if (!k_corner_two_carriers(ko, vert_id, around, c.from, c.to, &c.why)) {
      return c;
    }
    measure(c.to, c.rank, c.residual);
    c.candidates = 1;
    c.state = KCornerState::Ready;
    return c;
  }
  Vector<float3> points;
  float gap = 1.0e30f;
  k_corner_candidates(around, ko.tol, points, gap);
  c.candidates = int(points.size());
  if (points.is_empty()) {
    /* Nothing meets: tangent when the nearest miss is within the tolerance, else apart. */
    c.residual = gap;
    c.why = (gap <= std::max(ko.tol, k_tangent_miss)) ?
                "The offset carriers meet only where they are tangent at the corner" :
                "The offset carriers do not meet at the corner";
    return c;
  }
  /* A root of a line tangent to a fillet was put on the fillet, up to a rounding error off the
   * two planes. */
  const float on_all = std::max(ko.tol, k_tangent_miss);
  int best = -1;
  int best_flips = 0;
  float best_d = 0.0f;
  for (int i = 0; i < points.size(); i++) {
    int rank;
    float residual;
    measure(points[i], rank, residual);
    if (residual > on_all) {
      continue;
    }
    int flips = 0;
    for (const KCornerEdge &e : edges) {
      if (e.sign == 0.0f) {
        continue;
      }
      const KAround &f = around[e.f];
      const KAround &g = around[e.g];
      const float now = k_edge_convexity(
          f.normal(f.now, points[i]), g.normal(g.now, points[i]), e.dir);
      flips += int(fabsf(now) > 1.0e-4f && now * e.sign < 0.0f);
    }
    const float d = math::distance_squared(points[i], c.from);
    if (best < 0 || flips < best_flips || (flips == best_flips && d < best_d)) {
      best = i;
      best_flips = flips;
      best_d = d;
    }
  }
  if (best < 0) {
    /* Three at a time they meet, all together they do not: the corner becomes an edge. */
    float nearest = 1.0e30f;
    for (const float3 &p : points) {
      int rank;
      float residual;
      measure(p, rank, residual);
      if (residual < nearest) {
        nearest = residual;
        c.rank = rank;
        c.to = p;
      }
    }
    c.residual = nearest;
    c.state = KCornerState::TopologyEvent;
    c.why = "The carriers around a corner no longer meet in one point";
    return c;
  }
  c.to = points[best];
  c.flips = best_flips;
  measure(c.to, c.rank, c.residual);
  c.state = KCornerState::Ready;
  return c;
}

/** One `CURVESHEET_OFFSET_CORNER` line when the audit is on, and always for a corner that is not
 * Ready. */
static void k_corner_log(const KOffset &ko, const KCorner &c)
{
  const char *audit = std::getenv("CURVESHEET_VALIDATE");
  const bool audit_on = audit != nullptr && audit[0] != '\0' &&
                        !(audit[0] == '0' && audit[1] == '\0');
  if (!audit_on && c.state == KCornerState::Ready) {
    return;
  }
  fprintf(stderr,
          "CURVESHEET_OFFSET_CORNER vert=%d state=%s carriers=%d candidates=%d rank=%d "
          "residual=%.3g flips=%d move=%.4g why=\"%s\" object=\"%s\"\n",
          c.vert_id,
          k_corner_state_name(c.state),
          c.carriers,
          c.candidates,
          c.rank,
          c.residual,
          c.flips,
          math::distance(c.from, c.to),
          c.why,
          ko.ob->id.name + 2);
}

/** Where every corner of the offset faces goes (#k_corner_solve). The first corner that is not
 * Ready ends the offset in place. */
static bool k_offset_corners(KOffset &ko, const char **r_err)
{
  Curve *cu = ko.cu;
  Vector<int> vert_ids;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (!ko.faces.contains(edge.face_id)) {
      continue;
    }
    for (const int vert_id : {edge.vert_a_id, edge.vert_b_id}) {
      if (vert_id != 0 && !vert_ids.contains(vert_id)) {
        vert_ids.append(vert_id);
      }
    }
  }
  for (const int vert_id : vert_ids) {
    const KCorner c = k_corner_solve(ko, vert_id);
    k_corner_log(ko, c);
    if (c.state == KCornerState::TopologyEvent) {
      *r_err = ko.event.raise(
          KTopologyEvent::Kind::VertexSplits, vert_id, 0, c.edge_ids, c.why, ko.ob);
      /* #sheet_offset_faces hands it to the tool: each corner of the swept block meets only the
       * two faces across the edges there, so the vertex splits there by itself. */
      return false;
    }
    if (c.state != KCornerState::Ready) {
      *r_err = c.why;
      return false;
    }
    ko.moves.append({vert_id, c.from, c.to});
  }
  return true;
}
