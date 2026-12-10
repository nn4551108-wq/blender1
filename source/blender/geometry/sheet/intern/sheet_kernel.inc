/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Draft, delete-and-heal, shell, mirror and a plane split (K3, K4, K2, K6).
 * Offset's plane meeting is in sheet_offset.inc, included just above.
 * Part of sheet_kernel.cc.
 */

static float3 k_rotate_about(const float3 &v, float3 axis, const float angle)
{
  if (math::length_squared(axis) < 1.0e-12f) {
    return v;
  }
  axis = math::normalize(axis);
  return v * cosf(angle) + math::cross(axis, v) * sinf(angle) +
         axis * math::dot(axis, v) * (1.0f - cosf(angle));
}

Nurb *k_quad_nurb(const float3 &a, const float3 &b, const float3 &c, const float3 &d)
{
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = 2;
  nu->pntsv = 2;
  nu->orderu = 2;
  nu->orderv = 2;
  nu->resolu = 4;
  nu->resolv = 4;
  nu->flag = CU_SMOOTH;
  nu->flagu = CU_NURB_ENDPOINT;
  nu->flagv = CU_NURB_ENDPOINT;
  nu->bp = MEM_calloc_arrayN<BPoint>(4, __func__);
  const float3 p[4] = {a, b, c, d};
  for (int i = 0; i < 4; i++) {
    copy_v3_v3(nu->bp[i].vec, p[i]);
    nu->bp[i].vec[3] = 1.0f;
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

/** `co` and `weight` are `nu_count * nv_count`, index `u + v * nu_count`. */
static Nurb *k_weighted_grid(const int nu_count,
                             const int nv_count,
                             const int order_u,
                             const int order_v,
                             const Span<float3> co,
                             const Span<float> weight)
{
  if (nu_count < 2 || nv_count < 2 || co.size() != nu_count * nv_count ||
      weight.size() != co.size())
  {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = nu_count;
  nu->pntsv = nv_count;
  nu->orderu = short(order_u);
  nu->orderv = short(order_v);
  nu->resolu = 8;
  nu->resolv = 4;
  nu->flag = CU_SMOOTH;
  nu->flagu = CU_NURB_ENDPOINT;
  nu->flagv = CU_NURB_ENDPOINT;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(nu_count * nv_count), __func__);
  for (int i = 0; i < nu_count * nv_count; i++) {
    copy_v3_v3(nu->bp[i].vec, co[i]);
    nu->bp[i].vec[3] = weight[i];
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

static void k_aim_nurb(Nurb *nu, const float3 &want)
{
  if (nu == nullptr || nu->bp == nullptr || nu->pntsu < 2 || nu->pntsv < 2) {
    return;
  }
  const float3 a(nu->bp[0].vec);
  const float3 b(nu->bp[1].vec);
  const float3 c(nu->bp[nu->pntsu].vec);
  if (math::dot(math::cross(b - a, c - a), want) < 0.0f) {
    flip_face_nurb(nu);
  }
}

#include "sheet_offset_clip.inc"

static bool k_face_loop(Curve *cu, const int face_id, Vector<int> &r_verts)
{
  Vector<const CurveSheetEdge *> edges;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face_id) {
      edges.append(&edge);
    }
  }
  if (edges.is_empty()) {
    return false;
  }
  std::sort(edges.begin(), edges.end(), [](const CurveSheetEdge *a, const CurveSheetEdge *b) {
    return a->loop_order < b->loop_order;
  });
  r_verts.clear();
  for (const CurveSheetEdge *edge : edges) {
    r_verts.append(edge->vert_a_id);
  }
  return !r_verts.is_empty();
}

/** Radius of a drafted cylinder at height `along` the axis, measured from `origin`. */
static float k_draft_radius(const float radius,
                            const float height_min,
                            const float along,
                            const float angle)
{
  return radius + (along - height_min) * std::tan(angle);
}

/**
 * A drafted face that meets a fillet or chamfer must take that face with it. Drafting the
 * support alone would pull the tangent chain apart.
 */
static bool sheet_draft_includes_fillet(Curve *cu, const Span<int> face_ids, const char **r_err)
{
  for (const int face_id : face_ids) {
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id || edge.partner_edge_id == 0) {
        continue;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      if (partner == nullptr || face_ids.contains(partner->face_id)) {
        continue;
      }
      for (const CurveSheetTag &tag : cu->sheet_tags) {
        if (tag.elem_kind == CU_SHEET_TAG_FACE && tag.elem_id == partner->face_id &&
            ELEM(tag.role, CU_SHEET_ROLE_FILLET, CU_SHEET_ROLE_CHAMFER))
        {
          *r_err = "Draft the tangent fillet with the face";
          return false;
        }
      }
    }
  }
  return true;
}

/**
 * The circles where a drafted cylinder meets its caps, and the caps grown so the new circle
 * still lies on them. Control points of the wall were already scaled about the axis.
 */
static void k_draft_cylinder_rims(Curve *cu,
                                  const int face_id,
                                  const float3 &origin,
                                  const float3 &axis,
                                  const float radius,
                                  const float height_min,
                                  const float angle)
{
  const float3 ax = math::normalize(axis);
  auto place = [&](const float3 &p) {
    const float along = math::dot(p - origin, ax);
    const float3 radial = (p - origin) - ax * along;
    const float rd = math::length(radial);
    const float grown = k_draft_radius(radius, height_min, along, angle);
    if (rd <= 1.0e-8f || grown <= 1.0e-6f) {
      return p;
    }
    return origin + ax * along + radial * (grown / rd);
  };
  Set<int> verts;
  Set<int> curves;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    if (edge.vert_a_id != 0) {
      verts.add(edge.vert_a_id);
    }
    if (edge.vert_b_id != 0) {
      verts.add(edge.vert_b_id);
    }
    curves.add(edge.curve_id);
  }
  for (const int vert_id : verts) {
    if (CurveSheetVertex *vert = vert_by_id(cu, vert_id)) {
      const float3 next = place(float3(vert->co));
      vert_set(vert, next);
    }
  }
  for (const int curve_id : curves) {
    CurveSheetCurve *curve = curve_by_id(cu, curve_id);
    if (curve == nullptr || curve->co == nullptr || curve->co_num < 2) {
      continue;
    }
    float along = 0.0f;
    for (int i = 0; i < curve->co_num; i++) {
      const float3 next = place(curve_co(curve, i));
      copy_v3_v3(&curve->co[size_t(i) * 3], next);
      along += math::dot(next - origin, ax);
    }
    along /= float(curve->co_num);
    const float grown = k_draft_radius(radius, height_min, along, angle);
    const float h0 = math::dot(curve_co(curve, 0) - origin, ax);
    const float h1 = math::dot(curve_co(curve, curve->co_num - 1) - origin, ax);
    if (fabsf(h1 - h0) > std::max(radius, 1.0f) * 1.0e-3f) {
      /* A ruling of the cone, not one of its circular ends. */
      curve_set_line(curve,
                     curve_co(curve, 0),
                     curve_co(curve, curve->co_num - 1) - curve_co(curve, 0),
                     sheet_tol_of(cu),
                     0);
    }
    else {
      curve_set_circle(curve, origin + ax * along, ax, grown, sheet_tol_of(cu), 0);
    }
    /* The cap this circle trims has to reach past the new radius. */
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.curve_id != curve_id || edge.face_id == face_id) {
        continue;
      }
      const CurveSheetFace *cap = face_by_id(cu, edge.face_id);
      Nurb *nu = (cap != nullptr) ? nurb_at(cu, cap->nu_index) : nullptr;
      if (nu == nullptr || nu->bp == nullptr) {
        continue;
      }
      const int count = nu->pntsu * std::max(nu->pntsv, 1);
      float max_r = 0.0f;
      for (int i = 0; i < count; i++) {
        const float3 p(nu->bp[i].vec);
        const float3 radial = (p - origin) - ax * math::dot(p - origin, ax);
        max_r = std::max(max_r, math::length(radial));
      }
      const float need = grown * 1.02f * sqrtf(2.0f);
      if (max_r > 1.0e-8f && max_r < need) {
        const float scale = need / max_r;
        for (int i = 0; i < count; i++) {
          const float3 p(nu->bp[i].vec);
          const float along_p = math::dot(p - origin, ax);
          const float3 radial = (p - origin) - ax * along_p;
          copy_v3_v3(nu->bp[i].vec, origin + ax * along_p + radial * scale);
        }
      }
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (!verts.contains(edge.vert_a_id) && !verts.contains(edge.vert_b_id)) {
      continue;
    }
    if (const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id)) {
      copy_v3_v3(edge.a, va->co);
    }
    if (const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id)) {
      copy_v3_v3(edge.b, vb->co);
    }
  }
}

/** A face across one of a round's edges, and the length of the edge they share. */
struct KSide {
  int face_id;
  float length;
};

/**
 * The faces across the edges of `face_id`, the longest shared edge first. For a fillet or
 * chamfer the first two are the faces it runs between and the rest are the caps at its ends.
 */
static void k_round_sides(Curve *cu, const int face_id, Vector<KSide> &r_sides)
{
  r_sides.clear();
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id || edge.partner_edge_id == 0) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (partner == nullptr || curve == nullptr || curve->co_num < 2) {
      continue;
    }
    const float length = math::distance(curve_co(curve, 0), curve_co(curve, curve->co_num - 1));
    bool known = false;
    for (KSide &side : r_sides) {
      if (side.face_id == partner->face_id) {
        side.length = std::max(side.length, length);
        known = true;
      }
    }
    if (!known) {
      r_sides.append({partner->face_id, length});
    }
  }
  std::sort(r_sides.begin(), r_sides.end(), [](const KSide &a, const KSide &b) {
    return a.length > b.length;
  });
}

bool k_face_has_role(const Curve *cu, const int face_id, const Span<short> roles)
{
  for (const CurveSheetTag &tag : cu->sheet_tags) {
    if (tag.elem_kind == CU_SHEET_TAG_FACE && tag.elem_id == face_id && roles.contains(tag.role)) {
      return true;
    }
  }
  return false;
}

/** A fillet or chamfer between two planes, to be made again on the edge they meet in. */
struct KRound {
  int face_id = 0;
  int support[2] = {0, 0};
  /** The radius of a fillet. For a chamfer, how far it cuts into each support. */
  float distance[2] = {0.0f, 0.0f};
  bool chamfer = false;
};

/** What the round `face_id` is, measured before it is taken off. */
static bool k_round_measure(Curve *cu, const int face_id, KRound &r_round, const char **r_err)
{
  const char *msg = "Draft can only take a fillet or chamfer that runs between two planes";
  Vector<KSide> sides;
  k_round_sides(cu, face_id, sides);
  const CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr || sides.size() < 2) {
    *r_err = msg;
    return false;
  }
  KPlane plane[2];
  for (int s = 0; s < 2; s++) {
    const CurveSheetFace *support = face_by_id(cu, sides[s].face_id);
    if (support == nullptr || !k_read_plane(face_carrier(cu, support), plane[s]) ||
        plane[s].cylinder)
    {
      *r_err = msg;
      return false;
    }
    r_round.support[s] = sides[s].face_id;
  }
  r_round.face_id = face_id;
  r_round.chamfer = k_face_has_role(cu, face_id, {CU_SHEET_ROLE_CHAMFER});
  KPlane own;
  const bool read = k_read_plane(face_carrier(cu, face), own);
  if (!r_round.chamfer) {
    if (!read || !own.cylinder || own.radius <= 1.0e-8f) {
      *r_err = "Draft can only put back a fillet of one radius";
      return false;
    }
    r_round.distance[0] = r_round.distance[1] = own.radius;
    return true;
  }
  /* A chamfer cuts each support at its own distance from the corner the two planes make. */
  const float3 dir = math::cross(plane[0].n, plane[1].n);
  if (math::length_squared(dir) < 1.0e-12f) {
    *r_err = msg;
    return false;
  }
  for (int s = 0; s < 2; s++) {
    float distance = -1.0f;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      if (edge.face_id != face_id || partner == nullptr ||
          partner->face_id != r_round.support[s] || curve == nullptr || curve->co_num < 1)
      {
        continue;
      }
      KPlane across;
      across.n = math::normalize(dir);
      across.o = curve_co(curve, curve->co_num / 2);
      float3 corner;
      if (k_planes_meet(plane[0], plane[1], across, corner)) {
        distance = math::distance(across.o, corner);
      }
      break;
    }
    if (distance <= 1.0e-8f) {
      *r_err = msg;
      return false;
    }
    r_round.distance[s] = distance;
  }
  return true;
}

/** The coedge on `face_a` whose partner is on `face_b`, or 0. */
static int k_edge_between(Curve *cu, const int face_a, const int face_b)
{
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    if (edge.face_id == face_a && partner != nullptr && partner->face_id == face_b) {
      return edge.edge_id;
    }
  }
  return 0;
}

/** Draft the planar faces `face_ids` about `neutral_id`. Rounds are taken care of by the caller.
 */
static bool sheet_draft_planes(Object *ob,
                               const Span<int> face_ids,
                               const int neutral_id,
                               const float default_angle,
                               const char **r_err,
                               const Span<std::pair<int, float>> face_angles = {})
{
  if (face_ids.is_empty()) {
    *r_err = "Draft needs a planar face";
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *neutral = face_by_id(cu, neutral_id);
  KPlane neutral_plane;
  if (neutral == nullptr || !k_read_plane(face_carrier(cu, neutral), neutral_plane) ||
      neutral_plane.cylinder)
  {
    *r_err = "Draft needs a planar face to hinge on";
    return false;
  }
  float3 center(0.0f);
  int count = 0;
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    center += float3(vert.co);
    count++;
  }
  if (count == 0) {
    *r_err = "Draft needs a body";
    return false;
  }
  center /= float(count);

  struct Hinge {
    int carrier_id;
    float3 origin;
    float3 dir;
    float3 normal;
  };
  Vector<Hinge> hinges;
  for (const int face_id : face_ids) {
    float angle = default_angle;
    for (const auto &[id, value] : face_angles) {
      if (id == face_id) {
        angle = value;
        break;
      }
    }
    if (face_id == neutral_id) {
      continue;
    }
    CurveSheetFace *face = face_by_id(cu, face_id);
    CurveSheetCarrier *carrier = face_carrier(cu, face);
    KPlane plane;
    if (face == nullptr || !k_read_plane(carrier, plane)) {
      *r_err = "Draft works on planar faces and cylinders so far";
      return false;
    }
    if (plane.cylinder) {
      const float3 axis = math::normalize(plane.axis);
      Nurb *nu = nurb_at(cu, carrier->nu_index);
      if (nu == nullptr || nu->bp == nullptr || plane.radius <= 1.0e-8f) {
        *r_err = "Draft works on planar faces and cylinders so far";
        return false;
      }
      /* Scale each cross-section by the same factor. A rational circle's off-curve
       * points stay off the circle, so the section stays round at the new radius. */
      const int count_bp = nu->pntsu * nu->pntsv;
      float height_min = 1.0e30f;
      float height_max = -1.0e30f;
      for (int i = 0; i < count_bp; i++) {
        const float along = math::dot(float3(nu->bp[i].vec) - plane.o, axis);
        height_min = std::min(height_min, along);
        height_max = std::max(height_max, along);
      }
      if (k_draft_radius(plane.radius, height_min, height_min, angle) <= 1.0e-4f ||
          k_draft_radius(plane.radius, height_min, height_max, angle) <= 1.0e-4f)
      {
        *r_err = "The draft would pinch the cylinder shut";
        return false;
      }
      for (int i = 0; i < count_bp; i++) {
        const float3 p(nu->bp[i].vec);
        const float along = math::dot(p - plane.o, axis);
        const float3 radial = (p - plane.o) - axis * along;
        const float scale = k_draft_radius(plane.radius, height_min, along, angle) / plane.radius;
        copy_v3_v3(nu->bp[i].vec, p - radial + radial * scale);
      }
      carrier_set_cone(cu, carrier, plane.o + axis * height_min, axis, plane.radius, angle, 0);
      k_draft_cylinder_rims(cu, face_id, plane.o, axis, plane.radius, height_min, angle);
      continue;
    }
    const CurveSheetEdge *hinge_edge = nullptr;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      if (partner != nullptr && partner->face_id == neutral_id) {
        hinge_edge = &edge;
        break;
      }
    }
    if (hinge_edge == nullptr) {
      *r_err = "A drafted face does not meet the neutral face";
      return false;
    }
    const CurveSheetVertex *va = vert_by_id(cu, hinge_edge->vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, hinge_edge->vert_b_id);
    if (va == nullptr || vb == nullptr) {
      *r_err = "The hinge of the draft is missing";
      return false;
    }
    float3 dir = float3(vb->co) - float3(va->co);
    if (math::length_squared(dir) < 1.0e-12f) {
      *r_err = "The hinge of the draft is missing";
      return false;
    }
    dir = math::normalize(dir);
    const float3 origin = (float3(va->co) + float3(vb->co)) * 0.5f;
    float3 sample = center;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      if (edge.vert_a_id != hinge_edge->vert_a_id && edge.vert_a_id != hinge_edge->vert_b_id) {
        if (const CurveSheetVertex *vert = vert_by_id(cu, edge.vert_a_id)) {
          sample = float3(vert->co);
          break;
        }
      }
    }
    auto landed = [&](const float3 &normal) {
      return sample - normal * math::dot(normal, sample - origin);
    };
    const float3 n_pos = math::normalize(k_rotate_about(plane.n, dir, angle));
    const float3 n_neg = math::normalize(k_rotate_about(plane.n, dir, -angle));
    const bool pos_closer = math::distance_squared(landed(n_pos), center) <=
                            math::distance_squared(landed(n_neg), center);
    const float3 normal = (angle >= 0.0f) ? (pos_closer ? n_pos : n_neg) :
                                            (pos_closer ? n_neg : n_pos);
    copy_v3db_v3fl(carrier->normal, normal);
    copy_v3db_v3fl(carrier->origin, origin);
    hinges.append({carrier->carrier_id, origin, dir, normal});
  }
  if (hinges.is_empty()) {
    sheet_assign_kind(cu);
    sheet_sync_trims(ob, cu);
    return true;
  }

  Vector<int> vert_ids;
  for (const int face_id : face_ids) {
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face_id) {
        continue;
      }
      for (const int vert_id : {edge.vert_a_id, edge.vert_b_id}) {
        if (vert_id != 0 && !vert_ids.contains(vert_id)) {
          vert_ids.append(vert_id);
        }
      }
    }
  }
  Vector<KMoved> moves;
  for (const int vert_id : vert_ids) {
    const CurveSheetVertex *vert = vert_by_id(cu, vert_id);
    if (vert == nullptr) {
      continue;
    }
    Vector<KPlane> around;
    Vector<int> seen;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.vert_a_id != vert_id && edge.vert_b_id != vert_id) {
        continue;
      }
      const CurveSheetFace *face = face_by_id(cu, edge.face_id);
      KPlane plane;
      if (face == nullptr || !k_read_plane(face_carrier(cu, face), plane) ||
          seen.contains(plane.carrier_id))
      {
        continue;
      }
      seen.append(plane.carrier_id);
      around.append(plane);
    }
    if (around.size() < 3) {
      continue;
    }
    float3 next;
    if (!k_meet_at(around[0], around[1], around[2], float3(vert->co), next)) {
      *r_err = "The drafted faces do not meet";
      return false;
    }
    if (math::distance(next, float3(vert->co)) > 1.0e-6f) {
      moves.append({vert_id, float3(vert->co), next});
    }
  }
  k_shift_nurbs(cu, moves);
  for (const KMoved &mv : moves) {
    if (CurveSheetVertex *vert = vert_by_id(cu, mv.vert_id)) {
      vert_set(vert, mv.to);
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
    if (va != nullptr) {
      copy_v3_v3(edge.a, va->co);
    }
    if (vb != nullptr) {
      copy_v3_v3(edge.b, vb->co);
    }
  }
  Set<int> written;
  for (const KMoved &mv : moves) {
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.vert_a_id != mv.vert_id && edge.vert_b_id != mv.vert_id) {
        continue;
      }
      if (edge.curve_id == 0 || !written.add(edge.curve_id)) {
        continue;
      }
      CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      const CurveSheetVertex *va = vert_by_id(cu, curve != nullptr ? curve->vert_a_id : 0);
      const CurveSheetVertex *vb = vert_by_id(cu, curve != nullptr ? curve->vert_b_id : 0);
      if (curve == nullptr || va == nullptr || vb == nullptr) {
        continue;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      const CurveSheetFace *fa = face_by_id(cu, edge.face_id);
      const CurveSheetFace *fb = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
      k_write_intersection(curve,
                           fa != nullptr ? face_carrier(cu, fa) : nullptr,
                           fb != nullptr ? face_carrier(cu, fb) : nullptr,
                           float3(va->co),
                           float3(vb->co));
    }
  }
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  return true;
}

/**
 * Draft `requested` about `neutral_id`. A fillet or chamfer in the selection is taken off, the
 * planes are drafted, and the same round is made again on the edge they now meet in: a round
 * left on its old carrier no longer meets the tilted planes. The body is checked whether or not
 * the audit is on, and goes back as it was if the draft fails or would leave it invalid.
 * `r_rounds` gets the faces of the rounds made again.
 */
bool sheet_draft_faces(Object *ob,
                       const Span<int> requested,
                       const int neutral_id,
                       const float angle,
                       const char **r_err,
                       Vector<int> *r_rounds,
                       const Span<std::pair<int, float>> face_angles)
{
  if (face_angles.is_empty() && fabsf(angle) <= 1.0e-12f) {
    return true;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (!face_angles.is_empty()) {
    Vector<int> carriers;
    for (const int id : requested) {
      const CurveSheetFace *face = face_by_id(cu, id);
      const CurveSheetCarrier *carrier = face ? face_carrier(cu, face) : nullptr;
      KPlane plane;
      if (!face || !k_read_plane(carrier, plane) || plane.cylinder ||
          carriers.contains(plane.carrier_id) ||
          k_face_has_role(
              cu, id, {CU_SHEET_ROLE_FILLET, CU_SHEET_ROLE_CHAMFER, CU_SHEET_ROLE_CORNER}))
      {
        *r_err = "Different Draft angles require independent planar face carriers";
        return false;
      }
      carriers.append(plane.carrier_id);
    }
    for (const auto &[id, value] : face_angles) {
      if (!requested.contains(id) || !std::isfinite(value) || std::abs(value) >= float(M_PI_2)) {
        *r_err = "Draft angle table must contain finite angles below 90 degrees on selected faces";
        return false;
      }
    }
  }
  if (!sheet_draft_includes_fillet(cu, requested, r_err)) {
    return false;
  }
  Vector<KRound> rounds;
  Vector<int> planes;
  for (const int face_id : requested) {
    if (!k_face_has_role(
            cu, face_id, {CU_SHEET_ROLE_FILLET, CU_SHEET_ROLE_CHAMFER, CU_SHEET_ROLE_CORNER}))
    {
      planes.append(face_id);
      continue;
    }
    if (k_face_has_role(cu, face_id, {CU_SHEET_ROLE_CORNER})) {
      *r_err = "Draft cannot take a corner where fillets meet yet";
      return false;
    }
    KRound round;
    if (!k_round_measure(cu, face_id, round, r_err)) {
      return false;
    }
    rounds.append(round);
  }
  const SheetLocalResult result = sheet_local_commit(
      ob, [&](Curve *snapshot, SheetLocalCheck &check) {
        check.name = "draft";
        check.validate_stage = "draft.check";
        check.validate_why = "The draft would leave the body invalid";
        /* A2: each plane turned by the angle, the faces it did not ask to change stayed put. */
        check.intent = [&](Curve *was, const char **why) {
          SheetFaceIntent intent;
          intent.faces = requested;
          intent.kind = SheetFaceIntent::Kind::Tilted;
          intent.angle = angle;
      intent.face_angles = face_angles;
          intent.name = "draft";
          return sheet_face_edit_intent(was, id_cast<Curve *>(ob->data), intent, why);
        };
        for (const KRound &round : rounds) {
          const char *why = nullptr;
          if (!sheet_heal_between_planes(ob, round.face_id, &why)) {
            return SheetLocalResult::failed(
                "Draft can only take a fillet or chamfer that runs between two planes");
          }
        }
        /* L5.3: the planes it moves on the patches it was written for, and afterwards every patch
         * on its carrier and every curve on its patch (sheet_patch_settle.inc). */
        sheet_patches_as_quads(id_cast<Curve *>(ob->data), planes);
        const char *why = "Draft failed";
    if (!sheet_draft_planes(ob, planes, neutral_id, angle, &why, face_angles)) {
          return SheetLocalResult::failed(why);
        }
        sheet_patches_settle(ob, snapshot);
        for (const KRound &round : rounds) {
          cu = id_cast<Curve *>(ob->data);
          const int edge = k_edge_between(cu, round.support[0], round.support[1]);
          if (edge == 0) {
            return SheetLocalResult::failed(
                "The drafted faces no longer meet where the fillet was");
          }
          Set<int> before;
          for (const CurveSheetFace &face : cu->sheet_faces) {
            before.add(face.face_id);
          }
          FilletOpts opts;
          opts.chamfer = round.chamfer;
          opts.radius = round.distance[0];
          opts.distance_b = round.chamfer ? round.distance[1] : 0.0f;
          opts.tangent_chain = false;
          const int todo[1] = {edge};
          const FilletResult res = sheet_fillet_apply(ob, Span<int>(todo, 1), opts);
          if (res.made == 0) {
            return SheetLocalResult::failed(res.why);
          }
          cu = id_cast<Curve *>(ob->data);
          for (const CurveSheetFace &face : cu->sheet_faces) {
            if (!before.contains(face.face_id) && r_rounds != nullptr) {
              r_rounds->append(face.face_id);
            }
          }
        }
        return SheetLocalResult::done();
      });
  if (!result.ok()) {
    *r_err = result.why;
  }
  return result.ok();
}

static int k_drop_opposite_caps(Object *ob);

/** Exact quadratic rational circle, the same eight points a NURBS circle primitive uses. */
static const float k_nurb_circle[8][2] = {
    {0.0f, -1.0f},
    {-1.0f, -1.0f},
    {-1.0f, 0.0f},
    {-1.0f, 1.0f},
    {0.0f, 1.0f},
    {1.0f, 1.0f},
    {1.0f, 0.0f},
    {1.0f, -1.0f},
};

/**
 * A wall around `axis` from the circle of radius `r0` at height `h0` to the one of `r1` at `h1`:
 * a cylinder, a cone, or with `h0 == h1` and one radius 0 a disc. The rows of a circle are the
 * exact rational circle; a row of radius 0 is a point.
 */
static Nurb *k_frustum_nurb(const float3 &origin,
                            const float3 &axis,
                            const float3 &side,
                            const float3 &side_b,
                            const float r0,
                            const float r1,
                            const float h0,
                            const float h1,
                            const float3 &aim)
{
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = 8;
  nu->pntsv = 2;
  nu->orderu = 3;
  nu->orderv = 2;
  nu->resolu = 8;
  nu->resolv = 4;
  nu->flag = CU_SMOOTH;
  nu->flagu = eNurbKnotFlag(CU_NURB_CYCLIC | CU_NURB_BEZIER);
  nu->flagv = CU_NURB_ENDPOINT;
  nu->bp = MEM_calloc_arrayN<BPoint>(16, __func__);
  for (int v = 0; v < 2; v++) {
    const float h = (v == 0) ? h0 : h1;
    const float use_r = (v == 0) ? r0 : r1;
    for (int u = 0; u < 8; u++) {
      BPoint &bp = nu->bp[u + v * 8];
      const float3 p = origin + axis * h + side * (k_nurb_circle[u][0] * use_r) +
                       side_b * (k_nurb_circle[u][1] * use_r);
      copy_v3_v3(bp.vec, p);
      bp.vec[3] = (use_r > 0.0f) && (u & 1) ? 0.70710678118f : 1.0f;
    }
  }
  BKE_nurb_knot_calc_u(nu);
  BKE_nurb_knot_calc_v(nu);
  if (nu->knotsu == nullptr || nu->knotsv == nullptr) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  k_aim_nurb(nu, aim);
  return nu;
}

/** #k_frustum_nurb with one radius: a cylinder from `h0` to `h1`, or with `cap` the disc at `h0`
 * (`h1` is then the same height). */
static Nurb *k_cylinder_nurb(const float3 &origin,
                             const float3 &axis,
                             const float3 &side,
                             const float3 &side_b,
                             const float radius,
                             const float h0,
                             const float h1,
                             const bool cap,
                             const float3 &aim)
{
  return k_frustum_nurb(origin, axis, side, side_b, radius, cap ? 0.0f : radius, h0, h1, aim);
}

/**
 * The analytic carriers of a tool built by #sheet_offset_cylinder_tool: its wall on `law`, its
 * caps on planes across the axis. Without them the wall the Boolean copies into the body is a
 * free surface, and the offset face loses the surface it moved to.
 */
static void k_tool_carriers(Curve *tool_cu, const KPlane &law)
{
  sheet_carriers_ensure(tool_cu);
  const float3 axis = math::normalize(law.axis);
  if (CurveSheetCarrier *wall = nurb_carrier(tool_cu, 0)) {
    if (law.slope == 0.0f) {
      carrier_set_cylinder(tool_cu, wall, law.o, axis, law.radius, 0);
    }
    else {
      carrier_set_cone(tool_cu, wall, law.o, axis, law.radius, atanf(law.slope), 0);
    }
  }
  for (const int index : {1, 2}) {
    CurveSheetCarrier *cap = nurb_carrier(tool_cu, index);
    const Nurb *nu = nurb_at(tool_cu, index);
    if (cap != nullptr && is_face_nurb(nu)) {
      carrier_set_plane(tool_cu, cap, float3(nu->bp[0].vec), axis, 0);
    }
  }
}

static bool sheet_build_axial_solid(Object *tool,
                                    const float3 &origin,
                                    const float3 &axis_in,
                                    const float radius,
                                    const float slope,
                                    float h0,
                                    float h1,
                                    const char **r_err)
{
  if (tool == nullptr || tool->type != OB_SURF || tool->data == nullptr) {
    *r_err = "Cylinder cutter needs a surface object";
    return false;
  }
  if (math::length_squared(axis_in) < 1.0e-12f || !(radius > 1.0e-8f)) {
    *r_err = "Cylinder cutter needs an axis and a radius";
    return false;
  }
  if (h1 < h0) {
    std::swap(h0, h1);
  }
  if (h1 - h0 < radius * 0.05f) {
    const float pad = std::max(radius, 0.1f);
    h0 -= pad;
    h1 += pad;
  }
  const float3 axis = math::normalize(axis_in);
  float3 side = math::cross(axis, float3(1.0f, 0.0f, 0.0f));
  if (math::length_squared(side) < 1.0e-8f) {
    side = math::cross(axis, float3(0.0f, 1.0f, 0.0f));
  }
  side = math::normalize(side);
  const float3 side_b = math::cross(axis, side);
  const float r0 = radius + slope * h0, r1 = radius + slope * h1;
  if (std::min(r0, r1) < 0.0f) {
    *r_err = "The conical cutter interval crosses its apex";
    return false;
  }
  Curve *tool_cu = id_cast<Curve *>(tool->data);
  BKE_nurbList_free(&tool_cu->nurb);
  Nurb *wall = k_frustum_nurb(origin, axis, side, side_b, r0, r1, h0, h1, side - axis * slope);
  Nurb *cap0 = r0 > 0.0f ? k_cylinder_nurb(origin, axis, side, side_b, r0, h0, h0, true, -axis) :
                           nullptr;
  Nurb *cap1 = r1 > 0.0f ? k_cylinder_nurb(origin, axis, side, side_b, r1, h1, h1, true, axis) :
                           nullptr;
  if (wall == nullptr || cap0 == nullptr || cap1 == nullptr) {
    if (wall != nullptr) {
      BKE_nurb_free(wall);
    }
    if (cap0 != nullptr) {
      BKE_nurb_free(cap0);
    }
    if (cap1 != nullptr) {
      BKE_nurb_free(cap1);
    }
    *r_err = "Could not build the cylindrical cutter";
    return false;
  }
  BLI_addtail(&tool_cu->nurb, wall);
  BLI_addtail(&tool_cu->nurb, cap0);
  BLI_addtail(&tool_cu->nurb, cap1);
  sheet_rebuild(tool);
  sheet_sew(tool);
  tool_cu = id_cast<Curve *>(tool->data);
  KPlane law;
  law.cylinder = true;
  law.o = origin;
  law.axis = axis;
  law.n = axis;
  law.radius = radius;
  law.slope = slope;
  k_tool_carriers(tool_cu, law);
  sheet_assign_kind(tool_cu);
  if (tool_cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    *r_err = "The cylindrical cutter did not close";
    return false;
  }
  return true;
}

bool sheet_build_cylinder_solid(Object *tool,
                                const float3 &origin,
                                const float3 &axis,
                                const float radius,
                                const float h0,
                                const float h1,
                                const char **r_err)
{
  return sheet_build_axial_solid(tool, origin, axis, radius, 0.0f, h0, h1, r_err);
}

bool sheet_build_cone_solid(Object *tool,
                            const float3 &origin,
                            const float3 &axis,
                            const float radius,
                            const float slope,
                            const float h0,
                            const float h1,
                            const char **r_err)
{
  return sheet_build_axial_solid(tool, origin, axis, radius, slope, h0, h1, r_err);
}

/**
 * A full cylindrical or conical wall whose new surface meets another face. The cut is the solid
 * the new surface bounds, the same shape a circle extrusion already booleans with: a cylinder, or
 * a frustum of the cone. Growing a hole subtracts it; growing a boss adds it. `grow` is how far
 * the wall moves away from its axis (#KOffset::away_from_axis).
 */
static bool sheet_offset_cylinder_tool(Object *ob,
                                       CurveSheetFace *face,
                                       const float grow,
                                       const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  KPlane cyl;
  if (face == nullptr || !k_read_law(face_carrier(cu, face), cyl) || !cyl.cylinder) {
    *r_err = "Offset through a cut needs a cylindrical or conical wall";
    return false;
  }
  /* The height the wall spans along its axis, from the samples of its edges: a rim on a slanted
   * cap has one vertex, at the seam, and the rest of it is higher or lower. */
  float h_min = 1.0e30f;
  float h_max = -1.0e30f;
  const float3 axis = math::normalize(cyl.axis);
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    Vector<float3> pts;
    if (!coedge_points(cu, &edge, pts)) {
      pts.clear();
      for (const int vert_id : {edge.vert_a_id, edge.vert_b_id}) {
        if (const CurveSheetVertex *vert = vert_by_id(cu, vert_id)) {
          pts.append(float3(vert->co));
        }
      }
    }
    for (const float3 &p : pts) {
      const float h = math::dot(p - cyl.o, axis);
      h_min = std::min(h_min, h);
      h_max = std::max(h_max, h);
    }
  }
  if (h_max - h_min <= tol) {
    *r_err = "Offset through a cut needs a cylindrical wall with some height";
    return false;
  }
  float3 sample = cyl.o;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id || edge.curve_id == 0) {
      continue;
    }
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (curve != nullptr && curve->co_num > 0) {
      sample = curve_co(curve, curve->co_num / 2);
      break;
    }
  }
  const float3 rel = sample - cyl.o;
  const float3 radial = rel - axis * math::dot(rel, axis);
  KPlane law = cyl;
  k_law_offset_axial(law, grow);
  const float new_r = std::min(law.radius_at(h_min), law.radius_at(h_max));
  if (new_r <= 4.0f * tol || fabsf(grow) <= tol) {
    *r_err = "The offset would remove the cylindrical face";
    return false;
  }
  float3 side = math::cross(axis, float3(1.0f, 0.0f, 0.0f));
  if (math::length_squared(side) < 1.0e-8f) {
    side = math::cross(axis, float3(0.0f, 1.0f, 0.0f));
  }
  side = math::normalize(side);
  const float3 side_b = math::cross(axis, side);
  const Vector<int> carriers = sheet_carrier_nurbs(cu);
  float3 away = sample;
  if (math::length_squared(radial) > 1.0e-12f) {
    away = sample + math::normalize(radial) * std::max(tol * 50.0f, 1.0e-3f);
  }
  const bool material_outside = body_contains(cu, carriers, away);
  const bool adding = (grow > 0.0f) ? !material_outside : material_outside;
  /* Subtraction can stick out of the caps. Addition stays on the wall's own height, or the
   * extra cylinder would be left on the outside. A cone stops short of its apex. */
  float pad = adding ? 0.0f : std::max((h_max - h_min) * 0.5f, 0.25f);
  for (int k = 0; k < 20 && pad > 0.0f &&
                  std::min(law.radius_at(h_min - pad), law.radius_at(h_max + pad)) <= 8.0f * tol;
       k++)
  {
    pad *= 0.5f;
  }
  Object *tool = sheet_tool_surface_new("OffsetCylinder");
  Curve *tool_cu = id_cast<Curve *>(tool->data);
  const float3 out_radial = (math::length_squared(radial) > 1.0e-12f) ? math::normalize(radial) :
                                                                        side;
  const float h0 = h_min - pad, h1 = h_max + pad;
  const float r0 = law.radius_at(h0), r1 = law.radius_at(h1);
  Nurb *wall = k_frustum_nurb(cyl.o, axis, side, side_b, r0, r1, h0, h1, out_radial);
  Nurb *cap0 = k_cylinder_nurb(cyl.o, axis, side, side_b, r0, h0, h0, true, -axis);
  Nurb *cap1 = k_cylinder_nurb(cyl.o, axis, side, side_b, r1, h1, h1, true, axis);
  auto drop = [&]() { sheet_tool_surface_free(tool); };
  if (wall == nullptr || cap0 == nullptr || cap1 == nullptr) {
    if (wall) {
      BKE_nurb_free(wall);
    }
    if (cap0) {
      BKE_nurb_free(cap0);
    }
    if (cap1) {
      BKE_nurb_free(cap1);
    }
    drop();
    *r_err = "Offset through a cut could not build the cylindrical wall";
    return false;
  }
  BLI_addtail(&tool_cu->nurb, wall);
  BLI_addtail(&tool_cu->nurb, cap0);
  BLI_addtail(&tool_cu->nurb, cap1);
  sheet_rebuild(tool);
  tool_cu = id_cast<Curve *>(tool->data);
  k_tool_carriers(tool_cu, law);
  sheet_assign_kind(tool_cu);
  if (tool_cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    drop();
    *r_err = "Offset through a cut could not build the cylindrical wall";
    return false;
  }
  if (adding) {
    /* A boss grown through a face it was not next to stops at it (D5). */
    KGrowDir dir;
    dir.axial = true;
    dir.origin = cyl.o;
    dir.axis = axis;
    bool empty = false;
    if (!k_clip_grow_tool(ob, tool, face->face_id, dir, empty, r_err)) {
      drop();
      return false;
    }
    if (empty) {
      drop();
      return true;
    }
  }
  const char *msg = "Offset through a cut failed";
  const int status = ed_sheet_boolean_tool(ob, tool, adding ? 0 : 1, &msg);
  drop();
  if (status < 0) {
    *r_err = msg;
    return false;
  }
  merge_coplanar_faces(ob);
  k_drop_opposite_caps(ob);
  sheet_validate(ob, "offset.tool");
  return true;
}

/** `distance` is along the outward normal of a planar face; on a cylinder it is away from the
 * axis (#sheet_offset_cylinder_tool). */
static bool sheet_offset_as_tool(Object *ob,
                                 const int face_id,
                                 const float distance,
                                 const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  float3 normal;
  if (face == nullptr) {
    *r_err = "Offset through a cut needs a face";
    return false;
  }
  KPlane carrier_plane;
  if (k_read_law(face_carrier(cu, face), carrier_plane) && carrier_plane.cylinder) {
    return sheet_offset_cylinder_tool(ob, face, distance, r_err);
  }
  if (!face_plane(cu, face, tol, normal)) {
    *r_err = "Offset through a cut needs a planar face";
    return false;
  }
  const float3 outward = k_outward(cu, face, normal);
  /* CURVESHEET_OFFSET_TOOL_SKEW=1 builds the tool 10% too far, for a test of the intent check:
   * the result has a face on a surface the offset did not ask for. */
  const char *skew = std::getenv("CURVESHEET_OFFSET_TOOL_SKEW");
  const float3 move = outward * distance * ((skew != nullptr && skew[0] == '1') ? 1.1f : 1.0f);
  /* A face with holes sinking takes off the slab over its outline, holes and what is around them
   * (the chamfer of a bore under the face) included. Growing it would fill the holes. */
  Vector<int> loop;
  if (face_has_hole(cu, face_id)) {
    if (math::dot(move, outward) >= 0.0f) {
      *r_err = "Offset through a cut cannot grow a face with a hole yet";
      return false;
    }
    for (const CurveSheetEdge *edge : edges_of_loop(cu, outer_loop_id(cu, face_id))) {
      loop.append(edge->vert_a_id);
    }
  }
  else if (!k_face_loop(cu, face_id, loop)) {
    loop.clear();
  }
  if (!ELEM(loop.size(), 3, 4)) {
    *r_err = "Offset through a cut needs a face with three or four corners";
    return false;
  }
  /* The swept block is bounded by the planes across the face's edges, as the offset in place
   * extends them (L4 of memo/local_edit_core_plan.md): each moved corner is where the moved plane
   * meets the two planes across the edges at that corner. Beside a box they hold the move, and
   * that is the corner moved along it. A neighbor that is no plane keeps that. */
  const Vector<CurveSheetEdge *> outer = edges_of_loop(cu, outer_loop_id(cu, face_id));
  KPlane moved;
  moved.n = outward;
  if (const CurveSheetVertex *v0 = vert_by_id(cu, loop[0])) {
    moved.o = float3(v0->co) + move;
  }
  auto across = [&](const int edge_index, KPlane &r_plane) {
    if (outer.size() != loop.size()) {
      return false;
    }
    const CurveSheetEdge *edge = outer[(edge_index + int(outer.size())) % int(outer.size())];
    const CurveSheetEdge *partner = edge_by_id(cu, edge->partner_edge_id);
    const CurveSheetFace *other = (partner != nullptr) ? face_by_id(cu, partner->face_id) :
                                                         nullptr;
    return other != nullptr && k_read_plane(face_carrier(cu, other), r_plane) && !r_plane.cylinder;
  };
  Vector<float3> shifted;
  for (int i = 0; i < loop.size(); i++) {
    const CurveSheetVertex *vert = vert_by_id(cu, loop[i]);
    const float3 p = (vert != nullptr) ? float3(vert->co) : float3(0.0f);
    float3 corner = p + move;
    KPlane before, after;
    float3 meet;
    if (outer.size() == loop.size() && outer[i]->vert_a_id == loop[i] && across(i - 1, before) &&
        across(i, after) && k_planes_meet(moved, before, after, meet) &&
        math::distance(meet, p) <= 100.0f * std::max(math::length(move), tol))
    {
      corner = meet;
    }
    shifted.append(corner);
  }
  Vector<float3> base;
  for (const int id : loop) {
    const CurveSheetVertex *vert = vert_by_id(cu, id);
    base.append((vert != nullptr) ? float3(vert->co) : float3(0.0f));
  }
  /* Growing moves with the outward normal; sinking moves against it. The prism's faces
   * point out of the swept block either way. */
  const bool grow = math::dot(move, outward) >= 0.0f;
  Object *tool = k_prism_tool("OffsetTool", base, shifted, grow);
  /* Against the outward normal the block is inside the body and comes out; with the
   * normal it is added. The centroid is the wrong test on a body that is not convex. */
  const bool into = !grow;
  if (grow) {
    KGrowDir dir;
    dir.move = move;
    bool empty = false;
    if (!k_clip_grow_tool(ob, tool, face_id, dir, empty, r_err)) {
      sheet_tool_surface_free(tool);
      return false;
    }
    if (empty) {
      sheet_tool_surface_free(tool);
      return true;
    }
  }
  const char *msg = "Offset through a cut failed";
  const int status = ed_sheet_boolean_tool(ob, tool, into ? 1 : 0, &msg);
  sheet_tool_surface_free(tool);
  if (status < 0) {
    *r_err = msg;
    return false;
  }
  /* A face that lands on another leaves either a flat seam or a lid over the hole it opened.
   * Both are the face disappearing: join same-direction pieces, and drop an opposite lid. */
  merge_coplanar_faces(ob);
  k_drop_opposite_caps(ob);
  sheet_validate(ob, "offset.tool");
  return true;
}

/**
 * A cut that pushes one face onto another can leave the smaller one as a lid: every one of
 * its edges is shared with the larger face, the two are coplanar, and they point opposite
 * ways. The lid and the hole edges go, and the larger face is whole again.
 */
static int k_drop_opposite_caps(Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  int dropped = 0;
  bool again = true;
  while (again) {
    again = false;
    cu = id_cast<Curve *>(ob->data);
    int cap_id = 0;
    int host_id = 0;
    float3 host_n(0.0f);
    for (CurveSheetFace &cap_ref : cu->sheet_faces) {
      CurveSheetFace *cap = &cap_ref;
      float3 cap_n, cap_o;
      if (!face_out_plane(cu, cap, cap_n, cap_o)) {
        continue;
      }
      int shared_with = 0;
      int edges = 0;
      bool hosted = true;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id != cap->face_id) {
          continue;
        }
        edges++;
        const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
        if (partner == nullptr || partner->face_id == cap->face_id) {
          hosted = false;
          break;
        }
        if (shared_with == 0) {
          shared_with = partner->face_id;
        }
        else if (shared_with != partner->face_id) {
          hosted = false;
          break;
        }
      }
      if (!hosted || edges < 3 || shared_with == 0) {
        continue;
      }
      CurveSheetFace *host = face_by_id(cu, shared_with);
      float3 host_o, found_n;
      if (host == nullptr || !face_out_plane(cu, host, found_n, host_o) ||
          math::dot(cap_n, found_n) > -1.0f + 1.0e-4f ||
          fabsf(math::dot(host_o - cap_o, found_n)) > std::max(tol, 1.0e-5f))
      {
        continue;
      }
      cap_id = cap->face_id;
      host_id = shared_with;
      host_n = found_n;
      break;
    }
    if (cap_id == 0) {
      break;
    }
    Vector<CurveSheetEdge *> between;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      const bool shared = partner != nullptr &&
                          ((edge.face_id == cap_id && partner->face_id == host_id) ||
                           (edge.face_id == host_id && partner->face_id == cap_id));
      if (shared) {
        between.append(&edge);
      }
    }
    for (CurveSheetEdge *edge : between) {
      curve_release(cu, edge);
      sheet_unlink(cu, &cu->sheet_edges, edge);
      MEM_freeN(edge);
    }
    for (CurveSheetLoop &loop_ref :
         listbase_typed<CurveSheetLoop>(cu->sheet_loops).items_mutable())
    {
      if (loop_ref.face_id == cap_id) {
        sheet_unlink(cu, &cu->sheet_loops, &loop_ref);
        MEM_freeN(&loop_ref);
      }
    }
    if (CurveSheetFace *dead = face_by_id(cu, cap_id)) {
      sheet_unlink(cu, &cu->sheet_faces, dead);
      MEM_freeN(dead);
    }
    if (CurveSheetFace *host = face_by_id(cu, host_id)) {
      face_rebuild_loops(cu, host, host_n);
    }
    dropped++;
    again = true;
  }
  if (dropped == 0) {
    return 0;
  }
  drop_faceless_nurbes(ob);
  cu = id_cast<Curve *>(ob->data);
  Set<int> used;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    used.add(edge.vert_a_id);
    used.add(edge.vert_b_id);
  }
  for (CurveSheetVertex &vert_ref :
       listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable())
  {
    if (!used.contains(vert_ref.vert_id)) {
      sheet_unlink(cu, &cu->sheet_verts, &vert_ref);
      MEM_freeN(&vert_ref);
    }
  }
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  return dropped;
}

/**
 * Take off a fillet or chamfer that runs between two planes and ends on two planar caps, so the
 * planes meet again in the sharp edge it rounded. On each cap the two ends of the round become
 * the corner where the cap meets both planes, its edges on the planes become one shared edge,
 * and the face, its surface and its arcs on the caps go. Any other shape is refused before the
 * sheet changes.
 */
bool sheet_heal_between_planes(Object *ob, const int face_id, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const char *cannot = "Delete face cannot heal this opening yet";
  if (face_by_id(cu, face_id) == nullptr) {
    *r_err = "Delete face needs a face";
    return false;
  }
  /* Sides 0 and 1 are the planes the round runs between, 2 and 3 the caps at its ends. */
  Vector<KSide> sides;
  k_round_sides(cu, face_id, sides);
  if (sides.size() != 4) {
    *r_err = cannot;
    return false;
  }
  KPlane plane[4];
  CurveSheetFace *side_face[4];
  for (int s = 0; s < 4; s++) {
    side_face[s] = face_by_id(cu, sides[s].face_id);
    if (side_face[s] == nullptr || !k_read_plane(face_carrier(cu, side_face[s]), plane[s]) ||
        plane[s].cylinder)
    {
      *r_err = cannot;
      return false;
    }
  }
  /* The coedge across the round's one edge toward each side. */
  int across[4] = {0, 0, 0, 0};
  int own_edges = 0;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face_id) {
      continue;
    }
    own_edges++;
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    for (int s = 0; s < 4; s++) {
      if (partner != nullptr && partner->face_id == sides[s].face_id) {
        if (across[s] != 0) {
          *r_err = cannot;
          return false;
        }
        across[s] = partner->edge_id;
      }
    }
  }
  if (own_edges != 4 || ELEM(0, across[0], across[1], across[2], across[3])) {
    *r_err = cannot;
    return false;
  }
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  /* Each cap's arc runs from the end of the edge on plane 0 to the end of the one on plane 1. */
  int keep[2] = {0, 0};
  int drop[2] = {0, 0};
  float3 corner[2];
  const CurveSheetEdge *on_a = edge_by_id(cu, across[0]);
  const CurveSheetEdge *on_b = edge_by_id(cu, across[1]);
  auto touches = [](const CurveSheetEdge *e, const int v) {
    return e->vert_a_id == v || e->vert_b_id == v;
  };
  for (int k = 0; k < 2; k++) {
    const CurveSheetEdge *arc = edge_by_id(cu, across[2 + k]);
    for (const int v : {arc->vert_a_id, arc->vert_b_id}) {
      if (touches(on_a, v)) {
        keep[k] = v;
      }
      else if (touches(on_b, v)) {
        drop[k] = v;
      }
    }
    if (keep[k] == 0 || drop[k] == 0) {
      *r_err = cannot;
      return false;
    }
    if (!k_planes_meet(plane[0], plane[1], plane[2 + k], corner[k])) {
      *r_err = "The faces around the opening do not meet in one edge";
      return false;
    }
  }
  if (math::distance(corner[0], corner[1]) <= 4.0f * tol) {
    *r_err = cannot;
    return false;
  }

  /* From here the sheet changes. The sharp edge keeps the round it replaced as a source, in the
   * role the edge has: the round is gone, so the body reads as if it had never been rounded. */
  for (int k = 0; k < 2; k++) {
    char role = SROLE_INTERSECTION_EDGE;
    for (const CurveSheetTag &tag : cu->sheet_tags) {
      if (tag.elem_id == across[k] && tag.role != 0 &&
          !ELEM(tag.role, CU_SHEET_ROLE_FILLET, CU_SHEET_ROLE_CHAMFER))
      {
        role = char(tag.role);
        break;
      }
    }
    sheet_delta_link(cu, face_id, across[k], SREL_MERGED, role);
  }
  /* What goes and where it goes (N3): the round's coedges into the edge across each, the arc on
   * each cap into the corner it closes to, and the vertex dropped there into the one kept. */
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    if (edge.face_id == face_id && partner != nullptr) {
      sheet_delta_link(cu, edge.edge_id, partner->edge_id, SREL_MERGED);
    }
  }
  for (int k = 0; k < 2; k++) {
    sheet_delta_link(cu, across[2 + k], keep[k], SREL_MERGED);
  }
  sheet_kef_face(cu, face_id);
  for (int k = 0; k < 2; k++) {
    if (CurveSheetEdge *arc = edge_by_id(cu, across[2 + k])) {
      curve_release(cu, arc);
      sheet_unlink(cu, &cu->sheet_edges, arc);
      MEM_freeN(arc);
    }
    vert_merge(cu, drop[k], keep[k]);
    if (CurveSheetVertex *vert = vert_by_id(cu, keep[k])) {
      vert_set(vert, corner[k]);
    }
  }
  /* Every edge that ends at a corner runs to it now, as the meeting of its two faces. The two
   * edges the round left open on the planes meet each other. */
  Set<int> written;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (!ELEM(edge.vert_a_id, keep[0], keep[1]) && !ELEM(edge.vert_b_id, keep[0], keep[1])) {
      continue;
    }
    const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
    if (va != nullptr) {
      copy_v3_v3(edge.a, va->co);
    }
    if (vb != nullptr) {
      copy_v3_v3(edge.b, vb->co);
    }
    CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (curve == nullptr || !written.add(curve->curve_id)) {
      continue;
    }
    const CurveSheetVertex *ca = vert_by_id(cu, curve->vert_a_id);
    const CurveSheetVertex *cb = vert_by_id(cu, curve->vert_b_id);
    if (ca == nullptr || cb == nullptr) {
      continue;
    }
    const CurveSheetCarrier *here = face_carrier(cu, face_by_id(cu, edge.face_id));
    const CurveSheetCarrier *there = nullptr;
    if (edge.edge_id == across[0] || edge.edge_id == across[1]) {
      there = face_carrier(cu, side_face[edge.edge_id == across[0] ? 1 : 0]);
    }
    else if (const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id)) {
      there = face_carrier(cu, face_by_id(cu, partner->face_id));
    }
    k_write_intersection(curve, here, there, float3(ca->co), float3(cb->co));
  }
  /* The curves moved, so each coedge on them gets its trace on its own surface again. A coedge
   * that was a side of the surface now ends short of where that side does. */
  const float stol = sheet_sample_tol(cu);
  for (const int curve_id : written) {
    CurveSheetCurve *curve = curve_by_id(cu, curve_id);
    if (curve == nullptr || curve->co_num < 2) {
      continue;
    }
    for (int slot = 0; slot < 2; slot++) {
      CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
      Nurb *nu = (edge != nullptr) ? nurb_at(cu, edge->nu_index) : nullptr;
      if (edge == nullptr || nu == nullptr || !is_face_nurb(nu)) {
        continue;
      }
      Vector<float2> uv(curve->co_num);
      const float *old = curve_slot_uv(curve, slot);
      bool have_seed = old != nullptr;
      float2 seed(0.0f);
      for (int i = 0; i < curve->co_num; i++) {
        const float2 s = have_seed ? float2(&old[i * 2]) : seed;
        project_point(nu, &curve->co[size_t(i) * 3], have_seed ? &s : nullptr, stol, uv[i]);
        seed = uv[i];
        have_seed = true;
      }
      curve_set_slot(curve, slot, edge, uv, edge->reversed != 0);
      edge->side = -1;
      edge->t0 = 0.0f;
      edge->t1 = 1.0f;
      edge->surf_curve_id = 0;
    }
  }
  for (int k = 0; k < 2; k++) {
    float3 n, o;
    if (face_out_plane(cu, side_face[2 + k], n, o)) {
      face_rebuild_loops(cu, side_face[2 + k], n);
    }
  }
  drop_faceless_nurbes(ob);
  sheet_sew(ob);
  cu = id_cast<Curve *>(ob->data);
  Set<int> used;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    used.add(edge.vert_a_id);
    used.add(edge.vert_b_id);
  }
  for (CurveSheetVertex &vert_ref :
       listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable())
  {
    if (!used.contains(vert_ref.vert_id)) {
      sheet_unlink(cu, &cu->sheet_verts, &vert_ref);
      MEM_freeN(&vert_ref);
    }
  }
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  if (sheet_open_edges(cu) != 0) {
    *r_err = cannot;
    return false;
  }
  return true;
}

#include "sheet_delete_heal.inc"
#include "sheet_faces_change.inc"

/**
 * Delete the faces `face_ids` of `ob` and close what they leave from the faces around them: a
 * plane from the planes around it (L5.4), a round from the two it runs between. All of them, or
 * `ob` as it was. Nothing is recorded.
 */
bool sheet_heal_faces(Object *ob, const Span<int> face_ids, const char **r_err)
{
  Curve *snapshot = sheet_snapshot(ob);
  bool ok = !face_ids.is_empty();
  for (const int id : face_ids) {
    ok = ok && (sheet_heal_is_planar(id_cast<Curve *>(ob->data), id) ?
                    sheet_heal_planar_face(ob, id, r_err) :
                    sheet_heal_between_planes(ob, id, r_err));
    if (!ok) {
      break;
    }
  }
  if (!ok) {
    if (snapshot != nullptr) {
      sheet_restore(ob, snapshot);
    }
    if (*r_err == nullptr) {
      *r_err = "Delete face cannot heal this opening yet";
    }
  }
  if (snapshot != nullptr) {
    BKE_id_free(nullptr, snapshot);
  }
  return ok;
}

/**
 * A cup: one cylindrical wall and two caps. The opening cap comes off. The cavity is the
 * cylinder of radius r - t standing on a bottom of thickness t.
 * 1 the cup was built, 0 this is not that shape, -1 it is and the thickness does not fit.
 */
static int sheet_shell_cylinder(Object *ob,
                                const int opening_id,
                                const float thickness,
                                const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *wall = nullptr;
  CurveSheetFace *bottom = nullptr;
  KPlane wall_plane;
  int caps = 0;
  for (CurveSheetFace &face : cu->sheet_faces) {
    KPlane plane;
    if (!k_read_plane(face_carrier(cu, &face), plane)) {
      return 0;
    }
    if (plane.cylinder) {
      if (wall != nullptr) {
        return 0;
      }
      wall = &face;
      wall_plane = plane;
    }
    else {
      caps++;
      if (face.face_id != opening_id) {
        bottom = &face;
      }
    }
  }
  CurveSheetFace *open = face_by_id(cu, opening_id);
  if (wall == nullptr || open == nullptr || bottom == nullptr || caps != 2 || open == wall) {
    return 0;
  }
  float3 axis = math::normalize(wall_plane.axis);
  KPlane open_plane, bot_plane;
  if (!k_read_plane(face_carrier(cu, open), open_plane) ||
      !k_read_plane(face_carrier(cu, bottom), bot_plane))
  {
    return 0;
  }
  float open_h = math::dot(open_plane.o - wall_plane.o, axis);
  float bot_h = math::dot(bot_plane.o - wall_plane.o, axis);
  if (open_h < bot_h) {
    axis = -axis;
    open_h = -open_h;
    bot_h = -bot_h;
  }
  if (thickness >= wall_plane.radius - 1.0e-4f || thickness >= (open_h - bot_h) - 1.0e-4f) {
    *r_err = "The shell is thicker than the cylinder";
    return -1;
  }
  Nurb *wall_nu = nurb_at(cu, wall->nu_index);
  Nurb *bot_nu = nurb_at(cu, bottom->nu_index);
  if (wall_nu == nullptr || bot_nu == nullptr || wall_nu->bp == nullptr || wall_nu->pntsv != 2) {
    *r_err = "Shell could not read the cylinder";
    return -1;
  }
  const float scale = (wall_plane.radius - thickness) / wall_plane.radius;
  const int nu = wall_nu->pntsu;
  auto along_of = [&](const float *co) { return math::dot(float3(co) - wall_plane.o, axis); };
  float row_h[2] = {0.0f, 0.0f};
  for (int row = 0; row < 2; row++) {
    for (int u = 0; u < nu; u++) {
      row_h[row] += along_of(wall_nu->bp[row * nu + u].vec);
    }
    row_h[row] /= float(nu);
  }
  const int top_row = (row_h[1] > row_h[0]) ? 1 : 0;
  Nurb *inner_wall = BKE_nurb_duplicate(wall_nu);
  Nurb *inner_cap = BKE_nurb_duplicate(bot_nu);
  Nurb *rim = BKE_nurb_duplicate(wall_nu);
  if (inner_wall == nullptr || inner_cap == nullptr || rim == nullptr) {
    *r_err = "Shell could not copy the cylinder";
    return -1;
  }
  for (int i = 0; i < nu * 2; i++) {
    const float *src = wall_nu->bp[i].vec;
    const float along = along_of(src);
    const float3 radial = (float3(src) - wall_plane.o) - axis * along;
    const float lifted = (fabsf(along - bot_h) <= fabsf(along - open_h)) ? along + thickness :
                                                                           along;
    copy_v3_v3(inner_wall->bp[i].vec, wall_plane.o + axis * lifted + radial * scale);
  }
  const int cap_n = inner_cap->pntsu * std::max(inner_cap->pntsv, 1);
  for (int i = 0; i < cap_n; i++) {
    const float *src = bot_nu->bp[i].vec;
    const float along = along_of(src);
    const float3 radial = (float3(src) - wall_plane.o) - axis * along;
    copy_v3_v3(inner_cap->bp[i].vec, wall_plane.o + axis * (along + thickness) + radial * scale);
  }
  for (int u = 0; u < nu; u++) {
    const float *src = wall_nu->bp[top_row * nu + u].vec;
    const float along = along_of(src);
    const float3 radial = (float3(src) - wall_plane.o) - axis * along;
    copy_v3_v3(rim->bp[u].vec, wall_plane.o + axis * open_h + radial);
    copy_v3_v3(rim->bp[nu + u].vec, wall_plane.o + axis * open_h + radial * scale);
  }
  /* The copies still point the way the outside does. Turn the cavity toward the opening. */
  flip_face_nurb(inner_wall);
  flip_face_nurb(inner_cap);
  {
    const float3 du = float3(rim->bp[1].vec) - float3(rim->bp[0].vec);
    const float3 dv = float3(rim->bp[nu].vec) - float3(rim->bp[0].vec);
    if (math::dot(math::cross(du, dv), axis) < 0.0f) {
      flip_face_nurb(rim);
    }
  }
  BLI_addtail(&cu->nurb, inner_wall);
  BLI_addtail(&cu->nurb, inner_cap);
  BLI_addtail(&cu->nurb, rim);
  const int opening_nu = open->nu_index;
  sheet_kef_face(cu, opening_id);
  if (!face_has_nu(cu, opening_nu)) {
    ed_sheet_drop_nurb(ob, opening_nu);
  }
  sheet_rebuild(ob);
  sheet_sew(ob);
  cu = id_cast<Curve *>(ob->data);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    *r_err = "The cylinder shell did not close";
    return -1;
  }
  return 1;
}

/**
 * Shell of a right-angled fillet whose radius is larger than the thickness. The cavity keeps a
 * fillet of radius r - t. Built as faces, because imprinting that arc onto the cap the outer
 * fillet already trims is refused. `opening_id` 0 is a closed cavity: the inner top sits at
 * `inner_top_h`. Otherwise the opening cap comes off and the inner walls run up to it.
 * `wall_n` and `bot_co` run around the inset rectangle; `slot` is the filleted corner.
 */
static int sheet_shell_round(Object *ob,
                             const int opening_id,
                             const float3 &axis,
                             const KPlane &cyl,
                             const KPlane &opening,
                             const float inner_top_h,
                             const Span<KPlane> wall_n,
                             const float3 bot_co[4],
                             const int slot,
                             const float inner_r,
                             const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float3 n_a = wall_n[slot].n;
  const float3 n_b = wall_n[(slot + 1) % 4].n;
  const bool closed = opening_id == 0;
  const float bot_h = math::dot(bot_co[slot], axis);
  const float rim_h = closed ? inner_top_h : math::dot(opening.o, axis);
  auto lift = [&](const float3 &p) { return p + axis * (rim_h - math::dot(p, axis)); };
  auto on_axis = [&](const float h) { return cyl.o + axis * (h - math::dot(cyl.o, axis)); };
  auto tangent = [&](const float3 &n, const float radius, const float h) {
    return on_axis(h) + n * radius;
  };
  float3 outer[4];
  if (!closed) {
    for (int i = 0; i < 4; i++) {
      if (!k_planes_meet(wall_n[i], wall_n[(i + 1) % 4], opening, outer[i])) {
        *r_err = "The inner faces of the shell do not meet";
        return -1;
      }
    }
  }
  const int prev = (slot + 3) % 4;
  const int next = (slot + 1) % 4;
  const int opp = (slot + 2) % 4;
  const float3 ta = tangent(n_a, inner_r, bot_h);
  const float3 tb = tangent(n_b, inner_r, bot_h);
  const float3 center = on_axis(bot_h);
  const float3 shoulder = tangent(n_a, inner_r, bot_h) + n_b * inner_r;
  const float3 right = bot_co[next] - n_b * inner_r;
  const float w_arc = 0.70710678f;
  auto add_quad =
      [&](const float3 &a, const float3 &b, const float3 &c, const float3 &d, const float3 &want) {
        const bool flip = math::dot(math::cross(b - a, c - a), want) < 0.0f;
        Nurb *nu = flip ? k_quad_nurb(b, a, d, c) : k_quad_nurb(a, b, c, d);
        if (nu != nullptr) {
          BLI_addtail(&cu->nurb, nu);
        }
        return nu != nullptr;
      };
  auto add_grid = [&](const int nu,
                      const int nv,
                      const int ou,
                      const int ov,
                      const Array<float3> &co,
                      const Array<float> &w,
                      const float3 &want) {
    Nurb *made = k_weighted_grid(nu, nv, ou, ov, co, w);
    if (made == nullptr) {
      return false;
    }
    k_aim_nurb(made, want);
    BLI_addtail(&cu->nurb, made);
    return true;
  };
  bool built = true;
  const float3 into_floor = opening.n;
  built = built && add_quad(ta, bot_co[prev], right, bot_co[opp], into_floor);
  built = built && add_quad(center, tb, right, bot_co[next], into_floor);
  {
    const Array<float3> co = {ta, shoulder, tb, center, center, center};
    const Array<float> w = {1.0f, w_arc, 1.0f, 1.0f, 1.0f, 1.0f};
    built = built && add_grid(3, 2, 3, 2, co, w, into_floor);
  }
  for (int i = 0; i < 4; i++) {
    const int c0 = (i + 3) % 4;
    const int c1 = i;
    const float3 n = wall_n[i].n;
    auto at_bot = [&](const int c) { return c == slot ? tangent(n, inner_r, bot_h) : bot_co[c]; };
    auto at_rim = [&](const int c) {
      return c == slot ? tangent(n, inner_r, rim_h) : lift(bot_co[c]);
    };
    built = built && add_quad(at_bot(c0), at_bot(c1), at_rim(c0), at_rim(c1), -n);
    if (!closed) {
      auto out_rim = [&](const int c) {
        return c == slot ? tangent(n, cyl.radius, rim_h) : outer[c];
      };
      built = built && add_quad(out_rim(c0), out_rim(c1), at_rim(c0), at_rim(c1), opening.n);
    }
  }
  if (!closed) {
    const float3 oa = tangent(n_a, cyl.radius, rim_h);
    const float3 ob = tangent(n_b, cyl.radius, rim_h);
    const float3 osh = tangent(n_a, cyl.radius, rim_h) + n_b * cyl.radius;
    const float3 ia = tangent(n_a, inner_r, rim_h);
    const float3 ib = tangent(n_b, inner_r, rim_h);
    const float3 ish = tangent(n_a, inner_r, rim_h) + n_b * inner_r;
    const Array<float3> co = {oa, osh, ob, ia, ish, ib};
    const Array<float> w = {1.0f, w_arc, 1.0f, 1.0f, w_arc, 1.0f};
    built = built && add_grid(3, 2, 3, 2, co, w, opening.n);
  }
  if (closed) {
    const float3 down = -opening.n;
    const float3 ta_t = tangent(n_a, inner_r, rim_h);
    const float3 tb_t = tangent(n_b, inner_r, rim_h);
    const float3 center_t = on_axis(rim_h);
    const float3 shoulder_t = ta_t + n_b * inner_r;
    const float3 right_t = lift(right);
    built = built && add_quad(ta_t, lift(bot_co[prev]), right_t, lift(bot_co[opp]), down);
    built = built && add_quad(center_t, tb_t, right_t, lift(bot_co[next]), down);
    const Array<float3> co = {ta_t, shoulder_t, tb_t, center_t, center_t, center_t};
    const Array<float> w = {1.0f, w_arc, 1.0f, 1.0f, 1.0f, 1.0f};
    built = built && add_grid(3, 2, 3, 2, co, w, down);
  }
  {
    const float3 ta_r = tangent(n_a, inner_r, rim_h);
    const float3 tb_r = tangent(n_b, inner_r, rim_h);
    const float3 sh_b = shoulder;
    const float3 sh_r = tangent(n_a, inner_r, rim_h) + n_b * inner_r;
    const float3 tb_b = tb;
    const float3 ta_b = ta;
    /* u along the height, v around the arc, matching the fillet the body already has. */
    const Array<float3> co = {ta_b, ta_r, sh_b, sh_r, tb_b, tb_r};
    const Array<float> w = {1.0f, 1.0f, w_arc, w_arc, 1.0f, 1.0f};
    const float3 into = -(n_a + n_b);
    built = built && add_grid(2, 3, 2, 3, co, w, into);
  }
  if (!built) {
    *r_err = "Shell could not build the inner fillet";
    return -1;
  }
  if (!closed) {
    const int opening_nu = face_by_id(cu, opening_id)->nu_index;
    sheet_kef_face(cu, opening_id);
    if (!face_has_nu(cu, opening_nu)) {
      ed_sheet_drop_nurb(ob, opening_nu);
    }
  }
  sheet_rebuild(ob);
  cu = id_cast<Curve *>(ob->data);
  sheet_assign_kind(cu);
  SheetMass mass;
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID || (cu->sheet_flag & CU_SHEET_MISORIENTED) != 0 ||
      !sheet_mass_compute(cu, mass) || mass.failed_faces != 0 || mass.volume <= 0.0)
  {
    *r_err = "The filleted shell did not close";
    return -1;
  }
  return 1;
}

/**
 * Closed shell once the fillet radius is smaller than the thickness: the inset is a sharp box,
 * and its faces point into the cavity.
 */
static int sheet_shell_sharp_closed(Object *ob,
                                    const float3 &up,
                                    const Span<KPlane> wall_n,
                                    const float3 bot_co[4],
                                    const float3 top_co[4],
                                    const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  auto add_quad =
      [&](const float3 &a, const float3 &b, const float3 &c, const float3 &d, const float3 &want) {
        const bool flip = math::dot(math::cross(b - a, c - a), want) < 0.0f;
        Nurb *nu = flip ? k_quad_nurb(b, a, d, c) : k_quad_nurb(a, b, c, d);
        if (nu != nullptr) {
          BLI_addtail(&cu->nurb, nu);
        }
        return nu != nullptr;
      };
  bool built = add_quad(bot_co[0], bot_co[1], bot_co[3], bot_co[2], up);
  built = built && add_quad(top_co[0], top_co[1], top_co[3], top_co[2], -up);
  for (int i = 0; i < 4; i++) {
    const int prev = (i + 3) % 4;
    built = built && add_quad(bot_co[prev], bot_co[i], top_co[prev], top_co[i], -wall_n[i].n);
  }
  if (!built) {
    *r_err = "Shell could not build the inner body";
    return -1;
  }
  sheet_rebuild(ob);
  cu = id_cast<Curve *>(ob->data);
  sheet_assign_kind(cu);
  SheetMass mass;
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID || (cu->sheet_flag & CU_SHEET_MISORIENTED) != 0 ||
      !sheet_mass_compute(cu, mass) || mass.failed_faces != 0 || mass.volume <= 0.0)
  {
    *r_err = "The filleted shell did not close";
    return -1;
  }
  return 1;
}

/**
 * Round the inner corner that stands on `corner`, along `axis`, to `radius`. The sharp cavity
 * is already in place: this is the same edge fillet a box takes, so the new face is a cylinder
 * and each end of it stays one face.
 */
static int sheet_shell_fillet_inner_corner(Object *ob,
                                           const float3 &axis,
                                           const float3 &corner,
                                           const float radius,
                                           const float tol,
                                           const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float near = std::max(tol * 20.0f, 1.0e-3f);
  CurveSheetEdge *pick = nullptr;
  float longest = 0.0f;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id == 0 || edge.vert_a_id == edge.vert_b_id) {
      continue;
    }
    const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
    if (va == nullptr || vb == nullptr) {
      continue;
    }
    auto radial = [&](const float3 &p) {
      const float3 d = p - corner;
      return math::length(d - axis * math::dot(d, axis));
    };
    if (radial(float3(va->co)) > near || radial(float3(vb->co)) > near) {
      continue;
    }
    const float h = math::distance(float3(va->co), float3(vb->co));
    if (h > longest) {
      longest = h;
      pick = &edge;
    }
  }
  if (pick == nullptr || longest <= 8.0f * tol) {
    *r_err = "Shell could not round the inner corner";
    return -1;
  }
  if (!sheet_fillet_one(ob, pick, radius, false, r_err)) {
    return -1;
  }
  cu = id_cast<Curve *>(ob->data);
  sheet_assign_kind(cu);
  SheetMass mass;
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID || (cu->sheet_flag & CU_SHEET_MISORIENTED) != 0 ||
      !sheet_mass_compute(cu, mass) || mass.failed_faces != 0 || mass.volume <= 0.0)
  {
    *r_err = "The filleted shell did not close";
    return -1;
  }
  return 1;
}

/**
 * An extruded rectangle with one vertical fillet. The cavity is that rectangle inset by the
 * thickness. The fillet keeps radius r - t about the same axis when that is positive; when the
 * thickness is larger the two inset walls meet in a sharp corner. 1 done, 0 this is not that
 * body, -1 it is and the thickness does not fit.
 */
static int sheet_shell_fillet_box(Object *ob,
                                  const int opening_id,
                                  const float thickness,
                                  const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = std::max(sheet_tol_of(cu), 1.0e-4f);
  KPlane cyl = {};
  int cylinders = 0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    KPlane plane;
    if (!k_read_plane(face_carrier(cu, &face), plane)) {
      return 0;
    }
    if (plane.cylinder) {
      cylinders++;
      cyl = plane;
    }
  }
  if (cylinders != 1) {
    return 0;
  }
  struct ShellFace {
    KPlane plane;
    int face_id;
  };
  Vector<ShellFace> walls;
  Vector<ShellFace> caps;
  const float3 cyl_axis = math::normalize(cyl.axis);
  for (CurveSheetFace &face : cu->sheet_faces) {
    KPlane plane;
    if (!k_read_plane(face_carrier(cu, &face), plane) || plane.cylinder) {
      continue;
    }
    plane.n = k_outward(cu, &face, plane.n);
    const float align = fabsf(math::dot(plane.n, cyl_axis));
    ShellFace item = {plane, face.face_id};
    if (align > 0.999f) {
      caps.append(item);
    }
    else if (align < 1.0e-3f) {
      walls.append(item);
    }
    else {
      return 0;
    }
  }
  if (walls.size() != 4 || caps.size() != 2) {
    return 0;
  }
  const bool closed = opening_id == 0;
  float3 axis = cyl_axis;
  if (math::dot(caps[1].plane.o - caps[0].plane.o, axis) < 0.0f) {
    axis = -axis;
  }
  if (math::dot(caps[0].plane.o, axis) > math::dot(caps[1].plane.o, axis)) {
    std::swap(caps[0], caps[1]);
  }
  if (!closed) {
    if (caps[0].face_id == opening_id) {
      axis = -axis;
      std::swap(caps[0], caps[1]);
    }
    else if (caps[1].face_id != opening_id) {
      return 0;
    }
  }
  float3 side = math::cross(axis, walls[0].plane.n);
  if (math::length_squared(side) < 1.0e-8f) {
    side = math::cross(axis, float3(1.0f, 0.0f, 0.0f));
  }
  side = math::normalize(side);
  const float3 side_b = math::cross(axis, side);
  std::sort(walls.begin(), walls.end(), [&](const ShellFace &a, const ShellFace &b) {
    const float aa = atan2f(math::dot(a.plane.n, side_b), math::dot(a.plane.n, side));
    const float bb = atan2f(math::dot(b.plane.n, side_b), math::dot(b.plane.n, side));
    return aa < bb;
  });
  for (int i = 0; i < 4; i++) {
    if (math::dot(walls[i].plane.n, walls[(i + 2) % 4].plane.n) > -0.99f) {
      return 0;
    }
  }
  int tangent[2];
  int tangent_num = 0;
  const float tangent_tol = std::max(1.0e-3f, cyl.radius * 1.0e-3f);
  for (int i = 0; i < 4; i++) {
    const float gap = fabsf(-math::dot(walls[i].plane.n, cyl.o - walls[i].plane.o) - cyl.radius);
    if (gap <= tangent_tol) {
      if (tangent_num < 2) {
        tangent[tangent_num] = i;
      }
      tangent_num++;
    }
  }
  if (tangent_num != 2) {
    return 0;
  }
  int slot = tangent[0];
  if ((tangent[0] + 1) % 4 == tangent[1]) {
    slot = tangent[0];
  }
  else if ((tangent[1] + 1) % 4 == tangent[0]) {
    slot = tangent[1];
  }
  else {
    return 0;
  }
  const float height = fabsf(math::dot(caps[1].plane.o - caps[0].plane.o, axis));
  if (thickness >= height - tol || thickness >= cyl.radius + height ||
      (closed && thickness * 2.0f >= height - tol))
  {
    *r_err = "The shell is thicker than the box";
    return -1;
  }
  ShellFace wall_off[4];
  for (int i = 0; i < 4; i++) {
    wall_off[i] = walls[i];
    wall_off[i].plane.cylinder = false;
    wall_off[i].plane.o = walls[i].plane.o - walls[i].plane.n * thickness;
  }
  KPlane bot = caps[0].plane;
  bot.cylinder = false;
  bot.o = caps[0].plane.o - caps[0].plane.n * thickness;
  KPlane top = caps[1].plane;
  top.cylinder = false;
  const float punch = std::max(thickness, 0.25f);
  top.o = closed ? caps[1].plane.o - caps[1].plane.n * thickness :
                   caps[1].plane.o + caps[1].plane.n * punch;
  float3 bot_co[4];
  float3 top_co[4];
  for (int i = 0; i < 4; i++) {
    if (!k_planes_meet(wall_off[i].plane, wall_off[(i + 1) % 4].plane, bot, bot_co[i]) ||
        !k_planes_meet(wall_off[i].plane, wall_off[(i + 1) % 4].plane, top, top_co[i]))
    {
      *r_err = "The inner faces of the shell do not meet";
      return -1;
    }
  }
  float area = 0.0f;
  for (int i = 0; i < 4; i++) {
    area += math::dot(math::cross(bot_co[i] - bot_co[0], bot_co[(i + 1) % 4] - bot_co[0]), axis);
  }
  if (fabsf(area) < 1.0e-4f) {
    *r_err = "The shell is thicker than the box";
    return -1;
  }
  for (int i = 0; i < 4; i++) {
    if (math::distance(bot_co[i], bot_co[(i + 1) % 4]) < tol) {
      *r_err = "The shell is thicker than the box";
      return -1;
    }
  }
  const float inner_r = cyl.radius - thickness;
  const float reach = std::min(math::distance(bot_co[slot], bot_co[(slot + 1) % 4]),
                               math::distance(bot_co[slot], bot_co[(slot + 3) % 4]));
  if (inner_r > tol && reach <= inner_r + tol) {
    *r_err = "The shell is thicker than the fillet allows";
    return -1;
  }
  const float3 mid = (bot_co[0] + bot_co[1] + bot_co[2] + bot_co[3]) * 0.25f;
  for (int i = 0; i < 4; i++) {
    if (math::dot(wall_off[i].plane.n, mid - wall_off[i].plane.o) > tol) {
      *r_err = "The shell is thicker than the box";
      return -1;
    }
  }
  if (inner_r > tol &&
      fabsf(math::dot(walls[slot].plane.n, walls[(slot + 1) % 4].plane.n)) > 0.02f)
  {
    *r_err = "Shell works on a right-angled fillet so far";
    return -1;
  }
  if (closed) {
    KPlane originals[4] = {walls[0].plane, walls[1].plane, walls[2].plane, walls[3].plane};
    const int built = sheet_shell_sharp_closed(
        ob, caps[1].plane.n, Span<KPlane>(originals, 4), bot_co, top_co, r_err);
    if (built <= 0 || inner_r <= tol) {
      return built;
    }
    return sheet_shell_fillet_inner_corner(ob, axis, bot_co[slot], inner_r, tol, r_err);
  }
  /* Open or closed, the cavity is the sharp inset and the inner corner is a real edge
   * fillet. The new straight edges then take another fillet the same way a box edge does. */
  Object *tool = sheet_tool_surface_new("ShellCavity");
  Curve *tool_cu = id_cast<Curve *>(tool->data);
  float obmat[4][4];
  BKE_object_to_mat4(ob, obmat);
  BKE_object_apply_mat4(tool, obmat, false, false);
  auto drop = [&]() {
    sheet_tool_surface_free(tool);
    tool = nullptr;
  };
  auto add_face = [&](const float3 &a,
                      const float3 &b,
                      const float3 &c,
                      const float3 &d,
                      const float3 &outward) {
    const bool flip = math::dot(math::cross(b - a, c - a), outward) < 0.0f;
    Nurb *nu = flip ? k_quad_nurb(b, a, d, c) : k_quad_nurb(a, b, c, d);
    if (nu != nullptr) {
      BLI_addtail(&tool_cu->nurb, nu);
    }
    return nu != nullptr;
  };
  bool built = add_face(bot_co[0], bot_co[1], bot_co[3], bot_co[2], bot.n);
  built = built && add_face(top_co[0], top_co[1], top_co[3], top_co[2], top.n);
  for (int i = 0; i < 4; i++) {
    const int prev = (i + 3) % 4;
    built = built &&
            add_face(bot_co[prev], bot_co[i], top_co[prev], top_co[i], wall_off[i].plane.n);
  }
  if (!built) {
    drop();
    *r_err = "Shell could not build the inner body";
    return -1;
  }
  sheet_rebuild(tool);
  tool_cu = id_cast<Curve *>(tool->data);
  sheet_assign_kind(tool_cu);
  if (tool_cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    drop();
    *r_err = "Shell could not build the inner body";
    return -1;
  }
  const char *msg = "The filleted shell did not close";
  const int status = ed_sheet_boolean_tool(ob, tool, 1, &msg);
  drop();
  if (status < 0) {
    /* The rectangular punch meets the fillet arc on the opening and the arrangement
     * will not commit. Build the rounded cavity as faces; its inner fillet is the cylinder. */
    if (inner_r > tol) {
      KPlane originals[4] = {walls[0].plane, walls[1].plane, walls[2].plane, walls[3].plane};
      const int built = sheet_shell_round(ob,
                                          caps[1].face_id,
                                          axis,
                                          cyl,
                                          caps[1].plane,
                                          0.0f,
                                          Span<KPlane>(originals, 4),
                                          bot_co,
                                          slot,
                                          inner_r,
                                          r_err);
      if (built <= 0) {
        return built;
      }
      cu = id_cast<Curve *>(ob->data);
      sheet_carriers_ensure(cu);
      for (CurveSheetFace &face : cu->sheet_faces) {
        CurveSheetCarrier *carrier = face_carrier(cu, &face);
        const Nurb *nu = nurb_at(cu, face.nu_index);
        if (carrier == nullptr || nu == nullptr || nu->bp == nullptr) {
          continue;
        }
        if (nu->pntsu == 2 && nu->orderu == 2 && nu->pntsv == 3 && nu->orderv == 3) {
          carrier_set_cylinder(cu, carrier, cyl.o, axis, inner_r, 0);
        }
      }
      return 1;
    }
    *r_err = msg;
    return -1;
  }
  cu = id_cast<Curve *>(ob->data);
  SheetMass mass;
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID || (cu->sheet_flag & CU_SHEET_MISORIENTED) != 0 ||
      !sheet_mass_compute(cu, mass) || mass.failed_faces != 0 || mass.volume <= 0.0)
  {
    *r_err = "The filleted shell did not close";
    return -1;
  }
  if (inner_r <= tol) {
    return 1;
  }
  return sheet_shell_fillet_inner_corner(ob, axis, bot_co[slot], inner_r, tol, r_err);
}

#include "sheet_kernel_shell.inc"
#include "sheet_kernel_shell_analytic.inc"

bool sheet_shell_body(Object *ob,
                             const int opening_id,
                             const float thickness,
                             const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const bool closed = opening_id == 0;
  if ((!closed && face_by_id(cu, opening_id) == nullptr) || !std::isfinite(thickness) ||
      thickness <= 0.0f)
  {
    *r_err = "Shell needs an opening face and a thickness";
    return false;
  }
  if (!closed) {
    const char *cyl_err = "Shell failed";
    const int cyl = sheet_shell_cylinder(ob, opening_id, thickness, &cyl_err);
    if (cyl > 0) {
      return true;
    }
    if (cyl < 0) {
      *r_err = cyl_err;
      return false;
    }
    cu = id_cast<Curve *>(ob->data);
  }
  {
    const char *fillet_err = "Shell failed";
    const int filleted = sheet_shell_fillet_box(ob, opening_id, thickness, &fillet_err);
    if (filleted > 0) {
      return true;
    }
    if (filleted < 0) {
      *r_err = fillet_err;
      return false;
    }
    cu = id_cast<Curve *>(ob->data);
  }
  if (closed) {
    const int analytic = sheet_shell_closed_analytic(ob, thickness, r_err);
    if (analytic != 0) {
      return analytic > 0;
    }
  }
  /* Any other body bounded by planes (L5.5): sheet_kernel_shell.inc. */
  const char *planar_err = "Shell failed";
  if (sheet_shell_planar(ob, opening_id, thickness, &planar_err) <= 0) {
    *r_err = planar_err;
    return false;
  }
  return true;
}

/**
 * Thicken or hollow `ob` (K2). A closed solid has no open sheet to thicken; hollowing one makes
 * a cavity, the closed shell. An open sheet becomes a slab: its faces offset, walls along its
 * open sides. Whatever is not one valid solid of positive exact volume afterwards goes back as
 * it was and is refused, with the reason. Thicken used to offset every face of a solid on its
 * own and wall every side, leaving overlapping shells it then committed.
 */
bool sheet_thicken_body(
    Object *ob, const float thickness, const bool hollow, int *r_made, const char **r_err)
{
  sheet_rebuild(ob);
  Curve *cu = id_cast<Curve *>(ob->data);
  *r_made = 0;
  if (fabsf(thickness) <= sheet_tol_of(cu)) {
    *r_err = "The thickness is below the tolerance of the sheet";
    return false;
  }
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    *r_err = "Could not save the sheet before the thicken";
    return false;
  }
  auto fail = [&](const char *why) {
    sheet_restore(ob, snapshot);
    BKE_id_free(nullptr, snapshot);
    *r_err = why;
    return false;
  };
  const bool solid = cu->sheet_kind == CU_SHEET_KIND_SOLID;
  if (solid && !hollow) {
    return fail("A solid has no open sheet to thicken: Shell or Hollow it instead");
  }
  if (solid) {
    const int faces_before = BLI_listbase_count(&cu->sheet_faces);
    const char *why = "Hollow failed";
    if (!sheet_shell_body(ob, 0, fabsf(thickness), &why)) {
      return fail(why);
    }
    *r_made = BLI_listbase_count(&id_cast<Curve *>(ob->data)->sheet_faces) - faces_before;
  }
  else if (ed_sheet_planar_kind(ob) == 2) {
    const char *why = "Could not extrude the planar boundaries";
    if (!ed_sheet_thicken_planar(ob, hollow ? -fabsf(thickness) : thickness, r_made, &why)) {
      return fail(why);
    }
  }
  else {
    const int made = thicken_sheet(ob, thickness, hollow);
    if (made < 0) {
      return fail(
          "Thicken works on untrimmed faces whose sides are open or shared along their "
          "whole length so far");
    }
    *r_made = made;
  }
  cu = id_cast<Curve *>(ob->data);
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID || (cu->sheet_flag & CU_SHEET_MISORIENTED) != 0) {
    return fail(
        "The thickened sheet does not close into one solid: offsets of faces that meet "
        "at a crease do not meet each other yet");
  }
  const bool valid = sheet_validate_forced(ob, hollow ? "hollow.check" : "thicken.check");
  SheetMass mass;
  if (!valid || !sheet_mass_compute(cu, mass) || mass.failed_faces != 0 || mass.volume <= 0.0) {
    return fail("The thickened sheet would not be a valid solid");
  }
  BKE_id_free(nullptr, snapshot);
  return true;
}

void k_reflect_curve(Curve *cu, const float3 &origin, const float3 &normal)
{
  auto reflect = [&](float3 p) { return p - normal * (2.0f * math::dot(p - origin, normal)); };
  for (Nurb &nu : cu->nurb) {
    if (nu.bp == nullptr) {
      continue;
    }
    const int count = std::max(nu.pntsu, 1) * std::max(nu.pntsv, 1);
    for (int i = 0; i < count; i++) {
      float3 p(nu.bp[i].vec);
      copy_v3_v3(nu.bp[i].vec, reflect(p));
    }
    /* Reflection reverses the surface. Turn one parameter back so the loops still
     * point out of the body and the copy is not marked inside out. */
    flip_face_nurb(&nu);
  }
  /* The old loops still describe the unflipped surface. Rebuild them from the nurbs. */
  BKE_curve_sheet_clear(cu);
}

void k_transform_curve(Curve *cu, const float4x4 &transform)
{
  const bool reverses_orientation = math::determinant(float3x3(transform)) < 0.0f;
  for (Nurb &nu : cu->nurb) {
    if (nu.bp == nullptr) {
      continue;
    }
    const int count = std::max(nu.pntsu, 1) * std::max(nu.pntsv, 1);
    for (int i = 0; i < count; i++) {
      const float3 point = math::transform_point(transform, float3(nu.bp[i].vec));
      copy_v3_v3(nu.bp[i].vec, point);
    }
    if (reverses_orientation) {
      flip_face_nurb(&nu);
    }
  }
  BKE_curve_sheet_clear(cu);
}

#include "sheet_split_planar.inc"

#include "sheet_fillet_vary.inc"
