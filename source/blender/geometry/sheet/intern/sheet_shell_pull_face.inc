/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Part of the shell: pull-face.
 * Included by sheet_kernel.cc.
 */

#include "sheet_shell_fwd.inc"

/** Defined with the offset patch tools; a cylinder pull can grow a planar side-wall patch. */
static bool k_cover_plane_patch(Curve *cu, const CurveSheetFace *face, Span<float3> points);

static void offset_nurb(Nurb *nu, float distance)
{
  if (nu == nullptr || nu->bp == nullptr) {
    return;
  }
  for (int v = 0; v < nu->pntsv; v++) {
    for (int u = 0; u < nu->pntsu; u++) {
      float c[3], cu0[3], cv0[3], du[3], dv[3], n[3];
      bp_get(nu, u, v, c);
      bp_get(nu, u + 1, v, cu0);
      bp_get(nu, u, v + 1, cv0);
      if (u + 1 >= nu->pntsu) {
        bp_get(nu, u - 1, v, cu0);
        sub_v3_v3v3(du, c, cu0);
      }
      else {
        sub_v3_v3v3(du, cu0, c);
      }
      if (v + 1 >= nu->pntsv) {
        bp_get(nu, u, v - 1, cv0);
        sub_v3_v3v3(dv, c, cv0);
      }
      else {
        sub_v3_v3v3(dv, cv0, c);
      }
      cross_v3_v3v3(n, du, dv);
      if (normalize_v3(n) < 1.0e-8f) {
        continue;
      }
      madd_v3_v3fl(nu->bp[v * nu->pntsu + u].vec, n, distance);
    }
  }
}

bool face_is_whole(Curve *cu, const CurveSheetFace *face)
{
  if (face == nullptr) {
    return false;
  }
  int users = 0;
  for (const CurveSheetFace &it : cu->sheet_faces) {
    if (it.nu_index == face->nu_index) {
      users++;
    }
  }
  if (users != 1 || face_has_hole(cu, face->face_id)) {
    return false;
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face->face_id && edge.side < 0) {
      return false;
    }
  }
  return true;
}

Nurb *detach_face(Object *ob, CurveSheetFace *face)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  Nurb *src = nurb_at(cu, face->nu_index);
  if (src == nullptr) {
    return nullptr;
  }
  Nurb *dup = BKE_nurb_duplicate(src);
  if (dup == nullptr) {
    return nullptr;
  }
  BLI_addtail(&cu->nurb, dup);
  const int index = nurb_index(cu, dup);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face->face_id) {
      edge.nu_index = index;
    }
  }
  /* The copy lies on the same surface: a carrier of its own of the same kind. */
  const CurveSheetCarrier *from = face_carrier(cu, face);
  CurveSheetCarrier *carrier = carrier_new(cu, index);
  if (from != nullptr) {
    carrier_kind_copy(carrier, from);
  }
  face->nu_index = index;
  face->carrier_id = carrier->carrier_id;
  return dup;
}

static void sheet_detach_shared(Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<int> seen;
  Vector<CurveSheetFace *> extra;
  for (CurveSheetFace &face : cu->sheet_faces) {
    bool first = true;
    for (const int index : seen) {
      if (index == face.nu_index) {
        first = false;
        break;
      }
    }
    if (first) {
      seen.append(face.nu_index);
    }
    else {
      extra.append(&face);
    }
  }
  for (CurveSheetFace *face : extra) {
    detach_face(ob, face);
  }
}

/**
 * After a face moved, its coedges carry the boundary with it: each gets its own copy of
 * its curve that follows the moved face, and its own vertices. The faces on the other
 * side keep the curve they had, so their trims stay as they were.
 */
static void reproject_face_edges(Object *ob, int face_id)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float stol = sheet_sample_tol(cu);
  Vector<CurveSheetEdge *> moved;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face_id) {
      moved.append(&edge);
    }
  }
  for (CurveSheetEdge *edge : moved) {
    CurveSheetEdge *partner = (edge->partner_edge_id != 0) ?
                                  edge_by_id(cu, edge->partner_edge_id) :
                                  nullptr;
    if (partner != nullptr && partner->face_id != face_id) {
      /* The partner keeps the curve. This coedge gets a copy that follows its face. */
      sheet_unpair(cu, partner, edge, stol);
    }
    else if (CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id)) {
      const int slot = curve_slot_of(curve, edge->edge_id);
      if (slot >= 0) {
        curve_follow_face(cu, curve, slot, stol);
      }
    }
  }
  Vector<std::pair<int, int>> fresh;
  auto renew = [&](int &id, const float co[3]) {
    if (id == 0) {
      return;
    }
    for (const std::pair<int, int> &it : fresh) {
      if (it.first == id) {
        id = it.second;
        return;
      }
    }
    const int neu = vert_new(cu, co)->vert_id;
    fresh.append({id, neu});
    id = neu;
  };
  for (CurveSheetEdge *edge : moved) {
    CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    if (curve == nullptr || curve->co_num < 1) {
      continue;
    }
    const float *first = &curve->co[0];
    const float *last = &curve->co[size_t(curve->co_num - 1) * 3];
    copy_v3_v3(edge->a, edge->reversed ? last : first);
    copy_v3_v3(edge->b, edge->reversed ? first : last);
    renew(edge->vert_a_id, edge->a);
    renew(edge->vert_b_id, edge->b);
    curve->vert_a_id = edge->reversed ? edge->vert_b_id : edge->vert_a_id;
    curve->vert_b_id = edge->reversed ? edge->vert_a_id : edge->vert_b_id;
    vert_move(cu, edge->vert_a_id, edge->a);
    vert_move(cu, edge->vert_b_id, edge->b);
  }
}

/** The distinct nurb indices of the sheet, for a body test over the whole body. */
static Vector<int> sheet_carrier_nurbs(Curve *cu)
{
  Vector<int> carriers;
  for (const CurveSheetFace &it : cu->sheet_faces) {
    if (!carriers.contains(it.nu_index)) {
      carriers.append(it.nu_index);
    }
  }
  return carriers;
}

/** Every coedge of `face` across which the neighbor is coplanar with it. */
bool face_neighbors_coplanar(Curve *cu, CurveSheetFace *face, const float flat)
{
  float3 n;
  if (!face_plane(cu, face, flat, n)) {
    return false;
  }
  const CurveSheetCarrier *own = face_carrier(cu, face);
  int across_count = 0;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    const CurveSheetEdge *partner = (edge.partner_edge_id != 0) ?
                                        edge_by_id(cu, edge.partner_edge_id) :
                                        nullptr;
    if (partner == nullptr || partner->face_id == face->face_id) {
      return false;
    }
    const CurveSheetFace *other = face_by_id(cu, partner->face_id);
    if (other == nullptr) {
      return false;
    }
    const CurveSheetCarrier *oc = face_carrier(cu, other);
    if (oc == nullptr) {
      return false;
    }
    /* The face the region was cut out of shares its surface: an imprint leaves the region and
     * the ring around it on one carrier, and that is exactly this case. */
    if (oc == own) {
      across_count++;
      continue;
    }
    float3 on;
    /* Parallel enough to be the same plane: as tight as #SHEET_COS_PARALLEL, which lives past
     * this fragment's include. */
    if (!face_plane(cu, other, flat, on) || math::dot(on, n) < 1.0f - 5.0e-7f) {
      return false;
    }
    const float3 op = d3f(oc->origin) - d3f(own->origin);
    if (fabsf(math::dot(op, n)) > flat) {
      return false;
    }
    across_count++;
  }
  return across_count > 0;
}

/** A wall from `base` to `base + d`: the two rows are the same curve, so the wall is the
 * boundary swept, not a rough strip. A boundary that ends where it starts -- a circle, or a
 * loop pressed in as one closed curve -- sweeps a wall that closes on itself: the seam point
 * is written once and the wall is cyclic, so the two sides of the seam are the wall itself and
 * not a pair of ends left unsewn.
 *
 * A sampled boundary is interpolated linearly. Source-span joints are already separate
 * coedges; treating the samples as higher-order control points would change the outline. */
static void sheet_add_wall(Curve *cu, const Vector<float3> &base, const float3 &d)
{
  if (base.size() < 2) {
    return;
  }
  /* Closed when the last sample is the first one again: the loop came round to its start. */
  bool closed = base.size() > 3 && math::distance(base.first(), base.last()) <= sheet_tol_of(cu);
  const int count = closed ? int(base.size()) - 1 : int(base.size());
  Nurb *wall = MEM_callocN<Nurb>(__func__);
  wall->type = CU_NURBS;
  wall->pntsu = count;
  wall->pntsv = 2;
  wall->orderu = 2;
  wall->orderv = 2;
  wall->resolu = 12;
  wall->resolv = 1;
  wall->flag = CU_SMOOTH;
  wall->flagu = closed ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT;
  wall->flagv = CU_NURB_ENDPOINT;
  wall->bp = MEM_calloc_arrayN<BPoint>(size_t(count) * 2, __func__);
  for (int i = 0; i < count; i++) {
    copy_v3_v3(wall->bp[i].vec, base[i]);
    wall->bp[i].vec[3] = 1.0f;
    copy_v3_v3(wall->bp[count + i].vec, base[i] + d);
    wall->bp[count + i].vec[3] = 1.0f;
  }
  BKE_nurb_knot_calc_u(wall);
  BKE_nurb_knot_calc_v(wall);
  if (wall->knotsu == nullptr || wall->knotsv == nullptr) {
    BKE_nurb_free(wall);
    return;
  }
  BLI_addtail(&cu->nurb, wall);
}

/**
 * The face across `face` along `move`: the nearest planar face whose plane is parallel to the
 * face's own and below it along the move, and how far it is. Zero when no opposing plane
 * is found; the caller compares its distance with the requested push depth.
 *
 * `move` goes out of the body; the face across is the one the move runs into going the other
 * way, so its outward normal opposes the move.
 */
static int sheet_face_across(
    Curve *cu, const CurveSheetFace *face, const float3 &move, const float flat, float &r_through)
{
  r_through = 0.0f;
  float near[3];
  face_inside_point(cu, face->face_id, near);
  int far_id = 0;
  float best = 1.0e30f;
  for (const CurveSheetFace &other : cu->sheet_faces) {
    if (other.face_id == face->face_id) {
      continue;
    }
    float3 raw;
    if (!face_plane(cu, &other, flat, raw)) {
      continue;
    }
    /* The move runs into the face across going the other way: their outward normals turn
     * apart, and the face lies ahead along -move. The carrier normal and the outward normal
     * disagree when the face's sense flips the carrier, so either one being opposite counts. */
    const float3 out = (other.sense < 0) ? -raw : raw;
    if (math::dot(raw, move) > -0.9999f && math::dot(out, move) > -0.9999f) {
      continue;
    }
    float far[3];
    face_inside_point(cu, other.face_id, far);
    const float t = math::dot(float3(far) - float3(near), move);
    if (t < -flat && -t < best) {
      best = -t;
      far_id = other.face_id;
    }
  }
  r_through = (far_id != 0) ? best : 0.0f;
  return far_id;
}

/**
 * Push a face of a solid clean through the other side of it: the face and its boundary go all
 * the way to the face across, the face across opens where the boundary lands, and a wall runs
 * from the old boundary to the new opening. That is a hole through the solid, which is what a
 * pull past the far side means -- SketchUp's "push through".
 *
 * The region's wall path is reused: the boundary sweeps a wall down to the plane across, and
 * the face across is cut by the boundary there the way a sketch region is pressed into a face.
 *
 * Returns 1 when the push went through, 0 when the move does not reach a face across (the pull
 * is a pocket or a boss after all), and -1 with the reason when it reaches one and cannot be
 * made -- with the sheet as it was.
 */
static int sheet_pull_through(Object *ob,
                              CurveSheetFace *face,
                              const float3 &move,
                              const float distance,
                              const float flat,
                              const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  float across = 0.0f;
  const int far_id = sheet_face_across(cu, face, move, flat, across);
  /* Reaching the far plane opens the hole. A distance short of it remains a pocket;
   * only the geometric sewing tolerance is used here, never an interaction snap band. */
  const float tol = std::max(sheet_tol_of(cu), 1.0e-6f);
  if (far_id == 0 || distance > -across + tol) {
    return 0;
  }
  const int own_id = face->face_id;
  /* The boundary of the face, in object space: the wall starts exactly where it was. The ring
   * closed is what cuts the far face; the segments are what makes the wall, one per coedge, so
   * the walls meet at the corners of the face the way the boundary does -- a ring built as one
   * open-ended surface would leave the seam at its start unsewn. */
  Vector<Vector<float3>> rings;
  Vector<Vector<int>> ring_breaks;
  Vector<Vector<Vector<float3>>> segments;
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id != own_id || loop.kind != CU_SHEET_LOOP_OUTER) {
      continue;
    }
    Vector<float3> ring;
    Vector<int> breaks;
    Vector<Vector<float3>> parts;
    for (const CurveSheetEdge *edge : edges_of_loop(cu, loop.loop_id)) {
      Vector<float3> pts;
      if (!coedge_points(cu, edge, pts)) {
        *r_err = "The boundary of the face could not be sampled";
        return -1;
      }
      if (pts.size() < 2) {
        continue;
      }
      breaks.append(ring.is_empty() ? 0 : int(ring.size()) - 1);
      parts.append(pts);
      for (const float3 &p : pts) {
        if (ring.is_empty() || math::distance_squared(ring.last(), p) > 1.0e-12f) {
          ring.append(p);
        }
      }
    }
    if (ring.size() >= 3) {
      rings.append(std::move(ring));
      ring_breaks.append(std::move(breaks));
      segments.append(std::move(parts));
    }
  }
  if (rings.is_empty()) {
    *r_err = "The face has no boundary to push through";
    return -1;
  }
  /* The wall goes to the plane across, however far past it the drag reached: past the far
   * side there is no more solid to cut, so the opening is where the boundary lands. */
  const float3 d = move * -across;

  /* Where the face across is cut: the boundary walked to its plane, in world space. */
  const float4x4 to_world = ob->object_to_world();
  Vector<Vector<float>> world_rings;
  Vector<int> counts;
  for (const Vector<float3> &ring : rings) {
    Vector<float> flat_ring;
    for (const float3 &p : ring) {
      const float3 at = math::transform_point(to_world, p + d);
      flat_ring.append(at.x);
      flat_ring.append(at.y);
      flat_ring.append(at.z);
    }
    world_rings.append(std::move(flat_ring));
    counts.append(int(ring.size()));
  }
  Vector<const float *> ptrs;
  for (const Vector<float> &ring : world_rings) {
    ptrs.append(ring.data());
  }
  Curve *snap = sheet_snapshot(ob);
  if (snap == nullptr) {
    *r_err = "Could not save the sheet before pushing through";
    return -1;
  }
  {
    const int far_nu = face_by_id(cu, far_id)->nu_index;
    Vector<int> far_faces_before;
    for (const CurveSheetFace &other : cu->sheet_faces) {
      if (other.nu_index == far_nu) {
        far_faces_before.append(other.face_id);
      }
    }
    const char *cut_err = nullptr;
    const int cut = ed_sheet_imprint_loops_pressed(ob,
                                                   far_id,
                                                   ptrs.data(),
                                                   counts.data(),
                                                   int(ptrs.size()),
                                                   &cut_err,
                                                   nullptr,
                                                   ring_breaks.data());
    cu = id_cast<Curve *>(ob->data);
    if (cut != ptrs.size() || face_by_id(cu, far_id) == nullptr) {
      if (snap != nullptr) {
        sheet_restore(ob, snap);
        BKE_id_free(nullptr, snap);
      }
      *r_err = (cut_err != nullptr) ? cut_err :
                                      "The boundary could not be cut into the face across";
      return -1;
    }
    /* The piece inside the ring goes: that is the opening. It is the face on the far carrier
     * that was not there before the cut; the ring around it stays. */
    Vector<int> opened;
    for (const CurveSheetFace &other : cu->sheet_faces) {
      if (other.nu_index == far_nu && !far_faces_before.contains(other.face_id)) {
        opened.append(other.face_id);
      }
    }
    for (const int face_id : opened) {
      sheet_kef_face(cu, face_id);
    }
  }
  /* The face that was pushed goes, and its carrier with it unless the ring around it still uses
   * it: a nurb left without a face would come back as a face of its own on the rebuild, right
   * where the hole is supposed to open. */
  const int own_nu = face_by_id(cu, own_id)->nu_index;
  sheet_kef_face(cu, own_id);
  if (!face_has_nu(cu, own_nu)) {
    ed_sheet_drop_nurb(ob, own_nu);
  }
  sheet_rebuild(ob);
  /* The wall from where the boundary was to where it landed, one stream per coedge. */
  cu = id_cast<Curve *>(ob->data);
  for (const Vector<Vector<float3>> &parts : segments) {
    for (const Vector<float3> &part : parts) {
      sheet_add_wall(cu, part, d);
    }
  }
  sheet_rebuild(ob);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    sheet_restore(ob, snap);
    BKE_id_free(nullptr, snap);
    *r_err = "The through hole did not sew into a closed solid";
    return -1;
  }
  if (snap != nullptr) {
    BKE_id_free(nullptr, snap);
  }
  return 1;
}

/**
 * Pull a face that a cut made in a planar face: its neighbors are the face it was cut out of,
 * in the same plane, so they cannot run along the pull the way #sheet_pull_solid needs. The
 * face rises off the plane and its boundary sweeps a wall down to where it was, so the solid
 * stays closed and a boss or a pocket comes out. The neighbors keep the boundary they had.
 *
 * Distance zero after a snapshot is the same sheet; a negative distance pushes the region in
 * and the wall goes down into the solid.
 */
static bool sheet_pull_region(Object *ob,
                              CurveSheetFace *face,
                              const float distance,
                              const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const float flat = std::max(tol, stol);
  float3 n;
  if (!face_plane(cu, face, flat, n)) {
    *r_err = "Pull works on planar faces so far";
    return false;
  }
  if (!face_neighbors_coplanar(cu, face, flat)) {
    *r_err = "A region is pulled where the faces around it lie in its plane";
    return false;
  }
  /* Outward is the way the face points: #sheet_orient_faces keeps `sense` pointing out of the
   * solid. A probe just off the face is the fallback for a face from before that. */
  const CurveSheetCarrier *carrier = face_carrier(cu, face);
  if (carrier != nullptr && face->sense != 0) {
    if (face->sense < 0) {
      n = -n;
    }
  }
  else {
    float inside[3];
    face_inside_point(cu, face->face_id, inside);
    Vector<int> carriers = sheet_carrier_nurbs(cu);
    float3 lo(1.0e30f), hi(-1.0e30f);
    for (const int index : carriers) {
      const Nurb *cnu = nurb_at(cu, index);
      for (int i = 0; i < cnu->pntsu * cnu->pntsv; i++) {
        lo = math::min(lo, float3(cnu->bp[i].vec));
        hi = math::max(hi, float3(cnu->bp[i].vec));
      }
    }
    const float h = std::max(math::distance(lo, hi) * 1.0e-3f, 2.0f * tol);
    if (body_contains(cu, carriers, float3(inside) + n * h)) {
      n = -n;
    }
  }
  const float3 d = n * distance;

  /* Pushed in past the far side of the solid, the region is a hole through it. */
  if (distance < 0.0f) {
    const int through = sheet_pull_through(ob, face, n, distance, flat, r_err);
    if (through != 0) {
      return through > 0;
    }
  }

  /* The coedges of the face, and their partners, which keep their boundary. */
  Vector<const CurveSheetEdge *> across;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    const CurveSheetEdge *partner = (edge.partner_edge_id != 0) ?
                                        edge_by_id(cu, edge.partner_edge_id) :
                                        nullptr;
    if (partner == nullptr || edge.curve_id == 0 || curve_by_id(cu, edge.curve_id) == nullptr) {
      *r_err = "The region is not closed off by its neighbors";
      return false;
    }
    across.append(partner);
  }
  if (across.is_empty()) {
    *r_err = "The region is not closed off by its neighbors";
    return false;
  }

  /* The boundary where it was: the wall starts there. Sampled before the face moves. */
  Vector<Vector<float3>> base_loops;
  for (const CurveSheetEdge *edge : across) {
    const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    Vector<float3> co;
    for (int i = 0; i < curve->co_num; i++) {
      co.append(curve_co(curve, i));
    }
    base_loops.append(std::move(co));
  }

  /* Move the face; its coedges get their own curves that follow it. */
  int users = 0;
  for (const CurveSheetFace &it : cu->sheet_faces) {
    users += it.nu_index == face->nu_index;
  }
  Nurb *nu = (users > 1) ? detach_face(ob, face) : nurb_at(cu, face->nu_index);
  if (nu == nullptr) {
    *r_err = "Could not move the face";
    return false;
  }
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    add_v3_v3(nu->bp[i].vec, d);
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  carrier_translate(face_carrier(cu, face), d);
  reproject_face_edges(ob, face->face_id);

  /* A wall along every boundary curve: its base is where the neighbor still is, its top where
   * the face went. */
  for (const Vector<float3> &base : base_loops) {
    sheet_add_wall(cu, base, d);
  }

  /* Faces for the walls, and the sharing between them and the faces they touch. */
  sheet_rebuild(ob);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    *r_err = "The pulled region did not sew into a closed solid";
    return false;
  }
  return true;
}

struct SheetCylinderSideBoundary {
  int edge_id = 0;
  int neighbor_face_id = 0;
};

/** Place the rebuilt cylinder's periodic seam in the largest gap between this face's arc samples.
 * This keeps a growing face on one side of the seam instead of turning its chart into the
 * complementary arc when the boundary crosses the old, arbitrary seam. */
static float3 sheet_pull_cylinder_seam_radial(Curve *cu,
                                              const CurveSheetFace *face,
                                              const Nurb *old,
                                              const float3 &origin,
                                              const float3 &axis)
{
  const float3 seed = (fabsf(axis.x) < 0.8f) ? float3(1.0f, 0.0f, 0.0f) :
                                              float3(0.0f, 1.0f, 0.0f);
  const float3 basis_x = math::normalize(math::cross(axis, seed));
  const float3 basis_y = math::normalize(math::cross(axis, basis_x));
  Vector<float> angles;
  Set<int> seen_curves;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (face == nullptr || edge.face_id != face->face_id || edge.curve_id == 0 ||
        !seen_curves.add(edge.curve_id))
    {
      continue;
    }
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (curve == nullptr || curve->curve_kind != CU_SHEET_CURVE_KIND_CIRCLE || curve->co == nullptr)
    {
      continue;
    }
    for (int i = 0; i < curve->co_num; i++) {
      const float3 delta = float3(&curve->co[size_t(i) * 3]) - origin;
      const float3 radial = delta - axis * math::dot(delta, axis);
      if (math::length_squared(radial) <= 1.0e-12f) {
        continue;
      }
      float angle = atan2f(math::dot(radial, basis_y), math::dot(radial, basis_x));
      if (angle < 0.0f) {
        angle += 2.0f * float(M_PI);
      }
      angles.append(angle);
    }
  }

  float3 seam_radial(0.0f);
  if (angles.size() >= 2) {
    std::sort(angles.begin(), angles.end());
    angles.resize(std::unique(angles.begin(), angles.end(), [](const float a, const float b) {
                    return fabsf(a - b) <= 1.0e-4f;
                  }) - angles.begin());
    if (angles.size() >= 2) {
      const float two_pi = 2.0f * float(M_PI);
      float largest_gap = -1.0f;
      float seam_angle = 0.0f;
      for (int i = 0; i < angles.size(); i++) {
        const float start = angles[i];
        const float end = (i + 1 < angles.size()) ? angles[i + 1] : angles[0] + two_pi;
        if (end - start > largest_gap) {
          largest_gap = end - start;
          seam_angle = start + largest_gap * 0.5f;
        }
      }
      seam_radial = basis_x * cosf(seam_angle) + basis_y * sinf(seam_angle);
    }
  }

  /* A cylindrical face without circular coedges (for example a full open sheet) still gets a
   * stable seam opposite an interior point when that point has a radial direction. */
  if (math::length_squared(seam_radial) <= 1.0e-12f) {
    float inside[3];
    face_inside_point(cu, face->face_id, inside);
    const float3 delta = float3(inside) - origin;
    const float3 radial = delta - axis * math::dot(delta, axis);
    if (math::length_squared(radial) > 1.0e-12f) {
      seam_radial = -math::normalize(radial);
    }
  }
  if (math::length_squared(seam_radial) <= 1.0e-12f && old != nullptr && old->bp != nullptr) {
    for (int i = 0; i < old->pntsu * old->pntsv; i++) {
      const float3 delta = float3(old->bp[i].vec) - origin;
      const float3 radial = delta - axis * math::dot(delta, axis);
      if (math::length_squared(radial) > 1.0e-12f) {
        seam_radial = math::normalize(radial);
        break;
      }
    }
  }
  return (math::length_squared(seam_radial) > 1.0e-12f) ? math::normalize(seam_radial) : basis_x;
}

/** Recompute one cylindrical edge at the intersection with a plane parallel to the axis. */
static bool sheet_pull_cylinder_intersection(CurveSheetCurve *curve,
                                             const CurveSheetCarrier *plane,
                                             const float3 &origin,
                                             const float3 &axis,
                                             const float radius,
                                             const float tol,
                                             const char **r_err)
{
  if (curve == nullptr || curve->co == nullptr || curve->co_num < 2 || plane == nullptr ||
      plane->kind != CU_SHEET_CARRIER_PLANE)
  {
    *r_err = "The cylinder boundary has no planar intersection to follow";
    return false;
  }

  const float3 normal = math::normalize(d3f(plane->normal));
  const float3 radial_normal = normal - axis * math::dot(normal, axis);
  const float normal_length = math::length(radial_normal);
  if (normal_length < 1.0e-4f || fabsf(math::dot(normal, axis)) > 1.0e-4f) {
    *r_err = "The cylinder side wall is not parallel to its axis";
    return false;
  }
  const float3 radial_axis = radial_normal / normal_length;
  const float offset = -math::dot(normal, origin - d3f(plane->origin)) / normal_length;
  if (fabsf(offset) >= radius - tol) {
    *r_err = "The cylinder would stop intersecting a neighboring wall";
    return false;
  }
  const float3 radial_side = math::normalize(math::cross(axis, radial_axis));
  const float side = sqrtf(std::max(0.0f, radius * radius - offset * offset));
  const float3 candidate_a = radial_axis * offset + radial_side * side;
  const float3 candidate_b = radial_axis * offset - radial_side * side;
  const float *middle = &curve->co[size_t(curve->co_num / 2) * 3];
  const float3 middle_delta = float3(middle) - origin;
  const float3 middle_radial = middle_delta - axis * math::dot(middle_delta, axis);
  const float3 chosen = (math::distance_squared(middle_radial, candidate_a) <=
                         math::distance_squared(middle_radial, candidate_b)) ?
                            candidate_a :
                            candidate_b;

  for (int i = 0; i < curve->co_num; i++) {
    float *point = &curve->co[size_t(i) * 3];
    const float3 delta = float3(point) - origin;
    const float axial = math::dot(delta, axis);
    copy_v3_v3(point, origin + axis * axial + chosen);
  }
  return true;
}

/** Rebuild a circular cap trim between the moved cylinder/side-wall intersections. */
static bool sheet_pull_cylinder_circle(CurveSheetCurve *curve,
                                       const float3 &origin,
                                       const float3 &axis,
                                       const float radius,
                                       const Map<int, float3> &side_vertices,
                                       const float scale,
                                       const char **r_err)
{
  if (curve == nullptr || curve->co == nullptr || curve->co_num < 2) {
    *r_err = "The cylindrical cap boundary has no samples";
    return false;
  }
  if ((curve->flag & CU_SHEET_CURVE_CLOSED) != 0) {
    for (int i = 0; i < curve->co_num; i++) {
      float *point = &curve->co[size_t(i) * 3];
      const float3 delta = float3(point) - origin;
      const float3 along = axis * math::dot(delta, axis);
      copy_v3_v3(point, origin + along + (delta - along) * scale);
    }
    return true;
  }

  const float3 center = d3f(curve->curve_origin);
  const float3 axis_center = origin + axis * math::dot(center - origin, axis);
  const float3 first_delta = curve_co(curve, 0) - axis_center;
  const float3 first_radial = first_delta - axis * math::dot(first_delta, axis);
  if (math::length_squared(first_radial) <= 1.0e-12f) {
    *r_err = "The cylindrical cap boundary has no radial direction";
    return false;
  }
  const float3 basis_x = math::normalize(first_radial);
  const float3 basis_y = math::normalize(math::cross(axis, basis_x));
  constexpr float two_pi = 2.0f * float(M_PI);
  Vector<float> angles(curve->co_num);
  for (int i = 0; i < curve->co_num; i++) {
    const float3 delta = curve_co(curve, i) - axis_center;
    const float3 radial = delta - axis * math::dot(delta, axis);
    float angle = atan2f(math::dot(radial, basis_y), math::dot(radial, basis_x));
    if (i > 0) {
      while (angle - angles[i - 1] > float(M_PI)) {
        angle -= two_pi;
      }
      while (angle - angles[i - 1] < -float(M_PI)) {
        angle += two_pi;
      }
    }
    angles[i] = angle;
  }
  const float old_sweep = angles.last() - angles.first();
  if (fabsf(old_sweep) <= 1.0e-5f) {
    *r_err = "The cylindrical cap boundary has no angular span";
    return false;
  }

  auto angle_from_point = [&](const float3 &point) {
    const float3 delta = point - axis_center;
    const float3 radial = delta - axis * math::dot(delta, axis);
    return atan2f(math::dot(radial, basis_y), math::dot(radial, basis_x));
  };
  const float3 *start_point = side_vertices.lookup_ptr(curve->vert_a_id);
  const float3 *end_point = side_vertices.lookup_ptr(curve->vert_b_id);
  const float start_angle = (start_point != nullptr) ? angle_from_point(*start_point) :
                                                       angles.first();
  float end_angle = (end_point != nullptr) ? angle_from_point(*end_point) : angles.last();
  const float target_end = start_angle + old_sweep;
  end_angle += two_pi * roundf((target_end - end_angle) / two_pi);

  for (int i = 0; i < curve->co_num; i++) {
    const float t = clamp_f((angles[i] - angles.first()) / old_sweep, 0.0f, 1.0f);
    const float angle = start_angle + (end_angle - start_angle) * t;
    const float3 radial = basis_x * cosf(angle) + basis_y * sinf(angle);
    copy_v3_v3(&curve->co[size_t(i) * 3], axis_center + radial * radius);
  }
  if (start_point != nullptr) {
    copy_v3_v3(curve->co, *start_point);
  }
  if (end_point != nullptr) {
    copy_v3_v3(&curve->co[size_t(curve->co_num - 1) * 3], *end_point);
  }
  return true;
}

/** The radial direction out of a cylindrical face, determined from the body it bounds. */
static float sheet_cylinder_outward_sign(Curve *cu,
                                         const CurveSheetFace *face,
                                         const CurveSheetCarrier *carrier)
{
  float inside[3];
  face_inside_point(cu, face->face_id, inside);
  const float3 axis = math::normalize(d3f(carrier->axis));
  const float3 origin = d3f(carrier->origin);
  const float3 rel = float3(inside) - origin;
  const float3 radial = rel - axis * math::dot(rel, axis);
  if (math::length_squared(radial) <= 1.0e-12f) {
    return 0.0f;
  }
  const float3 out = math::normalize(radial);
  Vector<int> carriers = sheet_carrier_nurbs(cu);
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (const int index : carriers) {
    const Nurb *cnu = nurb_at(cu, index);
    if (cnu == nullptr) {
      continue;
    }
    for (int i = 0; i < cnu->pntsu * cnu->pntsv; i++) {
      lo = math::min(lo, float3(cnu->bp[i].vec));
      hi = math::max(hi, float3(cnu->bp[i].vec));
    }
  }
  const float h = std::max(math::distance(lo, hi) * 1.0e-3f, 2.0f * sheet_tol_of(cu));
  return body_contains(cu, carriers, float3(inside) + out * h) ? -1.0f : 1.0f;
}

/** Build a full periodic cylinder patch that can contain a pulled face's moved trim boundary. */
static Nurb *sheet_cylinder_full_patch(const Nurb *old,
                                       const float3 &origin,
                                       const float3 &axis,
                                       const float3 &seam_radial,
                                       const float radius,
                                       const float tol,
                                       const char **r_err)
{
  if (old == nullptr || old->bp == nullptr || old->pntsu < 2 || old->pntsv < 2) {
    *r_err = "The cylindrical face has no surface to rebuild";
    return nullptr;
  }
  float lo = 1.0e30f, hi = -1.0e30f;
  for (int i = 0; i < old->pntsu * old->pntsv; i++) {
    const float3 delta = float3(old->bp[i].vec) - origin;
    const float axial = math::dot(delta, axis);
    lo = std::min(lo, axial);
    hi = std::max(hi, axial);
  }
  if (hi - lo <= 4.0f * tol) {
    *r_err = "The cylindrical face has no axial span to rebuild";
    return nullptr;
  }

  /* The profile starts at the seam direction, chosen in the largest gap in this face's arc.
   * The sheet trims, rather than the surface patch bounds, define the visible region. */
  const float3 radial = math::normalize(seam_radial - axis * math::dot(seam_radial, axis));
  if (math::length_squared(radial) <= 1.0e-12f) {
    *r_err = "Could not choose a periodic seam for the cylindrical face";
    return nullptr;
  }
  const float pad = std::max((hi - lo) * 0.01f, 2.0f * tol);
  lo -= pad;
  hi += pad;

  Nurb *section = MEM_callocN<Nurb>("SheetCylinderPullSection");
  section->type = CU_NURBS;
  section->pntsu = 2;
  section->pntsv = 1;
  section->orderu = 2;
  section->orderv = 1;
  section->flagu = CU_NURB_ENDPOINT;
  section->bp = MEM_calloc_arrayN<BPoint>(2, "SheetCylinderPullSectionPoints");
  const float3 p0 = origin + axis * lo + radial * radius;
  const float3 p1 = origin + axis * hi + radial * radius;
  copy_v3_v3(section->bp[0].vec, p0);
  copy_v3_v3(section->bp[1].vec, p1);
  section->bp[0].vec[3] = section->bp[1].vec[3] = 1.0f;
  BKE_nurb_knot_calc_u(section);
  if (section->knotsu == nullptr) {
    BKE_nurb_free(section);
    *r_err = "Could not build the cylindrical face section";
    return nullptr;
  }

  const float center[3] = {origin.x, origin.y, origin.z};
  const float axis_v[3] = {axis.x, axis.y, axis.z};
  Nurb *patch = surface_construct::build_revolve(
      section, center, axis_v, 2.0f * float(M_PI), r_err);
  BKE_nurb_free(section);
  return patch;
}

/** Replace one spline while keeping its position in the Curve's indexed NURB list. */
static Nurb *sheet_replace_nurb(Curve *cu, Nurb *old, Nurb *replacement)
{
  if (cu == nullptr || old == nullptr || replacement == nullptr) {
    return nullptr;
  }
  replacement->mat_nr = old->mat_nr;
  replacement->hide = old->hide;
  replacement->flag |= old->flag;
  replacement->flag2 = old->flag2;
  replacement->resol_trim = old->resol_trim;
  replacement->prev = old->prev;
  replacement->next = old->next;
  if (old->prev != nullptr) {
    old->prev->next = replacement;
  }
  else {
    cu->nurb.first_ = replacement;
  }
  if (old->next != nullptr) {
    old->next->prev = replacement;
  }
  else {
    cu->nurb.last_ = replacement;
  }
  old->prev = nullptr;
  old->next = nullptr;
  BKE_nurb_free(old);
  return replacement;
}

/**
 * Pull a cylindrical face. End caps and planar side walls stay fixed; their shared curves are
 * recomputed against the new radius.
 */
static bool sheet_pull_cylinder(Object *ob,
                                CurveSheetFace *face,
                                const float distance,
                                const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  CurveSheetCarrier *carrier = face_carrier(cu, face);
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_CYLINDER) {
    *r_err = "Pull works on planar faces and cylinders so far";
    return false;
  }
  const float r0 = float(carrier->radius);
  if (r0 <= tol) {
    *r_err = "The cylinder has no radius to change";
    return false;
  }
  const float3 axis = math::normalize(d3f(carrier->axis));
  const float3 origin = d3f(carrier->origin);
  const float sign = sheet_cylinder_outward_sign(cu, face, carrier);
  if (sign == 0.0f) {
    *r_err = "The face sits on the axis of the cylinder";
    return false;
  }
  const float r1 = r0 + sign * distance;
  if (r1 <= 4.0f * tol) {
    *r_err = "The radius would close the cylinder";
    return false;
  }
  const float scale = r1 / r0;

  /* A plane normal parallel to the cylinder axis is an end cap. A plane normal across the axis
   * is a side wall whose intersection has to be recomputed. Oblique planes and curved neighbors
   * have no safe route here yet, so reject them before changing any geometry. */
  Vector<SheetCylinderSideBoundary> side_boundaries;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    if (partner == nullptr || partner->face_id == face->face_id) {
      continue;
    }
    const CurveSheetFace *neighbor = face_by_id(cu, partner->face_id);
    const CurveSheetCarrier *neighbor_carrier = (neighbor != nullptr) ?
                                                    face_carrier(cu, neighbor) :
                                                    nullptr;
    if (neighbor_carrier == nullptr || neighbor_carrier->kind != CU_SHEET_CARRIER_PLANE) {
      *r_err = "A cylindrical pull needs planar neighboring faces";
      return false;
    }
    const float alignment = fabsf(math::dot(math::normalize(d3f(neighbor_carrier->normal)), axis));
    if (alignment > 1.0f - 1.0e-4f) {
      /* End caps stay fixed; only their trim boundary follows the changed radius. */
    }
    else if (alignment < 1.0e-4f) {
      const float3 normal = math::normalize(d3f(neighbor_carrier->normal));
      const float offset = fabsf(math::dot(normal, origin - d3f(neighbor_carrier->origin)));
      if (offset >= r1 - tol) {
        *r_err = "The cylinder would stop intersecting a neighboring wall";
        return false;
      }
      side_boundaries.append({edge.edge_id, partner->face_id});
    }
    else {
      *r_err = "A cylindrical pull cannot yet meet an oblique neighboring plane";
      return false;
    }
  }

  /* The face's own bounded patch may not contain its new intersection with a side wall. Build
   * the same analytic cylinder over a slightly larger axial interval and the full periodic
   * angular domain. The trim curves below keep the visible face and its neighbors unchanged. */
  int users = 0;
  for (const CurveSheetFace &it : cu->sheet_faces) {
    users += it.nu_index == face->nu_index;
  }
  Nurb *nu = (users > 1) ? detach_face(ob, face) : nurb_at(cu, face->nu_index);
  if (nu == nullptr) {
    *r_err = "Could not move the face";
    return false;
  }
  const float3 seam_radial = sheet_pull_cylinder_seam_radial(cu, face, nu, origin, axis);
  Nurb *full_patch = sheet_cylinder_full_patch(nu, origin, axis, seam_radial, r1, tol, r_err);
  if (full_patch == nullptr) {
    return false;
  }
  nu = sheet_replace_nurb(cu, nu, full_patch);
  if (nu == nullptr) {
    BKE_nurb_free(full_patch);
    *r_err = "Could not rebuild the cylindrical face";
    return false;
  }
  carrier = face_carrier(cu, face);
  if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_CYLINDER) {
    *r_err = "Could not update the moved cylinder carrier";
    return false;
  }
  carrier->radius = double(r1);

  /* Keep cap geometry fixed. Grow its planar parameter patch to include the changed circle
   * trim, rather than scaling a support shared by unrelated faces. */
  Vector<CurveSheetEdge *> own;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face->face_id) {
      own.append(&edge);
    }
  }

  /* Move the cylinder/side-wall generators first. Their new endpoints are the exact angular
   * limits for the circular arcs on the end caps. */
  Map<int, float3> side_vertices;
  Vector<int> moved_generators;
  for (CurveSheetEdge *edge : own) {
    CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    const int slot = (curve != nullptr) ? curve_slot_of(curve, edge->edge_id) : -1;
    if (curve == nullptr || slot < 0 || curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE ||
        moved_generators.contains(curve->curve_id))
    {
      continue;
    }
    moved_generators.append(curve->curve_id);
    CurveSheetEdge *own_edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
    const SheetCylinderSideBoundary *side_boundary = nullptr;
    for (const SheetCylinderSideBoundary &candidate : side_boundaries) {
      if (own_edge != nullptr && candidate.edge_id == own_edge->edge_id) {
        side_boundary = &candidate;
        break;
      }
    }

    for (int i = 0; i < curve->co_num; i++) {
      float *point = &curve->co[size_t(i) * 3];
      const float3 delta = float3(point) - origin;
      const float3 along = axis * math::dot(delta, axis);
      const float3 radial = delta - along;
      copy_v3_v3(point, origin + along + radial * scale);
    }
    if (side_boundary != nullptr) {
      const CurveSheetFace *neighbor = face_by_id(cu, side_boundary->neighbor_face_id);
      const CurveSheetCarrier *neighbor_carrier = (neighbor != nullptr) ?
                                                      face_carrier(cu, neighbor) :
                                                      nullptr;
      if (!sheet_pull_cylinder_intersection(
              curve, neighbor_carrier, origin, axis, r1, std::max(tol, stol), r_err))
      {
        return false;
      }

      Vector<float3> neighbor_points;
      Set<int> neighbor_curves;
      for (const CurveSheetEdge &neighbor_edge : cu->sheet_edges) {
        if (neighbor == nullptr || neighbor_edge.nu_index != neighbor->nu_index ||
            !neighbor_curves.add(neighbor_edge.curve_id))
        {
          continue;
        }
        const CurveSheetCurve *neighbor_curve = curve_by_id(cu, neighbor_edge.curve_id);
        if (neighbor_curve == nullptr || neighbor_curve->co == nullptr) {
          continue;
        }
        for (int i = 0; i < neighbor_curve->co_num; i++) {
          neighbor_points.append(curve_co(neighbor_curve, i));
        }
      }
      k_cover_plane_patch(cu, neighbor, neighbor_points);
    }

    if (own_edge != nullptr && curve->co_num >= 2) {
      const float3 first = curve_co(curve, own_edge->reversed ? curve->co_num - 1 : 0);
      const float3 last = curve_co(curve, own_edge->reversed ? 0 : curve->co_num - 1);
      side_vertices.add_overwrite(own_edge->vert_a_id, first);
      side_vertices.add_overwrite(own_edge->vert_b_id, last);
    }
  }

  /* A moved cylinder/side-wall vertex is also on the end cap's straight boundary. Extend those
   * line trims to the new point so the cap and its neighboring planar wall still share an edge. */
  Vector<int> changed_neighbor_curves;
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    if (moved_generators.contains(curve.curve_id) ||
        curve.curve_kind == CU_SHEET_CURVE_KIND_CIRCLE || curve.co == nullptr || curve.co_num < 2)
    {
      continue;
    }
    const float3 *mapped_start = side_vertices.lookup_ptr(curve.vert_a_id);
    const float3 *mapped_end = side_vertices.lookup_ptr(curve.vert_b_id);
    if (mapped_start == nullptr && mapped_end == nullptr) {
      continue;
    }
    if (curve.curve_kind != CU_SHEET_CURVE_KIND_LINE) {
      *r_err = "The cylinder pull cannot extend a curved neighboring trim";
      return false;
    }
    float3 first = curve_co(&curve, 0);
    float3 last = curve_co(&curve, curve.co_num - 1);
    if (mapped_start != nullptr) {
      first = *mapped_start;
    }
    if (mapped_end != nullptr) {
      last = *mapped_end;
    }
    for (int i = 0; i < curve.co_num; i++) {
      const float t = float(i) / float(curve.co_num - 1);
      copy_v3_v3(&curve.co[size_t(i) * 3], math::interpolate(first, last, t));
    }
    curve_set_line(&curve, first, last - first, tol, curve.curve_flag);
    changed_neighbor_curves.append(curve.curve_id);
  }

  Vector<int> done_curves;
  for (CurveSheetEdge *edge : own) {
    CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    const int own_slot = (curve != nullptr) ? curve_slot_of(curve, edge->edge_id) : -1;
    if (curve == nullptr || own_slot < 0 || done_curves.contains(curve->curve_id)) {
      continue;
    }
    done_curves.append(curve->curve_id);
    CurveSheetEdge *own_edge = edge_by_id(cu, curve_slot_coedge(curve, own_slot));
    const SheetCylinderSideBoundary *side_boundary = nullptr;
    for (const SheetCylinderSideBoundary &candidate : side_boundaries) {
      if (own_edge != nullptr && candidate.edge_id == own_edge->edge_id) {
        side_boundary = &candidate;
        break;
      }
    }

    if (curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE) {
      if (!sheet_pull_cylinder_circle(curve, origin, axis, r1, side_vertices, scale, r_err)) {
        return false;
      }
      curve_set_circle(curve, d3f(curve->curve_origin), axis, r1, tol, curve->curve_flag);
    }

    if (side_boundary == nullptr && own_edge != nullptr) {
      CurveSheetEdge *partner = edge_by_id(cu, own_edge->partner_edge_id);
      const CurveSheetFace *neighbor = (partner != nullptr) ? face_by_id(cu, partner->face_id) :
                                                              nullptr;
      if (neighbor != nullptr) {
        /* The cap plane itself does not move. Grow just its support patch so the changed circle
         * remains representable while every other face on that plane stays in place. */
        Vector<float3> neighbor_points;
        Set<int> neighbor_curves;
        for (const CurveSheetEdge &neighbor_edge : cu->sheet_edges) {
          if (neighbor_edge.nu_index != neighbor->nu_index ||
              !neighbor_curves.add(neighbor_edge.curve_id))
          {
            continue;
          }
          const CurveSheetCurve *neighbor_curve = curve_by_id(cu, neighbor_edge.curve_id);
          if (neighbor_curve == nullptr || neighbor_curve->co == nullptr) {
            continue;
          }
          for (int i = 0; i < neighbor_curve->co_num; i++) {
            neighbor_points.append(curve_co(neighbor_curve, i));
          }
        }
        k_cover_plane_patch(cu, neighbor, neighbor_points);
      }
    }

    /* Reproject both sides of the shared edge onto their resized carriers. A generated full
     * cylinder has a different V domain from the old partial patch, so its first sample needs a
     * global projection; subsequent samples use the preceding UV to follow the same branch. */
    Vector<float2> own_uv(curve->co_num);
    float2 own_seed(0.0f);
    bool have_own_seed = false;
    for (int i = 0; i < curve->co_num; i++) {
      const float residual = project_point(
          nu, &curve->co[size_t(i) * 3], have_own_seed ? &own_seed : nullptr, stol, own_uv[i]);
      if (residual > std::max(tol, stol)) {
        *r_err = "The moved cylinder no longer meets its neighboring faces";
        return false;
      }
      own_seed = own_uv[i];
      have_own_seed = true;
    }
    curve_set_slot(curve, own_slot, own_edge, own_uv, own_edge->reversed != 0);
    curve_measure(cu, curve);
    for (int slot = 0; slot < 2; slot++) {
      CurveSheetEdge *partner = edge_by_id(cu, curve_slot_coedge(curve, slot));
      if (slot == own_slot || partner == nullptr || partner->face_id == face->face_id ||
          partner->curve_id != curve->curve_id)
      {
        continue;
      }
      Nurb *pnu = nurb_at(cu, partner->nu_index);
      if (pnu == nullptr) {
        continue;
      }
      Vector<float2> uv(curve->co_num);
      bool have_seed = false;
      float2 seed(0.0f);
      for (int i = 0; i < curve->co_num; i++) {
        const float residual = project_point(
            pnu, &curve->co[size_t(i) * 3], have_seed ? &seed : nullptr, stol, uv[i]);
        if (residual > std::max(tol, stol)) {
          *r_err = (side_boundary != nullptr) ?
                       "The cylinder and neighboring wall no longer meet on the patch" :
                       "The cylinder and end cap no longer meet on the patch";
          return false;
        }
        seed = uv[i];
        have_seed = true;
      }
      curve_set_slot(curve, slot, partner, uv, partner->reversed != 0);
      partner->side = -1;
      partner->t0 = 0.0f;
      partner->t1 = 1.0f;
      partner->surf_curve_id = 0;
    }
  }

  /* The end-cap patches may have grown while the circular trims were rebuilt. Reproject the
   * adjacent straight trims onto both supports after that final patch extent is known. */
  for (const int curve_id : changed_neighbor_curves) {
    CurveSheetCurve *curve = curve_by_id(cu, curve_id);
    if (curve == nullptr) {
      continue;
    }
    for (int slot = 0; slot < 2; slot++) {
      CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
      Nurb *patch = (edge != nullptr) ? nurb_at(cu, edge->nu_index) : nullptr;
      if (edge == nullptr || patch == nullptr) {
        continue;
      }
      Vector<float2> uv(curve->co_num);
      float2 seed(0.0f);
      bool have_seed = false;
      for (int i = 0; i < curve->co_num; i++) {
        const float residual = project_point(
            patch, &curve->co[size_t(i) * 3], have_seed ? &seed : nullptr, stol, uv[i]);
        if (residual > std::max(tol, stol)) {
          *r_err = "The moved cylinder endpoint no longer meets its neighboring faces";
          return false;
        }
        seed = uv[i];
        have_seed = true;
      }
      curve_set_slot(curve, slot, edge, uv, edge->reversed != 0);
      edge->side = -1;
      edge->t0 = 0.0f;
      edge->t1 = 1.0f;
      edge->surf_curve_id = 0;
    }
    curve_measure(cu, curve);
  }
  sheet_curves_sync(cu);
  sheet_refresh_geometry(cu);
  return true;
}

/**
 * Apply a face pull to the current sheet.  This is deliberately separate from the
 * operator entry point: the modal tool restores its original snapshot before every
 * preview, so this function must never depend on a previous preview having run.
 */
/** A pull: the move is the face's own normal, so the direction is the one it already has. */
static bool sheet_pull_solid(Object *ob,
                             CurveSheetFace *face,
                             const float distance,
                             const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float flat = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  float3 n;
  if (!face_plane(cu, face, flat, n)) {
    return sheet_pull_solid_dir(ob, face, float3(0.0f, 0.0f, 1.0f), distance, r_err);
  }
  return sheet_pull_solid_dir(ob, face, n, distance, r_err);
}

bool sheet_pull_apply(Object *ob, const int face_id, const float distance, const char **r_err)
{
  if (ob == nullptr || ob->data == nullptr) {
    *r_err = "Pull face needs a sheet";
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr) {
    *r_err = "The sheet has no face";
    return false;
  }
  if (fabsf(distance) <= 1.0e-8f) {
    return true;
  }
  if (cu->sheet_kind == CU_SHEET_KIND_SOLID) {
    return sheet_pull_solid(ob, face, distance, r_err);
  }
  Nurb *nu = nurb_at(cu, face->nu_index);
  if (nu == nullptr) {
    *r_err = "The face has no surface";
    return false;
  }
  if (!face_is_whole(cu, face)) {
    nu = detach_face(ob, face);
  }
  offset_nurb(nu, distance);
  reproject_face_edges(ob, face->face_id);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  return true;
}

/**
 * Move a face within its own plane by `distance` along `dir` (which must lie in the plane).
 * The faces around it follow the way they follow a pull: their trim slides along, and a corner
 * edge grows or shrinks along the move. A face whose neighbors cannot take it -- every face of
 * a box, where the two neighbors across the move would have to shear -- is refused with the
 * reason, not moved into an open solid.
 */
bool sheet_move_apply(
    Object *ob, const int face_id, const float3 &dir, const float distance, const char **r_err)
{
  if (ob == nullptr || ob->data == nullptr) {
    *r_err = "Move face needs a sheet";
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr) {
    *r_err = "The sheet has no face";
    return false;
  }
  if (fabsf(distance) <= 1.0e-8f) {
    return true;
  }
  const float flat = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  float3 n;
  if (!face_plane(cu, face, flat, n)) {
    *r_err = "A face moves within its plane, which needs a planar face";
    return false;
  }
  if (fabsf(math::dot(math::normalize(dir), n)) > 1.0e-3f) {
    *r_err = "The move has to stay in the plane of the face";
    return false;
  }
  if (cu->sheet_kind == CU_SHEET_KIND_SOLID) {
    return sheet_pull_solid_dir(ob, face, dir, distance, r_err);
  }
  /* An open sheet: a face beside others would tear away from them -- the neighbors keep their
   * boundary and the sheet opens along every shared edge. Only a face with no neighbor moves
   * on its own; anything else is refused with the reason. */
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face->face_id && edge.partner_edge_id != 0) {
      *r_err = "A face on an open sheet moves only when nothing is beside it";
      return false;
    }
  }
  int users = 0;
  for (const CurveSheetFace &it : cu->sheet_faces) {
    users += it.nu_index == face->nu_index;
  }
  Nurb *nu = (users > 1) ? detach_face(ob, face) : nurb_at(cu, face->nu_index);
  if (nu == nullptr) {
    *r_err = "Could not move the face";
    return false;
  }
  const float3 d = math::normalize(dir) * distance;
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    add_v3_v3(nu->bp[i].vec, d);
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  carrier_translate(face_carrier(cu, face), d);
  reproject_face_edges(ob, face->face_id);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  return true;
}

void ed_sheet_drop_nurb(Object *ob, int nu_index)
{
  if (ob == nullptr || ob->data == nullptr || nu_index < 0) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<int> drop;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == nu_index) {
      drop.append(face.face_id);
    }
  }
  for (const int face_id : drop) {
    sheet_kef_face(cu, face_id);
  }
  /* The carrier itself has to leave the curve, otherwise the viewport keeps
   * drawing a face the shell already deleted. */
  if (Nurb *nu = nurb_at(cu, nu_index)) {
    BLI_remlink(&cu->nurb, nu);
    BKE_nurb_free(nu);
  }
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index > nu_index) {
      face.nu_index--;
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.nu_index > nu_index) {
      edge.nu_index--;
    }
  }
  for (CurveSheetCarrier &carrier :
       listbase_typed<CurveSheetCarrier>(cu->sheet_carriers).items_mutable())
  {
    if (carrier.nu_index == nu_index) {
      sheet_unlink(cu, &cu->sheet_carriers, &carrier);
      MEM_freeN(&carrier);
    }
    else if (carrier.nu_index > nu_index) {
      carrier.nu_index--;
    }
  }
  /* Imprint and trim curves name their host by list index too. A deleted slot must not keep
   * pointing at the surface that slid into it, and later slots move down with the list. */
  for (CurveOnSurf &cos_ref : listbase_typed<CurveOnSurf>(cu->curves_on_surf).items_mutable()) {
    CurveOnSurf *cos = &cos_ref;
    if (cos->host != nullptr && cos->host != ob) {
      continue;
    }
    if (cos->host_nu_index == nu_index) {
      BLI_remlink(&cu->curves_on_surf, cos);
      BKE_curve_on_surf_free(cos);
    }
    else if (cos->host_nu_index > nu_index) {
      cos->host_nu_index--;
    }
  }
  for (CurveSharedEdge &edge_ref :
       listbase_typed<CurveSharedEdge>(cu->shared_edges).items_mutable())
  {
    CurveSharedEdge *shared = &edge_ref;
    auto shift_index = [&](Object *owner, int &index) {
      if (owner != nullptr && owner != ob) {
        return;
      }
      if (index == nu_index) {
        index = -1;
      }
      else if (index > nu_index) {
        index--;
      }
    };
    shift_index(shared->ob_a, shared->nu_index_a);
    shift_index(shared->ob_b, shared->nu_index_b);
  }
}

/**
 * Bring an extruded cap back onto the plane it left. The walls have no height left, so they
 * go, and the cap moves onto the opening and is sewn to it. The cap stays a face of the
 * sheet, flush with the face it was cut from, instead of being deleted as a through-hole.
 */
static bool sheet_pull_flatten(
    Object *ob, CurveSheetFace *face, const float3 &move, const float distance, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const int cap_id = face->face_id;
  Vector<int> cap_edges;
  Vector<int> wall_faces;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != cap_id) {
      continue;
    }
    cap_edges.append(edge.edge_id);
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    if (partner != nullptr && partner->face_id != cap_id && !wall_faces.contains(partner->face_id))
    {
      wall_faces.append(partner->face_id);
    }
  }
  if (wall_faces.is_empty()) {
    *r_err = "The face has no wall to bring back to the plane";
    return false;
  }
  Vector<int> cap_verts;
  for (const int edge_id : cap_edges) {
    const CurveSheetEdge *edge = edge_by_id(cu, edge_id);
    if (edge == nullptr) {
      continue;
    }
    for (const int vert : {edge->vert_a_id, edge->vert_b_id}) {
      if (vert != 0 && !cap_verts.contains(vert)) {
        cap_verts.append(vert);
      }
    }
  }
  /* A boss or pocket sits in a hole of the face it was cut from. A box face does not: pulling
   * that through still refuses, so the sides of the box are not deleted. */
  bool on_hole = false;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (!wall_faces.contains(edge.face_id)) {
      continue;
    }
    const bool on_a = cap_verts.contains(edge.vert_a_id);
    const bool on_b = cap_verts.contains(edge.vert_b_id);
    if (on_a || on_b) {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    if (partner == nullptr) {
      continue;
    }
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      if (loop.loop_id == partner->loop_id && loop.kind == CU_SHEET_LOOP_HOLE) {
        on_hole = true;
      }
    }
  }
  if (!on_hole) {
    *r_err = "The face would be pushed through an edge at its corner";
    return false;
  }
  const float tol = std::max(sheet_tol_of(cu), 1.0e-6f);
  float height = 0.0f;
  bool found = false;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (cap_edges.contains(edge.edge_id) || !wall_faces.contains(edge.face_id)) {
      continue;
    }
    const bool on_a = cap_verts.contains(edge.vert_a_id);
    const bool on_b = cap_verts.contains(edge.vert_b_id);
    if (on_a == on_b) {
      continue;
    }
    const CurveSheetVertex *top = vert_by_id(cu, on_a ? edge.vert_a_id : edge.vert_b_id);
    const CurveSheetVertex *bottom = vert_by_id(cu, on_a ? edge.vert_b_id : edge.vert_a_id);
    if (top == nullptr || bottom == nullptr) {
      *r_err = "The wall has an invalid corner";
      return false;
    }
    const float3 leg = float3(top->co) - float3(bottom->co);
    const float along = math::dot(leg, move);
    if (math::length(leg - move * along) > tol || (found && fabsf(along - height) > tol)) {
      *r_err = "The walls do not end on one plane along the pull";
      return false;
    }
    height = along;
    found = true;
  }
  if (!found || fabsf(height) <= tol) {
    *r_err = "The face has no wall to bring back to the plane";
    return false;
  }
  const float3 d = move * -height;
  /* Crossing the starting plane continues by the remaining distance as a new region pull;
   * it must not silently clamp a typed overshoot to the flush position. */
  const float remaining = distance + height;

  int users = 0;
  for (const CurveSheetFace &it : cu->sheet_faces) {
    users += it.nu_index == face->nu_index;
  }
  Nurb *nu = (users > 1) ? detach_face(ob, face) : nurb_at(cu, face->nu_index);
  if (nu == nullptr) {
    *r_err = "Could not move the face";
    return false;
  }
  cu = id_cast<Curve *>(ob->data);
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    add_v3_v3(nu->bp[i].vec, d);
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  carrier_translate(face_carrier(cu, face), d);

  Vector<int> curves;
  for (const int edge_id : cap_edges) {
    const CurveSheetEdge *edge = edge_by_id(cu, edge_id);
    if (edge == nullptr || edge->curve_id == 0 || curves.contains(edge->curve_id)) {
      continue;
    }
    curves.append(edge->curve_id);
    if (CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id)) {
      for (int i = 0; i < curve->co_num; i++) {
        add_v3_v3(&curve->co[size_t(i) * 3], d);
      }
      curve_kind_translate(curve, d);
      curve_measure(cu, curve);
    }
  }
  for (const int vert : cap_verts) {
    if (CurveSheetVertex *vertex = vert_by_id(cu, vert)) {
      vert_move(cu, vert, float3(vertex->co) + d);
    }
  }

  Vector<int> wall_nus;
  for (const int wall_id : wall_faces) {
    if (const CurveSheetFace *wall = face_by_id(cu, wall_id)) {
      if (!wall_nus.contains(wall->nu_index)) {
        wall_nus.append(wall->nu_index);
      }
    }
  }
  for (const int wall_id : wall_faces) {
    sheet_kef_face(cu, wall_id);
  }
  std::sort(wall_nus.begin(), wall_nus.end(), [](const int a, const int b) { return a > b; });
  for (const int nu_index : wall_nus) {
    bool used = false;
    for (const CurveSheetFace &it : cu->sheet_faces) {
      used |= it.nu_index == nu_index;
    }
    if (!used) {
      ed_sheet_drop_nurb(ob, nu_index);
    }
  }
  cu = id_cast<Curve *>(ob->data);
  sheet_curves_sync(cu);
  sheet_refresh_geometry(cu);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  if (cu->sheet_kind != CU_SHEET_KIND_SOLID) {
    *r_err = "The flattened cap did not sew into a closed solid";
    return false;
  }
  if (fabsf(remaining) > tol) {
    CurveSheetFace *cap = face_by_id(cu, cap_id);
    if (cap == nullptr) {
      *r_err = "The flattened cap is missing";
      return false;
    }
    return sheet_pull_region(ob, cap, remaining, r_err);
  }
  return true;
}

/**
 * Move a planar face of a solid along its outward normal by `distance` (negative pushes it
 * in). The faces around it must run along the move: planes across the face, or cylinders
 * along its normal. They keep their surfaces; only their edges with the face move, and the
 * edges where two of them meet at a corner of the face grow or shrink along the normal.
 *
 * Where the edge with the face is a whole parameter side of a carrier that is linear along
 * the move, that row of the carrier goes with the face: the side stays a side and a whole
 * face stays whole. Other faces around take the moved edge by projection, and a linear
 * carrier that is too short is run further.
 *
 * Returns false with a reason, before anything changes, when that does not hold. A carrier
 * run further by then leaves the same sheet.
 */
static bool sheet_pull_solid_dir_body(
    Object *ob, CurveSheetFace *face, float3 dir, const float distance, const char **r_err);

/**
 * L5.3 of memo/local_edit_core_plan.md: the planes around the face on the 2x2 patches the pull
 * was written for, and afterwards every patch on its carrier and every curve on its patch
 * (sheet_patch_settle.inc).
 */
static bool sheet_pull_solid_dir(
    Object *ob, CurveSheetFace *face, float3 dir, const float distance, const char **r_err)
{
  const int face_id = face->face_id;
  const SheetLocalResult result = sheet_local_commit(
      ob, [&](Curve *before, SheetLocalCheck &check) {
        check.name = "pull";
        check.solid = true;
        check.why = "The pull did not leave one closed solid";
        check.validate_stage = "pull.commit";
        check.validate_why = "The pull did not pass sheet validation";
        /* A2: the face moved by the distance, the faces it did not ask to change stayed put. */
        check.intent = [&, dir](Curve *was, const char **why) {
          const CurveSheetFace *original_face = face_by_id(was, face_id);
          const CurveSheetCarrier *original_carrier = (original_face != nullptr) ?
                                                          face_carrier(was, original_face) :
                                                          nullptr;
          if (original_carrier != nullptr && original_carrier->kind == CU_SHEET_CARRIER_CYLINDER) {
            const float sign = sheet_cylinder_outward_sign(was, original_face, original_carrier);
            const double expected_radius = original_carrier->radius + sign * distance;
            Curve *now = id_cast<Curve *>(ob->data);
            const CurveSheetFace *moved_face = face_by_id(now, face_id);
            const CurveSheetCarrier *moved_carrier = (moved_face != nullptr) ?
                                                         face_carrier(now, moved_face) :
                                                         nullptr;
            const float tol = std::max(sheet_tol_of(now), sheet_sample_tol(now));
            if (sign == 0.0f || moved_carrier == nullptr ||
                moved_carrier->kind != CU_SHEET_CARRIER_CYLINDER ||
                fabs(double(moved_carrier->radius) - expected_radius) > tol)
            {
              *why = "The cylindrical face did not reach the requested radius";
              return false;
            }

            /* Every neighboring plane stays on the plane it had before. End caps may grow in that
             * plane; side walls must not be dragged away with the radial scaling. */
            for (const CurveSheetFace &old_face : was->sheet_faces) {
              if (old_face.face_id == face_id) {
                continue;
              }
              const CurveSheetCarrier *old = face_carrier(was, &old_face);
              const CurveSheetFace *current_face = face_by_id(now, old_face.face_id);
              const CurveSheetCarrier *current = (current_face != nullptr) ?
                                                     face_carrier(now, current_face) :
                                                     nullptr;
              if (old == nullptr || old->kind != CU_SHEET_CARRIER_PLANE) {
                continue;
              }
              const Nurb *current_nu = (current_face != nullptr) ?
                                           nurb_at(now, current_face->nu_index) :
                                           nullptr;
              if (current == nullptr || current->kind != CU_SHEET_CARRIER_PLANE ||
                  !is_face_nurb(current_nu))
              {
                *why = "A neighboring plane was lost during the cylindrical pull";
                return false;
              }
              for (int i = 0; i < current_nu->pntsu * current_nu->pntsv; i++) {
                if (carrier_distance(old, float3(current_nu->bp[i].vec)) > tol) {
                  *why = "A neighboring plane moved during the cylindrical pull";
                  return false;
                }
              }
            }
            return true;
          }

          SheetFaceIntent intent;
          intent.faces = Span<int>(&face_id, 1);
          intent.kind = SheetFaceIntent::Kind::Moved;
          intent.dir = dir;
          intent.distance = distance;
          intent.name = "pull";
          return sheet_face_edit_intent(was, id_cast<Curve *>(ob->data), intent, why);
        };
        const CurveSheetFace *original_face = face_by_id(before, face_id);
        const CurveSheetCarrier *original_carrier = (original_face != nullptr) ?
                                                        face_carrier(before, original_face) :
                                                        nullptr;
        const bool cylindrical = original_carrier != nullptr &&
                                 original_carrier->kind == CU_SHEET_CARRIER_CYLINDER;
        /* The cylinder path rebuilds its analytic carrier and only grows the planar patches it
         * actually intersects. Turning every adjacent plane into a quad first can move unrelated
         * trims outside their old patches before the cylindrical boundary is recomputed. */
        if (!cylindrical) {
          sheet_patches_as_quads(id_cast<Curve *>(ob->data), {face_id});
        }
        CurveSheetFace *moved = face_by_id(id_cast<Curve *>(ob->data), face_id);
        if (!sheet_pull_solid_dir_body(ob, moved, dir, distance, r_err)) {
          return SheetLocalResult::failed(*r_err);
        }
        sheet_patches_settle(ob, before);
        if (cylindrical) {
          /* The cylinder route first sews the new analytic intersections. Settling then grows the
           * adjacent planar patches and reprojects their other curves; sew those finalized coedges
           * again so unrelated edges on the same plane do not remain open. */
          Curve *settled = id_cast<Curve *>(ob->data);
          sheet_sew(ob);
          sheet_assign_kind(settled);
          sheet_sync_trims(ob, settled);
        }
        return SheetLocalResult::done();
      });
  if (!result.ok()) {
    *r_err = result.why;
  }
  return result.ok();
}

static bool sheet_pull_solid_dir_body(
    Object *ob, CurveSheetFace *face, float3 dir, const float distance, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const float flat = std::max(tol, stol);
  if (math::length_squared(dir) < 1.0e-16f) {
    *r_err = "The move has no direction";
    return false;
  }
  dir = math::normalize(dir);
  /* A region cut out of a planar face: the faces around it lie in its own plane, so the checks
   * below reject it. It rises off that plane and its boundary sweeps a wall instead. */
  if (face_neighbors_coplanar(cu, face, flat)) {
    float3 normal;
    face_plane(cu, face, flat, normal);
    if (fabsf(math::dot(dir, normal)) < 0.9999f) {
      *r_err = "Moving an imprinted region within its plane is not supported";
      return false;
    }
    return sheet_pull_region(ob, face, distance, r_err);
  }
  float3 n;
  if (!face_plane(cu, face, flat, n)) {
    /* Not a plane: a face on a cylinder changes the radius, the way pushing a side of a
     * cylinder in or out does. Other curved carriers are not pulled yet. */
    const CurveSheetCarrier *c = face_carrier(cu, face);
    if (c != nullptr && c->kind == CU_SHEET_CARRIER_CYLINDER) {
      return sheet_pull_cylinder(ob, face, distance, r_err);
    }
    *r_err = "Pull works on planar faces and cylinders so far";
    return false;
  }
  /* Move Face supplies an in-plane direction. A normal pull uses the outward direction;
   * in either case the surrounding faces must be able to follow that displacement. */
  const bool along_normal = math::dot(dir, n) > 0.9999f || math::dot(dir, n) < -0.9999f;
  float3 move = dir;
  if (along_normal) {
    Vector<int> carriers;
    float3 lo(1.0e30f), hi(-1.0e30f);
    for (const CurveSheetFace &it : cu->sheet_faces) {
      if (carriers.contains(it.nu_index)) {
        continue;
      }
      carriers.append(it.nu_index);
      const Nurb *cnu = nurb_at(cu, it.nu_index);
      for (int i = 0; i < cnu->pntsu * cnu->pntsv; i++) {
        lo = math::min(lo, float3(cnu->bp[i].vec));
        hi = math::max(hi, float3(cnu->bp[i].vec));
      }
    }
    /* Outward: just off the face along the normal is outside the body. A move within the
     * plane needs no such test; it goes the way it is dragged. */
    float inside[3];
    face_inside_point(cu, face->face_id, inside);
    const float h = std::max(math::distance(lo, hi) * 1.0e-3f, 2.0f * tol);
    if (body_contains(cu, carriers, float3(inside) + move * h)) {
      move = -move;
    }
  }
  const float3 d = move * distance;

  /* The coedges of the face, the coedges across them, and the legs: the other edges at the
   * corners of the face, which have to run along the normal. */
  Vector<CurveSheetEdge *> own, across, legs;
  Vector<int> verts;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != face->face_id) {
      continue;
    }
    CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    if (partner == nullptr || partner->face_id == face->face_id ||
        curve_by_id(cu, edge.curve_id) == nullptr)
    {
      *r_err = "The face is not closed off by its neighbors";
      return false;
    }
    own.append(&edge);
    across.append(partner);
    for (const int v : {edge.vert_a_id, edge.vert_b_id}) {
      if (v != 0 && !verts.contains(v)) {
        verts.append(v);
      }
    }
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (own.contains(&edge) || across.contains(&edge)) {
      continue;
    }
    if (verts.contains(edge.vert_a_id) || verts.contains(edge.vert_b_id)) {
      legs.append(&edge);
    }
  }
  auto runs_along = [&](const int face_id) {
    const CurveSheetFace *f = face_by_id(cu, face_id);
    return f != nullptr && face_runs_along(cu, f, move, flat);
  };
  for (const CurveSheetEdge *edge : across) {
    if (!runs_along(edge->face_id)) {
      *r_err = "Pull works when the faces around the face run along the pull so far";
      return false;
    }
  }

  /* A later push of an existing pocket can reach the opposite face too. Return its cap to
   * the original opening first, then apply the full depth through the region path. The
   * flatten check rejects whole-box faces and walls that do not share one opening plane. */
  if (along_normal && distance < 0.0f) {
    float depth = 0.0f;
    if (sheet_face_across(cu, face, move, flat, depth) != 0 && distance <= -depth + tol) {
      return sheet_pull_flatten(ob, face, move, distance, r_err);
    }
  }

  /* Carriers whose boundary row goes with the face. */
  struct RowMove {
    int nu_index;
    int axis;
    int row;
    /* Fixed points keep their place: `x' = x * scale + shift` along the axis. */
    float scale;
    float shift;
  };
  Vector<RowMove> rows;
  Vector<const CurveSheetEdge *> on_row;
  auto row_move_of = [&](const int nu_index) -> const RowMove * {
    for (const RowMove &rm : rows) {
      if (rm.nu_index == nu_index) {
        return &rm;
      }
    }
    return nullptr;
  };
  for (const CurveSheetEdge *edge : across) {
    float t0 = 0.0f, t1 = 1.0f;
    edge_span(edge, &t0, &t1);
    Nurb *nn = nurb_at(cu, edge->nu_index);
    if (edge->side < 0 || std::min(t0, t1) > 1.0e-6f || std::max(t0, t1) < 1.0f - 1.0e-6f ||
        !is_face_nurb(nn) || row_move_of(edge->nu_index) != nullptr)
    {
      continue;
    }
    /* The side runs along one direction at a fixed end of the other. */
    const int axis = (edge->side == CU_SHEET_SIDE_V0 || edge->side == CU_SHEET_SIDE_V1) ? 1 : 0;
    const int row = (edge->side == CU_SHEET_SIDE_V0 || edge->side == CU_SHEET_SIDE_U0) ? 0 : 1;
    const bool linear = (axis == 0) ? (nn->pntsu == 2 && nn->orderu == 2 &&
                                       (nn->flagu & CU_NURB_CYCLIC) == 0) :
                                      (nn->pntsv == 2 && nn->orderv == 2 &&
                                       (nn->flagv & CU_NURB_CYCLIC) == 0);
    if (!linear) {
      continue;
    }
    const int pairs = (axis == 0) ? nn->pntsv : nn->pntsu;
    bool along = true;
    float length = 0.0f, shift = 0.0f;
    for (int k = 0; k < pairs && along; k++) {
      const BPoint &b0 = (axis == 0) ? nn->bp[k * 2] : nn->bp[k];
      const BPoint &b1 = (axis == 0) ? nn->bp[k * 2 + 1] : nn->bp[nn->pntsu + k];
      const float3 e = float3(b1.vec) - float3(b0.vec);
      const float l = math::length(e);
      along = b0.vec[3] == b1.vec[3] && l > 1.0e-9f &&
              math::length(math::cross(e / l, move)) < 1.0e-4f &&
              (k == 0 || fabsf(l - length) <= flat);
      length = l;
      shift = math::dot(d, e / l);
    }
    const float grown = (row == 0) ? length - shift : length + shift;
    if (!along || grown <= 4.0f * tol) {
      continue;
    }
    RowMove rm{edge->nu_index, axis, row, 0.0f, 0.0f};
    if (row == 0) {
      rm.scale = length / grown;
      rm.shift = -shift / grown;
    }
    else {
      rm.scale = length / grown;
      rm.shift = 0.0f;
    }
    rows.append(rm);
    on_row.append(edge);
  }

  /* New samples of each leg: a line from its far end to where its corner goes. */
  struct Leg {
    CurveSheetCurve *curve;
    Vector<float3> co;
    /** Both ends move: the leg moves along whole. */
    bool moved = false;
  };
  Vector<Leg> leg_curves;
  for (CurveSheetEdge *edge : legs) {
    CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
    if (curve == nullptr || edge->partner_edge_id == 0 || !runs_along(edge->face_id)) {
      *r_err = "The corners of the face are not simple enough to pull";
      return false;
    }
    bool seen = false;
    for (const Leg &leg : leg_curves) {
      seen |= leg.curve == curve;
    }
    if (seen) {
      continue;
    }
    const float3 c0 = curve_co(curve, 0);
    const float3 c1 = curve_co(curve, curve->co_num - 1);
    const bool move0 = verts.contains(curve->vert_a_id);
    const bool move1 = verts.contains(curve->vert_b_id);
    Leg leg{curve, {}};
    leg.moved = move0 && move1;
    if (move0 && move1) {
      for (int i = 0; i < curve->co_num; i++) {
        leg.co.append(curve_co(curve, i) + d);
      }
    }
    else {
      const float3 from = move0 ? c0 + d : c0;
      const float3 to = move1 ? c1 + d : c1;
      const float3 axis = math::normalize(c1 - c0);
      bool straight = fabsf(math::dot(axis, move)) >= 0.9999f;
      for (int i = 0; i < curve->co_num && straight; i++) {
        const float3 q = curve_co(curve, i) - c0;
        straight = math::length(q - axis * math::dot(q, axis)) <= flat;
      }
      if (!straight) {
        *r_err = "An edge at a corner of the face does not run along the pull";
        return false;
      }
      if (math::distance(from, to) <= 4.0f * tol || math::dot(to - from, c1 - c0) <= 0.0f) {
        if (!along_normal) {
          *r_err = "The move would collapse an edge at the corner of the face";
          return false;
        }
        return sheet_pull_flatten(ob, face, move, distance, r_err);
      }
      const int count = std::max(curve->co_num, 5);
      for (int i = 0; i < count; i++) {
        leg.co.append(math::interpolate(from, to, float(i) / float(count - 1)));
      }
    }
    leg_curves.append(std::move(leg));
  }

  /* The other faces around have to reach the new edges: run a linear carrier further once.
   * A carrier whose row moves reaches them by moving. */
  auto reaches = [&](const CurveSheetEdge *edge, const Span<float3> co) {
    const Nurb *cnu = nurb_at(cu, edge->nu_index);
    for (const float3 &p : co) {
      float2 uv;
      if (project_point(cnu, p, nullptr, stol, uv) > flat) {
        return false;
      }
    }
    return true;
  };
  auto moved_co = [&](const CurveSheetCurve *curve) {
    Vector<float3> co;
    for (int i = 0; i < curve->co_num; i++) {
      co.append(curve_co(curve, i) + d);
    }
    return co;
  };
  Vector<std::pair<const CurveSheetEdge *, Vector<float3>>> checks;
  for (const CurveSheetEdge *edge : across) {
    if (row_move_of(edge->nu_index) == nullptr) {
      checks.append({edge, moved_co(curve_by_id(cu, edge->curve_id))});
    }
  }
  for (const Leg &leg : leg_curves) {
    for (int slot = 0; slot < 2; slot++) {
      const CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(leg.curve, slot));
      if (edge != nullptr && row_move_of(edge->nu_index) == nullptr) {
        checks.append({edge, leg.co});
      }
    }
  }
  for (const auto &[edge, co] : checks) {
    if (!reaches(edge, co) &&
        !(extend_linear_carrier(cu, edge->nu_index, SHEET_EXTEND) && reaches(edge, co)))
    {
      *r_err = "A face around the face cannot reach where the face goes";
      return false;
    }
  }

  /* Rows first: every UV on the carrier keeps its point, except the side that moves along. */
  for (const RowMove &rm : rows) {
    Nurb *nn = nurb_at(cu, rm.nu_index);
    auto remap = [&](float *uv) { uv[rm.axis] = uv[rm.axis] * rm.scale + rm.shift; };
    for (CurveSheetCurve &curve : cu->sheet_curves) {
      for (int slot = 0; slot < 2; slot++) {
        float *uv = curve_slot_uv(&curve, slot);
        const CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
        if (uv == nullptr || edge == nullptr || edge->nu_index != rm.nu_index ||
            on_row.contains(edge))
        {
          continue;
        }
        for (int i = 0; i < curve.co_num; i++) {
          remap(&uv[i * 2]);
        }
      }
    }
    auto remap_nurb = [&](Nurb &cnu) {
      for (int i = 0; cnu.bp != nullptr && i < cnu.pntsu * std::max(cnu.pntsv, 1); i++) {
        remap(cnu.bp[i].vec);
      }
      for (int i = 0; cnu.bezt != nullptr && i < cnu.pntsu; i++) {
        for (int k = 0; k < 3; k++) {
          remap(cnu.bezt[i].vec[k]);
        }
      }
    };
    for (CurveOnSurf &cos : cu->curves_on_surf) {
      if (cos.host_nu_index == rm.nu_index) {
        for (Nurb &cnu : cos.nurb_list) {
          remap_nurb(cnu);
        }
      }
    }
    for (NurbTrim &nt : nn->trims) {
      for (Nurb &cnu : nt.nurb_list) {
        remap_nurb(cnu);
      }
    }
    const int pairs = (rm.axis == 0) ? nn->pntsv : nn->pntsu;
    for (int k = 0; k < pairs; k++) {
      BPoint &bp = (rm.axis == 0) ? nn->bp[k * 2 + rm.row] : nn->bp[rm.row * nn->pntsu + k];
      add_v3_v3(bp.vec, d);
    }
    BKE_nurbs_cached_UV_mesh_clear(nn, true);
  }

  /* Move the face, its curves and corners. A face around whose row did not move takes the
   * moved curve by projection, and the legs take their new samples on both sides. */
  int users = 0;
  for (const CurveSheetFace &it : cu->sheet_faces) {
    users += it.nu_index == face->nu_index;
  }
  Nurb *nu = (users > 1) ? detach_face(ob, face) : nurb_at(cu, face->nu_index);
  if (nu == nullptr) {
    *r_err = "Could not move the face";
    return false;
  }
  for (int i = 0; i < nu->pntsu * nu->pntsv; i++) {
    add_v3_v3(nu->bp[i].vec, d);
  }
  BKE_nurbs_cached_UV_mesh_clear(nu, true);
  /* The plane of the face moves with it. */
  carrier_translate(face_carrier(cu, face), d);
  auto take = [&](CurveSheetCurve *curve, const Span<float3> co, const int slot) {
    CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(curve, slot));
    const float *old = curve_slot_uv(curve, slot);
    if (edge == nullptr || old == nullptr) {
      return Vector<float2>();
    }
    Nurb *cnu = nurb_at(cu, edge->nu_index);
    Vector<float2> uv(co.size());
    for (int i = 0; i < co.size(); i++) {
      const int k = std::min(i * (curve->co_num - 1) / std::max(int(co.size()) - 1, 1),
                             curve->co_num - 1);
      const float2 seed(&old[k * 2]);
      project_point(cnu, co[i], &seed, stol, uv[i]);
    }
    /* A whole side of a carrier whose row moved still runs along that side. */
    float t0 = 0.0f, t1 = 1.0f;
    edge_span(edge, &t0, &t1);
    const bool whole_side = edge->side >= 0 && std::min(t0, t1) <= 1.0e-6f &&
                            std::max(t0, t1) >= 1.0f - 1.0e-6f;
    if (!(whole_side && row_move_of(edge->nu_index) != nullptr)) {
      edge->side = -1;
      edge->t0 = 0.0f;
      edge->t1 = 1.0f;
      edge->surf_curve_id = 0;
    }
    return uv;
  };
  Vector<int> done;
  for (int k = 0; k < own.size(); k++) {
    CurveSheetCurve *curve = curve_by_id(cu, own[k]->curve_id);
    if (curve == nullptr || done.contains(curve->curve_id)) {
      continue;
    }
    done.append(curve->curve_id);
    const Vector<float3> co = moved_co(curve);
    const int across_slot = curve_slot_of(curve, across[k]->edge_id);
    Vector<float2> uv;
    if (!on_row.contains(across[k])) {
      uv = take(curve, co, across_slot);
    }
    for (int i = 0; i < co.size(); i++) {
      copy_v3_v3(&curve->co[size_t(i) * 3], co[i]);
    }
    curve_kind_translate(curve, d);
    if (!uv.is_empty()) {
      curve_set_slot(curve, across_slot, across[k], uv, across[k]->reversed != 0);
    }
    curve_measure(cu, curve);
  }
  for (const int v : verts) {
    if (CurveSheetVertex *vert = vert_by_id(cu, v)) {
      vert_move(cu, v, float3(vert->co) + d);
    }
  }
  for (Leg &leg : leg_curves) {
    Vector<float2> uv[2];
    CurveSheetEdge *edges[2];
    for (int slot = 0; slot < 2; slot++) {
      edges[slot] = edge_by_id(cu, curve_slot_coedge(leg.curve, slot));
      uv[slot] = take(leg.curve, leg.co, slot);
    }
    curve_set_co(leg.curve, leg.co);
    if (leg.moved) {
      curve_kind_translate(leg.curve, d);
    }
    else {
      /* A leg is a line from its fixed end to where its corner went. */
      curve_set_line(leg.curve, leg.co.first(), leg.co.last() - leg.co.first(), tol, 0);
    }
    for (int slot = 0; slot < 2; slot++) {
      if (edges[slot] != nullptr) {
        curve_set_slot(leg.curve, slot, edges[slot], uv[slot], edges[slot]->reversed != 0);
      }
      else {
        curve_clear_slot(leg.curve, slot);
      }
    }
    curve_measure(cu, leg.curve);
  }
  sheet_curves_sync(cu);
  sheet_refresh_geometry(cu);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  return true;
}
