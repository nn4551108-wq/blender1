/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The shell of a body bounded by planes (L5.5 of memo/local_edit_core_plan.md, K2): every face
 * moved in by the thickness at once, and the solid they then bound is the cavity.
 * - A convex body's cavity is where all the moved planes keep it: the intersection of their
 *   half-spaces. That takes the topology events as they come: a vertex where four or more faces
 *   meet that splits into an edge, a face thinner than the wall that drops out of the cavity.
 * - Any other body keeps its topology: each corner of the cavity is the meeting of the moved
 *   planes around the corner of the body (L3), and an edge of the cavity that would run
 *   backwards, a face the wall is too thick for, is refused, as is a corner whose planes no
 *   longer meet in one point.
 * The opening of an open shell stays where it is; the cavity's face there is the hole, and the
 * opening comes back as one face round it, the rim. The cavity's other faces go in pointing into
 * it; a closed shell's are a void. Everything is a planar polygon here, so the faces are built
 * as they are and sewn, not cut by a Boolean, and the body has to lose exactly the cavity's
 * volume. Faces that are not planes bounded by straight edges in one loop are not read here; the
 * cylinder cup and the filleted box have their own shells.
 * Part of sheet_kernel.inc; included before #sheet_shell_body, which calls it.
 */

/** A face of a polyhedron: its plane, n . x = d with n out of the solid, and its corners in
 * order counter-clockwise about n. */
struct ShellPolygon {
  /** The face of the body this is the inside of. */
  int face_id = 0;
  double3 n{0.0, 0.0, 1.0};
  double d = 0.0;
  Vector<double3> co;
};

static double3 shell_d3(const float3 &p)
{
  return double3(p.x, p.y, p.z);
}

static float3 shell_f3(const double3 &p)
{
  return float3(float(p.x), float(p.y), float(p.z));
}

/** Volume of the closed polyhedron `faces`, by the divergence theorem. */
static double shell_volume(const Span<ShellPolygon> faces)
{
  double volume = 0.0;
  for (const ShellPolygon &face : faces) {
    for (int i = 1; i + 1 < face.co.size(); i++) {
      volume += math::dot(face.co[0], math::cross(face.co[i], face.co[i + 1]));
    }
  }
  return volume / 6.0;
}

/** The point on three planes; false when two of them are parallel. */
static bool shell_three_planes(const double3 n[3], const double d[3], double3 &r)
{
  const double3 c12 = math::cross(n[1], n[2]);
  const double det = math::dot(n[0], c12);
  if (fabs(det) < 1.0e-9) {
    return false;
  }
  r = (c12 * d[0] + math::cross(n[2], n[0]) * d[1] + math::cross(n[0], n[1]) * d[2]) / det;
  return true;
}

/** Least-squares meeting of planes, and the largest distance from any of them. */
static bool shell_planes_meet(const Span<double3> n,
                              const Span<double> d,
                              const double3 &guess,
                              double3 &r,
                              double &r_residual)
{
  double m[3][3] = {{0.0}};
  double3 rhs(0.0);
  for (int i = 0; i < n.size(); i++) {
    const double off = d[i] - math::dot(n[i], guess);
    for (int a = 0; a < 3; a++) {
      for (int b = 0; b < 3; b++) {
        m[a][b] += n[i][a] * n[i][b];
      }
      rhs[a] += n[i][a] * off;
    }
  }
  const double3 rows[3] = {double3(m[0][0], m[0][1], m[0][2]),
                           double3(m[1][0], m[1][1], m[1][2]),
                           double3(m[2][0], m[2][1], m[2][2])};
  double3 x;
  const double rd[3] = {rhs[0], rhs[1], rhs[2]};
  if (!shell_three_planes(rows, rd, x)) {
    return false;
  }
  r = guess + x;
  r_residual = 0.0;
  for (int i = 0; i < n.size(); i++) {
    r_residual = std::max(r_residual, fabs(math::dot(n[i], r) - d[i]));
  }
  return true;
}

/** The corners of `co` ordered counter-clockwise about `n`, around their middle. */
static void shell_sort_about(Vector<double3> &co, const double3 &n)
{
  double3 mid(0.0);
  for (const double3 &p : co) {
    mid += p;
  }
  mid /= double(co.size());
  const double3 x = math::normalize(co[0] - mid);
  const double3 y = math::cross(n, x);
  std::sort(co.begin(), co.end(), [&](const double3 &a, const double3 &b) {
    return atan2(math::dot(a - mid, y), math::dot(a - mid, x)) <
           atan2(math::dot(b - mid, y), math::dot(b - mid, x));
  });
}

/**
 * The convex solid where every plane `planes[i]` keeps it (n . x <= d), as polygons. A plane
 * that does not reach the solid has none. False when the solid is empty or flat.
 */
static bool shell_halfspaces(const Span<ShellPolygon> planes,
                             const double tol,
                             Vector<ShellPolygon> &r_faces)
{
  const int count = int(planes.size());
  Vector<double3> corners;
  for (int i = 0; i < count; i++) {
    for (int j = i + 1; j < count; j++) {
      for (int k = j + 1; k < count; k++) {
        const double3 n[3] = {planes[i].n, planes[j].n, planes[k].n};
        const double d[3] = {planes[i].d, planes[j].d, planes[k].d};
        double3 p;
        if (!shell_three_planes(n, d, p)) {
          continue;
        }
        bool inside = true;
        for (const ShellPolygon &plane : planes) {
          inside &= math::dot(plane.n, p) <= plane.d + 0.01 * tol;
        }
        bool known = false;
        for (const double3 &q : corners) {
          known |= math::distance(p, q) <= tol;
        }
        if (inside && !known) {
          corners.append(p);
        }
      }
    }
  }
  r_faces.clear();
  int edges2 = 0;
  for (const ShellPolygon &plane : planes) {
    ShellPolygon face;
    face.face_id = plane.face_id;
    face.n = plane.n;
    face.d = plane.d;
    for (const double3 &p : corners) {
      if (fabs(math::dot(plane.n, p) - plane.d) <= tol) {
        face.co.append(p);
      }
    }
    if (face.co.size() < 3) {
      continue;
    }
    shell_sort_about(face.co, face.n);
    edges2 += int(face.co.size());
    r_faces.append(std::move(face));
  }
  /* A polytope: V - E + F = 2. */
  return r_faces.size() >= 4 && int(corners.size()) - edges2 / 2 + int(r_faces.size()) == 2 &&
         shell_volume(r_faces) > tol * tol * tol;
}

/**
 * A planar patch for the polygon `co`, its normal along `n`: a quad when the polygon is a
 * parallelogram, else the rectangle round it trimmed to it, as an extruded sketch region holds
 * its caps. `hole`, when given, is trimmed out of it.
 */
static Nurb *shell_polygon_nurb(const Span<double3> co,
                                const double3 &n,
                                const Span<double3> hole = {})
{
  const int count = int(co.size());
  Vector<float3> c;
  for (const double3 &p : co) {
    c.append(shell_f3(p));
  }
  if (count == 4 && hole.is_empty() &&
      math::distance(c[0] + c[2], c[1] + c[3]) <= 1.0e-6f * math::length(c[2] - c[0]))
  {
    return k_quad_nurb(c[0], c[1], c[3], c[2]);
  }
  const float3 normal = shell_f3(math::normalize(n));
  float3 x = (c[1] - c[0]) - normal * math::dot(c[1] - c[0], normal);
  if (math::length_squared(x) < 1.0e-20f) {
    return nullptr;
  }
  x = math::normalize(x);
  const float3 y = math::cross(normal, x);
  float x0 = 1.0e30f, x1 = -1.0e30f, y0 = 1.0e30f, y1 = -1.0e30f;
  for (const float3 &p : c) {
    x0 = std::min(x0, math::dot(p - c[0], x));
    x1 = std::max(x1, math::dot(p - c[0], x));
    y0 = std::min(y0, math::dot(p - c[0], y));
    y1 = std::max(y1, math::dot(p - c[0], y));
  }
  const float pad = 0.02f * std::max(x1 - x0, y1 - y0);
  x0 -= pad;
  x1 += pad;
  y0 -= pad;
  y1 += pad;
  const float3 p00 = c[0] + x * x0 + y * y0;
  const float3 pu = c[0] + x * x1 + y * y0;
  const float3 pv = c[0] + x * x0 + y * y1;
  Nurb *nu = k_quad_nurb(p00, pu, pv, pu + (pv - p00));
  if (nu == nullptr) {
    return nullptr;
  }
  auto trim = [&](const Span<double3> loop, const int type) {
    Vector<float> uv;
    for (const double3 &q : loop) {
      const float3 p = shell_f3(q);
      uv.append(math::dot(p - p00, x) / (x1 - x0));
      uv.append(math::dot(p - p00, y) / (y1 - y0));
    }
    write_sheet_trim(nu, uv, type);
  };
  trim(co, CU_TRIM_EXTERIOR);
  if (!hole.is_empty()) {
    trim(hole, CU_TRIM_INTERIOR);
  }
  return nu;
}

/** The body read as planes and polygons: false when a face is not a plane bounded by straight
 * edges in one loop. `r_corner_of[f][i]` is the vertex at corner i of face f. */
static bool shell_read_body(Curve *cu,
                            Vector<ShellPolygon> &r_faces,
                            Vector<Vector<int>> &r_corner_of,
                            const char **r_err)
{
  const float tol = std::max(sheet_tol_of(cu), 1.0e-4f);
  /* The kinds of surface first: a curved face is the reason, not the loops it has. */
  for (CurveSheetFace &face : cu->sheet_faces) {
    KPlane plane;
    if (!k_read_plane(face_carrier(cu, &face), plane) || plane.cylinder) {
      *r_err = "Shell works on planar faces so far";
      return false;
    }
  }
  for (CurveSheetFace &face : cu->sheet_faces) {
    KPlane plane;
    k_read_plane(face_carrier(cu, &face), plane);
    int loops = 0;
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      loops += loop.face_id == face.face_id;
    }
    Vector<int> verts;
    if (loops != 1 || !k_face_loop(cu, face.face_id, verts) || verts.size() < 3) {
      *r_err = "Shell works on faces without holes so far";
      return false;
    }
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id != face.face_id) {
        continue;
      }
      const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
      const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
      if (curve == nullptr || va == nullptr || vb == nullptr || edge.vert_a_id == edge.vert_b_id) {
        *r_err = "Shell works on faces bounded by straight edges so far";
        return false;
      }
      for (int i = 0; curve->co != nullptr && i < curve->co_num; i++) {
        float t = 0.0f;
        if (seg_param(va->co, vb->co, &curve->co[size_t(i) * 3], &t) > tol) {
          *r_err = "Shell works on faces bounded by straight edges so far";
          return false;
        }
      }
    }
    ShellPolygon poly;
    poly.face_id = face.face_id;
    poly.n = shell_d3(k_outward(cu, &face, plane.n));
    for (const int v : verts) {
      poly.co.append(shell_d3(float3(vert_by_id(cu, v)->co)));
    }
    double3 newell(0.0);
    for (int i = 0; i < poly.co.size(); i++) {
      newell += math::cross(poly.co[i], poly.co[(i + 1) % poly.co.size()]);
    }
    if (math::dot(newell, poly.n) < 0.0) {
      std::reverse(poly.co.begin(), poly.co.end());
      std::reverse(verts.begin(), verts.end());
    }
    double3 mid(0.0);
    for (const double3 &p : poly.co) {
      mid += p;
    }
    poly.d = math::dot(poly.n, mid / double(poly.co.size()));
    r_faces.append(std::move(poly));
    r_corner_of.append(std::move(verts));
  }
  return r_faces.size() >= 4;
}

/**
 * The cavity of a body that is not convex, with the body's topology: every corner the meeting of
 * the planes `moved` around it. False, with the reason, when a corner's planes no longer meet
 * in one point or an edge of the cavity runs the other way.
 */
static bool shell_same_topology(const Span<ShellPolygon> body,
                                const Span<Vector<int>> corner_of,
                                const Span<ShellPolygon> moved,
                                const double tol,
                                Vector<ShellPolygon> &r_faces,
                                const char **r_err)
{
  Map<int, double3> at;
  for (int f = 0; f < body.size(); f++) {
    for (int i = 0; i < body[f].co.size(); i++) {
      const int v = corner_of[f][i];
      if (at.contains(v)) {
        continue;
      }
      Vector<double3> n;
      Vector<double> d;
      for (int g = 0; g < body.size(); g++) {
        if (corner_of[g].contains(v)) {
          n.append(moved[g].n);
          d.append(moved[g].d);
        }
      }
      double3 p;
      double residual = 0.0;
      if (n.size() < 3 || !shell_planes_meet(n, d, body[f].co[i], p, residual) ||
          residual > tol)
      {
        *r_err = "The inner faces of the shell split a vertex; not yet";
        return false;
      }
      at.add(v, p);
    }
  }
  r_faces.clear();
  for (int f = 0; f < body.size(); f++) {
    ShellPolygon face = moved[f];
    face.co.clear();
    const int count = int(body[f].co.size());
    for (int i = 0; i < count; i++) {
      face.co.append(at.lookup(corner_of[f][i]));
    }
    for (int i = 0; i < count; i++) {
      const double3 was = body[f].co[(i + 1) % count] - body[f].co[i];
      const double3 now = face.co[(i + 1) % count] - face.co[i];
      if (math::length(now) <= tol || math::dot(was, now) <= 0.0) {
        *r_err = "The shell is thicker than a face of the body allows";
        return false;
      }
    }
    r_faces.append(std::move(face));
  }
  return true;
}

/**
 * The patches from `first_nu` on were added for planar polygons, `planes[i]` a point on the
 * plane of patch `first_nu + i` and its normal, their corners among `exact`. Make their faces,
 * sew them to the rest and settle them: plane carriers; every corner back where it is (a trim
 * keeps its samples a hair off the grid lines of its patch, #write_sheet_trim, and the edges
 * with them); every edge the straight line between its corners, traced on both its faces again,
 * and trims from those. The faces made, one per patch, in order.
 */
static Vector<int> shell_faces_settle(Object *ob,
                                      const int first_nu,
                                      const Span<std::pair<float3, float3>> planes,
                                      const Span<float3> exact,
                                      const float tol)
{
  sheet_rebuild(ob);
  sheet_sew(ob);
  Curve *cu = id_cast<Curve *>(ob->data);
  sheet_carriers_ensure(cu);
  Set<int> new_faces;
  for (int i = 0; i < planes.size(); i++) {
    if (CurveSheetCarrier *carrier = nurb_carrier(cu, first_nu + i)) {
      carrier_set_plane(cu, carrier, planes[i].first, planes[i].second, 0);
    }
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (face.nu_index == first_nu + i) {
        new_faces.add(face.face_id);
      }
    }
  }
  Set<int> corners;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (new_faces.contains(edge.face_id)) {
      corners.add(edge.vert_a_id);
      corners.add(edge.vert_b_id);
    }
  }
  for (const int vert_id : corners) {
    CurveSheetVertex *vert = vert_by_id(cu, vert_id);
    if (vert == nullptr) {
      continue;
    }
    const float3 *best = nullptr;
    float best_d = tol;
    for (const float3 &p : exact) {
      const float d = math::distance(p, float3(vert->co));
      if (d <= best_d) {
        best_d = d;
        best = &p;
      }
    }
    if (best != nullptr) {
      vert_set(vert, *best);
    }
  }
  const float stol = sheet_sample_tol(cu);
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    const CurveSheetEdge *ea = edge_by_id(cu, curve.coedge_a);
    const CurveSheetEdge *eb = edge_by_id(cu, curve.coedge_b);
    if (ea == nullptr || eb == nullptr ||
        (!new_faces.contains(ea->face_id) && !new_faces.contains(eb->face_id)))
    {
      continue;
    }
    const CurveSheetVertex *ca = vert_by_id(cu, curve.vert_a_id);
    const CurveSheetVertex *cb = vert_by_id(cu, curve.vert_b_id);
    if (ca != nullptr && cb != nullptr && curve.vert_a_id != curve.vert_b_id) {
      k_write_intersection(&curve,
                           face_carrier(cu, face_by_id(cu, ea->face_id)),
                           face_carrier(cu, face_by_id(cu, eb->face_id)),
                           float3(ca->co),
                           float3(cb->co));
      for (int slot = 0; slot < 2; slot++) {
        CurveSheetEdge *edge = edge_by_id(cu, curve_slot_coedge(&curve, slot));
        const Nurb *nu = (edge != nullptr) ? nurb_at(cu, edge->nu_index) : nullptr;
        if (edge == nullptr || !is_face_nurb(nu)) {
          continue;
        }
        const float *old = curve_slot_uv(&curve, slot);
        Vector<float2> uv(curve.co_num);
        for (int i = 0; i < curve.co_num; i++) {
          const float2 seed = (old != nullptr) ? float2(&old[i * 2]) : float2(0.5f);
          project_point(nu, &curve.co[size_t(i) * 3], &seed, stol, uv[i]);
        }
        curve_set_slot(&curve, slot, edge, uv, edge->reversed != 0);
      }
    }
    curve_set_between(cu, &curve);
  }
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
    if (va != nullptr && vb != nullptr &&
        (corners.contains(edge.vert_a_id) || corners.contains(edge.vert_b_id)))
    {
      copy_v3_v3(edge.a, va->co);
      copy_v3_v3(edge.b, vb->co);
    }
  }
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
  Vector<int> made(planes.size(), 0);
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const int i = face.nu_index - first_nu;
    if (i >= 0 && i < planes.size()) {
      made[i] = face.face_id;
    }
  }
  return made;
}

/**
 * Hollow `ob`, every face of which is a plane, through the faces `openings` or, with none,
 * closed: every other face moves in by `thickness`, or by its own wall in `walls`
 * (face id, thickness). 1 done, 0 the body is not one this reads, -1 it is and the shell does not
 * fit.
 */
int sheet_shell_planar_faces(Object *ob,
                                    const Span<int> openings,
                                    const float thickness,
                                    const Span<std::pair<int, float>> walls,
                                    const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const double tol = std::max(double(sheet_tol_of(cu)), 1.0e-4);
  Vector<ShellPolygon> body;
  Vector<Vector<int>> corner_of;
  if (!shell_read_body(cu, body, corner_of, r_err)) {
    return 0;
  }
  auto wall_of = [&](const int face_id) {
    for (const std::pair<int, float> &wall : walls) {
      if (wall.first == face_id) {
        return wall.second;
      }
    }
    return thickness;
  };
  for (const std::pair<int, float> &wall : walls) {
    if (!(wall.second > 0.0f)) {
      *r_err = "A wall thickness has to be positive";
      return -1;
    }
  }
  bool convex = true;
  for (const ShellPolygon &plane : body) {
    for (const ShellPolygon &face : body) {
      for (const double3 &p : face.co) {
        convex &= math::dot(plane.n, p) <= plane.d + tol;
      }
    }
  }
  /* Every face moved in by its wall, the openings left where they are. */
  Vector<ShellPolygon> moved = body;
  Vector<const ShellPolygon *> opened;
  for (int f = 0; f < body.size(); f++) {
    if (openings.contains(body[f].face_id)) {
      opened.append(&body[f]);
      continue;
    }
    moved[f].d -= wall_of(body[f].face_id);
  }
  if (opened.size() != openings.size()) {
    *r_err = "Shell needs its openings to be faces of the body";
    return -1;
  }
  auto on_an_opening = [&](const double3 &p) {
    for (const ShellPolygon *opening : opened) {
      if (fabs(math::dot(opening->n, p) - opening->d) <= tol) {
        return true;
      }
    }
    return false;
  };
  Vector<ShellPolygon> cavity;
  if (convex) {
    if (!shell_halfspaces(moved, tol, cavity)) {
      *r_err = "The shell is thicker than the body";
      return -1;
    }
  }
  else {
    if (!shell_same_topology(body, corner_of, moved, tol, cavity, r_err)) {
      return -1;
    }
    /* Not convex: the cavity has to stay in the body. Its corners and edge middles, drawn a
     * little toward its middle, are asked; those on the opening are on the body's boundary. */
    const Vector<int> nus = sheet_carrier_nurbs(cu);
    double3 centre(0.0);
    int count = 0;
    for (const ShellPolygon &face : cavity) {
      for (const double3 &p : face.co) {
        centre += p;
        count++;
      }
    }
    centre /= double(count);
    for (const ShellPolygon &face : cavity) {
      for (int i = 0; i < face.co.size(); i++) {
        const double3 mid = (face.co[i] + face.co[(i + 1) % face.co.size()]) * 0.5;
        for (const double3 &p : {face.co[i], mid}) {
          if (!on_an_opening(p) &&
              !body_contains(cu, nus, shell_f3(math::interpolate(p, centre, 0.01))))
          {
            *r_err = "The shell is thicker than the body";
            return -1;
          }
        }
      }
    }
  }
  /* The hole in each opening is the cavity's face there, and has to be inside it. */
  Vector<const ShellPolygon *> holes;
  for (const ShellPolygon *opening : opened) {
    const ShellPolygon *hole = nullptr;
    for (const ShellPolygon &face : cavity) {
      if (face.face_id == opening->face_id) {
        hole = &face;
      }
    }
    if (hole == nullptr) {
      *r_err = "The shell is thicker than the body";
      return -1;
    }
    holes.append(hole);
  }
  double before = 0.0;
  if (!sheet_mass_volume(cu, before)) {
    *r_err = "Shell could not measure the body";
    return -1;
  }
  const double want = before - shell_volume(cavity);

  const SheetLocalResult result = sheet_local_commit(ob, [&](Curve * /*before*/, SheetLocalCheck &frame) {
    frame.name = "shell";
    frame.solid = true;
    frame.has_volume = true;
    frame.volume = want;
    frame.why = "The shell did not close";
    /* From here the sheet changes. The cavity's faces go in pointing into it, less its faces on
     * the openings; each opening goes, and comes back as the rim round its face. */
    for (const ShellPolygon *opening : opened) {
      const int opening_nu = face_by_id(cu, opening->face_id)->nu_index;
      sheet_kef_face(cu, opening->face_id);
      if (!face_has_nu(cu, opening_nu)) {
        ed_sheet_drop_nurb(ob, opening_nu);
      }
      cu = id_cast<Curve *>(ob->data);
    }
    const int first_nu = BLI_listbase_count(&cu->nurb);
    /* The plane of each patch added, in order: a point on it and its normal. */
    Vector<std::pair<float3, float3>> added;
    for (const ShellPolygon &face : cavity) {
      if (holes.contains(&face)) {
        continue;
      }
      Vector<double3> co(face.co.as_span());
      std::reverse(co.begin(), co.end());
      Nurb *nu = shell_polygon_nurb(co, -face.n);
      if (nu == nullptr) {
        return SheetLocalResult::failed("Shell could not build the inner body");
      }
      BLI_addtail(&cu->nurb, nu);
      added.append({shell_f3(face.co[0]), shell_f3(-face.n)});
    }
    Vector<float3> exact;
    for (int i = 0; i < opened.size(); i++) {
      Vector<double3> rim_hole(holes[i]->co.as_span());
      std::reverse(rim_hole.begin(), rim_hole.end());
      Nurb *nu = shell_polygon_nurb(opened[i]->co, opened[i]->n, rim_hole);
      if (nu == nullptr) {
        return SheetLocalResult::failed("Shell could not build the rim");
      }
      BLI_addtail(&cu->nurb, nu);
      added.append({shell_f3(opened[i]->co[0]), shell_f3(opened[i]->n)});
      for (const double3 &p : opened[i]->co) {
        exact.append(shell_f3(p));
      }
    }
    for (const ShellPolygon &face : cavity) {
      for (const double3 &p : face.co) {
        exact.append(shell_f3(p));
      }
    }
    shell_faces_settle(ob, first_nu, added, exact, float(tol));
    return SheetLocalResult::done();
  });
  if (!result.ok()) {
    *r_err = result.why;
    return -1;
  }
  return 1;
}

/** The shell through one face, or closed with 0, every wall `thickness`. */
static int sheet_shell_planar(Object *ob, const int opening_id, const float thickness, const char **r_err)
{
  const Vector<int> openings = (opening_id != 0) ? Vector<int>{opening_id} : Vector<int>{};
  return sheet_shell_planar_faces(ob, openings, thickness, {}, r_err);
}
