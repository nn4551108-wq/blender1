/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Deleting a planar face and closing the opening from the planes around it (L5.4 of
 * memo/local_edit_core_plan.md, the general case of K3).
 *
 * The opening is closed as the face would be if its plane moved away until the face was gone:
 * moving it by t, each edge of the face runs along the plane of the face across it, so the face
 * shrinks as a polygon whose edges move in at their own speeds, a weighted straight skeleton.
 * When an edge gets to zero length the faces on either side of it meet in a new vertex; when the
 * polygon is gone the faces across it meet along the edges and vertices the skeleton traced. The
 * plane moves out of the body when the faces around lean in over it (material is added), into it
 * when they lean out (material is taken away); when some lean each way, whichever way closes the
 * face. Faces that stand square to it, or that only slide it along (the top of a box, the riser
 * of a step slanted in plan), never close the opening: the delete refuses. The new vertices are
 * the meetings of the planes there (L3), the edges their lines.
 *
 * So far: a convex face, every face around it a plane, three faces at each vertex, and at most
 * one new edge per face around. What the face sweeps has to stay clear of the rest of the body;
 * otherwise, or when the volume does not change by what it sweeps, it refuses.
 * Part of sheet_kernel.inc; included before the delete operator that calls it.
 */

/** One edge of the shrinking face: the plane across it, and how it moves in the face's plane. */
struct HealLine {
  /** The coedge of the face across, which had the deleted face across it. */
  int coedge = 0;
  int face_id = 0;
  /** Normal out of the body. */
  KPlane plane;
  /** In the plane of the deleted face: unit normal out of the face, and its offset there. */
  double2 out;
  double h0 = 0.0;
  /** How fast the edge moves into the face as the plane moves by t. */
  double speed = 0.0;
};

/** A vertex of the shrinking face: an original vertex, or one a skeleton node made. */
struct HealVertex {
  int orig = -1;
  int node = -1;
};

/** Where faces around the opening meet: a new vertex. */
struct HealNode {
  float3 co;
  Vector<int> lines;
};

/** A new edge between two faces around the opening, from one node to another. */
struct HealArc {
  int from = -1;
  int to = -1;
  int line_a = -1;
  int line_b = -1;
};

/** The lines of `act` in the order of the face, at time `t`: the vertex starting edge `j`. */
static bool heal_vertex_at(const Span<HealLine> lines,
                           const Span<int> act,
                           const int j,
                           const double t,
                           double2 &r)
{
  const int m = int(act.size());
  const HealLine &a = lines[act[(j + m - 1) % m]];
  const HealLine &b = lines[act[j]];
  const double det = a.out.x * b.out.y - a.out.y * b.out.x;
  if (fabs(det) < 1.0e-9) {
    return false;
  }
  const double ha = a.h0 - a.speed * t;
  const double hb = b.h0 - b.speed * t;
  r = double2((ha * b.out.y - hb * a.out.y) / det, (a.out.x * hb - b.out.x * ha) / det);
  return true;
}

/** Length of edge `j` of `act` at `t`, along the face's own direction. */
static bool heal_edge_length(const Span<HealLine> lines,
                             const Span<int> act,
                             const int j,
                             const double t,
                             const bool ccw,
                             double &r)
{
  const int m = int(act.size());
  double2 p0, p1;
  if (!heal_vertex_at(lines, act, j, t, p0) || !heal_vertex_at(lines, act, (j + 1) % m, t, p1)) {
    return false;
  }
  const double2 &u = lines[act[j]].out;
  const double2 dir = ccw ? double2(-u.y, u.x) : double2(u.y, -u.x);
  r = math::dot(dir, p1 - p0);
  return true;
}

/** Area of the face at `t` from the lines of `act`. */
static double heal_area(const Span<HealLine> lines, const Span<int> act, const double t)
{
  const int m = int(act.size());
  double area = 0.0;
  for (int j = 0; j < m; j++) {
    double2 p0, p1;
    if (!heal_vertex_at(lines, act, j, t, p0) || !heal_vertex_at(lines, act, (j + 1) % m, t, p1)) {
      return 0.0;
    }
    area += p0.x * p1.y - p1.x * p0.y;
  }
  return fabs(0.5 * area);
}

/** Least-squares meeting of the planes of `lines`, and the largest distance from any of them. */
static bool heal_planes_meet(const Span<HealLine> lines,
                             const Span<int> which,
                             const float3 &guess,
                             float3 &r,
                             float &r_residual)
{
  /* About the guess, so the normal equations are small numbers. */
  float m[3][3] = {{0.0f}};
  float rhs[3] = {0.0f, 0.0f, 0.0f};
  for (const int i : which) {
    const float3 n = lines[i].plane.n;
    const float d = math::dot(n, lines[i].plane.o - guess);
    for (int a = 0; a < 3; a++) {
      for (int b = 0; b < 3; b++) {
        m[a][b] += n[a] * n[b];
      }
      rhs[a] += n[a] * d;
    }
  }
  float3 x;
  if (!k_solve3(m, rhs, x)) {
    return false;
  }
  r = guess + x;
  r_residual = 0.0f;
  for (const int i : which) {
    r_residual = std::max(r_residual,
                          fabsf(math::dot(lines[i].plane.n, r - lines[i].plane.o)));
  }
  return true;
}

bool sheet_heal_planar_face(Object *ob, const int face_id, const char **r_err)
{
  /* SHEET_HEAL_WHY=1 prints which check refused. */
  auto refuse = [&](const char *why, const int line) {
    if (std::getenv("SHEET_HEAL_WHY") != nullptr) {
      fprintf(stderr, "SHEET_HEAL_WHY face=%d refused at line %d: %s\n", face_id, line, why);
    }
    *r_err = why;
    return false;
  };
  Curve *cu = id_cast<Curve *>(ob->data);
  const char *cannot = "Delete face cannot heal this opening yet";
  const char *open = "The faces around the opening do not close it";
  const char *runs_into = "Closing the opening would run into other faces";
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  CurveSheetFace *face = face_by_id(cu, face_id);
  KPlane own;
  if (face == nullptr || !k_read_plane(face_carrier(cu, face), own) || own.cylinder) {
    return refuse(cannot, __LINE__);
  }
  int loops = 0;
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    loops += loop.face_id == face_id;
  }
  Vector<CurveSheetEdge *> ring;
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id == face_id) {
      ring.append(&edge);
    }
  }
  std::sort(ring.begin(), ring.end(), [](const CurveSheetEdge *a, const CurveSheetEdge *b) {
    return a->loop_order < b->loop_order;
  });
  const int k = int(ring.size());
  if (loops != 1 || k < 3) {
    return refuse(cannot, __LINE__);
  }
  Vector<int> verts(k);
  for (int i = 0; i < k; i++) {
    verts[i] = ring[i]->vert_a_id;
    if (ring[i]->vert_b_id != ring[(i + 1) % k]->vert_a_id || verts[i] == 0) {
      return refuse(cannot, __LINE__);
    }
  }

  /* The faces across, each a plane, each across one edge. */
  const float3 n_own = k_outward(cu, face, own.n);
  Vector<HealLine> lines(k);
  Set<int> across;
  for (int i = 0; i < k; i++) {
    const CurveSheetEdge *partner = edge_by_id(cu, ring[i]->partner_edge_id);
    CurveSheetFace *next = (partner != nullptr) ? face_by_id(cu, partner->face_id) : nullptr;
    if (next == nullptr || !k_read_plane(face_carrier(cu, next), lines[i].plane) ||
        lines[i].plane.cylinder || !across.add(next->face_id))
    {
      return refuse(cannot, __LINE__);
    }
    lines[i].coedge = partner->edge_id;
    lines[i].face_id = next->face_id;
    lines[i].plane.n = k_outward(cu, next, lines[i].plane.n);
  }

  /* Three faces at each vertex: the deleted one, the two across, and the edge between those two
   * runs on to where they meet. */
  Vector<int> ext_far(k, 0);
  for (int i = 0; i < k; i++) {
    const int v = verts[i];
    int touching = 0;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.vert_a_id != v && edge.vert_b_id != v) {
        continue;
      }
      touching++;
      if (edge.face_id == face_id || edge.edge_id == lines[i].coedge ||
          edge.edge_id == lines[(i + k - 1) % k].coedge)
      {
        continue;
      }
      const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
      const bool between = partner != nullptr &&
                           ((edge.face_id == lines[i].face_id &&
                             partner->face_id == lines[(i + k - 1) % k].face_id) ||
                            (edge.face_id == lines[(i + k - 1) % k].face_id &&
                             partner->face_id == lines[i].face_id));
      if (!between || edge.vert_a_id == edge.vert_b_id) {
        return refuse(cannot, __LINE__);
      }
      ext_far[i] = (edge.vert_a_id == v) ? edge.vert_b_id : edge.vert_a_id;
    }
    if (touching != 6 || ext_far[i] == 0) {
      return refuse(cannot, __LINE__);
    }
  }

  /* The face in its own plane. */
  float3 e1 = math::cross(n_own, (fabsf(n_own.z) < 0.9f) ? float3(0.0f, 0.0f, 1.0f) :
                                                             float3(1.0f, 0.0f, 0.0f));
  e1 = math::normalize(e1);
  const float3 e2 = math::cross(n_own, e1);
  const float3 origin = float3(vert_by_id(cu, verts[0])->co);
  auto to_plane = [&](const float3 &p) {
    return double2(math::dot(p - origin, e1), math::dot(p - origin, e2));
  };
  Vector<double2> poly(k);
  for (int i = 0; i < k; i++) {
    poly[i] = to_plane(float3(vert_by_id(cu, verts[i])->co));
  }
  double area2 = 0.0;
  for (int i = 0; i < k; i++) {
    area2 += poly[i].x * poly[(i + 1) % k].y - poly[(i + 1) % k].x * poly[i].y;
  }
  const bool ccw = area2 > 0.0;
  for (int i = 0; i < k; i++) {
    const double2 d0 = poly[(i + 1) % k] - poly[i];
    const double2 d1 = poly[(i + 2) % k] - poly[(i + 1) % k];
    const double turn = d0.x * d1.y - d0.y * d1.x;
    if ((ccw ? turn : -turn) <= 1.0e-9 * math::length(d0) * math::length(d1) ||
        math::length(d0) <= double(tol))
    {
      /* A reflex or straight vertex: the skeleton has split events there. */
      return refuse(cannot, __LINE__);
    }
  }
  double speed_min = 1.0e30, speed_max = -1.0e30;
  for (int i = 0; i < k; i++) {
    HealLine &line = lines[i];
    const double2 d = math::normalize(poly[(i + 1) % k] - poly[i]);
    line.out = ccw ? double2(d.y, -d.x) : double2(-d.y, d.x);
    line.h0 = math::dot(line.out, poly[i]);
    const float a = math::dot(line.plane.n, n_own);
    const float3 in_plane = line.plane.n - n_own * a;
    const double2 m(math::dot(in_plane, e1), math::dot(in_plane, e2));
    const double b = math::dot(m, line.out);
    /* The edge is the line of the two planes: the plane across leans along the edge's normal,
     * and the edge's far end is on it too. */
    if (fabs(b) < 1.0e-4 || fabs(m.x * line.out.y - m.y * line.out.x) > 1.0e-3 ||
        fabs(math::dot(line.out, poly[(i + 1) % k]) - line.h0) > double(tol))
    {
      return refuse(cannot, __LINE__);
    }
    line.speed = double(a) / b;
    speed_min = std::min(speed_min, line.speed);
    speed_max = std::max(speed_max, line.speed);
  }
  /* Faces that all stand square to it never close the opening. */
  constexpr double still = 1.0e-5;
  if (speed_max <= still && speed_min >= -still) {
    return refuse(open, __LINE__);
  }
  /* Out of the body when the edges move in as the plane moves out, into it the other way; when
   * some lean each way, whichever closes the face. */
  double sign = (speed_max > still) ? 1.0 : -1.0;
  if (sign < 0.0) {
    for (HealLine &line : lines) {
      line.speed = -line.speed;
    }
  }

  /* The skeleton: edge events until the face is a point or a segment. */
  Vector<HealNode> nodes;
  Vector<HealArc> arcs;
  Vector<int> orig_node(k, -1);
  Vector<int> act;
  Vector<HealVertex> start;
  auto restart = [&]() {
    nodes.clear();
    arcs.clear();
    orig_node.fill(-1);
    act.clear();
    start.clear();
    for (int i = 0; i < k; i++) {
      act.append(i);
      start.append({i, -1});
    }
  };
  restart();
  auto to_space = [&](const double2 &p, const double t) {
    return origin + e1 * float(p.x) + e2 * float(p.y) + n_own * float(sign * t);
  };
  auto vertex_ends = [&](const HealVertex &vert, const int node, const int la, const int lb) {
    if (vert.orig >= 0) {
      orig_node[vert.orig] = node;
    }
    else {
      arcs.append({vert.node, node, la, lb});
    }
  };
  auto add_node = [&](const double2 &p, const double t, Vector<int> which) -> int {
    HealNode node;
    node.lines = std::move(which);
    float residual = 0.0f;
    if (!heal_planes_meet(lines, node.lines, to_space(p, t), node.co, residual) ||
        residual > 2.0f * tol || math::distance(node.co, to_space(p, t)) > 4.0f * tol)
    {
      return -1;
    }
    nodes.append(std::move(node));
    return int(nodes.size()) - 1;
  };
  const double len_tol = double(tol);
  double t = 0.0;
  double swept = 0.0;
  /* The skeleton with the speeds as they are: null when the face closes, else why not. */
  auto simulate = [&]() -> const char * {
    t = 0.0;
    swept = 0.0;
    for (int round = 0; round <= k; round++) {
      const int m = int(act.size());
      double next = 1.0e30;
      for (int j = 0; j < m; j++) {
        double l0, l1;
        if (!heal_edge_length(lines, act, j, t, ccw, l0) ||
            !heal_edge_length(lines, act, j, t + 1.0, ccw, l1))
        {
          return cannot;
        }
        /* An edge of constant length, the face sliding along between two faces leaning the
         * same way, has a rounding error for a rate: it does not shrink. */
        if (l1 - l0 < -still) {
          next = std::min(next, t + l0 / (l0 - l1));
        }
      }
      if (next >= 1.0e29) {
        return open;
      }
      /* Area is quadratic in t between events: Simpson's rule is exact. */
      swept += (next - t) / 6.0 *
               (heal_area(lines, act, t) + 4.0 * heal_area(lines, act, 0.5 * (t + next)) +
                heal_area(lines, act, next));
      t = next;
      Vector<bool> gone(m, false);
      int gone_count = 0;
      for (int j = 0; j < m; j++) {
        double l;
        if (!heal_edge_length(lines, act, j, t, ccw, l)) {
          return cannot;
        }
        gone[j] = l <= len_tol;
        gone_count += gone[j];
      }
      if (gone_count == m) {
        double2 p;
        heal_vertex_at(lines, act, 0, t, p);
        const int node = add_node(p, t, Vector<int>(act.as_span()));
        if (node < 0) {
          return cannot;
        }
        for (int j = 0; j < m; j++) {
          vertex_ends(start[j], node, act[(j + m - 1) % m], act[j]);
        }
        return nullptr;
      }
      /* Each run of edges that went to zero is one node: the vertices at its ends and inside it
       * end there, and a new vertex there joins the edges on either side of the run. Runs are
       * found from an edge that stays. */
      int first = 0;
      while (gone[first]) {
        first++;
      }
      /* The node a run ends in, at the run's last edge. */
      Vector<int> run_node(m, -1);
      for (int step = 0; step < m; step++) {
        const int j = (first + step) % m;
        if (!gone[j]) {
          continue;
        }
        int end = step;
        while (end + 1 < m && gone[(first + end + 1) % m]) {
          end++;
        }
        Vector<int> which;
        which.append(act[(j + m - 1) % m]);
        for (int s = step; s <= end + 1; s++) {
          which.append(act[(first + s) % m]);
        }
        double2 p;
        heal_vertex_at(lines, act, j, t, p);
        const int node = add_node(p, t, which);
        if (node < 0) {
          return cannot;
        }
        for (int s = step; s <= end + 1; s++) {
          const int jj = (first + s) % m;
          vertex_ends(start[jj], node, act[(jj + m - 1) % m], act[jj]);
        }
        run_node[(first + end) % m] = node;
        step = end;
      }
      Vector<int> next_act;
      Vector<HealVertex> next_start;
      for (int step = 0; step < m; step++) {
        const int j = (first + step) % m;
        if (gone[j]) {
          continue;
        }
        const int before = (j + m - 1) % m;
        next_act.append(act[j]);
        next_start.append(gone[before] ? HealVertex{-1, run_node[before]} : start[j]);
      }
      act = std::move(next_act);
      start = std::move(next_start);
      if (act.size() == 2) {
        /* A segment: the two lines left lie on each other, and are one new edge. */
        const HealLine &a = lines[act[0]];
        const HealLine &b = lines[act[1]];
        if (math::dot(a.out, b.out) > -1.0 + 1.0e-6 ||
            fabs((a.h0 - a.speed * t) + (b.h0 - b.speed * t)) > len_tol || start[0].node < 0 ||
            start[1].node < 0)
        {
          return cannot;
        }
        arcs.append({start[1].node, start[0].node, act[0], act[1]});
        return nullptr;
      }
      else if (act.size() < 2) {
        return cannot;
      }
    }
    return cannot;
  };
  const char *why = simulate();
  if (why == open && sign > 0.0 && speed_min < -still) {
    sign = -1.0;
    for (HealLine &line : lines) {
      line.speed = -line.speed;
    }
    restart();
    why = simulate();
  }
  if (why != nullptr) {
    return refuse(why, __LINE__);
  }

  /* Each face around gets at most one new edge, from the node its first vertex went to to the
   * node of its last; a face with none closes up at one node. */
  Vector<int> arcs_of(k, 0);
  Vector<int> arc_other(k, -1);
  for (const HealArc &arc : arcs) {
    arcs_of[arc.line_a]++;
    arcs_of[arc.line_b]++;
    arc_other[arc.line_a] = arc.line_b;
    arc_other[arc.line_b] = arc.line_a;
  }
  Vector<int> node_vert(nodes.size(), 0);
  for (int i = 0; i < k; i++) {
    if (orig_node[i] < 0) {
      return refuse(cannot, __LINE__);
    }
    if (node_vert[orig_node[i]] == 0) {
      node_vert[orig_node[i]] = verts[i];
    }
  }
  for (int i = 0; i < k; i++) {
    const int p = orig_node[i], q = orig_node[(i + 1) % k];
    bool fits = (p == q) ? arcs_of[i] == 0 : arcs_of[i] == 1;
    if (fits && p != q) {
      fits = false;
      for (const HealArc &arc : arcs) {
        fits |= ELEM(i, arc.line_a, arc.line_b) &&
                ((arc.from == p && arc.to == q) || (arc.from == q && arc.to == p));
      }
    }
    if (!fits) {
      return refuse(cannot, __LINE__);
    }
  }
  for (const int v : node_vert) {
    if (v == 0) {
      return refuse(cannot, __LINE__);
    }
  }
  /* The edge between two faces around runs on from the vertex to its node, away from its other
   * end, or back toward it without passing it. */
  for (int i = 0; i < k; i++) {
    const float3 v(vert_by_id(cu, verts[i])->co);
    const CurveSheetVertex *far = vert_by_id(cu, ext_far[i]);
    if (far == nullptr) {
      return refuse(cannot, __LINE__);
    }
    const float3 f(far->co);
    const float3 d = v - f;
    if (math::dot(nodes[orig_node[i]].co - f, d) <= len_tol * math::length(d)) {
      return refuse(runs_into, __LINE__);
    }
  }

  /* What the face sweeps is the convex solid of its plane, its last position and the planes
   * around it. Nothing else of the body may be in it, and its points are out of the body when
   * the plane moved out, in it when the plane moved in. */
  float3 centre(0.0f);
  int count = 0;
  for (const int v : verts) {
    centre += float3(vert_by_id(cu, v)->co);
    count++;
  }
  for (const HealNode &node : nodes) {
    centre += node.co;
    count++;
  }
  centre /= float(count);
  Vector<float> side(k);
  for (int i = 0; i < k; i++) {
    const float s = math::dot(lines[i].plane.n, centre - lines[i].plane.o);
    if (fabsf(s) <= tol) {
      return refuse(cannot, __LINE__);
    }
    side[i] = (s < 0.0f) ? 1.0f : -1.0f;
  }
  auto strictly_inside = [&](const float3 &p, const float margin) {
    const double h = sign * double(math::dot(p - origin, n_own));
    if (h <= double(margin) || h >= t - double(margin)) {
      return false;
    }
    for (int i = 0; i < k; i++) {
      if (side[i] * math::dot(lines[i].plane.n, p - lines[i].plane.o) >= -margin) {
        return false;
      }
    }
    return true;
  };
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    for (int i = 0; curve.co != nullptr && i < curve.co_num; i++) {
      if (strictly_inside(curve_co(&curve, i), 4.0f * tol)) {
        return refuse(runs_into, __LINE__);
      }
    }
  }
  const Vector<int> body_nus = sheet_carrier_nurbs(cu);
  auto probe = [&](const float3 &p) {
    const bool in = body_contains(cu, body_nus, math::interpolate(p, centre, 0.05f));
    return (sign > 0.0) ? !in : in;
  };
  bool clear = probe(centre);
  for (const HealNode &node : nodes) {
    clear &= probe(node.co);
  }
  for (const HealArc &arc : arcs) {
    clear &= probe(math::interpolate(nodes[arc.from].co, nodes[arc.to].co, 0.5f));
  }
  if (!clear) {
    return refuse(runs_into, __LINE__);
  }
  double volume_before = 0.0;
  if (!sheet_mass_volume(cu, volume_before)) {
    return refuse(cannot, __LINE__);
  }

  /* From here the sheet changes; what it has to end at is the frame's to check. */
  const double want = volume_before + sign * swept;
  const SheetLocalResult result = sheet_local_commit(ob, [&](Curve * /*before*/, SheetLocalCheck &frame) {
    frame.name = "heal";
    frame.solid = true;
    frame.has_volume = true;
    frame.volume = want;
    frame.why = cannot;
    /* The edges the face leaves keep it as a source. */
    for (int i = 0; i < k; i++) {
      if (arcs_of[i] == 0) {
        continue;
      }
      char role = SROLE_INTERSECTION_EDGE;
      for (const CurveSheetTag &tag : cu->sheet_tags) {
        if (tag.elem_id == lines[i].coedge && tag.role != 0 &&
            !ELEM(tag.role, CU_SHEET_ROLE_FILLET, CU_SHEET_ROLE_CHAMFER))
        {
          role = char(tag.role);
          break;
        }
      }
      sheet_delta_link(cu, face_id, lines[i].coedge, SREL_MERGED, role);
    }
    /* What goes and where it goes (N3): each coedge of the face into the one across it, which stays
     * or closes up at its node; a coedge that closes up into the vertex there. */
    for (int i = 0; i < k; i++) {
      sheet_delta_link(cu, ring[i]->edge_id, lines[i].coedge, SREL_MERGED);
      if (arcs_of[i] == 0) {
        sheet_delta_link(cu, lines[i].coedge, node_vert[orig_node[i]], SREL_MERGED);
      }
    }
    sheet_kef_face(cu, face_id);
    /* A face around that closes up at a node loses its edge there. */
    Set<int> shrunk;
    for (int i = 0; i < k; i++) {
      if (arcs_of[i] != 0) {
        continue;
      }
      if (CurveSheetEdge *edge = edge_by_id(cu, lines[i].coedge)) {
        curve_release(cu, edge);
        sheet_unlink(cu, &cu->sheet_edges, edge);
        MEM_freeN(edge);
      }
      shrunk.add(lines[i].face_id);
    }
    Set<int> moved;
    for (int i = 0; i < k; i++) {
      vert_merge(cu, verts[i], node_vert[orig_node[i]]);
    }
    for (int n = 0; n < nodes.size(); n++) {
      if (CurveSheetVertex *vert = vert_by_id(cu, node_vert[n])) {
        vert_set(vert, nodes[n].co);
        moved.add(node_vert[n]);
      }
    }
    /* Every edge at a node runs to it as the meeting of its two faces: the edges between faces
     * around run on, and an edge a face around had with the deleted one is its new edge. */
    Map<int, int> other_face;
    for (int i = 0; i < k; i++) {
      if (arc_other[i] >= 0) {
        other_face.add(lines[i].coedge, lines[arc_other[i]].face_id);
      }
    }
    Set<int> written;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (!moved.contains(edge.vert_a_id) && !moved.contains(edge.vert_b_id)) {
        continue;
      }
      if (const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id)) {
        copy_v3_v3(edge.a, va->co);
      }
      if (const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id)) {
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
      if (const int *other = other_face.lookup_ptr(edge.edge_id)) {
        there = face_carrier(cu, face_by_id(cu, *other));
      }
      else if (const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id)) {
        there = face_carrier(cu, face_by_id(cu, partner->face_id));
      }
      k_write_intersection(curve, here, there, float3(ca->co), float3(cb->co));
    }
    /* The faces around reach further now: their patches grow to hold them, and each moved curve
     * gets its trace on its own patch again, as a trim. */
    Set<int> grown;
    for (const int id : across) {
      const CurveSheetFace *next = face_by_id(cu, id);
      if (next != nullptr &&
          k_cover_plane_patch(cu, next, sheet_patch_face_points(cu, next->nu_index)))
      {
        grown.add(next->nu_index);
      }
    }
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
    for (const int nu_index : grown) {
      sheet_patch_resync_sides(cu, nu_index);
    }
    for (const int id : shrunk) {
      CurveSheetFace *next = face_by_id(cu, id);
      float3 n, o;
      if (next != nullptr && face_out_plane(cu, next, n, o)) {
        face_rebuild_loops(cu, next, n);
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
    return SheetLocalResult::done();
  });
  if (!result.ok()) {
    return refuse(result.why, __LINE__);
  }
  return true;
}

/** Whether the geometric delete of `face_id` goes to #sheet_heal_planar_face. */
bool sheet_heal_is_planar(Curve *cu, const int face_id)
{
  const CurveSheetFace *face = face_by_id(cu, face_id);
  const CurveSheetCarrier *carrier = (face != nullptr) ? face_carrier(cu, face) : nullptr;
  return carrier != nullptr && carrier->kind == CU_SHEET_CARRIER_PLANE &&
         !k_face_has_role(cu, face_id, {CU_SHEET_ROLE_FILLET, CU_SHEET_ROLE_CHAMFER});
}
