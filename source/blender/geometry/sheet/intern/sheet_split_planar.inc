/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Splitting a body bounded by planes with a plane, as polygons (K6 of
 * memo/solid_feature_kernel_plan.md), for the contacts the Boolean split does not take: a plane
 * through edges or vertices of the body, or holding one of its faces.
 *
 * Each half is every face clipped to its side of the plane, a vertex on the plane counting on both
 * sides, and a cap: the boundary the clipped faces leave open, which all lies on the plane. A face
 * in the plane belongs to neither half; the cap of the half it bounded covers it, so the step of
 * an L cut at its own plane comes out as one face with the section under the upright. Points where
 * an edge crosses the plane are found once per edge, from its two vertices in a fixed order, so the
 * two faces on the edge get the same point. A half's corner that only one edge passes straight
 * through, as the step leaves on the faces it bounded, goes.
 * So far each face crosses the plane at most twice and each half is one solid with a cap of one
 * loop; anything else is left to the Boolean's answer.
 * Part of sheet_kernel.inc; included before the split, which calls it.
 */

/** A vertex of a half: a vertex of the body (its id), or where the edge between the body's
 * vertices a < b crosses the plane (-(a << 32 | b)). */
using SplitKey = int64_t;

static SplitKey split_crossing(int a, int b)
{
  if (a > b) {
    std::swap(a, b);
  }
  return -((int64_t(a) << 32) | int64_t(uint32_t(b)));
}

/** A polygon of a half: its corners, the face of the body it comes from (0 for the cap), and
 * whether the plane cut that face. */
struct SplitPolygon {
  Vector<SplitKey> keys;
  int source = 0;
  bool cut = false;
  double3 n{0.0, 0.0, 1.0};
};

/** Drop repeated corners and the spikes where the boundary runs out along a line and back. */
static void split_tidy(Vector<SplitKey> &keys, const Map<SplitKey, double3> &at, const double tol)
{
  bool changed = true;
  while (changed && keys.size() >= 3) {
    changed = false;
    for (int i = 0; i < keys.size(); i++) {
      const int m = int(keys.size());
      const SplitKey prev = keys[(i + m - 1) % m];
      const SplitKey next = keys[(i + 1) % m];
      if (keys[i] == next) {
        keys.remove(i);
        changed = true;
        break;
      }
      const double3 d0 = at.lookup(keys[i]) - at.lookup(prev);
      const double3 d1 = at.lookup(next) - at.lookup(keys[i]);
      if (prev == next || (math::length(math::cross(d0, d1)) <= tol * (math::length(d0) +
                                                                        math::length(d1)) &&
                           math::dot(d0, d1) < 0.0))
      {
        keys.remove(i);
        changed = true;
        break;
      }
    }
  }
}

/** Twice the area of `keys` along `n`. */
static double split_area(const Span<SplitKey> keys, const Map<SplitKey, double3> &at, const double3 &n)
{
  double3 sum(0.0);
  for (int i = 0; i < keys.size(); i++) {
    sum += math::cross(at.lookup(keys[i]), at.lookup(keys[(i + 1) % keys.size()]));
  }
  return math::dot(sum, n);
}

/**
 * The half of `body` on side `side` (+1: where the plane's normal points) of the plane
 * `n . x = d`, as polygons over `at`. False when it is not one this reads.
 */
static bool split_half(const Span<ShellPolygon> body,
                       const Span<Vector<int>> corner_of,
                       const Map<int, double> &dist,
                       const Map<int, double3> &pos,
                       const double3 &n,
                       const int side,
                       const double tol,
                       Map<SplitKey, double3> &at,
                       Vector<SplitPolygon> &r_half)
{
  r_half.clear();
  for (int f = 0; f < body.size(); f++) {
    const Span<int> corners = corner_of[f];
    const int count = int(corners.size());
    bool all_on = true;
    for (const int v : corners) {
      all_on &= fabs(dist.lookup(v)) <= tol;
    }
    if (all_on) {
      continue;
    }
    SplitPolygon poly;
    poly.source = body[f].face_id;
    poly.n = body[f].n;
    int crossings = 0;
    bool dropped = false;
    for (int i = 0; i < count; i++) {
      const int v = corners[i];
      const int w = corners[(i + 1) % count];
      const double sv = side * dist.lookup(v);
      const double sw = side * dist.lookup(w);
      if (sv >= -tol) {
        poly.keys.append(v);
        at.add(v, pos.lookup(v));
      }
      else {
        dropped = true;
      }
      if ((sv > tol && sw < -tol) || (sv < -tol && sw > tol)) {
        const int a = std::min(v, w), b = std::max(v, w);
        const double t = dist.lookup(a) / (dist.lookup(a) - dist.lookup(b));
        const SplitKey key = split_crossing(a, b);
        at.add(key, pos.lookup(a) + (pos.lookup(b) - pos.lookup(a)) * t);
        poly.keys.append(key);
        crossings++;
      }
    }
    if (crossings > 2) {
      return false;
    }
    poly.cut = dropped;
    split_tidy(poly.keys, at, tol);
    if (poly.keys.size() < 3 || split_area(poly.keys, at, poly.n) <= tol * tol) {
      continue;
    }
    r_half.append(std::move(poly));
  }
  /* The cap: the edges no other polygon of the half runs back along, turned round, all on the
   * plane, in one loop. */
  Set<std::pair<SplitKey, SplitKey>> directed;
  for (const SplitPolygon &poly : r_half) {
    for (int i = 0; i < poly.keys.size(); i++) {
      directed.add({poly.keys[i], poly.keys[(i + 1) % poly.keys.size()]});
    }
  }
  Map<SplitKey, SplitKey> next;
  for (const std::pair<SplitKey, SplitKey> &e : directed) {
    if (directed.contains({e.second, e.first})) {
      continue;
    }
    if (!next.add(e.second, e.first)) {
      return false;
    }
  }
  if (next.is_empty()) {
    return false;
  }
  SplitPolygon cap;
  cap.n = n * double(-side);
  const SplitKey first = *next.keys().begin();
  SplitKey key = first;
  do {
    cap.keys.append(key);
    const SplitKey *to = next.lookup_ptr(key);
    if (to == nullptr || cap.keys.size() > next.size()) {
      return false;
    }
    key = *to;
  } while (key != first);
  if (cap.keys.size() != next.size()) {
    return false;
  }
  for (const SplitKey k : cap.keys) {
    if (fabs(math::dot(n, at.lookup(k)) - math::dot(n, at.lookup(first))) > tol) {
      return false;
    }
  }
  split_tidy(cap.keys, at, tol);
  if (cap.keys.size() < 3 || split_area(cap.keys, at, cap.n) <= tol * tol) {
    return false;
  }
  r_half.append(std::move(cap));
  /* A corner two polygons share and both pass straight through goes from both. */
  bool removed = true;
  while (removed) {
    removed = false;
    Map<SplitKey, int> uses;
    for (const SplitPolygon &poly : r_half) {
      for (const SplitKey k : poly.keys) {
        uses.lookup_or_add(k, 0)++;
      }
    }
    for (const auto item : uses.items()) {
      if (item.value != 2) {
        continue;
      }
      bool straight = true;
      for (const SplitPolygon &poly : r_half) {
        const int i = poly.keys.first_index_of_try(item.key);
        if (i < 0) {
          continue;
        }
        const int m = int(poly.keys.size());
        const double3 d0 = at.lookup(poly.keys[i]) - at.lookup(poly.keys[(i + m - 1) % m]);
        const double3 d1 = at.lookup(poly.keys[(i + 1) % m]) - at.lookup(poly.keys[i]);
        straight &= m > 3 &&
                    math::length(math::cross(d0, d1)) <=
                        tol * (math::length(d0) + math::length(d1)) &&
                    math::dot(d0, d1) > 0.0;
      }
      if (!straight) {
        continue;
      }
      for (SplitPolygon &poly : r_half) {
        const int i = poly.keys.first_index_of_try(item.key);
        if (i >= 0) {
          poly.keys.remove(i);
        }
      }
      removed = true;
      break;
    }
  }
  return true;
}

/** Make the sheet of `ob` the polygons `half` over `at`: its faces go, the polygons come in as
 * faces sewn to each other, each linked to the face it comes from. */
static bool split_build(Object *ob,
                        const Span<SplitPolygon> half,
                        const Map<SplitKey, double3> &at,
                        const float tol)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<int> old_faces;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    old_faces.append(face.face_id);
  }
  for (const int id : old_faces) {
    sheet_kef_face(cu, id);
  }
  drop_faceless_nurbes(ob);
  cu = id_cast<Curve *>(ob->data);
  for (CurveSheetVertex &vert : listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable()) {
    sheet_unlink(cu, &cu->sheet_verts, &vert);
    MEM_freeN(&vert);
  }
  const int first_nu = BLI_listbase_count(&cu->nurb);
  Vector<std::pair<float3, float3>> planes;
  Vector<float3> exact;
  for (const SplitPolygon &poly : half) {
    Vector<double3> co;
    for (const SplitKey k : poly.keys) {
      co.append(at.lookup(k));
      exact.append(shell_f3(at.lookup(k)));
    }
    Nurb *nu = shell_polygon_nurb(co, poly.n);
    if (nu == nullptr) {
      return false;
    }
    BLI_addtail(&cu->nurb, nu);
    planes.append({shell_f3(co[0]), shell_f3(poly.n)});
  }
  const Vector<int> made = shell_faces_settle(ob, first_nu, planes, exact, tol);
  cu = id_cast<Curve *>(ob->data);
  for (int i = 0; i < half.size(); i++) {
    if (half[i].source != 0 && made[i] != 0) {
      sheet_delta_link(cu, half[i].source, made[i], half[i].cut ? SREL_SPLIT : SREL_MODIFIED);
    }
  }
  return true;
}

/**
 * The splitting plane of the cut block `block` a split step keeps: the plane of the block's face
 * nearest the middle of `host`, its normal out of the block, the side that stays in the host.
 */
static bool split_plane_of_block(Object *block, Object *host, float3 &r_origin, float3 &r_normal)
{
  Curve *bcu = id_cast<Curve *>(block->data);
  Curve *hcu = id_cast<Curve *>(host->data);
  float3 middle(0.0f);
  int count = 0;
  for (const CurveSheetVertex &vert : hcu->sheet_verts) {
    middle += float3(vert.co);
    count++;
  }
  if (count == 0) {
    return false;
  }
  middle /= float(count);
  /* The block is a box of flat patches, read straight from their nets: its faces need not have
   * carriers. Out of the block is away from its middle. */
  float3 centre(0.0f);
  int points = 0;
  for (const Nurb &nu : bcu->nurb) {
    for (int i = 0; is_face_nurb(&nu) && i < nu.pntsu * nu.pntsv; i++) {
      centre += float3(nu.bp[i].vec);
      points++;
    }
  }
  if (points == 0) {
    return false;
  }
  centre /= float(points);
  float best = 1.0e30f;
  bool found = false;
  for (const Nurb &nu : bcu->nurb) {
    if (!is_face_nurb(&nu) || nu.pntsu < 2 || nu.pntsv < 2) {
      continue;
    }
    const float3 o(nu.bp[0].vec);
    float3 n = math::cross(float3(nu.bp[1].vec) - o, float3(nu.bp[nu.pntsu].vec) - o);
    if (math::length_squared(n) < 1.0e-20f) {
      continue;
    }
    n = math::normalize(n);
    if (math::dot(n, o - centre) < 0.0f) {
      n = -n;
    }
    const float d = fabsf(math::dot(n, middle - o));
    if (d < best) {
      best = d;
      r_origin = o;
      r_normal = n;
      found = true;
    }
  }
  return found;
}

/**
 * Split the body of `ob`, bounded by planes, with the plane through `origin` along `normal`: the
 * side the normal points to stays in `ob`, the other side goes into `inner`, a copy of `ob`. Each
 * half has to be one closed solid and the two to make up the body's volume. 1 done, 0 not a body
 * or a contact this reads (both as they were), -1 it was and the split did not close.
 */
int sheet_split_planar(Object *ob,
                              Object *inner,
                              const float3 &origin,
                              const float3 &normal,
                              const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const double tol = std::max(double(sheet_tol_of(cu)), 1.0e-4);
  const bool why = std::getenv("SHEET_SPLIT_WHY") != nullptr;
  Vector<ShellPolygon> body;
  Vector<Vector<int>> corner_of;
  const char *unused = nullptr;
  if (!shell_read_body(cu, body, corner_of, &unused)) {
    if (why) {
      fprintf(stderr, "SHEET_SPLIT_WHY not read: %s\n", unused ? unused : "");
    }
    return 0;
  }
  const double3 n = math::normalize(shell_d3(normal));
  const double offset = math::dot(n, shell_d3(origin));
  Map<int, double> dist;
  Map<int, double3> pos;
  bool below = false, above = false;
  for (int f = 0; f < body.size(); f++) {
    for (int i = 0; i < corner_of[f].size(); i++) {
      const int v = corner_of[f][i];
      pos.add(v, body[f].co[i]);
      const double d = math::dot(n, body[f].co[i]) - offset;
      dist.add(v, d);
      below |= d < -tol;
      above |= d > tol;
    }
  }
  if (!below || !above) {
    *r_err = "The plane does not cut through the body";
    return -1;
  }
  Map<SplitKey, double3> at;
  Vector<SplitPolygon> half[2];
  if (!split_half(body, corner_of, dist, pos, n, +1, tol, at, half[0]) ||
      !split_half(body, corner_of, dist, pos, n, -1, tol, at, half[1]))
  {
    if (why) {
      fprintf(stderr, "SHEET_SPLIT_WHY a half is not one this reads\n");
    }
    return 0;
  }
  /* Every corner on the plane where a crossing is: on it exactly. */
  for (auto item : at.items()) {
    if (item.key < 0) {
      item.value -= n * (math::dot(n, item.value) - offset);
    }
  }
  double before = 0.0;
  if (!sheet_mass_volume(cu, before)) {
    return 0;
  }
  /* The frame holds `ob`; `inner` is a copy the caller drops when the split does not stand. */
  const SheetLocalResult result = sheet_local_commit(ob, [&](Curve * /*before*/, SheetLocalCheck &frame) {
    frame.name = "split";
    for (int s = 0; s < 2; s++) {
      Object *target = (s == 0) ? ob : inner;
      if (!split_build(target, half[s], at, float(tol))) {
        return SheetLocalResult::failed("Split could not build a half");
      }
    }
    SheetLocalCheck each;
    each.name = "split";
    each.solid = true;
    each.why = "A half of the split did not close";
    double vol[2] = {0.0, 0.0};
    for (int s = 0; s < 2; s++) {
      Object *target = (s == 0) ? ob : inner;
      const SheetLocalResult closed = sheet_local_verify(target, each, nullptr);
      if (!closed.ok()) {
        return closed;
      }
      if (!sheet_mass_volume(id_cast<Curve *>(target->data), vol[s]) || !(vol[s] > 0.0)) {
        return SheetLocalResult::failed(each.why);
      }
    }
    if (fabs(vol[0] + vol[1] - before) > 1.0e-6 * std::max(1.0, fabs(before))) {
      if (why) {
        fprintf(stderr,
                "SHEET_SPLIT_WHY before=%.9g halves=%.9g+%.9g\n",
                before,
                vol[0],
                vol[1]);
      }
      return SheetLocalResult::failed("The halves of the split do not make up the body");
    }
    return SheetLocalResult::done();
  });
  if (!result.ok()) {
    *r_err = result.why;
    return -1;
  }
  return 1;
}
