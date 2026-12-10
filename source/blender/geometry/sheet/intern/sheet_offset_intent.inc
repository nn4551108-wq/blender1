/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The intent check of an offset (step 0 of the local-edit plan): a result is kept only when it
 * is the one that was asked for. #sheet_validate checks that the sheet hangs together; this
 * checks the geometry against the request:
 * - every offset face is still there and lies at the distance from where it was,
 * - every face the offset touched lies on its carrier, and the neighbors kept their surfaces,
 * - every edge of those faces lies on both its faces, inside their patches,
 * - faces away from the offset did not change.
 * One `CURVESHEET_OFFSET_INTENT` line reports the measures when the audit is on, and always
 * when the check fails.
 * Part of sheet_offset.inc; included there in the order the code runs.
 */

/**
 * Distance from `p` to the patch `nu`, with the parameters held inside the patch. With `side`
 * at 0 or 1, that parameter is held at `side_value` too: the distance to one side of the patch,
 * which a side edge (#CurveSheetEdge.side) has to lie on.
 */
static float k_patch_distance(const Nurb *nu,
                              const float3 &p,
                              const float2 *seed,
                              const float accept,
                              const int side = -1,
                              const float side_value = 0.0f)
{
  float2 uv;
  project_point(nu, p, seed, accept, uv);
  float u = uv.x;
  float v = uv.y;
  u = (nu->flagu & CU_NURB_CYCLIC) ? u - floorf(u) : std::clamp(u, 0.0f, 1.0f);
  v = (nu->flagv & CU_NURB_CYCLIC) ? v - floorf(v) : std::clamp(v, 0.0f, 1.0f);
  if (side == 0) {
    u = side_value;
  }
  else if (side == 1) {
    v = side_value;
  }
  float s[3];
  sheet_face_point(nu, u, v, s);
  return math::distance(float3(s), p);
}

/** How far the net of `nu` lies off an analytic `carrier`, or -1 when it is not analytic. */
static float k_net_off_carrier(const Nurb *nu, const CurveSheetCarrier *carrier)
{
  if (nu == nullptr || carrier == nullptr || !carrier_is_analytic(carrier)) {
    return -1.0f;
  }
  constexpr int N = 8;
  float worst = 0.0f;
  for (int j = 0; j <= N; j++) {
    for (int i = 0; i <= N; i++) {
      float p[3];
      sheet_face_point(nu, float(i) / N, float(j) / N, p);
      worst = std::max(worst, carrier_distance(carrier, float3(p)));
    }
  }
  return worst;
}

/** How far a curve lies off the carriers and off the patches of its two faces. */
struct KCurveOff {
  float carrier = 0.0f;
  float patch = 0.0f;
  /** How far the patch at the stored UV of a sample lies from the sample: the trims and the
   * mesh are drawn from those, not from a projection. */
  float pcurve = 0.0f;
  /** The face whose patch the curve is farthest from, and whether it is a side there. */
  int face_id = 0;
  bool side = false;
  /** The face where the stored UV is farthest off. */
  int pcurve_face_id = 0;
};

static KCurveOff k_curve_off(Curve *cu, const CurveSheetCurve *curve, const float accept)
{
  KCurveOff r;
  if (curve == nullptr || curve->co == nullptr || curve->co_num < 1) {
    return r;
  }
  const int stride = std::max(1, curve->co_num / 32);
  for (int slot = 0; slot < 2; slot++) {
    const CurveSheetEdge *edge = edge_by_id(cu, slot == 0 ? curve->coedge_a : curve->coedge_b);
    const CurveSheetFace *face = (edge != nullptr) ? face_by_id(cu, edge->face_id) : nullptr;
    if (face == nullptr) {
      continue;
    }
    const CurveSheetCarrier *carrier = face_carrier(cu, face);
    const Nurb *nu = nurb_at(cu, face->nu_index);
    const float *uv = curve_slot_uv(curve, slot);
    /* A side edge is the patch's own boundary: the parameter that side holds stays held. */
    int side = -1;
    float side_value = 0.0f;
    if (edge->side >= 0) {
      float u0, v0, u1, v1;
      side_uv_at(edge->side, 0.0f, u0, v0);
      side_uv_at(edge->side, 1.0f, u1, v1);
      side = (u0 == u1) ? 0 : (v0 == v1) ? 1 : -1;
      side_value = (side == 0) ? u0 : v0;
    }
    for (int i = 0; i < curve->co_num; i += stride) {
      const float3 p = curve_co(curve, i);
      if (carrier != nullptr && carrier_is_analytic(carrier)) {
        r.carrier = std::max(r.carrier, carrier_distance(carrier, p));
      }
      if (nu != nullptr && is_face_nurb(nu)) {
        const float2 seed = (uv != nullptr) ? float2(&uv[size_t(i) * 2]) : float2(0.5f);
        const float d = k_patch_distance(nu, p, &seed, accept, side, side_value);
        if (d > r.patch) {
          r.patch = d;
          r.face_id = face->face_id;
          r.side = side >= 0;
        }
        if (uv != nullptr) {
          float u = seed.x, v = seed.y;
          u = (nu->flagu & CU_NURB_CYCLIC) ? u - floorf(u) : u;
          v = (nu->flagv & CU_NURB_CYCLIC) ? v - floorf(v) : v;
          float at[3];
          sheet_face_point(nu, u, v, at);
          const float off = math::distance(float3(at), p);
          if (off > r.pcurve) {
            r.pcurve = off;
            r.pcurve_face_id = face->face_id;
          }
        }
      }
    }
  }
  return r;
}

/** The faces an offset of `faces` may change: those faces, and every face meeting them at an
 * edge or a corner. */
static Set<int> k_offset_touched(Curve *cu, const Span<int> faces)
{
  Set<int> verts;
  Set<int> touched;
  /* A whole doubly periodic face has no boundary edges, but is still explicitly moved. */
  for (const int face_id : faces) {
    touched.add(face_id);
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (faces.contains(edge.face_id)) {
      verts.add(edge.vert_a_id);
      verts.add(edge.vert_b_id);
      touched.add(edge.face_id);
      if (const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id)) {
        touched.add(partner->face_id);
      }
    }
  }
  verts.remove(0);
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (verts.contains(edge.vert_a_id) || verts.contains(edge.vert_b_id)) {
      touched.add(edge.face_id);
    }
  }
  return touched;
}

/** Whether two nets have the same control points. */
static bool k_net_same(const Nurb *a, const Nurb *b)
{
  if (a == nullptr || b == nullptr || a->pntsu != b->pntsu || a->pntsv != b->pntsv ||
      (a->bp == nullptr) != (b->bp == nullptr))
  {
    return a == b;
  }
  for (int i = 0; a->bp != nullptr && i < a->pntsu * a->pntsv; i++) {
    for (int k = 0; k < 4; k++) {
      if (fabsf(a->bp[i].vec[k] - b->bp[i].vec[k]) > 1.0e-6f * (1.0f + fabsf(a->bp[i].vec[k]))) {
        return false;
      }
    }
  }
  return true;
}

/**
 * Whether the offset that #sheet_offset_faces just wrote in place is the one it was asked for,
 * compared with the sheet `before` it. On failure `r_err` says which part is wrong; the caller
 * goes back to `before`.
 */
static bool k_offset_intent(const KOffset &ko, Curve *before, const char **r_err)
{
  Curve *cu = ko.cu;
  const float limit = ko.tol;
  /* A fitted free-form offset is held to the bound its own fit is checked with. */
  const float fit_limit = std::max(10.0f * ko.tol, 0.05f);
  const char *why = nullptr;
  int bad_id = 0;
  float distance_off = 0.0f, net_off = 0.0f, edge_off = 0.0f, patch_off = 0.0f;
  /* Every failing face or curve gets a line; the first one is the reason given. */
  /* `id` is a face; an edge failure also names its curve and whether it is a side there. */
  auto fail = [&](const char *reason,
                  const int id,
                  const float value = 0.0f,
                  const int curve_id = 0,
                  const bool side = false) {
    const CurveSheetFace *face = face_by_id(cu, id);
    const CurveSheetCarrier *carrier = (face != nullptr) ? face_carrier(cu, face) : nullptr;
    const Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
    fprintf(stderr,
            "CURVESHEET_OFFSET_INTENT_FAIL face=%d curve=%d side=%d value=%.4g moved=%d "
            "carrier=%d net=%dx%d why=\"%s\" object=\"%s\"\n",
            id,
            curve_id,
            int(side),
            value,
            int(ko.faces.contains(id)),
            carrier != nullptr ? int(carrier->kind) : -1,
            nu != nullptr ? nu->pntsu : 0,
            nu != nullptr ? nu->pntsv : 0,
            reason,
            ko.ob->id.name + 2);
    if (why == nullptr) {
      why = reason;
      bad_id = id;
    }
  };

  /* Each offset face, sampled where it was and moved by the distance, lies on what it is now. */
  for (const int face_id : ko.faces) {
    const CurveSheetFace *was = face_by_id(before, face_id);
    const CurveSheetFace *now = face_by_id(cu, face_id);
    if (was == nullptr || now == nullptr) {
      fail("An offset face is gone", face_id);
      continue;
    }
    const CurveSheetCarrier *carrier_was = face_carrier(before, was);
    const CurveSheetCarrier *carrier_now = face_carrier(cu, now);
    const Nurb *nu_was = nurb_at(before, was->nu_index);
    const Nurb *nu_now = nurb_at(cu, now->nu_index);
    if (nu_was == nullptr || nu_now == nullptr) {
      fail("An offset face is gone", face_id);
      continue;
    }
    KPlane law;
    const bool analytic = !ko.freeform && k_read_law(carrier_was, law);
    /* The snapshot was taken before a sewn sphere or torus was recognized, so it can still say
     * UNKNOWN there; the surface written now is what the offset asked for. */
    const bool round = !ko.freeform && carrier_now != nullptr &&
                       ELEM(carrier_now->kind, CU_SHEET_CARRIER_SPHERE, CU_SHEET_CARRIER_TORUS) &&
                       carrier_was != nullptr &&
                       ELEM(carrier_was->kind, carrier_now->kind, CU_SHEET_CARRIER_UNKNOWN);
    if (analytic && (carrier_now == nullptr || carrier_now->kind != carrier_was->kind)) {
      fail("The offset face lost its surface", face_id);
      continue;
    }
    if (round) {
      /* Every point of a sphere moves along its radius, every point of a torus away from the
       * tube's center circle, by what the offset worked out. The old surface is read from the old
       * patch around the center the offset kept, so this holds whether or not the snapshot knew
       * the kind: its distance from the center is the same everywhere, and the new one's is that
       * plus the move. */
      const bool torus = carrier_now->kind == CU_SHEET_CARRIER_TORUS;
      const float3 origin = d3f(carrier_now->origin);
      const float3 axis = torus ? math::normalize(d3f(carrier_now->axis)) : float3(0.0f);
      const float major = torus ? float(carrier_now->radius) : 0.0f;
      auto from_center = [&](const float3 &p) {
        if (!torus) {
          return math::distance(p, origin);
        }
        const float3 r = p - origin;
        const float h = math::dot(r, axis);
        return std::hypot(math::length(r - axis * h) - major, h);
      };
      const float moved = ko.away.lookup_default(face_id, ko.distance_of(face_id));
      float old_radius = 0.0f;
      constexpr int N = 6;
      int count = 0;
      for (int j = 0; j <= N; j++) {
        for (int i = 0; i <= N; i++) {
          float p[3];
          sheet_face_point(nu_was, float(i) / N, float(j) / N, p);
          old_radius += from_center(float3(p));
          count++;
        }
      }
      old_radius /= float(std::max(count, 1));
      const float want = old_radius + moved;
      float off = fabsf(float(torus ? carrier_now->radius2 : carrier_now->radius) - want);
      for (int j = 0; j <= N; j++) {
        for (int i = 0; i <= N; i++) {
          float p[3];
          sheet_face_point(nu_was, float(i) / N, float(j) / N, p);
          off = std::max(off, fabsf(from_center(float3(p)) - old_radius));
          sheet_face_point(nu_now, float(i) / N, float(j) / N, p);
          off = std::max(off, fabsf(from_center(float3(p)) - want));
        }
      }
      distance_off = std::max(distance_off, off);
      if (off > limit) {
        fail("The offset face is not at the distance asked for", face_id, off);
      }
      continue;
    }
    const float3 outward = (analytic && !law.cylinder) ?
                               k_outward(before, was, law.n) :
                               float3(0.0f);
    /* A cylinder or a cone moves away from its axis by what the offset worked out for it. */
    const float moved = (analytic && law.cylinder) ?
                            ko.away.lookup_default(face_id, ko.distance_of(face_id)) :
                            ko.distance_of(face_id);
    constexpr int N = 6;
    float off = 0.0f;
    for (int j = 0; j <= N; j++) {
      for (int i = 0; i <= N; i++) {
        const float s = float(i) / N, t = float(j) / N;
        float p[3], du[3], dv[3];
        if (analytic) {
          sheet_face_point(nu_was, s, t, p);
          const float3 n = law.cylinder ? k_law_axial_normal(law, float3(p)) : outward;
          off = std::max(off, carrier_distance(carrier_now, float3(p) + n * moved));
        }
        else if (face_eval(nu_was, s, t, p, du, dv)) {
          float3 n = math::cross(float3(du), float3(dv));
          if (math::length_squared(n) < 1.0e-20f) {
            continue;
          }
          n = math::normalize(n);
          const float2 seed(s, t);
          off = std::max(
              off,
              k_patch_distance(nu_now, float3(p) + n * ko.distance_of(face_id), &seed, limit));
        }
      }
    }
    distance_off = std::max(distance_off, off);
    if (off > (analytic ? limit : fit_limit)) {
      fail("The offset face is not at the distance asked for", face_id, off);
    }
  }

  /* The faces it touched lie on their carriers, the neighbors on the surfaces they had, and no
   * worse than before; the faces it did not touch are as they were. */
  const Set<int> touched = k_offset_touched(cu, ko.faces);
  for (const CurveSheetFace &now : cu->sheet_faces) {
    const CurveSheetFace *was = face_by_id(before, now.face_id);
    const Nurb *nu_now = nurb_at(cu, now.nu_index);
    const Nurb *nu_was = (was != nullptr) ? nurb_at(before, was->nu_index) : nullptr;
    const CurveSheetCarrier *carrier_now = face_carrier(cu, &now);
    const CurveSheetCarrier *carrier_was = (was != nullptr) ? face_carrier(before, was) : nullptr;
    if (!touched.contains(now.face_id)) {
      if (was == nullptr || !k_net_same(nu_was, nu_now)) {
        fail("The offset changed a face away from it", now.face_id);
      }
      continue;
    }
    const float off_now = k_net_off_carrier(nu_now, carrier_now);
    const float off_was = (nu_was != nullptr) ? k_net_off_carrier(nu_was, carrier_was) : -1.0f;
    if (off_now >= 0.0f) {
      net_off = std::max(net_off, off_now);
      if (off_now > std::max(off_was, 0.0f) + limit) {
        fail("The offset left a face off its surface", now.face_id, off_now);
      }
    }
    if (ko.faces.contains(now.face_id) || nu_was == nullptr || carrier_now == nullptr) {
      continue;
    }
    /* A neighbor keeps its surface: where its net was still lies on its carrier now. */
    if (carrier_was == nullptr || carrier_was->kind != carrier_now->kind) {
      fail("The offset changed the surface of a neighbor", now.face_id);
      continue;
    }
    const float moved = k_net_off_carrier(nu_was, carrier_now);
    if (moved >= 0.0f && moved > std::max(off_was, 0.0f) + limit) {
      fail("The offset changed the surface of a neighbor", now.face_id);
    }
  }

  /* Every edge of a touched face lies on both its faces, inside their patches. */
  Set<int> curves;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.curve_id != 0 && touched.contains(edge.face_id)) {
      curves.add(edge.curve_id);
    }
  }
  for (const int curve_id : curves) {
    const KCurveOff now = k_curve_off(cu, curve_by_id(cu, curve_id), limit);
    const KCurveOff was = k_curve_off(before, curve_by_id(before, curve_id), limit);
    edge_off = std::max(edge_off, now.carrier);
    patch_off = std::max(patch_off, now.patch);
    if (now.carrier > was.carrier + limit || now.patch > was.patch + limit) {
      fail("The offset left an edge off its faces",
           now.face_id,
           std::max(now.carrier, now.patch),
           curve_id,
           now.side);
    }
    else if (now.pcurve > was.pcurve + limit) {
      fail("The offset left the parameters of an edge off its face",
           now.pcurve_face_id,
           now.pcurve,
           curve_id);
    }
  }

  const char *audit = std::getenv("CURVESHEET_VALIDATE");
  const bool audit_on = audit != nullptr && audit[0] != '\0' && !(audit[0] == '0' && audit[1] == '\0');
  if (audit_on || why != nullptr) {
    fprintf(stderr,
            "CURVESHEET_OFFSET_INTENT ok=%d faces=%d touched=%d distance=%.3g net=%.3g "
            "edge=%.3g patch=%.3g limit=%.3g freeform=%d id=%d why=\"%s\" object=\"%s\"\n",
            int(why == nullptr),
            int(ko.faces.size()),
            int(touched.size()),
            distance_off,
            net_off,
            edge_off,
            patch_off,
            limit,
            int(ko.freeform),
            bad_id,
            why != nullptr ? why : "",
            ko.ob->id.name + 2);
  }
  if (why != nullptr) {
    *r_err = why;
    return false;
  }
  return true;
}

/**
 * The intent check of an offset that went through the Boolean (K1b): the moved faces have new
 * ids, so they are found by their surfaces. Every analytic face of the result lies on a surface
 * the body had before or on one an offset face was to land on (#KOffset::planned). A face on any
 * other surface is not the offset that was asked for.
 *
 * A planned surface may be left with no face: a boss pushed into the wall beside it, or across
 * the gap to another, ends inside that solid, and the Boolean merges the face away. That is the
 * offset asked for, and is not refused.
 */
static bool k_offset_tool_intent(const KOffset &ko, Curve *before, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ko.ob->data);
  const float limit = ko.tol;
  /* Empty is a valid Boolean result, but an offset must still leave a body to edit. */
  const char *why = BLI_listbase_is_empty(&cu->sheet_faces) ?
                        "The offset would remove the entire body" :
                        nullptr;
  int bad_id = 0;
  Vector<int> landed(ko.planned.size(), 0);
  constexpr int N = 4;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const CurveSheetCarrier *carrier = face_carrier(cu, &face);
    const Nurb *nu = nurb_at(cu, face.nu_index);
    if (carrier == nullptr || !carrier_is_analytic(carrier) || !is_face_nurb(nu)) {
      continue;
    }
    Vector<float3> samples;
    for (int j = 0; j <= N; j++) {
      for (int i = 0; i <= N; i++) {
        float p[3];
        sheet_face_point(nu, float(i) / N, float(j) / N, p);
        samples.append(float3(p));
      }
    }
    auto worst = [&](auto &&distance) {
      float off = 0.0f;
      for (const float3 &p : samples) {
        off = std::max(off, distance(p));
      }
      return off;
    };
    bool known = false;
    for (int k = 0; k < ko.planned.size(); k++) {
      if (worst([&](const float3 &p) { return k_law_distance(ko.planned[k], p); }) <= limit) {
        landed[k]++;
        known = true;
      }
    }
    for (const CurveSheetCarrier &old : before->sheet_carriers) {
      if (known) {
        break;
      }
      known = carrier_is_analytic(&old) &&
              worst([&](const float3 &p) { return carrier_distance(&old, p); }) <= limit;
    }
    if (!known && why == nullptr) {
      why = "The offset made a face on a surface it did not ask for";
      bad_id = face.face_id;
    }
  }
  int bare = 0;
  for (const int count : landed) {
    bare += int(count == 0);
  }
  const char *audit = std::getenv("CURVESHEET_VALIDATE");
  const bool audit_on = audit != nullptr && audit[0] != '\0' &&
                        !(audit[0] == '0' && audit[1] == '\0');
  if (audit_on || why != nullptr) {
    fprintf(stderr,
            "CURVESHEET_OFFSET_INTENT ok=%d via_tool=1 planned=%d bare=%d faces=%d limit=%.3g "
            "id=%d why=\"%s\" object=\"%s\"\n",
            int(why == nullptr),
            int(ko.planned.size()),
            bare,
            BLI_listbase_count(&cu->sheet_faces),
            limit,
            bad_id,
            why != nullptr ? why : "",
            ko.ob->id.name + 2);
  }
  if (why != nullptr) {
    *r_err = why;
    return false;
  }
  return true;
}
