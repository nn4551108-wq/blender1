/* SPDX-FileCopyrightText: 2026 Blender Authors
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** Read-only topology audit for committed CurveSheet states. */
static float sheet_validate_edge_tolerance(const Curve *cu, const CurveSheetEdge *edge)
{
  return std::max(2.0e-5f, edge->tolerance > 0.0f ? edge->tolerance : sheet_tol_of(cu));
}

static bool sheet_validate_periodic_seam_equivalent(Curve *cu,
                                                    const int vert_a_id,
                                                    const int vert_b_id)
{
  struct EndpointUV {
    const Nurb *nurb;
    float2 uv;
  };
  Vector<EndpointUV> uv_a;
  Vector<EndpointUV> uv_b;
  auto append_uvs = [&](const int vert_id, Vector<EndpointUV> &r_uvs) {
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      const bool at_start = edge.vert_a_id == vert_id;
      const bool at_end = edge.vert_b_id == vert_id;
      if (!at_start && !at_end) {
        continue;
      }
      const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      const Nurb *nu = nurb_at(cu, edge.nu_index);
      const int slot = curve != nullptr ? curve_slot_of(curve, edge.edge_id) : -1;
      const float *uv = (curve != nullptr && slot >= 0) ? curve_slot_uv(curve, slot) : nullptr;
      if (curve == nullptr || curve->co_num < 2 || nu == nullptr || uv == nullptr) {
        continue;
      }
      const bool use_last = at_start ? edge.reversed != 0 : edge.reversed == 0;
      const int sample = use_last ? curve->co_num - 1 : 0;
      r_uvs.append({nu, float2(uv[size_t(sample) * 2], uv[size_t(sample) * 2 + 1])});
    }
  };
  append_uvs(vert_a_id, uv_a);
  append_uvs(vert_b_id, uv_b);
  constexpr float uv_tol = 2.0e-4f;
  for (const EndpointUV &a : uv_a) {
    for (const EndpointUV &b : uv_b) {
      if (a.nurb != b.nurb) {
        continue;
      }
      bool equivalent = true;
      bool differs_by_period = false;
      for (int axis = 0; axis < 2; axis++) {
        const char cyclic_flag = axis == 0 ? a.nurb->flagu : a.nurb->flagv;
        const float delta = a.uv[axis] - b.uv[axis];
        if (cyclic_flag & CU_NURB_CYCLIC) {
          const float period_delta = roundf(delta);
          equivalent &= std::fabs(delta - period_delta) <= uv_tol;
          differs_by_period |= std::fabs(period_delta) >= 1.0f;
        }
        else {
          equivalent &= std::fabs(delta) <= uv_tol;
        }
      }
      if (equivalent && differs_by_period) {
        return true;
      }
    }
  }
  return false;
}

/* A closed curve can legitimately have one seam vertex per supporting face.
 * This happens when a fillet or a periodic carrier keeps the two coedges' seam
 * identities instead of merging them.  It is only an exemption when both
 * coedges are closed uses of the same reciprocal curve and both vertex
 * coordinates are actually at that curve's closed endpoint.  In particular,
 * a stale intersection curve whose endpoint is away from its vertex remains a
 * real validation error. */
static bool sheet_validate_closed_partner_seam(Curve *cu,
                                               const CurveSheetEdge *edge,
                                               const CurveSheetEdge *partner,
                                               const CurveSheetCurve *curve)
{
  if (cu == nullptr || edge == nullptr || partner == nullptr || curve == nullptr ||
      edge->vert_a_id != edge->vert_b_id || partner->vert_a_id != partner->vert_b_id ||
      edge->vert_a_id == partner->vert_a_id || edge->curve_id == 0 ||
      partner->curve_id != edge->curve_id || partner->partner_edge_id != edge->edge_id ||
      edge->partner_edge_id != partner->edge_id || edge->face_id == partner->face_id ||
      curve->co_num < 2 || curve->vert_a_id == 0 || curve->vert_a_id != curve->vert_b_id ||
      curve_slot_of(curve, edge->edge_id) < 0 || curve_slot_of(curve, partner->edge_id) < 0 ||
      (curve->flag & CU_SHEET_CURVE_CLOSED) == 0)
  {
    return false;
  }
  const CurveSheetVertex *va = vert_by_id(cu, edge->vert_a_id);
  const CurveSheetVertex *vb = vert_by_id(cu, partner->vert_a_id);
  if (va == nullptr || vb == nullptr || curve->co == nullptr) {
    return false;
  }
  const float tol = std::max({sheet_validate_edge_tolerance(cu, edge),
                              sheet_validate_edge_tolerance(cu, partner),
                              curve->tolerance});
  const float3 c0 = curve_co(curve, 0);
  const float3 c1 = curve_co(curve, curve->co_num - 1);
  const auto near_closed_endpoint = [&](const CurveSheetVertex *vert) {
    return math::distance(float3(vert->co), c0) <= tol &&
           math::distance(float3(vert->co), c1) <= tol;
  };
  return near_closed_endpoint(va) && near_closed_endpoint(vb);
}

static bool sheet_validate_closed_partner_vertex_pair(Curve *cu,
                                                      const int vert_a_id,
                                                      const int vert_b_id)
{
  if (cu == nullptr || vert_a_id == vert_b_id) {
    return false;
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id == 0 || edge.vert_a_id != edge.vert_b_id ||
        (edge.vert_a_id != vert_a_id && edge.vert_a_id != vert_b_id))
    {
      continue;
    }
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    if (partner == nullptr ||
        (partner->vert_a_id != vert_a_id && partner->vert_a_id != vert_b_id) ||
        partner->vert_a_id == edge.vert_a_id)
    {
      continue;
    }
    if (sheet_validate_closed_partner_seam(cu, &edge, partner, curve)) {
      return true;
    }
  }
  return false;
}

/* These are raw topology signatures, not a genus test. Faces may be annuli or
 * contain holes, and periodic carriers can keep distinct seam vertex IDs, so
 * V - E + F need not be the Euler characteristic of a disk-face cell complex. */
static int sheet_validate_shell_signatures(Object *ob, Curve *cu, const char *stage)
{
  struct ShellSignature {
    int faces, loops, curves, edges, vertices, boundary_cycles;
    int carriers[7] = {};
    int curve_kinds[5] = {};
  };
  Vector<ShellSignature> signatures;
  Set<int> visited;
  for (const CurveSheetFace &seed : cu->sheet_faces) {
    if (visited.contains(seed.face_id)) {
      continue;
    }
    Set<int> faces;
    Vector<int> pending;
    pending.append(seed.face_id);
    while (!pending.is_empty()) {
      const int face_id = pending.pop_last();
      if (!visited.add(face_id)) {
        continue;
      }
      faces.add(face_id);
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.face_id != face_id) {
          continue;
        }
        const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
        if (partner != nullptr && face_by_id(cu, partner->face_id) != nullptr &&
            !visited.contains(partner->face_id))
        {
          pending.append(partner->face_id);
        }
      }
    }
    Set<int> curves, edges, verts;
    ShellSignature sig{};
    sig.faces = int(faces.size());
    for (const CurveSheetFace &face : cu->sheet_faces) {
      if (!faces.contains(face.face_id)) {
        continue;
      }
      sig.boundary_cycles += face_cycles(cu, face.face_id);
      const CurveSheetCarrier *carrier = face_carrier(cu, &face);
      const int kind = carrier != nullptr ? carrier->kind : CU_SHEET_CARRIER_UNKNOWN;
      if (kind >= 0 && kind < 7) {
        sig.carriers[kind]++;
      }
    }
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      sig.loops += faces.contains(loop.face_id);
    }
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (!faces.contains(edge.face_id)) {
        continue;
      }
      if (edge.vert_a_id != 0) {
        verts.add(edge.vert_a_id);
      }
      if (edge.vert_b_id != 0) {
        verts.add(edge.vert_b_id);
      }
      edges.add(edge.partner_edge_id != 0 ? std::min(edge.edge_id, edge.partner_edge_id) :
                                            edge.edge_id);
      const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
      if (curve != nullptr && curves.add(curve->curve_id) && curve->curve_kind >= 0 &&
          curve->curve_kind < 5)
      {
        sig.curve_kinds[curve->curve_kind]++;
      }
    }
    sig.vertices = int(verts.size());
    sig.edges = int(edges.size());
    sig.curves = int(curves.size());
    signatures.append(sig);
  }
  std::sort(
      signatures.begin(), signatures.end(), [](const ShellSignature &a, const ShellSignature &b) {
        const int counts_a[] = {
            a.faces, a.loops, a.curves, a.edges, a.vertices, a.boundary_cycles};
        const int counts_b[] = {
            b.faces, b.loops, b.curves, b.edges, b.vertices, b.boundary_cycles};
        for (int i = 0; i < 6; i++) {
          if (counts_a[i] != counts_b[i]) {
            return counts_a[i] < counts_b[i];
          }
        }
        for (int i = 0; i < 7; i++) {
          if (a.carriers[i] != b.carriers[i]) {
            return a.carriers[i] < b.carriers[i];
          }
        }
        return std::lexicographical_compare(
            a.curve_kinds, a.curve_kinds + 5, b.curve_kinds, b.curve_kinds + 5);
      });
  for (const int i : signatures.index_range()) {
    const ShellSignature &s = signatures[i];
    fprintf(stderr,
            "CURVESHEET_VALIDATE_SHELL stage=%s shell=%d F=%d L=%d C=%d E=%d V=%d chi_raw=%d "
            "boundary_cycles=%d carriers(U,P,Cy,Co,S,T,N)=%d,%d,%d,%d,%d,%d,%d "
            "curves(U,L,C,N,I)=%d,%d,%d,%d,%d object=\"%s\"\n",
            stage,
            i,
            s.faces,
            s.loops,
            s.curves,
            s.edges,
            s.vertices,
            s.vertices - s.edges + s.faces,
            s.boundary_cycles,
            s.carriers[0],
            s.carriers[1],
            s.carriers[2],
            s.carriers[3],
            s.carriers[4],
            s.carriers[5],
            s.carriers[6],
            s.curve_kinds[0],
            s.curve_kinds[1],
            s.curve_kinds[2],
            s.curve_kinds[3],
            s.curve_kinds[4],
            ob->id.name + 2);
  }
  return int(signatures.size());
}

bool sheet_validate(Object *ob, const char *stage)
{
  SheetKernelState &state = sheet_state();
  /* Every sheet commit and rollback ends here: a shown seam table measures the result. */
  state.seam_dirty = true;
  /* A stage is also where the epoch of the topology delta closes. A replay check only reads. */
  const bool force = state.validate_force;
  if (!force) {
    sheet_delta_stage(ob, stage);
  }
  const char *enabled = std::getenv("CURVESHEET_VALIDATE");
  const bool enabled_off = enabled == nullptr || enabled[0] == '\0' ||
                           (enabled[0] == '0' && enabled[1] == '\0');
  if (!force && enabled_off) {
    return true;
  }
  if (ob == nullptr || ob->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  int failures = 0;
  int suppressed = 0;
  /* A bad commit can leave thousands of overlapping vertices, one line per pair. Print the
   * first few and count the rest, so the log stays readable and the run stays fast. */
  constexpr int max_printed = 20;
  auto fail = [&](const char *kind,
                  const int id,
                  const float residual = 0.0f,
                  const CurveSheetEdge *edge = nullptr,
                  const int face_id = 0,
                  const int loop_id = 0,
                  const int curve_id = 0,
                  const int other_id = 0) {
    failures++;
    if (failures > max_printed) {
      suppressed++;
      return;
    }
    fprintf(stderr,
            "CURVESHEET_VALIDATE_FAIL stage=%s kind=%s id=%d residual=%.9g "
            "face=%d loop=%d edge=%d curve=%d va=%d vb=%d partner=%d related=%d object=\"%s\"\n",
            stage,
            kind,
            id,
            residual,
            edge != nullptr ? edge->face_id : face_id,
            edge != nullptr ? edge->loop_id : loop_id,
            edge != nullptr ? edge->edge_id : 0,
            edge != nullptr ? edge->curve_id : curve_id,
            edge != nullptr ? edge->vert_a_id : 0,
            edge != nullptr ? edge->vert_b_id : 0,
            edge != nullptr ? edge->partner_edge_id : 0,
            other_id,
            ob->id.name + 2);
  };
  const float tol = sheet_tol_of(cu);
  const float sample_tol = sheet_sample_tol(cu);
  int checked_loops = 0;
  int checked_pcurve_samples = 0;
  int checked_trim_loops = 0;
  int checked_trim_points = 0;

  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    checked_loops++;
    Vector<CurveSheetEdge *> edges;
    for (CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.face_id == loop.face_id && edge.loop_id == loop.loop_id) {
        edges.append(&edge);
      }
    }
    std::stable_sort(
        edges.begin(), edges.end(), [](const CurveSheetEdge *a, const CurveSheetEdge *b) {
          return a->loop_order < b->loop_order;
        });
    if (edges.is_empty()) {
      const CurveSheetFace *face = face_by_id(cu, loop.face_id);
      const Nurb *nu = face ? nurb_at(cu, face->nu_index) : nullptr;
      bool whole_periodic = cu->sheet_kind == CU_SHEET_KIND_SOLID &&
                            loop.kind == CU_SHEET_LOOP_OUTER && is_face_nurb(nu) &&
                            (nu->flagu & CU_NURB_CYCLIC) && (nu->flagv & CU_NURB_CYCLIC) &&
                            BLI_listbase_is_empty(&nu->trims);
      for (const CurveSheetLoop &other : cu->sheet_loops) {
        whole_periodic &= other.face_id != loop.face_id || other.loop_id == loop.loop_id;
      }
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        whole_periodic &= edge.face_id != loop.face_id;
      }
      /* The natural outer domain of a whole doubly periodic patch (a torus) has no
       * boundary coedges. An empty hole or an empty loop on a trimmed face is still invalid. */
      if (whole_periodic) {
        continue;
      }
      fail("empty-loop", loop.loop_id, 0.0f, nullptr, loop.face_id, loop.loop_id);
      continue;
    }
    const Nurb *nu = nurb_at(cu, edges.first()->nu_index);
    const bool periodic = nu != nullptr && ((nu->flagu | nu->flagv) & CU_NURB_CYCLIC) != 0;
    int cycle_start = 0;
    for (int i = 0; i < edges.size(); i++) {
      const CurveSheetEdge *a = edges[i];
      const CurveSheetEdge *b = edges[(i + 1) % edges.size()];
      /* sheet_order_loops stores a periodic face's disconnected rims consecutively.
       * A rim may contain several coedges after a cut. Check that each entire cycle
       * closes, rather than only accepting rims made from one closed curve each. */
      const bool closes_cycle = a->vert_b_id == edges[cycle_start]->vert_a_id;
      const bool last = i + 1 == edges.size();
      if (a->face_id != loop.face_id || b->face_id != loop.face_id || a->vert_a_id == 0 ||
          a->vert_b_id == 0 ||
          (last ? !closes_cycle : (a->vert_b_id != b->vert_a_id && !(periodic && closes_cycle))))
      {
        fail("loop-closure", loop.loop_id, 0.0f, a, 0, 0, 0, b->edge_id);
        break;
      }
      if (periodic && closes_cycle) {
        cycle_start = i + 1;
      }
    }
  }

  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    auto fail_edge = [&](const char *kind, const int id, const float residual = 0.0f) {
      fail(kind, id, residual, &edge);
    };
    const CurveSheetEdge *partner = edge_by_id(cu, edge.partner_edge_id);
    const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    const CurveSheetVertex *va = vert_by_id(cu, edge.vert_a_id);
    const CurveSheetVertex *vb = vert_by_id(cu, edge.vert_b_id);
    const float edge_tol = sheet_validate_edge_tolerance(cu, &edge);
    const bool closed_partner_seam = sheet_validate_closed_partner_seam(cu, &edge, partner, curve);
    if (partner == nullptr) {
      const bool collapsed_pole = curve != nullptr && curve->co != nullptr && curve->co_num >= 2 &&
                                  curve_length(curve) <= tol * 0.5f && edge.vert_a_id != 0 &&
                                  edge.vert_a_id == edge.vert_b_id;
      if (edge.partner_edge_id != 0 || (cu->sheet_kind == CU_SHEET_KIND_SOLID && !collapsed_pole))
      {
        fail_edge("missing-partner", edge.edge_id);
      }
    }
    else if (partner->partner_edge_id != edge.edge_id || edge.curve_id == 0 ||
             partner->curve_id != edge.curve_id ||
             (partner->face_id == edge.face_id && !sheet_same_face_seam(cu, &edge, partner)) ||
             ((!closed_partner_seam) &&
              (edge.vert_a_id != partner->vert_b_id || edge.vert_b_id != partner->vert_a_id)))
    {
      fail_edge("partner-relation", edge.edge_id);
    }
    if (partner != nullptr && edge.vert_a_id == edge.vert_b_id &&
        partner->vert_a_id == partner->vert_b_id && edge.reversed == partner->reversed &&
        curve != nullptr && curve->co != nullptr && curve_length(curve) > tol * 0.5f)
    {
      fail_edge("closed-curve-direction", edge.edge_id);
    }
    if (va == nullptr || vb == nullptr) {
      fail_edge("missing-vertex", edge.edge_id);
    }
    else {
      const float da = len_v3v3(edge.a, va->co);
      const float db = len_v3v3(edge.b, vb->co);
      if (da > edge_tol || db > edge_tol) {
        fail_edge("coedge-vertex-position", edge.edge_id, std::max(da, db));
      }
    }
    if (curve == nullptr) {
      fail_edge("missing-curve", edge.edge_id);
      continue;
    }
    const int slot = curve_slot_of(curve, edge.edge_id);
    if (slot < 0 || curve->co == nullptr || curve->co_num < 2) {
      fail_edge("curve-coedge-slot", edge.edge_id);
      continue;
    }
    const int curve_start = edge.reversed ? curve->vert_b_id : curve->vert_a_id;
    const int curve_end = edge.reversed ? curve->vert_a_id : curve->vert_b_id;
    if (!closed_partner_seam && (curve_start != edge.vert_a_id || curve_end != edge.vert_b_id)) {
      fail_edge("curve-vertex-order", edge.edge_id);
    }
    if (va != nullptr && vb != nullptr) {
      const float3 first = curve_co(curve, edge.reversed ? curve->co_num - 1 : 0);
      const float3 last = curve_co(curve, edge.reversed ? 0 : curve->co_num - 1);
      const float da = math::distance(first, float3(va->co));
      const float db = math::distance(last, float3(vb->co));
      if (da > edge_tol || db > edge_tol) {
        fail_edge("curve-vertex-position", edge.edge_id, std::max(da, db));
      }
    }
    const float *uv = curve_slot_uv(curve, slot);
    Nurb *nu = nurb_at(cu, edge.nu_index);
    if (uv == nullptr || nu == nullptr || !is_face_nurb(nu)) {
      fail_edge("missing-pcurve", edge.edge_id);
      continue;
    }
    const float surface_tol = std::max({edge_tol, curve->tolerance, sample_tol * 4.0f});
    float max_surface_error = 0.0f;
    for (int i = 0; i < curve->co_num; i++) {
      checked_pcurve_samples++;
      const int ci = i;
      float u = uv[size_t(ci) * 2];
      float v = uv[size_t(ci) * 2 + 1];
      constexpr float uv_domain_tol = 2.0e-4f;
      if (((nu->flagu & CU_NURB_CYCLIC) == 0 &&
           (u < -uv_domain_tol || u > 1.0f + uv_domain_tol)) ||
          ((nu->flagv & CU_NURB_CYCLIC) == 0 && (v < -uv_domain_tol || v > 1.0f + uv_domain_tol)))
      {
        fail_edge("pcurve-uv-domain", edge.edge_id, std::max(std::fabs(u), std::fabs(v)));
      }
      if (nu->flagu & CU_NURB_CYCLIC) {
        u -= floorf(u);
      }
      if (nu->flagv & CU_NURB_CYCLIC) {
        v -= floorf(v);
      }
      float surface[3];
      sheet_face_point(nu, u, v, surface);
      max_surface_error = std::max(max_surface_error,
                                   len_v3v3(surface, &curve->co[size_t(i) * 3]));
    }
    if (max_surface_error > surface_tol) {
      fail_edge("pcurve-surface-residual", edge.edge_id, max_surface_error);
    }
  }

  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    for (const int edge_id : {curve.coedge_a, curve.coedge_b}) {
      if (edge_id == 0) {
        continue;
      }
      const CurveSheetEdge *edge = edge_by_id(cu, edge_id);
      if (edge == nullptr || edge->curve_id != curve.curve_id ||
          curve_slot_of(&curve, edge_id) < 0)
      {
        fail("curve-coedge-reciprocity", curve.curve_id, 0.0f, edge, 0, 0, curve.curve_id);
        break;
      }
    }
  }

  Vector<const CurveSheetVertex *> used_verts;
  Vector<float> used_vert_tolerances;
  const float identity_tolerance = sheet_vertex_identity_tol(cu);
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    bool used = false;
    float local_tol = vert.tol > 0.0 ? float(vert.tol) : tol;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.vert_a_id == vert.vert_id || edge.vert_b_id == vert.vert_id) {
        used = true;
        if (edge.tolerance > 0.0f) {
          local_tol = std::min(local_tol, edge.tolerance);
        }
      }
    }
    if (used) {
      used_verts.append(&vert);
      /* A later operation's looser tolerance must not turn the old, well
       * separated fillet vertices in its rollback snapshot into duplicates. */
      /* Proximity within a modeling tolerance is not duplicate identity: an inset loop
       * can be closer than that and must not be welded to the carrier's outer corner. */
      used_vert_tolerances.append(std::min(std::max(2.0e-5f, local_tol), identity_tolerance));
    }
  }
  for (int i = 0; i < used_verts.size(); i++) {
    for (int j = i + 1; j < used_verts.size(); j++) {
      const float distance = math::distance(float3(used_verts[i]->co), float3(used_verts[j]->co));
      const float duplicate_tol = std::min(used_vert_tolerances[i], used_vert_tolerances[j]);
      if (distance < duplicate_tol &&
          !sheet_validate_closed_partner_vertex_pair(
              cu, used_verts[i]->vert_id, used_verts[j]->vert_id) &&
          !sheet_validate_periodic_seam_equivalent(
              cu, used_verts[i]->vert_id, used_verts[j]->vert_id))
      {
        fail("duplicate-used-vertex",
             used_verts[j]->vert_id,
             distance,
             nullptr,
             0,
             0,
             0,
             used_verts[i]->vert_id);
      }
    }
  }

  int nu_index = 0;
  for (Nurb &nu : cu->nurb) {
    if (is_face_nurb(&nu)) {
      const CurveSheetFace *owner = nullptr;
      for (const CurveSheetFace &face : cu->sheet_faces) {
        if (face.nu_index == nu_index) {
          owner = &face;
          break;
        }
      }
      for (const NurbTrim &trim : nu.trims) {
        if ((trim.flag & CU_TRIM_FROM_SHEET) == 0) {
          continue;
        }
        if (trim.parent_nurb != &nu || owner == nullptr) {
          fail("trim-owner", nu_index, 0.0f, nullptr, owner != nullptr ? owner->face_id : 0);
          continue;
        }
        for (const Nurb &trim_curve : trim.nurb_list) {
          if (trim_curve.bp == nullptr || trim_curve.pntsu < 2) {
            fail("trim-curve", nu_index, 0.0f, nullptr, owner->face_id);
            continue;
          }
          /* A trim is a polygon in the carrier's rectangle chart. A region that crosses a
           * periodic seam cannot be one polygon there, so it is written as pieces that meet
           * on the seam, and the samples where they meet lie inside the face, not on its
           * boundary: on the carrier the seam is not a boundary at all. Those samples are
           * skipped. Every other sample must still lie on a boundary edge. */
          const bool cyclic[2] = {(nu.flagu & CU_NURB_CYCLIC) != 0,
                                  (nu.flagv & CU_NURB_CYCLIC) != 0};
          auto on_chart_seam = [&](const Nurb &curve) {
            for (int i = 0; i < curve.pntsu; i++) {
              for (int axis = 0; axis < 2; axis++) {
                if (cyclic[axis] && fabsf(curve.bp[i].vec[axis]) < 1.0e-5f) {
                  return true;
                }
              }
            }
            return false;
          };
          const bool seam_piece = on_chart_seam(trim_curve);
          float max_trim_error = 0.0f;
          checked_trim_loops++;
          for (int i = 0; i < trim_curve.pntsu; i++) {
            checked_trim_points++;
            const float u = trim_curve.bp[i].vec[0];
            const float v = trim_curve.bp[i].vec[1];
            if (seam_piece) {
              bool on_seam = false;
              for (int axis = 0; axis < 2; axis++) {
                if (!cyclic[axis]) {
                  continue;
                }
                const float value = (axis == 0) ? u : v;
                const float wrapped = value - floorf(value);
                on_seam |= wrapped < 1.0e-5f || wrapped > 1.0f - 1.0e-5f;
              }
              if (on_seam) {
                continue;
              }
            }
            float sample[3];
            sheet_face_point(&nu, u, v, sample);
            float closest = 1.0e30f;
            for (const CurveSheetEdge &edge : cu->sheet_edges) {
              if (edge.nu_index != nu_index) {
                continue;
              }
              const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
              if (curve != nullptr && curve->co != nullptr && curve->co_num >= 2) {
                for (int k = 0; k + 1 < curve->co_num; k++) {
                  float point[3];
                  closest_to_line_segment_v3(
                      point, sample, &curve->co[size_t(k) * 3], &curve->co[size_t(k + 1) * 3]);
                  closest = std::min(closest, len_v3v3(point, sample));
                }
              }
              else {
                float point[3];
                closest_to_line_segment_v3(point, sample, edge.a, edge.b);
                closest = std::min(closest, len_v3v3(point, sample));
              }
            }
            max_trim_error = std::max(max_trim_error, closest);
          }
          const float trim_tol = std::max({tol * 0.2f, sample_tol * 12.0f, 5.0e-4f});
          if (max_trim_error > trim_tol) {
            if (std::getenv("CURVESHEET_VALIDATE_TRIM_DEBUG") != nullptr) {
              /* Which trim sample is furthest from the boundary, and where it lands on the
               * face. A sheet trim is the boundary polyline, so a residual here means the
               * trim was written from a different loop than the coedges describe. */
              int worst_point = 0;
              float worst = -1.0f;
              for (int i = 0; i < trim_curve.pntsu; i++) {
                float sample[3], closest_point[3];
                sheet_face_point(&nu, trim_curve.bp[i].vec[0], trim_curve.bp[i].vec[1], sample);
                float here = 1.0e30f;
                for (const CurveSheetEdge &edge : cu->sheet_edges) {
                  const CurveSheetCurve *curve = (edge.nu_index == nu_index) ?
                                                     curve_by_id(cu, edge.curve_id) :
                                                     nullptr;
                  if (curve == nullptr || curve->co == nullptr || curve->co_num < 2) {
                    continue;
                  }
                  for (int k = 0; k + 1 < curve->co_num; k++) {
                    closest_to_line_segment_v3(closest_point,
                                               sample,
                                               &curve->co[size_t(k) * 3],
                                               &curve->co[size_t(k + 1) * 3]);
                    here = std::min(here, len_v3v3(closest_point, sample));
                  }
                }
                if (here > worst) {
                  worst = here;
                  worst_point = i;
                  float sample_at[3];
                  sheet_face_point(
                      &nu, trim_curve.bp[i].vec[0], trim_curve.bp[i].vec[1], sample_at);
                  fprintf(stderr,
                          "VALIDATE_TRIM_DEBUG face=%d type=%d point=%d residual=%.9g "
                          "uv=(%.6g,%.6g) co=(%.6g,%.6g,%.6g)\n",
                          owner != nullptr ? owner->face_id : 0,
                          int(trim.type),
                          i,
                          here,
                          trim_curve.bp[i].vec[0],
                          trim_curve.bp[i].vec[1],
                          sample_at[0],
                          sample_at[1],
                          sample_at[2]);
                }
              }
            }
            fail("trim-boundary-residual", nu_index, max_trim_error, nullptr, owner->face_id);
          }
        }
      }
    }
    nu_index++;
  }

  Set<int> used_vert_ids;
  Set<int> unique_edge_ids;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.vert_a_id != 0) {
      used_vert_ids.add(edge.vert_a_id);
    }
    if (edge.vert_b_id != 0) {
      used_vert_ids.add(edge.vert_b_id);
    }
    unique_edge_ids.add(edge.partner_edge_id != 0 ? std::min(edge.edge_id, edge.partner_edge_id) :
                                                    edge.edge_id);
  }
  int plane_faces = 0, cylinder_faces = 0, cone_faces = 0, sphere_faces = 0, torus_faces = 0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const CurveSheetCarrier *carrier = face_carrier(cu, &face);
    if (carrier == nullptr) {
      continue;
    }
    switch (carrier->kind) {
      case CU_SHEET_CARRIER_PLANE:
        plane_faces++;
        break;
      case CU_SHEET_CARRIER_CYLINDER:
        cylinder_faces++;
        break;
      case CU_SHEET_CARRIER_CONE:
        cone_faces++;
        break;
      case CU_SHEET_CARRIER_SPHERE:
        sphere_faces++;
        break;
      case CU_SHEET_CARRIER_TORUS:
        torus_faces++;
        break;
    }
  }
  int line_curves = 0, circle_curves = 0, nurbs_curves = 0, intersection_curves = 0;
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    switch (curve.curve_kind) {
      case CU_SHEET_CURVE_KIND_LINE:
        line_curves++;
        break;
      case CU_SHEET_CURVE_KIND_CIRCLE:
        circle_curves++;
        break;
      case CU_SHEET_CURVE_KIND_NURBS:
        nurbs_curves++;
        break;
      case CU_SHEET_CURVE_KIND_INTERSECTION:
        intersection_curves++;
        break;
    }
  }
  /* A closed analytic curve may carry at most as many vertices as it has arcs: a
   * closed loop legitimately reuses one vertex for both ends of a single arc
   * (`arcs=2 verts=1`), so fewer is fine. More vertices than arcs means a vertex sits
   * between two arcs of the same exact curve between the same two faces, which is
   * removable without changing the surface. A genuine crossing vertex is shared with
   * another curve, so removing it would also change a real arc. Reported, not acted
   * on: the normalisation is a separate change. */
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if ((curve.flag & CU_SHEET_CURVE_CLOSED) == 0 || curve.co_num < 2) {
      continue;
    }
    Vector<int> curve_verts;
    int arcs = 0;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.curve_id != curve.curve_id) {
        continue;
      }
      arcs++;
      for (const int id : {edge.vert_a_id, edge.vert_b_id}) {
        if (id != 0 && !curve_verts.contains(id)) {
          curve_verts.append(id);
        }
      }
    }
    if (arcs == 0 || int(curve_verts.size()) <= arcs) {
      continue;
    }
    {
      fail("closed-curve-seam-redundant",
           curve.curve_id,
           float(int(curve_verts.size()) - arcs),
           nullptr,
           0,
           0,
           curve.curve_id);
      fprintf(stderr,
              "CURVESHEET_VALIDATE_SEAM stage=%s curve=%d kind=%d arcs=%d verts=%d "
              "excess=%d ids=%s object=\"%s\"\n",
              stage,
              curve.curve_id,
              int(curve.curve_kind),
              arcs,
              int(curve_verts.size()),
              int(curve_verts.size()) - arcs,
              [&]() {
                std::string text;
                for (const int id : curve_verts) {
                  text += std::to_string(id);
                  text += ' ';
                }
                return text;
              }().c_str(),
              ob->id.name + 2);
    }
  }

  /* Diagnostic arc inventory: which CIRCLE curves survive, with their endpoint
   * identities, so rim accounting can be compared between orders without guessing
   * from group counts alone. */
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.curve_kind != CU_SHEET_CURVE_KIND_CIRCLE) {
      continue;
    }
    int arc_count = 0;
    Vector<int> verts;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.curve_id != curve.curve_id) {
        continue;
      }
      arc_count++;
      for (const int id : {edge.vert_a_id, edge.vert_b_id}) {
        if (id != 0 && !verts.contains(id)) {
          verts.append(id);
        }
      }
    }
    std::string ids;
    for (const int id : verts) {
      ids += std::to_string(id);
      ids += ' ';
    }
    fprintf(stderr,
            "CURVESHEET_VALIDATE_CIRCLE stage=%s curve=%d closed=%d coedges=%d verts=%s "
            "coedge_a=%d coedge_b=%d samples=%d object=\"%s\"\n",
            stage,
            curve.curve_id,
            (curve.flag & CU_SHEET_CURVE_CLOSED) != 0 ? 1 : 0,
            arc_count,
            ids.c_str(),
            curve.coedge_a,
            curve.coedge_b,
            curve.co_num,
            ob->id.name + 2);
  }

  /* A closed arc family that shares one exact curve may be spread over several
   * CurveSheetCurve records: cutting a closed circle produces separate records for the
   * pieces, so identity must be read from (origin, direction, radius), not curve_id. A
   * vertex whose only two coedges are such pieces separating the same pair of faces is a
   * leftover seam, not a crossing: a real crossing is shared with a different exact
   * curve, so one of its arcs would lie on that other curve. Reported only. */
  {
    auto same_exact_circle = [](const CurveSheetCurve &a, const CurveSheetCurve &b) {
      if (a.curve_kind != CU_SHEET_CURVE_KIND_CIRCLE ||
          b.curve_kind != CU_SHEET_CURVE_KIND_CIRCLE)
      {
        return false;
      }
      const double scale = std::max(1.0, std::max(a.curve_radius, b.curve_radius));
      const double tol = std::max(std::max(a.curve_tol, b.curve_tol), 1.0e-6) * 8.0 * scale;
      if (std::fabs(a.curve_radius - b.curve_radius) > tol) {
        return false;
      }
      for (int i = 0; i < 3; i++) {
        if (std::fabs(a.curve_origin[i] - b.curve_origin[i]) > tol) {
          return false;
        }
        if (std::fabs(a.curve_dir[i] - b.curve_dir[i]) > 1.0e-4) {
          return false;
        }
      }
      return true;
    };
    int removable = 0;
    for (const CurveSheetVertex &vert : cu->sheet_verts) {
      /* Count unique shared edges at this vertex: one coedge per side, so a vertex on
       * a shared edge sees two coedges that belong to the same edge pair. */
      Vector<int> edge_ids;
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.vert_a_id != vert.vert_id && edge.vert_b_id != vert.vert_id) {
          continue;
        }
        const int key = edge.partner_edge_id != 0 ?
                            std::min(edge.edge_id, edge.partner_edge_id) :
                            edge.edge_id;
        if (!edge_ids.contains(key)) {
          edge_ids.append(key);
        }
      }
      if (edge_ids.size() != 2) {
        continue;
      }
      /* The key is the smaller id of the pair, so it may name the partner rather than
       * the edge itself; resolve both possibilities. */
      auto edge_of_key = [&](const int key) -> const CurveSheetEdge * {
        for (const CurveSheetEdge &edge : cu->sheet_edges) {
          if (edge.edge_id == key || edge.partner_edge_id == key) {
            return &edge;
          }
        }
        return nullptr;
      };
      const CurveSheetEdge *a = edge_of_key(edge_ids[0]);
      const CurveSheetEdge *b = edge_of_key(edge_ids[1]);
      if (a == nullptr || b == nullptr) {
        continue;
      }
      const CurveSheetCurve *ca = curve_by_id(cu, a->curve_id);
      const CurveSheetCurve *cb = curve_by_id(cu, b->curve_id);
      if (ca == nullptr || cb == nullptr || !same_exact_circle(*ca, *cb)) {
        continue;
      }
      /* Both edges must separate the same pair of faces, so removing the vertex keeps
       * the arc between the same two surfaces. */
      const CurveSheetEdge *pa = edge_by_id(cu, a->partner_edge_id);
      const CurveSheetEdge *pb = edge_by_id(cu, b->partner_edge_id);
      if (pa == nullptr || pb == nullptr) {
        continue;
      }
      const bool same_faces = (a->face_id == b->face_id && pa->face_id == pb->face_id) ||
                              (a->face_id == pb->face_id && pa->face_id == b->face_id);
      if (!same_faces || pa->nu_index != pb->nu_index) {
        continue;
      }
      removable++;
      fprintf(stderr,
              "CURVESHEET_VALIDATE_REMOVABLE stage=%s vert=%d curve_a=%d curve_b=%d "
              "faces=(%d,%d) coedges=(%d,%d) object=\"%s\"\n",
              stage,
              vert.vert_id,
              ca->curve_id,
              cb->curve_id,
              a->face_id,
              pa->face_id,
              a->edge_id,
              b->edge_id,
              ob->id.name + 2);
    }
    if (removable > 0) {
      fprintf(stderr,
              "CURVESHEET_VALIDATE_REMOVABLE_SUM stage=%s count=%d object=\"%s\"\n",
              stage,
              removable,
              ob->id.name + 2);
    }
  }

  /* Raw inventory for degree-2 vertices: what the two shared edges actually are.
   * Temporary measurement while the removable-vertex rule is being derived. */
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    Vector<int> keys;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.vert_a_id != vert.vert_id && edge.vert_b_id != vert.vert_id) {
        continue;
      }
      const int key = edge.partner_edge_id != 0 ? std::min(edge.edge_id, edge.partner_edge_id) :
                                                  edge.edge_id;
      if (!keys.contains(key)) {
        keys.append(key);
      }
    }
    if (keys.size() != 2) {
      continue;
    }
    fprintf(stderr, "CURVESHEET_VALIDATE_DEG2 stage=%s vert=%d object=\"%s\"\n",
            stage, vert.vert_id, ob->id.name + 2);
    for (const int key : keys) {
      for (const CurveSheetEdge &edge : cu->sheet_edges) {
        if (edge.edge_id != key && edge.partner_edge_id != key) {
          continue;
        }
        const CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
        fprintf(stderr,
                "CURVESHEET_VALIDATE_DEG2_EDGE stage=%s vert=%d edge=%d partner=%d face=%d "
                "loop=%d nu=%d curve=%d kind=%d closed=%d radius=%.6f origin=(%.4f,%.4f,%.4f) "
                "va=%d vb=%d object=\"%s\"\n",
                stage,
                vert.vert_id,
                edge.edge_id,
                edge.partner_edge_id,
                edge.face_id,
                edge.loop_id,
                edge.nu_index,
                edge.curve_id,
                curve != nullptr ? int(curve->curve_kind) : -1,
                curve != nullptr ? ((curve->flag & CU_SHEET_CURVE_CLOSED) != 0 ? 1 : 0) : -1,
                curve != nullptr ? curve->curve_radius : 0.0,
                curve != nullptr ? curve->curve_origin[0] : 0.0,
                curve != nullptr ? curve->curve_origin[1] : 0.0,
                curve != nullptr ? curve->curve_origin[2] : 0.0,
                edge.vert_a_id,
                edge.vert_b_id,
                ob->id.name + 2);
        if (curve != nullptr) {
          fprintf(stderr,
                  "CURVESHEET_VALIDATE_DEG2_EXACT stage=%s vert=%d curve=%d "
                  "dir=(%.9f,%.9f,%.9f) tol=%.9g t0=%.9g t1=%.9g\n",
                  stage,
                  vert.vert_id,
                  curve->curve_id,
                  curve->curve_dir[0],
                  curve->curve_dir[1],
                  curve->curve_dir[2],
                  curve->curve_tol,
                  curve->curve_t0,
                  curve->curve_t1);
        }
      }
    }
  }

  if (suppressed > 0) {
    fprintf(stderr, "CURVESHEET_VALIDATE_SUPPRESSED stage=%s count=%d\n", stage, suppressed);
  }
  const int face_count = BLI_listbase_count(&cu->sheet_faces);
  const int euler = int(used_vert_ids.size()) - int(unique_edge_ids.size()) + face_count;
  const int shell_count = sheet_validate_shell_signatures(ob, cu, stage);

  fprintf(stderr,
          "CURVESHEET_VALIDATE_%s stage=%s F=%d L=%d C=%d E=%d V=%d chi=%d "
          "carriers(P,Cy,Co,S,T)=%d,%d,%d,%d,%d curves(L,C,N,I)=%d,%d,%d,%d "
          "checks(loops,pcurve,trim_loops,trim_points)=%d,%d,%d,%d shells=%d object=\"%s\" "
          "failures=%d\n",
          failures == 0 ? "OK" : "SUMMARY",
          stage,
          face_count,
          BLI_listbase_count(&cu->sheet_loops),
          BLI_listbase_count(&cu->sheet_curves),
          int(unique_edge_ids.size()),
          int(used_vert_ids.size()),
          euler,
          plane_faces,
          cylinder_faces,
          cone_faces,
          sphere_faces,
          torus_faces,
          line_curves,
          circle_curves,
          nurbs_curves,
          intersection_curves,
          checked_loops,
          checked_pcurve_samples,
          checked_trim_loops,
          checked_trim_points,
          shell_count,
          ob->id.name + 2,
          failures);
  return failures == 0;
}

bool sheet_validate_forced(Object *ob, const char *stage)
{
  SheetKernelState &state = sheet_state();
  const bool outer = state.validate_force;
  state.validate_force = true;
  const bool valid = sheet_validate(ob, stage);
  state.validate_force = outer;
  return valid;
}
