/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Keeping some faces of a body and dropping the others, and copying the faces of one body into
 * another: what Unjoin and the planar sheet (GN10a of memo/geometry_nodes_port_plan.md) are made
 * of. A planar sheet is the start cap of an extrusion of its profile, alone: its edges are the
 * exact curves the extrusion gave the cap, and the rows it carries are the cap's.
 * Part of sheet_kernel.cc; included after the feature loops, which build that extrusion.
 */

void sheet_drop_loose_verts(Curve *cu)
{
  Set<int> used;
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    used.add(edge.vert_a_id);
    used.add(edge.vert_b_id);
  }
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.coedge_a != 0 || curve.coedge_b != 0) {
      used.add(curve.vert_a_id);
      used.add(curve.vert_b_id);
    }
  }
  for (CurveSheetVertex &vert : listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable()) {
    if (!used.contains(vert.vert_id)) {
      sheet_unlink(cu, &cu->sheet_verts, &vert);
      MEM_freeN(&vert);
    }
  }
}

void sheet_after_face_removal(Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  drop_faceless_nurbes(ob);
  sheet_drop_loose_verts(cu);
  sheet_sew(ob);
  sheet_assign_kind(cu);
  sheet_sync_trims(ob, cu);
}

/** Drop the rows of elements `cu` no longer has. */
static void planar_drop_dead_rows(Curve *cu)
{
  Set<int> alive;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    alive.add(face.face_id);
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    alive.add(edge.edge_id);
  }
  for (const CurveSheetVertex &vert : cu->sheet_verts) {
    alive.add(vert.vert_id);
  }
  for (CurveSheetTag &row : listbase_typed<CurveSheetTag>(cu->sheet_tags).items_mutable()) {
    if (!alive.contains(row.elem_id)) {
      BLI_remlink(&cu->sheet_tags, &row);
      MEM_freeN(&row);
    }
  }
}

/**
 * A curve that lay where two carriers met keeps its kind when that is a line or a circle; one of
 * no simpler kind, whose other carrier went with its face, becomes a free curve: its samples are
 * exact.
 */
static void planar_free_orphan_curves(Curve *cu)
{
  for (CurveSheetCurve &curve : cu->sheet_curves) {
    const bool supported = carrier_by_id(cu, curve.support_a) != nullptr &&
                           carrier_by_id(cu, curve.support_b) != nullptr;
    if (supported) {
      continue;
    }
    if (curve.curve_kind == CU_SHEET_CURVE_KIND_INTERSECTION) {
      curve_set_free(&curve, std::max(float(curve.curve_tol), sheet_tol_of(cu)), curve.curve_flag);
    }
    curve.support_a = curve.support_b = 0;
  }
}

void ed_sheet_keep_faces(Object *ob, const Span<int> keep)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<int> drop;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (!keep.contains(face.face_id)) {
      drop.append(face.face_id);
    }
  }
  for (const int face_id : drop) {
    sheet_kef_face(cu, face_id);
  }
  /* A share names two faces; the faces left are not shared with what went. */
  clear_sheet_shares(cu);
  sheet_after_face_removal(ob);
  planar_drop_dead_rows(cu);
  planar_free_orphan_curves(cu);
}

void ed_sheet_planar_number(Object *ob, const int number)
{
  if (ob == nullptr || ob->data == nullptr || number <= 0) {
    return;
  }
  /* The rows of an extrusion say "the start cap" (-1), "the end cap" (-2) and "wall n" or the
   * sketch uid of the wall. In a body of several faces made one by one they are told apart by
   * the number of the face: the caps -1 - 2k and -2 - 2k, an unnamed wall plus 4096 k. A sketch
   * uid names one curve of the sketch, and so one face already. */
  Curve *cu = id_cast<Curve *>(ob->data);
  for (CurveSheetTag &row : cu->sheet_tags) {
    if (row.source_kind != CU_SHEET_SRC_PROFILE) {
      continue;
    }
    if (row.source_key < 0) {
      row.source_key -= 2 * number;
    }
    else {
      row.source_key += number * 4096;
    }
  }
}

bool ed_sheet_planar_cap(Object *ob, const int walls, const int number)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  /* The start cap is the surface after the walls (#build_feature_parts). */
  int cap = 0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == walls) {
      cap = face.face_id;
    }
  }
  if (cap == 0) {
    return false;
  }
  ed_sheet_keep_faces(ob, {cap});
  /* What went is its own epoch; the rows written below are not taken for a later one's. */
  sheet_delta_stage(ob, "planar.cap");
  cu = id_cast<Curve *>(ob->data);
  /* The start cap of face k is -1 - 2k: the end cap a thickened face gets is -2 - 2k. */
  ed_sheet_planar_number(ob, number);
  sheet_validate(ob, "planar.cap");
  return BLI_listbase_count(&cu->sheet_faces) == 1;
}

int ed_sheet_planar_kind(Object *ob)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    return 0;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  if (BLI_listbase_is_empty(&cu->sheet_faces) || cu->sheet_kind == CU_SHEET_KIND_SOLID) {
    return 0;
  }
  const float tol = sheet_tol_of(cu);
  bool trimmed = false;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const Nurb *nu = nurb_at(cu, face.nu_index);
    float3 n;
    if (!is_face_nurb(nu) || !nurb_plane(nu, tol, n)) {
      return 0;
    }
    trimmed |= !BLI_listbase_is_empty(&nu->trims);
    /* A rectangular extrusion cap can be represented without a trim after sewing. Its
     * profile edges still bound the face, rather than the padded carrier rectangle. */
    for (const CurveSheetTag &tag : cu->sheet_tags) {
      if (tag.elem_id == face.face_id &&
          ELEM(tag.role, CU_SHEET_ROLE_CAP_START, CU_SHEET_ROLE_CAP_END))
      {
        trimmed = true;
        break;
      }
    }
  }
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id != 0) {
      return 0;
    }
    trimmed |= edge.side < 0;
  }
  return trimmed ? 2 : 1;
}

/**
 * A whole circle around `center`, turning positively around `axis` from `start`: eight rational
 * quadratic points, cyclic, as a sketch makes one (`sketch_rational_ellipse`), so that a wall
 * along it is a cylinder.
 */
static Nurb *planar_circle_nurb(const float3 &center, const float3 &axis, const float3 &start)
{
  const float3 e1 = math::normalize(start - center);
  const float3 e2 = math::cross(math::normalize(axis), e1);
  const float r = math::distance(start, center);
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = 8;
  nu->pntsv = 1;
  nu->orderu = 3;
  nu->orderv = 1;
  nu->resolu = 16;
  nu->resolv = 1;
  nu->flagu = eNurbKnotFlag(CU_NURB_CYCLIC | CU_NURB_BEZIER);
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(8, __func__);
  for (int i = 0; i < 8; i++) {
    /* The even points are on the circle, the odd ones the corners of its square. */
    const float ang = float(M_PI_4) * float(i);
    const float w = (i & 1) ? float(M_SQRT1_2) : 1.0f;
    const float reach = (i & 1) ? r * float(M_SQRT2) : r;
    copy_v3_v3(nu->bp[i].vec, center + (e1 * std::cos(ang) + e2 * std::sin(ang)) * reach);
    nu->bp[i].vec[3] = w;
    nu->bp[i].weight = w;
    nu->bp[i].radius = 1.0f;
    nu->bp[i].f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  return nu;
}

/** The sketch uid of the wall an edge of a planar face came from, 0 for none. */
static int planar_edge_uid(const Curve *cu, const int edge_id)
{
  for (const CurveSheetTag &row : cu->sheet_tags) {
    if (row.elem_id == edge_id && row.source_kind == CU_SHEET_SRC_SKETCH && row.source_key > 0) {
      return row.source_key;
    }
  }
  return 0;
}

bool ed_sheet_planar_profiles(Object *ob,
                              const float distance,
                              Vector<SketchFace> &r_faces,
                              const char **r_why)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const Nurb *nu = nurb_at(cu, face.nu_index);
    float3 n;
    if (!is_face_nurb(nu) || !carrier_normal_uv(nu, float2(0.5f), n)) {
      *r_why = "A face of the sheet has no normal";
      return false;
    }
    const float3 dir = n * distance;
    SketchFace out;
    copy_v3_v3(out.normal, n);
    Vector<const CurveSheetLoop *> loops;
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      if (loop.face_id == face.face_id && loop.kind == CU_SHEET_LOOP_OUTER) {
        loops.append(&loop);
      }
    }
    for (const CurveSheetLoop &loop : cu->sheet_loops) {
      if (loop.face_id == face.face_id && loop.kind != CU_SHEET_LOOP_OUTER) {
        loops.append(&loop);
      }
    }
    for (int l = 0; l < loops.size(); l++) {
      const Vector<CurveSheetEdge *> edges = edges_of_loop(cu, loops[l]->loop_id);
      /* An extrusion takes its outline turning positively around the way it goes, and its
       * holes the other way, as a sketch gives them. */
      Vector<float3> ring;
      for (const CurveSheetEdge *edge : edges) {
        Vector<float3> pts;
        if (coedge_points(cu, edge, pts)) {
          ring.extend(pts);
        }
      }
      float3 area(0.0f);
      for (int i = 0; i < ring.size(); i++) {
        area += math::cross(ring[i], ring[(i + 1) % ring.size()]);
      }
      const bool outer = l == 0;
      const bool flip = (math::dot(area, dir) > 0.0f) != outer;
      Vector<Nurb *> curves;
      Vector<int> uids;
      for (const CurveSheetEdge *edge : edges) {
        const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
        Nurb *c = nullptr;
        if (curve != nullptr && curve->curve_kind == CU_SHEET_CURVE_KIND_CIRCLE &&
            (curve->curve_flag & CU_SHEET_CURVE_FLAG_CLOSED) != 0 && edges.size() == 1)
        {
          Vector<float3> pts;
          coedge_points(cu, edge, pts);
          const float3 center = d3f(curve->curve_origin);
          float3 axis = math::normalize(d3f(curve->curve_dir));
          if (pts.size() >= 3 &&
              math::dot(math::cross(pts[1] - center, pts[2] - center), axis) < 0.0f)
          {
            axis = -axis;
          }
          c = pts.is_empty() ? nullptr : planar_circle_nurb(center, flip ? -axis : axis, pts[0]);
        }
        else {
          ExtractKind kind;
          c = sheet_edge_curve(cu, edge, &kind);
          if (c != nullptr && flip) {
            extract_curve_reverse(c);
          }
        }
        if (c == nullptr) {
          for (Nurb *made : curves) {
            BKE_nurb_free(made);
          }
          out.free();
          *r_why = "An edge of the sheet is no curve";
          return false;
        }
        curves.append(c);
        uids.append(planar_edge_uid(cu, edge->edge_id));
      }
      if (flip) {
        std::reverse(curves.begin(), curves.end());
        std::reverse(uids.begin(), uids.end());
      }
      out.profiles.extend(curves);
      out.wall_uids.extend(uids);
      out.loop_sizes.append(int(curves.size()));
    }
    r_faces.append(std::move(out));
  }
  return !r_faces.is_empty();
}

bool ed_sheet_take_body(Object *dst, Object *src)
{
  if (dst == nullptr || src == nullptr || dst->data == nullptr || src->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(dst->data);
  Curve *from = id_cast<Curve *>(src->data);
  int index = BLI_listbase_count(&cu->nurb);
  Vector<int> source_of;
  Vector<int> new_indices;
  int src_index = -1;
  for (Nurb &nu : from->nurb) {
    src_index++;
    if (!is_face_nurb(&nu)) {
      continue;
    }
    Nurb *dup = BKE_nurb_duplicate(&nu);
    if (dup == nullptr) {
      continue;
    }
    BLI_addtail(&cu->nurb, dup);
    if (const CurveSheetCarrier *from_carrier = nurb_carrier(from, src_index)) {
      carrier_kind_copy(carrier_new(cu, index), from_carrier);
    }
    new_indices.append(index);
    source_of.append(src_index);
    index++;
  }
  float xform[4][4];
  unit_m4(xform);
  Map<int, int> ids;
  if (new_indices.is_empty() ||
      !copy_body_topology(cu, from, source_of, new_indices, xform, &ids))
  {
    for (int i = int(new_indices.size()) - 1; i >= 0; i--) {
      ed_sheet_drop_nurb(dst, new_indices[i]);
    }
    return false;
  }
  sheet_assign_kind(cu);
  sheet_sync_trims(dst, cu);
  /* The copies are new to this epoch: closed, they get rows of no source, replaced here by the
   * rows of what they copy. */
  sheet_delta_stage(dst, "planar.take");
  cu = id_cast<Curve *>(dst->data);
  Set<int> copied;
  for (const auto item : ids.items()) {
    if (item.key != 0) {
      copied.add(item.value);
    }
  }
  for (CurveSheetTag &row : listbase_typed<CurveSheetTag>(cu->sheet_tags).items_mutable()) {
    if (copied.contains(row.elem_id)) {
      BLI_remlink(&cu->sheet_tags, &row);
      MEM_freeN(&row);
    }
  }
  for (const CurveSheetTag &row : from->sheet_tags) {
    const int *to = ids.lookup_ptr(row.elem_id);
    if (to == nullptr || row.elem_id == 0) {
      continue;
    }
    CurveSheetTag *copy = MEM_callocN<CurveSheetTag>(__func__);
    *copy = row;
    copy->next = copy->prev = nullptr;
    copy->elem_id = *to;
    copy->parent_elem = ids.lookup_default(row.parent_elem, 0);
    BLI_addtail(&cu->sheet_tags, copy);
  }
  sheet_validate(dst, "planar.take");
  return true;
}
