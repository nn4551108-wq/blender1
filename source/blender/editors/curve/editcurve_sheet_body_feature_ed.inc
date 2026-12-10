/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_feature.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

void ed_sheet_build_feature(bContext *C, Object *ob, int side_count)
{
  ed_sheet_build_feature_loops(C, ob, side_count, {});
}

void ed_sheet_build_feature_loops(bContext *C, Object *ob, int side_count, Span<int> loop_sizes)
{
  ed_sheet_feature_loops(ob, side_count, loop_sizes);
  if (ob != nullptr && ob->type == OB_SURF && ob->data != nullptr && side_count >= 1 &&
      BLI_listbase_count(&id_cast<Curve *>(ob->data)->nurb) >= side_count + 2)
  {
    sheet_tag(C, ob);
  }
}

bool ed_sheet_edge_deviation(Object *sheet, const int edge_id, EdSeamDeviation &r)
{
  if (sheet == nullptr || sheet->data == nullptr || sheet->type != OB_SURF) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  const CurveSheetEdge *ea = edge_by_id(cu, edge_id);
  const CurveSheetEdge *eb = (ea != nullptr && ea->partner_edge_id != 0) ? edge_by_id(cu, ea->partner_edge_id) :
                                                                           nullptr;
  const CurveSheetFace *fa = ea ? face_by_id(cu, ea->face_id) : nullptr;
  const CurveSheetFace *fb = eb ? face_by_id(cu, eb->face_id) : nullptr;
  Nurb *na = fa ? nurb_at(cu, fa->nu_index) : nullptr;
  Nurb *nb = fb ? nurb_at(cu, fb->nu_index) : nullptr;
  if (!is_face_nurb(na) || !is_face_nurb(nb)) {
    return false;
  }
  /* The curve both coedges lie on holds where it is in each face: measure along that. */
  const CurveSheetCurve *curve = curve_by_id(cu, ea->curve_id);
  const int slot_a = curve_slot_of(curve, ea->edge_id);
  const int slot_b = curve_slot_of(curve, eb->edge_id);
  const float *uv_a = (slot_a >= 0) ? curve_slot_uv(curve, slot_a) : nullptr;
  const float *uv_b = (slot_b >= 0) ? curve_slot_uv(curve, slot_b) : nullptr;
  if (uv_a != nullptr && uv_b != nullptr && slot_a != slot_b && curve->co_num >= 2) {
    float da[4], db[4];
    BKE_nurbs_domain(na, &da[0], &da[1], &da[2], &da[3]);
    BKE_nurbs_domain(nb, &db[0], &db[1], &db[2], &db[3]);
    Vector<float4> uv(curve->co_num);
    for (int i = 0; i < curve->co_num; i++) {
      uv[i] = float4(da[0] + (da[1] - da[0]) * uv_a[i * 2],
                     da[2] + (da[3] - da[2]) * uv_a[i * 2 + 1],
                     db[0] + (db[1] - db[0]) * uv_b[i * 2],
                     db[2] + (db[3] - db[2]) * uv_b[i * 2 + 1]);
    }
    if (ED_surface_seam_deviation_uv(uv, sheet, na, sheet, nb, r)) {
      return true;
    }
  }
  Vector<float3> pts;
  if (!coedge_points(cu, ea, pts)) {
    return false;
  }
  for (float3 &p : pts) {
    p = math::transform_point(sheet->object_to_world(), p);
  }
  return ED_surface_seam_deviation(pts, sheet, na, sheet, nb, r);
}

void ed_sheet_seams(Object *sheet, Vector<EdSheetSeam> &r_seams)
{
  r_seams.clear();
  if (sheet == nullptr || sheet->data == nullptr || sheet->type != OB_SURF) {
    return;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  for (const CurveSheetCurve &curve : cu->sheet_curves) {
    if (curve.coedge_a == 0 || curve.coedge_b == 0 || curve.co_num < 2) {
      continue;
    }
    const CurveSheetEdge *ea = edge_by_id(cu, curve.coedge_a);
    const CurveSheetEdge *eb = edge_by_id(cu, curve.coedge_b);
    const CurveSheetFace *fa = ea ? face_by_id(cu, ea->face_id) : nullptr;
    const CurveSheetFace *fb = eb ? face_by_id(cu, eb->face_id) : nullptr;
    if (fa == nullptr || fb == nullptr || ea->partner_edge_id != eb->edge_id) {
      continue;
    }
    EdSheetSeam seam;
    seam.edge_id = ea->edge_id;
    seam.nu_a = fa->nu_index;
    seam.nu_b = fb->nu_index;
    seam.continuity = std::max(int(ea->continuity), int(eb->continuity));
    const int flag = ea->flag | eb->flag;
    seam.cap = (flag & CU_SHEET_EDGE_NON_G1) ? 0 : (flag & CU_SHEET_EDGE_NON_G2) ? 1 : 3;
    for (int i = 0; i < curve.co_num; i++) {
      seam.line.append(math::transform_point(sheet->object_to_world(), curve_co(&curve, i)));
    }
    r_seams.append(std::move(seam));
  }
}

void ed_sheet_open_edges(Object *sheet, Vector<EdSheetOpenEdge> &r_edges)
{
  r_edges.clear();
  if (sheet == nullptr || sheet->data == nullptr || sheet->type != OB_SURF) {
    return;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  for (const CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.partner_edge_id != 0) {
      continue;
    }
    const CurveSheetFace *face = face_by_id(cu, edge.face_id);
    Vector<float3> pts;
    if (face == nullptr || !coedge_points(cu, &edge, pts)) {
      continue;
    }
    EdSheetOpenEdge open;
    open.edge_id = edge.edge_id;
    open.nu_index = face->nu_index;
    for (const float3 &p : pts) {
      open.line.append(math::transform_point(sheet->object_to_world(), p));
    }
    r_edges.append(std::move(open));
  }
}
