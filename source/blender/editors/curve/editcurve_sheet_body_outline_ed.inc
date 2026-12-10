/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_outline.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/**
 * The piece of an outline that the samples `pts` (object space, running the way the outline does)
 * make, in world space: a line, a circle or an arc when they are one within a tenth of `tol`,
 * else the samples. `curve`, when given, is the exact curve they come from.
 */
static SheetOutlinePiece sheet_outline_piece(Vector<float3> pts,
                                             const CurveSheetCurve *curve,
                                             const float tol,
                                             const float4x4 &to_world)
{
  SheetOutlinePiece piece;
  /* Radii scale with the object; a sheet is not expected to be scaled unevenly. */
  const float scale = math::length(math::transform_direction(to_world, float3(1.0f, 0.0f, 0.0f)));
  const short kind = (curve != nullptr) ? curve->curve_kind : CU_SHEET_CURVE_KIND_UNKNOWN;
  /* Edges of old files and of some primitives have no kind; straight samples are a line. */
  bool straight = kind == CU_SHEET_CURVE_KIND_LINE;
  if ((kind == CU_SHEET_CURVE_KIND_UNKNOWN || kind == CU_SHEET_CURVE_KIND_NURBS) && pts.size() >= 2 &&
      math::distance(pts.first(), pts.last()) > tol)
  {
    straight = true;
    for (const float3 &p : pts) {
      if (dist_to_line_segment_v3(p, pts.first(), pts.last()) > tol * 0.1f) {
        straight = false;
        break;
      }
    }
  }
  if (straight) {
    piece.kind = SheetOutlinePiece::LINE;
    pts = {pts.first(), pts.last()};
  }
  else if (kind == CU_SHEET_CURVE_KIND_CIRCLE) {
    const bool whole = (curve->curve_flag & CU_SHEET_CURVE_FLAG_CLOSED) != 0 ||
                       math::distance(pts.first(), pts.last()) <= tol;
    piece.kind = whole ? SheetOutlinePiece::CIRCLE : SheetOutlinePiece::ARC;
    piece.center = math::transform_point(to_world, d3f(curve->curve_origin));
    piece.axis = math::normalize(math::transform_direction(to_world, d3f(curve->curve_dir)));
    piece.radius = float(curve->curve_radius) * scale;
    if (whole && pts.size() > 1) {
      pts.remove_last();
    }
  }
  else {
    /* An intersection that came out round, as a cylinder cut square across. */
    float3 center, axis;
    float radius = 0.0f;
    if (samples_circle(pts, tol * 0.1f, center, axis, radius)) {
      const bool whole = math::distance(pts.first(), pts.last()) <= tol;
      piece.kind = whole ? SheetOutlinePiece::CIRCLE : SheetOutlinePiece::ARC;
      piece.center = math::transform_point(to_world, center);
      piece.axis = math::normalize(math::transform_direction(to_world, axis));
      piece.radius = radius * scale;
      if (whole && pts.size() > 1) {
        pts.remove_last();
      }
    }
  }
  for (const float3 &p : pts) {
    piece.pts.append(math::transform_point(to_world, p));
  }
  return piece;
}

/** #sheet_outline_piece of a coedge. */
static SheetOutlinePiece sheet_edge_outline_piece(Curve *cu, const CurveSheetEdge *edge, const float4x4 &to_world)
{
  Vector<float3> pts;
  if (!coedge_points(cu, edge, pts)) {
    pts = {float3(edge->a), float3(edge->b)};
  }
  return sheet_outline_piece(pts, curve_by_id(cu, edge->curve_id), sheet_tol_of(cu), to_world);
}

bool ed_sheet_face_outline(Object *sheet, const int face_id, Vector<SheetOutlineLoop> &r_loops)
{
  r_loops.clear();
  if (sheet == nullptr || sheet->type != OB_SURF || sheet->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  if (face_by_id(cu, face_id) == nullptr) {
    return false;
  }
  const float4x4 &to_world = sheet->object_to_world();
  Vector<const CurveSheetLoop *> loops;
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id == face_id) {
      loops.append(&loop);
    }
  }
  std::stable_sort(loops.begin(), loops.end(), [](const CurveSheetLoop *a, const CurveSheetLoop *b) {
    return a->kind < b->kind;
  });
  for (const CurveSheetLoop *loop : loops) {
    SheetOutlineLoop out;
    out.hole = loop->kind == CU_SHEET_LOOP_HOLE;
    for (CurveSheetEdge *edge : edges_of_loop(cu, loop->loop_id)) {
      out.pieces.append(sheet_edge_outline_piece(cu, edge, to_world));
    }
    if (!out.pieces.is_empty()) {
      r_loops.append(std::move(out));
    }
  }
  return !r_loops.is_empty();
}
