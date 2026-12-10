/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Change the patch of a face and leave the solid as it was (L1.4 of the local-edit plan,
 * memo/local_edit_core_plan.md). Only tests call it: after it, every measure of the solid, its
 * volume, its edges, a fillet or an offset made on it, has to come out the same as before. One
 * that does not reads the patch where it should read the face.
 * - Refine: a knot in the middle of every span of each open direction. The map is the identity;
 *   the patch only has more control points.
 * - Extend: each linear direction runs on at both ends (#extend_linear_carrier).
 * - Reframe: a plane gets a patch turned and grown around the old one.
 * - Reverse: an open direction runs the other way; the faces on the patch turn over with it.
 * Included by editcurve_sheet.cc after the offset.
 */

enum {
  SHEET_REPATCH_REFINE = 0,
  SHEET_REPATCH_EXTEND = 1,
  SHEET_REPATCH_REFRAME = 2,
  SHEET_REPATCH_REVERSE = 3,
};

/** The control point `i` along a direction of row `row` across it. */
static BPoint &repatch_point(Nurb *nu, const bool along_u, const int row, const int i)
{
  return along_u ? nu->bp[row * nu->pntsu + i] : nu->bp[i * nu->pntsu + row];
}

/**
 * Insert the knot `t` once into the open direction `along_u` of `nu`. The points are blended in
 * homogeneous coordinates, so a rational patch stays the same surface.
 */
static bool repatch_insert_knot(Nurb *nu, const bool along_u, const float t)
{
  const int n = along_u ? nu->pntsu : nu->pntsv;
  const int order = along_u ? nu->orderu : nu->orderv;
  const int p = order - 1;
  const int rows = along_u ? nu->pntsv : nu->pntsu;
  const float *knots = along_u ? nu->knotsu : nu->knotsv;
  if (knots == nullptr || n + 1 > 64) {
    return false;
  }
  int k = -1;
  for (int i = p; i < n; i++) {
    if (knots[i] <= t && t < knots[i + 1]) {
      k = i;
      break;
    }
  }
  if (k < 0) {
    return false;
  }
  const int new_n = n + 1;
  const int pntsu = along_u ? new_n : nu->pntsu;
  const int pntsv = along_u ? nu->pntsv : new_n;
  BPoint *bp = MEM_calloc_arrayN<BPoint>(size_t(pntsu) * size_t(pntsv), "repatch knot");
  auto out = [&](const int row, const int i) -> BPoint & {
    return along_u ? bp[row * pntsu + i] : bp[i * pntsu + row];
  };
  for (int row = 0; row < rows; row++) {
    auto homogeneous = [&](const int i) {
      const BPoint &src = repatch_point(nu, along_u, row, i);
      const float w = src.vec[3];
      return float4(src.vec[0] * w, src.vec[1] * w, src.vec[2] * w, w);
    };
    for (int i = 0; i < new_n; i++) {
      float4 q;
      int from = i;
      if (i <= k - p) {
        q = homogeneous(i);
      }
      else if (i <= k) {
        const float denom = knots[i + p] - knots[i];
        const float alpha = (denom > 0.0f) ? (t - knots[i]) / denom : 0.0f;
        q = homogeneous(i) * alpha + homogeneous(i - 1) * (1.0f - alpha);
      }
      else {
        q = homogeneous(i - 1);
        from = i - 1;
      }
      BPoint &dst = out(row, i);
      dst = repatch_point(nu, along_u, row, std::min(from, n - 1));
      const float w = (q.w != 0.0f) ? q.w : 1.0f;
      dst.vec[0] = q.x / w;
      dst.vec[1] = q.y / w;
      dst.vec[2] = q.z / w;
      dst.vec[3] = q.w;
    }
  }
  const int count = n + order;
  float *new_knots = MEM_calloc_arrayN<float>(size_t(count) + 1, "repatch knots");
  for (int i = 0, j = 0; i < count; i++) {
    new_knots[j++] = knots[i];
    if (i == k) {
      new_knots[j++] = t;
    }
  }
  MEM_freeN(nu->bp);
  nu->bp = bp;
  nu->pntsu = short(pntsu);
  nu->pntsv = short(pntsv);
  if (along_u) {
    MEM_freeN(nu->knotsu);
    nu->knotsu = new_knots;
    nu->flagu = eNurbKnotFlag(int(nu->flagu) | int(CU_NURB_CUSTOM));
  }
  else {
    MEM_freeN(nu->knotsv);
    nu->knotsv = new_knots;
    nu->flagv = eNurbKnotFlag(int(nu->flagv) | int(CU_NURB_CUSTOM));
  }
  return true;
}

/** A knot in the middle of every span of each open direction. */
static bool repatch_refine(Nurb *nu)
{
  bool any = false;
  for (const bool along_u : {true, false}) {
    if (((along_u ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0) {
      continue;
    }
    const int n = along_u ? nu->pntsu : nu->pntsv;
    const int p = (along_u ? nu->orderu : nu->orderv) - 1;
    const float *knots = along_u ? nu->knotsu : nu->knotsv;
    if (knots == nullptr) {
      continue;
    }
    Vector<float> mids;
    for (int i = p; i < n; i++) {
      if (knots[i + 1] > knots[i]) {
        mids.append(0.5f * (knots[i] + knots[i + 1]));
      }
    }
    for (const float t : mids) {
      if (!repatch_insert_knot(nu, along_u, t)) {
        return false;
      }
      any = true;
    }
  }
  return any;
}

/** Run an open direction of `nu` the other way: the points backwards, the knots mirrored. */
static bool repatch_reverse(Nurb *nu, const bool along_u)
{
  const int n = along_u ? nu->pntsu : nu->pntsv;
  const int rows = along_u ? nu->pntsv : nu->pntsu;
  float *knots = along_u ? nu->knotsu : nu->knotsv;
  if (knots == nullptr) {
    return false;
  }
  for (int row = 0; row < rows; row++) {
    for (int i = 0; i < n / 2; i++) {
      std::swap(repatch_point(nu, along_u, row, i), repatch_point(nu, along_u, row, n - 1 - i));
    }
  }
  const int count = n + (along_u ? nu->orderu : nu->orderv);
  Vector<float> old(Span<float>(knots, count));
  for (int i = 0; i < count; i++) {
    knots[i] = old[0] + old[count - 1] - old[count - 1 - i];
  }
  return true;
}

/**
 * A plane's 2x2 patch, a parallelogram, made again turned by 30 degrees and grown around the old
 * one. The old patch runs on past its sides exactly, so the new corners are points of it.
 */
static bool repatch_reframe(Curve *cu, Nurb *nu, SheetPatchMap &r_map)
{
  if (nu->pntsu != 2 || nu->pntsv != 2 || nu->orderu != 2 || nu->orderv != 2) {
    return false;
  }
  const float3 p00(nu->bp[0].vec), p10(nu->bp[1].vec), p01(nu->bp[2].vec), p11(nu->bp[3].vec);
  for (int i = 0; i < 4; i++) {
    if (nu->bp[i].vec[3] != 1.0f) {
      return false;
    }
  }
  if (math::distance(p00 + p11, p10 + p01) > sheet_tol_of(cu)) {
    return false;
  }
  const float angle = float(M_PI) / 6.0f;
  const float k = 0.6f;
  r_map.col_u = float2(cosf(angle), sinf(angle)) * k;
  r_map.col_v = float2(-sinf(angle), cosf(angle)) * k;
  r_map.b = float2(0.5f) - (r_map.col_u * 0.5f + r_map.col_v * 0.5f);
  const float det = r_map.det();
  auto old_uv = [&](const float2 &uv_new) {
    const float2 d = uv_new - r_map.b;
    return float2(r_map.col_v.y * d.x - r_map.col_v.x * d.y,
                  -r_map.col_u.y * d.x + r_map.col_u.x * d.y) /
           det;
  };
  const float2 corners[4] = {{0.0f, 0.0f}, {1.0f, 0.0f}, {0.0f, 1.0f}, {1.0f, 1.0f}};
  for (int i = 0; i < 4; i++) {
    const float2 uv = old_uv(corners[i]);
    const float3 p = p00 + (p10 - p00) * uv.x + (p01 - p00) * uv.y;
    copy_v3_v3(nu->bp[i].vec, p);
  }
  return true;
}

static bool sheet_repatch(Object *ob, const int face_id, const int mode, const char **r_err)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (!is_face_nurb(nu)) {
    *r_err = "Repatch needs a face";
    return false;
  }
  const int nu_index = face->nu_index;
  switch (mode) {
    case SHEET_REPATCH_REFINE:
      if (!repatch_refine(nu)) {
        *r_err = "The patch has no open direction to refine";
        return false;
      }
      BKE_nurbs_cached_UV_mesh_clear(nu, true);
      break;
    case SHEET_REPATCH_EXTEND:
      if (!extend_linear_carrier(cu, nu_index, 0.25f)) {
        *r_err = "The patch has no linear direction to extend";
        return false;
      }
      sheet_patch_resync_sides(cu, nu_index);
      break;
    case SHEET_REPATCH_REFRAME: {
      const CurveSheetCarrier *carrier = face_carrier(cu, face);
      SheetPatchMap map;
      if (carrier == nullptr || carrier->kind != CU_SHEET_CARRIER_PLANE ||
          !repatch_reframe(cu, nu, map))
      {
        *r_err = "Reframe needs a plane on a 2x2 parallelogram patch";
        return false;
      }
      sheet_patch_remap(cu, nu_index, map);
      break;
    }
    case SHEET_REPATCH_REVERSE: {
      const bool along_u = (nu->flagu & CU_NURB_CYCLIC) == 0;
      if (!along_u && (nu->flagv & CU_NURB_CYCLIC) != 0) {
        *r_err = "The patch is closed both ways";
        return false;
      }
      if (!repatch_reverse(nu, along_u)) {
        *r_err = "The patch has no knots to reverse";
        return false;
      }
      SheetPatchMap map;
      if (along_u) {
        map.col_u = float2(-1.0f, 0.0f);
        map.b = float2(1.0f, 0.0f);
      }
      else {
        map.col_v = float2(0.0f, -1.0f);
        map.b = float2(0.0f, 1.0f);
      }
      sheet_patch_remap(cu, nu_index, map);
      break;
    }
    default:
      *r_err = "Unknown repatch mode";
      return false;
  }
  /* The surface did not change: a carrier this clears says the new patch is not on it. */
  carrier_nurb_moved(cu, nu_index);
  return true;
}

static wmOperatorStatus sheet_repatch_exec(bContext *C, wmOperator *op)
{
  const char *err = "Repatch failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  sheet_rebuild(ob);
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not save the sheet before the repatch");
    return OPERATOR_CANCELLED;
  }
  if (!sheet_repatch(ob, RNA_int_get(op->ptr, "face_id"), RNA_enum_get(op->ptr, "mode"), &err)) {
    sheet_restore(ob, snapshot);
    BKE_id_free(nullptr, snapshot);
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  BKE_id_free(nullptr, snapshot);
  sheet_validate(ob, "repatch.commit");
  sheet_tag(C, ob);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_repatch(wmOperatorType *ot)
{
  static const EnumPropertyItem modes[] = {
      {SHEET_REPATCH_REFINE, "REFINE", 0, "Refine", "Insert a knot in every span"},
      {SHEET_REPATCH_EXTEND, "EXTEND", 0, "Extend", "Run the linear directions on"},
      {SHEET_REPATCH_REFRAME, "REFRAME", 0, "Reframe", "Turn and grow the patch of a plane"},
      {SHEET_REPATCH_REVERSE, "REVERSE", 0, "Reverse", "Run an open direction the other way"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Repatch Sheet Face";
  ot->idname = "SURFACE_OT_sheet_repatch";
  ot->description =
      "Evaluate a face on another patch of the same surface. For tests: the solid must not "
      "change";
  ot->exec = sheet_repatch_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_INTERNAL;
  RNA_def_int(ot->srna, "face_id", 0, 0, 1000000, "Face", "Face whose patch changes", 0, 1000);
  RNA_def_enum(ot->srna, "mode", modes, SHEET_REPATCH_REFINE, "Mode", "");
}
