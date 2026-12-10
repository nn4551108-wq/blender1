/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_guides.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

bool ed_blend_trim_walls(Object *ob_a,
                        Nurb *wall_a,
                        Object *ob_b,
                        Nurb *wall_b,
                        const Nurb *blend,
                        const char **r_err)
{
  if (wall_a == nullptr || wall_b == nullptr || blend == nullptr || blend->pntsv < 2) {
    *r_err = "Trim walls needs the bridge and both faces";
    return false;
  }
  Nurb *walls[2] = {wall_a, wall_b};
  Object *obs[2] = {ob_a, ob_b};
  const int rows[2] = {0, blend->pntsv - 1};
  for (int w = 0; w < 2; w++) {
    const float *probe = blend->bp[rows[w] * blend->pntsu + blend->pntsu / 2].vec;
    float mat[4][4];
    if (obs[w] != nullptr) {
      BKE_object_to_mat4(obs[w], mat);
    }
    else {
      unit_m4(mat);
    }
    int best_side = 0;
    float best = 1.0e30f;
    for (int side = 0; side < 4; side++) {
      float p[3], inward[3];
      side_point(walls[w], side, 0.5f, p, inward);
      mul_m4_v3(mat, p);
      const float d = len_v3v3(p, probe);
      if (d < best) {
        best = d;
        best_side = side;
      }
    }
    Vector<float> uv;
    const float inset = 0.12f;
    if (best_side == CU_SHEET_SIDE_V0 || best_side == CU_SHEET_SIDE_V1) {
      const float v0 = (best_side == CU_SHEET_SIDE_V0) ? 0.0f : (1.0f - inset);
      const float v1 = (best_side == CU_SHEET_SIDE_V0) ? inset : 1.0f;
      const float rect[8] = {0, v0, 1, v0, 1, v1, 0, v1};
      for (float value : rect) {
        uv.append(value);
      }
    }
    else {
      const float u0 = (best_side == CU_SHEET_SIDE_U0) ? 0.0f : (1.0f - inset);
      const float u1 = (best_side == CU_SHEET_SIDE_U0) ? inset : 1.0f;
      const float rect[8] = {u0, 0, u1, 0, u1, 1, u0, 1};
      for (float value : rect) {
        uv.append(value);
      }
    }
    write_uv_trim(walls[w], uv, CU_TRIM_INTERIOR);
  }
  return true;
}

bool ed_sheet_patch_wants(bContext *C, wmOperator *op)
{
  if (C == nullptr || op == nullptr || !ed_surface_object_mode(C)) {
    return false;
  }
  const int method = RNA_enum_get(op->ptr, "method");
  if (method != 0) {
    return true;
  }
  Object *ob = CTX_data_active_object(C);
  if (!ed_sheet_is_body(ob)) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<ChainLink> hole;
  collect_hole(cu, hole);
  return hole.size() >= 3;
}
