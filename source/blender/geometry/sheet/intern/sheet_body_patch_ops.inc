/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The Patch Fill operator: settings, preview, history and apply.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

/** The faces of the sheet by id. */
Set<int> sheet_face_ids(const Curve *cu)
{
  Set<int> ids;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    ids.add(face.face_id);
  }
  return ids;
}

static bool sheet_patch_fail(SheetPatchNote &r_note, Nurb *owned, const char *err)
{
  if (owned != nullptr) {
    BKE_nurb_free(owned);
  }
  r_note.err = err;
  return false;
}

/**
 * Fill the hole of `sheet` as `s` asks. `selected` are the objects that shape it: the fill
 * surface of methods 1 and 2, and with #SheetPatchSettings.use_selection the guide curves and the
 * empties that pull it. Reads no context and tags nothing; false with `r_note.err` on failure.
 */
bool sheet_patch_fill(Object *sheet,
                             const SheetPatchSettings &s,
                             const Span<Object *> selected,
                             Vector<int> *r_hole_ids,
                             Vector<int> *r_hole_levels,
                             SheetPatchNote &r_note)
{
  Curve *cu = id_cast<Curve *>(sheet->data);
  sheet_rebuild(sheet);
  Vector<ChainLink> hole;
  /* The hole of a construction step: the open loop with the most of its edges. */
  patch_hole_want() = s.hole_ids;
  collect_hole(cu, hole);
  patch_hole_want().clear();
  if (hole.size() < 3) {
    r_note.err = "The sheet has no laminar hole bounded by two or more faces";
    return false;
  }
  const int method = s.method;
  const int topology = s.topology;
  const int preference = s.preference;
  const int smoothness = s.smoothness;
  const int g1_mode = s.g1_mode;
  const int g2_mode = s.g2_mode;
  const float tol = s.tol;
  if (tol > 0.0f) {
    cu->sheet_tol = tol;
  }
  const float use_tol = sheet_tol_of(cu);
  if (method == 1 || method == 2) {
    Nurb *fill = find_fill_nurb(selected, sheet, hole);
    const bool owned = fill != nullptr && nurb_index(cu, fill) < 0;
    if (fill == nullptr) {
      return sheet_patch_fail(r_note, nullptr, "Select a surface to use as the fill sheet");
    }
    Vector<float> uv;
    float worst = 0.0f;
    if (method == 1) {
      for (const ChainLink &link : hole) {
        float s[3], e[3];
        link_ends(link, s, e);
        const float *ends[2] = {s, e};
        for (const float *p : ends) {
          float u = 0, v = 0, d = 0;
          project_to_nurb(fill, p, u, v, d);
          worst = std::max(worst, d);
          uv.append(u);
          uv.append(v);
        }
      }
      if (worst > use_tol) {
        return sheet_patch_fail(r_note, owned ? fill : nullptr, "The fill surface does not cover the hole within tolerance");
      }
      write_uv_trim(fill, uv, CU_TRIM_EXTERIOR);
      if (owned) {
        BLI_addtail(&cu->nurb, fill);
      }
      sheet_rebuild(sheet);
      int face_id = 0;
      const int idx = nurb_index(cu, fill);
      for (CurveSheetFace &face : cu->sheet_faces) {
        if (face.nu_index == idx) {
          face_id = face.face_id;
          break;
        }
      }
      collect_hole(cu, hole);
      if (face_id != 0 && !hole.is_empty()) {
        bind_hole(sheet, cu, face_id, hole);
      }
    }
    else {
      int trimmed = 0;
      for (Nurb &nu : cu->nurb) {
        if (!is_face_nurb(&nu) || &nu == fill) {
          continue;
        }
        Vector<float> loop_uv;
        float face_worst = 0.0f;
        const int samples = std::max(fill->pntsu, 4);
        for (int side = 0; side < 4; side++) {
          for (int k = 0; k < samples; k++) {
            float p[3], inward[3];
            side_point(fill, side, float(k) / float(samples - 1), p, inward);
            float u = 0, v = 0, d = 0;
            project_to_nurb(&nu, p, u, v, d);
            face_worst = std::max(face_worst, d);
            loop_uv.append(u);
            loop_uv.append(v);
          }
        }
        if (face_worst <= use_tol) {
          write_uv_trim(&nu, loop_uv, CU_TRIM_EXTERIOR);
          trimmed++;
        }
      }
      if (owned) {
        BKE_nurb_free(fill);
      }
      if (trimmed == 0) {
        return sheet_patch_fail(r_note, nullptr, "No target face lies within tolerance of the fill sheet");
      }
      char info[96];
      BLI_snprintf(info, sizeof(info), "Trimmed %d faces to the fill sheet", trimmed);
      r_note.info = info;
    }
    return true;
  }

  float plane_n[3], plane_o[3];
  const bool planar = hole_planar(hole, use_tol, plane_n, plane_o);
  if (preference == 2 && !planar) {
    return sheet_patch_fail(r_note, nullptr, "The hole is not planar");
  }
  /* Per edge, from the view chips: the hole's edges in order. Only for this run. */
  patch_edge_levels().clear();
  struct ClearLevels {
    ~ClearLevels()
    {
      patch_edge_levels().clear();
    }
  } clear_levels;
  if (!s.hole_ids.is_empty()) {
    for (int i = 0; i < s.hole_ids.size(); i++) {
      patch_edge_levels().add_overwrite(s.hole_ids[i], s.hole_levels[i] & ED_HIST_SHEET_LEVEL);
    }
  }
  else {
    for (int i = 0; i < std::min(int(hole.size()), 16); i++) {
      if (s.edges[i] >= 0) {
        patch_edge_levels().add_overwrite(hole[i].edge->edge_id, s.edges[i]);
      }
    }
  }
  if (r_hole_ids != nullptr) {
    r_hole_ids->clear();
    r_hole_levels->clear();
    for (const ChainLink &link : hole) {
      r_hole_ids->append(link.edge->edge_id);
      /* The level asked for, and the edge's own non-G1 / non-G2 marks before this patch adds any. */
      const int marks = ((link.edge->flag & CU_SHEET_EDGE_NON_G1) ? ED_HIST_SHEET_NON_G1 : 0) |
                        ((link.edge->flag & CU_SHEET_EDGE_NON_G2) ? ED_HIST_SHEET_NON_G2 : 0);
      r_hole_levels->append(resolved_cont(link.edge, smoothness, preference) | marks);
    }
  }
  /* Where the chips of this patch go, and what they show: the middle of each hole edge, the level
   * asked for and the highest the edge allows, both from before the corners drop any; the level
   * it got is filled in below; the edge, which the chips measure. */
  Vector<float> chips;
  for (int i = 0; i < std::min(int(hole.size()), 16); i++) {
    const CurveSheetEdge *edge = hole[i].edge;
    float mid[3];
    mid_v3_v3v3(mid, edge->a, edge->b);
    mul_m4_v3(sheet->object_to_world().ptr(), mid);
    const int cap = (edge->flag & CU_SHEET_EDGE_NON_G1) ? 0 : (edge->flag & CU_SHEET_EDGE_NON_G2) ? 1 : 2;
    const float level = float(resolved_cont(edge, smoothness, preference));
    chips.extend({mid[0], mid[1], mid[2], level, float(cap), level, float(edge->edge_id)});
  }
  int dropped = 0;
  const char *err = "Patch fill failed";
  if (!boundary_smooth_ok(cu, hole, smoothness, preference, g1_mode, g2_mode, &err, &dropped)) {
    patch_edge_levels().clear();
    return sheet_patch_fail(r_note, nullptr, err);
  }
  {
    for (int i = 0; i < std::min(int(hole.size()), 16); i++) {
      chips[i * 7 + 5] = float(resolved_cont(hole[i].edge, smoothness, preference));
    }
    IDProperty *props = IDP_EnsureProperties(&cu->id);
    if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sheet_patch_chips")) {
      IDP_FreeFromGroup(props, old);
    }
    IDPropertyTemplate val{};
    val.array.len = std::max(int(chips.size()), 1);
    val.array.type = IDP_FLOAT;
    IDProperty *arr = IDP_New(IDP_ARRAY, &val, "sheet_patch_chips");
    std::copy(chips.begin(), chips.end(), static_cast<float *>(IDP_array_voidp_get(arr)));
    IDP_AddToGroup(props, arr);
  }
  /* Selected curves guide the patch and selected empties pull it. */
  const Span<Object *> shaping = s.use_selection ? selected : Span<Object *>();
  Vector<Nurb *> guides;
  Vector<Nurb *> guide_owned;
  for (Object *ob : shaping) {
    if (ob == nullptr || ob == sheet || !ELEM(ob->type, OB_CURVES_LEGACY, OB_SURF) ||
        ob->data == nullptr)
    {
      continue;
    }
    Curve *src = id_cast<Curve *>(ob->data);
    for (Nurb &nu : src->nurb) {
      float a[3], b[3];
      if (!curve_ends(&nu, a, b)) {
        continue;
      }
      Nurb *dup = BKE_nurb_duplicate(&nu);
      if (dup == nullptr) {
        continue;
      }
      object_to_object(ob, sheet, dup);
      float da[3], db[3];
      curve_ends(dup, da, db);
      if (!near_any_vertex(hole, da, use_tol) || !near_any_vertex(hole, db, use_tol)) {
        BKE_nurb_free(dup);
        for (Nurb *owned : guide_owned) {
          BKE_nurb_free(owned);
        }
        return sheet_patch_fail(r_note, nullptr, "A guide curve must meet a boundary vertex");
      }
      guides.append(dup);
      guide_owned.append(dup);
    }
  }
  const bool flatten = planar && (preference == 2 || preference == 3);
  float g1 = 0.0f;
  Nurb *patch = nullptr;
  if (topology == 0 && !flatten) {
    patch = build_quad_patch(sheet, cu, hole, smoothness, preference, &g1);
  }
  if (patch == nullptr && (topology == 0 || flatten)) {
    patch = build_single_patch(cu, hole, smoothness, preference, flatten, plane_n, plane_o, &g1);
    if (patch != nullptr && !flatten && g1 > use_tol &&
        ((smoothness >= 2 && g2_mode == 0) || (smoothness == 1 && g1_mode == 0)) &&
        preference != 1)
    {
      if (topology == 0) {
        for (Nurb *owned : guide_owned) {
          BKE_nurb_free(owned);
        }
        return sheet_patch_fail(r_note, patch, "The single face missed the continuity tolerance");
      }
      BKE_nurb_free(patch);
      patch = nullptr;
    }
  }
  if (patch == nullptr && !flatten) {
    const int faces = split_hole(sheet, cu, hole, topology != 2);
    for (Nurb *owned : guide_owned) {
      BKE_nurb_free(owned);
    }
    if (faces <= 0) {
      return sheet_patch_fail(r_note, nullptr, "The hole could not be split into faces");
    }
    char info[128];
    BLI_snprintf(info,
                 sizeof(info),
                 "Single face was not used. Added %d faces, downgraded edges %d",
                 faces,
                 dropped);
    r_note.info = info;
    return true;
  }
  if (patch == nullptr) {
    for (Nurb *owned : guide_owned) {
      BKE_nurb_free(owned);
    }
    return sheet_patch_fail(r_note, nullptr, "Could not build the patch");
  }
  for (Object *ob : shaping) {
    if (ob == nullptr || ob->type != OB_EMPTY) {
      continue;
    }
    float mat[4][4], inv[4][4];
    BKE_object_to_mat4(sheet, mat);
    if (!invert_m4_m4(inv, mat)) {
      unit_m4(inv);
    }
    float co[3], nrm[3];
    BKE_object_to_mat4(ob, mat);
    mul_v3_m4v3(co, inv, mat[3]);
    copy_v3_v3(nrm, mat[2]);
    mul_mat3_m4_v3(inv, nrm);
    normalize_v3(nrm);
    pull_interior(patch, co, nrm, true);
  }
  if (!guides.is_empty()) {
    for (Nurb *guide : guides) {
      for (int k = 1; k < 6; k++) {
        float p[3];
        curve_at(guide, float(k) / 6.0f, p);
        float nrm[3] = {0, 0, 1};
        pull_interior(patch, p, nrm, false);
      }
    }
  }
  for (Nurb *owned : guide_owned) {
    BKE_nurb_free(owned);
  }
  BLI_addtail(&cu->nurb, patch);
  sheet_rebuild(sheet);
  int face_id = 0;
  const int idx = nurb_index(cu, patch);
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == idx) {
      face_id = face.face_id;
      break;
    }
  }
  collect_hole(cu, hole);
  if (face_id != 0 && !hole.is_empty()) {
    bind_hole(sheet, cu, face_id, hole);
  }
  char info[160];
  BLI_snprintf(info,
               sizeof(info),
               "Sheet patch G1 residual %.4f, downgraded edges %d, tolerance %.4f",
               g1,
               dropped,
               use_tol);
  r_note.info = info;
  return true;
}
