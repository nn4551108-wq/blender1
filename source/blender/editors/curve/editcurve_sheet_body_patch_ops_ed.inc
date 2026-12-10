/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_patch_ops.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static wmOperatorStatus sheet_patch_apply(bContext *C,
                                          wmOperator *op,
                                          Object *sheet,
                                          const SheetPatchSettings &s,
                                          Vector<int> *r_hole_ids,
                                          Vector<int> *r_hole_levels);

static SheetPatchSettings sheet_patch_settings(wmOperator *op)
{
  SheetPatchSettings s;
  s.method = RNA_enum_get(op->ptr, "method");
  s.topology = RNA_enum_get(op->ptr, "topology");
  s.preference = RNA_enum_get(op->ptr, "preference");
  s.smoothness = RNA_enum_get(op->ptr, "smoothness");
  s.g1_mode = RNA_enum_get(op->ptr, "non_g1");
  s.g2_mode = RNA_enum_get(op->ptr, "non_g2");
  s.tol = RNA_float_get(op->ptr, "tolerance");
  RNA_int_get_array(op->ptr, "continuity_edges", s.edges);
  return s;
}

bool ed_sheet_patch_preview(bContext *C,
                            wmOperator *op,
                            const Span<int> levels,
                            ListBaseT<Nurb> &r_surfaces,
                            Vector<float3> &r_anchors,
                            Vector<int> &r_levels,
                            Vector<int> &r_caps)
{
  Object *sheet = CTX_data_active_object(C);
  if (!ed_sheet_is_body(sheet)) {
    return false;
  }
  Curve *original = id_cast<Curve *>(sheet->data);
  Curve *copy = id_cast<Curve *>(
      BKE_id_copy_ex(nullptr, &original->id, nullptr, LIB_ID_COPY_LOCALIZE));
  if (copy == nullptr) {
    return false;
  }
  /* The builder reads the active sheet and selected guides synchronously. Restore the data
   * before any notification, draw or event can run, including every failure path. */
  struct RestoreData {
    Object *object;
    Curve *original;
    Curve *copy;
    ~RestoreData()
    {
      object->data = &original->id;
      BKE_id_free(nullptr, copy);
    }
  } restore{sheet, original, copy};
  sheet->data = &copy->id;
  const int before = BLI_listbase_count(&copy->nurb);
  SheetPatchSettings s = sheet_patch_settings(op);
  s.method = 0;
  s.preview = true;
  for (int i = 0; i < std::min(int(levels.size()), 16); i++) {
    s.edges[i] = levels[i];
  }
  if (sheet_patch_apply(C, op, sheet, s, nullptr, nullptr) != OPERATOR_FINISHED) {
    return false;
  }
  IDProperty *chips = copy->id.properties ?
                          IDP_GetPropertyFromGroup(copy->id.properties, "sheet_patch_chips") :
                          nullptr;
  if (chips == nullptr || chips->type != IDP_ARRAY || chips->len < 21) {
    return false;
  }
  const float *data = static_cast<const float *>(IDP_array_voidp_get(chips));
  for (int i = 0; i + 6 < chips->len; i += 7) {
    r_anchors.append(float3(data + i));
    r_levels.append(int(data[i + 3]));
    r_caps.append(int(data[i + 4]));
  }
  int index = 0;
  for (const Nurb &nu : copy->nurb) {
    if (index++ < before) {
      continue;
    }
    Nurb *result = BKE_nurb_duplicate(&nu);
    BKE_nurbs_cached_UV_mesh_clear(result, true);
    for (int i = 0; i < result->pntsu * result->pntsv; i++) {
      mul_m4_v3(sheet->object_to_world().ptr(), result->bp[i].vec);
    }
    BLI_addtail(&r_surfaces, result);
  }
  return !BLI_listbase_is_empty(&r_surfaces);
}

static void sheet_patch_refs_store(Curve *cu,
                                   CurveHistStep *step,
                                   const Span<int> hole_ids,
                                   const Span<int> face_ids);

wmOperatorStatus ed_sheet_patch_exec(bContext *C, wmOperator *op)
{
  Object *sheet = CTX_data_active_object(C);
  if (!ed_sheet_is_body(sheet)) {
    BKE_report(op->reports, RPT_ERROR, "The active object is not a sheet");
    return OPERATOR_CANCELLED;
  }
  const SheetPatchSettings s = sheet_patch_settings(op);
  Curve *cu = id_cast<Curve *>(sheet->data);
  const Set<int> before = sheet_face_ids(cu);
  Vector<int> hole_ids, hole_levels;
  const wmOperatorStatus st = sheet_patch_apply(C, op, sheet, s, &hole_ids, &hole_levels);
  if (st != OPERATOR_FINISHED || s.method != 0 || hole_ids.is_empty()) {
    return st;
  }
  /* Kept as a construction step on the sheet: its hole by edge, each edge's level and the faces
 * it made, so its chips can change an edge later and it is made again. */
  Vector<int> made;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (!before.contains(face.face_id)) {
      made.append(face.face_id);
    }
  }
  EdCurveHistParams params{};
  params.profile = s.smoothness;
  params.operation = s.preference;
  params.reverse = s.topology;
  params.count = s.g1_mode;
  params.degree = s.g2_mode;
  params.tol_g0 = s.tol;
  ed_curve_history_append_sheet_patch(C, sheet, hole_ids, hole_levels, made, params);
  if (Curve *patched = id_cast<Curve *>(sheet->data)) {
    if (CurveHistStep *step = patched->hist_steps.last()) {
      if (step->type == CU_HIST_SHEET_PATCH) {
        sheet_patch_refs_store(patched, step, hole_ids, made);
      }
    }
  }
  return st;
}

/** Name the hole edges and the faces a patch made by their tags. Edge refs come first. */
static void sheet_patch_refs_store(Curve *cu,
                                   CurveHistStep *step,
                                   const Span<int> hole_ids,
                                   const Span<int> face_ids)
{
  for (CurveHistRef &ref : listbase_typed<CurveHistRef>(step->refs).items_mutable()) {
    BLI_remlink(&step->refs, &ref);
    MEM_freeN(&ref);
  }
  Vector<CurveHistRef> refs;
  sheet_refs_of_edges(cu, hole_ids, refs);
  Vector<CurveHistRef> faces;
  sheet_refs_of_faces(cu, face_ids, faces);
  refs.extend(faces);
  for (const CurveHistRef &src : refs) {
    CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
    *ref = src;
    ref->next = ref->prev = nullptr;
    BLI_addtail(&step->refs, ref);
  }
}

/** #sheet_patch_fill with what is selected, reported and tagged as an operator does. */
static wmOperatorStatus sheet_patch_apply(bContext *C,
                                          wmOperator *op,
                                          Object *sheet,
                                          const SheetPatchSettings &s,
                                          Vector<int> *r_hole_ids,
                                          Vector<int> *r_hole_levels)
{
  Vector<Object *> selected;
  if (s.method != 0 || s.use_selection) {
    Vector<PointerRNA> ptrs;
    CTX_data_selected_objects(C, &ptrs);
    for (const PointerRNA &ptr : ptrs) {
      selected.append(static_cast<Object *>(ptr.data));
    }
  }
  SheetPatchNote note;
  if (!sheet_patch_fill(sheet, s, selected, r_hole_ids, r_hole_levels, note)) {
    BKE_report(op->reports, RPT_ERROR, note.err);
    return OPERATOR_CANCELLED;
  }
  if (!note.info.empty()) {
    BKE_report(op->reports, RPT_INFO, note.info.c_str());
  }
  if (!s.preview) {
    sheet_tag(C, sheet);
  }
  return OPERATOR_FINISHED;
}
