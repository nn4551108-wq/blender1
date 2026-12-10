/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The operators on #ed_sheet_relief_raise (R3-R6 of memo/relief_plan.md): Raise Face, the press
 * of a sketch region followed by a raise (the fade route, called from the sketch side), and
 * their history steps.
 *
 * Part of sheet_kernel.cc; included after sheet_relief_raise.inc.
 */

int ed_sheet_far_face(Object *ob, const float dir[3])
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float3 d = math::normalize(float3(dir));
  float best = -1.0e30f;
  int found = 0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    float co[3];
    face_inside_point(cu, face.face_id, co);
    const float along = math::dot(math::transform_point(ob->object_to_world(), float3(co)), d);
    if (along > best) {
      best = along;
      found = face.face_id;
    }
  }
  return found;
}

int ed_sheet_ref_face_resolve(Object *ob, const CurveHistRef &ref)
{
  Vector<int> ids;
  if (ob == nullptr || ob->data == nullptr ||
      sheet_ref_resolve(id_cast<Curve *>(ob->data), ref, ids) == SREF_LOST || ids.is_empty())
  {
    return 0;
  }
  return ids.first();
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Press and raise (the fade)
 * \{ */

bool ed_sheet_loops_onto_face(Object *ob, const int face_id, Vector<Vector<float>> &loops)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const CurveSheetFace *face = face_by_id(cu, face_id);
  const Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (nu == nullptr || !is_face_nurb(nu)) {
    return false;
  }
  float3 normal;
  if (face_plane(cu, face, std::max(sheet_tol_of(cu), sheet_sample_tol(cu)), normal)) {
    /* A plane: the loops of a sketch put on it are on it already. */
    return true;
  }
  const float4x4 to_world = ob->object_to_world();
  const float4x4 to_local = math::invert(to_world);
  const float stol = sheet_sample_tol(cu);
  for (Vector<float> &loop : loops) {
    float2 seed(0.5f);
    for (int64_t i = 0; i + 2 < loop.size(); i += 3) {
      const float3 local = math::transform_point(to_local, float3(&loop[i]));
      float2 uv;
      project_point(nu, local, (i == 0) ? nullptr : &seed, stol, uv);
      float q[3];
      sheet_face_point(nu, uv.x, uv.y, q);
      copy_v3_v3(&loop[i], math::transform_point(to_world, float3(q)));
      seed = uv;
    }
  }
  return true;
}

int ed_sheet_relief_fade(Object *ob,
                         const int face_id,
                         const float *const *loops,
                         const int *counts,
                         const int loop_num,
                         const Vector<int> *loop_breaks,
                         const bool *raise_loop,
                         const SheetReliefParams &params,
                         const char **r_msg,
                         SheetReliefReport *r_report)
{
  if (!ed_sheet_relief_params_valid(params, r_msg)) {
    return -1;
  }
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    *r_msg = "The sketch is not on a sheet body";
    return -1;
  }
  Vector<Vector<float>> on_face(loop_num);
  Vector<const float *> on_face_ptrs(loop_num);
  for (int l = 0; l < loop_num; l++) {
    on_face[l] = Vector<float>(Span<float>(loops[l], int64_t(counts[l]) * 3));
  }
  if (!ed_sheet_loops_onto_face(ob, face_id, on_face)) {
    *r_msg = "The face is not on the body";
    return -1;
  }
  for (int l = 0; l < loop_num; l++) {
    on_face_ptrs[l] = on_face[l].data();
  }
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    *r_msg = "Could not save the sheet before the relief";
    return -1;
  }
  BLI_SCOPED_DEFER([&]() { BKE_id_free(nullptr, snapshot); });
  Vector<int> inner;
  const int pressed = ed_sheet_imprint_loops_pressed(
      ob, face_id, on_face_ptrs.data(), counts, loop_num, r_msg, &inner, loop_breaks);
  if (pressed < 1 || inner.size() != loop_num) {
    sheet_restore(ob, snapshot);
    if (pressed >= 1) {
      *r_msg = "A loop of the sketch did not make a region of its own";
    }
    return -1;
  }
  SheetReliefReport total;
  int raised = 0;
  for (int l = 0; l < loop_num; l++) {
    if (raise_loop != nullptr && !raise_loop[l]) {
      continue;
    }
    const int region = inner[l];
    raised++;
    SheetReliefReport report;
    if (ed_sheet_relief_raise(ob, region, params, r_msg, &report) < 0) {
      sheet_restore(ob, snapshot);
      return -1;
    }
    total.height = std::max(total.height, report.height);
    total.width = std::max(total.width, report.width);
    total.rows_u = std::max(total.rows_u, report.rows_u);
    total.rows_v = std::max(total.rows_v, report.rows_v);
    total.image_step = std::max(total.image_step, report.image_step);
  }
  if (r_report != nullptr) {
    *r_report = total;
  }
  *r_msg = "Pressed the regions in and raised them";
  return raised;
}

namespace sheet_op {

/**
 * Raise the face `face` names (#ed_sheet_relief_raise) by `p`: a pillow from its outline, or an
 * image faded out to it. On failure the body is as it was.
 */
Result pillow(Body &body,
                     const CurveHistRef &face,
                     const SheetReliefParams &p,
                     const Context &ctx)
{
  Call call(ctx);
  Object *host = call.body(body);
  Result r;
  const int face_id = ed_sheet_ref_face_resolve(host, face);
  if (face_id == 0) {
    r.lost_refs = 1;
    r.why = "the raised face is gone";
    call.finish(r);
    return r;
  }
  const char *msg = "Raise failed";
  r.ok = ed_sheet_relief_raise(host, face_id, p, &msg) >= 0;
  if (!r.ok) {
    r.why = msg;
  }
  call.finish(r);
  return r;
}
}  // namespace sheet_op
