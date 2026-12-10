/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_boolean.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/** The step id a Boolean run now is made under: the one that replays it, else the next. */
int ed_curve_history_step_id_now(bContext *C);

static int sheet_boolean_scene(bContext *C,
                               Object *sheet,
                               int op_type,
                               const char **r_msg,
                               Vector<Object *> *r_tools)
{
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  Vector<Object *> tools;
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob == nullptr || ob == sheet || ob->type != OB_SURF || ob->data == nullptr) {
      continue;
    }
    tools.append(ob);
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  if (tools.is_empty()) {
    Vector<int> faces = sheet_face_nurbs(cu, false);
    if (faces.size() < 2) {
      if (op_type == 0) {
        sheet_sew(sheet);
        sheet_assign_kind(cu);
        *r_msg = "Sewed the sheet";
        return 0;
      }
      *r_msg = "The sheet needs two faces";
      return -1;
    }
    Vector<int> second;
    second.append(faces[1]);
    Vector<int> first;
    first.append(faces[0]);
    return sheet_boolean_bodies(
        sheet, first, second, op_type, r_msg, cu->sheet_kind == CU_SHEET_KIND_SOLID);
  }
  if (r_tools != nullptr) {
    *r_tools = tools;
  }
  const int status = sheet_boolean_run(
      sheet, tools, op_type, ed_curve_history_step_id_now(C), r_msg);
  /* The tools go out of sight; the operators show the ones Keep Tools keeps again. */
  if (status >= 0) {
    for (Object *tool : tools) {
      tool->visibility_flag |= OB_HIDE_VIEWPORT;
      DEG_id_tag_update(&tool->id, ID_RECALC_SYNC_TO_EVAL);
    }
  }
  return status;
}

int ed_sheet_boolean_objects(bContext *C, Object *sheet, int op_type, const char **r_msg)
{
  const int status = sheet_boolean_scene(C, sheet, op_type, r_msg);
  /* This legacy entry does not own a snapshot. Do not label a failed attempt as
   * a rollback: the read-only audit must describe the state actually returned. */
  sheet_validate(sheet, status < 0 ? "boolean-objects.failed" : "boolean-objects.commit");
  return status;
}

bool ed_sheet_boolean_apply(
    Object *shell, Object *ob_b, Nurb *nu_a, Nurb *nu_b, const EdSSIResult *ssi, int trim_type)
{
  if (shell == nullptr || nu_a == nullptr || nu_b == nullptr || ssi == nullptr) {
    return false;
  }
  bool any_curve = false;
  for (const EdSSIResult *cur = ssi; cur != nullptr; cur = cur->next) {
    if (cur->count >= 2) {
      any_curve = true;
      break;
    }
  }
  if (!any_curve) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(shell->data);
  Nurb *local_b = nu_b;
  if (ob_b != nullptr && ob_b != shell) {
    Nurb *dup = BKE_nurb_duplicate(nu_b);
    if (dup == nullptr) {
      return false;
    }
    object_to_object(ob_b, shell, dup);
    if (trim_type == CU_TRIM_INTERIOR) {
      flip_face_nurb(dup);
    }
    BLI_addtail(&cu->nurb, dup);
    local_b = dup;
    /* The copy keeps the kind of the surface it was made from. */
    Curve *cu_b = (ob_b->type == OB_SURF) ? id_cast<Curve *>(ob_b->data) : nullptr;
    const CurveSheetCarrier *from = (cu_b != nullptr) ?
                                        nurb_carrier(cu_b, nurb_index(cu_b, nu_b)) :
                                        nullptr;
    if (from != nullptr) {
      float src_m[4][4], dst_m[4][4], dst_inv[4][4], xform[4][4];
      BKE_object_to_mat4(ob_b, src_m);
      BKE_object_to_mat4(shell, dst_m);
      if (!invert_m4_m4(dst_inv, dst_m)) {
        unit_m4(dst_inv);
      }
      mul_m4_m4m4(xform, dst_inv, src_m);
      CurveSheetCarrier *carrier = carrier_new(cu, nurb_index(cu, dup));
      carrier_kind_copy(carrier, from);
      carrier_transform(carrier, xform);
      if (trim_type == CU_TRIM_INTERIOR) {
        carrier_flip(carrier);
      }
    }
  }
  if (local_b == nu_a) {
    return false;
  }
  BLI_SCOPED_DEFER([&]() { sheet_validate(shell, "boolean-imprint.commit"); });
  sheet_rebuild(shell);
  const int first_id = cu->sheet_next_id;
  const int ia = nurb_index(cu, nu_a);
  const int ib = nurb_index(cu, local_b);
  if (ia < 0 || ib < 0) {
    return true;
  }
  int imprinted = 0;
  for (const EdSSIResult *cur = ssi; cur != nullptr; cur = cur->next) {
    if (cur->count < 2) {
      continue;
    }
    Vector<float> pts;
    world_points_to_local(shell, cur, pts);
    const int got_a = imprint_on_nu(shell, ia, pts, cur->closed);
    const int got_b = imprint_on_nu(shell, ib, pts, cur->closed);
    if (got_a != 0 && got_b != 0) {
      imprinted++;
    }
  }
  if (imprinted == 0) {
    sheet_sew(shell);
    sheet_assign_kind(cu);
    sheet_sync_trims(shell, cu);
    return true;
  }
  Vector<int> body_a;
  Vector<int> body_b;
  body_a.append(ia);
  body_b.append(ib);
  const int op_type = (trim_type == CU_TRIM_INTERIOR) ? 1 : 2;
  Vector<int> drop_faces;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    const bool in_a = face.nu_index == ia;
    const bool in_b = face.nu_index == ib;
    if (!in_a && !in_b) {
      continue;
    }
    float co[3];
    face_inside_point(cu, face.face_id, co);
    const bool inside = body_contains(cu, in_a ? body_b : body_a, co);
    const bool drop = (op_type == 1) ? (in_a ? inside : !inside) : !inside;
    if (drop) {
      drop_faces.append(face.face_id);
    }
  }
  for (const int face_id : drop_faces) {
    sheet_kef_face(cu, face_id);
  }
  sheet_sew(shell);
  sheet_assign_kind(cu);
  sheet_kind_cut_curves(cu, first_id, body_a, body_b);
  sheet_sync_trims(shell, cu);
  drop_faceless_nurbes(shell);
  return true;
}

bool ed_sheet_face_is_whole_nurb(Object *ob, const Nurb *nu)
{
  if (ob == nullptr || ob->data == nullptr || nu == nullptr) {
    return true;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int index = nurb_index(cu, const_cast<Nurb *>(nu));
  int users = 0;
  for (const CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index == index) {
      users++;
      if (!face_is_whole(cu, &face)) {
        return false;
      }
    }
  }
  return users <= 1;
}
