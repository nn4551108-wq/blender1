/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_shell_basis.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

static int face_id_for_nurb(Curve *cu, int nu_index, bool prefer_whole)
{
  int found = 0;
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index != nu_index) {
      continue;
    }
    if (prefer_whole && !face_has_hole(cu, face.face_id) && !face_all_imprint(cu, face.face_id)) {
      return face.face_id;
    }
    found = face.face_id;
  }
  return found;
}

Nurb *ed_sheet_edit_carrier(Object *ob, Nurb *nu)
{
  if (ob == nullptr || nu == nullptr || ob->data == nullptr) {
    return nu;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const int index = nurb_index(cu, nu);
  CurveSheetFace *chosen = nullptr;
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.nu_index != index) {
      continue;
    }
    if (face.flag & CU_SHEET_FACE_SELECT) {
      chosen = &face;
      break;
    }
    if (!face_is_whole(cu, &face)) {
      chosen = &face;
    }
    else if (chosen == nullptr) {
      chosen = &face;
    }
  }
  if (chosen == nullptr || face_is_whole(cu, chosen)) {
    return nu;
  }
  Nurb *dup = detach_face(ob, chosen);
  return (dup != nullptr) ? dup : nu;
}
