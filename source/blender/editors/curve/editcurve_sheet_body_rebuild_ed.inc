/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_body_rebuild.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */
static int sheet_boolean_scene(bContext *C,
                               Object *ob,
                               int op_type,
                               const char **r_msg,
                               Vector<Object *> *r_tools = nullptr);

void ed_sheet_note_new_object(bContext *C, Object *ob)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr || ID_IS_LINKED(ob) ||
      ID_IS_LINKED(ob->data))
  {
    return;
  }
  sheet_rebuild(ob);
  sheet_delta_stage(ob, "new-object");
  sheet_tag(C, ob);
}

static void world_to_object(Object *dst, Nurb *nu)
{
  float inv[4][4];
  /* Parent and constraint included, same matrix the viewport uses. */
  if (!invert_m4_m4(inv, dst->object_to_world().ptr())) {
    unit_m4(inv);
  }
  const int n = nu->pntsu * std::max(nu->pntsv, 1);
  for (int i = 0; i < n; i++) {
    mul_m4_v3(inv, nu->bp[i].vec);
  }
}

bool ed_sheet_adopt_world(bContext *C, Object *sheet, Nurb *surf)
{
  if (!ed_sheet_is_body(sheet) || surf == nullptr || !is_face_nurb(surf) || ID_IS_LINKED(sheet) ||
      ID_IS_LINKED(sheet->data))
  {
    return false;
  }
  Curve *cu = id_cast<Curve *>(sheet->data);
  world_to_object(sheet, surf);
  BLI_addtail(&cu->nurb, surf);
  sheet_rebuild(sheet);
  sheet_tag(C, sheet);
  return true;
}

static int absorb_objects(bContext *C, Object *sheet)
{
  Vector<PointerRNA> selected;
  CTX_data_selected_objects(C, &selected);
  int added = 0;
  Curve *cu = id_cast<Curve *>(sheet->data);
  Vector<Object *> absorbed;
  /* The role each absorbed surface had, by its place in the sheet: its new faces take it, an
   * unset one included, so they do not start with the role of the sheet they join. */
  Vector<std::pair<int, int>> roles;
  for (const PointerRNA &ptr : selected) {
    Object *ob = static_cast<Object *>(ptr.data);
    if (ob == nullptr || ob == sheet || ob->type != OB_SURF || ob->data == nullptr) {
      continue;
    }
    Curve *src = id_cast<Curve *>(ob->data);
    int from_ob = 0;
    int src_index = -1;
    for (Nurb &nu : src->nurb) {
      src_index++;
      if (!is_face_nurb(&nu)) {
        continue;
      }
      Nurb *dup = BKE_nurb_duplicate(&nu);
      if (dup == nullptr) {
        continue;
      }
      object_to_object(ob, sheet, dup);
      roles.append({BLI_listbase_count(&cu->nurb),
                    bke::nurbs_quality::role_get(CTX_data_main(C), ob, src_index)});
      BLI_addtail(&cu->nurb, dup);
      added++;
      from_ob++;
    }
    if (from_ob > 0) {
      absorbed.append(ob);
    }
  }
  if (added > 0) {
    sheet_rebuild(sheet);
    for (const std::pair<int, int> &item : roles) {
      for (CurveSheetFace &face : cu->sheet_faces) {
        if (face.nu_index == item.first) {
          face.role = char(item.second);
        }
      }
    }
  }
  /* The faces now live in the sheet: hide the objects they came from (as H does), or the same
   * face shows twice and flickers. Alt+H brings them back. */
  if (!absorbed.is_empty()) {
    Main *bmain = CTX_data_main(C);
    Scene *scene = CTX_data_scene(C);
    ViewLayer *view_layer = CTX_data_view_layer(C);
    BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
    for (Object *ob : absorbed) {
      if (Base *base = BKE_view_layer_base_find(view_layer, ob)) {
        base->flag |= BASE_HIDDEN;
        base->flag &= ~BASE_SELECTED;
      }
    }
    BKE_view_layer_need_resync_tag(view_layer);
    DEG_id_tag_update(&scene->id, ID_RECALC_BASE_FLAGS);
    DEG_relations_tag_update(bmain);
    WM_event_add_notifier(C, NC_SCENE | ND_OB_VISIBLE, scene);
  }
  return added;
}
