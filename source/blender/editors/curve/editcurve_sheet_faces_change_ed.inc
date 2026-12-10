/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The editor part of sheet_faces_change.inc: what the operators and the interface need, kept
 * apart from the kernel part so that it can leave the editors (GN3 of
 * memo/geometry_nodes_port_plan.md).
 */

/** One face of a #sheet_faces_change and what to do with it. */
struct SheetFaceChange {
  enum class Kind : char { Offset, Pull, Taper, Delete };
  int face_id = 0;
  Kind kind = Kind::Offset;
  /** Offset and Pull: the distance, along the outward normal. Taper: the angle, in radians. */
  float value = 0.0f;
  /** Taper: the neutral face it hinges on. */
  int hinge_id = 0;
  /** Offset: the faces tangent to it go with it. */
  bool tangent = true;
};

/** The faces of one call that go to their solver together, and what they share. */
struct SheetFaceGroup {
  SheetFaceChange::Kind kind;
  float value;
  int hinge_id;
  bool tangent;
  Vector<int> faces;
};

/** The changes in groups that share their parameters, in the order each first comes. A pull and a
 * delete take one face at a time. */
static Vector<SheetFaceGroup> sheet_face_groups(const Span<SheetFaceChange> changes)
{
  Vector<SheetFaceGroup> groups;
  for (const SheetFaceChange &change : changes) {
    SheetFaceGroup *into = nullptr;
    if (ELEM(change.kind, SheetFaceChange::Kind::Offset, SheetFaceChange::Kind::Taper)) {
      for (SheetFaceGroup &group : groups) {
        if (group.kind == change.kind && group.value == change.value &&
            group.hinge_id == change.hinge_id && group.tangent == change.tangent)
        {
          into = &group;
          break;
        }
      }
    }
    if (into == nullptr) {
      groups.append({change.kind, change.value, change.hinge_id, change.tangent, {}});
      into = &groups.last();
    }
    into->faces.append(change.face_id);
  }
  return groups;
}

/**
 * Change the faces of `changes` on `ob`, each as it says, in one frame: the whole call commits,
 * or the body is as it was. One kind of change per call so far. `r_groups` gets the groups as
 * they ran, for the steps of the history; `r_rounds` the fillets a taper made again.
 */
static SheetLocalResult sheet_faces_change(Object *ob,
                                           const Span<SheetFaceChange> changes,
                                           Vector<SheetFaceGroup> *r_groups = nullptr,
                                           Vector<int> *r_rounds = nullptr)
{
  if (changes.is_empty()) {
    return SheetLocalResult::refused("Change needs a face");
  }
  for (const SheetFaceChange &change : changes) {
    if (change.kind != changes[0].kind) {
      return SheetLocalResult::refused("One kind of change at a time so far");
    }
    if (face_by_id(id_cast<Curve *>(ob->data), change.face_id) == nullptr) {
      return SheetLocalResult::refused("Change needs faces of the sheet");
    }
  }
  const Vector<SheetFaceGroup> groups = sheet_face_groups(changes);
  if (r_groups != nullptr) {
    *r_groups = groups;
  }
  auto run = [&](const SheetFaceGroup &group) -> SheetLocalResult {
    Curve *cu = id_cast<Curve *>(ob->data);
    for (const int id : group.faces) {
      if (face_by_id(cu, id) == nullptr) {
        return SheetLocalResult::failed("A face of the change is gone after an earlier one");
      }
    }
    const char *why = "The change failed";
    bool ok = false;
    switch (group.kind) {
      case SheetFaceChange::Kind::Offset:
        ok = sheet_offset_faces(ob, group.faces, group.value, group.tangent, &why);
        break;
      case SheetFaceChange::Kind::Pull:
        ok = sheet_pull_apply(ob, group.faces[0], group.value, &why);
        break;
      case SheetFaceChange::Kind::Taper:
        ok = sheet_draft_faces(ob, group.faces, group.hinge_id, group.value, &why, r_rounds);
        break;
      case SheetFaceChange::Kind::Delete:
        ok = sheet_heal_is_planar(cu, group.faces[0]) ?
                 sheet_heal_planar_face(ob, group.faces[0], &why) :
                 sheet_heal_between_planes(ob, group.faces[0], &why);
        break;
    }
    return ok ? SheetLocalResult::done() : SheetLocalResult::failed(why);
  };
  /* One offset, pull or taper group is what the operators send: its own frame is all there is to
   * it. A heal between planes changes the sheet before it finds it cannot close, so a delete is
   * always framed here. */
  if (groups.size() == 1 && groups[0].kind != SheetFaceChange::Kind::Delete) {
    /* The solver's own frame said what it did. */
    SheetLocalResult result = run(groups[0]);
    if (result.ok() && sheet_state().has_local_last) {
      result.track = sheet_state().local_last;
    }
    return result;
  }
  return sheet_local_commit(ob, [&](Curve * /*before*/, SheetLocalCheck &check) {
    check.name = "faces-change";
    for (const SheetFaceGroup &group : groups) {
      const SheetLocalResult result = run(group);
      if (!result.ok()) {
        return result;
      }
    }
    return SheetLocalResult::done();
  });
}

static wmOperatorStatus sheet_faces_change_exec(bContext *C, wmOperator *op)
{
  KProfile profile("faces_change");
  const char *err = "Change failed";
  Object *ob = nullptr;
  if (sheet_active(C, &ob, &err) != OPERATOR_FINISHED) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  sheet_rebuild(ob);
  const SheetFaceChange::Kind kind = SheetFaceChange::Kind(RNA_enum_get(op->ptr, "kind"));
  int ids[16];
  float values[16];
  RNA_int_get_array(op->ptr, "face_ids", ids);
  RNA_float_get_array(op->ptr, "values", values);
  Vector<SheetFaceChange> changes;
  for (int i = 0; i < 16; i++) {
    if (ids[i] == 0) {
      continue;
    }
    SheetFaceChange change;
    change.face_id = ids[i];
    change.kind = kind;
    change.value = values[i];
    change.hinge_id = RNA_int_get(op->ptr, "neutral_id");
    change.tangent = RNA_boolean_get(op->ptr, "tangent");
    changes.append(change);
  }
  /* The steps name the faces as they were before the call. */
  Curve *snapshot = sheet_snapshot(ob);
  if (snapshot == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Could not save the sheet before the change");
    return OPERATOR_CANCELLED;
  }
  BLI_SCOPED_DEFER([&]() { BKE_id_free(nullptr, snapshot); });
  Vector<SheetFaceGroup> groups;
  Vector<int> rounds;
  const SheetLocalResult result = sheet_faces_change(ob, changes, &groups, &rounds);
  profile.stage("change");
  sheet_tag(C, ob);
  if (!result.ok()) {
    BKE_report(op->reports, RPT_ERROR, result.why ? result.why : "Change failed");
    return OPERATOR_CANCELLED;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = std::max(sheet_tol_of(cu), sheet_sample_tol(cu));
  static const char *stages[] = {"offset.commit", "pull.commit", "draft.commit", "delete-face.commit"};
  for (const SheetFaceGroup &group : groups) {
    Vector<CurveHistRef> refs;
    CurveHistRef ref;
    switch (group.kind) {
      case SheetFaceChange::Kind::Offset: {
        Vector<int> moved;
        k_gather_offset_faces(snapshot, group.faces, group.tangent, tol, moved);
        for (const int id : moved) {
          sheet_ref_make(snapshot, id, CU_SHEET_TAG_FACE, ref);
          refs.append(ref);
          if (face_by_id(cu, id) != nullptr) {
            sheet_delta_link(cu, id, id, SREL_MODIFIED);
          }
        }
        ed_curve_history_append_sheet_faces(
            C, ob, CU_HIST_SHEET_OFFSET_FACE, refs, group.value, 0.0f, group.tangent ? 1 : 0);
        break;
      }
      case SheetFaceChange::Kind::Pull:
        sheet_refs_of_faces(snapshot, group.faces, refs);
        sheet_delta_link(cu, group.faces[0], group.faces[0], SREL_MODIFIED);
        ed_curve_history_append_sheet_faces(C, ob, CU_HIST_SHEET_PULL, refs, group.value, 0.0f, 0);
        break;
      case SheetFaceChange::Kind::Taper:
        sheet_ref_make(snapshot, group.hinge_id, CU_SHEET_TAG_FACE, ref);
        refs.append(ref);
        for (const int id : group.faces) {
          if (face_by_id(cu, id) != nullptr) {
            sheet_delta_link(cu, id, id, SREL_MODIFIED, SROLE_DRAFT);
            sheet_ref_make(snapshot, id, CU_SHEET_TAG_FACE, ref);
            refs.append(ref);
          }
        }
        for (const int id : rounds) {
          sheet_ref_make(cu, id, CU_SHEET_TAG_FACE, ref);
          refs.append(ref);
        }
        ed_curve_history_append_sheet_faces(C, ob, CU_HIST_SHEET_DRAFT, refs, 0.0f, group.value, 0);
        break;
      case SheetFaceChange::Kind::Delete:
        /* A geometric delete, as the delete operator's: no step. */
        break;
    }
  }
  sheet_validate(ob, stages[int(kind)]);
  sheet_tag(C, ob);
  const SheetLocalTrack &t = result.track;
  BKE_reportf(op->reports,
              RPT_INFO,
              "Changed %d face(s) in %d group(s): faces %d -> %d, split %d, merged %d, made %d, "
              "modified %d, removed %d",
              int(changes.size()),
              int(groups.size()),
              t.faces_before,
              t.faces_after,
              t.split,
              t.merged,
              t.generated,
              t.modified,
              t.removed);
  profile.ok = true;
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_faces_change(wmOperatorType *ot)
{
  ot->name = "Change Sheet Faces";
  ot->idname = "SURFACE_OT_sheet_faces_change";
  ot->description =
      "Change a set of faces in one call, each with its own value: offset or pull by a distance, "
      "draft by an angle about a neutral face, or delete. The whole call is made, or the body is "
      "left as it was";
  ot->exec = sheet_faces_change_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  static const EnumPropertyItem kinds[] = {
      {int(SheetFaceChange::Kind::Offset), "OFFSET", 0, "Offset", "Along the outward normal; tangent faces go along"},
      {int(SheetFaceChange::Kind::Pull), "PULL", 0, "Pull", "Along the outward normal, the faces around following"},
      {int(SheetFaceChange::Kind::Taper), "DRAFT", 0, "Draft", "Turn about where the face meets the neutral face"},
      {int(SheetFaceChange::Kind::Delete), "DELETE", 0, "Delete", "Close the opening from the faces around"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  RNA_def_enum(ot->srna, "kind", kinds, 0, "Kind", "What to do with every face of the call");
  static const int none[16] = {0};
  RNA_def_int_array(ot->srna, "face_ids", 16, none, 0, 1000000, "Faces", "The faces; zero ends the list", 0, 1000);
  static const float zero[16] = {0.0f};
  RNA_def_float_array(ot->srna,
                      "values",
                      16,
                      zero,
                      -1000.0f,
                      1000.0f,
                      "Values",
                      "Per face: the distance of an offset or a pull, the angle of a draft in radians",
                      -10.0f,
                      10.0f);
  RNA_def_int(ot->srna, "neutral_id", 0, 0, 1000000, "Neutral Face", "The face a draft hinges on", 0, 1000);
  RNA_def_boolean(ot->srna, "tangent", true, "Tangent Chain", "An offset takes the faces tangent to each face with it");
}

/**
 * What the most recent local operation that stood did to the body (A3): the counts of the call's
 * own topology delta. Read-only; it reports them as one line `SHEET_LOCAL_LAST ...`, and as the
 * info report, for a script to read back.
 */
static wmOperatorStatus sheet_local_last_exec(bContext *C, wmOperator *op)
{
  if (!sheet_state().has_local_last) {
    BKE_report(op->reports, RPT_WARNING, "No local operation has stood yet");
    return OPERATOR_CANCELLED;
  }
  const SheetLocalTrack &t = sheet_state().local_last;
  char line[256];
  BLI_snprintf(line,
               sizeof(line),
               "SHEET_LOCAL_LAST faces_before=%d faces_after=%d split=%d merged=%d generated=%d "
               "modified=%d removed=%d",
               t.faces_before,
               t.faces_after,
               t.split,
               t.merged,
               t.generated,
               t.modified,
               t.removed);
  printf("%s\n", line);
  fflush(stdout);
  BKE_report(op->reports, RPT_INFO, line);
  /* And as the scene's system property `sheet_local_last`, the seven counts in the order of the
   * line, for a script to read. */
  Scene *scene = CTX_data_scene(C);
  IDProperty *props = IDP_ID_system_properties_ensure(&scene->id);
  if (IDProperty *old = IDP_GetPropertyFromGroup(props, "sheet_local_last")) {
    IDP_FreeFromGroup(props, old);
  }
  const int values[7] = {
      t.faces_before, t.faces_after, t.split, t.merged, t.generated, t.modified, t.removed};
  IDP_AddToGroup(props, bke::idprop::create("sheet_local_last", Span<int>(values, 7)).release());
  return OPERATOR_FINISHED;
}

void SURFACE_OT_sheet_local_last(wmOperatorType *ot)
{
  ot->name = "Last Local Operation";
  ot->idname = "SURFACE_OT_sheet_local_last";
  ot->description =
      "Report how the most recent local operation changed the body: faces before and after, and "
      "how many elements were split, merged, made, modified and removed";
  ot->exec = sheet_local_last_exec;
  ot->flag = OPTYPE_REGISTER;
}
