/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The one frame the local operations commit through (A1 of memo/local_ops_api_plan.md): the
 * offset, the pull, the draft, the delete-face heals, the planar shell, the variable fillet and
 * the planar split. Modeled on the contract of: the call either
 * commits, or leaves the body as it was and says why, as one of
 * - refused: this kind of input is not done here, nothing was changed;
 * - event: it needs a change of topology there is no route for here;
 * - failed: it was done and the result is not a valid body, so it went back.
 * The frame takes the snapshot the body works against and goes back to, runs the body, and checks
 * what the body asked it to (one closed solid, an exact volume, the intent of the edit, a full
 * validation) before it lets the result stand.
 * Part of sheet_kernel.cc; included after the body fragments whose snapshot it takes and
 * before the shell fragments, the first of the operators that use it.
 */

static bool sheet_mass_volume(Curve *cu, double &r_volume);

/** What a pull or a draft was asked to do with its faces, for its intent check. */
struct SheetFaceIntent {
  /** The faces asked for, as in the sheet before the edit. */
  Span<int> faces;
  enum class Kind : char { Moved, Tilted } kind = Kind::Moved;
  /** Moved: by `distance` along `dir`; only the part along the face's normal is measured. */
  float3 dir{0.0f};
  float distance = 0.0f;
  /** Tilted: the face's normal turned by the size of `angle`. */
  float angle = 0.0f;
  Span<std::pair<int, float>> face_angles;
  const char *name = "edit";
};
/** sheet_faces_change.inc. */
static bool sheet_face_edit_intent(Curve *before,
                                   Curve *cu,
                                   const SheetFaceIntent &intent,
                                   const char **r_why);

/** Whether `ob` passes the checks of `check`. Also used on its own, for a body other than the one
 * the frame was given (the inside half of a split). */
SheetLocalResult sheet_local_verify(Object *ob, const SheetLocalCheck &check, Curve *before)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const bool why = std::getenv("SHEET_LOCAL_WHY") != nullptr;
  if (check.solid && (cu->sheet_kind != CU_SHEET_KIND_SOLID ||
                      (cu->sheet_flag & CU_SHEET_MISORIENTED) != 0 || sheet_open_edges(cu) != 0))
  {
    if (why) {
      fprintf(stderr,
              "SHEET_LOCAL_WHY op=%s kind=%d misoriented=%d open=%d\n",
              check.name,
              int(cu->sheet_kind),
              int((cu->sheet_flag & CU_SHEET_MISORIENTED) != 0),
              sheet_open_edges(cu));
    }
    return SheetLocalResult::failed(check.why);
  }
  if (check.has_volume) {
    double after = 0.0;
    if (!sheet_mass_volume(cu, after) ||
        fabs(after - check.volume) > check.volume_rel * std::max(1.0, fabs(check.volume)))
    {
      if (why) {
        fprintf(stderr,
                "SHEET_LOCAL_WHY op=%s volume=%.9g want=%.9g\n",
                check.name,
                after,
                check.volume);
      }
      return SheetLocalResult::failed(check.why);
    }
  }
  if (check.validate_stage != nullptr) {
    if (!sheet_validate_forced(ob, check.validate_stage)) {
      return SheetLocalResult::failed(check.validate_why ? check.validate_why : check.why);
    }
  }
  if (check.intent && before != nullptr) {
    const char *intent_why = check.why;
    if (!check.intent(before, &intent_why)) {
      return SheetLocalResult::failed(intent_why);
    }
  }
  return SheetLocalResult::done();
}

bool sheet_split_verify(Object *outer, Object *inner, Curve *before, const char **r_error)
{
  SheetMass original, halves[2];
  if (!sheet_mass_compute(before, original) || !original.closed || original.failed_faces != 0 ||
      !(original.volume > 0.0))
  {
    *r_error = "Slice needs a nonempty closed solid";
    return false;
  }
  SheetLocalCheck check;
  check.solid = true;
  check.why = "A half of the slice did not close";
  check.validate_stage = "slice.check";
  Object *parts[2] = {outer, inner};
  const double tiny = std::max(1.0e-15, original.volume * 1.0e-10);
  for (int i = 0; i < 2; i++) {
    if (!sheet_local_verify(parts[i], check, nullptr).ok() ||
        !sheet_mass_compute(id_cast<Curve *>(parts[i]->data), halves[i]) || !halves[i].closed ||
        halves[i].failed_faces != 0 || !(halves[i].volume > tiny))
    {
      *r_error = "The cutter does not produce two nonempty closed solids";
      return false;
    }
  }
  if (fabs(halves[0].volume + halves[1].volume - original.volume) >
      1.0e-5 * std::max(original.volume, 1.0e-6))
  {
    *r_error = "The halves of the slice do not conserve the body's volume";
    return false;
  }
  return true;
}

/**
 * Run `body` on `ob` and let what it did stand only when it says it is done and the checks it
 * asked for hold; otherwise put `ob` back as it was. The body gets the sheet as it was before it,
 * a snapshot it may read (and go back to itself, for a second route), and the checks to fill in.
 */
/**
 * What the delta log of the running epoch says from `mark` on: the call's own links. A link that
 * reaches an element the sheet no longer has is history of the call, not of the body, and is not
 * counted, as the epoch's audit does not count it.
 */
SheetLocalTrack sheet_local_track_since(Curve *cu,
                                               const int mark,
                                               const int faces_before,
                                               const Map<int, char> &start)
{
  SheetLocalTrack track;
  track.faces_before = faces_before;
  track.faces_after = BLI_listbase_count(&cu->sheet_faces);
  const SheetDeltaState *state = sheet_delta_of(cu);
  if (state == nullptr || mark < 0) {
    return track;
  }
  Map<int, char> now;
  sheet_delta_collect(cu, now);
  Set<int> successors;
  Set<int> removed;
  for (int i = mark; i < state->log.size(); i++) {
    const SheetDeltaEvent &event = state->log[i];
    if (event.type == 'r') {
      removed.add(event.a);
    }
    else if (event.type == 'o') {
      track.generated += now.contains(event.a);
    }
    else if (event.type == 'l') {
      successors.add(event.a);
      if (!now.contains(event.b)) {
        continue;
      }
      switch (event.rel) {
        case SREL_SPLIT:
          track.split++;
          break;
        case SREL_MERGED:
          track.merged++;
          break;
        case SREL_MODIFIED:
          track.modified++;
          break;
        default:
          track.generated++;
          break;
      }
    }
  }
  for (const int id : removed) {
    const char *kind = start.lookup_ptr(id);
    track.removed += kind != nullptr && ELEM(*kind, SE_FACE, SE_EDGE, SE_VERT) &&
                     !now.contains(id) && !successors.contains(id);
  }
  return track;
}
