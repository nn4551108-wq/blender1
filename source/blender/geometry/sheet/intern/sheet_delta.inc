/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Where each element of a sheet came from (N0 of `memo/solid_feature_kernel_plan.md`).
 *
 * The ids of faces, loops, edges, vertices, curves and carriers come from one counter and never
 * come back, so the ids alone say which elements an operation made and which it removed. What
 * they do not say is how the new ones relate to the old: a face cut in two, an edge split at a
 * vertex, two faces merged into one, a fillet face made from an edge. The editing primitives
 * record those relations here as they happen, as in OCCT's `BRepTools_History`: Generated,
 * Modified (split), Removed. They are not recovered afterwards from the geometry.
 *
 * Time is cut into epochs at the stages #sheet_validate marks: an epoch starts at the elements
 * the last stage left and closes at the next one. Closing audits it:
 * - an id that was there and is gone must be removed by a primitive or have a successor;
 * - an id that is there and was not must have been handed out by #sheet_id;
 * - a stage that rolled back must leave exactly the ids it started with.
 * What the audit cannot check is the quality of the attribution, so it counts the new elements
 * that no primitive tied to an older one (`unsourced`). A new vertex the primitive did not
 * name is claimed from an edge or curve it lies on, when the epoch closes.
 *
 * Part of sheet_kernel.cc, before everything that hands out an id.
 */

/** The kinds of element that share the id counter. */
enum SheetElem : char {
  SE_NONE = 0,
  SE_FACE = 1,
  SE_LOOP = 2,
  SE_EDGE = 3,
  SE_VERT = 4,
  SE_CURVE = 5,
  SE_CARRIER = 6,
};

/** One thing that happened to the ids of a sheet, in the order it happened. */
struct SheetDeltaEvent {
  /** 'c' an id was handed out (`a`), 'r' an element was removed (`a`), 'l' a link `a` to `b`. */
  char type;
  /** For a link: a #SheetRel. */
  char rel;
  /** For a link: what the child is for, once the operation says (N1 gives these values a name). */
  char role;
  int a;
  int b;
  /**
   * For 'c': the source of the operation that handed the id out (see #SheetDeltaOp), kept here
   * because the epoch closes after the operation, when it is not running any more. For 'o' with
   * `rel` 'k': `b` is the number the root has inside that source.
   */
  int step = 0;
  int key = 0;
  short kind = 0;
};

/**
 * The epoch of one curve: the elements the last stage left (`baseline`), and the log of
 * everything since. A rollback puts the sheet back to a snapshot and also the counter of ids, so
 * the log is cut back to where the snapshot was taken: ids come again, and must not be confused
 * with the ones of the attempt that failed.
 */
struct SheetDeltaState {
  Map<int, char> baseline;
  Vector<SheetDeltaEvent> log;
  int next_id = 0;
  /** Counts the epochs of this curve: a snapshot is only good for the log of its own. */
  int epoch = 0;
  /**
   * What the running operation is, written to the tags of its roots: the construction step, and
   * what the new elements refer to (#CU_SHEET_SRC_SKETCH and so on) with the key of that.
   */
  int op_step = 0;
  short op_kind = 0;
  int op_key = 0;
  bool active = false;
  /** The parent and the relation the next ids belong to, set by a primitive around its work. */
  int ctx_parent = 0;
  char ctx_rel = SREL_GENERATED;
  char ctx_role = 0;
};

/** The log is always kept, since it writes the tags of the sheet. */
static bool sheet_delta_enabled()
{
  return true;
}

/** Whether the audit prints: CURVESHEET_DELTA or CURVESHEET_VALIDATE. */
static bool sheet_delta_report()
{
  static const bool enabled = []() {
    const char *delta = std::getenv("CURVESHEET_DELTA");
    const char *validate = std::getenv("CURVESHEET_VALIDATE");
    const auto on = [](const char *value) {
      return value != nullptr && value[0] != '\0' && !(value[0] == '0' && value[1] == '\0');
    };
    return on(delta) || on(validate);
  }();
  return enabled;
}

/**
 * The epochs of the bodies by their session uid, and the marks of the snapshots taken of them
 * (#sheet_delta_snapshot_marks).
 */
struct SheetDeltaTables {
  Map<uint, SheetDeltaState> states;
  Map<const Curve *, std::pair<int, int>> marks;
};

/**
 * The tables the running operation logs into: a node's own (#sheet_op::Call), else the ones the
 * operators and the replay share on the main thread. A call on another thread outside of a node
 * has tables of its own thread, so it never meets the main thread's.
 */
static SheetDeltaTables &sheet_delta_tables()
{
  if (SheetDeltaTables *own = sheet_state().delta_tables) {
    return *own;
  }
  if (BLI_thread_is_main()) {
    static SheetDeltaTables shared;
    return shared;
  }
  static thread_local SheetDeltaTables loose;
  return loose;
}

static Map<uint, SheetDeltaState> &sheet_delta_states()
{
  return sheet_delta_tables().states;
}

/**
 * The epoch of `cu`. A curve that has none yet gets one at the elements it has, when `open`
 * says a primitive is about to change it: the first operation on a curve is audited too.
 */
static SheetDeltaState *sheet_delta_of(const Curve *cu, const bool open = false)
{
  if (!sheet_delta_enabled() || cu == nullptr) {
    return nullptr;
  }
  Map<uint, SheetDeltaState> &states = sheet_delta_states();
  SheetDeltaState *state = states.lookup_ptr(cu->id.session_uid);
  if ((state == nullptr || !state->active) && open) {
    sheet_delta_begin(cu);
    state = states.lookup_ptr(cu->id.session_uid);
  }
  return (state != nullptr && state->active) ? state : nullptr;
}

/** The kind of every element id of the sheet. */
void sheet_delta_collect(const Curve *cu, Map<int, char> &r_ids)
{
  r_ids.clear();
  for (const CurveSheetFace &e : cu->sheet_faces) {
    r_ids.add(e.face_id, SE_FACE);
  }
  for (const CurveSheetLoop &e : cu->sheet_loops) {
    r_ids.add(e.loop_id, SE_LOOP);
  }
  for (const CurveSheetEdge &e : cu->sheet_edges) {
    r_ids.add(e.edge_id, SE_EDGE);
  }
  for (const CurveSheetVertex &e : cu->sheet_verts) {
    r_ids.add(e.vert_id, SE_VERT);
  }
  for (const CurveSheetCurve &e : cu->sheet_curves) {
    r_ids.add(e.curve_id, SE_CURVE);
  }
  for (const CurveSheetCarrier &e : cu->sheet_carriers) {
    r_ids.add(e.carrier_id, SE_CARRIER);
  }
}

/** Start an epoch on `cu` at the elements it has now. */
void sheet_delta_begin(const Curve *cu)
{
  if (!sheet_delta_enabled() || cu == nullptr) {
    return;
  }
  SheetDeltaState &state = sheet_delta_states().lookup_or_add_default(cu->id.session_uid);
  state.epoch++;
  state.log.clear();
  sheet_delta_collect(cu, state.baseline);
  state.next_id = cu->sheet_next_id;
  state.active = true;
  state.ctx_parent = 0;
  state.ctx_role = 0;
}

/** An id was handed out. A primitive that knows the parent has said so: #SheetDeltaParent. */
static void sheet_delta_created(const Curve *cu, const int id)
{
  SheetDeltaState *state = sheet_delta_of(cu, true);
  if (state == nullptr) {
    return;
  }
  state->log.append({'c', 0, 0, id, 0, state->op_step, state->op_key, state->op_kind});
  if (state->ctx_parent != 0) {
    state->log.append({'l', state->ctx_rel, state->ctx_role, state->ctx_parent, id});
  }
}

static void sheet_delta_removed(const Curve *cu, const int id)
{
  if (SheetDeltaState *state = sheet_delta_of(cu, true)) {
    state->log.append({'r', 0, 0, id, 0});
  }
}

/**
 * `id` has no parent by design: the operation itself is its source (a new extrusion, a face of
 * a sketch, an imported surface). N1 names that source in the tag.
 */
static void sheet_delta_root(const Curve *cu, const int id, const char role = 0)
{
  if (SheetDeltaState *state = sheet_delta_of(cu, true)) {
    state->log.append({'o', 0, role, id, 0});
  }
}

/**
 * The root `id` is number `number` of the source of the running operation, with `role`: a face
 * copied from a tool body has the number the face had in that body. Said after the root was made.
 */
static void sheet_delta_root_number(const Curve *cu, const int id, const int number, const char role)
{
  SheetDeltaState *state = sheet_delta_of(cu, true);
  if (state == nullptr) {
    return;
  }
  for (int i = int(state->log.size()) - 1; i >= 0; i--) {
    SheetDeltaEvent &event = state->log[i];
    if (event.type == 'o' && event.a == id) {
      event.rel = 'k';
      event.b = number;
      event.role = role;
      return;
    }
  }
}

/**
 * A vertex made while an edge was built has that edge as its source. Primitives that already
 * named the vertex are left alone. Said once, when the epoch closes, so every operator is covered.
 */
static int sheet_delta_claim_vertices(Curve *cu, SheetDeltaState &state, const Map<int, char> &now)
{
  int claimed = 0;
  Set<int> parents;
  for (const SheetDeltaEvent &event : state.log) {
    if (event.type == 'l') {
      parents.add(event.b);
    }
    else if (event.type == 'o') {
      parents.add(event.a);
    }
  }
  for (const auto item : now.items()) {
    if (item.value != SE_VERT || state.baseline.contains(item.key) || parents.contains(item.key)) {
      continue;
    }
    int parent = 0;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if ((edge.vert_a_id == item.key || edge.vert_b_id == item.key) && edge.edge_id != 0) {
        parent = edge.edge_id;
        break;
      }
    }
    if (parent == 0) {
      for (const CurveSheetCurve &curve : cu->sheet_curves) {
        if ((curve.vert_a_id == item.key || curve.vert_b_id == item.key) && curve.curve_id != 0) {
          parent = curve.curve_id;
          break;
        }
      }
    }
    if (parent != 0) {
      sheet_delta_link(cu, parent, item.key, SREL_GENERATED);
      claimed++;
    }
  }
  return claimed;
}

/** `parent` was made into `child`, both known to the primitive. */
void sheet_delta_link(const Curve *cu, const int parent, const int child, const char rel, const char role)
{
  /* A modified element keeps its id, so the link may name it twice. Any other self link is noise. */
  if (parent == 0 || child == 0 || (parent == child && rel != SREL_MODIFIED)) {
    return;
  }
  if (SheetDeltaState *state = sheet_delta_of(cu, true)) {
    state->log.append({'l', rel, role, parent, child});
  }
}

/** Where the log is now, to cut it back to when the sheet goes back to a snapshot. */
int sheet_delta_mark(const Curve *cu)
{
  SheetDeltaState *state = sheet_delta_of(cu, true);
  return state != nullptr ? int(state->log.size()) : -1;
}

static void sheet_delta_rewind(const Curve *cu, const int mark)
{
  SheetDeltaState *state = sheet_delta_of(cu);
  if (state != nullptr && mark >= 0 && mark <= state->log.size()) {
    state->log.resize(mark);
    state->ctx_parent = 0;
    state->ctx_role = 0;
  }
}

/**
 * `child` was made from the edge `edge` of `cu`, which is one edge however many coedges: it has
 * the sources of both sides, so it does not depend on which coedge the primitive was handed.
 * Called while both coedges are still there.
 */
static void sheet_delta_link_edge(
    const Curve *cu, const int edge, const int partner, const int child, const char role)
{
  sheet_delta_link(cu, edge, child, SREL_GENERATED, role);
  sheet_delta_link(cu, partner, child, SREL_GENERATED, role);
}

/**
 * The marks of the snapshots that #sheet_snapshot made, by the address of the copy: the log of
 * the curve the snapshot was taken from, as it was then. A restore from a snapshot of an older
 * epoch finds the log shorter than the mark and leaves it alone.
 */
Map<const Curve *, std::pair<int, int>> &sheet_delta_snapshot_marks()
{
  return sheet_delta_tables().marks;
}

void sheet_delta_snapshot_mark(const Curve *snap, const Curve *cu)
{
  const int mark = sheet_delta_mark(cu);
  if (mark >= 0) {
    sheet_delta_snapshot_marks().add_overwrite(snap, {mark, sheet_delta_of(cu)->epoch});
  }
}

/**
 * The sheet of `cu` went back to the snapshot `snap`. In the epoch it was taken in, the log is
 * cut back to where it was. After a stage the epoch is a different one and the elements it
 * started from are not the ones the sheet has now: it starts again from what the sheet is.
 */
void sheet_delta_snapshot_rewind(const Curve *snap, const Curve *cu)
{
  const std::pair<int, int> *mark = sheet_delta_snapshot_marks().lookup_ptr(snap);
  SheetDeltaState *state = sheet_delta_of(cu);
  if (mark == nullptr || state == nullptr) {
    return;
  }
  if (mark->second == state->epoch) {
    sheet_delta_rewind(cu, mark->first);
  }
  else {
    sheet_delta_begin(cu);
  }
}

/**
 * Everything that gets an id while this is alive is generated from, split from, or merged with
 * `parent`, as `rel` says. Nests: the innermost parent wins and the outer one is back at the end.
 */
struct SheetDeltaParent {
  const Curve *cu;
  int saved_parent = 0;
  char saved_rel = SREL_GENERATED;
  char saved_role = 0;

  SheetDeltaParent(const Curve *cu_in, const int parent, const char rel, const char role = 0)
      : cu(cu_in)
  {
    if (SheetDeltaState *state = sheet_delta_of(cu, true)) {
      saved_parent = state->ctx_parent;
      saved_rel = state->ctx_rel;
      saved_role = state->ctx_role;
      state->ctx_parent = parent;
      state->ctx_rel = rel;
      state->ctx_role = role;
    }
  }
  ~SheetDeltaParent()
  {
    if (SheetDeltaState *state = sheet_delta_of(cu)) {
      state->ctx_parent = saved_parent;
      state->ctx_rel = saved_rel;
      state->ctx_role = saved_role;
    }
  }
};

/**
 * The source of the roots made while this is alive: what the operation takes its elements from.
 * The previous source is back at the end.
 */
struct SheetDeltaOp {
  const Curve *cu;
  int saved_step = 0;
  short saved_kind = 0;
  int saved_key = 0;

  SheetDeltaOp(const Curve *cu_in, const int step, const short kind, const int key) : cu(cu_in)
  {
    if (SheetDeltaState *state = sheet_delta_of(cu, true)) {
      saved_step = state->op_step;
      saved_kind = state->op_kind;
      saved_key = state->op_key;
      state->op_step = step;
      state->op_kind = kind;
      state->op_key = key;
    }
  }
  ~SheetDeltaOp()
  {
    if (SheetDeltaState *state = sheet_delta_of(cu)) {
      state->op_step = saved_step;
      state->op_kind = saved_kind;
      state->op_key = saved_key;
    }
  }
};

/* The removal of an element from its list, with the removal recorded. */
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetFace> *list, CurveSheetFace *e)
{
  sheet_delta_removed(cu, e->face_id);
  BLI_remlink(list, e);
}
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetLoop> *list, CurveSheetLoop *e)
{
  sheet_delta_removed(cu, e->loop_id);
  BLI_remlink(list, e);
}
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetEdge> *list, CurveSheetEdge *e)
{
  sheet_delta_removed(cu, e->edge_id);
  BLI_remlink(list, e);
}
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetVertex> *list, CurveSheetVertex *e)
{
  sheet_delta_removed(cu, e->vert_id);
  BLI_remlink(list, e);
}
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetCurve> *list, CurveSheetCurve *e)
{
  sheet_delta_removed(cu, e->curve_id);
  BLI_remlink(list, e);
}
void sheet_unlink(Curve *cu, ListBaseT<CurveSheetCarrier> *list, CurveSheetCarrier *e)
{
  sheet_delta_removed(cu, e->carrier_id);
  BLI_remlink(list, e);
}

/** One line of a finding, in the form of the validation audit. */
struct SheetDeltaFinding {
  const char *kind;
  int id;
  int other;
};

/**
 * The elements of the sheet now that `old_id` became: itself when it is still there, else what
 * it was split into or merged with, following the recorded links through elements that came
 * and went inside the epoch. Sorted by id, which is the order of creation: the order the
 * pieces were cut along the parent. Valid until the next #sheet_delta_stage.
 */
static void sheet_delta_descendants(const Curve *cu, const int old_id, Vector<int> &r_ids)
{
  r_ids.clear();
  SheetDeltaState *state = sheet_delta_of(cu);
  if (state == nullptr) {
    return;
  }
  Map<int, char> now;
  sheet_delta_collect(cu, now);
  Vector<int> stack;
  Set<int> seen;
  stack.append(old_id);
  while (!stack.is_empty()) {
    const int id = stack.pop_last();
    if (!seen.add(id)) {
      continue;
    }
    if (now.contains(id)) {
      r_ids.append(id);
      if (id != old_id) {
        continue;
      }
    }
    for (const SheetDeltaEvent &event : state->log) {
      if (event.type == 'l' && event.a == id) {
        stack.append(event.b);
      }
    }
  }
  std::sort(r_ids.begin(), r_ids.end());
}

/**
 * What `old_id` is now: the open epoch's successors, and the elements whose committed tag names
 * it as `parent_elem` (a split that a later stage already wrote down). The caller checks geometry.
 */
static void sheet_delta_lineage(const Curve *cu, const int old_id, Vector<int> &r_ids)
{
  if (cu == nullptr || old_id == 0) {
    return;
  }
  Vector<int> logged;
  sheet_delta_descendants(cu, old_id, logged);
  for (const int id : logged) {
    if (!r_ids.contains(id)) {
      r_ids.append(id);
    }
  }
  Vector<int> wave;
  Set<int> seen;
  wave.append(old_id);
  seen.add(old_id);
  while (!wave.is_empty()) {
    const int parent = wave.pop_last();
    for (const CurveSheetTag &row : cu->sheet_tags) {
      if (row.parent_elem != parent || !seen.add(row.elem_id)) {
        continue;
      }
      wave.append(row.elem_id);
      if (!r_ids.contains(row.elem_id)) {
        r_ids.append(row.elem_id);
      }
    }
  }
}

/* -------------------------------------------------------------------- */
/** \name Tags
 *
 * The rows of #Curve.sheet_tags are written here, when an epoch closes, from the log of the
 * primitives and never from geometry:
 * - a root takes the source of the operation that is running (#SheetDeltaOp);
 * - an element split off or generated from another takes that element's rows, with the position
 *   among its siblings (or 0, for a generated one) added to the path, and the role the link
 *   says if it says one;
 * - an element merged into another adds the rows of the one it merged into;
 * - a new element no primitive said anything about gets one row without a role.
 * The rows of elements that are gone are dropped; those of an old file get one row of no source.
 * \{ */

/** The same source, role and path: the second row says nothing new. */
static bool sheet_tag_same(const CurveSheetTag &a, const CurveSheetTag &b)
{
  return a.source_kind == b.source_kind && a.source_key == b.source_key && a.role == b.role &&
         a.step_id == b.step_id && a.sub_depth == b.sub_depth &&
         memcmp(a.sub_path, b.sub_path, sizeof(a.sub_path)) == 0;
}

static void sheet_tag_add(Vector<CurveSheetTag> &rows, const CurveSheetTag &row)
{
  for (const CurveSheetTag &it : rows) {
    if (sheet_tag_same(it, row)) {
      return;
    }
  }
  rows.append(row);
}

/** One step further down from the root: split `ordinal` of its siblings. */
static void sheet_tag_descend(CurveSheetTag &tag, const int ordinal)
{
  if (tag.sub_depth < 4) {
    tag.sub_path[tag.sub_depth++] = short(ordinal);
  }
  else {
    tag.sub_path[3] = short(ordinal);
  }
}

static bool sheet_tag_kind(const char kind)
{
  return kind == SE_FACE || kind == SE_EDGE || kind == SE_VERT;
}

static void sheet_tags_commit(Curve *cu, SheetDeltaState &state, const Map<int, char> &now)
{
  Map<int, Vector<CurveSheetTag>> pool;
  for (const CurveSheetTag &row : cu->sheet_tags) {
    CurveSheetTag copy = row;
    copy.next = copy.prev = nullptr;
    pool.lookup_or_add_default(row.elem_id).append(copy);
  }

  /* The position of each link among the splits of its parent, in the order they happened. */
  Map<int, int> split_next;
  Vector<int> ordinal(state.log.size(), 0);
  Vector<int> created;
  Map<int, int> made_by;
  Map<int, Vector<int>> into;
  for (int i = 0; i < state.log.size(); i++) {
    const SheetDeltaEvent &event = state.log[i];
    if (event.type == 'c') {
      created.append(event.a);
      made_by.add_overwrite(event.a, i);
    }
    else if (event.type == 'o') {
      into.lookup_or_add_default(event.a).append(i);
    }
    else if (event.type == 'l') {
      if (event.rel == SREL_SPLIT) {
        ordinal[i] = ++split_next.lookup_or_add(event.a, 0);
      }
      into.lookup_or_add_default(event.b).append(i);
    }
  }
  std::sort(created.begin(), created.end());

  for (const int id : created) {
    Vector<CurveSheetTag> rows;
    if (const Vector<int> *events = into.lookup_ptr(id)) {
      for (const int i : *events) {
        const SheetDeltaEvent &event = state.log[i];
        if (event.type == 'o') {
          const SheetDeltaEvent &made = state.log[made_by.lookup_default(id, i)];
          CurveSheetTag row = {};
          row.elem_id = id;
          row.role = (event.role == SROLE_UNKNOWN) ? 0 : event.role;
          row.step_id = made.step;
          row.source_kind = made.kind;
          row.source_key = made.key;
          if (event.rel == 'k') {
            /* A face of a tool body: the number of the tool and the number the face had in it,
             * so that two faces of one tool are not the same source. */
            row.source_key = (made.kind == CU_SHEET_SRC_TOOL) ?
                                 made.key * 4096 + clamp_i(event.b + 2048, 0, 4095) :
                                 event.b;
          }
          sheet_tag_add(rows, row);
        }
        else if (event.rel != SREL_MERGED) {
          const Vector<CurveSheetTag> *parent = pool.lookup_ptr(event.a);
          if (parent == nullptr) {
            continue;
          }
          for (const CurveSheetTag &from : *parent) {
            CurveSheetTag row = from;
            row.elem_id = id;
            row.parent_elem = event.a;
            if (event.role != 0 && event.role != SROLE_UNKNOWN) {
              row.role = event.role;
            }
            if (event.rel == SREL_SPLIT) {
              sheet_tag_descend(row, ordinal[i]);
            }
            else if (event.rel == SREL_GENERATED) {
              sheet_tag_descend(row, 0);
            }
            sheet_tag_add(rows, row);
          }
        }
      }
    }
    pool.add_overwrite(id, std::move(rows));
  }
  /* A merge adds what the element that went in knew to the one that stayed. */
  for (const SheetDeltaEvent &event : state.log) {
    if (event.type != 'l' || event.rel != SREL_MERGED) {
      continue;
    }
    const Vector<CurveSheetTag> *from = pool.lookup_ptr(event.a);
    if (from == nullptr) {
      continue;
    }
    Vector<CurveSheetTag> merged = pool.lookup_default(event.b, Vector<CurveSheetTag>());
    for (const CurveSheetTag &row : *from) {
      CurveSheetTag copy = row;
      copy.elem_id = event.b;
      copy.parent_elem = event.a;
      /* What went in is kept as a source; a merge that names a role says what the result is. */
      if (event.role != 0 && event.role != SROLE_UNKNOWN) {
        copy.role = event.role;
      }
      sheet_tag_add(merged, copy);
    }
    pool.add_overwrite(event.b, std::move(merged));
  }
  /* A face that stayed, pulled or drafted, keeps its source and takes the role the operation
   * named. */
  for (const SheetDeltaEvent &event : state.log) {
    if (event.type != 'l' || event.rel != SREL_MODIFIED || event.role == 0 ||
        event.role == SROLE_UNKNOWN)
    {
      continue;
    }
    Vector<CurveSheetTag> *rows = pool.lookup_ptr(event.b);
    if (rows == nullptr) {
      continue;
    }
    for (CurveSheetTag &row : *rows) {
      row.role = event.role;
    }
  }
  /* A new edge lies between two faces and is named by both: it has the sources of each, once.
   * What an operation said about an edge (a split, a fillet) is kept, and the role of what it
   * said is the role of the rows added. */
  for (const auto item : now.items()) {
    if (item.value != SE_EDGE || state.baseline.contains(item.key) ||
        !made_by.contains(item.key))
    {
      continue;
    }
    const CurveSheetEdge *edge = edge_by_id(cu, item.key);
    if (edge == nullptr) {
      continue;
    }
    const CurveSheetEdge *partner = (edge->partner_edge_id != 0) ?
                                        edge_by_id(cu, edge->partner_edge_id) :
                                        nullptr;
    Vector<CurveSheetTag> rows = pool.lookup_default(item.key, Vector<CurveSheetTag>());
    const short role = rows.is_empty() ? short(CU_SHEET_ROLE_INTERSECTION_EDGE) : rows[0].role;
    for (const int face : {edge->face_id, partner != nullptr ? partner->face_id : 0}) {
      const Vector<CurveSheetTag> *face_rows = (face != 0) ? pool.lookup_ptr(face) : nullptr;
      if (face_rows == nullptr) {
        continue;
      }
      for (const CurveSheetTag &from : *face_rows) {
        bool known = false;
        for (const CurveSheetTag &it : rows) {
          known |= it.source_kind == from.source_kind && it.source_key == from.source_key &&
                   it.step_id == from.step_id;
        }
        if (known) {
          continue;
        }
        CurveSheetTag row = from;
        row.elem_id = item.key;
        row.parent_elem = face;
        row.role = role;
        rows.append(row);
      }
    }
    pool.add_overwrite(item.key, std::move(rows));
  }

  /* A vertex takes a row from an edge that already has a source. Vertices with no such edge stay
   * unnamed. */
  for (const auto item : now.items()) {
    if (item.value != SE_VERT) {
      continue;
    }
    const Vector<CurveSheetTag> *have = pool.lookup_ptr(item.key);
    bool sourced = false;
    if (have != nullptr) {
      for (const CurveSheetTag &row : *have) {
        sourced |= row.source_kind != 0 || row.source_key != 0;
      }
    }
    if (sourced) {
      continue;
    }
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      if (edge.vert_a_id != item.key && edge.vert_b_id != item.key) {
        continue;
      }
      const Vector<CurveSheetTag> *edge_rows = pool.lookup_ptr(edge.edge_id);
      if (edge_rows == nullptr) {
        continue;
      }
      bool edge_sourced = false;
      for (const CurveSheetTag &row : *edge_rows) {
        edge_sourced |= row.source_kind != 0 || row.source_key != 0;
      }
      if (!edge_sourced) {
        continue;
      }
      Vector<CurveSheetTag> rows = pool.lookup_default(item.key, Vector<CurveSheetTag>());
      for (const CurveSheetTag &from : *edge_rows) {
        if (from.source_kind == 0 && from.source_key == 0) {
          continue;
        }
        CurveSheetTag copy = from;
        copy.elem_id = item.key;
        copy.parent_elem = edge.edge_id;
        sheet_tag_add(rows, copy);
      }
      pool.add_overwrite(item.key, std::move(rows));
      break;
    }
  }

  /* The list again: only elements that are there, each with at least one row. */
  BLI_freelistN(&cu->sheet_tags);
  Vector<int> ids;
  for (const auto item : now.items()) {
    if (sheet_tag_kind(item.value)) {
      ids.append(item.key);
    }
  }
  std::sort(ids.begin(), ids.end());
  for (const int id : ids) {
    Vector<CurveSheetTag> rows = pool.lookup_default(id, Vector<CurveSheetTag>());
    if (rows.is_empty()) {
      CurveSheetTag row = {};
      row.elem_id = id;
      /* An element of an old file has no source; a new one the operation did not name has the
       * operation as its source and no role. */
      const bool is_new = state.baseline.contains(id) == false;
      if (is_new && made_by.contains(id)) {
        const SheetDeltaEvent &made = state.log[made_by.lookup(id)];
        row.step_id = made.step;
        row.source_kind = made.kind;
        row.source_key = made.key;
      }
      rows.append(row);
    }
    for (CurveSheetTag &row : rows) {
      CurveSheetTag *out = MEM_callocN<CurveSheetTag>("CurveSheetTag");
      *out = row;
      out->next = out->prev = nullptr;
      out->elem_id = id;
      out->elem_kind = short(now.lookup(id));
      BLI_addtail(&cu->sheet_tags, out);
    }
  }
}

/** The rows of one element, in the order they are stored. */
static void sheet_tags_of(const Curve *cu, const int id, Vector<const CurveSheetTag *> &r_rows)
{
  r_rows.clear();
  for (const CurveSheetTag &row : cu->sheet_tags) {
    if (row.elem_id == id) {
      r_rows.append(&row);
    }
  }
}

/** \} */

/**
 * Close the epoch of `ob` at `stage`, audit it and start the next:
 * - an id that was there and is gone was removed by a primitive or has a successor;
 * - an id that is there and was not was handed out by #sheet_id;
 * - an id keeps its kind.
 * A stage that rolled back is audited like any other: the log was cut back with the sheet.
 */
void sheet_delta_stage(Object *ob, const char *stage)
{
  if (ob == nullptr || ob->data == nullptr || ob->type != OB_SURF || !sheet_delta_enabled() ||
      sheet_state().delta_quiet > 0)
  {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  SheetDeltaState *state = sheet_delta_of(cu);
  if (state == nullptr || cu->sheet_next_id < state->next_id) {
    /* The first stage of this curve, or the curve went back in time (undo): nothing to compare.
     * Elements of an old file that no tag names get a row without a source. */
    sheet_delta_begin(cu);
    if (SheetDeltaState *first = sheet_delta_of(cu)) {
      sheet_tags_commit(cu, *first, first->baseline);
    }
    return;
  }
  /* A vertex this epoch made that no edge or curve ends at is left over: the seam point of a
   * tool face the Boolean threw away, a corner a fillet cut back. It names nothing, and the next
   * position lookup could pick it up. It goes, with its removal in the log. An older one is left
   * for the stage that made it, so a rollback still ends where it began. */
  {
    Set<int> used;
    for (const CurveSheetEdge &edge : cu->sheet_edges) {
      used.add(edge.vert_a_id);
      used.add(edge.vert_b_id);
    }
    for (const CurveSheetCurve &curve : cu->sheet_curves) {
      used.add(curve.vert_a_id);
      used.add(curve.vert_b_id);
    }
    for (CurveSheetVertex &vert : listbase_typed<CurveSheetVertex>(cu->sheet_verts).items_mutable())
    {
      if (!used.contains(vert.vert_id) && !state->baseline.contains(vert.vert_id)) {
        sheet_unlink(cu, &cu->sheet_verts, &vert);
        MEM_freeN(&vert);
      }
    }
  }
  Map<int, char> now;
  sheet_delta_collect(cu, now);
  /* How many vertices only this closing step named, and below how many faces, edges and vertices
   * went with nothing they went into: what the operation itself did not say (N3). */
  const int claimed = sheet_delta_claim_vertices(cu, *state, now);

  Set<int> created, removed, has_successor, has_parent;
  int roots = 0;
  int generated = 0, split = 0, merged = 0, modified = 0;
  for (const SheetDeltaEvent &event : state->log) {
    if (event.type == 'c') {
      created.add(event.a);
    }
    else if (event.type == 'r') {
      removed.add(event.a);
    }
    else if (event.type == 'o') {
      has_parent.add(event.a);
      roots++;
    }
    else if (event.type == 'l') {
      has_successor.add(event.a);
      has_parent.add(event.b);
      /* Only links that reach elements the epoch ended with count: the others are history of
       * the operation, not of the sheet. */
      if (now.contains(event.b)) {
        switch (event.rel) {
          case SREL_SPLIT:
            split++;
            break;
          case SREL_MERGED:
            merged++;
            break;
          case SREL_MODIFIED:
            modified++;
            break;
          default:
            generated++;
            break;
        }
      }
    }
  }

  Vector<SheetDeltaFinding> findings;
  int vanished = 0, appeared = 0, unsourced = 0, dropped = 0;
  int unsourced_kind[8] = {};
  Map<int, int> edge_face;
  for (const CurveSheetEdge &e : cu->sheet_edges) {
    edge_face.add(e.edge_id, e.face_id);
  }
  for (const auto item : state->baseline.items()) {
    const int id = item.key;
    if (!now.contains(id)) {
      vanished++;
      if (!removed.contains(id) && !has_successor.contains(id)) {
        findings.append({"vanished-unrecorded", id, int(item.value)});
      }
      else if (!has_successor.contains(id) && ELEM(item.value, SE_FACE, SE_EDGE, SE_VERT)) {
        dropped++;
      }
    }
    else if (now.lookup(id) != item.value) {
      findings.append({"kind-changed", id, int(item.value)});
    }
  }
  for (const auto item : now.items()) {
    const int id = item.key;
    if (state->baseline.contains(id)) {
      continue;
    }
    appeared++;
    if (!created.contains(id)) {
      findings.append({"appeared-unrecorded", id, int(item.value)});
    }
    else if (!has_parent.contains(id)) {
      /* A loop, a curve or a carrier belongs to the faces and edges that use it, a new edge to its
       * face when that is new too: they are not sources of their own. */
      const char kind = item.value;
      const int *face = (kind == SE_EDGE) ? edge_face.lookup_ptr(id) : nullptr;
      bool owned = kind == SE_LOOP || kind == SE_CURVE || kind == SE_CARRIER ||
                   (face != nullptr && created.contains(*face) && has_parent.contains(*face));
      if (!owned && kind == SE_VERT) {
        /* A corner is made with the edge that ends there: it has the source of that edge. */
        for (const CurveSheetEdge &e : cu->sheet_edges) {
          if ((e.vert_a_id == id || e.vert_b_id == id) &&
              (has_parent.contains(e.edge_id) || (created.contains(e.face_id) && has_parent.contains(e.face_id))))
          {
            owned = true;
            break;
          }
        }
      }
      if (!owned) {
        unsourced++;
        unsourced_kind[int(kind)]++;
      }
    }
  }
  const int failures = int(findings.size());
  const bool report = sheet_delta_report();
  constexpr int max_printed = 20;
  int printed = 0;
  for (const SheetDeltaFinding &finding : findings) {
    if (!report || printed++ >= max_printed) {
      break;
    }
    fprintf(stderr,
            "CURVESHEET_DELTA_FAIL stage=%s kind=%s id=%d other=%d object=\"%s\"\n",
            stage,
            finding.kind,
            finding.id,
            finding.other,
            ob->id.name + 2);
  }
  if (report && failures > max_printed) {
    fprintf(stderr, "CURVESHEET_DELTA_SUPPRESSED stage=%s count=%d\n", stage, failures - max_printed);
  }
  if (report) {
  fprintf(stderr,
          "CURVESHEET_DELTA_%s stage=%s before=%d after=%d vanished=%d appeared=%d removed=%d "
          "generated=%d split=%d merged=%d modified=%d dropped=%d claimed=%d roots=%d "
          "unsourced=%d unsourced_f=%d unsourced_e=%d unsourced_v=%d object=\"%s\" failures=%d\n",
          failures == 0 ? "OK" : "SUMMARY",
          stage,
          int(state->baseline.size()),
          int(now.size()),
          vanished,
          appeared,
          int(removed.size()),
          generated,
          split,
          merged,
          modified,
          dropped,
          claimed,
          roots,
          unsourced,
          unsourced_kind[SE_FACE],
          unsourced_kind[SE_EDGE],
          unsourced_kind[SE_VERT],
          ob->id.name + 2,
          failures);
  }
  if (report && sheet_debug_enabled()) {
    for (const SheetDeltaEvent &event : state->log) {
      if (event.type == 'l' && now.contains(event.b)) {
        fprintf(stderr,
                "CURVESHEET_DELTA_LINK stage=%s %c %d -> %d role=%d\n",
                stage,
                event.rel,
                event.a,
                event.b,
                int(event.role));
      }
    }
  }
  sheet_tags_commit(cu, *state, now);
  sheet_delta_begin(cu);
}

void ed_sheet_delta_reset(Curve *cu)
{
  sheet_delta_begin(cu);
}

/**
 * Drop the epoch of `cu`: a curve outside of Main that a node works on is copied for each
 * evaluation, and its epoch would stay behind. Its tags are already written by its last stage.
 */
static void sheet_delta_forget(const Curve *cu)
{
  if (cu != nullptr) {
    sheet_delta_states().remove(cu->id.session_uid);
  }
}
