/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Naming an edge of a sheet by the tags it carries, and finding it again on a sheet that was
 * built anew (N2 of `memo/solid_feature_kernel_plan.md`).
 *
 * The id of a face or an edge changes whenever the sheet is rebuilt, and so does its place in
 * any list. What it came from does not: "the edge between wall 2 of the profile and the end cap"
 * is the same edge after the profile was resized. A reference is made from the rows of an
 * element and holds the sources it lies between; it is solved by looking for the elements that
 * carry rows with those sources, the same role and the same path.
 *
 * What a reference finds is one of three things: one element, a set of them (the edge was cut in
 * two since, and every piece carries the path of the whole as a beginning of its own), or
 * nothing. Nothing is not guessed away: the step that asked for it fails, and says so.
 */

/** Whether `ref` has a source at `slot` that can be looked for. */
bool sheet_ref_has_source(const CurveHistRef &ref, const int slot)
{
  return ref.source_kind[slot] != 0 || ref.source_key[slot] != 0 || ref.step_id[slot] != 0;
}

/** Where the middle of an element is, in the space of the curve: for telling candidates apart. */
void sheet_ref_probe(Curve *cu, const int elem_id, const short kind, float r_co[3])
{
  zero_v3(r_co);
  if (kind == CU_SHEET_TAG_FACE) {
    if (face_by_id(cu, elem_id) != nullptr) {
      face_inside_point(cu, elem_id, r_co);
    }
    return;
  }
  if (kind == CU_SHEET_TAG_VERT) {
    if (const CurveSheetVertex *vert = vert_by_id(cu, elem_id)) {
      copy_v3_v3(r_co, vert->co);
    }
    return;
  }
  if (kind != CU_SHEET_TAG_EDGE) {
    return;
  }
  const CurveSheetEdge *edge = edge_by_id(cu, elem_id);
  if (edge == nullptr) {
    return;
  }
  const CurveSheetCurve *curve = curve_by_id(cu, edge->curve_id);
  if (curve != nullptr && curve->co_num >= 1) {
    copy_v3_v3(r_co, &curve->co[size_t(curve->co_num / 2) * 3]);
    return;
  }
  mid_v3_v3v3(r_co, edge->a, edge->b);
}

enum SheetRefState {
  /** One element, and no other carries what the reference says. */
  SREF_UNIQUE = 0,
  /** Several: the pieces an element was cut into, or elements the reference does not tell apart. */
  SREF_SET = 1,
  /** None. */
  SREF_LOST = 2,
};

/**
 * The shared edges of `cu` that `ref` names, by the lower coedge id of each pair.
 *
 * An element is a candidate when it has a row for every source the reference has, with the same
 * kind, key and role, and a step that exists or not as it did. How deep the splits went is not
 * asked at first: the two coedges of one edge, or one edge before and after a replay, reach it
 * through a different number of cuts. Only when several elements are candidates does the path
 * tell them apart: the ones with exactly the path of the reference, else the ones whose path
 * begins with it (the pieces an edge was cut into since), else all of them, as a set.
 */
static SheetRefState sheet_ref_resolve(Curve *cu, const CurveHistRef &ref, Vector<int> &r_ids)
{
  r_ids.clear();
  const bool wants[2] = {sheet_ref_has_source(ref, 0), sheet_ref_has_source(ref, 1)};
  if (!wants[0] && !wants[1]) {
    /* Nothing was known about where it came from: the id is all there is. */
    if (ref.elem_kind == CU_SHEET_TAG_FACE) {
      if (face_by_id(cu, ref.fallback_id) != nullptr) {
        r_ids.append(ref.fallback_id);
        return SREF_UNIQUE;
      }
      return SREF_LOST;
    }
    if (ref.elem_kind == CU_SHEET_TAG_VERT) {
      if (vert_by_id(cu, ref.fallback_id) != nullptr) {
        r_ids.append(ref.fallback_id);
        return SREF_UNIQUE;
      }
      return SREF_LOST;
    }
    const CurveSheetEdge *edge = edge_by_id(cu, ref.fallback_id);
    if (edge != nullptr) {
      r_ids.append(edge->partner_edge_id ? std::min(edge->edge_id, edge->partner_edge_id) :
                                          edge->edge_id);
      return SREF_UNIQUE;
    }
    return SREF_LOST;
  }
  Map<int, Vector<const CurveSheetTag *>> rows;
  for (const CurveSheetTag &row : cu->sheet_tags) {
    if (row.elem_kind == ref.elem_kind) {
      rows.lookup_or_add_default(row.elem_id).append(&row);
    }
  }
  auto same_source = [&](const CurveSheetTag &row, const int s) {
    return row.source_kind == ref.source_kind[s] && row.source_key == ref.source_key[s] &&
           (row.step_id != 0) == (ref.step_id[s] != 0) && row.role == ref.role;
  };
  /* The shared edge each candidate belongs to, and how well its path agrees. */
  struct Candidate {
    int shared;
    bool exact;
    bool prefix;
  };
  Vector<Candidate> found;
  for (const auto item : rows.items()) {
    int shared = item.key;
    if (ref.elem_kind == CU_SHEET_TAG_EDGE) {
      const CurveSheetEdge *edge = edge_by_id(cu, item.key);
      if (edge == nullptr) {
        continue;
      }
      shared = edge->partner_edge_id ? std::min(edge->edge_id, edge->partner_edge_id) : edge->edge_id;
    }
    else if (ref.elem_kind == CU_SHEET_TAG_FACE) {
      if (face_by_id(cu, item.key) == nullptr) {
        continue;
      }
    }
    else if (vert_by_id(cu, item.key) == nullptr) {
      continue;
    }
    bool all = true, exact = true, prefix = true;
    for (int s = 0; s < 2 && all; s++) {
      if (!wants[s]) {
        continue;
      }
      bool hit = false, hit_exact = false, hit_prefix = false;
      for (const CurveSheetTag *row : item.value) {
        if (!same_source(*row, s)) {
          continue;
        }
        hit = true;
        hit_exact |= row->sub_depth == ref.sub_depth[s] &&
                     memcmp(row->sub_path, ref.sub_path[s], sizeof(row->sub_path)) == 0;
        hit_prefix |= row->sub_depth >= ref.sub_depth[s] &&
                      memcmp(row->sub_path, ref.sub_path[s], sizeof(short) * ref.sub_depth[s]) == 0;
      }
      all = hit;
      exact &= hit_exact;
      prefix &= hit_prefix;
    }
    if (all) {
      found.append({shared, exact, prefix});
    }
  }
  auto collect = [&](const bool use_exact, const bool use_prefix) {
    for (const Candidate &c : found) {
      if ((!use_exact || c.exact) && (!use_prefix || c.prefix) && !r_ids.contains(c.shared)) {
        r_ids.append(c.shared);
      }
    }
  };
  collect(false, false);
  if (r_ids.size() > 1) {
    Vector<int> all_ids = r_ids;
    r_ids.clear();
    collect(true, false);
    if (r_ids.is_empty()) {
      collect(false, true);
    }
    if (r_ids.is_empty()) {
      r_ids = all_ids;
    }
  }
  std::sort(r_ids.begin(), r_ids.end());
  /* `probe` checks a set. It never chooses one candidate over another. A single match may have
   * moved with a rebuild, so distance is not asked of it. */
  if (r_ids.size() > 1) {
    const float tol = std::max(4.0f * sheet_tol_of(cu), 1.0e-4f);
    Vector<int> near;
    for (const int id : r_ids) {
      float co[3];
      sheet_ref_probe(cu, id, ref.elem_kind, co);
      if (len_v3v3(co, ref.probe) <= tol) {
        near.append(id);
      }
    }
    /* Some candidates sit on the probe and the others are a different edge: keep the near ones.
     * None do when the edge was cut and each piece's middle left the old middle. That set is the
     * pieces, so it stays. */
    if (!near.is_empty()) {
      r_ids = near;
    }
  }
  return r_ids.is_empty() ? SREF_LOST : (r_ids.size() == 1 ? SREF_UNIQUE : SREF_SET);
}

/** A reference to the element `elem_id` of `cu`, from the rows it has now. */
void sheet_ref_make(Curve *cu, const int elem_id, const short kind, CurveHistRef &r_ref)
{
  memset(&r_ref, 0, sizeof(r_ref));
  r_ref.elem_kind = kind;
  r_ref.fallback_id = elem_id;
  int used = 0;
  for (const CurveSheetTag &row : cu->sheet_tags) {
    if (row.elem_id != elem_id) {
      continue;
    }
    if (used == 0) {
      r_ref.role = row.role;
    }
    bool known = false;
    for (int s = 0; s < used; s++) {
      known |= r_ref.source_kind[s] == row.source_kind && r_ref.source_key[s] == row.source_key &&
               r_ref.step_id[s] == row.step_id && r_ref.sub_depth[s] == row.sub_depth &&
               memcmp(r_ref.sub_path[s], row.sub_path, sizeof(row.sub_path)) == 0;
    }
    if (known || used == 2) {
      continue;
    }
    r_ref.source_kind[used] = row.source_kind;
    r_ref.source_key[used] = row.source_key;
    r_ref.step_id[used] = row.step_id;
    r_ref.sub_depth[used] = row.sub_depth;
    memcpy(r_ref.sub_path[used], row.sub_path, sizeof(row.sub_path));
    used++;
  }
  sheet_ref_probe(cu, elem_id, kind, r_ref.probe);
}

/** The references to the shared edges `edge_ids` of `cu`, in the same order. */
void sheet_refs_of_edges(Curve *cu, const Span<int> edge_ids, Vector<CurveHistRef> &r_refs)
{
  r_refs.clear();
  for (const int id : edge_ids) {
    CurveHistRef ref;
    sheet_ref_make(cu, id, CU_SHEET_TAG_EDGE, ref);
    r_refs.append(ref);
  }
}

/** The references to the faces `face_ids` of `cu`, in the same order. */
void sheet_refs_of_faces(Curve *cu, const Span<int> face_ids, Vector<CurveHistRef> &r_refs)
{
  r_refs.clear();
  for (const int id : face_ids) {
    CurveHistRef ref;
    sheet_ref_make(cu, id, CU_SHEET_TAG_FACE, ref);
    r_refs.append(ref);
  }
}
