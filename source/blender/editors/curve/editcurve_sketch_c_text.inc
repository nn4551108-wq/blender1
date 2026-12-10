/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Round 4, C9: text as curves. A line of text
 * in the built-in font becomes the outlines of its letters in the sketch, from the cursor on the
 * baseline: straight runs as lines, curved runs as cubic control-point curves of at most 64
 * control points (a longer run is cut into several), each outline a closed chain. One-off: the
 * curves are plain sketch geometry, no constraints. Included in editcurve_sketch_round4b.inc.
 */

/** A cubic piece that is a straight segment, its handles on it. */
static bool session_text_piece_straight(const SketchBezier &bz)
{
  const double2 d = bz.p[3] - bz.p[0];
  const double len2 = math::dot(d, d);
  if (len2 <= 0.0) {
    return false;
  }
  auto off = [&](const double2 &q) {
    const double2 v = q - bz.p[0];
    return std::fabs(v.x * d.y - v.y * d.x) / std::sqrt(len2);
  };
  const double tol = 1.0e-6 * std::sqrt(len2) + 1.0e-9;
  return off(bz.p[1]) <= tol && off(bz.p[2]) <= tol;
}

/**
 * The outlines of \a text in the built-in font at size 1, as closed runs of cubic pieces, from the
 * origin on the baseline. A font object is made for it and removed again.
 */
static Vector<Vector<SketchBezier>> session_text_outlines(Main *bmain, const char *text)
{
  Vector<Vector<SketchBezier>> out;
  Curve *cu = BKE_curve_add(bmain, "SketchText", OB_FONT);
  Object *ob = BKE_object_add_only_object(bmain, OB_FONT, "SketchText");
  ob->data = &cu->id;
  id_us_plus(&cu->id);
  size_t len_bytes = 0;
  const size_t len_char32 = BLI_strlen_utf8_ex(text, &len_bytes);
  MEM_SAFE_DELETE(cu->str);
  cu->str = MEM_new_array_uninitialized<char>(len_bytes + 1, __func__);
  memcpy(cu->str, text, len_bytes + 1);
  cu->len = int(len_bytes);
  cu->len_char32 = int(len_char32);
  MEM_SAFE_DELETE(cu->strinfo);
  cu->strinfo = MEM_new_array<CharInfo>(len_char32 + 1, __func__);
  ListBaseT<Nurb> nubase = {nullptr, nullptr};
  if (BKE_vfont_to_curve_nubase(ob, FO_EDIT, &nubase)) {
    for (const Nurb &nu : nubase) {
      if (nu.type != CU_BEZIER || nu.bezt == nullptr || nu.pntsu < 2) {
        continue;
      }
      const bool cyclic = (nu.flagu & CU_NURB_CYCLIC) != 0;
      const int segs = cyclic ? nu.pntsu : nu.pntsu - 1;
      Vector<SketchBezier> run;
      for (int s = 0; s < segs; s++) {
        const BezTriple &a = nu.bezt[s];
        const BezTriple &b = nu.bezt[(s + 1) % nu.pntsu];
        SketchBezier bz;
        bz.degree = 3;
        bz.p[0] = double2(a.vec[1][0], a.vec[1][1]);
        bz.p[1] = double2(a.vec[2][0], a.vec[2][1]);
        bz.p[2] = double2(b.vec[0][0], b.vec[0][1]);
        bz.p[3] = double2(b.vec[1][0], b.vec[1][1]);
        /* Points the font repeats make pieces of no length. */
        if (math::distance(bz.p[0], bz.p[3]) < 1.0e-7 && math::distance(bz.p[0], bz.p[1]) < 1.0e-7 &&
            math::distance(bz.p[2], bz.p[3]) < 1.0e-7)
        {
          continue;
        }
        run.append(bz);
      }
      if (run.size() >= 2) {
        out.append(std::move(run));
      }
    }
  }
  BKE_nurbList_free(&nubase);
  BKE_id_delete(bmain, &ob->id);
  BKE_id_delete(bmain, &cu->id);
  return out;
}

/**
 * Add the outlines of \a text, \a size per unit of the font, its baseline from \a at.
 * \return The new curves; \a r_outlines the closed outlines they make.
 */
static Vector<int> session_text_add(Main *bmain, Sketch *sk, const char *text, const float size, const float2 at, int &r_outlines)
{
  /* A cubic control-point curve of at most 64 control points has at most 21 pieces. */
  constexpr int max_pieces = 21;
  Vector<int> made;
  r_outlines = 0;
  for (Vector<SketchBezier> &outline : session_text_outlines(bmain, text)) {
    for (SketchBezier &bz : outline) {
      for (int i = 0; i < 4; i++) {
        bz.p[i] = double2(at) + bz.p[i] * double(size);
      }
    }
    const int n = int(outline.size());
    Vector<bool> straight(n);
    for (int j = 0; j < n; j++) {
      straight[j] = session_text_piece_straight(outline[j]);
    }
    /* Point j is where piece j starts, and where piece j - 1 ends. */
    Vector<int> pts(n);
    for (int j = 0; j < n; j++) {
      pts[j] = session_add_point(sk, float(outline[j].p[0].x), float(outline[j].p[0].y), 0);
    }
    /* Start at a change from straight to curved, so a curved run is not cut where the outline
     * happens to start. */
    int first = 0;
    for (int j = 0; j < n; j++) {
      if (straight[(j + n - 1) % n] != straight[j]) {
        first = j;
        break;
      }
    }
    int j = 0;
    while (j < n) {
      const int s = (first + j) % n;
      if (straight[s]) {
        made.append(session_add_entity(sk, SKETCH_ENT_LINE, pts[s], pts[(s + 1) % n], -1, 0.0f, 0.0f));
        j++;
        continue;
      }
      int len = 0;
      while (j + len < n && !straight[(first + j + len) % n]) {
        len++;
      }
      /* A closed curve all curved is two curves: a curve does not start and end on one point. */
      const int chunks = std::max((len + max_pieces - 1) / max_pieces, len == n ? 2 : 1);
      for (int c = 0; c < chunks; c++) {
        const int a = j + len * c / chunks;
        const int b = j + len * (c + 1) / chunks;
        Vector<SketchBezier> pieces;
        for (int k = a; k < b; k++) {
          pieces.append(outline[(first + k) % n]);
        }
        const int ent = session_spline_from_pieces(sk, pieces, pts[(first + a) % n], pts[(first + b) % n], 0.0f, false);
        if (ent >= 0) {
          made.append(ent);
        }
      }
      j += len;
    }
    r_outlines++;
  }
  return made;
}

static bool sketch_text_poll(bContext *C)
{
  return session_live != nullptr && session_object_alive(C, session_live->ob);
}

static wmOperatorStatus sketch_text_exec(bContext *C, wmOperator *op)
{
  SketchSession *session = session_live;
  if (session == nullptr || !session_object_alive(C, session->ob)) {
    BKE_report(op->reports, RPT_ERROR, "Open a sketch first");
    return OPERATOR_CANCELLED;
  }
  char text[256];
  RNA_string_get(op->ptr, "text", text);
  const float size = RNA_float_get(op->ptr, "size");
  if (text[0] == '\0') {
    BKE_report(op->reports, RPT_ERROR, "Type some text");
    return OPERATOR_CANCELLED;
  }
  session_cancel_stroke(C, session);
  Sketch *sk = session_sketch(session->ob);
  if (sk == nullptr) {
    return OPERATOR_CANCELLED;
  }
  const float2 at = session->hover_ok ? float2(session->hover) : float2(0.0f);
  int outlines = 0;
  const Vector<int> made = session_text_add(CTX_data_main(C), sk, text, size, at, outlines);
  if (made.is_empty()) {
    session_note(session, "文字：内置字体里没有这些字的轮廓（只认西文字母、数字和符号）");
  }
  else {
    session_forget_picks(session);
    session->sel = made;
    session->active_line = made.last();
    session_publish(C, session, sk);
    session_solve(C, session, sk, true);
    char note[192];
    SNPRINTF(note, "文字「%s」：%d 个闭合轮廓，%d 条曲线，基线从光标处起。一次性，Ctrl+Z 撤销", text, outlines, int(made.size()));
    session_note(session, note);
  }
  BKE_sketch_free(sk);
  session_history_sync(session);
  session_show_status(C, session);
  session->keep_status = false;
  if (session->region != nullptr) {
    ED_region_tag_redraw(session->region);
  }
  /* The sketch keeps its own undo history; this operator adds no step of its own. */
  return OPERATOR_CANCELLED;
}

static wmOperatorStatus sketch_text_invoke(bContext *C, wmOperator *op, const wmEvent * /*event*/)
{
  return WM_operator_props_dialog_popup(C, op, 300, "Text as Curves", "Add");
}

void CURVE_OT_sketch_text(wmOperatorType *ot)
{
  ot->name = "Sketch Text";
  ot->idname = "CURVE_OT_sketch_text";
  ot->description = "Add the outlines of a line of text in the built-in font to the open sketch, from the cursor";
  ot->invoke = sketch_text_invoke;
  ot->exec = sketch_text_exec;
  ot->poll = sketch_text_poll;
  RNA_def_string(ot->srna, "text", "Text", 255, "Text", "The text, one line");
  RNA_def_float_distance(ot->srna, "size", 1.0f, 1.0e-4f, FLT_MAX, "Size", "The size of the font, as for a text object", 0.01f, 100.0f);
}
