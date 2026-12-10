/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * The fillet along a whole chain: setbacks at the ends, one section carried across the seams, and the blends at the vertices.
 * Part of sheet_chain.inc; included there in the order the code ran in.
 */
/**
 * One end of an open chain handed to the setback fillet. A setback end stops short of an
 * existing fillet and is closed by a corner patch. A plain end carries the one section that
 * met its end face.
 */
struct FilletEndArg {
  int vert = 0;
  int face_id = 0;
  int loop_id = 0;
  CurveSheetEdge *on_a = nullptr;
  CurveSheetEdge *on_b = nullptr;
  bool setback = false;
  Vector<float3> section_co;
  Vector<float2> section_uv;
  Vector<float> section_s;
  Vector<float> section_v;
};

static bool sheet_fillet_setback(Object *ob,
                                 Vector<ChainSeg> &segs,
                                 FilletEndArg end[2],
                                 float radius,
                                 bool chamfer,
                                 const char **r_err,
                                 FilletBlend *blend);

static bool sheet_fillet_chain(Object *ob,
                               const Vector<CurveSheetEdge *> &chain,
                               const bool closed,
                               const float radius,
                               const bool chamfer,
                               const bool numeric,
                               const char **r_err,
                               FilletBlend *blend,
                               const bool in_group,
                               FilletStage *r_stage)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  const float tol = sheet_tol_of(cu);
  const float stol = sheet_sample_tol(cu);
  const float flat = std::max(tol, stol);
  const float near = std::max(4.0f * tol, 4.0f * stol);
  /* Lengths are compared with the size of the body, not with the sheet tolerance: that one is
   * how far apart two edges may be and still sew, often more than a rounded corner is long. */
  const float small = std::max(stol, 1.0e-6f);
  const int n = int(chain.size());
  const bool profile = sheet_profile_enabled();
  const double profile_start = profile ? BLI_time_now_seconds() : 0.0;
  bool completed = false;
  enum ProfilePhase { SECTIONS, VERTICES, END_SOLVES, PATHS, COMMIT, PHASE_COUNT };
  double phase_ms[PHASE_COUNT] = {};
  int phase = SECTIONS;
  double phase_start = profile_start;
  int roll_segments = 0, sample_points = 0;
  int end_meets = 0, end_newtons = 0, end_newton_hits = 0, end_line_hits = 0;
  int end_scans = 0, end_preferred_scans = 0, end_fallback_scans = 0;
  double end_newton_ms = 0.0, end_line_hit_ms = 0.0, end_scan_ms = 0.0;
  /* The stage a `return false` leaves behind, read from the phase the run got to. */
  if (r_stage != nullptr) {
    *r_stage = FILLET_STAGE_SECTION;
  }
  auto next_phase = [&](const ProfilePhase next) {
    if (profile) {
      const double now = BLI_time_now_seconds();
      phase_ms[phase] += (now - phase_start) * 1000.0;
      phase_start = now;
    }
    phase = next;
    if (r_stage != nullptr) {
      switch (next) {
        case SECTIONS:
          *r_stage = FILLET_STAGE_SECTION;
          break;
        case VERTICES:
          *r_stage = FILLET_STAGE_SECTION;
          break;
        case END_SOLVES:
          *r_stage = FILLET_STAGE_END;
          break;
        case PATHS:
        case COMMIT:
          *r_stage = FILLET_STAGE_COMMIT;
          break;
        case PHASE_COUNT:
          break;
      }
    }
  };
  BLI_SCOPED_DEFER([&]() {
    if (profile) {
      phase_ms[phase] += (BLI_time_now_seconds() - phase_start) * 1000.0;
      fprintf(stderr,
              "SHEET_PROFILE fillet_chain links=%d closed=%d blend=%d success=%d "
              "roll_segments=%d samples=%d sections_ms=%.3f vertices_ms=%.3f "
              "end_solves_ms=%.3f meets=%d newtons=%d newton_hits=%d line_hits=%d "
              "scans=%d preferred_scans=%d fallback_scans=%d "
              "newton_ms=%.3f line_hit_ms=%.3f scan_ms=%.3f "
              "paths_ms=%.3f commit_ms=%.3f total_ms=%.3f\n",
              n,
              int(closed),
              int(blend != nullptr),
              int(completed),
              roll_segments,
              sample_points,
              phase_ms[SECTIONS],
              phase_ms[VERTICES],
              phase_ms[END_SOLVES],
              end_meets,
              end_newtons,
              end_newton_hits,
              end_line_hits,
              end_scans,
              end_preferred_scans,
              end_fallback_scans,
              end_newton_ms,
              end_line_hit_ms,
              end_scan_ms,
              phase_ms[PATHS],
              phase_ms[COMMIT],
              (BLI_time_now_seconds() - profile_start) * 1000.0);
    }
  });
  if (n < 1 || (closed && n < 2)) {
    *r_err = "A closed round edge on its own cannot be filleted yet";
    return false;
  }
  /* Vertex `k` is where edge `k - 1` ends and edge `k` starts. A closed chain has `n`
   * vertices, its vertex `n` is vertex 0 again. */
  const int verts_num = closed ? n : n + 1;
  auto vmod = [&](const int k) { return closed ? ((k % n) + n) % n : k; };

  Vector<ChainSeg> segs(n);
  for (int i = 0; i < n; i++) {
    ChainSeg &seg = segs[i];
    seg.ea = chain[i];
    seg.eb = edge_by_id(cu, seg.ea->partner_edge_id);
    if (!coedge_is_shared(cu, seg.ea) || seg.eb == nullptr) {
      *r_err = "An edge of the chain is not shared by two faces";
      return false;
    }
    seg.fa = face_by_id(cu, seg.ea->face_id);
    seg.fb = face_by_id(cu, seg.eb->face_id);
    seg.na = (seg.fa != nullptr) ? nurb_at(cu, seg.fa->nu_index) : nullptr;
    seg.nb = (seg.fb != nullptr) ? nurb_at(cu, seg.fb->nu_index) : nullptr;
    if (!is_face_nurb(seg.na) || !is_face_nurb(seg.nb) || seg.fa == seg.fb) {
      *r_err = "An edge of the chain is not shared by two faces";
      return false;
    }
    if (i > 0 && chain[i - 1]->vert_b_id != seg.ea->vert_a_id) {
      *r_err = "The edges of the chain do not follow each other";
      return false;
    }
    Vector<float3> pts;
    coedge_points(cu, seg.ea, pts);
    if (profile) {
      sample_points += int(pts.size());
    }
    /* The ends of the curve on the vertices, as the sections are taken there. */
    pts.first() = float3(vert_by_id(cu, seg.ea->vert_a_id)->co);
    pts.last() = float3(vert_by_id(cu, seg.ea->vert_b_id)->co);
    for (int k = 0; k + 1 < pts.size(); k++) {
      seg.len += math::distance(pts[k], pts[k + 1]);
    }
    if (seg.len <= 8.0f * small) {
      *r_err = "An edge of the chain is too short to fillet";
      return false;
    }
    FilletFaceSection sa, sb;
    const bool analytic = !numeric && coedge_sweep(cu, seg.ea, seg.sw, pts) &&
                          face_section(cu, seg.fa, seg.sw, flat, sa) &&
                          face_section(cu, seg.fb, seg.sw, flat, sb);
    if (!analytic) {
      if (profile) {
        roll_segments++;
      }
      /* No analytic section: the ball rolls along the edge, over the edge and as far past
       * its ends as the end faces can be looked for. */
      seg.roll = std::make_shared<RollRail>();
      RollRail &rail = *seg.roll;
      rail.na = seg.na;
      rail.nb = seg.nb;
      rail.radius = radius;
      rail.chamfer = chamfer;
      /* Where the faces of an open chain turn tangent to each other at its end, as where a
       * crease between a round and a wall runs out into a round tangent to both, the ball
       * shrinks onto the edge: the fillet runs out to that end. A chamfer keeps its width. */
      if (!closed && !chamfer) {
        rail.vanish[0] = i == 0 && chain_faces_touch(seg.na, seg.nb, pts.first(), stol);
        rail.vanish[1] = i == n - 1 && chain_faces_touch(seg.na, seg.nb, pts.last(), stol);
      }
      if (!roll_spine_init(cu, seg.ea, seg.eb, seg.na, seg.nb, pts, rail.spine)) {
        *r_err = "Could not follow the edge on its faces";
        return false;
      }
      if (!roll_rail_init(cu, seg.fa, seg.fb, rail, r_err)) {
        return false;
      }
      const double ext = 1.1 * std::max(double(seg.len), 4.0 * double(radius));
      if (!roll_march(rail, -ext, rail.spine.length + ext, r_err)) {
        return false;
      }
      seg.s0 = 0.0f;
      seg.s1 = float(rail.spine.length);
      continue;
    }
    seg.s0 = seg.sw.station(pts.first());
    seg.s1 = seg.sw.station(pts.last());
    const float3 t = seg.sw.tangent();
    float3 da, db;
    if (!face_inward_dir(cu, seg.fa, seg.na, sa.normal, t, seg.sw.origin, seg.len, da) ||
        !face_inward_dir(cu, seg.fb, seg.nb, sb.normal, t, seg.sw.origin, seg.len, db))
    {
      *r_err = "Could not tell which side of the edge its faces lie on";
      return false;
    }
    if (!fillet_solve_section(sa, sb, da, db, radius, chamfer, seg.sec, r_err)) {
      return false;
    }
    if (seg.sw.turn) {
      /* The section turns around the axis: none of it may reach the axis. */
      for (int j = 0; j <= 8; j++) {
        if (seg.sw.axis_distance(seg.at(float(j) / 8.0f, 0.0f)) <= flat) {
          *r_err = "The radius is too large for a round edge of the chain";
          return false;
        }
      }
    }
  }
  next_phase(VERTICES);

  /* Interior vertices: the sections of both edges must agree there, and the edge between
   * the faces that change is cut where the section ends on it. */
  struct ChainVert {
    int vert = 0;
    /** Coedge, on the face before the vertex, of the edge between the faces that change. */
    CurveSheetEdge *cut_on = nullptr;
    /** The section end on that edge is on side A (true) or B (false). */
    bool cut_a = false;
    int sa = 0;
    int sb = 0;
    /** Where the walks to replace on each side stop at this vertex; 0 where they run on. */
    int walk_a = 0;
    int walk_b = 0;
    /** The walk ends on a cut, not on a corner, so it takes one more coedge there. */
    bool extra_a = false;
    bool extra_b = false;
  };
  Vector<ChainVert> cv(verts_num);
  for (int k = 0; k < verts_num; k++) {
    cv[k].vert = (k < n) ? segs[k].ea->vert_a_id : segs[n - 1].ea->vert_b_id;
  }
  const int steps = chamfer ? 8 : 16;
  for (int k = 0; k < verts_num; k++) {
    if (!closed && (k == 0 || k == n)) {
      continue;
    }
    const ChainSeg &prev = segs[vmod(k - 1)];
    const ChainSeg &next = segs[vmod(k)];
    for (int j = 0; j <= steps; j++) {
      const float v = float(j) / float(steps);
      if (math::distance(prev.at(v, prev.s1), next.at(v, next.s0)) > near) {
        *r_err = "The faces do not meet tangentially at a vertex of the chain";
        return false;
      }
    }
    const bool a_same = prev.fa == next.fa;
    const bool b_same = prev.fb == next.fb;
    if (a_same && loop_step(cu, prev.ea, 1) != next.ea) {
      *r_err = "Another edge meets the chain at one of its vertices";
      return false;
    }
    if (b_same && loop_step(cu, next.eb, 1) != prev.eb) {
      *r_err = "Another edge meets the chain at one of its vertices";
      return false;
    }
    if (a_same && b_same) {
      continue;
    }
    if (!a_same && !b_same) {
      *r_err = "Both faces change at a vertex of the chain";
      return false;
    }
    /* The edge between the two faces that change: from the vertex away from the chain. */
    CurveSheetEdge *g_prev = a_same ? loop_step(cu, prev.eb, -1) : loop_step(cu, prev.ea, 1);
    CurveSheetEdge *g_next = a_same ? loop_step(cu, next.eb, 1) : loop_step(cu, next.ea, -1);
    if (g_prev == nullptr || g_next == nullptr || !coedge_is_shared(cu, g_prev) ||
        g_prev->partner_edge_id != g_next->edge_id)
    {
      *r_err = "Another edge meets the chain at one of its vertices";
      return false;
    }
    cv[k].cut_on = g_prev;
    cv[k].cut_a = !a_same;
    const float3 p = prev.at(cv[k].cut_a ? 0.0f : 1.0f, prev.s1);
    const float off = coedge_distance(cu, g_prev, p);
    const float from_corner = math::distance(p, float3(vert_by_id(cu, cv[k].vert)->co));
    if (off > near || from_corner <= small) {
      *r_err = "The fillet does not end on the edge between the faces at a vertex of the chain";
      return false;
    }
  }
  next_phase(END_SOLVES);

  /* An open chain ends like a single edge fillet, on the faces beyond its end vertices. Where
   * an end face meets the fillet past the next vertex of the chain, the end section runs over
   * the fillet faces of more than one edge, and crosses the sections between them. */
  struct ChainEndPiece {
    int seg = 0;
    /** Samples in the order of v: section parameter, station on #seg, point, UV on the end
     * face. */
    Vector<float> v;
    Vector<float> s;
    Vector<float3> co;
    Vector<float2> uv;
  };
  struct ChainEnd {
    int vert = 0;
    CurveSheetEdge *on_a = nullptr;
    CurveSheetEdge *on_b = nullptr;
    CurveSheetFace *face = nullptr;
    int loop_id = 0;
    /** Pieces in the order of v: the first one ends on side A, the last one on side B. */
    Vector<ChainEndPiece> pieces;
    /** Vertex made where piece `p` meets piece `p + 1`. */
    Vector<int> cross_vert;
  };
  /** The part of the section at a chain vertex that two fillet faces share. */
  struct ChainSection {
    float v_lo = 0.0f;
    float v_hi = 1.0f;
    /** Chain end whose section crosses it at `v_lo` or `v_hi`, or -1. */
    int cross_lo = -1;
    int cross_hi = -1;
    float3 co_lo;
    float3 co_hi;
    int vert_lo = 0;
    int vert_hi = 0;
  };
  ChainEnd ends[2];
  Vector<ChainSection> sections(verts_num);
  bool setback_end[2] = {false, false};
  enum { END_CUT, END_CARRY };
  int mode[2][2] = {{END_CUT, END_CUT}, {END_CUT, END_CUT}};
  Vector<float3> carry[2][2];
  /** Edge of the chain each end lands on, on side A and on side B. */
  int end_seg[2][2] = {{0, 0}, {n - 1, n - 1}};
  if (!closed) {
    ChainSeg &first = segs[0];
    ChainSeg &last = segs[n - 1];
    ends[0].vert = cv[0].vert;
    ends[0].on_a = loop_step(cu, first.ea, -1);
    ends[0].on_b = loop_step(cu, first.eb, 1);
    ends[1].vert = cv[n].vert;
    ends[1].on_a = loop_step(cu, last.ea, 1);
    ends[1].on_b = loop_step(cu, last.eb, -1);
    /* An end at a vertex blend stops short of it whatever is beyond it: the fillets there
     * have taken, or will take, the faces it would end on. */
    for (int e = 0; e < 2; e++) {
      setback_end[e] = blend != nullptr && blend->verts.contains(ends[e].vert);
    }
    if ((!setback_end[0] && (ends[0].on_a == nullptr || ends[0].on_b == nullptr ||
                             ends[0].on_a->vert_b_id != ends[0].vert ||
                             ends[0].on_b->vert_a_id != ends[0].vert)) ||
        (!setback_end[1] && (ends[1].on_a == nullptr || ends[1].on_b == nullptr ||
                             ends[1].on_a->vert_a_id != ends[1].vert ||
                             ends[1].on_b->vert_b_id != ends[1].vert)))
    {
      *r_err = "The loops around the chain do not close at its ends";
      return false;
    }
    for (int e = 0; e < 2; e++) {
      ChainEnd &end = ends[e];
      if (setback_end[e]) {
        continue;
      }
      const CurveSheetEdge *pa = edge_by_id(cu, end.on_a->partner_edge_id);
      const CurveSheetEdge *pb = edge_by_id(cu, end.on_b->partner_edge_id);
      if (pa == nullptr || pb == nullptr || pa->face_id != pb->face_id ||
          pa->loop_id != pb->loop_id)
      {
        *r_err = "An end of the chain is shared by more than three faces";
        if (fillet_why_on()) {
          const CurveSheetVertex *v = vert_by_id(cu, end.vert);
          fprintf(stderr,
                  "FILLET_WHY chain-end-faces e=%d vert=%d at=(%.4f,%.4f,%.4f) "
                  "on_a=%d(face %d)->partner %d face=%d loop=%d  on_b=%d(face %d)->partner %d "
                  "face=%d loop=%d\n",
                  e,
                  end.vert,
                  v ? double(v->co[0]) : 0.0,
                  v ? double(v->co[1]) : 0.0,
                  v ? double(v->co[2]) : 0.0,
                  end.on_a->edge_id,
                  end.on_a->face_id,
                  pa ? pa->edge_id : 0,
                  pa ? pa->face_id : 0,
                  pa ? pa->loop_id : 0,
                  end.on_b->edge_id,
                  end.on_b->face_id,
                  pb ? pb->edge_id : 0,
                  pb ? pb->face_id : 0,
                  pb ? pb->loop_id : 0);
        }
        return false;
      }
      end.face = face_by_id(cu, pa->face_id);
      end.loop_id = pa->loop_id;
      if (end.face == nullptr || !is_face_nurb(nurb_at(cu, end.face->nu_index))) {
        *r_err = "An end of the chain has no face beyond it";
        return false;
      }
    }
    for (int e = 0; e < 2; e++) {
      ChainEnd &end = ends[e];
      if (setback_end[e]) {
        continue;
      }
      const Nurb *nc = nurb_at(cu, end.face->nu_index);
      /* Into the chain from this end: to later edges from its start, to earlier ones from its
       * end. */
      const int dir = (e == 0) ? 1 : -1;
      const int first_seg = (e == 0) ? 0 : n - 1;
      auto entry = [&](const int i) { return (e == 0) ? segs[i].s0 : segs[i].s1; };
      auto leave = [&](const int i) { return (e == 0) ? segs[i].s1 : segs[i].s0; };
      auto eps_of = [&](const int i) { return 1.0e-4f * fabsf(segs[i].s1 - segs[i].s0); };
      /* Each edge keeps the last meeting found on it, to start Newton from. */
      Vector<float> seed_s(n, 0.0f);
      Vector<float2> seed_uv(n, float2(0.5f));
      Vector<bool> seeded(n, false);
      /* Station on edge `i` where the point at `v` of its section, carried along the edge,
       * meets the end face: the meeting closest to where the chain enters the edge. */
      auto meet = [&](const int i, const float v, float &r_s, float2 &r_uv) {
        if (profile) {
          end_meets++;
        }
        const ChainSeg &seg = segs[i];
        const FilletPath path = seg.path(v);
        const float3 orig = path.p;
        const float want = entry(i);
        float s = seeded[i] ? seed_s[i] : want;
        float2 uv = seeded[i] ? seed_uv[i] : float2(0.5f);
        const float last_s = s;
        bool ok = false;
        if (seeded[i]) {
          const double solve_start = profile ? BLI_time_now_seconds() : 0.0;
          ok = sweep_face_newton(nc, path, s, uv);
          if (profile) {
            end_newtons++;
            end_newton_hits += int(ok);
            end_newton_ms += (BLI_time_now_seconds() - solve_start) * 1000.0;
          }
          ok &= fabsf(s - last_s) < 0.25f * std::max(fabsf(seg.s1 - seg.s0), 1.0e-6f);
        }
        if (ok && (s - want) * float(dir) < 0.0f && (last_s - want) * float(dir) >= 0.0f) {
          /* Newton went over to the meeting on the far side of the entry. */
          ok = false;
        }
        if (!ok && !seg.roll && !seg.sw.turn) {
          float lambda = want;
          const double hit_start = profile ? BLI_time_now_seconds() : 0.0;
          ok = line_face_hit(nc, orig, seg.sw.dir, want, lambda, uv);
          if (profile) {
            end_line_hits++;
            end_line_hit_ms += (BLI_time_now_seconds() - hit_start) * 1000.0;
          }
          s = lambda;
        }
        /* A meeting past the end of the chain is right where the end face turns away from
         * it, but where the edge runs into the end face tangentially, as a rounded corner
         * into the face it rounds, the meetings start as one double root at the end and part
         * into one inside the chain and one past its end. The scan prefers the one inside,
         * and this one is kept only when there is none. */
        if (ok && (s - want) * float(dir) < -eps_of(i)) {
          if (profile) {
            end_preferred_scans++;
          }
          float s_scan = s;
          float2 uv_scan = uv;
          const float window = seg.sw.turn ? 0.5f * float(M_PI) :
                                             std::max(seg.len, 4.0f * radius);
          const double scan_start = profile ? BLI_time_now_seconds() : 0.0;
          const bool scan_ok = sweep_face_scan(
              nc, path, want, window, dir, flat, stol, s_scan, uv_scan);
          if (profile) {
            end_scans++;
            end_scan_ms += (BLI_time_now_seconds() - scan_start) * 1000.0;
          }
          if (scan_ok &&
              (s_scan - want) * float(dir) >= -eps_of(i))
          {
            s = s_scan;
            uv = uv_scan;
          }
        }
        if (!ok) {
          if (profile) {
            end_fallback_scans++;
          }
          const float window = seg.sw.turn ? 0.5f * float(M_PI) :
                                             std::max(seg.len, 4.0f * radius);
          const double scan_start = profile ? BLI_time_now_seconds() : 0.0;
          ok = sweep_face_scan(nc, path, want, window, dir, flat, stol, s, uv);
          if (profile) {
            end_scans++;
            end_scan_ms += (BLI_time_now_seconds() - scan_start) * 1000.0;
          }
        }
        if (ok) {
          seed_s[i] = r_s = s;
          seed_uv[i] = r_uv = uv;
          seeded[i] = true;
        }
        return ok;
      };
      /* Coarse samples of the end section, each on the edge where it lies. */
      Vector<int> seg_of(steps + 1, first_seg);
      bool extended = false;
      for (int j = 0; j <= steps; j++) {
        const float v = float(j) / float(steps);
        int i = first_seg;
        float s = 0.0f;
        float2 uv;
        bool ok = meet(i, v, s, uv);
        while (ok && (s - leave(i)) * float(dir) > eps_of(i) && i + dir >= 0 && i + dir < n) {
          i += dir;
          ok = meet(i, v, s, uv);
          if (ok && (s - entry(i)) * float(dir) < -eps_of(i)) {
            *r_err = "The fillet does not run on along the chain at one of its ends";
            return false;
          }
        }
        if (!ok && (end.face->flag & CU_SHEET_FACE_FILLET) != 0) {
          /* The end face is itself a fillet, so the section cannot meet it. Stop short and
           * close the corner instead of failing the chain. */
          if (fillet_why_on()) {
            const FilletPath path = segs[i].path(v);
            fprintf(stderr,
                    "FILLET_WHY chain-miter-miss e=%d j=%d/%d v=%.4f seg=%d end_face=%d "
                    "orig=(%.4f,%.4f,%.4f) turn=%d\n",
                    e,
                    j,
                    steps,
                    double(v),
                    i,
                    end.face->face_id,
                    double(path.p.x),
                    double(path.p.y),
                    double(path.p.z),
                    int(segs[i].sw.turn));
          }
          setback_end[e] = true;
          break;
        }
        if (!ok && !extended && extend_linear_carrier(cu, end.face->nu_index, SHEET_EXTEND))
        {
          extended = true;
          seeded.fill(false);
          j = -1;
          continue;
        }
        if (!ok && (end.face->flag & CU_SHEET_FACE_FILLET) != 0) {
          /* The end face is itself a fillet, so the section cannot meet it. Stop short and
           * close the corner instead of failing the chain. */
          setback_end[e] = true;
          break;
        }
        if (!ok) {
          /* Most often a corner where this fillet meets two others: the section would have to
           * roll on over the fillet beyond the end, which needs a corner blend. */
          *r_err = "The fillet does not reach the face at an end of the chain";
          return false;
        }
        seg_of[j] = i;
      }
      if (setback_end[e]) {
        continue;
      }
      /* The end section runs over the edges in one direction, across one vertex at a time. */
      int step_sign = 0;
      for (int j = 0; j < steps; j++) {
        const int d = seg_of[j + 1] - seg_of[j];
        if (d == 0) {
          continue;
        }
        if (abs(d) > 1 || (step_sign != 0 && d != step_sign)) {
          *r_err = "The fillet end runs over the chain in a way that is not supported yet";
          return false;
        }
        step_sign = d;
      }
      if (seg_of.first() != first_seg && seg_of.last() != first_seg) {
        *r_err = "The fillet runs past a whole edge at an end of the chain";
        return false;
      }
      /* Where the end section crosses the section at a vertex: on the edge before that vertex,
       * the station there is the end of the edge. */
      Vector<float> bounds = {0.0f};
      Vector<int> piece_seg = {seg_of[0]};
      Vector<float3> cross_co;
      for (int j = 0; j < steps; j++) {
        if (seg_of[j] == seg_of[j + 1]) {
          continue;
        }
        const int lo_seg = std::min(seg_of[j], seg_of[j + 1]);
        const float s_end = segs[lo_seg].s1;
        auto gap = [&](const float v, bool &r_ok) {
          float s = 0.0f;
          float2 uv;
          r_ok = meet(lo_seg, v, s, uv);
          return s - s_end;
        };
        float a = float(j) / float(steps);
        float b = float(j + 1) / float(steps);
        bool ok_a, ok_b;
        float ga = gap(a, ok_a);
        const float gb = gap(b, ok_b);
        if (!ok_a || !ok_b || (ga < 0.0f) == (gb < 0.0f)) {
          *r_err = "Could not find where the fillet end crosses a vertex of the chain";
          return false;
        }
        for (int iter = 0; iter < 32; iter++) {
          const float m = 0.5f * (a + b);
          bool ok_m;
          const float gm = gap(m, ok_m);
          if (!ok_m) {
            *r_err = "Could not find where the fillet end crosses a vertex of the chain";
            return false;
          }
          if ((gm < 0.0f) == (ga < 0.0f)) {
            a = m;
            ga = gm;
          }
          else {
            b = m;
          }
        }
        const float v_cross = 0.5f * (a + b);
        const float3 x = segs[lo_seg].at(v_cross, s_end);
        float2 uv;
        if (project_point(nc, x, &seed_uv[lo_seg], stol, uv) > flat) {
          *r_err = "Could not find where the fillet end crosses a vertex of the chain";
          return false;
        }
        bounds.append(v_cross);
        piece_seg.append(seg_of[j + 1]);
        cross_co.append(x);
        /* The side of the section that lies past the end face goes. */
        const int k = lo_seg + 1;
        const bool a_gone = (e == 0) ? seg_of[0] >= k : seg_of[0] <= k - 1;
        ChainSection &sec = sections[k];
        if ((a_gone ? sec.cross_lo : sec.cross_hi) >= 0) {
          *r_err = "Both ends of the fillet cross the same vertex of the chain";
          return false;
        }
        if (cv[k].cut_on != nullptr && cv[k].cut_a == a_gone) {
          *r_err = "The fillet end crosses a vertex of the chain where its face changes";
          return false;
        }
        if (a_gone) {
          sec.v_lo = v_cross;
          sec.cross_lo = e;
          sec.co_lo = x;
        }
        else {
          sec.v_hi = v_cross;
          sec.cross_hi = e;
          sec.co_hi = x;
        }
        if (sec.v_lo >= sec.v_hi) {
          *r_err = "The ends of the fillet cross each other";
          return false;
        }
      }
      bounds.append(1.0f);
      /* Each piece sampled on its own edge, about as finely as the whole section. */
      for (int p = 0; p < piece_seg.size(); p++) {
        ChainEndPiece piece;
        piece.seg = piece_seg[p];
        const float v_lo = bounds[p];
        const float v_hi = bounds[p + 1];
        const int count = std::max(3, 1 + int(ceilf((v_hi - v_lo) * float(steps))));
        for (int c = 0; c < count; c++) {
          const float v = v_lo + (v_hi - v_lo) * float(c) / float(count - 1);
          const bool at_lo_cross = c == 0 && p > 0;
          const bool at_hi_cross = c == count - 1 && p + 1 < piece_seg.size();
          float s = 0.0f;
          float2 uv;
          float3 co;
          if (at_lo_cross || at_hi_cross) {
            /* The crossing: at a vertex, the end or the start of this edge. */
            const int other = at_lo_cross ? piece_seg[p - 1] : piece_seg[p + 1];
            s = (other > piece.seg) ? segs[piece.seg].s1 : segs[piece.seg].s0;
            co = cross_co[at_lo_cross ? p - 1 : p];
            project_point(nc, co, &seed_uv[piece.seg], stol, uv);
          }
          else {
            if (!meet(piece.seg, v, s, uv)) {
              *r_err = "The fillet does not reach the face at an end of the chain";
              return false;
            }
            co = segs[piece.seg].at(v, s);
          }
          piece.v.append(v);
          piece.s.append(s);
          piece.co.append(co);
          piece.uv.append(uv);
        }
        end.pieces.append(std::move(piece));
      }
      end_seg[e][0] = end.pieces.first().seg;
      end_seg[e][1] = end.pieces.last().seg;
    }
    /* Where each end section meets the faces of the chain: on the coedge of that face at the
     * end, which is cut there, or past the end, where the end face grows over the corner and
     * the coedge is carried on to the section. */
    for (int e = 0; e < 2; e++) {
      if (setback_end[e]) {
        continue;
      }
      const ChainEnd &end = ends[e];
      const float3 corner(vert_by_id(cu, end.vert)->co);
      const Nurb *nc = nurb_at(cu, end.face->nu_index);
      for (int s = 0; s < 2; s++) {
        const ChainSeg &seg = segs[end_seg[e][s]];
        const float3 p = (s == 0) ? end.pieces.first().co.first() : end.pieces.last().co.last();
        const float from_corner = math::distance(p, corner);
        if (from_corner <= small) {
          *r_err = "The radius is too small";
          return false;
        }
        const float off = coedge_distance(cu, (s == 0) ? end.on_a : end.on_b, p);
        if (fillet_why_on()) {
          fprintf(stderr,
                  "FILLET_WHY end-mode e=%d s=%d off=%.6g from_corner=%.6g near=%.6g -> %s\n",
                  e,
                  s,
                  double(off),
                  double(from_corner),
                  double(near),
                  (off <= near && off < 0.5f * from_corner) ? "cut" : "carry");
        }
        if (off <= near && off < 0.5f * from_corner) {
          mode[e][s] = END_CUT;
          continue;
        }
        mode[e][s] = END_CARRY;
        const CurveSheetFace *face = (s == 0) ? seg.fa : seg.fb;
        const Nurb *nu = (s == 0) ? seg.na : seg.nb;
        NurbRegion region;
        region_add_face(cu, region, face->face_id);
        float2 seed(0.5f), seed_f(0.5f);
        bool seeded = false;
        for (int k = 0; k <= 8; k++) {
          float3 q = math::interpolate(corner, p, float(k) / 8.0f);
          if (k > 0 && k < 8) {
            for (int iter = 0; iter < 64; iter++) {
              float2 uv;
              project_point(nc, q, seeded ? &seed : nullptr, stol, uv);
              seed = uv;
              float3 on_c;
              sheet_face_point(nc, uv.x, uv.y, on_c);
              float2 uv_f;
              project_point(nu, on_c, seeded ? &seed_f : nullptr, stol, uv_f);
              seed_f = uv_f;
              seeded = true;
              float3 next;
              sheet_face_point(nu, uv_f.x, uv_f.y, next);
              const bool done = math::distance(next, q) < 1.0e-7f;
              q = next;
              if (done) {
                break;
              }
            }
            float2 uv_c, uv_f;
            const float on_end = project_point(nc, q, &seed, stol, uv_c);
            const float on_support = project_point(nu, q, nullptr, stol, uv_f);
            const bool in_support = region_contains(region, uv_f);
            if (on_end > flat || on_support > flat || !in_support) {
              *r_err = "The radius is too large for the faces next to the chain";
              if (fillet_why_on()) {
                fprintf(stderr,
                        "FILLET_WHY chain-carry e=%d s=%d off=%.6g from_corner=%.6g "
                        "on_end=%.4g on_support=%.4g in=%d k=%d "
                        "corner=(%.4f,%.4f,%.4f) p=(%.4f,%.4f,%.4f) q=(%.4f,%.4f,%.4f)\n",
                        e,
                        s,
                        double(off),
                        double(from_corner),
                        double(on_end),
                        double(on_support),
                        int(in_support),
                        k,
                        double(corner.x),
                        double(corner.y),
                        double(corner.z),
                        double(p.x),
                        double(p.y),
                        double(p.z),
                        double(q.x),
                        double(q.y),
                        double(q.z));
              }
              return false;
            }
          }
          carry[e][s].append(q);
        }
      }
      if (mode[e][0] == END_CARRY && mode[e][1] == END_CARRY) {
        *r_err = "A face at an end of the chain turns away from both faces of the chain";
        return false;
      }
    }
  }

  if (setback_end[0] || setback_end[1]) {
    FilletEndArg arg[2];
    for (int e = 0; e < 2; e++) {
      arg[e].vert = ends[e].vert;
      arg[e].face_id = (ends[e].face != nullptr) ? ends[e].face->face_id : 0;
      arg[e].loop_id = ends[e].loop_id;
      arg[e].on_a = ends[e].on_a;
      arg[e].on_b = ends[e].on_b;
      arg[e].setback = setback_end[e];
      if (setback_end[e]) {
        continue;
      }
      if (ends[e].pieces.size() != 1) {
        *r_err = "The fillet end runs over the chain in a way that is not supported yet";
        return false;
      }
      const ChainEndPiece &piece = ends[e].pieces[0];
      arg[e].section_co = piece.co;
      arg[e].section_uv = piece.uv;
      arg[e].section_s = piece.s;
      arg[e].section_v = piece.v;
    }
    const bool ok = sheet_fillet_setback(ob, segs, arg, radius, chamfer, r_err, blend);
    if (!ok && r_stage != nullptr) {
      *r_stage = FILLET_STAGE_CORNER;
    }
    return ok;
  }

  /* The springs: where each fillet face touches the faces of its edge, between two stations.
   * Past where an end lands on a side, that side of an edge has none. */
  struct ChainSpring {
    bool live = true;
    float s_from = 0.0f;
    float s_to = 0.0f;
  };
  Vector<std::array<ChainSpring, 2>> springs(n);
  for (int i = 0; i < n; i++) {
    for (int side = 0; side < 2; side++) {
      ChainSpring &sp = springs[i][side];
      sp.s_from = segs[i].s0;
      sp.s_to = segs[i].s1;
      if (closed) {
        continue;
      }
      if (i < end_seg[0][side] || i > end_seg[1][side]) {
        sp.live = false;
        continue;
      }
      if (i == end_seg[0][side]) {
        sp.s_from = (side == 0) ? ends[0].pieces.first().s.first() :
                                  ends[0].pieces.last().s.last();
      }
      if (i == end_seg[1][side]) {
        sp.s_to = (side == 0) ? ends[1].pieces.first().s.first() : ends[1].pieces.last().s.last();
      }
    }
  }
  for (int i = 0; i < n; i++) {
    ChainSeg &seg = segs[i];
    float lo = std::min(seg.s0, seg.s1);
    float hi = std::max(seg.s0, seg.s1);
    const float inner = 0.05f * (hi - lo);
    float outer = std::max(radius, 0.05f * seg.len);
    if (seg.sw.turn) {
      outer = std::min(outer / std::max(seg.sw.axis_distance(seg.sw.origin), 1.0e-6f), 0.5f);
    }
    lo -= inner;
    hi += inner;
    if (!closed) {
      /* The face runs a little past the end sections on it, so its loop bounds it there. */
      for (const ChainEnd &end : ends) {
        for (const ChainEndPiece &piece : end.pieces) {
          if (piece.seg != i) {
            continue;
          }
          for (const float s : piece.s) {
            lo = std::min(lo, s - outer);
            hi = std::max(hi, s + outer);
          }
        }
      }
    }
    seg.lo = lo;
    seg.hi = hi;
    if (seg.sw.turn && hi - lo >= 1.9f * float(M_PI)) {
      /* The margins are room for the loop to bound the face past its end sections, not part
       * of the fillet. A round edge most of the way round - an arc of a bore cut by a plate,
       * whose end sections land on fillets further round still - can need 290 degrees of face
       * and get pushed past the limit by the margins alone. Shrink them to fit, as long as
       * what is left is still a margin. */
      float core_lo = std::min(seg.s0, seg.s1);
      float core_hi = std::max(seg.s0, seg.s1);
      if (!closed) {
        for (const ChainEnd &end : ends) {
          for (const ChainEndPiece &piece : end.pieces) {
            if (piece.seg != i) {
              continue;
            }
            for (const float s : piece.s) {
              core_lo = std::min(core_lo, s);
              core_hi = std::max(core_hi, s);
            }
          }
        }
      }
      const float limit = 1.9f * float(M_PI) * 0.999f;
      const float min_margin = std::max(
          4.0f * small / std::max(seg.sw.axis_distance(seg.sw.origin), 1.0e-6f), 0.01f);
      const float margin = 0.5f * (limit - (core_hi - core_lo));
      if (margin >= min_margin) {
        seg.lo = core_lo - margin;
        seg.hi = core_hi + margin;
      }
    }
    if (seg.sw.turn && seg.hi - seg.lo >= 1.9f * float(M_PI)) {
      *r_err = "A round edge of the chain turns too far to fillet";
      if (fillet_why_on()) {
        float plo = 1.0e30f, phi = -1.0e30f;
        for (const ChainEnd &end : ends) {
          for (const ChainEndPiece &piece : end.pieces) {
            if (piece.seg == i) {
              for (const float s : piece.s) {
                plo = std::min(plo, s);
                phi = std::max(phi, s);
              }
            }
          }
        }
        fprintf(stderr,
                "FILLET_WHY chain-turn seg=%d s0=%.4f s1=%.4f inner=%.4f outer=%.4f "
                "pieces=[%.4f,%.4f] lo=%.4f hi=%.4f span=%.1fdeg axis_d=%.4f\n",
                i,
                double(seg.s0),
                double(seg.s1),
                double(inner),
                double(outer),
                double(plo),
                double(phi),
                double(lo),
                double(hi),
                double((hi - lo) * 180.0f / float(M_PI)),
                double(seg.sw.axis_distance(seg.sw.origin)));
      }
      return false;
    }
    /* A spring needs some length: four times the body's sample tolerance, as a station. */
    const float min_span = 4.0f * small / std::max(seg.len, 1.0e-6f) * fabsf(seg.s1 - seg.s0);
    for (int side = 0; side < 2; side++) {
      const ChainSpring &sp = springs[i][side];
      if (sp.live && sp.s_from >= sp.s_to - min_span) {
        *r_err = "The ends of the fillet cross each other";
        return false;
      }
      /* A rolled spring has to lie where the ball touches both faces of the edge. */
      if (sp.live && seg.roll &&
          !(roll_covers(*seg.roll, sp.s_from) && roll_covers(*seg.roll, sp.s_to)))
      {
        *r_err = "The fillet ball runs off a face next to the edge, onto a face beyond it";
        return false;
      }
    }
    /* The springs have to stay on their faces. */
    for (int side = 0; side < 2; side++) {
      const ChainSpring &sp = springs[i][side];
      if (!sp.live) {
        continue;
      }
      const CurveSheetFace *face = (side == 0) ? seg.fa : seg.fb;
      const Nurb *nu = (side == 0) ? seg.na : seg.nb;
      NurbRegion region;
      region_add_face(cu, region, face->face_id);
      for (int k = 1; k < 8; k++) {
        float2 uv;
        const float3 p = seg.at(float(side),
                                sp.s_from + (sp.s_to - sp.s_from) * float(k) / 8.0f);
        if (project_point(nu, p, nullptr, stol, uv) > flat || !region_contains(region, uv)) {
          *r_err = "The radius is too large for the faces next to the chain";
          if (fillet_why_on()) {
            fprintf(stderr,
                    "FILLET_WHY chain-spring seg=%d side=%d\n",
                    i,
                    side);
          }
          return false;
        }
      }
    }
  }

  /* Vertices where the sections start and stop. A cut coedge is split there, on an exact
   * sample so the vertex lies on both faces; a cut alone leaves a valid sheet, so a failure
   * below only leaves extra vertices. */
  auto cut_at = [&](CurveSheetEdge *ce,
                    const float3 &p,
                    const int corner,
                    const bool corner_ok = false) {
    /* Both ends of a chain can run into the same neighbouring edge. The first cut leaves
     * `ce` with one half only, so the point of the second cut may lie on the half that was
     * split off. Cut the coedge of this loop that the point is actually on. */
    {
      float best = coedge_distance(cu, ce, p);
      if (best > sheet_tol_of(cu)) {
        CurveSheetEdge *nearest = ce;
        for (CurveSheetEdge *candidate : edges_of_loop(cu, ce->loop_id)) {
          if (candidate == ce) {
            continue;
          }
          const float distance = coedge_distance(cu, candidate, p);
          if (distance < best) {
            best = distance;
            nearest = candidate;
          }
        }
        ce = nearest;
      }
    }
    /* For an end cut, a point within the sheet tolerance of the far end of the edge is that
     * end: a split there would leave a vertex the audit counts as a duplicate of it. A box
     * face cut by a cylinder, filleted round, puts the second fillet of each corner 0.0088
     * from the end of the first one's end section at r=0.02. The whole edge is then the piece
     * past the vertex, as a cut would have made it. */
    static const bool far_end_snap = []() {
      const char *env = getenv("FILLET_FAR_END");
      return env == nullptr || env[0] != '0';
    }();
    if (corner_ok && far_end_snap) {
      const int far = (ce->vert_a_id == corner) ? ce->vert_b_id : ce->vert_a_id;
      const CurveSheetVertex *fv = vert_by_id(cu, far);
      if (fillet_why_on()) {
        fprintf(stderr,
                "FILLET_WHY end-cut ce=%d corner=%d far=%d d_far=%.6g p=(%.4f,%.4f,%.4f)\n",
                ce->edge_id,
                corner,
                far,
                fv ? double(math::distance(float3(fv->co), p)) : -1.0,
                double(p.x),
                double(p.y),
                double(p.z));
      }
      if (far != corner && fv != nullptr && math::distance(float3(fv->co), p) <= sheet_tol_of(cu))
      {
        return far;
      }
    }
    if (CurveSheetCurve *c = curve_by_id(cu, ce->curve_id)) {
      curve_insert_sample(cu, c, p);
    }
    /* The cut lands where the section meets the edge, which is known to the sample
     * tolerance already: snap only to the end when the point is on it. */
    const int vert = split_edge_at_point(cu, ce, p);
    if (vert == corner) {
      return corner_ok ? corner : 0;
    }
    return vert;
  };
  /* An end cut that lands on the end vertex itself, within the snap of the split: the
   * neighbouring edge is not cut, and this side of the end closes on that vertex, as a
   * vanished end does on both. Two fillets on bores through a plate, the arc made first, put
   * the intersection edge's end 0.004 from the vertex on one side at r=0.02, and the chain
   * was skipped with "Could not cut the faces next to the chain". `FILLET_CUT_CORNER=0`
   * keeps refusing it, to measure what this is worth. It is a diagnostic, not a setting. */
  static const bool end_cut_corner = []() {
    const char *env = getenv("FILLET_CUT_CORNER");
    return env == nullptr || env[0] != '0';
  }();
  bool cut_on_corner[2][2] = {{false, false}, {false, false}};
  int sec_v[2][2] = {{0, 0}, {0, 0}};
  int walk_v[2][2] = {{0, 0}, {0, 0}};
  /* An end whose two rails land on one point: the faces next to the edge turn tangent to each
   * other there, so the ball shrinks away and the section has no width left to carry. Neither
   * edge is cut; both rails end on the corner vertex itself and the end section goes. */
  bool end_vanished[2] = {false, false};
  if (!closed) {
    for (int e = 0; e < 2; e++) {
      float3 point[2];
      for (int s = 0; s < 2; s++) {
        point[s] = (s == 0) ? float3(ends[e].pieces.first().co.first()) :
                              float3(ends[e].pieces.last().co.last());
      }
      /* Where each side's cut lands within the sheet tolerance of the end vertex, it is the end
       * vertex: the audit counts two vertices that close as one, so a cut there would leave an
       * edge it reports as a duplicated vertex. */
      const float3 corner_co(vert_by_id(cu, ends[e].vert)->co);
      bool near_corner[2] = {false, false};
      for (int s = 0; s < 2; s++) {
        near_corner[s] = end_cut_corner && mode[e][s] == END_CUT &&
                         math::distance(point[s], corner_co) <= tol;
      }
      /* Both sides cut, and the two places they land on are one place, or both are on the end
       * vertex.
       *
       * Only where the chain is filleted on its own. In a group of chains meeting at one vertex
       * each chain would fold its end onto that vertex, and the vertices collected there are
       * the corner patch's business, not this. `blend` alone cannot tell: a group that fails
       * falls back to one chain at a time with no blend. */
      if (!in_group && blend == nullptr && mode[e][0] == END_CUT && mode[e][1] == END_CUT &&
          (math::distance(point[0], point[1]) <= tol || (near_corner[0] && near_corner[1])))
      {
        end_vanished[e] = true;
        for (int s = 0; s < 2; s++) {
          sec_v[e][s] = walk_v[e][s] = ends[e].vert;
        }
        continue;
      }
      for (int s = 0; s < 2; s++) {
        if (mode[e][s] == END_CARRY) {
          sec_v[e][s] = vert_new(cu, point[s])->vert_id;
          walk_v[e][s] = ends[e].vert;
          continue;
        }
        if (near_corner[s] && !in_group && blend == nullptr) {
          sec_v[e][s] = walk_v[e][s] = ends[e].vert;
          cut_on_corner[e][s] = true;
          continue;
        }
        sec_v[e][s] = walk_v[e][s] = cut_at(
            (s == 0) ? ends[e].on_a : ends[e].on_b, point[s], ends[e].vert, end_cut_corner);
        cut_on_corner[e][s] = sec_v[e][s] != 0 && sec_v[e][s] == ends[e].vert;
        if (sec_v[e][s] == 0) {
          *r_err = "Could not cut the faces next to the chain";
          if (fillet_why_on()) {
            const CurveSheetVertex *corner_v = vert_by_id(cu, ends[e].vert);
            const float dist = (corner_v != nullptr) ?
                                   math::distance(point[s], float3(corner_v->co)) :
                                   -1.0f;
            fprintf(stderr,
                    "FILLET_WHY chain-cut-end e=%d s=%d mode=%d dist_corner=%.6g\n",
                    e,
                    s,
                    int(mode[e][s]),
                    double(dist));
          }
          return false;
        }
      }
    }
    cv[0].walk_a = walk_v[0][0];
    cv[0].walk_b = walk_v[0][1];
    /* A vanished end cut nothing, so the side path has no extra piece of a neighbouring edge
     * past the chain's own end vertex. */
    cv[0].extra_a = mode[0][0] == END_CUT && !end_vanished[0] && !cut_on_corner[0][0];
    cv[0].extra_b = mode[0][1] == END_CUT && !end_vanished[0] && !cut_on_corner[0][1];
    cv[n].walk_a = walk_v[1][0];
    cv[n].walk_b = walk_v[1][1];
    cv[n].extra_a = mode[1][0] == END_CUT && !end_vanished[1] && !cut_on_corner[1][0];
    cv[n].extra_b = mode[1][1] == END_CUT && !end_vanished[1] && !cut_on_corner[1][1];
  }
  for (int k = 0; k < verts_num; k++) {
    if (!closed && (k == 0 || k == n)) {
      continue;
    }
    ChainVert &c = cv[k];
    ChainSection &sec = sections[k];
    const ChainSeg &prev = segs[vmod(k - 1)];
    const float3 pa = prev.at(0.0f, prev.s1);
    const float3 pb = prev.at(1.0f, prev.s1);
    /* A side an end section crossed ends on the crossing instead. */
    if (sec.cross_lo >= 0) {
      sec.vert_lo = vert_new(cu, sec.co_lo)->vert_id;
    }
    if (sec.cross_hi >= 0) {
      sec.vert_hi = vert_new(cu, sec.co_hi)->vert_id;
    }
    if (c.cut_on != nullptr) {
      const int cut = cut_at(c.cut_on, c.cut_a ? pa : pb, c.vert);
      if (cut == 0) {
        *r_err = "Could not cut the faces next to the chain";
        if (fillet_why_on()) {
          fprintf(stderr, "FILLET_WHY chain-cut-vert k=%d\n", k);
        }
        return false;
      }
      if (c.cut_a) {
        c.sa = c.walk_a = cut;
        c.extra_a = true;
      }
      else {
        c.sb = c.walk_b = cut;
        c.extra_b = true;
      }
    }
    if (c.sa == 0 && sec.cross_lo < 0) {
      c.sa = vert_new(cu, pa)->vert_id;
    }
    if (c.sb == 0 && sec.cross_hi < 0) {
      c.sb = vert_new(cu, pb)->vert_id;
    }
    if (sec.cross_lo < 0) {
      sec.vert_lo = c.sa;
    }
    if (sec.cross_hi < 0) {
      sec.vert_hi = c.sb;
    }
  }
  /* Vertices where the pieces of an end section meet: the ones of the sections they cross. */
  for (int e = 0; e < 2 && !closed; e++) {
    ChainEnd &end = ends[e];
    for (int p = 0; p + 1 < end.pieces.size(); p++) {
      const int k = std::max(end.pieces[p].seg, end.pieces[p + 1].seg);
      const ChainSection &sec = sections[k];
      end.cross_vert.append((sec.cross_lo == e) ? sec.vert_lo : sec.vert_hi);
    }
  }
  /* The vertex a spring starts or stops at. */
  auto spring_vert = [&](const int i, const int side, const bool at_to) {
    if (!closed) {
      const int e = at_to ? 1 : 0;
      if (i == end_seg[e][side]) {
        return sec_v[e][side];
      }
    }
    const ChainVert &c = cv[vmod(at_to ? i + 1 : i)];
    return (side == 0) ? c.sa : c.sb;
  };
  sheet_order_loops(cu);

  next_phase(PATHS);
  /* What the new edges replace. On each side the chain runs over one face between two
   * vertices where that side breaks: the face changes there, or the chain ends. On A the
   * walk runs with the chain, on B against it. A side that never breaks on a closed chain
   * is a whole loop. */
  Vector<Vector<CurveSheetEdge *>> paths;
  bool simple = true;
  for (int side = 0; side < 2 && simple; side++) {
    auto breaks_at = [&](const int k) {
      const ChainVert &c = cv[vmod(k)];
      return (side == 0 ? c.walk_a : c.walk_b) != 0;
    };
    int start = -1;
    for (int k = 0; k < verts_num && start < 0; k++) {
      if (breaks_at(k)) {
        start = k;
      }
    }
    if (start < 0) {
      /* Closed, and the same face all round. */
      const CurveSheetEdge *e0 = (side == 0) ? segs[0].ea : segs[0].eb;
      Vector<CurveSheetEdge *> path = loop_path(cu, e0->loop_id, e0->vert_a_id, e0->vert_a_id);
      simple = int(path.size()) == n;
      for (const ChainSeg &seg : segs) {
        simple = simple && path.contains(side == 0 ? seg.ea : seg.eb);
      }
      paths.append(std::move(path));
      continue;
    }
    const int runs_end = closed ? start + n : n;
    for (int i = start; i < runs_end && simple;) {
      int j = i;
      while (j + 1 < runs_end && !breaks_at(j + 1)) {
        j++;
      }
      const ChainVert &from = cv[vmod(i)];
      const ChainVert &to = cv[vmod(j + 1)];
      const CurveSheetEdge *e0 = (side == 0) ? segs[vmod(i)].ea : segs[vmod(i)].eb;
      Vector<CurveSheetEdge *> path =
          (side == 0) ?
              loop_path(cu, e0->loop_id, from.walk_a, to.walk_a, segs[vmod(i)].ea) :
              loop_path(cu, e0->loop_id, to.walk_b, from.walk_b, segs[vmod(j)].eb);
      const int expect = (j - i + 1) + int(side == 0 ? from.extra_a : from.extra_b) +
                         int(side == 0 ? to.extra_a : to.extra_b);
      simple = int(path.size()) == expect;
      for (int k = i; k <= j; k++) {
        const ChainSeg &seg = segs[vmod(k)];
        simple = simple && path.contains(side == 0 ? seg.ea : seg.eb);
      }
      paths.append(std::move(path));
      i = j + 1;
    }
  }
  auto through = [](const Vector<CurveSheetEdge *> &path, const int vert) {
    for (int i = 0; i + 1 < path.size(); i++) {
      if (path[i]->vert_b_id == vert) {
        return true;
      }
    }
    return false;
  };
  if (!closed && simple) {
    for (int e = 0; e < 2; e++) {
      /* Both rails ended on the corner vertex itself: the loop already runs through it, so
       * there is no stretch of it to take out. */
      if (end_vanished[e]) {
        continue;
      }
      Vector<CurveSheetEdge *> path = (e == 0) ?
                                          loop_path(cu, ends[0].loop_id, walk_v[0][1], walk_v[0][0]) :
                                          loop_path(cu, ends[1].loop_id, walk_v[1][0], walk_v[1][1]);
      const bool both_cut = mode[e][0] == END_CUT && mode[e][1] == END_CUT;
      /* A side cut on the end vertex starts the path there instead of running it through. */
      const bool on_corner = cut_on_corner[e][0] || cut_on_corner[e][1];
      simple = simple && !path.is_empty() &&
               (!both_cut || on_corner || through(path, ends[e].vert));
      paths.append(std::move(path));
    }
  }
  Vector<CurveSheetEdge *> gone;
  for (const Vector<CurveSheetEdge *> &path : paths) {
    for (CurveSheetEdge *g : path) {
      if (!gone.contains(g)) {
        gone.append(g);
      }
    }
  }
  for (const CurveSheetEdge *g : gone) {
    simple = simple && g->partner_edge_id != 0 &&
             gone.contains(edge_by_id(cu, g->partner_edge_id));
  }
  /* What the path partition came out as, whether it held or not. Set CHAIN_PARTITION to see
   * the shape that works next to the shape that does not: the partner of an edge that ends
   * up in the replacement set has itself to be in it, and which edges join decides that. */
  if (std::getenv("CHAIN_PARTITION") != nullptr) {
    fprintf(stderr,
            "CHAIN_PARTITION simple=%d closed=%d segments=%d paths=%d gone=%d\n",
            int(simple),
            int(closed),
            n,
            int(paths.size()),
            int(gone.size()));
    for (int i = 0; i < int(paths.size()); i++) {
      fprintf(stderr, "CHAIN_PARTITION_PATH index=%d count=%d", i, int(paths[i].size()));
      for (const CurveSheetEdge *edge : paths[i]) {
        fprintf(stderr,
                " e%d(p%d,f%d,l%d,%d->%d)",
                edge->edge_id,
                edge->partner_edge_id,
                edge->face_id,
                edge->loop_id,
                edge->vert_a_id,
                edge->vert_b_id);
      }
      fprintf(stderr, "\n");
    }
    for (const CurveSheetEdge *g : gone) {
      CurveSheetEdge *partner = edge_by_id(cu, g->partner_edge_id);
      fprintf(stderr,
              "CHAIN_PARTITION_GONE edge=%d face=%d loop=%d partner=%d"
              " present=%d face=%d loop=%d\n",
              g->edge_id,
              g->face_id,
              g->loop_id,
              g->partner_edge_id,
              int(partner != nullptr && gone.contains(partner)),
              partner != nullptr ? partner->face_id : 0,
              partner != nullptr ? partner->loop_id : 0);
    }
    for (int e = 0; e < 2; e++) {
      fprintf(stderr,
              "CHAIN_PARTITION_END index=%d vert=%d mode=%d,%d walk=%d,%d loop=%d\n",
              e,
              ends[e].vert,
              mode[e][0],
              mode[e][1],
              walk_v[e][0],
              walk_v[e][1],
              ends[e].loop_id);
    }
  }
  if (!simple) {
    fprintf(stderr,
            "CHAIN_SIMPLE_FAIL closed=%d segments=%d paths=%d gone=%d\n",
            closed,
            n,
            int(paths.size()),
            int(gone.size()));
    for (int i = 0; i < n; i++) {
      fprintf(stderr,
              "CHAIN_SEG index=%d edge=%d(partner=%d,verts=%d,%d,face=%d,loop=%d) "
              "opposite=%d(partner=%d,verts=%d,%d,face=%d,loop=%d)\n",
              i,
              segs[i].ea->edge_id,
              segs[i].ea->partner_edge_id,
              segs[i].ea->vert_a_id,
              segs[i].ea->vert_b_id,
              segs[i].ea->face_id,
              segs[i].ea->loop_id,
              segs[i].eb->edge_id,
              segs[i].eb->partner_edge_id,
              segs[i].eb->vert_a_id,
              segs[i].eb->vert_b_id,
              segs[i].eb->face_id,
              segs[i].eb->loop_id);
    }
    for (int i = 0; i < paths.size(); i++) {
      fprintf(stderr, "CHAIN_PATH index=%d count=%d edges=", i, int(paths[i].size()));
      for (const CurveSheetEdge *edge : paths[i]) {
        fprintf(stderr,
                "%d(%d,%d,%d,face=%d,loop=%d) ",
                edge->edge_id,
                edge->partner_edge_id,
                edge->vert_a_id,
                edge->vert_b_id,
                edge->face_id,
                edge->loop_id);
      }
      fprintf(stderr, "\n");
    }
    for (int e = 0; e < 2; e++) {
      fprintf(stderr,
              "CHAIN_END index=%d vert=%d mode=%d,%d walk=%d,%d loop=%d on_a=%d on_b=%d\n",
              e,
              ends[e].vert,
              mode[e][0],
              mode[e][1],
              walk_v[e][0],
              walk_v[e][1],
              ends[e].loop_id,
              ends[e].on_a != nullptr ? ends[e].on_a->edge_id : 0,
              ends[e].on_b != nullptr ? ends[e].on_b->edge_id : 0);
    }
    for (const CurveSheetEdge *edge : gone) {
      fprintf(stderr,
              "CHAIN_GONE edge=%d partner=%d partner_present=%d\n",
              edge->edge_id,
              edge->partner_edge_id,
              edge->partner_edge_id != 0 && gone.contains(edge_by_id(cu, edge->partner_edge_id)));
    }
    {
      Vector<int> dumped;
      for (const int lid : {segs[0].ea->loop_id, segs[0].eb->loop_id}) {
        if (dumped.contains(lid)) {
          continue;
        }
        dumped.append(lid);
        for (const CurveSheetEdge *we : edges_of_loop(cu, lid)) {
          const CurveSheetVertex *va = vert_by_id(cu, we->vert_a_id);
          const CurveSheetVertex *vb = vert_by_id(cu, we->vert_b_id);
          fprintf(stderr,
                  "CHAIN_LOOP loop=%d face=%d edge=%d partner=%d curve=%d %d(%.4f,%.4f,%.4f)->%d(%.4f,%.4f,%.4f)\n",
                  lid,
                  we->face_id,
                  we->edge_id,
                  we->partner_edge_id,
                  we->curve_id,
                  we->vert_a_id,
                  va != nullptr ? va->co[0] : 0.0f,
                  va != nullptr ? va->co[1] : 0.0f,
                  va != nullptr ? va->co[2] : 0.0f,
                  we->vert_b_id,
                  vb != nullptr ? vb->co[0] : 0.0f,
                  vb != nullptr ? vb->co[1] : 0.0f,
                  vb != nullptr ? vb->co[2] : 0.0f);
        }
      }
    }
    *r_err = "The vertices of the chain are not simple enough to fillet";
    return false;
  }

  next_phase(COMMIT);
  /* The fillet faces. */
  for (ChainSeg &seg : segs) {
    Nurb *fnu = chain_fillet_nurb(seg);
    if (fnu == nullptr) {
      *r_err = "Could not make the fillet face";
      return false;
    }
    BLI_addtail(&cu->nurb, fnu);
    seg.ff = MEM_callocN<CurveSheetFace>("CurveSheetFillet");
    seg.ff->face_id = sheet_id(cu);
    sheet_delta_link_edge(cu, seg.ea->edge_id, seg.ea->partner_edge_id, seg.ff->face_id, chamfer ? SROLE_CHAMFER : SROLE_FILLET);
    sheet_delta_link(cu, seg.ea->curve_id, seg.ff->face_id, SREL_GENERATED, chamfer ? SROLE_CHAMFER : SROLE_FILLET);
    seg.ff->nu_index = nurb_index(cu, fnu);
    seg.ff->tolerance = tol;
    seg.ff->flag = CU_SHEET_FACE_FILLET;
    seg.ff->role = CU_SURF_ROLE_FILLET;
    BLI_addtail(&cu->sheet_faces, seg.ff);
    /* The section carried along the edge: a cylinder or torus, a plane or cone for a
     * chamfer. */
    if (seg.roll) {
      carrier_set_free(cu, face_carrier(cu, seg.ff), seg.fit_error);
    }
    else {
      carrier_set_fillet(cu, face_carrier(cu, seg.ff), seg.sw, seg.sec);
    }
    seg.fl = MEM_callocN<CurveSheetLoop>("CurveSheetFilletLoop");
    seg.fl->loop_id = sheet_id(cu);
    seg.fl->face_id = seg.ff->face_id;
    seg.fl->kind = CU_SHEET_LOOP_OUTER;
    BLI_addtail(&cu->sheet_loops, seg.fl);
  }
  auto flat_uv = [](const Span<float2> uv) {
    Vector<float> out;
    for (const float2 &p : uv) {
      out.append(p.x);
      out.append(p.y);
    }
    return out;
  };
  /* One new edge, as #sheet_fillet_one adds them: its coedge on `face_a` runs `v_from` to
   * `v_to` along `co`, the one on `face_b` runs back. UV on `face_b` is `uv_b` when given;
   * otherwise each side projects `co`, seeded by `seeds_a` on `face_a` when given. */
  auto add_pair = [&](const CurveSheetFace *face_a,
                      const int loop_a,
                      const CurveSheetFace *face_b,
                      const int loop_b,
                      const int v_from,
                      const int v_to,
                      Vector<float3> co,
                      const Vector<float2> *seeds_a,
                      const Vector<float2> *uv_b,
                      const char continuity) {
    co.first() = float3(vert_by_id(cu, v_from)->co);
    co.last() = float3(vert_by_id(cu, v_to)->co);
    auto project = [&](Nurb *nu, const Vector<float2> *seeds) {
      Vector<float2> uv(co.size());
      for (int i = 0; i < co.size(); i++) {
        const float2 seed = (seeds != nullptr) ? (*seeds)[i] :
                                                 (i > 0 ? uv[i - 1] : float2(0.5f));
        project_point(nu, co[i], (seeds != nullptr || i > 0) ? &seed : nullptr, stol, uv[i]);
      }
      return uv;
    };
    Nurb *nu_a = nurb_at(cu, face_a->nu_index);
    Nurb *nu_b = nurb_at(cu, face_b->nu_index);
    const Vector<float2> ua = project(nu_a, seeds_a);
    const Vector<float2> ub = (uv_b != nullptr) ? *uv_b : project(nu_b, nullptr);
    CurveSheetEdge *own = make_span_edge(
        cu, loop_a, face_a->face_id, face_a->nu_index, v_from, v_to, 0);
    CurveSheetEdge *rev = make_span_edge(
        cu, loop_b, face_b->face_id, face_b->nu_index, v_to, v_from, 0);
    own->continuity = continuity;
    rev->continuity = continuity;
    CurveSheetCurve *c = curve_new(cu, co);
    curve_set_slot(c, 0, own, ua, false);
    curve_set_slot(c, 1, rev, ub, true);
    c->vert_a_id = v_from;
    c->vert_b_id = v_to;
    curve_measure(cu, c);
    curve_set_between(cu, c);
    make_share(cu, ob, own, rev);
    own->surf_curve_id = sheet_pcurve(cu, ob, nu_a, flat_uv(ua));
    rev->surf_curve_id = sheet_pcurve(cu, ob, nu_b, flat_uv(ub));
    return c;
  };

  /* Springs: where each fillet face touches the faces of its edge. */
  for (int i = 0; i < n; i++) {
    const ChainSeg &seg = segs[i];
    for (int side = 0; side < 2; side++) {
      const ChainSpring &sp = springs[i][side];
      if (!sp.live) {
        continue;
      }
      const float a = sp.s_from;
      const float b = sp.s_to;
      const int count = seg.roll ? roll_samples(*seg.roll, a, b) :
                        seg.sw.turn ?
                            std::max(9, 1 + int(ceilf(fabsf(b - a) / DEG2RADF(4.0f)))) :
                            9;
      Vector<float3> co;
      Vector<float2> on_f;
      for (int k = 0; k < count; k++) {
        /* On A the spring runs with the chain, on B against it. */
        const float f = float(k) / float(count - 1);
        const float s = (side == 0) ? a + (b - a) * f : b + (a - b) * f;
        co.append(seg.at(float(side), s));
        on_f.append(float2(seg.u_of(s), float(side)));
      }
      const int v_start = spring_vert(i, side, false);
      const int v_end = spring_vert(i, side, true);
      /* A chamfer meets the faces at a crease, a fillet tangentially. */
      const char g = chamfer ? 0 : 1;
      CurveSheetCurve *c =
          (side == 0) ?
              add_pair(seg.fa, seg.ea->loop_id, seg.ff, seg.fl->loop_id, v_start, v_end, co, nullptr, &on_f, g) :
              add_pair(seg.fb, seg.eb->loop_id, seg.ff, seg.fl->loop_id, v_end, v_start, co, nullptr, &on_f, g);
      if (seg.roll) {
        curve_set_free(c, seg.fit_error + small, 0);
      }
      else {
        curve_set_spring(cu, c, seg.sw, seg.sec, float(side));
      }
    }
  }
  /* Sections shared by neighboring fillet faces, over the part an end section leaves. */
  for (int k = 0; k < verts_num; k++) {
    if (!closed && (k == 0 || k == n)) {
      continue;
    }
    const ChainSeg &prev = segs[vmod(k - 1)];
    const ChainSeg &next = segs[vmod(k)];
    const ChainSection &sec = sections[k];
    const int count = std::max(3, 1 + int(ceilf((sec.v_hi - sec.v_lo) * float(steps))));
    Vector<float3> co;
    Vector<float2> on_prev, on_next;
    for (int j = 0; j < count; j++) {
      const float v = sec.v_lo + (sec.v_hi - sec.v_lo) * float(j) / float(count - 1);
      co.append(prev.at(v, prev.s1));
      on_prev.append(float2(prev.u_of(prev.s1), v));
      on_next.append(float2(next.u_of(next.s0), v));
    }
    CurveSheetCurve *sc = add_pair(next.ff, next.fl->loop_id, prev.ff, prev.fl->loop_id, sec.vert_lo, sec.vert_hi, co, &on_next, &on_prev, 1);
    if (!prev.roll) {
      curve_set_section(cu, sc, prev.sw, prev.sec, prev.s1);
    }
    else if (!next.roll) {
      curve_set_section(cu, sc, next.sw, next.sec, next.s0);
    }
    else {
      RollSection rs;
      if (prev.roll->section(prev.s1, rs)) {
        curve_set_roll_section(cu, sc, rs, chamfer);
      }
    }
  }
  if (!closed) {
    /* End sections, one edge for each fillet face they run over, and carried coedges, as
     * #sheet_fillet_one makes them. On the end face the section runs from B to A at the start
     * of the chain, from A to B at its end. */
    for (int e = 0; e < 2; e++) {
      const ChainEnd &end = ends[e];
      const int pieces_num = int(end.pieces.size());
      /* The end vanished to the corner vertex: the two springs already meet there, so there
       * is no width for a section to close. Carried coedges are still made. */
      for (int p = 0; p < pieces_num && !end_vanished[e]; p++) {
        const ChainEndPiece &piece = end.pieces[p];
        const ChainSeg &seg = segs[piece.seg];
        const int v_lo = (p == 0) ? sec_v[e][0] : end.cross_vert[p - 1];
        const int v_hi = (p + 1 == pieces_num) ? sec_v[e][1] : end.cross_vert[p];
        Vector<float3> co(piece.co.as_span());
        Vector<float2> seeds(piece.uv.as_span());
        Vector<float2> on_f;
        for (int c = 0; c < piece.v.size(); c++) {
          on_f.append(float2(seg.u_of(piece.s[c]), piece.v[c]));
        }
        if (e == 0) {
          std::reverse(co.begin(), co.end());
          std::reverse(seeds.begin(), seeds.end());
          std::reverse(on_f.begin(), on_f.end());
          add_pair(end.face, end.loop_id, seg.ff, seg.fl->loop_id, v_hi, v_lo, co, &seeds, &on_f, 0);
        }
        else {
          add_pair(end.face, end.loop_id, seg.ff, seg.fl->loop_id, v_lo, v_hi, co, &seeds, &on_f, 0);
        }
      }
      for (int s = 0; s < 2; s++) {
        if (mode[e][s] != END_CARRY) {
          continue;
        }
        const ChainSeg &seg = segs[end_seg[e][s]];
        const CurveSheetFace *face = (s == 0) ? seg.fa : seg.fb;
        const int loop = (s == 0) ? seg.ea->loop_id : seg.eb->loop_id;
        /* Out of the corner on A at the start and on B at the end, into it otherwise. */
        const bool out = (s == 0) == (e == 0);
        Vector<float3> co = carry[e][s];
        if (!out) {
          std::reverse(co.begin(), co.end());
        }
        const int corner = end.vert;
        if (fillet_why_on()) {
          fprintf(stderr,
                  "FILLET_WHY carry-pair e=%d s=%d support=%d end_face=%d corner=%d sec=%d "
                  "out=%d samples=%d\n",
                  e,
                  s,
                  face->face_id,
                  end.face->face_id,
                  corner,
                  sec_v[e][s],
                  int(out),
                  int(co.size()));
        }
        add_pair(face, loop, end.face, end.loop_id, out ? corner : sec_v[e][s], out ? sec_v[e][s] : corner, co, nullptr, nullptr, 0);
      }
    }
  }

  /* The edges of the chain, the vertices between them, and the coedges around them go. */
  for (CurveSheetEdge *g : gone) {
    curve_release(cu, g);
    sheet_unlink(cu, &cu->sheet_edges, g);
    MEM_freeN(g);
  }
  for (const ChainVert &c : cv) {
    bool used = false;
    for (const CurveSheetEdge &it : cu->sheet_edges) {
      used |= it.vert_a_id == c.vert || it.vert_b_id == c.vert;
    }
    for (const CurveSheetCurve &it : cu->sheet_curves) {
      used |= it.vert_a_id == c.vert || it.vert_b_id == c.vert;
    }
    CurveSheetVertex *v = vert_by_id(cu, c.vert);
    if (v != nullptr && !used) {
      sheet_unlink(cu, &cu->sheet_verts, v);
      MEM_freeN(v);
    }
    else if (v != nullptr) {
      /* Left between a carried coedge and the one it carries on: one edge again. */
      const bool dissolved = sheet_dissolve_vertex(cu, c.vert);
      if (fillet_why_on()) {
        int at = 0;
        for (const CurveSheetEdge &it : cu->sheet_edges) {
          at += int(it.vert_a_id == c.vert || it.vert_b_id == c.vert);
        }
        fprintf(stderr, "FILLET_WHY dissolve vert=%d ok=%d left=%d\n", c.vert, int(dissolved), at);
        if (!dissolved) {
          for (const CurveSheetEdge &it : cu->sheet_edges) {
            if (it.vert_a_id == c.vert || it.vert_b_id == c.vert) {
              fprintf(stderr,
                      "  at e=%d face=%d loop=%d %d->%d partner=%d curve=%d rev=%d\n",
                      it.edge_id,
                      it.face_id,
                      it.loop_id,
                      it.vert_a_id,
                      it.vert_b_id,
                      it.partner_edge_id,
                      it.curve_id,
                      int(it.reversed));
            }
          }
        }
      }
    }
  }
  sheet_order_loops(cu);
  sheet_rebuild(ob);
  completed = true;
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Ring fillet
 *
 * A shared edge that is one closed circle, as the rim of a boss: the fillet face is a whole
 * torus, closed around the axis like a cylinder carrier. On a face where the edge is an
 * imprint, a smaller or larger imprint circle takes its place. On a face where the edge is a
 * parameter side of a carrier that is linear across it, the end row of the carrier moves to
 * where the fillet touches, so the side stays a side. The sheet is sewn afterwards, the way
 * it is after any face is added.
 * \{ */

