/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Raise a face (R3-R5 of memo/relief_plan.md): one face of a body moved along its normal by a
 * height that is zero on its boundary. The edges stay where they are and so do the faces
 * around it, so there is no Boolean: the face gets a surface of its own and the faces around
 * keep theirs.
 *
 * The height comes from the distance `d` to the outline, measured in space from a point of the
 * face to the samples of its edges, through a profile that rises over a width `w` and is level
 * after it; or from a grayscale image laid over the outline's bounds, faded out over `w`. The
 * pillow of a sketch extrude raises the far face of its prism; the fade raises a region pressed
 * into a face; both come here.
 *
 * The new surface spans only the window of parameters the outline takes on the old one, with a
 * margin: a small region pressed into a large face (or across the seam of a closed one) is
 * fitted where it is, and nothing outside it costs rows. The parameters the face's edges keep
 * on it are moved into the window's, which is all the trims are read from.
 *
 * Part of sheet_kernel.cc; included after sheet_relief.inc, whose jet it uses.
 */
/** A sample of the outline where it turns by more than this is a corner. */
constexpr double relief_corner_cos = 0.906; /* 25 degrees. */

/**
 * The loops of `face`: the samples of their edges in walk order, in space and on the face's
 * surface. A closed direction of the surface is unwrapped along each loop; a loop that goes
 * round it does not close there, and the face is then refused.
 */
static bool relief_raise_loops(Curve *cu, const CurveSheetFace *face, ReliefRaise &r, const char **r_why)
{
  for (const CurveSheetLoop &loop : cu->sheet_loops) {
    if (loop.face_id != face->face_id) {
      continue;
    }
    ReliefOutline out;
    for (const CurveSheetEdge *edge : edges_of_loop(cu, loop.loop_id)) {
      Vector<float3> pts;
      Vector<float2> uv;
      r.whole |= edge->side >= 0;
      if (!coedge_points(cu, edge, pts) || !coedge_uv(cu, edge, uv) || uv.size() != pts.size()) {
        *r_why = "An edge of the face has no samples on it";
        return false;
      }
      /* The last sample of an edge is the first of the next. */
      for (int i = 0; i + 1 < pts.size(); i++) {
        out.co.append(pts[i]);
        out.uv.append(double2(uv[i]));
      }
    }
    if (out.co.size() < 3) {
      *r_why = "The face has no outline to raise from";
      return false;
    }
    for (int axis = 0; axis < 2; axis++) {
      if (!r.surface.cyclic[axis]) {
        continue;
      }
      for (int i = 1; i < out.uv.size(); i++) {
        out.uv[i][axis] -= floor(out.uv[i][axis] - out.uv[i - 1][axis] + 0.5);
      }
      if (fabs(out.uv.last()[axis] - out.uv.first()[axis]) > 0.5) {
        *r_why = "The face goes all the way round its surface; raise a part of it";
        return false;
      }
    }
    if (loop.kind == CU_SHEET_LOOP_OUTER) {
      r.loops.prepend(std::move(out));
    }
    else {
      r.loops.append(std::move(out));
    }
  }
  if (r.loops.is_empty()) {
    *r_why = "The face has no outline to raise from";
    return false;
  }
  /* The runs of each loop between its corners; a loop without one is one run. */
  for (const int l : r.loops.index_range()) {
    const Span<float3> co = r.loops[l].co;
    const int n = int(co.size());
    Vector<int> corners;
    for (int i = 0; i < n; i++) {
      const float3 in = co[i] - co[(i + n - 1) % n];
      const float3 out = co[(i + 1) % n] - co[i];
      const float lens = math::length(in) * math::length(out);
      if (lens > 0.0f && double(math::dot(in, out)) < relief_corner_cos * double(lens)) {
        corners.append(i);
      }
    }
    if (corners.is_empty()) {
      r.runs.append({l, 0, n});
      continue;
    }
    for (const int c : corners) {
      r.corners.append(co[c]);
    }
    for (const int c : corners.index_range()) {
      const int start = corners[c];
      const int end = corners[(c + 1) % corners.size()];
      r.runs.append({l, start, ((end - start) % n + n) % n == 0 ? n : ((end - start) % n + n) % n});
    }
  }
  /* The middle the closed directions are read around, and every loop moved next to it. */
  double2 lo(1.0e30), hi(-1.0e30);
  for (const double2 &uv : r.loops.first().uv) {
    lo = math::min(lo, uv);
    hi = math::max(hi, uv);
  }
  r.middle = (lo + hi) * 0.5;
  for (int axis = 0; axis < 2; axis++) {
    if (!r.surface.cyclic[axis]) {
      continue;
    }
    for (ReliefOutline &loop : r.loops) {
      double mid = 0.0;
      for (const double2 &uv : loop.uv) {
        mid += uv[axis];
      }
      mid /= double(loop.uv.size());
      const double shift = floor(mid - r.middle[axis] + 0.5);
      for (double2 &uv : loop.uv) {
        uv[axis] -= shift;
      }
    }
  }
  return true;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Raise
 * \{ */

bool ed_sheet_relief_params_valid(const SheetReliefParams &params, const char **r_msg)
{
  if (params.source == CU_RELIEF_SOURCE_IMAGE) {
    if (params.image[0] == '\0') {
      *r_msg = "Pick an image for the relief";
      return false;
    }
    if (params.rise == 0.0f && params.base == 0.0f) {
      *r_msg = "The relief has no height";
      return false;
    }
    return true;
  }
  if (params.rise == 0.0f) {
    *r_msg = "The relief has no height";
    return false;
  }
  if (params.width < 0.0f) {
    *r_msg = "The width cannot be negative";
    return false;
  }
  return true;
}

/** The face `face_id` on a surface of its own: a copy, when other faces share its surface. */
static Nurb *relief_raise_own_surface(Object *ob, CurveSheetFace *face)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  int users = 0;
  for (const CurveSheetFace &it : cu->sheet_faces) {
    users += it.nu_index == face->nu_index;
  }
  if (users <= 1) {
    return nurb_at(cu, face->nu_index);
  }
  return detach_face(ob, face);
}

/** +1 when the surface normal (dU x dV) of `face` points out of the body, -1 when it points in. */
static double relief_raise_out(Curve *cu, const CurveSheetFace *face, const ReliefRaise &r)
{
  if (face->sense != 0) {
    return (face->sense > 0) ? 1.0 : -1.0;
  }
  float inside[3];
  face_inside_point(cu, face->face_id, inside);
  float2 uv;
  project_point(r.nu, float3(inside), nullptr, sheet_sample_tol(cu), uv);
  ReliefJet jet;
  relief_jet(r.surface, double2(uv), jet);
  const double3 n = math::normalize(math::cross(jet.su, jet.sv));
  const Vector<int> carriers = sheet_carrier_nurbs(cu);
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (const int index : carriers) {
    const Nurb *cnu = nurb_at(cu, index);
    for (int i = 0; cnu != nullptr && i < cnu->pntsu * cnu->pntsv; i++) {
      lo = math::min(lo, float3(cnu->bp[i].vec));
      hi = math::max(hi, float3(cnu->bp[i].vec));
    }
  }
  const float h = std::max(math::distance(lo, hi) * 1.0e-3f, 2.0f * sheet_tol_of(cu));
  const float3 probe = float3(inside) + float3(n) * h;
  return body_contains(cu, carriers, probe) ? -1.0 : 1.0;
}

/** The largest distance in from the outline, over a grid on the window and then climbed to. */
static double relief_raise_inradius(const ReliefRaise &r)
{
  constexpr int n = 97;
  double best = 0.0;
  double2 at = r.from_window(double2(0.5));
  auto depth = [&](const double2 &uv) {
    double3 p, nrm;
    r.base(uv, p, nrm);
    return r.distance(float3(p), uv);
  };
  for (int j = 0; j < n; j++) {
    for (int i = 0; i < n; i++) {
      const double2 uv = r.from_window(double2(double(i) / (n - 1), double(j) / (n - 1)));
      const double d = depth(uv);
      if (d > best) {
        best = d;
        at = uv;
      }
    }
  }
  /* A grid misses the deepest point by up to a cell: climb to it. */
  double2 step = (r.hi - r.lo) / double(n - 1);
  for (int round = 0; round < 60 && step.x + step.y > 1.0e-10; round++) {
    bool moved = false;
    for (const double2 dir : {double2(1, 0), double2(-1, 0), double2(0, 1), double2(0, -1)}) {
      const double2 uv = at + dir * step;
      const double d = depth(uv);
      if (d > best) {
        best = d;
        at = uv;
        moved = true;
      }
    }
    if (!moved) {
      step *= 0.5;
    }
  }
  return best;
}

/** The frame the image lies in: the tangent plane of the face at the middle of its outline. */
static void relief_raise_frame(ReliefRaise &r, const float3 &x_dir)
{
  ReliefJet jet;
  relief_jet(r.surface, r.middle, jet);
  const double3 n = math::normalize(math::cross(jet.su, jet.sv)) * r.surface.out;
  double3 x = (math::length_squared(x_dir) > 0.0f) ? double3(x_dir) : jet.su;
  x = x - n * math::dot(x, n);
  if (math::length_squared(x) < 1.0e-20) {
    x = jet.su - n * math::dot(jet.su, n);
  }
  r.frame_o = jet.p;
  r.frame_x = math::normalize(x);
  r.frame_y = math::cross(n, r.frame_x);
  double2 lo(1.0e300), hi(-1.0e300);
  for (const float3 &p : r.loops.first().co) {
    const double3 rel = double3(p) - r.frame_o;
    const double2 q(math::dot(rel, r.frame_x), math::dot(rel, r.frame_y));
    lo = math::min(lo, q);
    hi = math::max(hi, q);
  }
  r.frame_lo = lo;
  r.frame_hi = hi;
}

/**
 * Everything the height needs, read from face `face_id` of `cu` with its surface `nu` (which is
 * not changed): the outline, the side out of the body, the window, the depth of the face, and
 * the profile or the image. `image_x` is in the object's space.
 */
bool relief_raise_prepare(Curve *cu,
                                 const int face_id,
                                 Nurb *nu,
                                 const SheetReliefParams &params,
                                 const ReliefImage *image,
                                 const float3 &image_x,
                                 ReliefRaise &r,
                                 const char **r_why)
{
  const CurveSheetFace *face = face_by_id(cu, face_id);
  if (face == nullptr || nu == nullptr || !is_face_nurb(nu)) {
    *r_why = "The face has no surface to raise";
    return false;
  }
  r.face_id = face_id;
  r.nu = nu;
  r.surface.nu = nu;
  r.surface.cyclic[0] = (nu->flagu & CU_NURB_CYCLIC) != 0;
  r.surface.cyclic[1] = (nu->flagv & CU_NURB_CYCLIC) != 0;
  if (!relief_raise_loops(cu, face, r, r_why)) {
    return false;
  }
  r.surface.out = relief_raise_out(cu, face, r);
  if (r.whole) {
    if (r.surface.cyclic[0] || r.surface.cyclic[1]) {
      *r_why = "The face goes all the way round its surface; raise a part of it";
      return false;
    }
    r.lo = double2(0.0);
    r.hi = double2(1.0);
  }
  else {
    double2 lo(1.0e30), hi(-1.0e30);
    for (const double2 &uv : r.loops.first().uv) {
      lo = math::min(lo, uv);
      hi = math::max(hi, uv);
    }
    for (int axis = 0; axis < 2; axis++) {
      const double margin = 0.05 * std::max(hi[axis] - lo[axis], 1.0e-6);
      lo[axis] -= margin;
      hi[axis] += margin;
      if (r.surface.cyclic[axis]) {
        if (hi[axis] - lo[axis] >= 1.0) {
          *r_why = "The face goes all the way round its surface; raise a part of it";
          return false;
        }
      }
      else {
        lo[axis] = std::max(lo[axis], 0.0);
        hi[axis] = std::min(hi[axis], 1.0);
      }
    }
    r.lo = lo;
    r.hi = hi;
  }
  r.inradius = relief_raise_inradius(r);
  if (!(r.inradius > 0.0)) {
    *r_why = "The face has no inside to raise";
    return false;
  }
  double width = double(params.width);
  if (params.source == CU_RELIEF_SOURCE_IMAGE) {
    width = (width > 0.0) ? width : 0.25 * r.inradius;
    if (!r.profile.set(CU_RELIEF_FADE, 1.0, width, r_why)) {
      return false;
    }
    r.image = image;
    r.image_base = params.base;
    r.image_rise = params.rise;
    relief_raise_frame(r, image_x);
  }
  else {
    width = (width > 0.0) ? width : r.inradius;
    if (!r.profile.set(params.profile, params.rise, width, r_why)) {
      return false;
    }
    if (r.profile.kind != CU_RELIEF_FADE && !r.corners.is_empty()) {
      r.corner_fade.set(CU_RELIEF_FADE, params.rise, width, r_why);
      r.corner_reach = 0.5 * std::min(width, r.inradius);
    }
  }
  return true;
}

/**
 * Fit the raised face over the window, `dense` samples the shorter way and as many more the
 * longer as it is longer. Checked at the edges' samples against `edge_tol` and between the
 * samples inside the outline against twice that. Null with why.
 */
static Nurb *relief_raise_fit(const ReliefRaise &r,
                              const float edge_tol,
                              SheetReliefReport &report,
                              const char **r_why)
{
  namespace fit = bke::nurbs_fit;
  int dense_u = 65, dense_v = 65;
  {
    ReliefJet jet;
    relief_jet(r.surface, r.from_window(double2(0.5)), jet);
    const double len_u = math::length(jet.su) * (r.hi.x - r.lo.x);
    const double len_v = math::length(jet.sv) * (r.hi.y - r.lo.y);
    if (len_u > len_v && len_v > 0.0) {
      dense_u = std::min(int(65.0 * len_u / len_v), 257);
    }
    else if (len_u > 0.0) {
      dense_v = std::min(int(65.0 * len_v / len_u), 257);
    }
  }
  const bool why_env = std::getenv("SHEET_RELIEF_WHY") != nullptr;
  for (int round = 0; round < 3; round++) {
    const int nu_n = std::min(((dense_u - 1) << round) + 1, 513);
    const int nv_n = std::min(((dense_v - 1) << round) + 1, 513);
    Vector<float> pu(nu_n), pv(nv_n);
    for (int i = 0; i < nu_n; i++) {
      pu[i] = float(i) / float(nu_n - 1);
    }
    for (int j = 0; j < nv_n; j++) {
      pv[j] = float(j) / float(nv_n - 1);
    }
    Nurb *samples = ed_nurb_new_surface(nu_n, nv_n, 2, 2, CU_NURB_ENDPOINT, CU_NURB_ENDPOINT);
    if (samples == nullptr) {
      *r_why = "Could not sample the face";
      return nullptr;
    }
    double peak = 0.0;
    for (int j = 0; j < nv_n; j++) {
      for (int i = 0; i < nu_n; i++) {
        double h = 0.0;
        const double3 q = r.raised(r.from_window(double2(pu[i], pv[j])), &h);
        peak = std::max(peak, fabs(h));
        BPoint *bp = &samples->bp[j * nu_n + i];
        copy_v3_v3(bp->vec, float3(q));
        bp->vec[3] = 1.0f;
      }
    }
    fit::FitStats stats_u, stats_v;
    Nurb *fitted = fit::fit_surface(
        *samples, pu, pv, fit::default_order, edge_tol, fit::max_fit_rows, &stats_u, &stats_v, -1.0f);
    BKE_nurb_free(samples);
    if (fitted == nullptr || fitted->orderu < 3 || fitted->orderv < 3) {
      /* A direction that did not fit keeps its samples as a ruled net. */
      if (why_env) {
        fprintf(stderr,
                "SHEET_RELIEF_WHY raise samples=%dx%d no fit (rows %d/%d err %.3g/%.3g tol %.3g)\n",
                nu_n,
                nv_n,
                stats_u.rows,
                stats_v.rows,
                double(stats_u.max_error),
                double(stats_v.max_error),
                double(edge_tol));
      }
      if (fitted != nullptr) {
        BKE_nurb_free(fitted);
      }
      continue;
    }
    /* The outline: where the face meets the faces around it, which did not move. */
    float edge = 0.0f;
    for (const ReliefOutline &loop : r.loops) {
      for (int i = 0; i < loop.co.size(); i++) {
        const double2 st = r.to_window(loop.uv[i]);
        float got[3];
        sheet_face_point(fitted, float(st.x), float(st.y), got);
        edge = std::max(edge, math::distance(loop.co[i], float3(got)));
      }
    }
    /* Between the samples, inside the outline. */
    float worst = 0.0f;
    const int step_u = std::max(nu_n / 128, 1), step_v = std::max(nv_n / 128, 1);
    for (int j = 0; j + 1 < nv_n; j += step_v) {
      for (int i = 0; i + 1 < nu_n; i += step_u) {
        const double2 st(0.5 * (pu[i] + pu[i + 1]), 0.5 * (pv[j] + pv[j + 1]));
        const double2 uv = r.from_window(st);
        if (!r.inside(uv)) {
          continue;
        }
        float got[3];
        sheet_face_point(fitted, float(st.x), float(st.y), got);
        worst = std::max(worst, float(math::distance(r.raised(uv), double3(float3(got)))));
      }
    }
    if (why_env) {
      fprintf(stderr,
              "SHEET_RELIEF_WHY raise samples=%dx%d rows=%dx%d worst=%.3g edge=%.3g tol=%.3g "
              "width=%.4g peak=%.4g window=[%.4f %.4f]x[%.4f %.4f]\n",
              nu_n,
              nv_n,
              fitted->pntsu,
              fitted->pntsv,
              double(worst),
              double(edge),
              double(edge_tol),
              r.profile.width,
              peak,
              r.lo.x,
              r.hi.x,
              r.lo.y,
              r.hi.y);
    }
    if (worst > 2.0f * edge_tol || edge > edge_tol) {
      BKE_nurb_free(fitted);
      continue;
    }
    report.rows_u = fitted->pntsu;
    report.rows_v = fitted->pntsv;
    report.height = float(peak);
    report.width = float(r.profile.width);
    return fitted;
  }
  *r_why = "The relief has more detail than a surface can hold within the sheet tolerance (at "
           "most 128 rows each way): widen the profile, or blur the image";
  return nullptr;
}

/**
 * Put `fitted` in as the surface of the face, its parameters the window's: the samples of the
 * face's edges on it move to the window's parameters, and their curve-on-surface (the old
 * surface's) is let go.
 */
static void relief_raise_sense(Curve *cu, const int face_id);
static void relief_raise_commit(Object *ob, ReliefRaise &r, Nurb *fitted, const float edge_tol)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  relief_take_net(r.nu, fitted);
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.face_id != r.face_id) {
      continue;
    }
    edge.surf_curve_id = 0;
    CurveSheetCurve *curve = curve_by_id(cu, edge.curve_id);
    const int slot = (curve != nullptr) ? curve_slot_of(curve, edge.edge_id) : -1;
    float *uv = (slot >= 0) ? curve_slot_uv(curve, slot) : nullptr;
    if (uv == nullptr) {
      continue;
    }
    if (!r.whole) {
      for (int i = 0; i < curve->co_num; i++) {
        const double2 st = r.to_window(double2(uv[i * 2], uv[i * 2 + 1]));
        uv[i * 2] = float(st.x);
        uv[i * 2 + 1] = float(st.y);
      }
    }
    /* One that was the meeting of two carriers is no longer found from them. */
    if (curve->curve_kind == CU_SHEET_CURVE_KIND_INTERSECTION) {
      curve_set_free(curve, edge_tol, curve->curve_flag);
    }
    curve_measure(cu, curve);
  }
  carrier_set_free(cu, face_carrier(cu, face_by_id(cu, r.face_id)), edge_tol);
  sheet_assign_kind(cu);
  /* The orientation pass gives a carrier the sign of its trim. This face kept the parameter
   * direction of the surface it was lifted off, and that sign is the one the solid already
   * used; the trim's own area can read the other way and turn the face into the body. */
  relief_raise_sense(cu, r.face_id);
  sheet_sense_to_draw(cu);
  sheet_sync_trims(ob, cu);
}

/**
 * Point `face_id` out of the body: -1 when dU x dV points into it. The face was just given a
 * surface of its own, so the sense it had on the shared surface is no longer the one a trim
 * area on the new surface produces.
 */
static void relief_raise_sense(Curve *cu, const int face_id)
{
  CurveSheetFace *face = face_by_id(cu, face_id);
  Nurb *nu = (face != nullptr) ? nurb_at(cu, face->nu_index) : nullptr;
  if (face == nullptr || !is_face_nurb(nu)) {
    return;
  }
  float inside[3];
  face_inside_point(cu, face->face_id, inside);
  float2 uv(0.5f);
  project_point(nu, inside, nullptr, sheet_sample_tol(cu), uv);
  ReliefTarget surface;
  surface.nu = nu;
  surface.cyclic[0] = (nu->flagu & CU_NURB_CYCLIC) != 0;
  surface.cyclic[1] = (nu->flagv & CU_NURB_CYCLIC) != 0;
  surface.out = 1.0;
  ReliefJet jet;
  relief_jet(surface, double2(uv), jet);
  const double3 n = math::cross(jet.su, jet.sv);
  if (math::length_squared(n) < 1.0e-20) {
    return;
  }
  const Vector<int> carriers = sheet_carrier_nurbs(cu);
  float3 lo(1.0e30f), hi(-1.0e30f);
  for (const int index : carriers) {
    const Nurb *cnu = nurb_at(cu, index);
    for (int i = 0; cnu != nullptr && i < cnu->pntsu * cnu->pntsv; i++) {
      lo = math::min(lo, float3(cnu->bp[i].vec));
      hi = math::max(hi, float3(cnu->bp[i].vec));
    }
  }
  const float h = std::max(math::distance(lo, hi) * 1.0e-3f, 2.0f * sheet_tol_of(cu));
  const float3 probe = float3(inside) + float3(math::normalize(n)) * h;
  face->sense = body_contains(cu, carriers, probe) ? -1 : 1;
}

/**
 * How close the raised face is held to its edges and to the height it was asked for: a fiftieth
 * of the height or a quarter of the body's tolerance, whichever is less, and no closer than the
 * faces of a relief are fitted. Where an outline turns a corner with its profile not level there
 * (a round or a chamfer), the height has a point no surface follows; this is what pays for it.
 */
static float relief_raise_tol(const Curve *cu, const SheetReliefParams &params)
{
  const float height = std::max(fabsf(params.rise), fabsf(params.base + params.rise));
  return std::max(4.0f * relief_fit_tol(cu, nullptr),
                  std::min(0.25f * sheet_tol_of(cu), 0.02f * height));
}

int ed_sheet_relief_raise(Object *ob,
                          const int face_id,
                          const SheetReliefParams &params,
                          const char **r_msg,
                          SheetReliefReport *r_report)
{
  if (ob == nullptr || ob->type != OB_SURF || ob->data == nullptr) {
    *r_msg = "Raise needs a sheet body";
    return -1;
  }
  if (!ed_sheet_relief_params_valid(params, r_msg)) {
    return -1;
  }
  Curve *cu0 = id_cast<Curve *>(ob->data);
  if (face_by_id(cu0, face_id) == nullptr) {
    *r_msg = "The face is not on the body";
    return -1;
  }
  ReliefImage image;
  if (params.source == CU_RELIEF_SOURCE_IMAGE &&
      !image.load(params.image, params.image_base, params.blur, params.invert, r_msg))
  {
    return -1;
  }
  const bool solid = cu0->sheet_kind == CU_SHEET_KIND_SOLID;
  SheetReliefReport report;
  const float3 image_x = math::transform_direction(math::invert(ob->object_to_world()),
                                                   float3(params.image_x));
  /* The sides a sphere's poles shrink to have no partner and close nothing: no more of those. */
  const int open_before = sheet_open_edges(cu0);
  const SheetLocalResult result = sheet_local_commit(ob, [&](Curve * /*before*/, SheetLocalCheck &check) {
    check.solid = solid && open_before == 0;
    check.why = "The raised face did not stay part of a closed body";
    check.name = "raise";
    if (solid && open_before != 0) {
      check.intent = [&](Curve * /*before*/, const char **r_why) {
        const Curve *now = id_cast<const Curve *>(ob->data);
        if (now->sheet_kind != CU_SHEET_KIND_SOLID || sheet_open_edges(now) > open_before) {
          *r_why = "The raised face did not stay part of a closed body";
          return false;
        }
        return true;
      };
    }
    Curve *cu = id_cast<Curve *>(ob->data);
    Nurb *nu = relief_raise_own_surface(ob, face_by_id(cu, face_id));
    cu = id_cast<Curve *>(ob->data);
    const char *why = "The face could not be raised";
    ReliefRaise r;
    if (!relief_raise_prepare(cu, face_id, nu, params, &image, image_x, r, &why)) {
      return SheetLocalResult::refused(why);
    }
    const float edge_tol = relief_raise_tol(cu, params);
    Nurb *fitted = relief_raise_fit(r, edge_tol, report, &why);
    if (fitted == nullptr) {
      return SheetLocalResult::refused(why);
    }
    if (params.source == CU_RELIEF_SOURCE_IMAGE) {
      report.image_step = float(fabs(double(params.rise)) * image.step);
    }
    relief_raise_commit(ob, r, fitted, edge_tol);
    return SheetLocalResult::done();
  });
  if (!result.ok()) {
    *r_msg = result.why;
    return -1;
  }
  if (r_report != nullptr) {
    *r_report = report;
  }
  *r_msg = "Raised the face";
  return 1;
}

/** \} */
