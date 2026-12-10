/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Sheet body basics: ids, NURB lookup, side evaluation, and the vertex, edge and face records.
 * Part of sheet_kernel.cc; included there in the order the bodies ran in.
 */

static void sheet_delta_forget(const Curve *cu);

/**
 * A surface object and its curve outside of Main, for a tool body the kernel builds, uses and
 * drops within one call (the offset's prism or cylinder, a shell's cavity): Main and the scene
 * never see it, so an operation in a node tree can make one too. As #BKE_curve_add makes the
 * curve; nothing counts users, so freeing it does not follow its pointers.
 */
static Object *sheet_tool_surface_new(const char *name)
{
  Curve *cu = static_cast<Curve *>(BKE_libblock_alloc(
      nullptr, ID_CU_LEGACY, name, LIB_ID_CREATE_NO_MAIN | LIB_ID_CREATE_NO_USER_REFCOUNT));
  BKE_curve_init(cu, OB_SURF);
  Object *ob = BKE_object_add_only_object(nullptr, OB_SURF, name);
  ob->data = &cu->id;
  return ob;
}

/** Free an object of #sheet_tool_surface_new, its curve first (the curve may point to it). */
static void sheet_tool_surface_free(Object *ob)
{
  if (ob == nullptr) {
    return;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  ob->data = nullptr;
  if (cu != nullptr) {
    sheet_delta_forget(cu);
    BKE_id_free(nullptr, cu);
  }
  BKE_id_free(nullptr, ob);
}

bool ed_sheet_in_node()
{
  return sheet_state().in_node;
}

bool sheet_profile_enabled()
{
  static const bool enabled = []() {
    const char *value = std::getenv("CURVESHEET_PROFILE");
    return value != nullptr && value[0] == '1' && value[1] == '\0';
  }();
  return enabled;
}

/**
 * The per-step traces of the boolean and the arrangement: one line per face, cycle or crossing.
 * They are a debug aid, not an error report, and an interactive boolean pays for them on every
 * run, so they are off unless `CURVESHEET_DEBUG=1`.
 */
static bool sheet_debug_enabled()
{
  static const bool enabled = []() {
    const char *value = std::getenv("CURVESHEET_DEBUG");
    return value != nullptr && value[0] == '1' && value[1] == '\0';
  }();
  return enabled;
}

float sheet_tol_of(const Curve *cu)
{
  return (cu != nullptr && cu->sheet_tol > 0.0f) ? cu->sheet_tol : 1.0e-4f;
}

/**
 * How far a point at `p` can be off what it was meant to be just by being stored: control points
 * are floats, so away from the origin a circle or a plane is known no closer than this. A check
 * that holds geometry closer fails there, and only there (R4 of memo/local_edit_core_plan.md).
 * Near the origin it is below a micron.
 */
static float sheet_float_noise(const float3 &p)
{
  return 8.0f * std::numeric_limits<float>::epsilon() *
         std::max({fabsf(p.x), fabsf(p.y), fabsf(p.z), 1.0f});
}

static void sheet_delta_created(const Curve *cu, int id);
void sheet_hist_clear(Curve *cu)
{
  if (cu == nullptr) {
    return;
  }
  for (CurveHistStep &step : listbase_typed<CurveHistStep>(cu->hist_steps).items_mutable()) {
    BLI_remlink(&cu->hist_steps, &step);
    BKE_curve_hist_step_free(&step);
  }
}

static int sheet_id(Curve *cu)
{
  if (cu->sheet_next_id <= 0) {
    cu->sheet_next_id = 1;
  }
  const int id = cu->sheet_next_id++;
  sheet_delta_created(cu, id);
  return id;
}

Nurb *nurb_at(Curve *cu, int index)
{
  int i = 0;
  for (Nurb &nu : cu->nurb) {
    if (i == index) {
      return &nu;
    }
    i++;
  }
  return nullptr;
}

int nurb_index(Curve *cu, const Nurb *nu)
{
  int i = 0;
  for (Nurb &it : cu->nurb) {
    if (&it == nu) {
      return i;
    }
    i++;
  }
  return -1;
}

bool is_face_nurb(const Nurb *nu)
{
  return nu != nullptr && nu->type == CU_NURBS && nu->bp != nullptr && nu->pntsu >= 2 &&
         nu->pntsv >= 2;
}

static void bp_get(const Nurb *nu, int u, int v, float p[3])
{
  const int uu = clamp_i(u, 0, nu->pntsu - 1);
  const int vv = clamp_i(v, 0, nu->pntsv - 1);
  copy_v3_v3(p, nu->bp[vv * nu->pntsu + uu].vec);
}

void side_point(const Nurb *nu, int side, float t, float p[3], float inward[3])
{
  t = clamp_f(t, 0.0f, 1.0f);
  const float fu = t * float(nu->pntsu - 1);
  const float fv = t * float(nu->pntsv - 1);
  int u0 = 0, v0 = 0, u1 = 0, v1 = 0, iu = 0, iv = 0;
  float s = 0.0f;
  switch (side) {
    case CU_SHEET_SIDE_U1:
      u0 = u1 = nu->pntsu - 1;
      v0 = int(floorf(fv));
      v1 = std::min(v0 + 1, nu->pntsv - 1);
      s = fv - float(v0);
      iu = -1;
      iv = 0;
      break;
    case CU_SHEET_SIDE_V1:
      v0 = v1 = nu->pntsv - 1;
      u0 = nu->pntsu - 1 - int(floorf(fu));
      u1 = std::max(u0 - 1, 0);
      s = fu - floorf(fu);
      iu = 0;
      iv = -1;
      break;
    case CU_SHEET_SIDE_U0:
      u0 = u1 = 0;
      v0 = nu->pntsv - 1 - int(floorf(fv));
      v1 = std::max(v0 - 1, 0);
      s = fv - floorf(fv);
      iu = 1;
      iv = 0;
      break;
    default:
      v0 = v1 = 0;
      u0 = int(floorf(fu));
      u1 = std::min(u0 + 1, nu->pntsu - 1);
      s = fu - float(u0);
      iu = 0;
      iv = 1;
      break;
  }
  float a[3], b[3];
  bp_get(nu, u0, v0, a);
  bp_get(nu, u1, v1, b);
  interp_v3_v3v3(p, a, b, s);
  float n0[3], n1[3];
  bp_get(nu, u0 + iu, v0 + iv, n0);
  bp_get(nu, u1 + iu, v1 + iv, n1);
  float nxt[3];
  interp_v3_v3v3(nxt, n0, n1, s);
  sub_v3_v3v3(inward, nxt, p);
}

static void side_uv_at(int side, float t, float &u, float &v);

/* Exact samples for the fitted fillet, offset and wall faces. #BKE_nurb_eval_surface passes
 * the order where its basis expects the degree, so these use #ED_nurb_eval_surface_d3.
 * That one does not wrap cyclic spans, so cyclic faces keep the control net constructions. */

/** Open in both directions with valid knots, so #face_eval reaches the whole face. */
bool face_exact_ok(const Nurb *nu)
{
  return is_face_nurb(nu) && nu->knotsu != nullptr && nu->knotsv != nullptr &&
         (nu->flagu & CU_NURB_CYCLIC) == 0 && (nu->flagv & CU_NURB_CYCLIC) == 0 &&
         nu->orderu <= nu->pntsu && nu->orderv <= nu->pntsv;
}

/** Point and first derivatives at knot domain parameters. */
static bool face_eval_domain(
    const Nurb *nu, float u, float v, float p[3], float du[3], float dv[3])
{
  if (sheet_solve_cancelled()) {
    return false;
  }
  EdNurbDeriv3 d;
  if (!ED_nurb_eval_surface_d3(nu, u, v, &d)) {
    return false;
  }
  copy_v3_v3(p, d.point);
  if (du != nullptr) {
    copy_v3_v3(du, d.du);
  }
  if (dv != nullptr) {
    copy_v3_v3(dv, d.dv);
  }
  return true;
}

/** #face_eval_domain at parameters normalized to [0, 1]. */
bool face_eval(const Nurb *nu, float s, float t, float p[3], float du[3], float dv[3])
{
  float umin = 0.0f, umax = 1.0f, vmin = 0.0f, vmax = 1.0f;
  BKE_nurbs_domain(const_cast<Nurb *>(nu), &umin, &umax, &vmin, &vmax);
  return face_eval_domain(nu, umin + (umax - umin) * s, vmin + (vmax - vmin) * t, p, du, dv);
}

/** Knot intervals of nonzero length in the domain of an open direction. */
static int knot_spans(const float *knots, int pnts, int order)
{
  int spans = 0;
  for (int k = order - 1; k < pnts; k++) {
    if (knots[k + 1] > knots[k]) {
      spans++;
    }
  }
  return std::max(spans, 1);
}

/** Polynomial spans of the face along `side`. */
static int side_spans(const Nurb *nu, int side)
{
  if (side == CU_SHEET_SIDE_V0 || side == CU_SHEET_SIDE_V1) {
    return knot_spans(nu->knotsu, nu->pntsu, nu->orderu);
  }
  return knot_spans(nu->knotsv, nu->pntsv, nu->orderv);
}

/**
 * Exact point of the evaluated boundary of `side` at `t`, walking the way #side_point does,
 * and the unit cross derivative into the face.
 */
static bool side_eval(const Nurb *nu, int side, float t, float p[3], float inward[3])
{
  float s = 0.0f, w = 0.0f;
  side_uv_at(side, clamp_f(t, 0.0f, 1.0f), s, w);
  float du[3], dv[3];
  if (!face_eval(nu, s, w, p, du, dv)) {
    return false;
  }
  switch (side) {
    case CU_SHEET_SIDE_U1:
      negate_v3_v3(inward, du);
      break;
    case CU_SHEET_SIDE_V1:
      negate_v3_v3(inward, dv);
      break;
    case CU_SHEET_SIDE_U0:
      copy_v3_v3(inward, du);
      break;
    default:
      copy_v3_v3(inward, dv);
      break;
  }
  normalize_v3(inward);
  return true;
}

/**
 * `n` exact samples of the boundary of `side` from `t0` to `t1`. The sheet edge records sit
 * on #side_point, so the ends are moved there and the move is spread linearly along the
 * samples. With clamped knots both agree and nothing moves.
 */
static bool side_samples(const Nurb *nu,
                         int side,
                         float t0,
                         float t1,
                         int n,
                         Vector<float3> &r_pts,
                         Vector<float3> *r_inward)
{
  r_pts.clear();
  if (r_inward != nullptr) {
    r_inward->clear();
  }
  if (!face_exact_ok(nu) || n < 2) {
    return false;
  }
  float3 fix[2];
  const float ends[2] = {t0, t1};
  for (int e = 0; e < 2; e++) {
    float exact[3], ctrl[3], in[3];
    if (!side_eval(nu, side, ends[e], exact, in)) {
      return false;
    }
    side_point(nu, side, ends[e], ctrl, in);
    fix[e] = float3(ctrl) - float3(exact);
  }
  for (int i = 0; i < n; i++) {
    const float f = float(i) / float(n - 1);
    float p[3], in[3];
    if (!side_eval(nu, side, t0 + (t1 - t0) * f, p, in)) {
      r_pts.clear();
      return false;
    }
    r_pts.append(float3(p) + fix[0] * (1.0f - f) + fix[1] * f);
    if (r_inward != nullptr) {
      r_inward->append(float3(in));
    }
  }
  return true;
}

void clear_sheet_shares(Curve *cu)
{
  for (CurveSharedEdge &edge_ref :
       listbase_typed<CurveSharedEdge>(cu->shared_edges).items_mutable())
  {
    CurveSharedEdge *edge = &edge_ref;
    if ((edge->flag & CU_SHARED_EDGE_SHEET) == 0) {
      continue;
    }
    BLI_remlink(&cu->shared_edges, edge);
    MEM_freeN(edge);
  }
}

CurveSheetFace *face_by_id(Curve *cu, int face_id)
{
  for (CurveSheetFace &face : cu->sheet_faces) {
    if (face.face_id == face_id) {
      return &face;
    }
  }
  return nullptr;
}

CurveSheetEdge *edge_by_id(Curve *cu, int edge_id)
{
  for (CurveSheetEdge &edge : cu->sheet_edges) {
    if (edge.edge_id == edge_id) {
      return &edge;
    }
  }
  return nullptr;
}

CurveSheetVertex *vert_by_id(Curve *cu, int vert_id)
{
  if (vert_id == 0) {
    return nullptr;
  }
  for (CurveSheetVertex &vert : cu->sheet_verts) {
    if (vert.vert_id == vert_id) {
      return &vert;
    }
  }
  return nullptr;
}

/** The position of a vertex, and the drawn one written from it. */
static void vert_set(CurveSheetVertex *vert, const float co[3])
{
  copy_v3db_v3fl(vert->p, co);
  copy_v3fl_v3db(vert->co, vert->p);
}

static CurveSheetVertex *vert_new(Curve *cu, const float co[3])
{
  CurveSheetVertex *vert = MEM_callocN<CurveSheetVertex>("CurveSheetVertex");
  vert->vert_id = sheet_id(cu);
  vert_set(vert, co);
  BLI_addtail(&cu->sheet_verts, vert);
  return vert;
}

static int vert_find_or_add(Curve *cu, const float co[3], float tol)
{
  for (CurveSheetVertex &vert : cu->sheet_verts) {
    if (len_v3v3(vert.co, co) <= tol) {
      return vert.vert_id;
    }
  }
  return vert_new(cu, co)->vert_id;
}

static void vert_move(Curve *cu, int vert_id, const float co[3])
{
  CurveSheetVertex *vert = vert_by_id(cu, vert_id);
  if (vert != nullptr) {
    vert_set(vert, co);
  }
}

static void edge_span(const CurveSheetEdge *edge, float *t0, float *t1)
{
  if (edge->t0 == 0.0f && edge->t1 == 0.0f) {
    *t0 = 0.0f;
    *t1 = 1.0f;
    return;
  }
  *t0 = edge->t0;
  *t1 = edge->t1;
}
