/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Flow editing by control rows. On a single-segment surface row k from a boundary is the k-th
 * cross-boundary derivative there, so editing the flow is editing rows, never refitting:
 *
 * - Select Boundary Row: row k from a side.
 * - Slide Row: along the control polygon across it, or along its normal.
 * - Align Row: onto a plane, to equal chords, or parallel to the row beside it.
 *
 * Rows a match or a continuity link owns (row 0 to its level, on its side) are locked: the link
 * rewrites them from the master, so the edit goes there. Everything writes back the BPoints.
 *
 * In surface edit mode a label at each surface says what its knots are: "7×7 单段", or the
 * spans and the C^k at the knots of each direction.
 */

#include <algorithm>
#include <cmath>
#include <cstring>

#include "DNA_curve_types.h"
#include "DNA_object_types.h"
#include "DNA_screen_types.h"
#include "DNA_space_types.h"
#include "DNA_view3d_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "BLI_string.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_quality.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "BLF_api.hh"
#include "ED_blf_legacy.hh"

#include "DEG_depsgraph.hh"

#include "ED_curve.hh"
#include "ED_screen.hh"
#include "ED_space_api.hh"
#include "ED_view3d.hh"

#include "GPU_state.hh"

#include "UI_interface.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"

namespace blender {

namespace nq = bke::nurbs_quality;

/* Sides as the match and link code number them: the boundary at the start or end of U or V. */
enum {
  ROW_SIDE_U0 = 0,
  ROW_SIDE_U1 = 1,
  ROW_SIDE_V0 = 2,
  ROW_SIDE_V1 = 3,
  ROW_SIDE_SELECTED = 4,
};

static const EnumPropertyItem row_side_items[] = {
    {ROW_SIDE_SELECTED, "SELECTED", 0, "Selected", "The row whose points are all selected"},
    {ROW_SIDE_U0, "U_START", 0, "U Start", "Rows counted from the edge at the start of U"},
    {ROW_SIDE_U1, "U_END", 0, "U End", "Rows counted from the edge at the end of U"},
    {ROW_SIDE_V0, "V_START", 0, "V Start", "Rows counted from the edge at the start of V"},
    {ROW_SIDE_V1, "V_END", 0, "V End", "Rows counted from the edge at the end of V"},
    {0, nullptr, 0, nullptr, nullptr},
};

static const char *row_side_name(const int side)
{
  switch (side) {
    case ROW_SIDE_U0:
      return "U start";
    case ROW_SIDE_U1:
      return "U end";
    case ROW_SIDE_V0:
      return "V start";
    default:
      return "V end";
  }
}

/** Rows across a side: a U side's rows run along V and are counted along U. */
int ED_surface_row_count(const Nurb *nu, const int side)
{
  return (side == ROW_SIDE_U0 || side == ROW_SIDE_U1) ? nu->pntsu : nu->pntsv;
}

int ED_surface_row_length(const Nurb *nu, const int side)
{
  return (side == ROW_SIDE_U0 || side == ROW_SIDE_U1) ? nu->pntsv : nu->pntsu;
}

/** The index in `nu->bp` of point \a j along row \a k from \a side. */
int ED_surface_row_point(const Nurb *nu, const int side, const int k, const int j)
{
  switch (side) {
    case ROW_SIDE_U0:
      return j * nu->pntsu + k;
    case ROW_SIDE_U1:
      return j * nu->pntsu + (nu->pntsu - 1 - k);
    case ROW_SIDE_V0:
      return k * nu->pntsu + j;
    default:
      return (nu->pntsv - 1 - k) * nu->pntsu + j;
  }
}

static int surface_index_of(Object *ob, const Nurb *nu)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  if (ListBaseT<Nurb> *edit = BKE_curve_editNurbs_get(cu)) {
    const int index = BLI_findindex(edit, nu);
    if (index >= 0) {
      return index;
    }
  }
  return BLI_findindex(&cu->nurb, nu);
}

int ED_surface_rows_owned(Main *bmain, Object *ob, const Nurb *nu, const int side, char *r_owner, const size_t owner_len)
{
  int owned = -1;
  if (r_owner != nullptr && owner_len > 0) {
    r_owner[0] = '\0';
  }
  /* A link on the surface it follows: its rows 0 to its level are rewritten from the master. */
  if (ED_curve_link_surface(ob) == nu) {
    EdSurfLinkEdge links[16];
    const int n = ED_curve_link_edges(ob, links, 16);
    for (int i = 0; i < n; i++) {
      if (links[i].dependent && links[i].side == side && links[i].cont > owned) {
        owned = links[i].cont;
        if (r_owner != nullptr) {
          BLI_strncpy(r_owner, "a continuity link", owner_len);
        }
      }
    }
  }
  /* A match made this surface meet its target along this side. */
  const int index = surface_index_of(ob, nu);
  if (bmain != nullptr) {
    for (Curve &cu : bmain->curves) {
      for (const CurveHistStep &step : cu.hist_steps) {
        if (step.type == CU_HIST_MATCH && step.out_surf == ob && step.out_nu_index == index &&
            step.param_operation == side && step.param_profile > owned)
        {
          owned = step.param_profile;
          if (r_owner != nullptr) {
            BLI_strncpy(r_owner, "a match", owner_len);
          }
        }
      }
    }
  }
  return owned;
}

/** The row whose points are all selected: its side (start sides) and index. */
static bool selected_row(const Nurb *nu, int &r_side, int &r_k)
{
  for (const int side : {ROW_SIDE_U0, ROW_SIDE_V0}) {
    const int rows = ED_surface_row_count(nu, side);
    const int len = ED_surface_row_length(nu, side);
    for (int k = 0; k < rows; k++) {
      bool all = true;
      for (int j = 0; j < len && all; j++) {
        all = (nu->bp[ED_surface_row_point(nu, side, k, j)].f1 & SELECT) != 0;
      }
      if (all) {
        /* A whole row in both directions means more than a row is selected. */
        r_side = side;
        r_k = k;
        return true;
      }
    }
  }
  return false;
}

/** The active surface of the edit object and the row the operator names. */
static bool row_target(bContext *C,
                       wmOperator *op,
                       Object **r_ob,
                       Nurb **r_nu,
                       int &r_side,
                       int &r_k)
{
  const char *err = "Edit a NURBS surface";
  if (!ed_surface_active(C, r_ob, r_nu, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return false;
  }
  r_side = RNA_enum_get(op->ptr, "side");
  r_k = RNA_int_get(op->ptr, "row");
  if (r_side == ROW_SIDE_SELECTED) {
    if (!selected_row(*r_nu, r_side, r_k)) {
      BKE_report(op->reports, RPT_ERROR, "Select one whole row of control points, or name a side");
      return false;
    }
    /* Count from the nearer end, so the lock and the neighbor rows read naturally. */
    const int rows = ED_surface_row_count(*r_nu, r_side);
    if (r_k > rows - 1 - r_k) {
      r_side = (r_side == ROW_SIDE_U0) ? ROW_SIDE_U1 : ROW_SIDE_V1;
      r_k = rows - 1 - r_k;
    }
  }
  if (r_k < 0 || r_k >= ED_surface_row_count(*r_nu, r_side)) {
    BKE_reportf(op->reports, RPT_ERROR, "The surface has %d rows from the %s edge",
                ED_surface_row_count(*r_nu, r_side), row_side_name(r_side));
    return false;
  }
  return true;
}

/** Refuse a row a link or a match owns. */
static bool row_unlocked(bContext *C, wmOperator *op, Object *ob, const Nurb *nu, const int side, const int k)
{
  char owner[64];
  const int owned = ED_surface_rows_owned(CTX_data_main(C), ob, nu, side, owner, sizeof(owner));
  /* Rows owned from the other end of the same direction count too. */
  const int other = (side == ROW_SIDE_U0) ? ROW_SIDE_U1 :
                    (side == ROW_SIDE_U1) ? ROW_SIDE_U0 :
                    (side == ROW_SIDE_V0) ? ROW_SIDE_V1 :
                                            ROW_SIDE_V0;
  char owner_other[64];
  const int owned_other = ED_surface_rows_owned(CTX_data_main(C), ob, nu, other, owner_other, sizeof(owner_other));
  const int rows = ED_surface_row_count(nu, side);
  if (k <= owned) {
    BKE_reportf(op->reports,
                RPT_ERROR,
                "Row %d from the %s edge belongs to %s (rows 0 to %d): edit the surface it follows",
                k,
                row_side_name(side),
                owner,
                owned);
    return false;
  }
  if (rows - 1 - k <= owned_other) {
    BKE_reportf(op->reports,
                RPT_ERROR,
                "Row %d from the %s edge belongs to %s at the %s edge: edit the surface it follows",
                rows - 1 - k,
                row_side_name(other),
                owner_other,
                row_side_name(other));
    return false;
  }
  return true;
}

static float3 row_co(const Nurb *nu, const int side, const int k, const int j)
{
  return float3(nu->bp[ED_surface_row_point(nu, side, k, j)].vec);
}

static void row_set(Nurb *nu, const int side, const int k, const int j, const float3 &co)
{
  copy_v3_v3(nu->bp[ED_surface_row_point(nu, side, k, j)].vec, co);
}

static void rows_tag(bContext *C, Object *ob, Nurb *nu)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  BKE_nurb_handles_calc(nu);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
}

static void def_row_props(wmOperatorType *ot, const int default_side)
{
  RNA_def_enum(ot->srna, "side", row_side_items, default_side, "Side", "The edge rows are counted from");
  RNA_def_int(ot->srna, "row", 1, 0, 1000, "Row", "Row from that edge: 0 is the edge itself", 0, 10);
}

/* -------------------------------------------------------------------- */
/** \name Select Boundary Row
 * \{ */

static wmOperatorStatus select_boundary_row_exec(bContext *C, wmOperator *op)
{
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  int side = 0, k = 0;
  if (!row_target(C, op, &ob, &nu, side, k)) {
    return OPERATOR_CANCELLED;
  }
  if (!RNA_boolean_get(op->ptr, "extend")) {
    BKE_nurbList_flag_set(object_editcurve_get(ob), BEZT_FLAG_SELECT, false);
  }
  const int len = ED_surface_row_length(nu, side);
  for (int j = 0; j < len; j++) {
    BPoint *bp = &nu->bp[ED_surface_row_point(nu, side, k, j)];
    if (bp->hide == 0) {
      bp->f1 |= SELECT;
    }
  }
  char owner[64];
  const int owned = ED_surface_rows_owned(CTX_data_main(C), ob, nu, side, owner, sizeof(owner));
  nq::KnotReport rep;
  const bool single = nq::knot_report(nu, rep) && rep.single_segment();
  if (k <= owned) {
    BKE_reportf(op->reports, RPT_INFO, "Row %d from the %s edge, locked: %s owns rows 0 to %d", k,
                row_side_name(side), owner, owned);
  }
  else {
    BKE_reportf(op->reports, RPT_INFO, "Row %d from the %s edge, %s", k, row_side_name(side),
                single && k <= 3 ? "the cross derivative of that order" : "free");
  }
  DEG_id_tag_update(static_cast<ID *>(ob->data), ID_RECALC_SELECT);
  WM_event_add_notifier(C, NC_GEOM | ND_SELECT, ob->data);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_select_boundary_row(wmOperatorType *ot)
{
  ot->name = "Select Boundary Row";
  ot->idname = "SURFACE_OT_select_boundary_row";
  ot->description =
      "Select row k of control points from an edge of the active surface. On a single segment, "
      "row k is the k-th cross derivative along that edge";
  ot->exec = select_boundary_row_exec;
  ot->poll = ED_operator_editsurf;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  def_row_props(ot, ROW_SIDE_U0);
  RNA_def_boolean(ot->srna, "extend", false, "Extend", "Keep the selection and add the row");
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Slide Row
 * \{ */

enum { SLIDE_POLYGON = 0, SLIDE_NORMAL = 1 };

/** The unit normal of the control net at point \a j of row \a k: across times along. */
static float3 row_net_normal(const Nurb *nu, const int side, const int k, const int j)
{
  const int rows = ED_surface_row_count(nu, side);
  const int len = ED_surface_row_length(nu, side);
  const float3 across = row_co(nu, side, std::min(k + 1, rows - 1), j) - row_co(nu, side, std::max(k - 1, 0), j);
  const float3 along = row_co(nu, side, k, std::min(j + 1, len - 1)) - row_co(nu, side, k, std::max(j - 1, 0));
  float3 n = math::cross(across, along);
  /* The same orientation for every side: the net's own u x v. */
  if (side == ROW_SIDE_U1 || side == ROW_SIDE_V0) {
    n = -n;
  }
  const float l = math::length(n);
  return l > 0.0f ? n / l : float3(0.0f);
}

static wmOperatorStatus row_slide_exec(bContext *C, wmOperator *op)
{
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  int side = 0, k = 0;
  if (!row_target(C, op, &ob, &nu, side, k) || !row_unlocked(C, op, ob, nu, side, k)) {
    return OPERATOR_CANCELLED;
  }
  const int rows = ED_surface_row_count(nu, side);
  const int len = ED_surface_row_length(nu, side);
  const int mode = RNA_enum_get(op->ptr, "mode");
  const float amount = RNA_float_get(op->ptr, "amount");
  if (mode == SLIDE_POLYGON && (k == 0 || k == rows - 1)) {
    BKE_report(op->reports, RPT_ERROR, "An edge row has no polygon beyond it to slide along");
    return OPERATOR_CANCELLED;
  }
  Vector<float3> moved(len);
  /* The average normal of the row, so a row slides as one. */
  float3 avg(0.0f);
  for (int j = 0; j < len; j++) {
    avg += row_net_normal(nu, side, k, j);
  }
  if (mode == SLIDE_NORMAL && !(math::length(avg) > 0.0f)) {
    BKE_report(op->reports, RPT_ERROR, "The control net has no normal along this row");
    return OPERATOR_CANCELLED;
  }
  avg = math::normalize(avg);
  for (int j = 0; j < len; j++) {
    const float3 p = row_co(nu, side, k, j);
    if (mode == SLIDE_POLYGON) {
      /* A fraction of the polygon leg toward the next row (positive) or the previous one. */
      const float3 next = row_co(nu, side, k + 1, j);
      const float3 prev = row_co(nu, side, k - 1, j);
      moved[j] = (amount >= 0.0f) ? p + (next - p) * amount : p + (p - prev) * amount;
    }
    else {
      moved[j] = p + avg * amount;
    }
  }
  for (int j = 0; j < len; j++) {
    row_set(nu, side, k, j, moved[j]);
  }
  rows_tag(C, ob, nu);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_row_slide(wmOperatorType *ot)
{
  static const EnumPropertyItem modes[] = {
      {SLIDE_POLYGON, "POLYGON", 0, "Control Polygon",
       "Along the polygon across the row: a fraction of the leg to the next row, or the previous one "
       "when negative"},
      {SLIDE_NORMAL, "NORMAL", 0, "Normal", "Along the average normal of the control net at the row, a distance"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Slide Row";
  ot->idname = "SURFACE_OT_row_slide";
  ot->description =
      "Slide a row of control points along its control polygon or its normal. Rows a link or a "
      "match owns are locked";
  ot->exec = row_slide_exec;
  ot->poll = ED_operator_editsurf;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  def_row_props(ot, ROW_SIDE_SELECTED);
  RNA_def_enum(ot->srna, "mode", modes, SLIDE_POLYGON, "Mode", "");
  RNA_def_float(ot->srna, "amount", 0.0f, -1.0e4f, 1.0e4f, "Amount",
                "Fraction of the polygon leg, or distance along the normal", -1.0f, 1.0f);
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Align Row
 * \{ */

enum { ALIGN_PLANE = 0, ALIGN_CHORD = 1, ALIGN_PARALLEL = 2 };

/**
 * Project the interior of a row onto the plane through its end chord that fits it best; the ends
 * stay, since they are on the other two edges.
 */
static bool align_plane(Span<float3> pts, MutableSpan<float3> r_out)
{
  const int n = int(pts.size());
  const float3 a = pts[0], b = pts[n - 1];
  float3 c = b - a;
  if (!(math::length(c) > 0.0f)) {
    return false;
  }
  c = math::normalize(c);
  /* The interior offsets from the chord, in the plane square to it. */
  float3 x = math::cross(c, std::fabs(c.x) < 0.9f ? float3(1, 0, 0) : float3(0, 1, 0));
  x = math::normalize(x);
  const float3 y = math::cross(c, x);
  double sxx = 0.0, sxy = 0.0, syy = 0.0;
  for (int j = 1; j < n - 1; j++) {
    const float3 d = pts[j] - a;
    const double px = math::dot(d, x), py = math::dot(d, y);
    sxx += px * px;
    sxy += px * py;
    syy += py * py;
  }
  /* The direction of least spread among the offsets is the plane's normal. */
  const double tr = sxx + syy, det = sxx * syy - sxy * sxy;
  const double lmin = 0.5 * tr - std::sqrt(std::max(0.25 * tr * tr - det, 0.0));
  double nx = sxy, ny = lmin - sxx;
  if (std::abs(nx) + std::abs(ny) < 1e-30) {
    nx = (sxx <= syy) ? 1.0 : 0.0;
    ny = (sxx <= syy) ? 0.0 : 1.0;
  }
  const float3 normal = math::normalize(x * float(nx) + y * float(ny));
  for (int j = 0; j < n; j++) {
    r_out[j] = (j == 0 || j == n - 1) ? pts[j] : pts[j] - normal * math::dot(pts[j] - a, normal);
  }
  return true;
}

/** Interior points moved along the row's polyline so its chords are equal; the ends stay. */
static bool align_chord(Span<float3> pts, MutableSpan<float3> r_out)
{
  const int n = int(pts.size());
  Vector<float> along(n, 0.0f);
  for (int j = 1; j < n; j++) {
    along[j] = along[j - 1] + math::distance(pts[j - 1], pts[j]);
  }
  const float total = along.last();
  if (!(total > 0.0f)) {
    return false;
  }
  auto at = [&](const float s) {
    const int i = std::clamp(int(std::upper_bound(along.begin(), along.end(), s) - along.begin()) - 1, 0, n - 2);
    const float seg = along[i + 1] - along[i];
    const float t = seg > 0.0f ? (s - along[i]) / seg : 0.0f;
    return math::interpolate(pts[i], pts[i + 1], std::clamp(t, 0.0f, 1.0f));
  };
  Vector<float> s(n);
  for (int j = 0; j < n; j++) {
    s[j] = total * float(j) / float(n - 1);
  }
  /* Even arc length gives nearly even chords on a bent polyline; even them out further. */
  for (int iter = 0; iter < 50; iter++) {
    for (int j = 0; j < n; j++) {
      r_out[j] = at(s[j]);
    }
    float mean = 0.0f;
    Vector<float> chord(n - 1);
    for (int j = 0; j + 1 < n; j++) {
      chord[j] = math::distance(r_out[j], r_out[j + 1]);
      mean += chord[j];
    }
    mean /= float(n - 1);
    float worst = 0.0f;
    for (int j = 1; j + 1 < n; j++) {
      /* Move point j toward the longer of its two chords. */
      s[j] += 0.5f * (chord[j] - chord[j - 1]);
      worst = std::max(worst, std::fabs(chord[j] - mean));
    }
    for (int j = 1; j + 1 < n; j++) {
      s[j] = std::clamp(s[j], s[j - 1], total);
    }
    if (worst < 1.0e-6f * total) {
      break;
    }
  }
  for (int j = 0; j < n; j++) {
    r_out[j] = at(s[j]);
  }
  r_out[0] = pts[0];
  r_out[n - 1] = pts[n - 1];
  return true;
}

/**
 * The row made a similar copy of \a ref: the rotation and uniform scale that takes the end chord of
 * \a ref onto its own, so the ends stay and every leg is parallel to the matching leg of \a ref.
 */
static bool align_parallel(Span<float3> pts, Span<float3> ref, MutableSpan<float3> r_out)
{
  const int n = int(pts.size());
  const float3 cr = ref[n - 1] - ref[0];
  const float3 cp = pts[n - 1] - pts[0];
  const float lr = math::length(cr), lp = math::length(cp);
  if (!(lr > 0.0f) || !(lp > 0.0f)) {
    return false;
  }
  const float3 ur = cr / lr, up = cp / lp;
  /* The shortest rotation from ur to up (Rodrigues). */
  const float3 axis = math::cross(ur, up);
  const float s = math::length(axis), c = math::dot(ur, up);
  float3x3 rot = float3x3::identity();
  if (s > 1.0e-7f) {
    const float3 kx = axis / s;
    const float3x3 K = float3x3(float3(0.0f, kx.z, -kx.y), float3(-kx.z, 0.0f, kx.x), float3(kx.y, -kx.x, 0.0f));
    rot = float3x3::identity() + K * s + (K * K) * (1.0f - c);
  }
  else if (c < 0.0f) {
    return false;
  }
  const float scale = lp / lr;
  for (int j = 0; j < n; j++) {
    r_out[j] = pts[0] + (rot * (ref[j] - ref[0])) * scale;
  }
  r_out[n - 1] = pts[n - 1];
  return true;
}

static wmOperatorStatus row_align_exec(bContext *C, wmOperator *op)
{
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  int side = 0, k = 0;
  if (!row_target(C, op, &ob, &nu, side, k) || !row_unlocked(C, op, ob, nu, side, k)) {
    return OPERATOR_CANCELLED;
  }
  const int len = ED_surface_row_length(nu, side);
  const int rows = ED_surface_row_count(nu, side);
  if (len < 3) {
    BKE_report(op->reports, RPT_ERROR, "The row has no interior point");
    return OPERATOR_CANCELLED;
  }
  Vector<float3> pts(len), out(len);
  for (int j = 0; j < len; j++) {
    pts[j] = row_co(nu, side, k, j);
  }
  const int mode = RNA_enum_get(op->ptr, "mode");
  bool ok = false;
  switch (mode) {
    case ALIGN_PLANE:
      ok = align_plane(pts, out);
      break;
    case ALIGN_CHORD:
      ok = align_chord(pts, out);
      break;
    default: {
      /* The neighbor toward the edge, or away from it for the edge row. */
      const int r = (k > 0) ? k - 1 : std::min(k + 1, rows - 1);
      Vector<float3> ref(len);
      for (int j = 0; j < len; j++) {
        ref[j] = row_co(nu, side, r, j);
      }
      ok = r != k && align_parallel(pts, ref, out);
      break;
    }
  }
  if (!ok) {
    BKE_report(op->reports, RPT_ERROR, "The row's end chord is degenerate");
    return OPERATOR_CANCELLED;
  }
  float moved = 0.0f;
  for (int j = 0; j < len; j++) {
    moved = std::max(moved, math::distance(pts[j], out[j]));
    row_set(nu, side, k, j, out[j]);
  }
  BKE_reportf(op->reports, RPT_INFO, "Row %d from the %s edge aligned, points moved up to %.4g", k,
              row_side_name(side), moved);
  rows_tag(C, ob, nu);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_row_align(wmOperatorType *ot)
{
  static const EnumPropertyItem modes[] = {
      {ALIGN_PLANE, "PLANE", 0, "Plane", "Onto the plane through the row's ends that fits it best"},
      {ALIGN_CHORD, "CHORD", 0, "Equal Chords", "Along the row's polygon to equal chord lengths"},
      {ALIGN_PARALLEL, "PARALLEL", 0, "Parallel",
       "Each leg parallel to the row beside it (toward the edge), scaled to keep the ends"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Align Row";
  ot->idname = "SURFACE_OT_row_align";
  ot->description =
      "Align a row of control points: onto a plane, to equal chords, or parallel to the row beside "
      "it, so the points follow the flow. The ends stay. Rows a link or a match owns are locked";
  ot->exec = row_align_exec;
  ot->poll = ED_operator_editsurf;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  def_row_props(ot, ROW_SIDE_SELECTED);
  RNA_def_enum(ot->srna, "mode", modes, ALIGN_PARALLEL, "Mode", "");
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Knot label
 * \{ */

void ED_surface_knot_label(const Nurb *nu, char *dst, const size_t dst_maxncpy)
{
  nq::KnotReport rep;
  if (!nq::knot_report(nu, rep)) {
    BLI_strncpy(dst, "", dst_maxncpy);
    return;
  }
  if (rep.single_segment()) {
    BLI_snprintf(dst, dst_maxncpy, "%d×%d 单段%s", nu->pntsu, nu->pntsv, rep.rational ? "（有理）" : "");
    return;
  }
  char u[48], v[48];
  auto dir = [](const nq::KnotDirection &d, const char axis, char *out, const size_t len) {
    if (d.spans <= 1) {
      BLI_snprintf(out, len, "%c 单段", axis);
    }
    else {
      BLI_snprintf(out, len, "%c %d 段 C%d", axis, d.spans, d.min_c);
    }
  };
  dir(rep.u, 'U', u, sizeof(u));
  dir(rep.v, 'V', v, sizeof(v));
  BLI_snprintf(dst, dst_maxncpy, "%d×%d · %s · %s", nu->pntsu, nu->pntsv, u, v);
}

static void knot_label_draw(const bContext *C, ARegion *region, void * /*arg*/)
{
  Object *ob = CTX_data_edit_object(C);
  if (ob == nullptr || ob->type != OB_SURF || region == nullptr || region->regiondata == nullptr) {
    return;
  }
  ListBaseT<Nurb> *nurbs = object_editcurve_get(ob);
  if (nurbs == nullptr) {
    return;
  }
  const int font = BLF_default();
  BLF_size(font, 11.0f * UI_SCALE_FAC);
  GPU_blend(GPU_BLEND_ALPHA);
  BLF_enable(font, BLF_SHADOW);
  const float shadow[4] = {0.0f, 0.0f, 0.0f, 1.0f};
  BLF_shadow(font, FontShadowType::Outline, shadow);
  for (const Nurb &nu : *nurbs) {
    if (nu.pntsv < 2 || nu.bp == nullptr) {
      continue;
    }
    char text[96];
    ED_surface_knot_label(&nu, text, sizeof(text));
    if (text[0] == '\0') {
      continue;
    }
    float3 center(0.0f);
    const int n = nu.pntsu * nu.pntsv;
    for (int i = 0; i < n; i++) {
      center += float3(nu.bp[i].vec);
    }
    center = math::transform_point(ob->object_to_world(), center / float(n));
    float2 px;
    if (ED_view3d_project_float_global(region, center, px, V3D_PROJ_TEST_CLIP_NEAR) != V3D_PROJ_RET_OK) {
      continue;
    }
    const float w = BLF_width(font, text, strlen(text));
    BLF_color4f(font, 1.0f, 1.0f, 1.0f, 0.9f);
    BLF_position(font, px.x - 0.5f * w, px.y, 0.0f);
    BLF_draw(font, text, strlen(text));
  }
  BLF_disable(font, BLF_SHADOW);
  GPU_blend(GPU_BLEND_NONE);
}

void ED_surface_rows_draw_register()
{
  SpaceType *st = BKE_spacetype_from_id(SPACE_VIEW3D);
  ARegionType *art = st ? BKE_regiontype_from_id(st, RGN_TYPE_WINDOW) : nullptr;
  if (art != nullptr) {
    ED_region_draw_cb_activate(art, knot_label_draw, nullptr, REGION_DRAW_POST_PIXEL);
  }
}

/** \} */

}  // namespace blender
