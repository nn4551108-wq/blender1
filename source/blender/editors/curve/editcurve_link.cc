/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * Persistent edge links between NURBS surfaces. Dragging control points
 * re-solves the dependent edge rows so G1/G2/G3 to the master edge holds.
 * Links live in a Curve ID property named "surf_link".
 */

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>

#include "DNA_curve_types.h"
#include "DNA_object_types.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"
#include "BLI_utildefines.hh"
#include "BLI_vector.hh"

#include "BKE_context.hh"
#include "BKE_curve.hh"
#include "BKE_idprop.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_object.hh"
#include "BKE_report.hh"

#include "DEG_depsgraph.hh"

#include "ED_curve.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "curve_intern.hh"
#include "editcurve_match.hh"

#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

namespace blender {

static void link_spread_rows(Nurb *nu,
                             bool cross_u,
                             bool at_end,
                             int cont,
                             int along,
                             const float *old_boundary,
                             float falloff,
                             int symmetry);

static const char *LINK_KEY = "surf_link";

static ListBase *nurbs_of(Object *ob)
{
  Curve *cu = id_cast<Curve *>(ob->data);
  if ((ob->mode & OB_MODE_EDIT) != 0) {
    ListBase *edit = BKE_curve_editNurbs_get(cu);
    if (edit != nullptr) {
      return edit;
    }
  }
  return &cu->nurb;
}

static Nurb *first_surface(Object *ob)
{
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return nullptr;
  }
  ListBase *nurbs = nurbs_of(ob);
  for (Nurb &nu_ref : listbase_typed<Nurb>(*nurbs)) {
    Nurb *nu = &nu_ref;
    if (nu->type == CU_NURBS && nu->pntsv > 1 && nu->bp != nullptr) {
      return nu;
    }
  }
  return nullptr;
}

static char *link_text(Curve *cu)
{
  IDProperty *props = IDP_EnsureProperties(&cu->id);
  IDProperty *prop = IDP_GetPropertyFromGroup(props, LINK_KEY);
  if (prop == nullptr || prop->type != IDP_STRING) {
    return nullptr;
  }
  return IDP_string_get(prop);
}

static void link_set(Curve *cu, const char *text)
{
  IDProperty *props = IDP_EnsureProperties(&cu->id);
  IDProperty *prop = IDP_GetPropertyFromGroup(props, LINK_KEY);
  if (prop != nullptr && prop->type == IDP_STRING) {
    IDP_AssignString(prop, text);
    return;
  }
  if (prop != nullptr) {
    IDP_FreeFromGroup(props, prop);
  }
  IDProperty *neu = IDP_NewString(text, LINK_KEY);
  IDP_AddToGroup(props, neu);
}

static void link_append(Curve *cu, const char *record)
{
  const char *old = link_text(cu);
  if (old != nullptr && strstr(old, record) != nullptr) {
    return;
  }
  char buf[1024];
  if (old == nullptr || old[0] == '\0') {
    SNPRINTF(buf, "%s", record);
  }
  else {
    SNPRINTF(buf, "%s;%s", old, record);
  }
  link_set(cu, buf);
}

static Object *find_object(Main *bmain, const char *name)
{
  ID *id = BKE_libblock_find_name(bmain, ID_OB, name, nullptr);
  if (id == nullptr || GS(id->name) != ID_OB) {
    return nullptr;
  }
  return id_cast<Object *>(id);
}

static float cross_denom(const Nurb *nu, const bool cross_u, const bool at_end)
{
  const int degree = (cross_u ? nu->orderu : nu->orderv) - 1;
  const float *U = cross_u ? nu->knotsu : nu->knotsv;
  const int kn = cross_u ? KNOTSU(nu) : KNOTSV(nu);
  if (U == nullptr || degree < 1 || kn <= degree + 1) {
    return 0.0f;
  }
  if (!at_end) {
    return U[degree + 1] - U[1];
  }
  const float last = U[kn - 1];
  const float a = last - U[kn - 1 - (degree + 1)];
  const float b = last - U[kn - 2];
  return a - b;
}

void ED_curve_continuity_propagate(Main *bmain, Object *edited)
{
  if (bmain == nullptr || edited == nullptr || edited->data == nullptr) {
    return;
  }
  if (!ELEM(edited->type, OB_SURF, OB_CURVES_LEGACY)) {
    return;
  }
  Curve *cu = id_cast<Curve *>(edited->data);
  const char *text = link_text(cu);
  if (text == nullptr || text[0] == '\0') {
    return;
  }
  char buf[1024];
  SNPRINTF(buf, "%s", text);
  for (char *rec = buf; rec != nullptr && rec[0] != '\0';) {
    char *semi = strchr(rec, ';');
    char *next = (semi != nullptr) ? (semi + 1) : nullptr;
    if (semi != nullptr) {
      *semi = '\0';
    }
    char role = 0;
    char other_name[64];
    int my_side = 0, other_side = 0, cont = 1, sym = 0;
    float scale = 1.0f, falloff = 0.0f;
    const int nfield = sscanf(rec,
                              "%c,%63[^,],%d,%d,%d,%f,%f,%d",
                              &role,
                              other_name,
                              &my_side,
                              &other_side,
                              &cont,
                              &scale,
                              &falloff,
                              &sym);
    if (nfield != 6 && nfield != 8) {
      rec = next;
      continue;
    }
    Object *other = find_object(bmain, other_name);
    Nurb *edited_nu = first_surface(edited);
    Nurb *other_nu = first_surface(other);
    if (edited_nu == nullptr || other_nu == nullptr) {
      rec = next;
      continue;
    }
    Object *dep = nullptr;
    Nurb *dep_nu = nullptr;
    Object *master = nullptr;
    Nurb *master_nu = nullptr;
    int dep_side = 0;
    int master_side = 0;
    if (role == 'D') {
      dep = edited;
      dep_nu = edited_nu;
      master = other;
      master_nu = other_nu;
      dep_side = my_side;
      master_side = other_side;
    }
    else if (role == 'M') {
      dep = other;
      dep_nu = other_nu;
      master = edited;
      master_nu = edited_nu;
      master_side = my_side;
      dep_side = other_side;
    }
    else {
      rec = next;
      continue;
    }
    /* solve_dependent currently only builds the row arrays. Write them here. */
    const bool cross_u = dep_side <= 1;
    const bool at_end = dep_side == 1 || dep_side == 3;
    const int along = cross_u ? dep_nu->pntsv : dep_nu->pntsu;
    const int degree = (cross_u ? dep_nu->orderu : dep_nu->orderv) - 1;
    const float *along_k = cross_u ? dep_nu->knotsv : dep_nu->knotsu;
    const int along_order = cross_u ? dep_nu->orderv : dep_nu->orderu;
    const float denom = cross_denom(dep_nu, cross_u, at_end);
    if (!(denom > 1.0e-8f) || along_k == nullptr) {
      rec = next;
      continue;
    }
    const int along_degree = max_ii(along_order - 1, 1);
    const int kn = cross_u ? KNOTSV(dep_nu) : KNOTSU(dep_nu);
    const float a0 = along_k[along_degree];
    const float a1 = along_k[kn - along_degree - 1];
    const float span = a1 - a0;
    const int cross_pts = cross_u ? dep_nu->pntsu : dep_nu->pntsv;
    const int c0 = at_end ? (cross_pts - 1) : 0;
    const int c1 = at_end ? (cross_pts - 2) : 1;
    float spacing_acc = 0.0f;
    int spacing_n = 0;
    for (int j = 0; j < along; j++) {
      if (c1 < 0 || c1 >= cross_pts) {
        break;
      }
      const int i0 = cross_u ? (j * dep_nu->pntsu + c0) : (c0 * dep_nu->pntsu + j);
      const int i1 = cross_u ? (j * dep_nu->pntsu + c1) : (c1 * dep_nu->pntsu + j);
      const float sp = len_v3v3(dep_nu->bp[i0].vec, dep_nu->bp[i1].vec);
      if (sp > 1.0e-8f) {
        spacing_acc += sp;
        spacing_n++;
      }
    }
    const float spacing = (spacing_n > 0) ? (spacing_acc / float(spacing_n)) : 0.1f;
    float inv[4][4], mat[4][4];
    BKE_object_to_mat4(dep, mat);
    if (!invert_m4_m4(inv, mat)) {
      unit_m4(inv);
    }
    Vector<float> pos(int64_t(along) * 3), d1s(int64_t(along) * 3), d2s(int64_t(along) * 3);
    Vector<float> d3s(int64_t(along) * 3, 0.0f);
    Vector<float> rows(int64_t(cont + 1) * along * 3);
    bool ok = true;
    /* G3 takes the master's exact cross derivatives on its edge, with one tangent scale for the
     * whole edge: between two single segments the rows then hold them exactly, elsewhere they are
     * a fit at the Greville points that the seam check measures. */
    const bool g3 = cont >= 3;
    double lambda_sum = 0.0;
    for (int j = 0; j < along && ok && g3; j++) {
      float grev = 0.0f;
      for (int k = 1; k <= along_degree; k++) {
        grev += along_k[j + k];
      }
      grev /= float(max_ii(along_degree, 1));
      const float t = (fabsf(span) < 1.0e-8f) ? 0.0f : clamp_f((grev - a0) / span, 0.0f, 1.0f);
      float p[3], d1[3], d2[3], d3[3];
      if (!ED_surface_edge_jet_exact(master, master_nu, master_side, t, p, d1, d2, d3)) {
        ok = false;
        break;
      }
      mul_m4_v3(inv, p);
      mul_mat3_m4_v3(inv, d1);
      mul_mat3_m4_v3(inv, d2);
      mul_mat3_m4_v3(inv, d3);
      const float td = len_v3(d1);
      ok = td > 1.0e-8f;
      lambda_sum += ok ? double(spacing * float(degree) / denom * scale / td) : 0.0;
      copy_v3_v3(&pos[int64_t(j) * 3], p);
      copy_v3_v3(&d1s[int64_t(j) * 3], d1);
      copy_v3_v3(&d2s[int64_t(j) * 3], d2);
      copy_v3_v3(&d3s[int64_t(j) * 3], d3);
    }
    if (g3 && ok) {
      const float lambda = float(lambda_sum / double(max_ii(along, 1)));
      for (int j = 0; j < along; j++) {
        mul_v3_fl(&d1s[int64_t(j) * 3], lambda);
        mul_v3_fl(&d2s[int64_t(j) * 3], lambda * lambda);
        mul_v3_fl(&d3s[int64_t(j) * 3], lambda * lambda * lambda);
      }
    }
    for (int j = 0; j < along && ok && !g3; j++) {
      float grev = 0.0f;
      for (int k = 1; k <= along_degree; k++) {
        grev += along_k[j + k];
      }
      grev /= float(max_ii(along_degree, 1));
      const float t = (fabsf(span) < 1.0e-8f) ? 0.0f : clamp_f((grev - a0) / span, 0.0f, 1.0f);
      float p[3], d1[3], d2[3];
      if (!ED_patch_sample_side(master, master_nu, master_side, t, p, d1, d2)) {
        ok = false;
        break;
      }
      mul_m4_v3(inv, p);
      mul_mat3_m4_v3(inv, d1);
      mul_mat3_m4_v3(inv, d2);
      const float td = len_v3(d1);
      const float lambda = (td > 1.0e-8f) ? (spacing * float(degree) / denom * scale / td) : 0.0f;
      mul_v3_fl(d1, lambda);
      mul_v3_fl(d2, lambda * lambda);
      copy_v3_v3(&pos[int64_t(j) * 3], p);
      copy_v3_v3(&d1s[int64_t(j) * 3], d1);
      copy_v3_v3(&d2s[int64_t(j) * 3], d2);
    }
    const char *err = nullptr;
    if (!ok || !ED_patch_fit_cross_rows(dep_nu, cross_u, at_end, cont, pos.data(), d1s.data(),
                                        d2s.data(), along, rows.data(), &err, g3 ? d3s.data() : nullptr))
    {
      rec = next;
      continue;
    }
    Vector<float> old_boundary(int64_t(along) * 3);
    {
      const int cross0 = at_end ? (cross_pts - 1) : 0;
      for (int j = 0; j < along; j++) {
        const int idx = cross_u ? (j * dep_nu->pntsu + cross0) : (cross0 * dep_nu->pntsu + j);
        copy_v3_v3(&old_boundary[int64_t(j) * 3], dep_nu->bp[idx].vec);
      }
    }
    for (int k = 0; k <= cont; k++) {
      const int cross = at_end ? (cross_pts - 1 - k) : k;
      for (int j = 0; j < along; j++) {
        const int idx = cross_u ? (j * dep_nu->pntsu + cross) : (cross * dep_nu->pntsu + j);
        copy_v3_v3(dep_nu->bp[idx].vec, &rows[(int64_t(k) * along + j) * 3]);
        dep_nu->bp[idx].vec[3] = 1.0f;
      }
    }
    link_spread_rows(dep_nu, cross_u, at_end, cont, along, old_boundary.data(), falloff, sym);
    DEG_id_tag_update(&dep->id, ID_RECALC_GEOMETRY);
    Curve *dep_cu = id_cast<Curve *>(dep->data);
    DEG_id_tag_update(&dep_cu->id, ID_RECALC_GEOMETRY);
    rec = next;
  }
}

static void link_spread_rows(Nurb *nu,
                             const bool cross_u,
                             const bool at_end,
                             const int cont,
                             const int along,
                             const float *old_boundary,
                             const float falloff,
                             const int symmetry)
{
  if (nu == nullptr || nu->bp == nullptr || along < 1 || old_boundary == nullptr) {
    return;
  }
  const int cross_pts = cross_u ? nu->pntsu : nu->pntsv;
  const int pntsu = nu->pntsu;
  auto idx_of = [&](const int cross, const int j) {
    return cross_u ? (j * pntsu + cross) : (cross * pntsu + j);
  };
  auto cross_of = [&](const int k, const bool end) {
    return end ? (cross_pts - 1 - k) : k;
  };
  int last = cont;
  if (falloff > 1.0e-4f) {
    for (int k = cont + 1; k < cross_pts; k++) {
      const float w = falloff * expf(-float(k - cont));
      if (w < 0.02f || k >= cross_pts / 2) {
        break;
      }
      const int cross = cross_of(k, at_end);
      const int boundary = cross_of(0, at_end);
      for (int j = 0; j < along; j++) {
        float disp[3];
        sub_v3_v3v3(disp, nu->bp[idx_of(boundary, j)].vec, &old_boundary[int64_t(j) * 3]);
        madd_v3_v3fl(nu->bp[idx_of(cross, j)].vec, disp, w);
        nu->bp[idx_of(cross, j)].vec[3] = 1.0f;
      }
      last = k;
    }
  }
  if (symmetry == 0 || cross_pts < 3) {
    return;
  }
  const bool opp_end = !at_end;
  for (int k = 1; k <= last && k < cross_pts; k++) {
    const int dep_cross = cross_of(k, at_end);
    const int opp_cross = cross_of(k, opp_end);
    if (dep_cross == opp_cross) {
      continue;
    }
    const int dep0 = cross_of(0, at_end);
    const int opp0 = cross_of(0, opp_end);
    for (int j = 0; j < along; j++) {
      float delta[3];
      sub_v3_v3v3(delta, nu->bp[idx_of(dep_cross, j)].vec, nu->bp[idx_of(dep0, j)].vec);
      copy_v3_v3(nu->bp[idx_of(opp_cross, j)].vec, nu->bp[idx_of(opp0, j)].vec);
      add_v3_v3(nu->bp[idx_of(opp_cross, j)].vec, delta);
      nu->bp[idx_of(opp_cross, j)].vec[3] = 1.0f;
    }
  }
}

struct LinkRecord {
  char role = 0;
  char other[64] = "";
  int my_side = 0, other_side = 0, cont = 1, sym = 0;
  float scale = 1.0f, falloff = 0.0f;
};

/** The records of a link text, in order. Ones that do not parse are kept as role 0. */
static Vector<LinkRecord> link_records(const char *text)
{
  Vector<LinkRecord> recs;
  if (text == nullptr) {
    return recs;
  }
  char buf[1024];
  SNPRINTF(buf, "%s", text);
  for (char *rec = buf; rec != nullptr && rec[0] != '\0';) {
    char *semi = strchr(rec, ';');
    char *next = (semi != nullptr) ? (semi + 1) : nullptr;
    if (semi != nullptr) {
      *semi = '\0';
    }
    LinkRecord r;
    const int nfield = sscanf(
        rec, "%c,%63[^,],%d,%d,%d,%f,%f,%d", &r.role, r.other, &r.my_side, &r.other_side, &r.cont, &r.scale, &r.falloff, &r.sym);
    if (nfield != 6 && nfield != 8) {
      r.role = 0;
    }
    recs.append(r);
    rec = next;
  }
  return recs;
}

static void link_write(Curve *cu, const Vector<LinkRecord> &recs)
{
  std::string text;
  for (const LinkRecord &r : recs) {
    if (r.role == 0) {
      continue;
    }
    char rec[160];
    SNPRINTF(rec, "%c,%s,%d,%d,%d,%.4f,%.4f,%d", r.role, r.other, r.my_side, r.other_side, r.cont, r.scale, r.falloff, r.sym);
    if (!text.empty()) {
      text += ";";
    }
    text += rec;
  }
  link_set(cu, text.c_str());
}

Nurb *ED_curve_link_surface(Object *ob)
{
  return first_surface(ob);
}

int ED_curve_link_edges(Object *ob, EdSurfLinkEdge *r_edges, int capacity)
{
  if (ob == nullptr || ob->data == nullptr || !ELEM(ob->type, OB_SURF, OB_CURVES_LEGACY)) {
    return 0;
  }
  const Vector<LinkRecord> recs = link_records(link_text(id_cast<Curve *>(ob->data)));
  int n = 0;
  for (const int i : recs.index_range()) {
    if (recs[i].role == 0 || n >= capacity) {
      continue;
    }
    r_edges[n++] = {i, recs[i].my_side, recs[i].cont, recs[i].role == 'D'};
  }
  return n;
}

Object *ED_curve_link_other(Main *bmain, Object *ob, const int record)
{
  if (bmain == nullptr || ob == nullptr || ob->data == nullptr) {
    return nullptr;
  }
  const Vector<LinkRecord> recs = link_records(link_text(id_cast<Curve *>(ob->data)));
  if (record < 0 || record >= recs.size() || recs[record].role == 0) {
    return nullptr;
  }
  return find_object(bmain, recs[record].other);
}

bool ED_curve_link_deviation(Main *bmain, Object *ob, int record, EdSeamDeviation &r)
{
  if (bmain == nullptr || ob == nullptr || ob->data == nullptr) {
    return false;
  }
  const Vector<LinkRecord> recs = link_records(link_text(id_cast<Curve *>(ob->data)));
  if (record < 0 || record >= recs.size() || recs[record].role == 0) {
    return false;
  }
  Object *other = find_object(bmain, recs[record].other);
  Nurb *nu = first_surface(ob);
  Nurb *other_nu = first_surface(other);
  if (nu == nullptr || other_nu == nullptr) {
    return false;
  }
  Vector<float3> pts;
  for (int i = 0; i <= 24; i++) {
    float3 p;
    if (ED_patch_sample_side(ob, nu, recs[record].my_side, float(i) / 24.0f, &p.x, nullptr, nullptr)) {
      pts.append(p);
    }
  }
  return ED_surface_seam_deviation(pts, ob, nu, other, other_nu, r);
}

bool ED_curve_link_set_continuity(Main *bmain, Object *ob, int record, int cont)
{
  if (bmain == nullptr || ob == nullptr || ob->data == nullptr) {
    return false;
  }
  Curve *cu = id_cast<Curve *>(ob->data);
  Vector<LinkRecord> recs = link_records(link_text(cu));
  if (record < 0 || record >= recs.size() || recs[record].role == 0) {
    return false;
  }
  LinkRecord &mine = recs[record];
  Object *other = find_object(bmain, mine.other);
  if (other == nullptr || other->data == nullptr) {
    return false;
  }
  mine.cont = cont;
  link_write(cu, recs);
  /* The other half: the opposite role, naming this object, with the sides swapped. */
  Curve *other_cu = id_cast<Curve *>(other->data);
  Vector<LinkRecord> theirs = link_records(link_text(other_cu));
  for (LinkRecord &r : theirs) {
    if (r.role != 0 && r.role != mine.role && STREQ(r.other, ob->id.name + 2) && r.my_side == mine.other_side &&
        r.other_side == mine.my_side)
    {
      r.cont = cont;
    }
  }
  link_write(other_cu, theirs);
  ED_curve_continuity_propagate(bmain, ob);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  DEG_id_tag_update(&other_cu->id, ID_RECALC_GEOMETRY);
  return true;
}

static int pick_side(Object *ob, Nurb *nu, Object *other, Nurb *other_nu, int &side, int &other_side)
{
  int sides_a[5], sides_b[5];
  const int na = ED_patch_list_sides(nu, sides_a, 5);
  const int nb = ED_patch_list_sides(other_nu, sides_b, 5);
  float best = 1.0e30f;
  bool found = false;
  for (int ia = 0; ia < na; ia++) {
    if (sides_a[ia] > 3) {
      continue;
    }
    for (int ib = 0; ib < nb; ib++) {
      if (sides_b[ib] > 3) {
        continue;
      }
      float a0[3], a1[3], b0[3], b1[3], d1[3], d2[3];
      if (!ED_patch_sample_side(ob, nu, sides_a[ia], 0.0f, a0, d1, d2) ||
          !ED_patch_sample_side(ob, nu, sides_a[ia], 1.0f, a1, d1, d2) ||
          !ED_patch_sample_side(other, other_nu, sides_b[ib], 0.0f, b0, d1, d2) ||
          !ED_patch_sample_side(other, other_nu, sides_b[ib], 1.0f, b1, d1, d2))
      {
        continue;
      }
      const float score = min_ff(len_v3v3(a0, b0) + len_v3v3(a1, b1), len_v3v3(a0, b1) + len_v3v3(a1, b0));
      if (score < best) {
        best = score;
        side = sides_a[ia];
        other_side = sides_b[ib];
        found = true;
      }
    }
  }
  return found ? 1 : 0;
}

static wmOperatorStatus link_exec(bContext *C, wmOperator *op)
{
  Object *ob_a = nullptr;
  Object *ob_b = nullptr;
  Nurb *nu_a = nullptr;
  Nurb *nu_b = nullptr;
  const char *err = "Continuity link failed";
  if (!ed_surf_pair_find(C, &ob_a, &nu_a, &ob_b, &nu_b, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  int side_a = RNA_enum_get(op->ptr, "edge");
  int side_b = RNA_enum_get(op->ptr, "target_edge");
  if (side_a < 0 || side_a > 3 || side_b < 0 || side_b > 3) {
    if (pick_side(ob_a, nu_a, ob_b, nu_b, side_a, side_b) == 0) {
      BKE_report(op->reports, RPT_ERROR, "Could not find a pair of parameter edges");
      return OPERATOR_CANCELLED;
    }
  }
  const int cont = RNA_enum_get(op->ptr, "continuity");
  const float scale = RNA_float_get(op->ptr, "tangent_scale");
  const float falloff = RNA_float_get(op->ptr, "falloff");
  const int sym = RNA_boolean_get(op->ptr, "symmetry") ? 1 : 0;
  char rec_a[160], rec_b[160];
  SNPRINTF(rec_a, "D,%s,%d,%d,%d,%.4f,%.4f,%d", ob_b->id.name + 2, side_a, side_b, cont, scale,
           falloff, sym);
  SNPRINTF(rec_b, "M,%s,%d,%d,%d,%.4f,%.4f,%d", ob_a->id.name + 2, side_b, side_a, cont, scale,
           falloff, sym);
  link_append(id_cast<Curve *>(ob_a->data), rec_a);
  link_append(id_cast<Curve *>(ob_b->data), rec_b);
  ED_curve_continuity_propagate(CTX_data_main(C), ob_b);
  BKE_report(op->reports, RPT_INFO, "Continuity link stored");
  return OPERATOR_FINISHED;
}

static const EnumPropertyItem link_continuity_items[] = {
    {0, "G0", 0, "G0", "Position"},
    {1, "G1", 0, "G1", "Tangent plane"},
    {2, "G2", 0, "G2", "Curvature"},
    {3, "G3", 0, "G3", "Rate of curvature: exact between single-segment surfaces"},
    {0, nullptr, 0, nullptr, nullptr},
};

static const EnumPropertyItem link_edge_items[] = {
    {4, "AUTO", 0, "Auto", "Closest parameter edges"},
    {0, "U_START", 0, "U Start", "Edge at the start of U"},
    {1, "U_END", 0, "U End", "Edge at the end of U"},
    {2, "V_START", 0, "V Start", "Edge at the start of V"},
    {3, "V_END", 0, "V End", "Edge at the end of V"},
    {0, nullptr, 0, nullptr, nullptr},
};

void SURFACE_OT_continuity_link(wmOperatorType *ot)
{
  ot->name = "Continuity Link";
  ot->idname = "SURFACE_OT_continuity_link";
  ot->description =
      "Remember that the first surface edge follows the second. Later control-point edits "
      "rebuild the dependent rows at G0, G1, G2 or G3. The link is stored on both curve data-blocks";
  ot->exec = link_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "edge", link_edge_items, 4, "Edge", "Edge on the dependent surface");
  RNA_def_enum(ot->srna, "target_edge", link_edge_items, 4, "Master Edge", "Edge on the master surface");
  RNA_def_enum(ot->srna, "continuity", link_continuity_items, 1, "Continuity", "Continuity to keep");
  RNA_def_float(ot->srna, "tangent_scale", 1.0f, 0.01f, 10.0f, "Tangent Scale",
                "Scales the cross-boundary tangent", 0.1f, 4.0f);
  RNA_def_float(ot->srna,
                "falloff",
                0.0f,
                0.0f,
                1.0f,
                "Falloff",
                "Spreads the boundary motion into interior rows. Zero stops at the continuity rows",
                0.0f,
                1.0f);
  RNA_def_boolean(ot->srna,
                  "symmetry",
                  false,
                  "Symmetry",
                  "Copy the cross-section onto the opposite parameter edge");
}

/* -------------------------------------------------------------------- */
/** \name Symmetry plane rows
 *
 * A surface that meets its mirror image across a plane at G3, without a mirror modifier: the
 * first four rows from the edge on the plane are linear conditions. With the derivative across
 * the edge `S^(k) = sum_i w[k][i] P_i` (#bke::nurbs_deriv::end_derivative_weights) and each
 * point split into its height off the plane and its part in the plane:
 * - even k (0, 2): the k-th derivative lies in the plane, so the heights sum to zero (row 0 on
 *   the plane, row 2's height from rows 0 and 1);
 * - odd k (1, 3): the k-th derivative is square to the plane, so the in-plane parts sum to zero
 *   (row 1 straight off row 0, row 3's in-plane part from rows 0 to 2).
 * Each row keeps what the conditions leave free: row 1 its height, row 2 its in-plane part, row 3
 * its height. A highlight also wants row 3 even along the edge, or dk/ds still flicks there:
 * smoothing it moves row 2 in the plane to keep the condition.
 *
 * Not the link's `symmetry` option, which copies a cross-section onto the opposite edge of the
 * same surface. One surface at a time, the one on the plane; the rest of its points stay free.
 * \{ */

/** Distance of \a x off the plane along \a e, and its part in the plane: x = t + s e. */
static void plane_split(const float3 &x, const float3 &m, const float3 &e, float &r_s, float3 &r_t)
{
  r_s = math::dot(m, x) / math::dot(m, e);
  r_t = x - e * r_s;
}

bool ED_surface_symmetry_rows(Nurb *nu,
                              const int side,
                              const float3 &m,
                              const float3 &e,
                              const float d,
                              const int level,
                              const int smooth,
                              char *r_msg,
                              const size_t msg_len)
{
  const bool cross_u = (side == 0 || side == 1);
  const bool at_end = (side == 1 || side == 3);
  double w[4][4];
  if (!bke::nurbs_deriv::end_derivative_weights(cross_u ? nu->knotsu : nu->knotsv,
                                                cross_u ? nu->pntsu : nu->pntsv,
                                                cross_u ? nu->orderu : nu->orderv,
                                                ((cross_u ? nu->flagu : nu->flagv) & CU_NURB_CYCLIC) != 0,
                                                at_end,
                                                w))
  {
    BLI_strncpy(r_msg, "The edge on the plane is not clamped (its end knots differ) or is cyclic", msg_len);
    return false;
  }
  const int rows = ED_surface_row_count(nu, side);
  const int len = ED_surface_row_length(nu, side);
  const int degree = (cross_u ? nu->orderu : nu->orderv) - 1;
  const int top = std::min({level, degree, 3});
  if (rows < top + 1) {
    BLI_snprintf(r_msg, msg_len, "G%d needs %d rows across the edge, the surface has %d", level, top + 1, rows);
    return false;
  }
  const float s_plane = d / math::dot(m, e);
  Vector<float> s[4];
  Vector<float3> t[4];
  for (int k = 0; k <= top; k++) {
    s[k].resize(len);
    t[k].resize(len);
    for (int j = 0; j < len; j++) {
      plane_split(float3(nu->bp[ED_surface_row_point(nu, side, k, j)].vec), m, e, s[k][j], t[k][j]);
      s[k][j] -= s_plane;
    }
  }
  for (int j = 0; j < len; j++) {
    s[0][j] = 0.0f;
    if (top >= 1) {
      t[1][j] = t[0][j] * float(-w[1][0] / w[1][1]);
    }
    if (top >= 2) {
      s[2][j] = float(-(w[2][0] * s[0][j] + w[2][1] * s[1][j]) / w[2][2]);
    }
  }
  if (top >= 3) {
    for (int j = 0; j < len; j++) {
      t[3][j] = (t[0][j] * float(w[3][0]) + t[1][j] * float(w[3][1]) + t[2][j] * float(w[3][2])) *
                float(-1.0 / w[3][3]);
    }
    /* Even out row 3 along the edge (its ends stay), then give row 2 what keeps it G3. */
    for (int it = 0; it < smooth && len > 2; it++) {
      Vector<float3> next = t[3];
      for (int j = 1; j + 1 < len; j++) {
        next[j] = t[3][j] * 0.5f + (t[3][j - 1] + t[3][j + 1]) * 0.25f;
      }
      t[3] = next;
    }
    if (smooth > 0) {
      for (int j = 0; j < len; j++) {
        t[2][j] = (t[0][j] * float(w[3][0]) + t[1][j] * float(w[3][1]) + t[3][j] * float(w[3][3])) *
                  float(-1.0 / w[3][2]);
      }
    }
  }
  float moved = 0.0f;
  for (int k = 0; k <= top; k++) {
    for (int j = 0; j < len; j++) {
      float *co = nu->bp[ED_surface_row_point(nu, side, k, j)].vec;
      const float3 p = t[k][j] + e * (s[k][j] + s_plane);
      moved = std::max(moved, math::distance(float3(co), p));
      copy_v3_v3(co, p);
    }
  }
  BLI_snprintf(r_msg, msg_len, "Rows 0 to %d on the plane for G%d, points moved up to %.4g", top, top, moved);
  return true;
}

static wmOperatorStatus symmetry_rows_exec(bContext *C, wmOperator *op)
{
  Object *ob = nullptr;
  Nurb *nu = nullptr;
  const char *err = "Select a NURBS surface";
  if (!ed_surface_active(C, &ob, &nu, &err)) {
    BKE_report(op->reports, RPT_ERROR, err);
    return OPERATOR_CANCELLED;
  }
  if (nu->bp == nullptr || nu->pntsv < 2) {
    BKE_report(op->reports, RPT_ERROR, "Select a NURBS surface");
    return OPERATOR_CANCELLED;
  }
  for (int i = 1; i < nu->pntsu * nu->pntsv; i++) {
    if (std::fabs(nu->bp[i].vec[3] - nu->bp[0].vec[3]) > 1.0e-6f) {
      BKE_report(op->reports, RPT_ERROR, "Rational surface: its rows are not plain derivatives");
      return OPERATOR_CANCELLED;
    }
  }
  /* The plane in world space, then in the surface's own space: its normal is M^T n there, and
   * the direction square to it in the world is M^-1 n. */
  const int axis = RNA_enum_get(op->ptr, "axis");
  float3 n_world(0.0f);
  n_world[axis] = 1.0f;
  const float offset = RNA_float_get(op->ptr, "offset");
  const float4x4 &mat = ob->object_to_world();
  const float3x3 lin = float3x3(mat);
  const float3x3 inv = math::invert(lin);
  const float3 m = math::transpose(lin) * n_world;
  float3 e = inv * n_world;
  if (!(math::length(m) > 0.0f) || !(math::length(e) > 0.0f)) {
    BKE_report(op->reports, RPT_ERROR, "The object's transform is degenerate");
    return OPERATOR_CANCELLED;
  }
  e = math::normalize(e);
  const float d = offset - math::dot(n_world, mat.location());
  /* The edge on the plane, unless named: the side whose row 0 is closest to it. */
  int side = RNA_enum_get(op->ptr, "side");
  if (side == 4) {
    float best = FLT_MAX;
    for (int sd = 0; sd < 4; sd++) {
      float far = 0.0f;
      for (int j = 0; j < ED_surface_row_length(nu, sd); j++) {
        const float3 p(nu->bp[ED_surface_row_point(nu, sd, 0, j)].vec);
        far = std::max(far, std::fabs(math::dot(m, p) - d) / math::length(m));
      }
      if (far < best) {
        best = far;
        side = sd;
      }
    }
  }
  const int level = RNA_enum_get(op->ptr, "continuity");
  char owner[64];
  const int owned = ED_surface_rows_owned(CTX_data_main(C), ob, nu, side, owner, sizeof(owner));
  if (owned >= 0) {
    BKE_reportf(op->reports, RPT_ERROR, "The edge on the plane belongs to %s: unlink it first", owner);
    return OPERATOR_CANCELLED;
  }
  char msg[160];
  if (!ED_surface_symmetry_rows(nu, side, m, e, d, level, RNA_int_get(op->ptr, "smooth_row3"), msg, sizeof(msg))) {
    BKE_report(op->reports, RPT_ERROR, msg);
    return OPERATOR_CANCELLED;
  }
  BKE_report(op->reports, RPT_INFO, msg);
  Curve *cu = id_cast<Curve *>(ob->data);
  BKE_nurb_handles_calc(nu);
  BKE_curve_batch_cache_dirty_tag(cu, BKE_CURVE_BATCH_DIRTY_ALL);
  DEG_id_tag_update(&cu->id, ID_RECALC_GEOMETRY);
  WM_event_add_notifier(C, NC_GEOM | ND_DATA, cu);
  return OPERATOR_FINISHED;
}

void SURFACE_OT_symmetry_plane_rows(wmOperatorType *ot)
{
  static const EnumPropertyItem axes[] = {
      {0, "X", 0, "X", "The plane X = offset"},
      {1, "Y", 0, "Y", "The plane Y = offset"},
      {2, "Z", 0, "Z", "The plane Z = offset"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem sides[] = {
      {4, "AUTO", 0, "Auto", "The edge closest to the plane"},
      {0, "U_START", 0, "U Start", ""},
      {1, "U_END", 0, "U End", ""},
      {2, "V_START", 0, "V Start", ""},
      {3, "V_END", 0, "V End", ""},
      {0, nullptr, 0, nullptr, nullptr},
  };
  static const EnumPropertyItem levels[] = {
      {0, "G0", 0, "G0", "The edge on the plane"},
      {1, "G1", 0, "G1", "And square to it"},
      {2, "G2", 0, "G2", "And meeting its mirror image in curvature"},
      {3, "G3", 0, "G3", "And in the rate of curvature"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Symmetry Plane Rows";
  ot->idname = "SURFACE_OT_symmetry_plane_rows";
  ot->description =
      "Make the surface meet its mirror image across a world plane up to G3 by solving the first "
      "four rows from the edge on the plane; the other points stay. Not the link's symmetry, which "
      "copies a section onto the opposite edge";
  ot->exec = symmetry_rows_exec;
  ot->poll = ED_surface_tool_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "axis", axes, 1, "Axis", "Normal of the symmetry plane, in world space");
  RNA_def_float(ot->srna, "offset", 0.0f, -1.0e6f, 1.0e6f, "Offset", "Where the plane is along its axis", -10.0f, 10.0f);
  RNA_def_enum(ot->srna, "side", sides, 4, "Edge", "The edge on the plane");
  RNA_def_enum(ot->srna, "continuity", levels, 3, "Continuity", "");
  RNA_def_int(ot->srna, "smooth_row3", 0, 0, 100, "Even Row 3",
              "Smoothing passes along the edge on row 3, so the rate of curvature does not flick there", 0, 20);
}

/** \} */

}  // namespace blender
