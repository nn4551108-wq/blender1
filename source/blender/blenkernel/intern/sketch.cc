/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "MEM_guardedalloc.h"

#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_string.hh"

#include "DNA_curve_types.h"
#include "DNA_object_types.h"

#include "BKE_curve.hh"
#include "BKE_idprop.hh"
#include "BKE_sketch.hh"
#include "BKE_sketch_geom.hh"

#include "sketch_solver.hh"


#include "BLI_math_base_c.hh"
#include "BLI_math_matrix_c.hh"
#include "BLI_math_vector_c.hh"

namespace blender {
/** Floats stored for one picked region: sketch x, y and height. */
static constexpr int SKETCH_PICK_STRIDE = 3;

static void sketch_free_arrays(Sketch *sk)
{
  if (sk->points != nullptr) {
    MEM_freeN(sk->points);
    sk->points = nullptr;
  }
  if (sk->entities != nullptr) {
    MEM_freeN(sk->entities);
    sk->entities = nullptr;
  }
  if (sk->constraints != nullptr) {
    MEM_freeN(sk->constraints);
    sk->constraints = nullptr;
  }
  if (sk->extra_pts != nullptr) {
    MEM_freeN(sk->extra_pts);
    sk->extra_pts = nullptr;
  }
  if (sk->names != nullptr) {
    MEM_freeN(sk->names);
    sk->names = nullptr;
  }
  MEM_SAFE_FREE(sk->knots);
  sk->points_num = 0;
  sk->entities_num = 0;
  sk->constraints_num = 0;
  sk->extra_pts_num = 0;
  sk->knots_num = 0;
}

static bool sketch_basis_is_zero(const float m[4][4])
{
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      if (m[i][j] != 0.0f) {
        return false;
      }
    }
  }
  return true;
}

static void sketch_copy_buf(Sketch *sk, const blender::bke::SketchBuf &buf)
{
  float basis[4][4];
  copy_m4_m4(basis, sk->basis);
  const int preset = buf.sk.preset;
  const int resolution = buf.sk.arc_resolution;
  const int flag = buf.sk.flag;
  const int next_uid = buf.sk.next_uid;
  const int plane_kind = sk->plane_kind;
  const int plane_axis = sk->plane_axis;
  const int plane_face = sk->plane_face;
  const float width = buf.sk.param_width;
  const float height = buf.sk.param_height;
  const float radius = buf.sk.param_radius;
  const std::vector<int> pattern_data = buf.pattern_data;

  sketch_free_arrays(sk);
  if (!buf.points.empty()) {
    sk->points = MEM_calloc_arrayN<SketchPoint>(buf.points.size(), __func__);
    memcpy(sk->points, buf.points.data(), sizeof(SketchPoint) * buf.points.size());
    sk->points_num = int(buf.points.size());
  }
  if (!buf.entities.empty()) {
    sk->entities = MEM_calloc_arrayN<SketchEntity>(buf.entities.size(), __func__);
    memcpy(sk->entities, buf.entities.data(), sizeof(SketchEntity) * buf.entities.size());
    sk->entities_num = int(buf.entities.size());
  }
  if (!buf.constraints.empty()) {
    sk->constraints = MEM_calloc_arrayN<SketchConstraint>(buf.constraints.size(), __func__);
    memcpy(sk->constraints,
           buf.constraints.data(),
           sizeof(SketchConstraint) * buf.constraints.size());
    sk->constraints_num = int(buf.constraints.size());
  }
  if (!buf.extra_pts.empty()) {
    sk->extra_pts = MEM_calloc_arrayN<int>(buf.extra_pts.size(), __func__);
    memcpy(sk->extra_pts, buf.extra_pts.data(), sizeof(int) * buf.extra_pts.size());
    sk->extra_pts_num = int(buf.extra_pts.size());
  }
  if (!buf.knots.empty()) {
    sk->knots = MEM_calloc_arrayN<float>(buf.knots.size(), __func__);
    memcpy(sk->knots, buf.knots.data(), sizeof(float) * buf.knots.size());
    sk->knots_num = int(buf.knots.size());
  }
  if (!buf.names.empty()) {
    sk->names = MEM_calloc_arrayN<char>(buf.names.size(), __func__);
    memcpy(sk->names, buf.names.data(), buf.names.size());
  }
  MEM_SAFE_FREE(sk->pattern_data);
  sk->pattern_data_num = 0;
  if (!pattern_data.empty()) {
    sk->pattern_data = MEM_calloc_arrayN<int>(pattern_data.size(), __func__);
    memcpy(sk->pattern_data, pattern_data.data(), sizeof(int) * pattern_data.size());
    sk->pattern_data_num = int(pattern_data.size());
  }
  if (sketch_basis_is_zero(basis)) {
    unit_m4(sk->basis);
  }
  else {
    copy_m4_m4(sk->basis, basis);
  }
  sk->preset = preset;
  sk->arc_resolution = resolution > 0 ? resolution : 16;
  sk->flag = flag;
  sk->next_uid = next_uid;
  sk->plane_kind = plane_kind;
  sk->plane_axis = plane_axis;
  sk->plane_face = plane_face;
  sk->param_width = width;
  sk->param_height = height;
  sk->param_radius = radius;
}

Sketch *BKE_sketch_new()
{
  Sketch *sk = MEM_callocN<Sketch>(__func__);
  unit_m4(sk->basis);
  sk->arc_resolution = 16;
  /* A stored sketch read back takes its own flag instead. */
  sk->flag = SKETCH_FLAG_EXPLICIT;
  return sk;
}

void BKE_sketch_free(Sketch *sk)
{
  if (sk == nullptr) {
    return;
  }
  sketch_free_arrays(sk);
  MEM_SAFE_FREE(sk->region_picks);
  MEM_SAFE_FREE(sk->pattern_data);
  MEM_freeN(sk);
}

bool BKE_sketch_id_has(const ID *id)
{
  if (id == nullptr) {
    return false;
  }
  IDProperty *sys = IDP_ID_system_properties_get(const_cast<ID *>(id));
  if (sys == nullptr) {
    return false;
  }
  return IDP_GetPropertyTypeFromGroup(sys, "sketch_solver", IDP_GROUP) != nullptr;
}

bool BKE_sketch_build_rectangle(Sketch *sk, float width, float height, int arc_resolution)
{
  if (sk == nullptr) {
    return false;
  }
  blender::bke::SketchBuf buf;
  if (!blender::bke::sketch_build_rectangle(buf, width, height, arc_resolution)) {
    return false;
  }
  sketch_copy_buf(sk, buf);
  return true;
}

bool BKE_sketch_build_circle(Sketch *sk, float radius, int arc_resolution)
{
  if (sk == nullptr) {
    return false;
  }
  blender::bke::SketchBuf buf;
  if (!blender::bke::sketch_build_circle(buf, radius, arc_resolution)) {
    return false;
  }
  sketch_copy_buf(sk, buf);
  return true;
}

bool BKE_sketch_build_slot(Sketch *sk,
                           float width,
                           float radius,
                           int arc_resolution,
                           const char **r_err)
{
  if (sk == nullptr) {
    if (r_err != nullptr) {
      *r_err = "Sketch is missing";
    }
    return false;
  }
  blender::bke::SketchBuf buf;
  if (!blender::bke::sketch_build_slot(buf, width, radius, arc_resolution, r_err)) {
    return false;
  }
  sketch_copy_buf(sk, buf);
  return true;
}

bool BKE_sketch_parse(Sketch *sk, const char *text, int arc_resolution, const char **r_err)
{
  if (sk == nullptr) {
    if (r_err != nullptr) {
      *r_err = "Sketch is missing";
    }
    return false;
  }
  blender::bke::SketchBuf buf;
  std::string err;
  if (!blender::bke::sketch_parse(buf, text, arc_resolution, &err)) {
    if (r_err != nullptr) {
      static std::string keep;
      keep = err;
      *r_err = keep.c_str();
    }
    return false;
  }
  sketch_copy_buf(sk, buf);
  return true;
}

static void sketch_load_buf(blender::bke::SketchBuf &buf, const Sketch *sk)
{
  buf.clear_geometry();
  if (sk->points != nullptr && sk->points_num > 0) {
    buf.points.assign(sk->points, sk->points + sk->points_num);
  }
  if (sk->entities != nullptr && sk->entities_num > 0) {
    buf.entities.assign(sk->entities, sk->entities + sk->entities_num);
  }
  if (sk->constraints != nullptr && sk->constraints_num > 0) {
    buf.constraints.assign(sk->constraints, sk->constraints + sk->constraints_num);
  }
  if (sk->extra_pts != nullptr && sk->extra_pts_num > 0) {
    buf.extra_pts.assign(sk->extra_pts, sk->extra_pts + sk->extra_pts_num);
  }
  if (sk->knots != nullptr && sk->knots_num > 0) {
    buf.knots.assign(sk->knots, sk->knots + sk->knots_num);
  }
  if (sk->names != nullptr && sk->constraints_num > 0) {
    buf.names.assign(sk->names, sk->names + size_t(sk->constraints_num) * 64);
  }
  if (sk->pattern_data != nullptr && sk->pattern_data_num > 0) {
    buf.pattern_data.assign(sk->pattern_data, sk->pattern_data + sk->pattern_data_num);
  }
  copy_m4_m4(buf.sk.basis, sk->basis);
  buf.sk.preset = sk->preset;
  buf.sk.flag = sk->flag;
  buf.sk.next_uid = sk->next_uid;
  buf.sk.arc_resolution = sk->arc_resolution;
  buf.sk.param_width = sk->param_width;
  buf.sk.param_height = sk->param_height;
  buf.sk.param_radius = sk->param_radius;
  buf.sync();
}

bool BKE_sketch_solve(Sketch *sk, SketchSolveResult *result, const char **r_err)
{
  return BKE_sketch_solve_weighted(sk, result, r_err, nullptr, 0);
}

bool BKE_sketch_solve_weighted(
    Sketch *sk, SketchSolveResult *result, const char **r_err, const double *point_weight, int weights_num)
{
  blender::bke::SketchBuf buf;
  sketch_load_buf(buf, sk);
  const char *expression_error = nullptr;
  if (!blender::bke::sketch_detail::sketch_evaluate_expressions(&buf.sk, &expression_error)) {
    if (result != nullptr) {
      *result = {};
    }
    if (r_err != nullptr) {
      *r_err = expression_error;
    }
    return false;
  }
  blender::bke::sketch_expand_patterns(buf);
  blender::bke::SketchSolveInfo info;
  const blender::Span<double> weights = (point_weight != nullptr && weights_num > 0) ?
                                            blender::Span<double>(point_weight, weights_num) :
                                            blender::Span<double>();
  const bool ok = blender::bke::sketch_solve(&buf.sk, &info, r_err, weights);
  blender::bke::sketch_detail::sketch_update_references(&buf.sk);
  sketch_copy_buf(sk, buf);
  if (result != nullptr) {
    result->iterations = info.iterations;
    result->dof = info.dof;
    result->equations = info.equations;
    result->max_residual = info.max_residual;
    result->converged = info.converged;
    result->rank = info.rank;
    result->redundant_num = info.redundant_num;
    result->conflict_num = info.conflict_num;
    for (int i = 0; i < 16; i++) {
      result->redundant[i] = info.redundant[i];
      result->conflict[i] = info.conflict[i];
    }
  }
  return ok;
}

void BKE_sketch_measure_freedom(Sketch *sk,
                                char *r_point_free,
                                int point_free_len,
                                char *r_entity_free,
                                int entity_free_len)
{
  if (r_point_free != nullptr && point_free_len > 0) {
    memset(r_point_free, 0, sizeof(char) * size_t(point_free_len));
  }
  if (r_entity_free != nullptr && entity_free_len > 0) {
    memset(r_entity_free, 0, sizeof(char) * size_t(entity_free_len));
  }
  if (sk == nullptr) {
    return;
  }
  blender::bke::SketchSolveInfo info;
  blender::bke::sketch_measure_freedom(sk, &info);
  const int pn = std::min(point_free_len, int(info.point_free.size()));
  if (r_point_free != nullptr && pn > 0) {
    memcpy(r_point_free, info.point_free.data(), sizeof(char) * size_t(pn));
  }
  const int en = std::min(entity_free_len, int(info.entity_free.size()));
  if (r_entity_free != nullptr && en > 0) {
    memcpy(r_entity_free, info.entity_free.data(), sizeof(char) * size_t(en));
  }
}

struct SketchP3 {
  float x, y, z;
};

static float sketch_dist3(const SketchP3 &a, const SketchP3 &b)
{
  const float dx = a.x - b.x;
  const float dy = a.y - b.y;
  const float dz = a.z - b.z;
  return std::sqrt(dx * dx + dy * dy + dz * dz);
}

static float sketch_point_z(const SketchPoint &p)
{
  if ((p.flag & SKETCH_POINT_3D) == 0) {
    return 0.0f;
  }
  float z = 0.0f;
  memcpy(&z, &p._pad, sizeof(z));
  return z;
}

static void sketch_map_xy(const float basis[4][4], double x, double y, SketchP3 &out)
{
  float p[3] = {float(x), float(y), 0.0f};
  mul_m4_v3(basis, p);
  out.x = p[0];
  out.y = p[1];
  out.z = p[2];
}

static void sketch_map_point(const Sketch *sk, const float basis[4][4], int index, SketchP3 &out)
{
  const SketchPoint &p = sk->points[index];
  float co[3] = {p.co[0], p.co[1], sketch_point_z(p)};
  mul_m4_v3(basis, co);
  out.x = co[0];
  out.y = co[1];
  out.z = co[2];
}

struct SketchSeg {
  int kind = 0;
  /** The entity, for curves written from their exact pieces (kind 6). */
  int entity = -1;
  bool cyclic = false;
  float radius = 0.0f;
  float sweep = 0.0f;
  float ry = 0.0f;
  float rot = 0.0f;
  float weight = 1.0f;
  int order = 4;
  double a0 = 0.0;
  SketchP3 p0{};
  SketchP3 p1{};
  SketchP3 center{};
  std::vector<SketchP3> cvs;
};

static Nurb *sketch_nurb_from_points(const std::vector<SketchP3> &pts, bool cyclic, short resolu)
{
  if (pts.size() < 2) {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = int(pts.size());
  nu->pntsv = 1;
  nu->orderu = 2;
  nu->orderv = 1;
  nu->resolu = resolu;
  nu->resolv = 1;
  nu->flagu = cyclic ? CU_NURB_CYCLIC : CU_NURB_ENDPOINT;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(pts.size(), __func__);
  for (int i = 0; i < nu->pntsu; i++) {
    BPoint *bp = &nu->bp[i];
    bp->vec[0] = pts[size_t(i)].x;
    bp->vec[1] = pts[size_t(i)].y;
    bp->vec[2] = pts[size_t(i)].z;
    bp->vec[3] = 1.0f;
    bp->radius = 1.0f;
    bp->weight = 1.0f;
    bp->f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

static void sketch_basis_axes(const float basis[4][4], float x_axis[3], float y_axis[3])
{
  x_axis[0] = basis[0][0];
  x_axis[1] = basis[0][1];
  x_axis[2] = basis[0][2];
  y_axis[0] = basis[1][0];
  y_axis[1] = basis[1][1];
  y_axis[2] = basis[1][2];
  if (normalize_v3(x_axis) < 1.0e-8f) {
    x_axis[0] = 1.0f;
    x_axis[1] = x_axis[2] = 0.0f;
  }
  if (normalize_v3(y_axis) < 1.0e-8f) {
    y_axis[0] = y_axis[2] = 0.0f;
    y_axis[1] = 1.0f;
  }
}

static Nurb *sketch_rational_ellipse(const SketchP3 &center,
                                     const float x_axis[3],
                                     const float y_axis[3],
                                     float rx,
                                     float ry,
                                     float rot,
                                     short resolu)
{
  static const float k_circle[8][2] = {
      {0.0f, -1.0f},
      {-1.0f, -1.0f},
      {-1.0f, 0.0f},
      {-1.0f, 1.0f},
      {0.0f, 1.0f},
      {1.0f, 1.0f},
      {1.0f, 0.0f},
      {1.0f, -1.0f},
  };
  const float co = std::cos(rot);
  const float si = std::sin(rot);
  float rx_axis[3], ry_axis[3];
  for (int i = 0; i < 3; i++) {
    rx_axis[i] = co * x_axis[i] + si * y_axis[i];
    ry_axis[i] = -si * x_axis[i] + co * y_axis[i];
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = 8;
  nu->pntsv = 1;
  nu->orderu = 3;
  nu->orderv = 1;
  nu->resolu = std::max<short>(resolu, 2);
  nu->resolv = 1;
  nu->flagu = eNurbKnotFlag(CU_NURB_CYCLIC | CU_NURB_BEZIER);
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(8, __func__);
  for (int i = 0; i < 8; i++) {
    BPoint *bp = &nu->bp[i];
    const float w = (i & 1) ? (0.5f * std::sqrt(2.0f)) : 1.0f;
    bp->vec[0] = center.x + k_circle[i][0] * rx * rx_axis[0] + k_circle[i][1] * ry * ry_axis[0];
    bp->vec[1] = center.y + k_circle[i][0] * rx * rx_axis[1] + k_circle[i][1] * ry * ry_axis[1];
    bp->vec[2] = center.z + k_circle[i][0] * rx * rx_axis[2] + k_circle[i][1] * ry * ry_axis[2];
    bp->vec[3] = w;
    bp->weight = w;
    bp->radius = 1.0f;
    bp->f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

/**
 * A closed curve of #sketch_rational_ellipse run the other way from the same start, mirrored in
 * place so the points on the curve stay at the even indexes.
 */
static void sketch_ellipse_reverse(Nurb *nu)
{
  if (nu == nullptr || nu->pntsu != 8) {
    return;
  }
  BPoint copy[8];
  std::copy(nu->bp, nu->bp + 8, copy);
  for (int i = 0; i < 8; i++) {
    nu->bp[i] = copy[(8 - i) % 8];
  }
}

static Nurb *sketch_arc_nurb(const SketchP3 &center,
                             const float x_axis[3],
                             const float y_axis[3],
                             float radius,
                             double angle_start,
                             double sweep,
                             short resolu)
{
  if (std::fabs(sweep) < 1.0e-4 || !(radius > 1.0e-8f)) {
    return nullptr;
  }
  const double span = blender::bke::sketch_pi * 0.5;
  const int spans = std::max(1, int(std::ceil(std::fabs(sweep) / span - 1.0e-4)));
  const int points = 2 * spans + 1;
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = points;
  nu->pntsv = 1;
  nu->orderu = 3;
  nu->orderv = 1;
  nu->resolu = std::max<short>(resolu, 2);
  nu->resolv = 1;
  nu->flagu = eNurbKnotFlag(CU_NURB_ENDPOINT | CU_NURB_BEZIER);
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(size_t(points), __func__);
  auto place = [&](int index, double angle, float weight, float radial) {
    BPoint *bp = &nu->bp[index];
    bp->vec[0] = center.x + float(std::cos(angle)) * radial * x_axis[0] +
                 float(std::sin(angle)) * radial * y_axis[0];
    bp->vec[1] = center.y + float(std::cos(angle)) * radial * x_axis[1] +
                 float(std::sin(angle)) * radial * y_axis[1];
    bp->vec[2] = center.z + float(std::cos(angle)) * radial * x_axis[2] +
                 float(std::sin(angle)) * radial * y_axis[2];
    bp->vec[3] = weight;
    bp->weight = weight;
    bp->radius = 1.0f;
    bp->f1 = SELECT;
  };
  for (int s = 0; s < spans; s++) {
    const double t0 = angle_start + sweep * (double(s) / double(spans));
    const double t1 = angle_start + sweep * (double(s + 1) / double(spans));
    const double mid = 0.5 * (t0 + t1);
    const double alpha = 0.5 * (t1 - t0);
    const float cosine = float(std::cos(alpha));
    if (std::fabs(cosine) < 1.0e-4f) {
      BKE_nurb_free(nu);
      return nullptr;
    }
    place(s * 2, t0, 1.0f, radius);
    place(s * 2 + 1, mid, cosine, radius / cosine);
    if (s == spans - 1) {
      place(s * 2 + 2, t1, 1.0f, radius);
    }
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

static Nurb *sketch_conic_nurb(const SketchSeg &seg, bool flip, short resolu)
{
  if (seg.cvs.size() < 3) {
    return nullptr;
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = 3;
  nu->pntsv = 1;
  nu->orderu = 3;
  nu->orderv = 1;
  nu->resolu = std::max<short>(resolu, 2);
  nu->resolv = 1;
  nu->flagu = CU_NURB_ENDPOINT;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(3, __func__);
  const int order_i[3] = {flip ? 2 : 0, 1, flip ? 0 : 2};
  const float weights[3] = {1.0f, seg.weight, 1.0f};
  for (int i = 0; i < 3; i++) {
    const SketchP3 &p = seg.cvs[size_t(order_i[i])];
    BPoint *bp = &nu->bp[i];
    bp->vec[0] = p.x;
    bp->vec[1] = p.y;
    bp->vec[2] = p.z;
    bp->vec[3] = weights[i];
    bp->weight = weights[i];
    bp->radius = 1.0f;
    bp->f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

static Nurb *sketch_spline_nurb(const SketchSeg &seg, bool flip, short resolu)
{
  if (seg.cvs.size() < 2) {
    return nullptr;
  }
  std::vector<SketchP3> pts = seg.cvs;
  const int order = std::clamp(seg.order, 2, int(pts.size()));
  if (flip && seg.cyclic) {
    /* The same start, run the other way: a closed curve with even knots starts among its first
     * `degree` controls, so they are mirrored about their middle. */
    const int n = int(pts.size());
    const int p = order - 1;
    for (int k = 0; k < n; k++) {
      pts[size_t(k)] = seg.cvs[size_t(((p - 1 - k) % n + n) % n)];
    }
  }
  else if (flip) {
    std::reverse(pts.begin(), pts.end());
  }
  Nurb *nu = sketch_nurb_from_points(pts, seg.cyclic, resolu);
  if (nu == nullptr) {
    return nullptr;
  }
  nu->orderu = short(order);
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

/** A control point in homogeneous form: the position times the weight, and the weight. */
struct SketchH {
  double x = 0.0, y = 0.0, z = 0.0, w = 1.0;
};

/**
 * Entity \a ent as one NURBS made of its exact rational Bezier pieces, joined with Bezier knots:
 * for curves Blender's own knot vectors cannot carry, such as splines with uneven knots and
 * elliptical arcs. A spline's control points may be lifted off the plane; their lift goes
 * through the same knot insertion.
 */
static Nurb *sketch_pieces_nurb(const Sketch *sk, const float basis[4][4], int ent, bool flip, short resolu)
{
  SketchCurve c;
  if (!BKE_sketch_curve_build(sk, ent, c)) {
    return nullptr;
  }
  Vector<SketchBezier> pieces;
  BKE_sketch_curve_beziers(c, 0.0, pieces);
  if (pieces.is_empty()) {
    return nullptr;
  }
  /* The lift of each piece point: the same pieces of the control points' z. */
  const SketchEntity &e = sk->entities[ent];
  Vector<SketchBezier> lift;
  if (c.type == SKETCH_CURVE_SPLINE && e.type == SKETCH_ENT_SPLINE) {
    SketchCurve zc = c;
    bool any = false;
    const int n = e.p1;
    for (int i = 0; i < zc.cp.size(); i++) {
      const float z = sketch_point_z(sk->points[sk->extra_pts[e.p0 + i % n]]);
      zc.cp[i] = double2(double(z), 0.0);
      any |= z != 0.0f;
    }
    if (any) {
      zc.update();
      lift = zc.pieces;
    }
  }
  else if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE) && e.p0 >= 0) {
    const float z = sketch_point_z(sk->points[e.p0]);
    if (z != 0.0f) {
      lift = pieces;
      for (SketchBezier &bz : lift) {
        for (int i = 0; i <= bz.degree; i++) {
          bz.p[i] = double2(double(z), 0.0);
        }
      }
    }
  }
  const int degree = pieces[0].degree;
  std::vector<SketchH> cvs;
  for (int k = 0; k < pieces.size(); k++) {
    const SketchBezier &bz = pieces[k];
    if (bz.degree != degree) {
      return nullptr;
    }
    for (int i = (k == 0) ? 0 : 1; i <= degree; i++) {
      float co[3] = {float(bz.p[i].x), float(bz.p[i].y), lift.is_empty() ? 0.0f : float(lift[k].p[i].x)};
      mul_m4_v3(basis, co);
      const double w = bz.w[i];
      cvs.push_back({co[0] * w, co[1] * w, co[2] * w, w});
    }
  }
  if (flip) {
    std::reverse(cvs.begin(), cvs.end());
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = int(cvs.size());
  nu->pntsv = 1;
  nu->orderu = short(degree + 1);
  nu->orderv = 1;
  nu->resolu = std::max<short>(resolu, 2);
  nu->resolv = 1;
  nu->flagu = eNurbKnotFlag(CU_NURB_ENDPOINT | CU_NURB_BEZIER);
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(cvs.size(), __func__);
  for (int i = 0; i < nu->pntsu; i++) {
    const SketchH &h = cvs[size_t(i)];
    BPoint *bp = &nu->bp[i];
    const double w = (h.w > 0.0) ? h.w : 1.0;
    bp->vec[0] = float(h.x / w);
    bp->vec[1] = float(h.y / w);
    bp->vec[2] = float(h.z / w);
    bp->vec[3] = float(w);
    bp->weight = float(w);
    bp->radius = 1.0f;
    bp->f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

/** Whether entity \a e needs #sketch_pieces_nurb: Blender's knots cannot carry it. */
static bool sketch_needs_pieces(const Sketch *sk, const SketchEntity &e)
{
  if (e.type == SKETCH_ENT_ELLIPSE) {
    return e.p1 >= 0 && e.p2 >= 0;
  }
  if (e.type == SKETCH_ENT_SPLINE) {
    /* Own knots, or weights (35.4): the points written by #sketch_spline_nurb weigh 1. */
    return (e.p2 >= 0 && sk->knots != nullptr && sk->knots_num > 0) || BKE_sketch_spline_weighted(sk, e);
  }
  return false;
}

static SketchH sketch_h_lerp(const SketchH &a, const SketchH &b, double t)
{
  return {a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.z + (b.z - a.z) * t, a.w + (b.w - a.w) * t};
}

/**
 * The rational cubic Bezier spans of \a nu, exactly: its Bezier pieces by knot insertion (The NURBS
 * Book, A5.6), each raised to degree three. False for a curve above cubic or with bad knots.
 */
static bool sketch_nurb_cubic_spans(const Nurb *nu, std::vector<std::array<SketchH, 4>> &r_spans)
{
  const int n = nu->pntsu;
  const int order = nu->orderu;
  const int p = order - 1;
  if (nu->bp == nullptr || nu->knotsu == nullptr || (nu->flagu & CU_NURB_CYCLIC) || p < 1 || p > 3 ||
      n < order)
  {
    return false;
  }
  std::vector<double> knots(size_t(n + order));
  for (int i = 0; i < n + order; i++) {
    knots[size_t(i)] = nu->knotsu[i];
  }
  std::vector<SketchH> cps(static_cast<size_t>(n));
  for (int i = 0; i < n; i++) {
    const float *v = nu->bp[i].vec;
    const double w = (v[3] > 0.0f) ? double(v[3]) : 1.0;
    cps[size_t(i)] = {v[0] * w, v[1] * w, v[2] * w, w};
  }
  /* Decompose into Bezier pieces of degree p. */
  std::vector<std::vector<SketchH>> pieces;
  const int m = n + p;
  int a = p;
  int b = p + 1;
  std::vector<SketchH> Q(cps.begin(), cps.begin() + p + 1);
  std::vector<double> alphas(size_t(p + 1));
  while (b < m) {
    int i = b;
    while (b < m && knots[size_t(b + 1)] == knots[size_t(b)]) {
      b++;
    }
    const int mult = b - i + 1;
    std::vector<SketchH> next(size_t(p + 1));
    if (mult < p) {
      const double numer = knots[size_t(b)] - knots[size_t(a)];
      for (int j = p; j > mult; j--) {
        const double den = knots[size_t(a + j)] - knots[size_t(a)];
        alphas[size_t(j - mult - 1)] = (den != 0.0) ? numer / den : 0.0;
      }
      const int r = p - mult;
      for (int j = 1; j <= r; j++) {
        const int save = r - j;
        const int s = mult + j;
        for (int k = p; k >= s; k--) {
          Q[size_t(k)] = sketch_h_lerp(Q[size_t(k - 1)], Q[size_t(k)], alphas[size_t(k - s)]);
        }
        if (b < m) {
          next[size_t(save)] = Q[size_t(p)];
        }
      }
    }
    pieces.push_back(Q);
    if (b < m) {
      for (int k = p - mult; k <= p; k++) {
        next[size_t(k)] = cps[size_t(b - p + k)];
      }
      Q = next;
      a = b;
      b++;
    }
  }
  if (pieces.empty()) {
    return false;
  }
  /* Raise each piece to degree three. */
  for (const std::vector<SketchH> &c : pieces) {
    std::array<SketchH, 4> s;
    if (p == 3) {
      s = {c[0], c[1], c[2], c[3]};
    }
    else if (p == 2) {
      s = {c[0], sketch_h_lerp(c[0], c[1], 2.0 / 3.0), sketch_h_lerp(c[1], c[2], 1.0 / 3.0), c[2]};
    }
    else {
      s = {c[0], sketch_h_lerp(c[0], c[1], 1.0 / 3.0), sketch_h_lerp(c[0], c[1], 2.0 / 3.0), c[1]};
    }
    r_spans.push_back(s);
  }
  return true;
}

/**
 * One NURBS for a chain of curves joined end to end: rational cubic Bezier spans in a row, with
 * Bezier knots, so lines, arcs and splines keep their exact shapes and the joins stay sharp where
 * they are sharp. Surface tools then see a rectangle or a slot as one profile curve.
 * \return Null when a piece cannot be written that way (a spline above cubic).
 */
static Nurb *sketch_chain_nurb(const ListBaseT<Nurb> &pieces, short resolu)
{
  std::vector<std::array<SketchH, 4>> spans;
  for (const Nurb &nu : pieces) {
    const size_t first = spans.size();
    if (!sketch_nurb_cubic_spans(&nu, spans)) {
      return nullptr;
    }
    if (first > 0 && first < spans.size()) {
      /* The shared point must also have one weight: rescale this piece's homogeneous points. */
      const double w_end = spans[first - 1][3].w;
      const double w_start = spans[first][0].w;
      if (w_start > 0.0 && std::fabs(w_end - w_start) > 1.0e-12) {
        const double f = w_end / w_start;
        for (size_t s = first; s < spans.size(); s++) {
          for (SketchH &h : spans[s]) {
            h = {h.x * f, h.y * f, h.z * f, h.w * f};
          }
        }
      }
    }
  }
  if (spans.empty()) {
    return nullptr;
  }
  std::vector<SketchH> cvs;
  cvs.push_back(spans[0][0]);
  for (const std::array<SketchH, 4> &s : spans) {
    cvs.push_back(s[1]);
    cvs.push_back(s[2]);
    cvs.push_back(s[3]);
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = int(cvs.size());
  nu->pntsv = 1;
  nu->orderu = 4;
  nu->orderv = 1;
  nu->resolu = resolu;
  nu->resolv = 1;
  nu->flagu = CU_NURB_ENDPOINT | CU_NURB_BEZIER;
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(cvs.size(), __func__);
  for (int i = 0; i < nu->pntsu; i++) {
    const SketchH &h = cvs[size_t(i)];
    BPoint *bp = &nu->bp[i];
    const double w = (h.w > 0.0) ? h.w : 1.0;
    bp->vec[0] = float(h.x / w);
    bp->vec[1] = float(h.y / w);
    bp->vec[2] = float(h.z / w);
    bp->vec[3] = float(w);
    bp->radius = 1.0f;
    bp->weight = 1.0f;
    bp->f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

/**
 * The `resolu` that keeps the turn between two display segments of \a nu at most
 * #SKETCH_DISPLAY_TURN, and never below \a base. Blender draws every knot span with `resolu`
 * evenly spaced parameters, so a span that bends a lot (a fit curve through three points, the ends
 * of a flat ellipse) shows corners at the resolution a plain curve uses. Each span is sampled
 * finely on its own: the sharp joins of a chain sit on span ends and are not counted as bends.
 */
static short sketch_display_resolu(Nurb *nu, short base)
{
  constexpr float SKETCH_DISPLAY_TURN = 3.0f * float(M_PI) / 180.0f;
  constexpr int SKETCH_DISPLAY_MAX = 64;
  constexpr int SAMPLES = 48;
  if (nu->bp == nullptr || nu->knotsu == nullptr || nu->orderu <= 2 || nu->pntsu < nu->orderu) {
    return base;
  }
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  const int p = nu->orderu - 1;
  /* Cyclic evaluation wraps the first `p` points onto the end. */
  const int eval_pnts = nu->pntsu + (cyclic ? p : 0);
  std::vector<BPoint> eval_bp(static_cast<size_t>(eval_pnts));
  for (int i = 0; i < eval_pnts; i++) {
    eval_bp[size_t(i)] = nu->bp[i % nu->pntsu];
  }
  float worst = 0.0f;
  std::array<float3, SAMPLES + 1> pts;
  for (int k = p; k < eval_pnts; k++) {
    const float a = nu->knotsu[k];
    const float b = nu->knotsu[k + 1];
    if (!(b > a)) {
      continue;
    }
    for (int s = 0; s <= SAMPLES; s++) {
      BPoint pt;
      BKE_nurbs_curve_eval(
          a + (b - a) * float(s) / float(SAMPLES), nu->knotsu, eval_pnts, nu->orderu, eval_bp.data(), 1, 0, &pt);
      pts[size_t(s)] = float3(pt.vec[0], pt.vec[1], pt.vec[2]);
    }
    for (int s = 1; s < SAMPLES; s++) {
      const float3 d0 = pts[size_t(s)] - pts[size_t(s - 1)];
      const float3 d1 = pts[size_t(s + 1)] - pts[size_t(s)];
      if (math::length_squared(d0) > 1.0e-20f && math::length_squared(d1) > 1.0e-20f) {
        worst = std::max(worst, angle_v3v3(d0, d1));
      }
    }
  }
  /* The turn between segments grows with the parameter step, so it scales from the fine samples. */
  const int need = int(std::ceil(worst * float(SAMPLES) / SKETCH_DISPLAY_TURN));
  return short(std::clamp(need, int(base), std::max(int(base), SKETCH_DISPLAY_MAX)));
}

Nurb *BKE_nurb_chain_cubic(const ListBaseT<Nurb> &pieces, short resolu)
{
  Nurb *nu = sketch_chain_nurb(pieces, resolu);
  if (nu != nullptr) {
    nu->resolu = sketch_display_resolu(nu, resolu);
  }
  return nu;
}

/**
 * #BKE_sketch_append_nurbs, and the entities of each chain in its order: the curves of chain c
 * carry `charidx` c + 1.
 */
static int sketch_append_nurbs_ex(const Sketch *sk,
                                  ListBaseT<Nurb> *nurbs,
                                  short resolu,
                                  const char **r_err,
                                  std::vector<std::vector<int>> *r_chain_ents,
                                  Vector<SketchChain> *r_chains = nullptr)
{
  if (sk == nullptr || nurbs == nullptr) {
    if (r_err != nullptr) {
      *r_err = "Sketch is missing";
    }
    return -1;
  }
  if (resolu < 1) {
    resolu = 12;
  }
  float basis[4][4];
  copy_m4_m4(basis, sk->basis);
  if (sketch_basis_is_zero(basis)) {
    unit_m4(basis);
  }
  float x_axis[3], y_axis[3];
  sketch_basis_axes(basis, x_axis, y_axis);

  std::vector<SketchSeg> segs;
  float max_abs = 0.0f;
  auto note = [&](const SketchP3 &p) {
    max_abs = std::max(max_abs, std::fabs(p.x));
    max_abs = std::max(max_abs, std::fabs(p.y));
    max_abs = std::max(max_abs, std::fabs(p.z));
  };

  for (int i = 0; i < sk->entities_num; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_HIDDEN)) {
      continue;
    }
    SketchSeg seg;
    if (e.type == SKETCH_ENT_LINE) {
      if (e.p0 < 0 || e.p1 < 0 || e.p0 >= sk->points_num || e.p1 >= sk->points_num) {
        if (r_err != nullptr) {
          *r_err = "Sketch line references a missing point";
        }
        return -1;
      }
      seg.kind = 0;
      sketch_map_point(sk, basis, e.p0, seg.p0);
      sketch_map_point(sk, basis, e.p1, seg.p1);
    }
    else if (e.type == SKETCH_ENT_ARC && e.p1 < 0) {
      if (e.p0 < 0 || e.p0 >= sk->points_num) {
        if (r_err != nullptr) {
          *r_err = "Sketch circle references a missing center";
        }
        return -1;
      }
      seg.kind = 2;
      seg.cyclic = true;
      seg.radius = e.radius;
      seg.ry = e.radius;
      sketch_map_point(sk, basis, e.p0, seg.center);
      seg.p0 = seg.center;
      seg.p1 = seg.center;
    }
    else if (e.type == SKETCH_ENT_ARC) {
      if (e.p0 < 0 || e.p1 < 0 || e.p2 < 0 || e.p0 >= sk->points_num || e.p1 >= sk->points_num ||
          e.p2 >= sk->points_num)
      {
        if (r_err != nullptr) {
          *r_err = "Sketch arc references a missing point";
        }
        return -1;
      }
      seg.kind = 1;
      seg.radius = e.radius;
      seg.sweep = e.sweep;
      const double sx = sk->points[e.p1].co[0];
      const double sy = sk->points[e.p1].co[1];
      seg.a0 = std::atan2(sy - sk->points[e.p0].co[1], sx - sk->points[e.p0].co[0]);
      sketch_map_point(sk, basis, e.p0, seg.center);
      sketch_map_point(sk, basis, e.p1, seg.p0);
      sketch_map_point(sk, basis, e.p2, seg.p1);
    }
    else if (e.type == SKETCH_ENT_ELLIPSE) {
      if (e.p0 < 0 || e.p0 >= sk->points_num) {
        if (r_err != nullptr) {
          *r_err = "Sketch ellipse references a missing center";
        }
        return -1;
      }
      seg.kind = 3;
      seg.cyclic = true;
      seg.radius = e.radius;
      seg.ry = e.sweep;
      std::memcpy(&seg.rot, &e._pad, sizeof(seg.rot));
      sketch_map_point(sk, basis, e.p0, seg.center);
      seg.p0 = seg.center;
      seg.p1 = seg.center;
      if (sketch_needs_pieces(sk, e)) {
        if (e.p1 >= sk->points_num || e.p2 >= sk->points_num) {
          if (r_err != nullptr) {
            *r_err = "Sketch elliptical arc references a missing point";
          }
          return -1;
        }
        seg.kind = 6;
        seg.entity = i;
        seg.cyclic = false;
        sketch_map_point(sk, basis, e.p1, seg.p0);
        sketch_map_point(sk, basis, e.p2, seg.p1);
      }
    }
    else if (e.type == SKETCH_ENT_CONIC) {
      if (e.p0 < 0 || e.p1 < 0 || e.p2 < 0 || e.p0 >= sk->points_num || e.p1 >= sk->points_num ||
          e.p2 >= sk->points_num)
      {
        if (r_err != nullptr) {
          *r_err = "Sketch conic references a missing point";
        }
        return -1;
      }
      seg.kind = 4;
      seg.weight = e.radius;
      SketchP3 a, b, c;
      sketch_map_point(sk, basis, e.p0, a);
      sketch_map_point(sk, basis, e.p2, b);
      sketch_map_point(sk, basis, e.p1, c);
      seg.cvs = {a, b, c};
      seg.p0 = a;
      seg.p1 = c;
    }
    else if (e.type == SKETCH_ENT_SPLINE) {
      if (e.p1 < 2 || sk->extra_pts == nullptr || e.p0 < 0 || e.p0 + e.p1 > sk->extra_pts_num) {
        if (r_err != nullptr) {
          *r_err = "Sketch spline control points are missing";
        }
        return -1;
      }
      seg.kind = 5;
      seg.order = e._pad >= 2 ? e._pad : 4;
      for (int k = 0; k < e.p1; k++) {
        const int p = sk->extra_pts[e.p0 + k];
        if (p < 0 || p >= sk->points_num) {
          if (r_err != nullptr) {
            *r_err = "Sketch spline references a missing point";
          }
          return -1;
        }
        SketchP3 q;
        sketch_map_point(sk, basis, p, q);
        seg.cvs.push_back(q);
        note(q);
      }
      seg.p0 = seg.cvs.front();
      seg.p1 = seg.cvs.back();
      if (e.flag & SKETCH_ENT_CYCLIC) {
        seg.cyclic = true;
      }
      else if (sketch_dist3(seg.p0, seg.p1) <= std::max(1.0e-6f, max_abs * 1.0e-5f) && seg.cvs.size() > 2) {
        seg.cyclic = true;
      }
      if (sketch_needs_pieces(sk, e)) {
        seg.kind = 6;
        seg.entity = i;
      }
    }
    else {
      continue;
    }
    note(seg.p0);
    note(seg.p1);
    note(seg.center);
    seg.entity = i;
    segs.push_back(std::move(seg));
  }

  const float tol = std::max(1.0e-5f, max_abs * 1.0e-5f);
  struct Item {
    int index;
    bool flip;
  };
  std::vector<char> used(segs.size(), 0);
  std::vector<std::vector<Item>> chains;
  std::vector<char> chain_closed;
  auto endpoint = [&](const Item &item, bool tail) -> SketchP3 {
    const SketchSeg &s = segs[size_t(item.index)];
    const bool back = tail != item.flip;
    return back ? s.p1 : s.p0;
  };
  for (int i = 0; i < int(segs.size()); i++) {
    if (segs[size_t(i)].cyclic) {
      used[size_t(i)] = 1;
      chains.push_back({{i, false}});
      chain_closed.push_back(1);
    }
  }
  for (int i = 0; i < int(segs.size()); i++) {
    if (used[size_t(i)]) {
      continue;
    }
    used[size_t(i)] = 1;
    std::vector<Item> chain{{i, false}};
    bool grew = true;
    while (grew) {
      grew = false;
      for (int j = 0; j < int(segs.size()); j++) {
        if (used[size_t(j)] || segs[size_t(j)].cyclic) {
          continue;
        }
        const SketchP3 back = endpoint(chain.back(), true);
        const SketchP3 front = endpoint(chain.front(), false);
        Item fwd{j, false};
        Item rev{j, true};
        if (sketch_dist3(back, endpoint(fwd, false)) <= tol) {
          chain.push_back(fwd);
        }
        else if (sketch_dist3(back, endpoint(rev, false)) <= tol) {
          chain.push_back(rev);
        }
        else if (sketch_dist3(front, endpoint(fwd, true)) <= tol) {
          chain.insert(chain.begin(), fwd);
        }
        else if (sketch_dist3(front, endpoint(rev, true)) <= tol) {
          chain.insert(chain.begin(), rev);
        }
        else {
          continue;
        }
        used[size_t(j)] = 1;
        grew = true;
        break;
      }
    }
    const bool closed = chain.size() > 1 &&
                        sketch_dist3(endpoint(chain.front(), false), endpoint(chain.back(), true)) <=
                            tol;
    chains.push_back(std::move(chain));
    chain_closed.push_back(closed ? 1 : 0);
  }

  /* Keep the order in which the user drew the chains.  Cyclic entities used to be
   * collected in a separate pass above, which made a circle or a closed spline
   * jump in front of an earlier open rail.  Surface tools use this order for roles
   * such as "first curve is the rail", so changing it silently swaps the inputs. */
  std::vector<int> chain_order(chains.size());
  for (int i = 0; i < int(chain_order.size()); i++) {
    chain_order[size_t(i)] = i;
  }
  std::stable_sort(chain_order.begin(), chain_order.end(), [&](const int a, const int b) {
    const int first_a = segs[size_t(chains[size_t(a)].front().index)].entity;
    const int first_b = segs[size_t(chains[size_t(b)].front().index)].entity;
    return first_a < first_b;
  });
  if (!chain_order.empty()) {
    std::vector<std::vector<Item>> ordered_chains;
    std::vector<char> ordered_closed;
    ordered_chains.reserve(chains.size());
    ordered_closed.reserve(chain_closed.size());
    for (const int i : chain_order) {
      ordered_chains.push_back(std::move(chains[size_t(i)]));
      ordered_closed.push_back(chain_closed[size_t(i)]);
    }
    chains = std::move(ordered_chains);
    chain_closed = std::move(ordered_closed);
  }

  /* A closed chain starts where the first of a run of #SKETCH_ENT_SEAM curves starts (a seam
   * curve cut in two marks both parts), the way the chain's lowest-numbered curve runs, which it
   * was grown from. Then the chain is turned when that curve is #SKETCH_ENT_REVERSED: from the
   * same start, so a reversed profile keeps its seam. */
  auto ent_flag = [&](const Item &item) { return sk->entities[segs[size_t(item.index)].entity].flag; };
  std::vector<char> chain_reversed(chains.size(), 0);
  for (int c = 0; c < int(chains.size()); c++) {
    std::vector<Item> &chain = chains[size_t(c)];
    const size_t n = chain.size();
    if (chain_closed[size_t(c)] && n > 1) {
      for (size_t k = 0; k < n; k++) {
        if ((ent_flag(chain[k]) & SKETCH_ENT_SEAM) && !(ent_flag(chain[(k + n - 1) % n]) & SKETCH_ENT_SEAM)) {
          std::rotate(chain.begin(), chain.begin() + std::ptrdiff_t(k), chain.end());
          break;
        }
      }
    }
    size_t seed = 0;
    for (size_t k = 1; k < n; k++) {
      if (chain[k].index < chain[seed].index) {
        seed = k;
      }
    }
    if (ent_flag(chain[seed]) & SKETCH_ENT_REVERSED) {
      std::reverse(chain.begin(), chain.end());
      for (Item &item : chain) {
        item.flip = !item.flip;
      }
      chain_reversed[size_t(c)] = 1;
    }
  }
  if (r_chains != nullptr) {
    r_chains->clear();
    for (int c = 0; c < int(chains.size()); c++) {
      SketchChain out;
      out.closed = chain_closed[size_t(c)] != 0;
      out.reversed = chain_reversed[size_t(c)] != 0;
      for (const Item &item : chains[size_t(c)]) {
        out.items.append({segs[size_t(item.index)].entity, item.flip});
      }
      r_chains->append(std::move(out));
    }
  }

  if (r_chain_ents != nullptr) {
    r_chain_ents->clear();
    for (const auto &chain : chains) {
      std::vector<int> ents;
      for (const auto &item : chain) {
        ents.push_back(segs[size_t(item.index)].entity);
      }
      r_chain_ents->push_back(std::move(ents));
    }
  }
  ListBaseT<Nurb> added = {nullptr, nullptr};
  int count = 0;
  for (int c = 0; c < int(chains.size()); c++) {
    ListBaseT<Nurb> chain_nurbs = {nullptr, nullptr};
    for (const Item &item : chains[size_t(c)]) {
      const SketchSeg &seg = segs[size_t(item.index)];
      Nurb *nu = nullptr;
      if (seg.kind == 0) {
        std::vector<SketchP3> pts{item.flip ? seg.p1 : seg.p0, item.flip ? seg.p0 : seg.p1};
        nu = sketch_nurb_from_points(pts, false, resolu);
      }
      else if (seg.kind == 1) {
        const double a0 = item.flip ? seg.a0 + seg.sweep : seg.a0;
        const double sweep = item.flip ? -seg.sweep : seg.sweep;
        nu = sketch_arc_nurb(seg.center, x_axis, y_axis, seg.radius, a0, sweep, resolu);
      }
      else if (seg.kind == 2 || seg.kind == 3) {
        const float rx = seg.radius;
        const float ry = seg.kind == 2 ? seg.radius : seg.ry;
        nu = sketch_rational_ellipse(seg.center, x_axis, y_axis, rx, ry, seg.rot, resolu);
        if (item.flip) {
          sketch_ellipse_reverse(nu);
        }
      }
      else if (seg.kind == 4) {
        nu = sketch_conic_nurb(seg, item.flip, resolu);
      }
      else if (seg.kind == 6) {
        nu = sketch_pieces_nurb(sk, basis, seg.entity, item.flip, resolu);
      }
      else {
        nu = sketch_spline_nurb(seg, item.flip, resolu);
      }
      if (nu == nullptr) {
        BKE_nurbList_free(&chain_nurbs);
        BKE_nurbList_free(&added);
        if (r_err != nullptr) {
          *r_err = "Could not build a curve from the sketch";
        }
        return -1;
      }
      nu->charidx = c + 1;
      BLI_addtail(&chain_nurbs, nu);
    }
    /* A chain of several curves is written as one curve, so the surface tools take a closed
     * profile as one profile; the pieces stay when that is not possible. */
    if (chains[size_t(c)].size() > 1) {
      if (Nurb *joined = sketch_chain_nurb(chain_nurbs, resolu)) {
        BKE_nurbList_free(&chain_nurbs);
        joined->charidx = c + 1;
        BLI_addtail(&chain_nurbs, joined);
      }
    }
    for (Nurb &nu : chain_nurbs) {
      nu.resolu = sketch_display_resolu(&nu, nu.resolu);
    }
    count += BLI_listbase_count(&chain_nurbs);
    BLI_movelisttolist(&added, &chain_nurbs);
  }
  if (count == 0) {
    if (r_err != nullptr) {
      *r_err = "Sketch did not produce a curve";
    }
    return -1;
  }
  BLI_movelisttolist(nurbs, &added);
  return count;
}

int BKE_sketch_append_nurbs(const Sketch *sk, ListBaseT<Nurb> *nurbs, short resolu, const char **r_err)
{
  return sketch_append_nurbs_ex(sk, nurbs, resolu, r_err, nullptr);
}

void BKE_sketch_chains(const Sketch *sk, Vector<SketchChain> &r_chains, ListBaseT<Nurb> *r_nurbs, short resolu)
{
  r_chains.clear();
  ListBaseT<Nurb> tmp = {nullptr, nullptr};
  sketch_append_nurbs_ex(sk, &tmp, resolu, nullptr, nullptr, &r_chains);
  if (r_nurbs != nullptr) {
    BLI_movelisttolist(r_nurbs, &tmp);
  }
  BKE_nurbList_free(&tmp);
}

int BKE_sketch_chain_uids(const Sketch *sk, int chain, int *r_uids, int max_uids)
{
  std::vector<std::vector<int>> chains;
  ListBaseT<Nurb> tmp = {nullptr, nullptr};
  sketch_append_nurbs_ex(sk, &tmp, 2, nullptr, &chains);
  BKE_nurbList_free(&tmp);
  if (chain < 0 || chain >= int(chains.size())) {
    return 0;
  }
  std::vector<int> uids;
  for (const int e : chains[size_t(chain)]) {
    if (e >= 0 && e < sk->entities_num && sk->entities[e].uid > 0) {
      uids.push_back(sk->entities[e].uid);
    }
  }
  std::sort(uids.begin(), uids.end());
  const int n = std::min(int(uids.size()), max_uids);
  for (int k = 0; k < n; k++) {
    r_uids[k] = uids[size_t(k)];
  }
  return n;
}

int BKE_sketch_chain_entity_uids(const Sketch *sk, int chain, int *r_uids, int max_uids)
{
  std::vector<std::vector<int>> chains;
  ListBaseT<Nurb> tmp = {nullptr, nullptr};
  sketch_append_nurbs_ex(sk, &tmp, 2, nullptr, &chains);
  BKE_nurbList_free(&tmp);
  if (chain < 0 || chain >= int(chains.size()) || r_uids == nullptr || max_uids <= 0) {
    return 0;
  }
  const int n = std::min(int(chains[size_t(chain)].size()), max_uids);
  for (int k = 0; k < n; k++) {
    const int entity = chains[size_t(chain)][size_t(k)];
    r_uids[k] = (entity >= 0 && entity < sk->entities_num && sk->entities[entity].uid > 0) ?
                    sk->entities[entity].uid :
                    0;
  }
  return n;
}

int BKE_sketch_find_chain(const Sketch *sk, const int *uids, int uids_num)
{
  std::vector<std::vector<int>> chains;
  ListBaseT<Nurb> tmp = {nullptr, nullptr};
  sketch_append_nurbs_ex(sk, &tmp, 2, nullptr, &chains);
  BKE_nurbList_free(&tmp);
  int best = -1, best_score = 0;
  bool best_first = false;
  for (int c = 0; c < int(chains.size()); c++) {
    int score = 0;
    bool first = false;
    for (const int e : chains[size_t(c)]) {
      if (e < 0 || e >= sk->entities_num || sk->entities[e].uid <= 0) {
        continue;
      }
      for (int k = 0; k < uids_num; k++) {
        if (uids[k] > 0 && sk->entities[e].uid == uids[k]) {
          score++;
          first |= k == 0;
        }
      }
    }
    /* Most of the recorded curves; on a tie the chain that kept the first of them. */
    if (score > best_score || (score == best_score && score > 0 && first && !best_first)) {
      best = c;
      best_score = score;
      best_first = first;
    }
  }
  return best;
}

static constexpr float SKETCH_TAU = 6.28318530718f;

/** A sketch curve that bounds regions: not construction geometry. */
struct SketchRgCurve {
  int entity = -1;
  SketchCurve curve;
  /** A whole circle, ellipse or closed spline. */
  bool full = false;
};

static float sketch_region_tol(const Sketch *sk)
{
  float m = 1.0f;
  if (sk->points != nullptr) {
    for (int i = 0; i < sk->points_num; i++) {
      m = std::max(m, std::fabs(sk->points[i].co[0]));
      m = std::max(m, std::fabs(sk->points[i].co[1]));
    }
  }
  return std::max(1.0e-5f, m * 1.0e-5f);
}

static void sketch_region_eval(const SketchRgCurve &c, float t, float &x, float &y)
{
  const double2 p = c.curve.eval(double(t));
  x = float(p.x);
  y = float(p.y);
}

static bool sketch_region_build_curve(const Sketch *sk, int index, SketchRgCurve &c)
{
  const SketchEntity &e = sk->entities[index];
  if (e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_HIDDEN)) {
    return false;
  }
  c.entity = index;
  if (!BKE_sketch_curve_build(sk, index, c.curve)) {
    return false;
  }
  c.full = c.curve.closed();
  return true;
}

/** Parameter length of a whole turn of the curve of entity \a ent, 0 when it does not wrap. */
static float sketch_region_period(const Sketch *sk, int ent)
{
  SketchRgCurve c;
  if (ent < 0 || ent >= sk->entities_num || !sketch_region_build_curve(sk, ent, c) || !c.curve.periodic) {
    return 0.0f;
  }
  return float(c.curve.period);
}


struct SketchRgSeg {
  int curve = -1;
  float t0 = 0.0f;
  float t1 = 0.0f;
};

struct SketchRgHE {
  int from = 0;
  int to = 0;
  int curve = -1;
  float t_from = 0.0f;
  float t_to = 0.0f;
  int twin = -1;
  bool used = false;
  float sort_key = 0.0f;
};

static int sketch_region_weld(std::vector<float> &vx, std::vector<float> &vy, float x, float y, float tol)
{
  for (int i = 0; i < int(vx.size()); i++) {
    if (std::hypot(vx[size_t(i)] - x, vy[size_t(i)] - y) <= tol) {
      return i;
    }
  }
  vx.push_back(x);
  vy.push_back(y);
  return int(vx.size()) - 1;
}

/** One closed loop of sketch spans, with its signed area and the group of curves it runs on. */
struct SketchRgLoop {
  std::vector<SketchRegionSpan> spans;
  double area = 0.0;
  /** Connected group of curves. -1 when the loop does not come from the trace. */
  int comp = -1;
};

/** Points along a loop, x y pairs. Each span adds its start, an arc also the points along it. */
static std::vector<float> sketch_loop_poly(const Sketch *sk,
                                           const std::vector<SketchRegionSpan> &loop,
                                           Vector<int> *r_span_starts = nullptr)
{
  std::vector<float> poly;
  for (const SketchRegionSpan &span : loop) {
    SketchRgCurve c;
    if (!sketch_region_build_curve(sk, span.entity, c)) {
      continue;
    }
    if (r_span_starts != nullptr) {
      r_span_starts->append(int(poly.size() / 2));
    }
    int steps = 1;
    if (c.curve.type == SKETCH_CURVE_CIRCLE || c.curve.type == SKETCH_CURVE_ELLIPSE) {
      steps = std::clamp(int(std::ceil(std::fabs(span.t1 - span.t0) / 0.08f)), 2, 256);
    }
    else if (c.curve.type == SKETCH_CURVE_SPLINE) {
      /* Sixteen points to a piece of the spline, by the share of the curve the span covers. */
      const double share = std::fabs(span.t1 - span.t0) / std::max(std::fabs(c.curve.t1 - c.curve.t0), 1.0e-12);
      steps = std::clamp(int(std::ceil(share * double(c.curve.pieces.size()) * 16.0)), 2, 512);
    }
    for (int s = 0; s < steps; s++) {
      const float t = span.t0 + (span.t1 - span.t0) * (float(s) / float(steps));
      float x, y;
      sketch_region_eval(c, t, x, y);
      /* Keep every source joint, even a shallow corner or a very short line. */
      if ((r_span_starts == nullptr || s > 0) && poly.size() >= 2 &&
          std::hypot(poly[poly.size() - 2] - x, poly.back() - y) <= 1.0e-7f)
      {
        continue;
      }
      poly.push_back(x);
      poly.push_back(y);
    }
  }
  return poly;
}

static double sketch_poly_area(const std::vector<float> &poly)
{
  const int n = int(poly.size() / 2);
  double area = 0.0;
  for (int i = 0, j = n - 1; i < n; j = i++) {
    area += double(poly[size_t(j) * 2]) * double(poly[size_t(i) * 2 + 1]) -
            double(poly[size_t(i) * 2]) * double(poly[size_t(j) * 2 + 1]);
  }
  return area * 0.5;
}

static double sketch_loop_area(const Sketch *sk, const std::vector<SketchRegionSpan> &loop)
{
  return sketch_poly_area(sketch_loop_poly(sk, loop));
}

static bool sketch_poly_contains(const std::vector<float> &poly, float x, float y)
{
  const int n = int(poly.size() / 2);
  if (n < 3) {
    return false;
  }
  bool inside = false;
  for (int i = 0, j = n - 1; i < n; j = i++) {
    const float yi = poly[size_t(i) * 2 + 1];
    const float yj = poly[size_t(j) * 2 + 1];
    if ((yi > y) == (yj > y)) {
      continue;
    }
    const float xi = poly[size_t(i) * 2];
    const float xj = poly[size_t(j) * 2];
    if (x < xi + (xj - xi) * (y - yi) / (yj - yi)) {
      inside = !inside;
    }
  }
  return inside;
}

static bool sketch_loop_contains(const Sketch *sk,
                                 const std::vector<SketchRegionSpan> &loop,
                                 float x,
                                 float y)
{
  return sketch_poly_contains(sketch_loop_poly(sk, loop), x, y);
}

/**
 * A loop that is one whole closed spline, as two halves: written out, a whole closed spline is
 * an open curve whose ends meet, and walls made from it would not close; two halves share both
 * ends. Circles and ellipses keep one span, which is written as a closed rational curve.
 */
static void sketch_loop_split_whole(const SketchRgCurve &c, std::vector<SketchRegionSpan> &loop)
{
  if (loop.size() != 1 || c.curve.type != SKETCH_CURVE_SPLINE || !c.full) {
    return;
  }
  const SketchRegionSpan whole = loop[0];
  const float mid = 0.5f * (whole.t0 + whole.t1);
  loop = {{whole.entity, whole.t0, mid}, {whole.entity, mid, whole.t1}};
}

/** Pieces of one closed curve that together go all the way around are that curve, not a seam. */
static void sketch_loop_join_circle(const Sketch *sk, std::vector<SketchRegionSpan> &loop)
{
  if (loop.empty()) {
    return;
  }
  const int ent = loop[0].entity;
  float cover = 0.0f;
  SketchRgCurve host;
  if (!sketch_region_build_curve(sk, ent, host) || !host.full) {
    return;
  }
  for (const SketchRegionSpan &span : loop) {
    if (span.entity != ent) {
      return;
    }
    cover += span.t1 - span.t0;
  }
  const float period = float(host.curve.period);
  if (std::fabs(std::fabs(cover) - period) >= 0.008f * period) {
    return;
  }
  const float t0 = float(host.curve.t0);
  SketchRegionSpan whole;
  whole.entity = ent;
  whole.t0 = (cover > 0.0f) ? t0 : t0 + period;
  whole.t1 = (cover > 0.0f) ? t0 + period : t0;
  loop.assign(1, whole);
  sketch_loop_split_whole(host, loop);
}

/**
 * Regions from the loops that bound faces (counter-clockwise) and the loops that run around the
 * outside of a group of curves (clockwise). Each outside loop is a hole of the smallest face of
 * another group that holds it; one that no face holds is the outside of the sketch.
 */
static SketchRegions *sketch_regions_assemble(const Sketch *sk,
                                              const std::vector<SketchRgLoop> &faces,
                                              const std::vector<SketchRgLoop> &rims)
{
  if (faces.empty()) {
    return nullptr;
  }
  std::vector<std::vector<float>> face_polys;
  for (const SketchRgLoop &face : faces) {
    face_polys.push_back(sketch_loop_poly(sk, face.spans));
  }
  std::vector<std::vector<int>> holes(faces.size());
  for (int r = 0; r < int(rims.size()); r++) {
    const SketchRgLoop &rim = rims[size_t(r)];
    if (rim.spans.empty()) {
      continue;
    }
    SketchRgCurve c;
    if (!sketch_region_build_curve(sk, rim.spans[0].entity, c)) {
      continue;
    }
    /* A point on the rim is off every face of other groups' curves, which never touch it. */
    float x, y;
    sketch_region_eval(c, 0.5f * (rim.spans[0].t0 + rim.spans[0].t1), x, y);
    int best = -1;
    double best_area = 1.0e300;
    for (int f = 0; f < int(faces.size()); f++) {
      if (rim.comp != -1 && faces[size_t(f)].comp == rim.comp) {
        continue;
      }
      if (faces[size_t(f)].area >= best_area || !sketch_poly_contains(face_polys[size_t(f)], x, y)) {
        continue;
      }
      best = f;
      best_area = faces[size_t(f)].area;
    }
    if (best >= 0) {
      holes[size_t(best)].push_back(r);
    }
  }
  std::vector<int> region_loops;
  std::vector<int> loop_spans;
  std::vector<SketchRegionSpan> spans;
  auto add_loop = [&](const std::vector<SketchRegionSpan> &loop) {
    loop_spans.push_back(int(spans.size()));
    spans.insert(spans.end(), loop.begin(), loop.end());
  };
  for (int f = 0; f < int(faces.size()); f++) {
    region_loops.push_back(int(loop_spans.size()));
    add_loop(faces[size_t(f)].spans);
    for (const int r : holes[size_t(f)]) {
      add_loop(rims[size_t(r)].spans);
    }
  }
  region_loops.push_back(int(loop_spans.size()));
  loop_spans.push_back(int(spans.size()));

  SketchRegions *regions = MEM_callocN<SketchRegions>(__func__);
  regions->region_num = int(faces.size());
  regions->loop_num = int(loop_spans.size()) - 1;
  regions->region_loops = MEM_calloc_arrayN<int>(region_loops.size(), __func__);
  regions->loop_spans = MEM_calloc_arrayN<int>(loop_spans.size(), __func__);
  regions->spans = MEM_calloc_arrayN<SketchRegionSpan>(std::max<size_t>(spans.size(), 1), __func__);
  std::copy(region_loops.begin(), region_loops.end(), regions->region_loops);
  std::copy(loop_spans.begin(), loop_spans.end(), regions->loop_spans);
  std::copy(spans.begin(), spans.end(), regions->spans);
  regions->region_basis = static_cast<float(*)[4][4]>(
      MEM_callocN(sizeof(float[4][4]) * size_t(regions->region_num), __func__));
  for (int i = 0; i < regions->region_num; i++) {
    unit_m4(regions->region_basis[i]);
  }
  return regions;
}

/** The free ends of an open curve. A closed one has none. */
static int sketch_region_ends(const SketchRgCurve &c, float r_ends[2][2])
{
  if (c.full) {
    return 0;
  }
  sketch_region_eval(c, float(c.curve.t0), r_ends[0][0], r_ends[0][1]);
  sketch_region_eval(c, float(c.curve.t1), r_ends[1][0], r_ends[1][1]);
  return 2;
}

/** A point inside a closed curve: the center of a circle or an ellipse, a point just inside a
 * closed spline. */
static bool sketch_region_inside_of(const SketchRgCurve &c, float &r_x, float &r_y)
{
  if (c.curve.type != SKETCH_CURVE_SPLINE) {
    r_x = float(c.curve.c.x);
    r_y = float(c.curve.c.y);
    return true;
  }
  Vector<double2> pts;
  BKE_sketch_curve_sample(c.curve, c.curve.length * 1.0e-4, pts);
  std::vector<float> poly;
  for (const double2 &p : pts) {
    poly.push_back(float(p.x));
    poly.push_back(float(p.y));
  }
  const double area = sketch_poly_area(poly);
  const int n = int(pts.size());
  const double eps = std::sqrt(std::fabs(area)) * 1.0e-3;
  for (int i = 0; i + 1 < n; i++) {
    const double2 d = pts[i + 1] - pts[i];
    const double l = std::hypot(d.x, d.y);
    if (l < 1.0e-12) {
      continue;
    }
    /* Inward: left of a counter-clockwise run. */
    const double s = (area > 0.0) ? 1.0 : -1.0;
    const double2 m = (pts[i] + pts[i + 1]) * 0.5 + double2(-d.y, d.x) * (s * eps / l);
    if (sketch_poly_contains(poly, float(m.x), float(m.y))) {
      r_x = float(m.x);
      r_y = float(m.y);
      return true;
    }
  }
  return false;
}

/** Every sample of `ent` lies within `tol` of height `z` on the current sketch plane. */
static bool sketch_entity_z_near(const Sketch *sk, int ent, float z, float tol)
{
  if (ent < 0 || ent >= sk->entities_num) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  auto near = [&](int p) {
    if (p < 0 || p >= sk->points_num) {
      return false;
    }
    return std::fabs(sketch_point_z(sk->points[p]) - z) <= tol;
  };
  switch (e.type) {
    case SKETCH_ENT_LINE:
      return near(e.p0) && near(e.p1);
    case SKETCH_ENT_ARC:
    case SKETCH_ENT_ELLIPSE:
      return near(e.p0) && (e.p1 < 0 || near(e.p1)) && (e.p2 < 0 || near(e.p2));
    case SKETCH_ENT_CONIC:
      return near(e.p0) && near(e.p1) && near(e.p2);
    case SKETCH_ENT_SPLINE: {
      if (e.p1 < 2 || e.p0 < 0 || sk->extra_pts == nullptr) {
        return false;
      }
      for (int k = 0; k < e.p1; k++) {
        if (e.p0 + k >= sk->extra_pts_num || !near(sk->extra_pts[e.p0 + k])) {
          return false;
        }
      }
      return true;
    }
    default:
      return false;
  }
}

/**
 * Overlapping collinear line pieces become one edge per atomic interval. The sketch curves are
 * left as drawn; only the region graph loses the doubled boundary that scanfill turns into slivers.
 */
static void sketch_region_merge_collinear(const std::vector<SketchRgCurve> &curves,
                                          std::vector<SketchRgSeg> &segs,
                                          float tol)
{
  struct Item {
    int index;
    int curve;
    float ax, ay, bx, by;
    float t0, t1;
  };
  std::vector<Item> lines;
  for (int i = 0; i < int(segs.size()); i++) {
    const SketchRgSeg &seg = segs[size_t(i)];
    if (seg.curve < 0 || seg.curve >= int(curves.size()) ||
        curves[size_t(seg.curve)].curve.type != SKETCH_CURVE_LINE)
    {
      continue;
    }
    float x0, y0, x1, y1;
    sketch_region_eval(curves[size_t(seg.curve)], seg.t0, x0, y0);
    sketch_region_eval(curves[size_t(seg.curve)], seg.t1, x1, y1);
    if (std::hypot(x1 - x0, y1 - y0) <= tol) {
      continue;
    }
    lines.push_back({i, seg.curve, x0, y0, x1, y1, seg.t0, seg.t1});
  }
  if (lines.size() < 2) {
    return;
  }
  std::vector<int> parent(lines.size());
  for (int i = 0; i < int(parent.size()); i++) {
    parent[size_t(i)] = i;
  }
  auto find = [&](int v) -> int {
    int root = v;
    while (parent[size_t(root)] != root) {
      root = parent[size_t(root)];
    }
    while (parent[size_t(v)] != root) {
      const int next = parent[size_t(v)];
      parent[size_t(v)] = root;
      v = next;
    }
    return root;
  };
  auto on_line = [&](const Item &a, float x, float y) {
    const float dx = a.bx - a.ax, dy = a.by - a.ay;
    const float len = std::hypot(dx, dy);
    return std::fabs((x - a.ax) * dy - (y - a.ay) * dx) / len <= tol;
  };
  for (int i = 0; i < int(lines.size()); i++) {
    for (int j = i + 1; j < int(lines.size()); j++) {
      const Item &a = lines[size_t(i)];
      const Item &b = lines[size_t(j)];
      const float adx = a.bx - a.ax, ady = a.by - a.ay;
      const float bdx = b.bx - b.ax, bdy = b.by - b.ay;
      const float al = std::hypot(adx, ady), bl = std::hypot(bdx, bdy);
      if (std::fabs(adx * bdy - ady * bdx) / (al * bl) > 1.0e-4f) {
        continue;
      }
      if (!on_line(a, b.ax, b.ay) || !on_line(a, b.bx, b.by)) {
        continue;
      }
      const int pa = find(i), pb = find(j);
      if (pa != pb) {
        parent[size_t(pa)] = pb;
      }
    }
  }
  std::vector<char> drop(segs.size(), 0);
  std::vector<SketchRgSeg> extra;
  for (int root = 0; root < int(lines.size()); root++) {
    if (find(root) != root) {
      continue;
    }
    std::vector<int> group;
    for (int i = 0; i < int(lines.size()); i++) {
      if (find(i) == root) {
        group.push_back(i);
      }
    }
    if (group.size() < 2) {
      continue;
    }
    const Item &axis = lines[size_t(group[0])];
    const float dx = axis.bx - axis.ax, dy = axis.by - axis.ay;
    const float len = std::hypot(dx, dy);
    const float ux = dx / len, uy = dy / len;
    auto scalar = [&](float x, float y) { return (x - axis.ax) * ux + (y - axis.ay) * uy; };
    struct Cov {
      float s0, s1;
      int item;
    };
    std::vector<Cov> cov;
    std::vector<float> cuts;
    for (const int id : group) {
      const Item &it = lines[size_t(id)];
      float s0 = scalar(it.ax, it.ay), s1 = scalar(it.bx, it.by);
      if (s1 < s0) {
        std::swap(s0, s1);
      }
      if (s1 - s0 <= tol) {
        continue;
      }
      cov.push_back({s0, s1, id});
      cuts.push_back(s0);
      cuts.push_back(s1);
      drop[size_t(it.index)] = 1;
    }
    std::sort(cuts.begin(), cuts.end());
    std::vector<float> uniq;
    for (const float s : cuts) {
      if (uniq.empty() || s - uniq.back() > tol * 0.25f) {
        uniq.push_back(s);
      }
    }
    for (int k = 0; k + 1 < int(uniq.size()); k++) {
      const float s0 = uniq[size_t(k)], s1 = uniq[size_t(k + 1)];
      if (s1 - s0 <= tol) {
        continue;
      }
      const float mid = 0.5f * (s0 + s1);
      int src = -1;
      for (const Cov &c : cov) {
        if (mid >= c.s0 - tol && mid <= c.s1 + tol) {
          src = c.item;
          break;
        }
      }
      if (src < 0) {
        continue;
      }
      const Item &it = lines[size_t(src)];
      const float sa = scalar(it.ax, it.ay), sb = scalar(it.bx, it.by);
      const float span = sb - sa;
      if (std::fabs(span) <= 1.0e-12f) {
        continue;
      }
      SketchRgSeg seg;
      seg.curve = it.curve;
      seg.t0 = it.t0 + (it.t1 - it.t0) * ((s0 - sa) / span);
      seg.t1 = it.t0 + (it.t1 - it.t0) * ((s1 - sa) / span);
      extra.push_back(seg);
    }
  }
  if (extra.empty()) {
    return;
  }
  std::vector<SketchRgSeg> kept;
  kept.reserve(segs.size());
  for (int i = 0; i < int(segs.size()); i++) {
    if (!drop[size_t(i)]) {
      kept.push_back(segs[size_t(i)]);
    }
  }
  kept.insert(kept.end(), extra.begin(), extra.end());
  segs.swap(kept);
}

SketchRegions *BKE_sketch_regions_new(const Sketch *sk)
{
  if (sk == nullptr || sk->entities == nullptr || sk->points == nullptr) {
    return nullptr;
  }
  const float tol = sketch_region_tol(sk);
  std::vector<SketchRgCurve> curves;
  for (int i = 0; i < sk->entities_num; i++) {
    /* A fill on the current plane takes only curves that lie in it. Height belongs to another plane. */
    if (!sketch_entity_z_near(sk, i, 0.0f, tol)) {
      continue;
    }
    SketchRgCurve c;
    if (sketch_region_build_curve(sk, i, c)) {
      curves.push_back(std::move(c));
    }
  }
  if (curves.empty()) {
    return nullptr;
  }
  const int cn = int(curves.size());
  std::vector<double2> box_lo(static_cast<size_t>(cn)), box_hi(static_cast<size_t>(cn));
  for (int i = 0; i < cn; i++) {
    BKE_sketch_curve_bounds(curves[size_t(i)].curve, box_lo[size_t(i)], box_hi[size_t(i)]);
  }
  /* Where each curve is broken: where it meets another curve or itself, and where a free end of
   * any curve lands on it. As curve parameters. */
  std::vector<std::vector<double>> splits(static_cast<size_t>(cn));
  Vector<SketchCurveHit> hits;
  for (int i = 0; i < cn; i++) {
    const SketchCurve &a = curves[size_t(i)].curve;
    for (int j = i + 1; j < cn; j++) {
      const double2 &l0 = box_lo[size_t(i)], &h0 = box_hi[size_t(i)];
      const double2 &l1 = box_lo[size_t(j)], &h1 = box_hi[size_t(j)];
      if (l0.x > h1.x + tol || l1.x > h0.x + tol || l0.y > h1.y + tol || l1.y > h0.y + tol) {
        continue;
      }
      BKE_sketch_curve_intersect(a, curves[size_t(j)].curve, tol, 0, hits);
      for (const SketchCurveHit &h : hits) {
        splits[size_t(i)].push_back(h.ta);
        splits[size_t(j)].push_back(h.tb);
      }
    }
    BKE_sketch_curve_self_intersect(a, tol, hits);
    for (const SketchCurveHit &h : hits) {
      splits[size_t(i)].push_back(h.ta);
      splits[size_t(i)].push_back(h.tb);
    }
    float ends[2][2];
    const int ends_num = sketch_region_ends(curves[size_t(i)], ends);
    for (int j = 0; j < cn; j++) {
      for (int k = 0; k < ends_num; k++) {
        double t = 0.0;
        const double2 p(ends[k][0], ends[k][1]);
        if (BKE_sketch_curve_closest(curves[size_t(j)].curve, p, false, &t) <= tol) {
          splits[size_t(j)].push_back(t);
        }
      }
    }
  }

  std::vector<SketchRgSeg> segs;
  std::vector<float> vx;
  std::vector<float> vy;
  /* Loops that bound a face (counter-clockwise) and loops that run around the outside of a
   * connected group of curves (clockwise). The second are holes of the face they lie in. */
  std::vector<SketchRgLoop> faces;
  std::vector<SketchRgLoop> rims;
  int lone = 0;
  auto add_disk = [&](const SketchRgCurve &c, bool with_rim) {
    const float t0 = float(c.curve.t0), t1 = float(c.curve.t0 + c.curve.period);
    SketchRgLoop face;
    face.spans.push_back({c.entity, t0, t1});
    face.comp = -2 - lone;
    face.area = sketch_loop_area(sk, face.spans);
    if (face.area < 0.0) {
      /* A clockwise closed spline: run it the other way. */
      face.spans[0] = {c.entity, t1, t0};
      face.area = -face.area;
    }
    sketch_loop_split_whole(c, face.spans);
    if (with_rim) {
      SketchRgLoop rim;
      rim.spans.push_back({c.entity, face.spans.back().t1, face.spans[0].t0});
      sketch_loop_split_whole(c, rim.spans);
      rim.comp = face.comp;
      rim.area = -face.area;
      rims.push_back(std::move(rim));
    }
    faces.push_back(std::move(face));
    lone++;
  };
  for (int i = 0; i < cn; i++) {
    const SketchRgCurve &c = curves[size_t(i)];
    const double len = std::max(c.curve.length, 1.0e-12);
    const double merge = double(tol) / len;
    /* Breaks as fractions of the drawn span. */
    std::vector<double> fr;
    for (const double t : splits[size_t(i)]) {
      double f = c.curve.span_frac(t);
      if (f < -merge || f > 1.0 + merge) {
        continue;
      }
      f = std::clamp(f, 0.0, 1.0);
      if (c.full && f >= 1.0 - merge) {
        f = 0.0;
      }
      fr.push_back(f);
    }
    if (!c.full) {
      fr.push_back(0.0);
      fr.push_back(1.0);
    }
    std::sort(fr.begin(), fr.end());
    std::vector<double> uniq;
    for (const double f : fr) {
      if (uniq.empty() || f - uniq.back() > merge) {
        uniq.push_back(f);
      }
    }
    if (c.full) {
      if (uniq.size() > 1 && uniq.front() + 1.0 - uniq.back() <= merge) {
        uniq.pop_back();
      }
      if (uniq.size() < 2) {
        add_disk(c, true);
        continue;
      }
      uniq.push_back(uniq.front() + 1.0);
    }
    for (int k = 0; k + 1 < int(uniq.size()); k++) {
      const double f0 = uniq[size_t(k)], f1 = uniq[size_t(k + 1)];
      if ((f1 - f0) * len <= double(tol)) {
        continue;
      }
      SketchRgSeg seg;
      seg.curve = i;
      seg.t0 = float(c.curve.at_frac(f0));
      seg.t1 = float(c.curve.at_frac(f1));
      float x0, y0, x1, y1;
      sketch_region_eval(c, seg.t0, x0, y0);
      sketch_region_eval(c, seg.t1, x1, y1);
      segs.push_back(seg);
      sketch_region_weld(vx, vy, x0, y0, tol);
      sketch_region_weld(vx, vy, x1, y1, tol);
    }
  }
  sketch_region_merge_collinear(curves, segs, tol);

  std::vector<SketchRgHE> hes;
  hes.reserve(segs.size() * 2);
  for (const SketchRgSeg &seg : segs) {
    const SketchRgCurve &c = curves[size_t(seg.curve)];
    float x0, y0, x1, y1;
    sketch_region_eval(c, seg.t0, x0, y0);
    sketch_region_eval(c, seg.t1, x1, y1);
    const int v0 = sketch_region_weld(vx, vy, x0, y0, tol);
    const int v1 = sketch_region_weld(vx, vy, x1, y1, tol);
    if (v0 == v1) {
      continue;
    }
    const int base = int(hes.size());
    SketchRgHE fwd;
    fwd.from = v0;
    fwd.to = v1;
    fwd.curve = seg.curve;
    fwd.t_from = seg.t0;
    fwd.t_to = seg.t1;
    fwd.twin = base + 1;
    SketchRgHE rev = fwd;
    rev.from = v1;
    rev.to = v0;
    rev.t_from = seg.t1;
    rev.t_to = seg.t0;
    rev.twin = base;
    hes.push_back(fwd);
    hes.push_back(rev);
  }
  /* Connected groups of curves: a rim is never a hole of a face of its own group. */
  std::vector<int> group(vx.size());
  for (int i = 0; i < int(group.size()); i++) {
    group[size_t(i)] = i;
  }
  auto find = [&](int v) {
    while (group[size_t(v)] != v) {
      group[size_t(v)] = group[size_t(group[size_t(v)])];
      v = group[size_t(v)];
    }
    return v;
  };
  for (const SketchRgHE &he : hes) {
    const int a = find(he.from);
    const int b = find(he.to);
    if (a != b) {
      group[size_t(a)] = b;
    }
  }
  const float scale = tol * 1.0e5f;
  std::vector<std::vector<int>> around(vx.size());
  for (int i = 0; i < int(hes.size()); i++) {
    SketchRgHE &he = hes[size_t(i)];
    const SketchCurve &c = curves[size_t(he.curve)].curve;
    /* Leaving direction, and how the curve bends from it, to order curves leaving one vertex
     * along the same tangent. */
    const double dir = (he.t_to >= he.t_from) ? 1.0 : -1.0;
    const double2 tg = c.tangent(he.t_from) * dir;
    const double bend = std::atan(c.curvature(he.t_from) * dir * double(scale)) / (0.5 * 3.14159265358979);
    he.sort_key = float(std::atan2(tg.y, tg.x) + bend * 1.0e-3);
    around[size_t(he.from)].push_back(i);
  }
  for (std::vector<int> &slot : around) {
    std::sort(slot.begin(), slot.end(), [&](int a, int b) {
      return hes[size_t(a)].sort_key < hes[size_t(b)].sort_key;
    });
  }

  for (int start = 0; start < int(hes.size()); start++) {
    if (hes[size_t(start)].used) {
      continue;
    }
    std::vector<int> loop;
    int cur = start;
    bool closed = false;
    for (int guard = 0; guard < int(hes.size()) + 2; guard++) {
      if (hes[size_t(cur)].used && cur != start) {
        break;
      }
      hes[size_t(cur)].used = true;
      loop.push_back(cur);
      const int v = hes[size_t(cur)].to;
      const std::vector<int> &slot = around[size_t(v)];
      if (slot.empty()) {
        break;
      }
      const int twin = hes[size_t(cur)].twin;
      int at = -1;
      for (int k = 0; k < int(slot.size()); k++) {
        if (slot[size_t(k)] == twin) {
          at = k;
          break;
        }
      }
      if (at < 0) {
        break;
      }
      const int next = slot[size_t((at - 1 + int(slot.size())) % int(slot.size()))];
      if (next == start) {
        closed = true;
        break;
      }
      cur = next;
    }
    if (!closed || loop.empty()) {
      continue;
    }
    SketchRgLoop found;
    found.comp = find(hes[size_t(loop[0])].from);
    for (int id : loop) {
      const SketchRgHE &he = hes[size_t(id)];
      found.spans.push_back({curves[size_t(he.curve)].entity, he.t_from, he.t_to});
    }
    found.area = sketch_loop_area(sk, found.spans);
    if (std::fabs(found.area) <= double(tol) * double(tol)) {
      continue;
    }
    sketch_loop_join_circle(sk, found.spans);
    if (found.area > 0.0) {
      faces.push_back(std::move(found));
    }
    else {
      rims.push_back(std::move(found));
    }
  }

  /* A closed curve split only by curves that touch it is still a disk. If the walk missed it,
   * keep the disk. */
  for (const SketchRgCurve &c : curves) {
    if (!c.full) {
      continue;
    }
    float ix = 0.0f, iy = 0.0f;
    if (!sketch_region_inside_of(c, ix, iy)) {
      continue;
    }
    bool covered = false;
    for (const SketchRgLoop &face : faces) {
      if (sketch_loop_contains(sk, face.spans, ix, iy)) {
        covered = true;
        break;
      }
    }
    if (!covered) {
      add_disk(c, false);
    }
  }
  return sketch_regions_assemble(sk, faces, rims);
}

void BKE_sketch_regions_free(SketchRegions *regions)
{
  if (regions == nullptr) {
    return;
  }
  MEM_SAFE_FREE(regions->region_loops);
  MEM_SAFE_FREE(regions->loop_spans);
  MEM_SAFE_FREE(regions->spans);
  MEM_SAFE_FREE(regions->region_basis);
  MEM_freeN(regions);
}

static bool sketch_region_ok(const SketchRegions *regions, int region)
{
  return regions != nullptr && region >= 0 && region < regions->region_num;
}

static std::vector<SketchRegionSpan> sketch_regions_loop(const SketchRegions *regions, int loop)
{
  std::vector<SketchRegionSpan> spans;
  if (regions == nullptr || loop < 0 || loop >= regions->loop_num) {
    return spans;
  }
  for (int i = regions->loop_spans[loop]; i < regions->loop_spans[loop + 1]; i++) {
    spans.push_back(regions->spans[i]);
  }
  return spans;
}

static void sketch_point_co3(const Sketch *sk, int index, float r_co[3])
{
  const SketchPoint &p = sk->points[index];
  r_co[0] = p.co[0];
  r_co[1] = p.co[1];
  r_co[2] = sketch_point_z(p);
}

/** Sketch-local point of entity `ent` at parameter `t`. Lines use 0..1 between their ends. */
static bool sketch_entity_point_3d(const Sketch *sk, int ent, float t, float r_co[3])
{
  if (sk == nullptr || ent < 0 || ent >= sk->entities_num) {
    return false;
  }
  const SketchEntity &e = sk->entities[ent];
  if (e.type == SKETCH_ENT_LINE && e.p0 >= 0 && e.p1 >= 0 && e.p0 < sk->points_num &&
      e.p1 < sk->points_num)
  {
    float a[3], b[3];
    sketch_point_co3(sk, e.p0, a);
    sketch_point_co3(sk, e.p1, b);
    r_co[0] = a[0] + (b[0] - a[0]) * t;
    r_co[1] = a[1] + (b[1] - a[1]) * t;
    r_co[2] = a[2] + (b[2] - a[2]) * t;
    return true;
  }
  SketchCurve curve;
  if (!BKE_sketch_curve_build(sk, ent, curve)) {
    return false;
  }
  const double2 p = curve.eval(double(t));
  r_co[0] = float(p.x);
  r_co[1] = float(p.y);
  r_co[2] = 0.0f;
  if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC) && e.p0 >= 0 &&
      e.p0 < sk->points_num)
  {
    r_co[2] = sketch_point_z(sk->points[e.p0]);
  }
  else if (e.type == SKETCH_ENT_SPLINE && e.p1 >= 2 && sk->extra_pts != nullptr && e.p0 >= 0) {
    SketchCurve zc = curve;
    const int n = e.p1;
    for (int i = 0; i < zc.cp.size(); i++) {
      const int src = sk->extra_pts[e.p0 + (i % n)];
      const float z = (src >= 0 && src < sk->points_num) ? sketch_point_z(sk->points[src]) : 0.0f;
      zc.cp[i] = double2(double(z), 0.0);
    }
    zc.update();
    r_co[2] = float(zc.eval(double(t)).x);
  }
  return true;
}

static bool sketch_mat_is_identity(const float m[4][4])
{
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      const float want = (i == j) ? 1.0f : 0.0f;
      if (std::fabs(m[i][j] - want) > 1.0e-5f) {
        return false;
      }
    }
  }
  return true;
}

static int sketch_loop_owner(const SketchRegions *regions, int loop)
{
  if (regions == nullptr) {
    return -1;
  }
  for (int r = 0; r < regions->region_num; r++) {
    if (loop >= regions->region_loops[r] && loop < regions->region_loops[r + 1]) {
      return r;
    }
  }
  return -1;
}

void BKE_sketch_region_basis(const SketchRegions *regions, int region, float r_mat[4][4])
{
  if (regions != nullptr && regions->region_basis != nullptr && region >= 0 &&
      region < regions->region_num)
  {
    copy_m4_m4(r_mat, regions->region_basis[region]);
    return;
  }
  unit_m4(r_mat);
}

bool BKE_sketch_region_on_sketch_plane(const SketchRegions *regions, int region)
{
  float mat[4][4];
  BKE_sketch_region_basis(regions, region, mat);
  const float *n = mat[2];
  if (std::fabs(n[0]) > 1.0e-4f || std::fabs(n[1]) > 1.0e-4f || std::fabs(n[2] - 1.0f) > 1.0e-4f) {
    return false;
  }
  return std::fabs(mat[3][0] * n[0] + mat[3][1] * n[1] + mat[3][2] * n[2]) <= 1.0e-4f;
}

bool BKE_sketch_region_same_plane(const SketchRegions *regions, int a, int b)
{
  float ma[4][4], mb[4][4];
  BKE_sketch_region_basis(regions, a, ma);
  BKE_sketch_region_basis(regions, b, mb);
  float na[3], nb[3];
  copy_v3_v3(na, ma[2]);
  copy_v3_v3(nb, mb[2]);
  if (normalize_v3(na) < 1.0e-8f || normalize_v3(nb) < 1.0e-8f) {
    return false;
  }
  if (std::fabs(dot_v3v3(na, nb)) < 0.9999f) {
    return false;
  }
  float d[3];
  sub_v3_v3v3(d, ma[3], mb[3]);
  return std::fabs(dot_v3v3(d, nb)) <= 1.0e-4f;
}

/**
 * Boundary of `loop` in that region's plane. Identity frames stay in sketch XY, which is what
 * the region graph traced. Any other frame maps each sample through the plane first.
 */
static std::vector<float> sketch_region_loop_poly(const Sketch *sk,
                                                  const SketchRegions *regions,
                                                  int loop,
                                                  Vector<int> *r_span_starts = nullptr)
{
  const std::vector<SketchRegionSpan> spans = sketch_regions_loop(regions, loop);
  float mat[4][4];
  BKE_sketch_region_basis(regions, sketch_loop_owner(regions, loop), mat);
  if (sketch_mat_is_identity(mat)) {
    return sketch_loop_poly(sk, spans, r_span_starts);
  }
  float inv[4][4];
  if (!invert_m4_m4(inv, mat)) {
    return sketch_loop_poly(sk, spans, r_span_starts);
  }
  std::vector<float> poly;
  for (const SketchRegionSpan &span : spans) {
    if (r_span_starts != nullptr) {
      r_span_starts->append(int(poly.size() / 2));
    }
    SketchRgCurve c;
    int steps = 1;
    if (sketch_region_build_curve(sk, span.entity, c)) {
      if (c.curve.type == SKETCH_CURVE_CIRCLE || c.curve.type == SKETCH_CURVE_ELLIPSE) {
        steps = std::clamp(int(std::ceil(std::fabs(span.t1 - span.t0) / 0.08f)), 2, 256);
      }
      else if (c.curve.type == SKETCH_CURVE_SPLINE) {
        const double share = std::fabs(span.t1 - span.t0) /
                             std::max(std::fabs(c.curve.t1 - c.curve.t0), 1.0e-12);
        steps = std::clamp(int(std::ceil(share * double(c.curve.pieces.size()) * 16.0)), 2, 512);
      }
    }
    for (int s = 0; s < steps; s++) {
      const float t = span.t0 + (span.t1 - span.t0) * (float(s) / float(steps));
      float co[3];
      if (!sketch_entity_point_3d(sk, span.entity, t, co)) {
        continue;
      }
      mul_m4_v3(inv, co);
      if ((r_span_starts == nullptr || s > 0) && poly.size() >= 2 &&
          std::hypot(poly[poly.size() - 2] - co[0], poly.back() - co[1]) <= 1.0e-7f)
      {
        continue;
      }
      poly.push_back(co[0]);
      poly.push_back(co[1]);
    }
  }
  return poly;
}

static bool sketch_region_contains_co(const Sketch *sk,
                                      const SketchRegions *regions,
                                      int region,
                                      float x,
                                      float y,
                                      float z)
{
  if (sk == nullptr || !sketch_region_ok(regions, region)) {
    return false;
  }
  float mat[4][4];
  BKE_sketch_region_basis(regions, region, mat);
  float qx = x, qy = y;
  const float tol = sketch_region_tol(sk);
  if (sketch_mat_is_identity(mat)) {
    if (std::fabs(z) > tol) {
      return false;
    }
  }
  else {
    float inv[4][4];
    if (!invert_m4_m4(inv, mat)) {
      return false;
    }
    float p[3] = {x, y, z};
    mul_m4_v3(inv, p);
    if (std::fabs(p[2]) > tol) {
      return false;
    }
    qx = p[0];
    qy = p[1];
  }
  const int first = regions->region_loops[region];
  const int last = regions->region_loops[region + 1];
  if (first >= last) {
    return false;
  }
  if (!sketch_poly_contains(sketch_region_loop_poly(sk, regions, first), qx, qy)) {
    return false;
  }
  for (int loop = first + 1; loop < last; loop++) {
    if (sketch_poly_contains(sketch_region_loop_poly(sk, regions, loop), qx, qy)) {
      return false;
    }
  }
  return true;
}

int BKE_sketch_region_loop_sample(const Sketch *sk,
                                  const SketchRegions *regions,
                                  int loop,
                                  float (*xy)[2],
                                  int capacity)
{
  if (sk == nullptr || regions == nullptr || xy == nullptr || capacity < 3 || loop < 0 ||
      loop >= regions->loop_num)
  {
    return 0;
  }
  const std::vector<float> poly = sketch_region_loop_poly(sk, regions, loop);
  const int count = int(poly.size() / 2);
  /* Thin out evenly instead of cutting off the end of the loop. */
  const int n = std::min(count, capacity);
  for (int i = 0; i < n; i++) {
    const int src = (count <= capacity) ? i : int(int64_t(i) * count / capacity);
    xy[i][0] = poly[size_t(src) * 2];
    xy[i][1] = poly[size_t(src) * 2 + 1];
  }
  return n;
}

bool BKE_sketch_region_loop_sample_spans(const Sketch *sk,
                                         const SketchRegions *regions,
                                         const int loop,
                                         Vector<float> &r_xy,
                                         Vector<int> &r_span_starts)
{
  r_xy.clear();
  r_span_starts.clear();
  if (sk == nullptr || regions == nullptr || loop < 0 || loop >= regions->loop_num) {
    return false;
  }
  const std::vector<SketchRegionSpan> spans = sketch_regions_loop(regions, loop);
  const std::vector<float> poly = sketch_region_loop_poly(sk, regions, loop, &r_span_starts);
  if (poly.size() < 6 || r_span_starts.size() != spans.size()) {
    r_span_starts.clear();
    return false;
  }
  r_xy.extend(Span<float>(poly.data(), poly.size()));
  return true;
}

int BKE_sketch_region_sample(const Sketch *sk,
                             const SketchRegions *regions,
                             int region,
                             float (*xy)[2],
                             int capacity)
{
  if (!sketch_region_ok(regions, region)) {
    return 0;
  }
  return BKE_sketch_region_loop_sample(sk, regions, regions->region_loops[region], xy, capacity);
}

bool BKE_sketch_region_contains(const Sketch *sk,
                                const SketchRegions *regions,
                                int region,
                                float x,
                                float y)
{
  return sketch_region_contains_co(sk, regions, region, x, y, 0.0f);
}

float BKE_sketch_region_area(const Sketch *sk, const SketchRegions *regions, int region)
{
  if (sk == nullptr || !sketch_region_ok(regions, region)) {
    return 0.0f;
  }
  double area = 0.0;
  for (int loop = regions->region_loops[region]; loop < regions->region_loops[region + 1]; loop++) {
    area += sketch_poly_area(sketch_region_loop_poly(sk, regions, loop));
  }
  return float(area);
}

int BKE_sketch_region_at_3d(const Sketch *sk, const SketchRegions *regions, float x, float y, float z)
{
  if (sk == nullptr || regions == nullptr) {
    return -1;
  }
  int found = -1;
  float best = 1.0e30f;
  for (int i = 0; i < regions->region_num; i++) {
    if (!sketch_region_contains_co(sk, regions, i, x, y, z)) {
      continue;
    }
    /* With holes cut out faces do not overlap. Should they, the smallest wins. */
    const float area = std::fabs(BKE_sketch_region_area(sk, regions, i));
    if (area < best) {
      best = area;
      found = i;
    }
  }
  return found;
}

int BKE_sketch_region_at(const Sketch *sk, const SketchRegions *regions, float x, float y)
{
  return BKE_sketch_region_at_3d(sk, regions, x, y, 0.0f);
}

bool BKE_sketch_region_inside_point(const Sketch *sk,
                                    const SketchRegions *regions,
                                    int region,
                                    float r_xy[2])
{
  if (sk == nullptr || !sketch_region_ok(regions, region)) {
    return false;
  }
  std::vector<std::vector<float>> polys;
  float lo = 1.0e30f, hi = -1.0e30f;
  for (int loop = regions->region_loops[region]; loop < regions->region_loops[region + 1]; loop++) {
    polys.push_back(sketch_region_loop_poly(sk, regions, loop));
    for (size_t i = 1; i < polys.back().size(); i += 2) {
      lo = std::min(lo, polys.back()[i]);
      hi = std::max(hi, polys.back()[i]);
    }
  }
  if (!(hi > lo)) {
    return false;
  }
  /* The middle of the widest run inside the region, over a few rows. */
  static const float rows[] = {0.5f, 0.37f, 0.63f, 0.25f, 0.75f, 0.44f, 0.56f, 0.12f, 0.88f};
  float best = 0.0f;
  bool any = false;
  for (const float f : rows) {
    const float y = lo + (hi - lo) * f;
    std::vector<float> xs;
    for (const std::vector<float> &poly : polys) {
      const int n = int(poly.size() / 2);
      for (int i = 0, j = n - 1; i < n; j = i++) {
        const float yi = poly[size_t(i) * 2 + 1];
        const float yj = poly[size_t(j) * 2 + 1];
        if ((yi > y) == (yj > y)) {
          continue;
        }
        const float xi = poly[size_t(i) * 2];
        const float xj = poly[size_t(j) * 2];
        xs.push_back(xi + (xj - xi) * (y - yi) / (yj - yi));
      }
    }
    std::sort(xs.begin(), xs.end());
    for (size_t k = 0; k + 1 < xs.size(); k++) {
      const float width = xs[k + 1] - xs[k];
      const float mid = 0.5f * (xs[k] + xs[k + 1]);
      const bool inside = !polys.empty() && sketch_poly_contains(polys[0], mid, y);
      bool in_hole = false;
      for (size_t h = 1; inside && h < polys.size(); h++) {
        in_hole |= sketch_poly_contains(polys[h], mid, y);
      }
      if (width > best && inside && !in_hole) {
        best = width;
        r_xy[0] = mid;
        r_xy[1] = y;
        any = true;
      }
    }
  }
  return any;
}

/** Concatenate `src` onto `dst`. Span entities are remapped. Every region of `src` gets `mat`. */
static SketchRegions *sketch_regions_cat(SketchRegions *dst,
                                         SketchRegions *src,
                                         const float mat[4][4],
                                         const std::vector<int> &map)
{
  if (src == nullptr) {
    return dst;
  }
  const int src_spans = (src->loop_num >= 0 && src->loop_spans != nullptr) ? src->loop_spans[src->loop_num] : 0;
  for (int i = 0; i < src_spans; i++) {
    const int ent = src->spans[i].entity;
    if (ent >= 0 && ent < int(map.size())) {
      src->spans[i].entity = map[size_t(ent)];
    }
  }
  for (int r = 0; r < src->region_num && src->region_basis != nullptr; r++) {
    copy_m4_m4(src->region_basis[r], mat);
  }
  if (dst == nullptr) {
    return src;
  }
  const int rn = dst->region_num + src->region_num;
  const int ln = dst->loop_num + src->loop_num;
  const int dst_spans = dst->loop_spans[dst->loop_num];
  const int sn = dst_spans + src_spans;
  SketchRegions *out = MEM_callocN<SketchRegions>(__func__);
  out->region_num = rn;
  out->loop_num = ln;
  out->region_loops = MEM_calloc_arrayN<int>(size_t(rn) + 1, __func__);
  out->loop_spans = MEM_calloc_arrayN<int>(size_t(ln) + 1, __func__);
  out->spans = MEM_calloc_arrayN<SketchRegionSpan>(size_t(std::max(sn, 1)), __func__);
  out->region_basis = static_cast<float(*)[4][4]>(
      MEM_callocN(sizeof(float[4][4]) * size_t(rn), __func__));
  for (int r = 0; r < dst->region_num; r++) {
    out->region_loops[r] = dst->region_loops[r];
    if (dst->region_basis != nullptr) {
      copy_m4_m4(out->region_basis[r], dst->region_basis[r]);
    }
    else {
      unit_m4(out->region_basis[r]);
    }
  }
  for (int r = 0; r < src->region_num; r++) {
    out->region_loops[dst->region_num + r] = dst->loop_num + src->region_loops[r];
    copy_m4_m4(out->region_basis[dst->region_num + r], src->region_basis[r]);
  }
  out->region_loops[rn] = ln;
  for (int l = 0; l <= dst->loop_num; l++) {
    out->loop_spans[l] = dst->loop_spans[l];
  }
  for (int l = 0; l <= src->loop_num; l++) {
    out->loop_spans[dst->loop_num + l] = dst_spans + src->loop_spans[l];
  }
  if (dst_spans > 0) {
    std::copy_n(dst->spans, dst_spans, out->spans);
  }
  if (src_spans > 0) {
    std::copy_n(src->spans, src_spans, out->spans + dst_spans);
  }
  BKE_sketch_regions_free(dst);
  BKE_sketch_regions_free(src);
  return out;
}

SketchRegions *BKE_sketch_regions_planar(const Sketch *sk)
{
  if (sk == nullptr || sk->entities == nullptr || sk->points == nullptr) {
    return nullptr;
  }
  const float tol = sketch_region_tol(sk);
  struct FillPlane {
    float mat[4][4];
    float inv[4][4];
    float origin[3];
    float normal[3];
    /** Current sketch plane, so its regions stay first. */
    bool current = false;
  };
  std::vector<FillPlane> planes;
  auto add_plane = [&](const float origin_in[3], const float normal_in[3]) {
    float n[3];
    copy_v3_v3(n, normal_in);
    if (normalize_v3(n) < 1.0e-8f) {
      return;
    }
    if (n[2] < -1.0e-6f || (std::fabs(n[2]) <= 1.0e-6f && n[1] < -1.0e-6f) ||
        (std::fabs(n[2]) <= 1.0e-6f && std::fabs(n[1]) <= 1.0e-6f && n[0] < 0.0f))
    {
      negate_v3(n);
    }
    float origin[3];
    copy_v3_v3(origin, origin_in);
    if (std::fabs(n[0]) < 1.0e-4f && std::fabs(n[1]) < 1.0e-4f) {
      /* Parallel to the sketch plane: keep sketch XY, only the height changes. */
      origin[0] = 0.0f;
      origin[1] = 0.0f;
      origin[2] = dot_v3v3(origin_in, n);
      n[0] = n[1] = 0.0f;
      n[2] = 1.0f;
    }
    for (const FillPlane &have : planes) {
      if (std::fabs(dot_v3v3(n, have.normal)) < 0.9999f) {
        continue;
      }
      float d[3];
      sub_v3_v3v3(d, origin, have.origin);
      if (std::fabs(dot_v3v3(d, have.normal)) <= tol) {
        return;
      }
    }
    FillPlane pl;
    unit_m4(pl.mat);
    if (std::fabs(n[0]) < 1.0e-4f && std::fabs(n[1]) < 1.0e-4f) {
      copy_v3_v3(pl.mat[3], origin);
    }
    else {
      float x_axis[3] = {1.0f, 0.0f, 0.0f};
      madd_v3_v3fl(x_axis, n, -dot_v3v3(x_axis, n));
      if (normalize_v3(x_axis) < 1.0e-4f) {
        x_axis[0] = 0.0f;
        x_axis[1] = 1.0f;
        x_axis[2] = 0.0f;
        madd_v3_v3fl(x_axis, n, -dot_v3v3(x_axis, n));
        normalize_v3(x_axis);
      }
      float y_axis[3];
      cross_v3_v3v3(y_axis, n, x_axis);
      normalize_v3(y_axis);
      copy_v3_v3(pl.mat[0], x_axis);
      copy_v3_v3(pl.mat[1], y_axis);
      copy_v3_v3(pl.mat[2], n);
      copy_v3_v3(pl.mat[3], origin);
    }
    if (!invert_m4_m4(pl.inv, pl.mat)) {
      return;
    }
    copy_v3_v3(pl.origin, pl.mat[3]);
    copy_v3_v3(pl.normal, pl.mat[2]);
    pl.current = std::fabs(pl.normal[2] - 1.0f) < 1.0e-4f && std::fabs(pl.origin[2]) <= tol &&
                 std::fabs(pl.normal[0]) < 1.0e-4f && std::fabs(pl.normal[1]) < 1.0e-4f;
    planes.push_back(pl);
  };
  auto on_plane = [&](const FillPlane &pl, const float co[3]) {
    float d[3];
    sub_v3_v3v3(d, co, pl.origin);
    return std::fabs(dot_v3v3(d, pl.normal)) <= tol;
  };

  std::vector<char> excluded(size_t(sk->entities_num), 0);
  struct Line3 {
    int ent;
    int va, vb;
    float a[3], b[3];
  };
  std::vector<Line3> lines;
  std::vector<float> vx, vy, vz;
  auto weld3 = [&](const float co[3]) {
    for (int i = 0; i < int(vx.size()); i++) {
      if (std::hypot(vx[size_t(i)] - co[0], vy[size_t(i)] - co[1]) <= tol &&
          std::fabs(vz[size_t(i)] - co[2]) <= tol)
      {
        return i;
      }
    }
    vx.push_back(co[0]);
    vy.push_back(co[1]);
    vz.push_back(co[2]);
    return int(vx.size()) - 1;
  };

  for (int ent = 0; ent < sk->entities_num; ent++) {
    const SketchEntity &e = sk->entities[ent];
    if (e.flag & (SKETCH_ENT_CONSTRUCTION | SKETCH_ENT_HIDDEN)) {
      excluded[size_t(ent)] = 1;
      continue;
    }
    if (e.type == SKETCH_ENT_LINE && e.p0 >= 0 && e.p1 >= 0 && e.p0 < sk->points_num &&
        e.p1 < sk->points_num)
    {
      Line3 ln;
      ln.ent = ent;
      sketch_point_co3(sk, e.p0, ln.a);
      sketch_point_co3(sk, e.p1, ln.b);
      if (std::hypot(ln.b[0] - ln.a[0], std::hypot(ln.b[1] - ln.a[1], ln.b[2] - ln.a[2])) <= tol) {
        continue;
      }
      ln.va = weld3(ln.a);
      ln.vb = weld3(ln.b);
      lines.push_back(ln);
      continue;
    }
    if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC)) {
      float z = 0.0f;
      bool any = false, flat = true;
      for (const int p : {e.p0, e.p1, e.p2}) {
        if (p < 0 || p >= sk->points_num) {
          continue;
        }
        const float zp = sketch_point_z(sk->points[p]);
        if (!any) {
          z = zp;
          any = true;
        }
        else if (std::fabs(zp - z) > tol) {
          flat = false;
        }
      }
      if (!any || !flat) {
        excluded[size_t(ent)] = 1;
        continue;
      }
      const float origin[3] = {0.0f, 0.0f, z};
      const float normal[3] = {0.0f, 0.0f, 1.0f};
      add_plane(origin, normal);
      continue;
    }
    if (e.type == SKETCH_ENT_SPLINE && e.p1 >= 2 && e.p0 >= 0 && sk->extra_pts != nullptr) {
      std::vector<std::array<float, 3>> pts;
      bool flat = true;
      float z0 = 0.0f;
      for (int k = 0; k < e.p1; k++) {
        if (e.p0 + k >= sk->extra_pts_num) {
          flat = false;
          break;
        }
        const int p = sk->extra_pts[e.p0 + k];
        if (p < 0 || p >= sk->points_num) {
          flat = false;
          break;
        }
        float co[3];
        sketch_point_co3(sk, p, co);
        if (pts.empty()) {
          z0 = co[2];
        }
        else if (std::fabs(co[2] - z0) > tol) {
          flat = false;
        }
        pts.push_back({co[0], co[1], co[2]});
      }
      if (pts.size() < 2) {
        excluded[size_t(ent)] = 1;
        continue;
      }
      if (flat) {
        const float origin[3] = {0.0f, 0.0f, z0};
        const float normal[3] = {0.0f, 0.0f, 1.0f};
        add_plane(origin, normal);
        continue;
      }
      bool fitted = false;
      for (int i = 0; i < int(pts.size()) && !fitted; i++) {
        for (int j = i + 1; j < int(pts.size()) && !fitted; j++) {
          for (int k = j + 1; k < int(pts.size()) && !fitted; k++) {
            float d1[3] = {pts[size_t(j)][0] - pts[size_t(i)][0],
                           pts[size_t(j)][1] - pts[size_t(i)][1],
                           pts[size_t(j)][2] - pts[size_t(i)][2]};
            float d2[3] = {pts[size_t(k)][0] - pts[size_t(i)][0],
                           pts[size_t(k)][1] - pts[size_t(i)][1],
                           pts[size_t(k)][2] - pts[size_t(i)][2]};
            float nrm[3];
            cross_v3_v3v3(nrm, d1, d2);
            if (normalize_v3(nrm) < 1.0e-6f) {
              continue;
            }
            bool all = true;
            for (const std::array<float, 3> &q : pts) {
              float d[3] = {q[0] - pts[size_t(i)][0], q[1] - pts[size_t(i)][1], q[2] - pts[size_t(i)][2]};
              if (std::fabs(dot_v3v3(d, nrm)) > tol) {
                all = false;
                break;
              }
            }
            if (!all) {
              continue;
            }
            const float origin[3] = {pts[size_t(i)][0], pts[size_t(i)][1], pts[size_t(i)][2]};
            add_plane(origin, nrm);
            fitted = true;
          }
        }
      }
      if (!fitted) {
        excluded[size_t(ent)] = 1;
      }
    }
  }
  for (int i = 0; i < int(lines.size()); i++) {
    for (int j = i + 1; j < int(lines.size()); j++) {
      const Line3 &a = lines[size_t(i)];
      const Line3 &b = lines[size_t(j)];
      const bool share = a.va == b.va || a.va == b.vb || a.vb == b.va || a.vb == b.vb;
      if (!share) {
        continue;
      }
      float da[3], db[3], nrm[3];
      sub_v3_v3v3(da, a.b, a.a);
      sub_v3_v3v3(db, b.b, b.a);
      cross_v3_v3v3(nrm, da, db);
      if (normalize_v3(nrm) < 1.0e-6f) {
        continue;
      }
      add_plane(a.a, nrm);
    }
  }

  auto curve_on = [&](int ent, const FillPlane &pl) {
    if (ent < 0 || ent >= sk->entities_num || excluded[size_t(ent)]) {
      return false;
    }
    const SketchEntity &e = sk->entities[ent];
    auto co_on = [&](int p) {
      if (p < 0 || p >= sk->points_num) {
        return false;
      }
      float co[3];
      sketch_point_co3(sk, p, co);
      return on_plane(pl, co);
    };
    if (e.type == SKETCH_ENT_LINE) {
      return co_on(e.p0) && co_on(e.p1);
    }
    if (e.type == SKETCH_ENT_SPLINE && e.p1 >= 2 && sk->extra_pts != nullptr && e.p0 >= 0) {
      for (int k = 0; k < e.p1; k++) {
        if (e.p0 + k >= sk->extra_pts_num || !co_on(sk->extra_pts[e.p0 + k])) {
          return false;
        }
      }
      return true;
    }
    if (!ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC) || e.p0 < 0) {
      return false;
    }
    /* Circles stay parallel to the sketch axes, so only a matching horizontal plane holds them. */
    if (std::fabs(pl.normal[2]) < 0.9999f) {
      return false;
    }
    float co[3];
    sketch_point_co3(sk, e.p0, co);
    if (!on_plane(pl, co)) {
      return false;
    }
    if (e.p1 >= 0 && !co_on(e.p1)) {
      return false;
    }
    if (e.p2 >= 0 && !co_on(e.p2)) {
      return false;
    }
    const float z = co[2];
    const float r = std::max(e.radius, 0.0f);
    const float ring[4][2] = {{r, 0.0f}, {-r, 0.0f}, {0.0f, r}, {0.0f, -r}};
    for (const float *dxy : ring) {
      const float sample[3] = {co[0] + dxy[0], co[1] + dxy[1], z};
      if (r > tol && !on_plane(pl, sample)) {
        return false;
      }
    }
    return true;
  };

  std::stable_sort(planes.begin(), planes.end(), [](const FillPlane &a, const FillPlane &b) {
    return int(a.current) > int(b.current);
  });

  SketchRegions *all = nullptr;
  for (const FillPlane &pl : planes) {
    std::vector<int> members;
    for (int ent = 0; ent < sk->entities_num; ent++) {
      if (curve_on(ent, pl)) {
        members.push_back(ent);
      }
    }
    if (members.size() < 1) {
      continue;
    }
    bke::SketchBuf buf;
    std::vector<int> map;
    auto put_point = [&](int src) {
      float co[3];
      sketch_point_co3(sk, src, co);
      mul_m4_v3(pl.inv, co);
      const int id = buf.add_point(co[0], co[1], 0);
      if (sk->points[src].weight != 0.0f) {
        buf.points[size_t(id)].weight = sk->points[src].weight;
      }
      return id;
    };
    for (const int ent : members) {
      const SketchEntity &e = sk->entities[ent];
      SketchEntity copy = e;
      copy.flag &= ~SKETCH_ENT_CONSTRUCTION;
      if (e.type == SKETCH_ENT_LINE) {
        copy.p0 = put_point(e.p0);
        copy.p1 = put_point(e.p1);
      }
      else if (ELEM(e.type, SKETCH_ENT_ARC, SKETCH_ENT_ELLIPSE, SKETCH_ENT_CONIC)) {
        copy.p0 = put_point(e.p0);
        copy.p1 = (e.p1 >= 0) ? put_point(e.p1) : -1;
        copy.p2 = (e.p2 >= 0) ? put_point(e.p2) : -1;
      }
      else if (e.type == SKETCH_ENT_SPLINE) {
        copy.p0 = int(buf.extra_pts.size());
        for (int k = 0; k < e.p1; k++) {
          buf.extra_pts.push_back(put_point(sk->extra_pts[e.p0 + k]));
        }
        copy.p2 = -1;
        if (e.p2 >= 0 && sk->knots != nullptr) {
          const bool cyclic = (e.flag & SKETCH_ENT_CYCLIC) != 0;
          const int order = std::max(e._pad, 2);
          const int count = cyclic ? e.p1 + 1 : e.p1 + order;
          if (e.p2 + count <= sk->knots_num) {
            copy.p2 = int(buf.knots.size());
            for (int k = 0; k < count; k++) {
              buf.knots.push_back(sk->knots[e.p2 + k]);
            }
          }
        }
      }
      else {
        continue;
      }
      buf.entities.push_back(copy);
      map.push_back(ent);
    }
    buf.sync();
    Sketch *slice = BKE_sketch_new();
    sketch_copy_buf(slice, buf);
    SketchRegions *part = BKE_sketch_regions_new(slice);
    BKE_sketch_free(slice);
    all = sketch_regions_cat(all, part, pl.mat, map);
  }
  return all;
}

/** One piece of a sketch curve between two neighboring breaks, in the way it is run. */
struct SketchRgPiece {
  SketchRegionSpan span;
  float ax = 0.0f, ay = 0.0f, bx = 0.0f, by = 0.0f;
  bool whole = false;
  bool used = false;
};

SketchRegions *BKE_sketch_regions_merge(const Sketch *sk,
                                        const SketchRegions *regions,
                                        const int *picked,
                                        int picked_num)
{
  if (sk == nullptr || regions == nullptr || picked == nullptr || picked_num <= 0) {
    return nullptr;
  }
  std::vector<int> chosen;
  for (int i = 0; i < picked_num; i++) {
    if (sketch_region_ok(regions, picked[i]) &&
        std::find(chosen.begin(), chosen.end(), picked[i]) == chosen.end())
    {
      chosen.push_back(picked[i]);
    }
  }
  if (chosen.empty()) {
    return nullptr;
  }
  std::vector<SketchRegionSpan> all;
  for (const int region : chosen) {
    for (int loop = regions->region_loops[region]; loop < regions->region_loops[region + 1]; loop++)
    {
      for (int s = regions->loop_spans[loop]; s < regions->loop_spans[loop + 1]; s++) {
        all.push_back(regions->spans[s]);
      }
    }
  }
  /* Break every curve where a chosen span starts or ends. A curve between two chosen regions is
   * then made of the same pieces run both ways, which cancel. */
  struct Breaks {
    bool circle = false;
    /** Parameter length of a whole turn of a curve that wraps (circles, ellipses, closed splines). */
    float period = 0.0f;
    std::vector<float> at;
  };
  auto wrap = [](const Breaks &b, float t) {
    if (!b.circle) {
      return t;
    }
    float w = std::fmod(t, b.period);
    return (w < 0.0f) ? w + b.period : w;
  };
  std::vector<Breaks> breaks(size_t(std::max(sk->entities_num, 0)));
  auto dist = [](const Breaks &b, float p, float q) {
    const float d = std::fabs(p - q);
    return b.circle ? std::min(d, b.period - d) : d;
  };
  for (const SketchRegionSpan &span : all) {
    if (span.entity < 0 || span.entity >= sk->entities_num) {
      return nullptr;
    }
    Breaks &b = breaks[size_t(span.entity)];
    b.period = sketch_region_period(sk, span.entity);
    b.circle = b.period > 0.0f;
    for (const float t : {span.t0, span.t1}) {
      const float w = wrap(b, t);
      bool have = false;
      for (const float h : b.at) {
        have |= dist(b, h, w) <= 1.0e-4f;
      }
      if (!have) {
        b.at.push_back(w);
      }
    }
  }
  for (Breaks &b : breaks) {
    std::sort(b.at.begin(), b.at.end());
  }
  auto nearest = [&](const Breaks &b, float t) {
    const float w = wrap(b, t);
    int best = 0;
    for (int i = 1; i < int(b.at.size()); i++) {
      if (dist(b, b.at[size_t(i)], w) < dist(b, b.at[size_t(best)], w)) {
        best = i;
      }
    }
    return best;
  };
  /* Net runs of each piece. Piece k of a curve goes from break k to break k + 1. */
  std::vector<std::vector<int>> net(breaks.size());
  for (size_t e = 0; e < breaks.size(); e++) {
    net[e].assign(breaks[e].at.size(), 0);
  }
  for (const SketchRegionSpan &span : all) {
    const Breaks &b = breaks[size_t(span.entity)];
    std::vector<int> &count = net[size_t(span.entity)];
    const int n = int(b.at.size());
    const int dir = (span.t1 >= span.t0) ? 1 : -1;
    const int k0 = nearest(b, span.t0);
    const int k1 = nearest(b, span.t1);
    if (!b.circle) {
      for (int k = std::min(k0, k1); k < std::max(k0, k1); k++) {
        count[size_t(k)] += dir;
      }
      continue;
    }
    if (n == 0) {
      continue;
    }
    /* The pieces a span of a circle covers: all of them for a whole turn. */
    const bool whole = std::fabs(span.t1 - span.t0) > b.period * (1.0f - 1.6e-4f);
    int k = k0;
    for (int step = 0; step < n; step++) {
      if (!whole && k == k1) {
        break;
      }
      if (dir > 0) {
        count[size_t(k)] += 1;
        k = (k + 1) % n;
      }
      else {
        k = (k - 1 + n) % n;
        count[size_t(k)] -= 1;
      }
    }
  }
  std::vector<SketchRgPiece> pieces;
  for (size_t e = 0; e < breaks.size(); e++) {
    const Breaks &b = breaks[e];
    const int n = int(b.at.size());
    SketchRgCurve host;
    if (n == 0 || !sketch_region_build_curve(sk, int(e), host)) {
      continue;
    }
    for (int k = 0; k < n; k++) {
      const int c = net[e][size_t(k)];
      if (c == 0 || (!b.circle && k == n - 1)) {
        continue;
      }
      const float lo = b.at[size_t(k)];
      const float hi = (k + 1 < n) ? b.at[size_t(k + 1)] : b.at[0] + b.period;
      SketchRgPiece piece;
      piece.span.entity = int(e);
      piece.span.t0 = (c > 0) ? lo : hi;
      piece.span.t1 = (c > 0) ? hi : lo;
      piece.whole = b.circle && n == 1;
      sketch_region_eval(host, piece.span.t0, piece.ax, piece.ay);
      sketch_region_eval(host, piece.span.t1, piece.bx, piece.by);
      pieces.push_back(piece);
    }
  }
  const float tol = sketch_region_tol(sk) * 20.0f;
  std::vector<SketchRgLoop> outer;
  std::vector<SketchRgLoop> holes;
  for (size_t start = 0; start < pieces.size(); start++) {
    if (pieces[start].used) {
      continue;
    }
    std::vector<SketchRegionSpan> loop;
    size_t cur = start;
    pieces[cur].used = true;
    loop.push_back(pieces[cur].span);
    bool closed = pieces[cur].whole;
    for (size_t guard = 0; guard < pieces.size() && !closed; guard++) {
      const SketchRgPiece &p = pieces[cur];
      if (loop.size() > 1 && std::hypot(p.bx - pieces[start].ax, p.by - pieces[start].ay) <= tol) {
        closed = true;
        break;
      }
      size_t next = pieces.size();
      for (size_t q = 0; q < pieces.size(); q++) {
        if (pieces[q].used || std::hypot(pieces[q].ax - p.bx, pieces[q].ay - p.by) > tol) {
          continue;
        }
        /* Go on along the same curve where it can, so a merged face keeps whole edges. */
        if (next == pieces.size() || pieces[q].span.entity == p.span.entity) {
          next = q;
        }
      }
      if (next == pieces.size()) {
        break;
      }
      cur = next;
      pieces[cur].used = true;
      loop.push_back(pieces[cur].span);
    }
    if (!closed) {
      continue;
    }
    /* Pieces of one curve that follow each other are one span again. */
    if (loop.size() > 1) {
      size_t rot = 0;
      while (rot < loop.size() &&
             loop[rot].entity == loop[(rot + loop.size() - 1) % loop.size()].entity)
      {
        rot++;
      }
      if (rot < loop.size()) {
        std::rotate(loop.begin(), loop.begin() + rot, loop.end());
      }
      std::vector<SketchRegionSpan> joined;
      for (const SketchRegionSpan &span : loop) {
        if (!joined.empty() && joined.back().entity == span.entity) {
          joined.back().t1 += span.t1 - span.t0;
          continue;
        }
        joined.push_back(span);
      }
      loop = std::move(joined);
    }
    sketch_loop_join_circle(sk, loop);
    SketchRgLoop found;
    found.spans = std::move(loop);
    found.area = sketch_loop_area(sk, found.spans);
    if (found.area > 0.0) {
      outer.push_back(std::move(found));
    }
    else if (found.area < 0.0) {
      holes.push_back(std::move(found));
    }
  }
  return sketch_regions_assemble(sk, outer, holes);
}

static std::vector<float> sketch_picks(const Sketch *sk)
{
  std::vector<float> picks;
  if (sk->region_picks != nullptr && sk->region_picks_num > 0) {
    picks.assign(sk->region_picks, sk->region_picks + size_t(sk->region_picks_num) * SKETCH_PICK_STRIDE);
  }
  return picks;
}

static void sketch_picks_set(Sketch *sk, const std::vector<float> &picks)
{
  MEM_SAFE_FREE(sk->region_picks);
  sk->region_picks_num = int(picks.size() / SKETCH_PICK_STRIDE);
  if (sk->region_picks_num > 0) {
    sk->region_picks = MEM_calloc_arrayN<float>(picks.size(), __func__);
    std::copy(picks.begin(), picks.end(), sk->region_picks);
  }
}

bool BKE_sketch_region_is_picked(const Sketch *sk, const SketchRegions *regions, int region)
{
  if (sk == nullptr || !sketch_region_ok(regions, region)) {
    return false;
  }
  for (int i = 0; i < sk->region_picks_num; i++) {
    const float *p = &sk->region_picks[size_t(i) * SKETCH_PICK_STRIDE];
    if (BKE_sketch_region_at_3d(sk, regions, p[0], p[1], p[2]) == region) {
      return true;
    }
  }
  return false;
}

void BKE_sketch_region_pick(Sketch *sk, const SketchRegions *regions, int region, int mode)
{
  if (sk == nullptr) {
    return;
  }
  std::vector<float> picks = (mode == SKETCH_PICK_SET) ? std::vector<float>() : sketch_picks(sk);
  const bool valid = sketch_region_ok(regions, region);
  const bool had = valid && mode != SKETCH_PICK_SET &&
                   BKE_sketch_region_is_picked(sk, regions, region);
  if (valid && (mode == SKETCH_PICK_REMOVE || (mode == SKETCH_PICK_TOGGLE && had))) {
    std::vector<float> kept;
    for (size_t i = 0; i + 2 < picks.size(); i += SKETCH_PICK_STRIDE) {
      if (BKE_sketch_region_at_3d(sk, regions, picks[i], picks[i + 1], picks[i + 2]) != region) {
        kept.push_back(picks[i]);
        kept.push_back(picks[i + 1]);
        kept.push_back(picks[i + 2]);
      }
    }
    picks = std::move(kept);
  }
  else if (valid && mode != SKETCH_PICK_REMOVE && !had) {
    float xy[2];
    if (BKE_sketch_region_inside_point(sk, regions, region, xy)) {
      /* `xy` is in the region's plane. The frame puts it back in sketch coordinates. */
      float mat[4][4];
      BKE_sketch_region_basis(regions, region, mat);
      float co[3] = {xy[0], xy[1], 0.0f};
      mul_m4_v3(mat, co);
      picks.push_back(co[0]);
      picks.push_back(co[1]);
      picks.push_back(co[2]);
    }
  }
  sketch_picks_set(sk, picks);
}

int BKE_sketch_region_picked(const Sketch *sk,
                             const SketchRegions *regions,
                             int *r_regions,
                             int capacity)
{
  if (sk == nullptr || regions == nullptr || r_regions == nullptr) {
    return 0;
  }
  int n = 0;
  for (int i = 0; i < sk->region_picks_num && n < capacity; i++) {
    const float *p = &sk->region_picks[size_t(i) * SKETCH_PICK_STRIDE];
    const int region = BKE_sketch_region_at_3d(sk, regions, p[0], p[1], p[2]);
    if (region < 0 || std::find(r_regions, r_regions + n, region) != r_regions + n) {
      continue;
    }
    r_regions[n++] = region;
  }
  return n;
}

void BKE_sketch_region_picks_clean(Sketch *sk, const SketchRegions *regions)
{
  if (sk == nullptr || sk->region_picks_num == 0) {
    return;
  }
  std::vector<float> kept;
  std::vector<int> seen;
  for (int i = 0; i < sk->region_picks_num; i++) {
    const float *p = &sk->region_picks[size_t(i) * SKETCH_PICK_STRIDE];
    const int region = BKE_sketch_region_at_3d(sk, regions, p[0], p[1], p[2]);
    if (region < 0 || std::find(seen.begin(), seen.end(), region) != seen.end()) {
      continue;
    }
    seen.push_back(region);
    kept.push_back(p[0]);
    kept.push_back(p[1]);
    kept.push_back(p[2]);
  }
  sketch_picks_set(sk, kept);
}

/** Rational Bezier pieces of one degree in a row, as a NURBS with Bezier knots, lifted by \a z. */
static Nurb *sketch_bezier_list_nurb(const Vector<SketchBezier> &pieces,
                                     const float basis[4][4],
                                     float z,
                                     short resolu)
{
  if (pieces.is_empty()) {
    return nullptr;
  }
  int degree = 1;
  for (const SketchBezier &bz : pieces) {
    degree = std::max(degree, bz.degree);
  }
  Vector<SketchBezier> same = pieces;
  for (SketchBezier &bz : same) {
    while (bz.degree < degree) {
      bz = BKE_sketch_bezier_elevate(bz);
    }
  }
  std::vector<SketchH> cvs;
  for (int k = 0; k < same.size(); k++) {
    const SketchBezier &bz = same[k];
    /* Keep the shared point's weight: rescale this piece's homogeneous points. */
    const double f = (k > 0 && bz.w[0] > 0.0) ? cvs.back().w / bz.w[0] : 1.0;
    for (int i = (k == 0) ? 0 : 1; i <= degree; i++) {
      float co[3] = {float(bz.p[i].x), float(bz.p[i].y), z};
      mul_m4_v3(basis, co);
      const double w = bz.w[i] * f;
      cvs.push_back({co[0] * w, co[1] * w, co[2] * w, w});
    }
  }
  Nurb *nu = MEM_callocN<Nurb>(__func__);
  nu->type = CU_NURBS;
  nu->pntsu = int(cvs.size());
  nu->pntsv = 1;
  nu->orderu = short(degree + 1);
  nu->orderv = 1;
  nu->resolu = std::max<short>(resolu, 2);
  nu->resolv = 1;
  nu->flagu = eNurbKnotFlag(CU_NURB_ENDPOINT | CU_NURB_BEZIER);
  nu->flag = CU_SMOOTH;
  nu->bp = MEM_calloc_arrayN<BPoint>(cvs.size(), __func__);
  for (int i = 0; i < nu->pntsu; i++) {
    const SketchH &h = cvs[size_t(i)];
    BPoint *bp = &nu->bp[i];
    const double w = (h.w > 0.0) ? h.w : 1.0;
    bp->vec[0] = float(h.x / w);
    bp->vec[1] = float(h.y / w);
    bp->vec[2] = float(h.z / w);
    bp->vec[3] = float(w);
    bp->weight = float(w);
    bp->radius = 1.0f;
    bp->f1 = SELECT;
  }
  BKE_nurb_knot_calc_u(nu);
  if (nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu)) {
    BKE_nurb_free(nu);
    return nullptr;
  }
  return nu;
}

Nurb *BKE_sketch_region_span_nurb(const Sketch *sk, const SketchRegionSpan *span, short resolu)
{
  if (sk == nullptr || span == nullptr || span->entity < 0 || span->entity >= sk->entities_num) {
    return nullptr;
  }
  if (resolu < 1) {
    resolu = 12;
  }
  float basis[4][4];
  copy_m4_m4(basis, sk->basis);
  if (sketch_basis_is_zero(basis)) {
    unit_m4(basis);
  }
  float x_axis[3], y_axis[3];
  sketch_basis_axes(basis, x_axis, y_axis);
  /* A line standing on the sketch plane has no XY length, so the 2D curve refuses it. Its ends
   * still know the segment, including a piece of an overlapping run. */
  const SketchEntity &line_ent = sk->entities[span->entity];
  if (line_ent.type == SKETCH_ENT_LINE && line_ent.p0 >= 0 && line_ent.p1 >= 0 &&
      line_ent.p0 < sk->points_num && line_ent.p1 < sk->points_num)
  {
    float a3[3], b3[3];
    sketch_point_co3(sk, line_ent.p0, a3);
    sketch_point_co3(sk, line_ent.p1, b3);
    float a[3], b[3];
    for (int axis = 0; axis < 3; axis++) {
      a[axis] = a3[axis] + (b3[axis] - a3[axis]) * span->t0;
      b[axis] = a3[axis] + (b3[axis] - a3[axis]) * span->t1;
    }
    mul_m4_v3(basis, a);
    mul_m4_v3(basis, b);
    std::vector<SketchP3> pts(2);
    pts[0] = {a[0], a[1], a[2]};
    pts[1] = {b[0], b[1], b[2]};
    return sketch_nurb_from_points(pts, false, resolu);
  }
  SketchRgCurve c;
  if (!sketch_region_build_curve(sk, span->entity, c)) {
    return nullptr;
  }
  const bool whole_turn = c.full && std::fabs(std::fabs(span->t1 - span->t0) - float(c.curve.period)) <
                                        1.0e-3f * float(c.curve.period);
  if (c.curve.type == SKETCH_CURVE_ELLIPSE && whole_turn) {
    /* A whole ellipse as the closed rational curve the sheet tools know, like a whole circle. */
    SketchP3 center;
    sketch_map_point(sk, basis, sk->entities[span->entity].p0, center);
    Nurb *nu = sketch_rational_ellipse(
        center, x_axis, y_axis, float(c.curve.rx), float(c.curve.ry), float(c.curve.rot), resolu);
    if (span->t1 > span->t0) {
      sketch_ellipse_reverse(nu);
    }
    return nu;
  }
  if (c.curve.type == SKETCH_CURVE_ELLIPSE || c.curve.type == SKETCH_CURVE_SPLINE) {
    Vector<SketchBezier> pieces;
    BKE_sketch_curve_range_beziers(c.curve, span->t0, span->t1, pieces);
    const SketchEntity &ent = sk->entities[span->entity];
    const float z = (ent.type == SKETCH_ENT_ELLIPSE && ent.p0 >= 0) ? sketch_point_z(sk->points[ent.p0]) : 0.0f;
    return sketch_bezier_list_nurb(pieces, basis, z, resolu);
  }
  if (c.curve.type == SKETCH_CURVE_LINE) {
    float x0, y0, x1, y1;
    sketch_region_eval(c, span->t0, x0, y0);
    sketch_region_eval(c, span->t1, x1, y1);
    const SketchEntity &ent = sk->entities[span->entity];
    const float z0 = (ent.p0 >= 0 && ent.p0 < sk->points_num) ? sketch_point_z(sk->points[ent.p0]) : 0.0f;
    const float z1 = (ent.p1 >= 0 && ent.p1 < sk->points_num) ? sketch_point_z(sk->points[ent.p1]) : 0.0f;
    float a[3] = {x0, y0, z0 + (z1 - z0) * span->t0};
    float b[3] = {x1, y1, z0 + (z1 - z0) * span->t1};
    mul_m4_v3(basis, a);
    mul_m4_v3(basis, b);
    std::vector<SketchP3> pts(2);
    pts[0] = {a[0], a[1], a[2]};
    pts[1] = {b[0], b[1], b[2]};
    return sketch_nurb_from_points(pts, false, resolu);
  }
  SketchP3 center;
  float co[3] = {float(c.curve.c.x), float(c.curve.c.y), 0.0f};
  const float radius = float(c.curve.rx);
  if (sk->entities[span->entity].p0 >= 0 && sk->entities[span->entity].p0 < sk->points_num) {
    sketch_map_point(sk, basis, sk->entities[span->entity].p0, center);
  }
  else {
    mul_m4_v3(basis, co);
    center = {co[0], co[1], co[2]};
  }
  const float sweep = span->t1 - span->t0;
  if (c.full && std::fabs(std::fabs(sweep) - SKETCH_TAU) < 0.05f) {
    Nurb *nu = sketch_rational_ellipse(center, x_axis, y_axis, radius, radius, 0.0f, resolu);
    /* The circle is built clockwise; an outer loop runs it counter-clockwise. Mirrored in
     * place so the points on the circle stay at the even indexes. */
    if (sweep > 0.0f) {
      sketch_ellipse_reverse(nu);
    }
    return nu;
  }
  return sketch_arc_nurb(center, x_axis, y_axis, radius, span->t0, sweep, resolu);
}

static constexpr int SKETCH_ID_VERSION = 3;
static const char *SKETCH_ID_GROUP = "sketch_solver";

static IDProperty *sketch_idp_int(const char *name, int value)
{
  IDPropertyTemplate val{};
  val.i = value;
  return IDP_New(IDP_INT, &val, name);
}

static IDProperty *sketch_idp_float(const char *name, float value)
{
  IDPropertyTemplate val{};
  val.f = value;
  return IDP_New(IDP_FLOAT, &val, name);
}

static IDProperty *sketch_idp_int_array(const char *name, const int *data, int len)
{
  IDPropertyTemplate val{};
  val.array.len = len;
  val.array.type = IDP_INT;
  IDProperty *prop = IDP_New(IDP_ARRAY, &val, name);
  if (prop != nullptr && len > 0) {
    memcpy(IDP_array_int_get(prop), data, sizeof(int) * size_t(len));
  }
  return prop;
}

static IDProperty *sketch_idp_float_array(const char *name, const float *data, int len)
{
  IDPropertyTemplate val{};
  val.array.len = len;
  val.array.type = IDP_FLOAT;
  IDProperty *prop = IDP_New(IDP_ARRAY, &val, name);
  if (prop != nullptr && len > 0) {
    memcpy(IDP_array_float_get(prop), data, sizeof(float) * size_t(len));
  }
  return prop;
}

static bool sketch_idp_put(IDProperty *group, IDProperty *prop)
{
  if (prop == nullptr) {
    return false;
  }
  if (!IDP_AddToGroup(group, prop)) {
    IDP_FreeProperty(prop);
    return false;
  }
  return true;
}

/**
 * The uid of every entity as it is to be stored: its own, or a new one for an entity that has none
 * or shares one with an earlier entity (a copy). Copies a mirror or array generator makes have none.
 *  r_next_uid gets the next uid to give out; uids of removed entities are not given out again.
 */
static std::vector<int> sketch_entity_uids(const Sketch *sk, int *r_next_uid)
{
  const int n = sk->entities_num;
  std::vector<int> out(size_t(std::max(n, 0)), 0);
  int next = std::max(sk->next_uid, 1);
  for (int i = 0; i < n; i++) {
    next = std::max(next, sk->entities[i].uid + 1);
  }
  std::vector<int> seen;
  for (int i = 0; i < n; i++) {
    const SketchEntity &e = sk->entities[i];
    if (e.flag & SKETCH_ENT_DERIVED) {
      continue;
    }
    int uid = e.uid;
    if (uid <= 0 || std::find(seen.begin(), seen.end(), uid) != seen.end()) {
      uid = next++;
    }
    seen.push_back(uid);
    out[size_t(i)] = uid;
  }
  *r_next_uid = next;
  return out;
}

bool BKE_sketch_write_id(ID *id, const Sketch *sk)
{
  if (id == nullptr || sk == nullptr) {
    return false;
  }
  IDPropertyTemplate empty{};
  IDProperty *group = IDP_New(IDP_GROUP, &empty, SKETCH_ID_GROUP);
  if (group == nullptr) {
    return false;
  }
  auto fail = [&]() {
    IDP_FreeProperty(group);
    return false;
  };

  if (!sketch_idp_put(group, sketch_idp_int("version", SKETCH_ID_VERSION)) ||
      !sketch_idp_put(group, sketch_idp_int("points_num", sk->points_num)) ||
      !sketch_idp_put(group, sketch_idp_int("entities_num", sk->entities_num)) ||
      !sketch_idp_put(group, sketch_idp_int("constraints_num", sk->constraints_num)) ||
      !sketch_idp_put(group, sketch_idp_int("arc_resolution", sk->arc_resolution)) ||
      !sketch_idp_put(group, sketch_idp_int("preset", sk->preset)) ||
      !sketch_idp_put(group, sketch_idp_int("flag", sk->flag)) ||
      !sketch_idp_put(group, sketch_idp_float("param_width", sk->param_width)) ||
      !sketch_idp_put(group, sketch_idp_float("param_height", sk->param_height)) ||
      !sketch_idp_put(group, sketch_idp_float("param_radius", sk->param_radius)) ||
      !sketch_idp_put(group, sketch_idp_int("plane_kind", sk->plane_kind)) ||
      !sketch_idp_put(group, sketch_idp_int("plane_axis", sk->plane_axis)) ||
      !sketch_idp_put(group, sketch_idp_int("plane_face", sk->plane_face)))
  {
    return fail();
  }
  float basis[16];
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      basis[i * 4 + j] = sk->basis[i][j];
    }
  }
  if (!sketch_idp_put(group, sketch_idp_float_array("basis", basis, 16))) {
    return fail();
  }

  if (sk->points_num > 0) {
    std::vector<float> co(size_t(sk->points_num) * 2);
    std::vector<float> lift(size_t(sk->points_num));
    std::vector<int> flag(size_t(sk->points_num));
    for (int i = 0; i < sk->points_num; i++) {
      co[size_t(i) * 2] = sk->points[i].co[0];
      co[size_t(i) * 2 + 1] = sk->points[i].co[1];
      lift[size_t(i)] = sketch_point_z(sk->points[i]);
      flag[size_t(i)] = sk->points[i].flag;
    }
    if (!sketch_idp_put(group, sketch_idp_float_array("points_co", co.data(), int(co.size()))) ||
        !sketch_idp_put(group, sketch_idp_float_array("points_z", lift.data(), sk->points_num)) ||
        !sketch_idp_put(group, sketch_idp_int_array("points_flag", flag.data(), sk->points_num)))
    {
      return fail();
    }
    /* Control point weights (35.4), only when one is not 1: older files have none. */
    std::vector<float> weight(size_t(sk->points_num), 1.0f);
    bool weighted = false;
    for (int i = 0; i < sk->points_num; i++) {
      weight[size_t(i)] = float(BKE_sketch_point_weight(sk->points[i]));
      weighted |= weight[size_t(i)] != 1.0f;
    }
    if (IDProperty *old = IDP_GetPropertyFromGroup(group, "points_w")) {
      IDP_FreeFromGroup(group, old);
    }
    if (weighted && !sketch_idp_put(group, sketch_idp_float_array("points_w", weight.data(), sk->points_num))) {
      return fail();
    }
    std::vector<int> pattern_source(size_t(sk->points_num), 0);
    std::vector<int> pattern_copy(size_t(sk->points_num), 0);
    bool has_pattern_source = false;
    for (int i = 0; i < sk->points_num; i++) {
      pattern_source[size_t(i)] = sk->points[i].pattern_source;
      pattern_copy[size_t(i)] = sk->points[i].pattern_copy;
      has_pattern_source |= sk->points[i].pattern_source != 0;
    }
    if (has_pattern_source &&
        !sketch_idp_put(group,
                        sketch_idp_int_array("points_pattern_source", pattern_source.data(), sk->points_num)))
    {
      return fail();
    }
    if (has_pattern_source &&
        !sketch_idp_put(group,
                        sketch_idp_int_array("points_pattern_copy", pattern_copy.data(), sk->points_num)))
    {
      return fail();
    }
  }
  if (sk->entities_num > 0) {
    const int n = sk->entities_num;
    std::vector<int> type(n), flag(n), p0(n), p1(n), p2(n), pad(n), pattern_source(n), pattern_copy(n);
    std::vector<float> radius(n), sweep(n);
    for (int i = 0; i < n; i++) {
      type[size_t(i)] = sk->entities[i].type;
      flag[size_t(i)] = sk->entities[i].flag;
      p0[size_t(i)] = sk->entities[i].p0;
      p1[size_t(i)] = sk->entities[i].p1;
      p2[size_t(i)] = sk->entities[i].p2;
      radius[size_t(i)] = sk->entities[i].radius;
      sweep[size_t(i)] = sk->entities[i].sweep;
      pad[size_t(i)] = sk->entities[i]._pad;
      pattern_source[size_t(i)] = sk->entities[i].pattern_source_uid;
      pattern_copy[size_t(i)] = sk->entities[i].pattern_copy;
    }
    int next_uid = 1;
    const std::vector<int> uid = sketch_entity_uids(sk, &next_uid);
    /* `ent_pad` holds the ellipse rotation bits and the spline order. */
    if (!sketch_idp_put(group, sketch_idp_int_array("ent_type", type.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("ent_flag", flag.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("ent_p0", p0.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("ent_p1", p1.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("ent_p2", p2.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_float_array("ent_radius", radius.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_float_array("ent_sweep", sweep.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("ent_pad", pad.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("ent_pattern_source", pattern_source.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("ent_pattern_copy", pattern_copy.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("ent_uid", uid.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int("next_uid", next_uid)))
    {
      return fail();
    }
  }
  if (sk->constraints_num > 0) {
    const int n = sk->constraints_num;
    std::vector<int> type(n), flag(n), a(n), b(n), sa(n), sb(n), pad(n);
    std::vector<float> value(n);
    for (int i = 0; i < n; i++) {
      type[size_t(i)] = sk->constraints[i].type;
      flag[size_t(i)] = sk->constraints[i].flag;
      a[size_t(i)] = sk->constraints[i].entity_a;
      b[size_t(i)] = sk->constraints[i].entity_b;
      sa[size_t(i)] = sk->constraints[i].sub_a;
      sb[size_t(i)] = sk->constraints[i].sub_b;
      value[size_t(i)] = sk->constraints[i].value;
      pad[size_t(i)] = sk->constraints[i]._pad;
    }
    std::vector<int> expression_codes(size_t(n) * 64, 0);
    for (int i = 0; i < n; i++) {
      for (int j = 0; j < 64; j++) {
        expression_codes[size_t(i) * 64 + j] =
            int(static_cast<unsigned char>(sk->constraints[i].expression[j]));
      }
    }
    /* `con_pad` holds the symmetry line and the array copy count. */
    if (!sketch_idp_put(group, sketch_idp_int_array("con_type", type.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("con_flag", flag.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("con_a", a.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("con_b", b.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("con_suba", sa.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("con_subb", sb.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_float_array("con_value", value.data(), n)) ||
        !sketch_idp_put(group, sketch_idp_int_array("con_pad", pad.data(), n)) ||
        !sketch_idp_put(group,
                        sketch_idp_int_array("con_expr", expression_codes.data(), int(expression_codes.size()))))
    {
      return fail();
    }
  }
  if (sk->extra_pts_num > 0 && sk->extra_pts != nullptr) {
    if (!sketch_idp_put(group, sketch_idp_int_array("extra_pts", sk->extra_pts, sk->extra_pts_num))) {
      return fail();
    }
  }
  if (sk->knots_num > 0 && sk->knots != nullptr) {
    if (!sketch_idp_put(group, sketch_idp_float_array("knots", sk->knots, sk->knots_num))) {
      return fail();
    }
  }
  if (sk->region_picks_num > 0 && sk->region_picks != nullptr) {
    if (!sketch_idp_put(group,
                        sketch_idp_float_array("region_picks", sk->region_picks, sk->region_picks_num * SKETCH_PICK_STRIDE)))
    {
      return fail();
    }
  }
  if (sk->pattern_data_num > 0 && sk->pattern_data != nullptr) {
    if (!sketch_idp_put(group, sketch_idp_int_array("patterns", sk->pattern_data, sk->pattern_data_num))) {
      return fail();
    }
  }
  if (sk->names != nullptr && sk->constraints_num > 0) {
    const int name_bytes = sk->constraints_num * 64;
    std::vector<int> name_codes(static_cast<size_t>(name_bytes), 0);
    for (int i = 0; i < name_bytes; i++) {
      name_codes[size_t(i)] = int(static_cast<unsigned char>(sk->names[i]));
    }
    if (!sketch_idp_put(group, sketch_idp_int_array("con_names", name_codes.data(), name_bytes))) {
      return fail();
    }
  }

  IDProperty *sys = IDP_ID_system_properties_ensure(id);
  IDProperty *old = IDP_GetPropertyFromGroup(sys, SKETCH_ID_GROUP);
  if (old != nullptr) {
    IDP_FreeFromGroup(sys, old);
  }
  if (!IDP_AddToGroup(sys, group)) {
    IDP_FreeProperty(group);
    return false;
  }
  return true;
}

static bool sketch_idp_require_int(const IDProperty *group, const char *name, int *r_value)
{
  IDProperty *prop = IDP_GetPropertyTypeFromGroup(group, name, IDP_INT);
  if (prop == nullptr) {
    return false;
  }
  *r_value = IDP_int_get(prop);
  return true;
}

static bool sketch_idp_require_float(const IDProperty *group, const char *name, float *r_value)
{
  IDProperty *prop = IDP_GetPropertyTypeFromGroup(group, name, IDP_FLOAT);
  if (prop == nullptr) {
    return false;
  }
  *r_value = IDP_float_get(prop);
  return true;
}

static IDProperty *sketch_idp_require_array(const IDProperty *group,
                                            const char *name,
                                            char subtype,
                                            int len)
{
  IDProperty *prop = IDP_GetPropertyTypeFromGroup(group, name, IDP_ARRAY);
  if (prop == nullptr || prop->subtype != subtype || prop->len != len) {
    return nullptr;
  }
  return prop;
}

Sketch *BKE_sketch_read_id(const ID *id, const char **r_err)
{
  if (id == nullptr) {
    if (r_err != nullptr) {
      *r_err = "Sketch is missing";
    }
    return nullptr;
  }
  IDProperty *sys = IDP_ID_system_properties_get(const_cast<ID *>(id));
  IDProperty *group = (sys != nullptr) ? IDP_GetPropertyTypeFromGroup(sys, SKETCH_ID_GROUP, IDP_GROUP) :
                                         nullptr;
  if (group == nullptr) {
    if (r_err != nullptr) {
      *r_err = "Curve has no stored sketch";
    }
    return nullptr;
  }
  return BKE_sketch_read_group(group, r_err);
}

Sketch *BKE_sketch_read_group(const IDProperty *stored, const char **r_err)
{
  IDProperty *group = const_cast<IDProperty *>(stored);
  if (group == nullptr || group->type != IDP_GROUP) {
    if (r_err != nullptr) {
      *r_err = "Curve has no stored sketch";
    }
    return nullptr;
  }
  int version = 0;
  if (!sketch_idp_require_int(group, "version", &version) || version < 1 || version > SKETCH_ID_VERSION) {
    if (r_err != nullptr) {
      *r_err = "Stored sketch version is not supported";
    }
    return nullptr;
  }

  Sketch *sk = BKE_sketch_new();
  auto fail = [&](const char *msg) -> Sketch * {
    BKE_sketch_free(sk);
    if (r_err != nullptr) {
      *r_err = msg;
    }
    return nullptr;
  };

  if (!sketch_idp_require_int(group, "points_num", &sk->points_num) ||
      !sketch_idp_require_int(group, "entities_num", &sk->entities_num) ||
      !sketch_idp_require_int(group, "constraints_num", &sk->constraints_num) ||
      !sketch_idp_require_int(group, "arc_resolution", &sk->arc_resolution) ||
      !sketch_idp_require_int(group, "preset", &sk->preset) ||
      !sketch_idp_require_int(group, "flag", &sk->flag) ||
      !sketch_idp_require_float(group, "param_width", &sk->param_width) ||
      !sketch_idp_require_float(group, "param_height", &sk->param_height) ||
      !sketch_idp_require_float(group, "param_radius", &sk->param_radius))
  {
    return fail("Stored sketch is incomplete");
  }
  /* Sketches saved before picks were points kept the index of one region. -1 when absent. */
  sk->_pad = -1;
  sketch_idp_require_int(group, "region", &sk->_pad);
  /* Sketches saved before the plane said where it came from: -1 asks the editor to read the
   * source off the basis, which is all an old file has. */
  sk->plane_kind = -1;
  sk->plane_axis = 0;
  sk->plane_face = 0;
  sketch_idp_require_int(group, "plane_kind", &sk->plane_kind);
  sketch_idp_require_int(group, "plane_axis", &sk->plane_axis);
  sketch_idp_require_int(group, "plane_face", &sk->plane_face);
  if (IDProperty *picks = IDP_GetPropertyTypeFromGroup(group, "region_picks", IDP_ARRAY)) {
    const int stride = (version >= 3) ? SKETCH_PICK_STRIDE : 2;
    if (picks->subtype == IDP_FLOAT && picks->len >= stride && picks->len <= stride * 4096 &&
        picks->len % stride == 0)
    {
      sk->region_picks_num = picks->len / stride;
      sk->region_picks = MEM_calloc_arrayN<float>(size_t(sk->region_picks_num) * SKETCH_PICK_STRIDE, __func__);
      const float *src = IDP_array_float_get(picks);
      for (int i = 0; i < sk->region_picks_num; i++) {
        sk->region_picks[size_t(i) * SKETCH_PICK_STRIDE] = src[size_t(i) * stride];
        sk->region_picks[size_t(i) * SKETCH_PICK_STRIDE + 1] = src[size_t(i) * stride + 1];
        sk->region_picks[size_t(i) * SKETCH_PICK_STRIDE + 2] = (stride == SKETCH_PICK_STRIDE) ? src[size_t(i) * stride + 2] : 0.0f;
      }
    }
  }
  if (IDProperty *patterns = IDP_GetPropertyTypeFromGroup(group, "patterns", IDP_ARRAY)) {
    if (patterns->subtype == IDP_INT && patterns->len > 0 && patterns->len <= 8 << 20) {
      sk->pattern_data_num = patterns->len;
      sk->pattern_data = MEM_calloc_arrayN<int>(size_t(patterns->len), __func__);
      memcpy(sk->pattern_data, IDP_array_int_get(patterns), sizeof(int) * size_t(patterns->len));
    }
  }
  if (sk->points_num < 0 || sk->entities_num < 0 || sk->constraints_num < 0 ||
      sk->points_num > bke::sketch_pattern::pattern_max_geometry ||
      sk->entities_num > bke::sketch_pattern::pattern_max_geometry || sk->constraints_num > 4096)
  {
    return fail("Stored sketch is too large");
  }
  IDProperty *basis_prop = sketch_idp_require_array(group, "basis", IDP_FLOAT, 16);
  if (basis_prop == nullptr) {
    return fail("Stored sketch is missing its plane");
  }
  const float *basis = IDP_array_float_get(basis_prop);
  for (int i = 0; i < 4; i++) {
    for (int j = 0; j < 4; j++) {
      sk->basis[i][j] = basis[i * 4 + j];
    }
  }
  if (sketch_basis_is_zero(sk->basis)) {
    unit_m4(sk->basis);
  }

  if (sk->points_num > 0) {
    IDProperty *co = sketch_idp_require_array(group, "points_co", IDP_FLOAT, sk->points_num * 2);
    IDProperty *flag = sketch_idp_require_array(group, "points_flag", IDP_INT, sk->points_num);
    if (co == nullptr || flag == nullptr) {
      return fail("Stored sketch points are incomplete");
    }
    const float *co_data = IDP_array_float_get(co);
    const int *flag_data = IDP_array_int_get(flag);
    IDProperty *lift = IDP_GetPropertyTypeFromGroup(group, "points_z", IDP_ARRAY);
    const float *lift_data = (lift != nullptr && lift->len == sk->points_num) ?
                                 IDP_array_float_get(lift) :
                                 nullptr;
    IDProperty *weight = IDP_GetPropertyTypeFromGroup(group, "points_w", IDP_ARRAY);
    const float *weight_data = (weight != nullptr && weight->subtype == IDP_FLOAT &&
                                weight->len == sk->points_num) ?
                                   IDP_array_float_get(weight) :
                                   nullptr;
    sk->points = MEM_calloc_arrayN<SketchPoint>(size_t(sk->points_num), __func__);
    for (int i = 0; i < sk->points_num; i++) {
      sk->points[i].co[0] = co_data[i * 2];
      sk->points[i].co[1] = co_data[i * 2 + 1];
      sk->points[i].flag = flag_data[i];
      if (lift_data != nullptr && (sk->points[i].flag & SKETCH_POINT_3D) != 0) {
        const float z = lift_data[i];
        memcpy(&sk->points[i]._pad, &z, sizeof(z));
      }
      if (weight_data != nullptr && weight_data[i] > 0.0f && weight_data[i] != 1.0f) {
        sk->points[i].weight = weight_data[i];
      }
    }
    if (IDProperty *parent = sketch_idp_require_array(group, "points_pattern_source", IDP_INT, sk->points_num)) {
      const int *parent_data = IDP_array_int_get(parent);
      for (int i = 0; i < sk->points_num; i++) {
        sk->points[i].pattern_source = std::max(parent_data[i], 0);
      }
    }
    if (IDProperty *copy = sketch_idp_require_array(group, "points_pattern_copy", IDP_INT, sk->points_num)) {
      const int *copy_data = IDP_array_int_get(copy);
      for (int i = 0; i < sk->points_num; i++) {
        sk->points[i].pattern_copy = std::max(copy_data[i], 0);
      }
    }
  }
  else {
    sk->points_num = 0;
  }
  if (sk->entities_num > 0) {
    const int n = sk->entities_num;
    IDProperty *type = sketch_idp_require_array(group, "ent_type", IDP_INT, n);
    IDProperty *flag = sketch_idp_require_array(group, "ent_flag", IDP_INT, n);
    IDProperty *p0 = sketch_idp_require_array(group, "ent_p0", IDP_INT, n);
    IDProperty *p1 = sketch_idp_require_array(group, "ent_p1", IDP_INT, n);
    IDProperty *p2 = sketch_idp_require_array(group, "ent_p2", IDP_INT, n);
    IDProperty *radius = sketch_idp_require_array(group, "ent_radius", IDP_FLOAT, n);
    IDProperty *sweep = sketch_idp_require_array(group, "ent_sweep", IDP_FLOAT, n);
    if (type == nullptr || flag == nullptr || p0 == nullptr || p1 == nullptr || p2 == nullptr ||
        radius == nullptr || sweep == nullptr)
    {
      return fail("Stored sketch entities are incomplete");
    }
    const int *type_d = IDP_array_int_get(type);
    const int *flag_d = IDP_array_int_get(flag);
    const int *p0_d = IDP_array_int_get(p0);
    const int *p1_d = IDP_array_int_get(p1);
    const int *p2_d = IDP_array_int_get(p2);
    const float *radius_d = IDP_array_float_get(radius);
    const float *sweep_d = IDP_array_float_get(sweep);
    sk->entities = MEM_calloc_arrayN<SketchEntity>(size_t(n), __func__);
    for (int i = 0; i < n; i++) {
      sk->entities[i].type = type_d[i];
      sk->entities[i].flag = flag_d[i];
      sk->entities[i].p0 = p0_d[i];
      sk->entities[i].p1 = p1_d[i];
      sk->entities[i].p2 = p2_d[i];
      sk->entities[i].radius = radius_d[i];
      sk->entities[i].sweep = sweep_d[i];
    }
    /* Sketches saved before `ent_pad` existed lost these values; zero is the old behavior. */
    if (IDProperty *pad = sketch_idp_require_array(group, "ent_pad", IDP_INT, n)) {
      const int *pad_d = IDP_array_int_get(pad);
      for (int i = 0; i < n; i++) {
        sk->entities[i]._pad = pad_d[i];
      }
    }
    if (IDProperty *source = sketch_idp_require_array(group, "ent_pattern_source", IDP_INT, n)) {
      const int *source_data = IDP_array_int_get(source);
      for (int i = 0; i < n; i++) {
        sk->entities[i].pattern_source_uid = std::max(source_data[i], 0);
      }
    }
    if (IDProperty *copy = sketch_idp_require_array(group, "ent_pattern_copy", IDP_INT, n)) {
      const int *copy_data = IDP_array_int_get(copy);
      for (int i = 0; i < n; i++) {
        sk->entities[i].pattern_copy = std::max(copy_data[i], 0);
      }
    }
    /* Uids of as many entities as the stored array has: entities added since get theirs when the
     * sketch is stored again. */
    if (IDProperty *uid = IDP_GetPropertyTypeFromGroup(group, "ent_uid", IDP_ARRAY)) {
      if (uid->subtype == IDP_INT) {
        const int *uid_d = IDP_array_int_get(uid);
        for (int i = 0; i < std::min(n, uid->len); i++) {
          sk->entities[i].uid = std::max(uid_d[i], 0);
        }
      }
    }
    if (IDProperty *next = IDP_GetPropertyTypeFromGroup(group, "next_uid", IDP_INT)) {
      sk->next_uid = IDP_int_get(next);
    }
  }
  if (sk->constraints_num > 0) {
    const int n = sk->constraints_num;
    IDProperty *type = sketch_idp_require_array(group, "con_type", IDP_INT, n);
    IDProperty *flag = sketch_idp_require_array(group, "con_flag", IDP_INT, n);
    IDProperty *a = sketch_idp_require_array(group, "con_a", IDP_INT, n);
    IDProperty *b = sketch_idp_require_array(group, "con_b", IDP_INT, n);
    IDProperty *sa = sketch_idp_require_array(group, "con_suba", IDP_INT, n);
    IDProperty *sb = sketch_idp_require_array(group, "con_subb", IDP_INT, n);
    IDProperty *value = sketch_idp_require_array(group, "con_value", IDP_FLOAT, n);
    if (type == nullptr || flag == nullptr || a == nullptr || b == nullptr || sa == nullptr ||
        sb == nullptr || value == nullptr)
    {
      return fail("Stored sketch constraints are incomplete");
    }
    const int *type_d = IDP_array_int_get(type);
    const int *flag_d = IDP_array_int_get(flag);
    const int *a_d = IDP_array_int_get(a);
    const int *b_d = IDP_array_int_get(b);
    const int *sa_d = IDP_array_int_get(sa);
    const int *sb_d = IDP_array_int_get(sb);
    const float *value_d = IDP_array_float_get(value);
    sk->constraints = MEM_calloc_arrayN<SketchConstraint>(size_t(n), __func__);
    for (int i = 0; i < n; i++) {
      sk->constraints[i].type = type_d[i];
      sk->constraints[i].flag = flag_d[i];
      sk->constraints[i].entity_a = a_d[i];
      sk->constraints[i].entity_b = b_d[i];
      sk->constraints[i].sub_a = sa_d[i];
      sk->constraints[i].sub_b = sb_d[i];
      sk->constraints[i].value = value_d[i];
    }
    if (IDProperty *pad = sketch_idp_require_array(group, "con_pad", IDP_INT, n)) {
      const int *pad_d = IDP_array_int_get(pad);
      for (int i = 0; i < n; i++) {
        sk->constraints[i]._pad = pad_d[i];
      }
    }
    if (IDProperty *expressions = sketch_idp_require_array(group, "con_expr", IDP_INT, n * 64)) {
      const int *bytes = IDP_array_int_get(expressions);
      for (int i = 0; i < n * 64; i++) {
        sk->constraints[i / 64].expression[i % 64] = char(bytes[i] & 255);
      }
    }
  }
  if (version >= 2 && sk->constraints_num > 0) {
    IDProperty *names = sketch_idp_require_array(
        group, "con_names", IDP_INT, sk->constraints_num * 64);
    if (names != nullptr) {
      const int *bytes = IDP_array_int_get(names);
      sk->names = MEM_calloc_arrayN<char>(size_t(sk->constraints_num) * 64, __func__);
      for (int i = 0; i < sk->constraints_num * 64; i++) {
        sk->names[i] = char(bytes[i] & 255);
      }
    }
  }
  if (version >= 2) {
    IDProperty *guess = IDP_GetPropertyTypeFromGroup(group, "extra_pts", IDP_ARRAY);
    if (guess != nullptr && guess->subtype == IDP_INT && guess->len > 0 &&
        guess->len <= 4 * bke::sketch_pattern::pattern_max_geometry)
    {
      sk->extra_pts = MEM_calloc_arrayN<int>(size_t(guess->len), __func__);
      memcpy(sk->extra_pts, IDP_array_int_get(guess), sizeof(int) * size_t(guess->len));
      sk->extra_pts_num = guess->len;
    }
  }
  if (IDProperty *knots = IDP_GetPropertyTypeFromGroup(group, "knots", IDP_ARRAY)) {
    if (knots->subtype == IDP_FLOAT && knots->len > 0 &&
        knots->len <= 4 * bke::sketch_pattern::pattern_max_geometry)
    {
      sk->knots = MEM_calloc_arrayN<float>(size_t(knots->len), __func__);
      memcpy(sk->knots, IDP_array_float_get(knots), sizeof(float) * size_t(knots->len));
      sk->knots_num = knots->len;
    }
  }
  return sk;
}

static bool sketch_selftest_curve(const Sketch *sk,
                                  bool expect_cyclic,
                                  int min_points,
                                  const char *name,
                                  std::string *err)
{
  ListBaseT<Nurb> lb = {nullptr, nullptr};
  const char *msg = nullptr;
  const int n = BKE_sketch_append_nurbs(sk, &lb, 12, &msg);
  if (n != 1 || lb.first() == nullptr) {
    if (err != nullptr) {
      *err = std::string(name) + ": " + (msg != nullptr ? msg : "expected one curve");
    }
    BKE_nurbList_free(&lb);
    return false;
  }
  Nurb *nu = static_cast<Nurb *>(lb.first());
  if (nu->type != CU_NURBS || nu->orderu != 2 || nu->pntsv != 1 || nu->bp == nullptr ||
      nu->pntsu < min_points || nu->knotsu == nullptr || !BKE_nurb_check_valid_u(nu))
  {
    if (err != nullptr) {
      *err = std::string(name) + " curve is not a valid degree-1 NURBS";
    }
    BKE_nurbList_free(&lb);
    return false;
  }
  const bool cyclic = (nu->flagu & CU_NURB_CYCLIC) != 0;
  if (cyclic != expect_cyclic) {
    if (err != nullptr) {
      *err = std::string(name) + " cyclic flag mismatch";
    }
    BKE_nurbList_free(&lb);
    return false;
  }
  if (!cyclic && (nu->flagu & CU_NURB_ENDPOINT) == 0) {
    if (err != nullptr) {
      *err = std::string(name) + " open curve is not clamped";
    }
    BKE_nurbList_free(&lb);
    return false;
  }
  for (int i = 0; i < nu->pntsu; i++) {
    if (std::fabs(nu->bp[i].vec[3] - 1.0f) > 1.0e-6f || std::fabs(nu->bp[i].weight - 1.0f) > 1.0e-6f)
    {
      if (err != nullptr) {
        *err = std::string(name) + " control point weight is not 1";
      }
      BKE_nurbList_free(&lb);
      return false;
    }
  }
  BKE_nurbList_free(&lb);
  return true;
}

bool BKE_sketch_selftest(char *err, size_t err_len)
{
  if (err != nullptr && err_len > 0) {
    err[0] = '\0';
  }
  auto set_err = [&](const std::string &msg) {
    if (err != nullptr && err_len > 0) {
      BLI_strncpy(err, msg.c_str(), err_len);
    }
  };

  static_assert(sizeof(SketchPoint) == 28, "SketchPoint DNA size");
  static_assert(sizeof(SketchEntity) == 44, "SketchEntity DNA size");
  static_assert(sizeof(SketchConstraint) == 96, "SketchConstraint DNA size");
#if defined(_WIN64) || defined(__x86_64__) || defined(_M_X64) || defined(__aarch64__)
  static_assert(sizeof(void *) == 8, "sketch selftest is checking 64-bit DNA");
  static_assert(sizeof(Sketch) == 208, "Sketch DNA size");
#endif

  std::string message;
  if (!blender::bke::sketch_solver_selftest(&message)) {
    set_err(message);
    return false;
  }
  if (!BKE_sketch_geom_selftest(err, err_len)) {
    return false;
  }

  Sketch *rect = BKE_sketch_new();
  if (!BKE_sketch_build_rectangle(rect, 2.0f, 1.0f, 16) || !BKE_sketch_solve(rect, nullptr, nullptr))
  {
    set_err("Rectangle sketch did not solve");
    BKE_sketch_free(rect);
    return false;
  }
  SketchSolveResult rect_info{};
  if (!BKE_sketch_solve(rect, &rect_info, nullptr) || rect_info.dof != 0) {
    set_err("Rectangle sketch is not fully defined");
    BKE_sketch_free(rect);
    return false;
  }
  ListBaseT<Nurb> rect_curves = {nullptr, nullptr};
  /* The four sides are one chain: one curve of four cubic Bezier spans, closed, with every
   * control point on the outline and the corners on the solved ones. */
  if (BKE_sketch_append_nurbs(rect, &rect_curves, 1, nullptr) != 1) {
    set_err("Rectangle did not write one curve for its four sides");
    BKE_nurbList_free(&rect_curves);
    BKE_sketch_free(rect);
    return false;
  }
  {
    const Nurb *nu = static_cast<const Nurb *>(rect_curves.first());
    const float expect_rect[4][2] = {{0.0f, 0.0f}, {2.0f, 0.0f}, {2.0f, 1.0f}, {0.0f, 1.0f}};
    bool ok = nu->orderu == 4 && nu->pntsu == 13 && nu->charidx != 0 &&
              (nu->flagu & CU_NURB_BEZIER) && len_v3v3(nu->bp[0].vec, nu->bp[12].vec) < 1.0e-5f;
    int corners = 0;
    for (int i = 0; ok && i < nu->pntsu; i++) {
      const float x = nu->bp[i].vec[0];
      const float y = nu->bp[i].vec[1];
      const bool on_side = std::fabs(x) < 1.0e-4f || std::fabs(x - 2.0f) < 1.0e-4f ||
                           std::fabs(y) < 1.0e-4f || std::fabs(y - 1.0f) < 1.0e-4f;
      ok = on_side && std::fabs(nu->bp[i].vec[3] - 1.0f) < 1.0e-6f;
      if (i % 3 == 0) {
        for (int c = 0; c < 4; c++) {
          if (std::fabs(x - expect_rect[c][0]) <= 1.0e-4f && std::fabs(y - expect_rect[c][1]) <= 1.0e-4f) {
            corners++;
          }
        }
      }
    }
    if (!ok || corners != 5) {
      set_err("Rectangle curve is not four exact sides through the solved corners");
      BKE_nurbList_free(&rect_curves);
      BKE_sketch_free(rect);
      return false;
    }
  }
  BKE_nurbList_free(&rect_curves);

  rect->basis[3][0] = 3.0f;
  rect->basis[3][1] = 4.0f;
  rect->basis[3][2] = 5.0f;
  /* Symmetry lines, array counts, spline orders and ellipse rotations live in `_pad`. */
  rect->entities[0]._pad = 7;
  rect->constraints[0]._pad = 3;
  ID id{};
  if (!BKE_sketch_write_id(&id, rect)) {
    set_err("Could not store the sketch");
    BKE_sketch_free(rect);
    return false;
  }
  const char *read_err = nullptr;
  Sketch *loaded = BKE_sketch_read_id(&id, &read_err);
  if (loaded == nullptr) {
    set_err(read_err != nullptr ? read_err : "Could not read the sketch");
    if (id.system_properties != nullptr) {
      IDP_FreeProperty(id.system_properties);
    }
    BKE_sketch_free(rect);
    return false;
  }
  if (loaded->points_num != rect->points_num || loaded->entities_num != rect->entities_num ||
      loaded->constraints_num != rect->constraints_num || loaded->preset != SKETCH_PRESET_RECTANGLE ||
      std::fabs(loaded->param_width - 2.0f) > 1.0e-6f ||
      std::fabs(loaded->points[1].co[0] - rect->points[1].co[0]) > 1.0e-6f ||
      std::fabs(loaded->basis[3][0] - 3.0f) > 1.0e-6f ||
      std::fabs(loaded->basis[3][1] - 4.0f) > 1.0e-6f ||
      loaded->constraints[0].type != SKETCH_CONS_DISTANCE || loaded->entities[0]._pad != 7 ||
      loaded->constraints[0]._pad != 3)
  {
    set_err("Stored sketch did not round-trip");
    BKE_sketch_free(loaded);
    BKE_sketch_free(rect);
    if (id.system_properties != nullptr) {
      IDP_FreeProperty(id.system_properties);
    }
    return false;
  }
  BKE_sketch_free(loaded);
  BKE_sketch_free(rect);
  if (id.system_properties != nullptr) {
    IDP_FreeProperty(id.system_properties);
  }

  Sketch *circle = BKE_sketch_new();
  if (!BKE_sketch_build_circle(circle, 1.5f, 16) || !BKE_sketch_solve(circle, nullptr, nullptr)) {
    set_err(message.empty() ? "Circle sketch did not solve" : message);
    BKE_sketch_free(circle);
    return false;
  }
  ListBaseT<Nurb> circle_curves = {nullptr, nullptr};
  BKE_sketch_append_nurbs(circle, &circle_curves, 12, nullptr);
  Nurb *circle_nu = static_cast<Nurb *>(circle_curves.first());
  if (circle_nu == nullptr || circle_nu->pntsu != 8 || circle_nu->orderu != 3) {
    set_err("Circle sample count");
    BKE_nurbList_free(&circle_curves);
    BKE_sketch_free(circle);
    return false;
  }
  for (int i = 0; i < circle_nu->pntsu; i++) {
    if (std::fabs(circle_nu->bp[i].vec[3] - 1.0f) > 1.0e-4f) {
      continue;
    }
    const float r = std::hypot(circle_nu->bp[i].vec[0], circle_nu->bp[i].vec[1]);
    if (std::fabs(r - 1.5f) > 1.0e-3f) {
      set_err("Circle sample is not on the radius");
      BKE_nurbList_free(&circle_curves);
      BKE_sketch_free(circle);
      return false;
    }
  }
  BKE_nurbList_free(&circle_curves);
  BKE_sketch_free(circle);

  Sketch *slot = BKE_sketch_new();
  const char *slot_err = nullptr;
  if (!BKE_sketch_build_slot(slot, 2.0f, 0.4f, 16, &slot_err) ||
      !BKE_sketch_solve(slot, nullptr, &slot_err))
  {
    set_err(slot_err != nullptr ? slot_err : "Slot sketch did not solve");
    BKE_sketch_free(slot);
    return false;
  }
  ListBaseT<Nurb> slot_curves = {nullptr, nullptr};
  /* One closed curve whose arcs stay rational. */
  bool slot_ok = BKE_sketch_append_nurbs(slot, &slot_curves, 12, nullptr) == 1;
  if (slot_ok) {
    const Nurb *nu = static_cast<const Nurb *>(slot_curves.first());
    bool rational = false;
    for (int i = 0; i < nu->pntsu; i++) {
      rational = rational || std::fabs(nu->bp[i].vec[3] - 1.0f) > 1.0e-3f;
    }
    slot_ok = rational && len_v3v3(nu->bp[0].vec, nu->bp[nu->pntsu - 1].vec) < 1.0e-5f;
  }
  if (!slot_ok) {
    set_err("Slot did not write one closed curve that keeps its arcs");
    BKE_nurbList_free(&slot_curves);
    BKE_sketch_free(slot);
    return false;
  }
  BKE_nurbList_free(&slot_curves);
  BKE_sketch_free(slot);

  Sketch *open_line = BKE_sketch_new();
  const char *script =
      "point 0 0 fixed\n"
      "point 1.2 0.4\n"
      "line 0 1\n"
      "distance 0 p0 0 p1 2\n"
      "angle 0 x 0\n";
  const char *parse_err = nullptr;
  if (!BKE_sketch_parse(open_line, script, 16, &parse_err) ||
      !BKE_sketch_solve(open_line, nullptr, &parse_err) ||
      !sketch_selftest_curve(open_line, false, 2, "open", &message))
  {
    set_err(!message.empty() ? message :
                               (parse_err != nullptr ? parse_err : "Open sketch did not solve"));
    BKE_sketch_free(open_line);
    return false;
  }
  ListBaseT<Nurb> open_curves = {nullptr, nullptr};
  if (BKE_sketch_append_nurbs(open_line, &open_curves, 12, nullptr) != 1) {
    set_err("Open sketch did not write a curve");
    BKE_nurbList_free(&open_curves);
    BKE_sketch_free(open_line);
    return false;
  }
  Nurb *open_nu = static_cast<Nurb *>(open_curves.first());
  if (open_nu->pntsu != 2 || (open_nu->flagu & CU_NURB_CYCLIC) != 0 ||
      (open_nu->flagu & CU_NURB_ENDPOINT) == 0 || std::fabs(open_nu->bp[1].vec[0] - 2.0f) > 1.0e-4f ||
      std::fabs(open_nu->bp[1].vec[1]) > 1.0e-4f)
  {
    set_err("Open sketch polyline is not the solved segment");
    BKE_nurbList_free(&open_curves);
    BKE_sketch_free(open_line);
    return false;
  }
  BKE_nurbList_free(&open_curves);
  BKE_sketch_free(open_line);
  {
    /* A circle inside a rectangle: the ring around it and the disk. */
    Sketch *ring = BKE_sketch_new();
    const char *text =
        "point 0 0\npoint 4 0\npoint 4 3\npoint 0 3\npoint 2 1.5\n"
        "line 0 1\nline 1 2\nline 2 3\nline 3 0\ncircle 4 1\n";
    if (!BKE_sketch_parse(ring, text, 16, nullptr)) {
      set_err("Ring sketch did not parse");
      BKE_sketch_free(ring);
      return false;
    }
    SketchRegions *regions = BKE_sketch_regions_new(ring);
    const int outer = BKE_sketch_region_at(ring, regions, 0.3f, 0.3f);
    const int disk = BKE_sketch_region_at(ring, regions, 2.0f, 1.5f);
    const char *fail = nullptr;
    if (regions == nullptr || regions->region_num != 2 || outer < 0 || disk < 0 || outer == disk) {
      fail = "A circle in a rectangle is not a ring and a disk";
    }
    else if (regions->region_loops[outer + 1] - regions->region_loops[outer] != 2 ||
             regions->region_loops[disk + 1] - regions->region_loops[disk] != 1)
    {
      fail = "The ring does not have the circle as its hole";
    }
    else if (std::fabs(BKE_sketch_region_area(ring, regions, outer) - (12.0f - float(M_PI))) > 0.05f)
    {
      fail = "The ring area does not leave out the hole";
    }
    else if (BKE_sketch_region_contains(ring, regions, outer, 2.0f, 1.5f)) {
      fail = "The ring contains its hole";
    }
    if (fail == nullptr) {
      BKE_sketch_region_pick(ring, regions, outer, SKETCH_PICK_SET);
      /* Widen the rectangle. The pick is a point, so it still finds the ring. */
      ring->points[1].co[0] = 6.0f;
      ring->points[2].co[0] = 6.0f;
      BKE_sketch_regions_free(regions);
      regions = BKE_sketch_regions_new(ring);
      int picked[4];
      const int n = BKE_sketch_region_picked(ring, regions, picked, 4);
      if (n != 1 || regions->region_loops[picked[0] + 1] - regions->region_loops[picked[0]] != 2) {
        fail = "The picked ring was lost when the sketch changed";
      }
    }
    BKE_sketch_regions_free(regions);
    BKE_sketch_free(ring);
    if (fail != nullptr) {
      set_err(fail);
      return false;
    }
  }
  {
    /* Two crossing circles are three faces. Merged they are one. */
    Sketch *pair = BKE_sketch_new();
    if (!BKE_sketch_parse(pair, "point 0 0\npoint 1.2 0\ncircle 0 1\ncircle 1 1\n", 16, nullptr)) {
      set_err("Circle pair did not parse");
      BKE_sketch_free(pair);
      return false;
    }
    SketchRegions *regions = BKE_sketch_regions_new(pair);
    const char *fail = nullptr;
    const int left = BKE_sketch_region_at(pair, regions, -0.5f, 0.0f);
    const int lens = BKE_sketch_region_at(pair, regions, 0.6f, 0.0f);
    const int right = BKE_sketch_region_at(pair, regions, 1.7f, 0.0f);
    if (regions == nullptr || regions->region_num != 3 || left < 0 || lens < 0 || right < 0 ||
        left == lens || lens == right || left == right)
    {
      fail = "Two crossing circles are not three faces";
    }
    else {
      const int both[2] = {left, lens};
      SketchRegions *merged = BKE_sketch_regions_merge(pair, regions, both, 2);
      if (merged == nullptr || merged->region_num != 1 || merged->loop_num != 1 ||
          std::fabs(BKE_sketch_region_area(pair, merged, 0) - float(M_PI)) > 0.05f)
      {
        fail = "Merging a crescent and the lens is not the first disk";
      }
      BKE_sketch_regions_free(merged);
      const int all[3] = {left, lens, right};
      merged = BKE_sketch_regions_merge(pair, regions, all, 3);
      const float lens_area = BKE_sketch_region_area(pair, regions, lens);
      if (fail == nullptr &&
          (merged == nullptr || merged->region_num != 1 ||
           std::fabs(BKE_sketch_region_area(pair, merged, 0) - (2.0f * float(M_PI) - lens_area)) >
               0.05f))
      {
        fail = "Merging all faces of two circles is not their union";
      }
      BKE_sketch_regions_free(merged);
    }
    BKE_sketch_regions_free(regions);
    BKE_sketch_free(pair);
    if (fail != nullptr) {
      set_err(fail);
      return false;
    }
  }
  return true;
}
}  // namespace blender
