/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#include <algorithm>
#include <cmath>
#include <limits>

#include "BKE_curve.hh"
#include "BKE_global.hh"
#include "BKE_lib_id.hh"
#include "BKE_nurbs_deriv.hh"
#include "BKE_nurbs_fit.hh"
#include "BKE_object.hh"
#include "BKE_object_types.hh"
#include "BKE_sheet_kernel.hh"
#include "BLI_listbase.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"
#include "DNA_curve_types.h"
#include "GEO_sheet.hh"
#include "GEO_sheet_kernel.hh"
#include "GEO_sheet_query.hh"
#include "GEO_sheet_solve.hh"

namespace blender::sheet_query {

static bool finite(const double3 &p)
{
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z);
}

static bool affine(const float4x4 &m)
{
  for (int c = 0; c < 4; c++) {
    for (int row = 0; row < 4; row++) {
      if (!std::isfinite(m[c][row])) {
        return false;
      }
    }
  }
  return m[0][3] == 0 && m[1][3] == 0 && m[2][3] == 0 && m[3][3] == 1 &&
         std::abs(math::determinant(float3x3(m))) > 1e-20f;
}

static double3 vector_transform(const float4x4 &m, const double3 &p)
{
  return double3(m[0].xyz()) * p.x + double3(m[1].xyz()) * p.y + double3(m[2].xyz()) * p.z;
}

static double segment_distance_squared(const double2 &p, const double2 &a, const double2 &b)
{
  const double2 d = b - a;
  const double t = math::length_squared(d) > 0 ?
                       std::clamp(math::dot(p - a, d) / math::length_squared(d), 0.0, 1.0) :
                       0;
  return math::length_squared(p - (a + d * t));
}

static bool in_region(const NurbRegion &region, const double2 &uv)
{
  if (region_contains(region, float2(uv))) {
    return true;
  }
  /* Boundary belongs to the retained face, independently of polygon winding. */
  for (const auto &face : region.faces) {
    for (const auto &ring : face.rings) {
      for (const int i : ring.index_range()) {
        for (int du = face.cyclic[0] ? -1 : 0; du <= (face.cyclic[0] ? 1 : 0); du++) {
          for (int dv = face.cyclic[1] ? -1 : 0; dv <= (face.cyclic[1] ? 1 : 0); dv++) {
            if (segment_distance_squared(uv + double2(du, dv),
                                         double2(ring[i]),
                                         double2(ring[(i + 1) % ring.size()])) <= 1e-14)
            {
              return true;
            }
          }
        }
      }
    }
  }
  return false;
}

static SurfaceSample evaluate(const CurveSheetFace &face,
                              const Nurb &nu,
                              const NurbRegion &region,
                              const float4x4 &matrix,
                              double2 uv,
                              const bool normalized)
{
  SurfaceSample r;
  if (sheet_solve_cancelled() || !affine(matrix) || !std::isfinite(uv.x) || !std::isfinite(uv.y)) {
    return r;
  }
  float u0, u1, v0, v1;
  BKE_nurbs_domain(const_cast<Nurb *>(&nu), &u0, &u1, &v0, &v1);
  r.domain_min = double2(u0, v0);
  r.domain_max = double2(u1, v1);
  const double2 extent = r.domain_max - r.domain_min;
  if (!(extent.x > 0 && extent.y > 0)) {
    return r;
  }
  if (!normalized) {
    uv = (uv - r.domain_min) / extent;
  }
  const bool cyclic[] = {bool(nu.flagu & CU_NURB_CYCLIC), bool(nu.flagv & CU_NURB_CYCLIC)};
  for (int axis = 0; axis < 2; axis++) {
    if (cyclic[axis]) {
      uv[axis] -= std::floor(uv[axis]);
    }
    else if (uv[axis] < 0 || uv[axis] > 1) {
      return r;
    }
  }
  r.uv = uv;
  bke::nurbs_deriv::Deriv3<double> jet;
  const double2 at = r.domain_min + uv * extent;
  if (!bke::nurbs_deriv::eval_surface(&nu, at.x, at.y, jet)) {
    return r;
  }
  r.position = vector_transform(matrix, jet.point) + double3(matrix.location());
  const double su = normalized ? extent.x : 1, sv = normalized ? extent.y : 1;
  r.du = vector_transform(matrix, jet.du) * su;
  r.dv = vector_transform(matrix, jet.dv) * sv;
  r.duu = vector_transform(matrix, jet.duu) * (su * su);
  r.duv = vector_transform(matrix, jet.duv) * (su * sv);
  r.dvv = vector_transform(matrix, jet.dvv) * (sv * sv);
  const double3 n = math::cross(r.du, r.dv);
  const double length = math::length(n);
  if (!finite(r.position) || !(length > 1e-20)) {
    return r;
  }
  /* Face sense survives a reflection; cross(transformed tangents) alone does not. */
  r.normal = n / length *
             double((face.sense < 0 ? -1 : 1) *
                    (math::determinant(float3x3(matrix)) < 0 ? -1 : 1));
  r.carrier_valid = true;
  r.inside_trim = in_region(region, uv);
  r.valid = r.inside_trim;
  const double E = math::dot(r.du, r.du), F = math::dot(r.du, r.dv), G = math::dot(r.dv, r.dv);
  const double e = math::dot(r.normal, r.duu), f = math::dot(r.normal, r.duv),
               g = math::dot(r.normal, r.dvv);
  const double determinant = E * G - F * F;
  if (!(determinant > 1e-28 * std::max(E * G, 1e-100))) {
    return r;
  }
  r.gaussian = (e * g - f * f) / determinant;
  r.mean = (E * g + G * e - 2 * F * f) / (2 * determinant);
  const double discriminant = std::max(0.0, r.mean * r.mean - r.gaussian);
  r.minimum_curvature = r.mean - std::sqrt(discriminant);
  r.maximum_curvature = r.mean + std::sqrt(discriminant);
  r.curvature_valid = std::isfinite(r.minimum_curvature) && std::isfinite(r.maximum_curvature);
  if (r.curvature_valid && std::sqrt(discriminant) > 1e-10 * std::max(1.0, std::abs(r.mean))) {
    auto principal = [&](double k) {
      double2 d(-(f - k * F), e - k * E);
      const double2 alternate(-(g - k * G), f - k * F);
      if (math::length_squared(alternate) > math::length_squared(d)) {
        d = alternate;
      }
      return math::normalize(r.du * d.x + r.dv * d.y);
    };
    r.minimum_direction = principal(r.minimum_curvature);
    r.maximum_direction = principal(r.maximum_curvature);
    r.directions_valid = finite(r.minimum_direction) && finite(r.maximum_direction);
  }
  return r;
}

SurfaceSample evaluate_face(
    const Curve &body, int face_id, const float4x4 &matrix, double2 uv, bool normalized)
{
  const auto *face = face_by_id(const_cast<Curve *>(&body), face_id);
  const Nurb *nu = face ? nurb_at(const_cast<Curve *>(&body), face->nu_index) : nullptr;
  if (!nu) {
    return {};
  }
  NurbRegion region;
  region_add_face(const_cast<Curve *>(&body), region, face_id);
  return evaluate(*face, *nu, region, matrix, uv, normalized);
}

ClosestPoint closest_point(const Curve &body,
                           const float4x4 &matrix,
                           const double3 &position,
                           const double tolerance,
                           const int face_id)
{
  ClosestPoint result;
  if (!finite(position) || !affine(matrix) || !std::isfinite(tolerance) || tolerance <= 0) {
    return result;
  }
  double best = std::numeric_limits<double>::infinity();
  for (const auto &face : listbase_typed<CurveSheetFace>(body.sheet_faces)) {
    if (face_id && face.face_id != face_id) {
      continue;
    }
    const Nurb *nu = nurb_at(const_cast<Curve *>(&body), face.nu_index);
    if (!nu) {
      continue;
    }
    NurbRegion region;
    region_add_face(const_cast<Curve *>(&body), region, face.face_id);
    auto sample = [&](const double2 &uv) { return evaluate(face, *nu, region, matrix, uv, true); };
    auto consider = [&](const double2 &uv) {
      const SurfaceSample s = sample(uv);
      const double distance = math::length_squared(s.position - position);
      if (s.valid && distance < best) {
        best = distance;
        result.surface = s;
        result.face_id = face.face_id;
        result.valid = true;
      }
      return s;
    };
    auto wrap = [&](double2 uv) {
      for (int axis = 0; axis < 2; axis++) {
        if ((axis ? nu->flagv : nu->flagu) & CU_NURB_CYCLIC) {
          uv[axis] -= std::floor(uv[axis]);
        }
        else {
          uv[axis] = std::clamp(uv[axis], 0.0, 1.0);
        }
      }
      return uv;
    };
    /* Bounded multistart projected Newton, in the requested space, including affine scale. */
    for (int u = 0; u <= 6; u++) {
      for (int v = 0; v <= 6; v++) {
        double2 uv(double(u) / 6, double(v) / 6);
        for (int iteration = 0; iteration < 40; iteration++) {
          const auto s = consider(uv);
          if (!s.carrier_valid) {
            break;
          }
          const double3 d = s.position - position;
          const double a = math::dot(s.du, s.du), b = math::dot(s.du, s.dv),
                       c = math::dot(s.dv, s.dv);
          const double determinant = a * c - b * b;
          if (determinant <= 1e-28 * std::max(a * c, 1e-100)) {
            break;
          }
          const double x = math::dot(d, s.du), y = math::dot(d, s.dv);
          const double2 step((c * x - b * y) / determinant, (a * y - b * x) / determinant);
          double2 next = uv;
          for (double scale = 1; scale >= 1.0 / 1024; scale *= .5) {
            const double2 candidate = wrap(uv - step * scale);
            const auto p = sample(candidate);
            if (p.carrier_valid &&
                math::length_squared(p.position - position) <= math::length_squared(d))
            {
              next = candidate;
              break;
            }
          }
          const auto p = consider(next);
          if (math::length(p.position - s.position) <= tolerance * .1) {
            break;
          }
          uv = next;
        }
      }
    }
    auto boundary = [&](const double2 a, const double2 b) {
      /* One-dimensional minimization on each stored UV segment, not a projection to its chord. */
      for (int piece = 0; piece < 4; piece++) {
        double lo = double(piece) / 4, hi = double(piece + 1) / 4;
        for (int iteration = 0; iteration < 32; iteration++) {
          const double t0 = (2 * lo + hi) / 3, t1 = (lo + 2 * hi) / 3;
          const auto p0 = sample(wrap(a + (b - a) * t0));
          const auto p1 = sample(wrap(a + (b - a) * t1));
          if (!p0.carrier_valid || !p1.carrier_valid) {
            break;
          }
          if (math::length_squared(p0.position - position) <
              math::length_squared(p1.position - position))
          {
            hi = t1;
          }
          else {
            lo = t0;
          }
        }
        consider(wrap(a + (b - a) * ((lo + hi) * .5)));
      }
      consider(wrap(a));
      consider(wrap(b));
    };
    boundary({0, 0}, {1, 0});
    boundary({1, 0}, {1, 1});
    boundary({1, 1}, {0, 1});
    boundary({0, 1}, {0, 0});
    for (const auto &f : region.faces) {
      for (const auto &ring : f.rings) {
        for (const int i : ring.index_range()) {
          boundary(double2(ring[i]), double2(ring[(i + 1) % ring.size()]));
        }
      }
    }
  }
  if (result.valid) {
    result.distance = std::sqrt(best);
  }
  return result;
}

Containment contains_point(const Curve &body,
                           const float4x4 &matrix,
                           const double3 &position,
                           const double tolerance)
{
  Containment result;
  if (!affine(matrix) || !bke::sheet::transform_is_similarity(matrix) ||
      !mass(body, matrix).closed)
  {
    return result;
  }
  const auto nearest = closest_point(body, matrix, position, tolerance);
  if (!nearest.valid) {
    return result;
  }
  result.valid = true;
  result.on_boundary = nearest.distance <= tolerance;
  if (result.on_boundary) {
    return result;
  }
  Vector<int> surfaces;
  for (const auto &face : listbase_typed<CurveSheetFace>(body.sheet_faces)) {
    surfaces.append_non_duplicates(face.nu_index);
  }
  const float3 local = math::transform_point(math::invert(matrix), float3(position));
  result.inside = body_contains(const_cast<Curve *>(&body), surfaces, local);
  return result;
}

CurveSample evaluate_curve(const Nurb &curve,
                           const float4x4 &matrix,
                           double parameter,
                           const bool normalized)
{
  CurveSample result;
  if (!affine(matrix) || !std::isfinite(parameter) || !curve.knotsu || curve.pntsv > 1 ||
      curve.type != CU_NURBS || curve.pntsu < curve.orderu)
  {
    return result;
  }
  const double lo = curve.knotsu[curve.orderu - 1];
  const double hi = curve.knotsu[KNOTSU(&curve) - curve.orderu];
  if (!(hi > lo)) {
    return result;
  }
  if (normalized) {
    parameter = lo + (hi - lo) * parameter;
  }
  if (curve.flagu & CU_NURB_CYCLIC) {
    double t = (parameter - lo) / (hi - lo);
    parameter = lo + (t - std::floor(t)) * (hi - lo);
  }
  else if (parameter < lo || parameter > hi) {
    return result;
  }
  bke::nurbs_deriv::CurveDeriv3<double> jet;
  if (!bke::nurbs_deriv::eval_curve(&curve, parameter, jet)) {
    return result;
  }
  result.parameter = parameter;
  result.position = vector_transform(matrix, jet.point) + double3(matrix.location());
  const double scale = normalized ? hi - lo : 1;
  result.derivative = vector_transform(matrix, jet.d1) * scale;
  result.second_derivative = vector_transform(matrix, jet.d2) * (scale * scale);
  result.valid = finite(result.position);
  const double speed = math::length(result.derivative);
  if (speed > 1e-20 && std::isfinite(speed)) {
    result.tangent_valid = true;
    result.tangent = result.derivative / speed;
    result.curvature = math::length(math::cross(result.derivative, result.second_derivative)) /
                       (speed * speed * speed);
  }
  return result;
}

CurveSample evaluate_edge(const Curve &body,
                          const int edge_id,
                          const float4x4 &matrix,
                          const double parameter,
                          const bool normalized)
{
  CurveSample result;
  int kind = 0;
  bool sampled = false;
  Nurb *curve = edge_curve(body, edge_id, kind, sampled);
  if (!curve) {
    return result;
  }
  result = evaluate_curve(*curve, matrix, parameter, normalized);
  BKE_nurb_free(curve);
  result.sampled = sampled;
  const auto *edge = edge_by_id(const_cast<Curve *>(&body), edge_id);
  const auto *partner = edge ? edge_by_id(const_cast<Curve *>(&body), edge->partner_edge_id) :
                               nullptr;
  if (result.valid && edge && partner) {
    const auto a = closest_point(body, matrix, result.position, 1e-6, edge->face_id);
    const auto b = closest_point(body, matrix, result.position, 1e-6, partner->face_id);
    if (a.valid && b.valid && a.distance <= 1e-5 && b.distance <= 1e-5) {
      result.angle = std::acos(
          std::clamp(math::dot(a.surface.normal, b.surface.normal), -1.0, 1.0));
      result.angle_valid = true;
    }
  }
  return result;
}

Intersection intersect_faces(const Curve &a,
                             const int face_a,
                             const float4x4 &ma,
                             const Curve &b,
                             const int face_b,
                             const float4x4 &mb,
                             const double tolerance)
{
  Intersection result;
  const auto *fa = face_by_id(const_cast<Curve *>(&a), face_a);
  const auto *fb = face_by_id(const_cast<Curve *>(&b), face_b);
  if (!fa || !fb || !affine(ma) || !affine(mb) || !(tolerance > 0 && std::isfinite(tolerance))) {
    result.error =
        "Intersection requires existing faces, nonsingular affine transforms and positive "
        "tolerance";
    return result;
  }
  const auto *na = static_cast<const Nurb *>(BLI_findlink(&a.nurb, fa->nu_index));
  const auto *nb = static_cast<const Nurb *>(BLI_findlink(&b.nurb, fb->nu_index));
  if (!na || !nb) {
    result.error = "Intersection carrier is missing";
    return result;
  }
  NurbRegion region_a, region_b;
  region_add_face(const_cast<Curve *>(&a), region_a, face_a);
  region_add_face(const_cast<Curve *>(&b), region_b, face_b);
  /* Classify coincident planar carriers before the numerical tracer tries to choose a
   * one-dimensional direction on a two-dimensional overlap. */
  const auto center_a = evaluate(*fa, *na, region_a, ma, double2(.5), true);
  const auto center_b = evaluate(*fb, *nb, region_b, mb, double2(.5), true);
  auto planar = [&](const Nurb &nu, const float4x4 &matrix, const SurfaceSample &center) {
    if (!center.carrier_valid) {
      return false;
    }
    for (const BPoint &p : Span(nu.bp, nu.pntsu * nu.pntsv)) {
      const double3 point = double3(math::transform_point(matrix, float3(p.vec)));
      if (std::abs(math::dot(point - center.position, center.normal)) > tolerance) {
        return false;
      }
    }
    return true;
  };
  if (center_a.carrier_valid && center_b.carrier_valid &&
      std::abs(math::dot(center_a.normal, center_b.normal)) > 1 - 1e-10 &&
      planar(*na, ma, center_a) && planar(*nb, mb, center_b))
  {
    if (std::abs(math::dot(center_b.position - center_a.position, center_a.normal)) > tolerance) {
      result.status = IntersectionStatus::Empty;
    }
    else {
      result.status = IntersectionStatus::Coincident;
      result.error =
          "Coincident planar carriers require an overlap-region operation, not an isolated "
          "intersection curve";
    }
    return result;
  }
  auto private_surface = [](const Nurb &nu, const float4x4 &matrix) {
    Nurb *copy = BKE_nurb_duplicate(&nu);
    for (BPoint &p : MutableSpan(copy->bp, copy->pntsu * copy->pntsv)) {
      const float3 position = math::transform_point(matrix, float3(p.vec));
      copy_v3_v3(p.vec, position);
    }
    return ed_sheet_node_surface_new(copy, "Sheet intersection");
  };
  Object *oa = private_surface(*na, ma), *ob = private_surface(*nb, mb);
  EdSSIResult traced{};
  const char *why = nullptr;
  const bool ok = ed_surf_ssi_trace(oa,
                                    id_cast<Curve *>(oa->data)->nurb.first(),
                                    ob,
                                    id_cast<Curve *>(ob->data)->nurb.first(),
                                    &traced,
                                    &why);
  if (!ok) {
    result.error = why ? why : "Intersection tracing failed";
    if (result.error.find("bounding boxes do not intersect") != std::string::npos) {
      result.status = IntersectionStatus::Empty;
      result.error.clear();
    }
    else if (result.error.find("tangent") != std::string::npos) {
      result.status = IntersectionStatus::Tangent;
    }
  }
  else {
    result.status = IntersectionStatus::Success;
    auto accepted = [&](const double2 &ua, const double2 &ub) {
      return evaluate(*fa, *na, region_a, ma, ua, true).valid &&
             evaluate(*fb, *nb, region_b, mb, ub, true).valid;
    };
    auto unwrap = [](double2 from, double2 to, const Nurb &nu) {
      for (const int axis : IndexRange(2)) {
        if ((axis ? nu.flagv : nu.flagu) & CU_NURB_CYCLIC) {
          to[axis] -= std::round(to[axis] - from[axis]);
        }
      }
      return to;
    };
    auto trim_parameters = [](const NurbRegion &region,
                              const double2 &from,
                              const double2 &to,
                              Vector<double> &parameters) {
      const auto cross = [](const double2 &a, const double2 &b) { return a.x * b.y - a.y * b.x; };
      const double2 d = to - from;
      for (const auto &face : region.faces) {
        for (const auto &ring : face.rings) {
          for (const int i : ring.index_range()) {
            const double2 a(ring[i]), b(ring[(i + 1) % ring.size()]);
            const double2 midpoint = (from + to) * .5 - a;
            const int u = face.cyclic[0] ? int(std::round(midpoint.x)) : 0;
            const int v = face.cyclic[1] ? int(std::round(midpoint.y)) : 0;
            for (int du = u - int(face.cyclic[0]); du <= u + int(face.cyclic[0]); du++) {
              for (int dv = v - int(face.cyclic[1]); dv <= v + int(face.cyclic[1]); dv++) {
                const double2 p = a + double2(du, dv), e = b - a;
                const double det = cross(d, e);
                if (std::abs(det) < 1e-18) {
                  continue;
                }
                const double t = cross(p - from, e) / det, s = cross(p - from, d) / det;
                if (t > 0 && t < 1 && s >= 0 && s <= 1) {
                  parameters.append(t);
                }
              }
            }
          }
        }
      }
    };
    for (const EdSSIResult *branch = &traced; branch; branch = branch->next) {
      const int branch_start = result.curves.size();
      IntersectionCurve curve;
      auto flush = [&]() {
        if (curve.points.size() >= 2) {
          result.curves.append(std::move(curve));
        }
        curve = {};
      };
      auto append = [&](double2 ua, double2 ub) {
        const auto sa = evaluate(*fa, *na, region_a, ma, ua, true);
        const auto sb = evaluate(*fb, *nb, region_b, mb, ub, true);
        if (!sa.carrier_valid || !sb.carrier_valid) {
          return;
        }
        const double residual = math::distance(sa.position, sb.position);
        result.maximum_residual = std::max(result.maximum_residual, residual);
        const double3 point = (sa.position + sb.position) * .5;
        if (!curve.points.is_empty() && math::distance_squared(curve.points.last(), point) < 1e-24)
        {
          return;
        }
        curve.points.append(point);
        curve.uv_a.append(ua);
        curve.uv_b.append(ub);
      };
      bool clipped = false;
      const int segments = branch->closed ? branch->count : branch->count - 1;
      for (int i = 0; i < segments; i++) {
        const auto &p = branch->points[i];
        const auto &q = branch->points[(i + 1) % branch->count];
        const double2 pa(p.uv_a), pb(p.uv_b);
        const double2 qa = unwrap(pa, double2(q.uv_a), *na), qb = unwrap(pb, double2(q.uv_b), *nb);
        Vector<double> parameters{0, 1};
        trim_parameters(region_a, pa, qa, parameters);
        trim_parameters(region_b, pb, qb, parameters);
        std::sort(parameters.begin(), parameters.end());
        for (int k = 0; k + 1 < parameters.size(); k++) {
          const double t0 = parameters[k], t1 = parameters[k + 1];
          if (t1 - t0 < 1e-12) {
            continue;
          }
          const double mid = (t0 + t1) * .5;
          if (accepted(math::interpolate(pa, qa, mid), math::interpolate(pb, qb, mid))) {
            append(math::interpolate(pa, qa, t0), math::interpolate(pb, qb, t0));
            append(math::interpolate(pa, qa, t1), math::interpolate(pb, qb, t1));
          }
          else {
            clipped = true;
            flush();
          }
        }
      }
      curve.closed = branch->closed && !clipped;
      if (curve.closed && curve.points.size() > 2) {
        curve.points.remove_last();
        curve.uv_a.remove_last();
        curve.uv_b.remove_last();
      }
      flush();
      if (branch->closed && result.curves.size() > branch_start + 1) {
        auto &first = result.curves[branch_start];
        auto &last = result.curves.last();
        if (math::distance(first.points.first(), last.points.last()) <= tolerance) {
          last.points.extend(first.points.as_span().drop_front(1));
          last.uv_a.extend(first.uv_a.as_span().drop_front(1));
          last.uv_b.extend(first.uv_b.as_span().drop_front(1));
          first = std::move(last);
          result.curves.remove_last();
        }
      }
    }
    if (result.curves.is_empty()) {
      result.status = IntersectionStatus::Empty;
    }
    if (result.maximum_residual > tolerance) {
      result.status = IntersectionStatus::Failed;
      result.error = "Intersection residual exceeds the requested tolerance";
      result.curves.clear();
    }
  }
  ed_ssi_result_free(&traced);
  ed_sheet_node_surface_free(oa);
  ed_sheet_node_surface_free(ob);
  return result;
}

static bool add_event(PointIntersection &result, const PointEvent &event, const double tolerance)
{
  for (const auto &old : result.events) {
    if (std::abs(old.a - event.a) <= 1e-5 && std::abs(old.b - event.b) <= 1e-5 &&
        math::distance(old.position, event.position) <= tolerance * 2)
    {
      return false;
    }
  }
  result.events.append(event);
  return true;
}

static bool solve_columns(
    const double3 &a, const double3 &b, const double3 &c, const double3 &rhs, double3 &x)
{
  const double determinant = math::dot(a, math::cross(b, c));
  if (std::abs(determinant) < 1e-30 || !std::isfinite(determinant)) {
    return false;
  }
  x = double3(math::dot(rhs, math::cross(b, c)),
              math::dot(a, math::cross(rhs, c)),
              math::dot(a, math::cross(b, rhs))) /
      determinant;
  return finite(x);
}

PointIntersection intersect_curves(const Nurb &a,
                                   const float4x4 &ma,
                                   const Nurb &b,
                                   const float4x4 &mb,
                                   const double tolerance,
                                   const int samples)
{
  PointIntersection result;
  if (!(tolerance > 0 && std::isfinite(tolerance)) || !affine(ma) || !affine(mb)) {
    result.error = "Curve intersection requires affine inputs and positive finite tolerance";
    return result;
  }
  const int count = std::clamp(samples, 8, 128);
  bool valid = false;
  for (int i = 0; i <= count; i++) {
    if (sheet_solve_cancelled()) {
      result.events.clear();
      result.error = "Curve intersection cancelled";
      return result;
    }
    for (int j = 0; j <= count; j++) {
      double u = double(i) / count, v = double(j) / count;
      for (int step = 0; step < 64; step++) {
        const auto pa = evaluate_curve(a, ma, u), pb = evaluate_curve(b, mb, v);
        if (!pa.valid || !pb.valid) {
          break;
        }
        valid = true;
        const double3 delta = pa.position - pb.position;
        const double distance = math::length(delta);
        /* At tangency distance is quadratic in parameter error. Stopping at the
         * acceptance tolerance creates a cloud of distinct false crossing events.
         * Refine the stationary point first, then apply the user's tolerance. */
        if (distance <= std::max(1e-14, tolerance * 1e-7)) {
          break;
        }
        const double aa = math::dot(pa.derivative, pa.derivative) +
                          math::dot(pa.second_derivative, delta);
        const double bb = math::dot(pb.derivative, pb.derivative) -
                          math::dot(pb.second_derivative, delta);
        const double ab = -math::dot(pa.derivative, pb.derivative);
        const double ga = math::dot(pa.derivative, delta), gb = -math::dot(pb.derivative, delta);
        const double determinant = aa * bb - ab * ab;
        double2 change;
        if (determinant > 1e-24 * std::max(1.0, std::abs(aa * bb))) {
          change = double2(bb * ga - ab * gb, aa * gb - ab * ga) / determinant;
        }
        else {
          change = double2(ga / std::max(1e-20, math::length_squared(pa.derivative)),
                           gb / std::max(1e-20, math::length_squared(pb.derivative))) *
                   .5;
        }
        change *= std::min(1.0, .25 / std::max(1e-20, math::length(change)));
        bool moved = false;
        for (int back = 0; back < 12; back++) {
          const double2 next = math::clamp(double2(u, v) - change, double2(0), double2(1));
          const auto qa = evaluate_curve(a, ma, next.x), qb = evaluate_curve(b, mb, next.y);
          if (qa.valid && qb.valid && math::distance(qa.position, qb.position) < distance) {
            u = next.x;
            v = next.y;
            moved = true;
            break;
          }
          change *= .5;
        }
        if (!moved) {
          break;
        }
      }
      const auto pa = evaluate_curve(a, ma, u), pb = evaluate_curve(b, mb, v);
      if (pa.valid && pb.valid) {
        const double distance = math::distance(pa.position, pb.position);
        if (distance <= tolerance) {
          const bool tangent = math::length(math::cross(pa.tangent, pb.tangent)) < 1e-4;
          add_event(result,
                    {(pa.position + pb.position) * .5, u, v, double2(0), distance, tangent},
                    tolerance);
        }
      }
    }
  }
  if (!valid) {
    result.error = "A curve has invalid rational data";
    return result;
  }
  std::sort(result.events.begin(), result.events.end(), [](const auto &a, const auto &b) {
    return a.a < b.a;
  });
  result.status = result.events.is_empty() ? IntersectionStatus::Empty :
                                             IntersectionStatus::Success;
  if (!result.events.is_empty() && std::all_of(result.events.begin(),
                                               result.events.end(),
                                               [](const auto &e) { return e.tangent; }))
  {
    result.status = IntersectionStatus::Tangent;
    if (result.events.size() > 2) {
      const auto &first = result.events.first(), &last = result.events.last();
      if (math::distance(first.position, last.position) > tolerance * 8) {
        const auto middle_a = evaluate_curve(a, ma, (first.a + last.a) * .5);
        const auto middle_b = evaluate_curve(b, mb, (first.b + last.b) * .5);
        if (middle_a.valid && middle_b.valid &&
            math::distance(middle_a.position, middle_b.position) <= tolerance)
        {
          result.status = IntersectionStatus::Coincident;
          result.events.clear();
          result.error = "Coincident curve interval; no isolated intersection points returned";
        }
      }
    }
  }
  return result;
}

PointIntersection intersect_curve_face(const Nurb &curve,
                                       const float4x4 &mc,
                                       const Curve &body,
                                       const int face_id,
                                       const float4x4 &ms,
                                       const double tolerance,
                                       const int samples)
{
  PointIntersection result;
  const auto *face = face_by_id(const_cast<Curve *>(&body), face_id);
  const Nurb *nu = face ? nurb_at(const_cast<Curve *>(&body), face->nu_index) : nullptr;
  if (!nu || !affine(mc) || !affine(ms) || !(tolerance > 0 && std::isfinite(tolerance))) {
    result.error =
        "Curve-Face intersection requires a retained face, affine inputs and positive tolerance";
    return result;
  }
  NurbRegion region;
  region_add_face(const_cast<Curve *>(&body), region, face_id);
  const int count = std::clamp(samples, 8, 128);
  bool valid = false;
  for (int i = 0; i <= count; i++) {
    if (sheet_solve_cancelled()) {
      result.events.clear();
      result.error = "Curve-Face intersection cancelled";
      return result;
    }
    for (int u = 0; u <= 3; u++) {
      for (int v = 0; v <= 3; v++) {
        double3 at(double(i) / count, double(u) / 3, double(v) / 3);
        for (int step = 0; step < 64; step++) {
          const auto c = evaluate_curve(curve, mc, at.x);
          const auto s = evaluate(*face, *nu, region, ms, double2(at.y, at.z), true);
          if (!c.valid || !s.carrier_valid) {
            break;
          }
          valid = true;
          const double3 delta = c.position - s.position;
          const double distance = math::length(delta);
          if (distance <= std::max(1e-14, tolerance * 1e-7)) {
            break;
          }
          const double3 j0 = c.derivative, j1 = -s.du, j2 = -s.dv;
          const double damping = 1e-12 * std::max({math::length_squared(j0),
                                                   math::length_squared(j1),
                                                   math::length_squared(j2),
                                                   1e-12});
          double3 change;
          if (!solve_columns(j0, j1, j2, delta, change)) {
            if (!solve_columns(
                    double3(math::dot(j0, j0) + damping, math::dot(j1, j0), math::dot(j2, j0)),
                    double3(math::dot(j0, j1), math::dot(j1, j1) + damping, math::dot(j2, j1)),
                    double3(math::dot(j0, j2), math::dot(j1, j2), math::dot(j2, j2) + damping),
                    double3(math::dot(j0, delta), math::dot(j1, delta), math::dot(j2, delta)),
                    change))
            {
              break;
            }
          }
          change *= std::min(1.0, .25 / std::max(1e-20, math::length(change)));
          bool moved = false;
          for (int back = 0; back < 12; back++) {
            const double3 next = math::clamp(at - change, double3(0), double3(1));
            const auto qc = evaluate_curve(curve, mc, next.x);
            const auto qs = evaluate(*face, *nu, region, ms, double2(next.y, next.z), true);
            if (qc.valid && qs.carrier_valid &&
                math::distance(qc.position, qs.position) < distance)
            {
              at = next;
              moved = true;
              break;
            }
            change *= .5;
          }
          if (!moved) {
            break;
          }
        }
        const auto c = evaluate_curve(curve, mc, at.x);
        const auto s = evaluate(*face, *nu, region, ms, double2(at.y, at.z), true);
        if (c.valid && s.valid) {
          const double distance = math::distance(c.position, s.position);
          if (distance <= tolerance) {
            add_event(result,
                      {(c.position + s.position) * .5,
                       at.x,
                       0,
                       s.uv,
                       distance,
                       std::abs(math::dot(c.tangent, s.normal)) < 1e-4},
                      tolerance);
          }
        }
      }
    }
  }
  if (!valid) {
    result.error = "Invalid curve or degenerate face carrier";
    return result;
  }
  std::sort(result.events.begin(), result.events.end(), [](const auto &a, const auto &b) {
    return a.a < b.a;
  });
  result.status = result.events.is_empty() ? IntersectionStatus::Empty :
                                             IntersectionStatus::Success;
  if (!result.events.is_empty() && std::all_of(result.events.begin(),
                                               result.events.end(),
                                               [](const auto &e) { return e.tangent; }))
  {
    result.status = IntersectionStatus::Tangent;
    if (result.events.size() > 2 && result.events.last().a - result.events.first().a > .01 &&
        math::distance(result.events.first().position, result.events.last().position) >
            tolerance * 8)
    {
      result.status = IntersectionStatus::Coincident;
      result.events.clear();
      result.error = "Curve overlaps the face; no isolated intersection points returned";
    }
  }
  return result;
}

}  // namespace blender::sheet_query
