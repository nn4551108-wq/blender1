/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup geo
 *
 * Types shared by the shell fragments: the cut a boolean stages, the pair of coplanar surfaces, and the fillet and pull-face state.
 * Included by sheet_kernel.cc.
 */

#pragma once

#include "sheet_segments.inc"

/** A cut whose ends are on the edges of a face with more than one boundary cycle. */
struct LoopCut {
  Vector<float> pts;
  Vector<int> breaks;
  Vector<int> point_vertex_ids;
  Vector<SheetIntersectionUse> segment_uses;
  int v0 = 0, v1 = 0;
  /** Distinct SSI branches represented by this face path. */
  Vector<int> branch_ids;
};

/**
 * The exact line or circle of the other body's edge a cut on a shared plane was copied from.
 * Copied, not referenced: imprinting the faces before this one can split that curve.
 */
struct SheetCutSource {
  /** #CU_SHEET_CURVE_KIND_LINE or #CU_SHEET_CURVE_KIND_CIRCLE. */
  short kind = 0;
  double origin[3] = {0.0, 0.0, 0.0};
  double dir[3] = {0.0, 0.0, 0.0};
  double radius = 0.0;
};

/** `source` and the exact `curve` are one line, or one circle, to `tol`. Ranges do not count. */
static bool cut_source_is_curve(const SheetCutSource &source,
                                const CurveSheetCurve &curve,
                                const float tol)
{
  if (source.kind == 0 || source.kind != curve.curve_kind) {
    return false;
  }
  const double3 axis = math::normalize(double3(source.dir));
  if (std::fabs(std::fabs(math::dot(axis, math::normalize(double3(curve.curve_dir)))) - 1.0) >
      1.0e-5)
  {
    return false;
  }
  const double3 delta = double3(curve.curve_origin) - double3(source.origin);
  if (source.kind == CU_SHEET_CURVE_KIND_LINE) {
    return math::length(delta - axis * math::dot(delta, axis)) <= double(tol);
  }
  return std::fabs(source.radius - curve.curve_radius) <= double(tol) &&
         math::length(delta) <= double(tol);
}

struct SheetCut {
  int nu_index;
  int relation_id = 0;
  int branch_id = 0;
  int other_nu_index = -1;
  int v0 = 0;
  int v1 = 0;
  Vector<float> pts;
  /** Shared CurveSheet vertex identity at samples that are cut/cut intersections. */
  Vector<int> point_vertex_ids;
  Vector<int> breaks;
  Vector<SheetIntersectionUse> segment_uses;
  bool closed;
  /** Set for a cut copied from an edge with an exact kind. */
  SheetCutSource source;
};

/** Surfaces of the two bodies on one plane. */
struct CoplanarPair {
  int nu_a = -1;
  int nu_b = -1;
};

/**
 * A face of a straight edge seen across the edge: a line when the face is a plane, a circle
 * when it is a cylinder around an axis along the edge. Offsets are from a point of the edge.
 */
struct FilletFaceSection {
  bool round = false;
  /** Normal at the edge, either way round. For a cylinder it points away from the axis. */
  float3 normal;
  /** Axis of a cylinder in the plane across the edge, and its radius. */
  float3 center;
  float radius = 0.0f;
};

/** How the section of a fillet is carried along one edge of a chain. */
struct FilletSweep {
  /** False along a straight edge, true around the axis of a circular one. */
  bool turn = false;
  /** Point of the edge where the section is solved: station zero. */
  float3 origin;
  /** Straight edge: unit direction. Circular edge: unit axis, positive turns run along it. */
  float3 dir;
  /** A point on the axis of a circular edge. */
  float3 center;

  /** `p` carried by `s`: a distance along a straight edge, an angle around a circular one. */
  float3 carry(const float3 &p, const float s) const
  {
    if (!turn) {
      return p + dir * s;
    }
    const float3 r = p - center;
    const float c = cosf(s);
    const float sn = sinf(s);
    return center + r * c + math::cross(dir, r) * sn + dir * (math::dot(dir, r) * (1.0f - c));
  }

  /** Derivative of #carry by its station, at the carried point `q`. */
  float3 speed(const float3 &q) const
  {
    return turn ? math::cross(dir, q - center) : dir;
  }

  /** Station of a point of the edge. */
  float station(const float3 &p) const
  {
    if (!turn) {
      return math::dot(p - origin, dir);
    }
    float3 a = origin - center;
    float3 b = p - center;
    a -= dir * math::dot(a, dir);
    b -= dir * math::dot(b, dir);
    return atan2f(math::dot(math::cross(a, b), dir), math::dot(a, b));
  }

  /** Unit tangent of the edge at station zero. */
  float3 tangent() const
  {
    return turn ? math::normalize(math::cross(dir, origin - center)) : dir;
  }

  /** Distance of `p` from the axis of a circular edge. */
  float axis_distance(const float3 &p) const
  {
    const float3 r = p - center;
    return math::length(r - dir * math::dot(r, dir));
  }
};

/** Section of a fillet face: offsets from the edge and rational weights. */
struct FilletSection {
  int count = 0;
  float3 off[3];
  float weight[3] = {1.0f, 1.0f, 1.0f};
  /** Center of a round section, offset like `off`, and its radius. Unset for a chamfer. */
  float3 center = float3(0.0f);
  float radius = 0.0f;

  float3 at(const float v) const
  {
    if (count == 2) {
      return math::interpolate(off[0], off[1], v);
    }
    const float b0 = (1.0f - v) * (1.0f - v) * weight[0];
    const float b1 = 2.0f * v * (1.0f - v) * weight[1];
    const float b2 = v * v * weight[2];
    return (off[0] * b0 + off[1] * b1 + off[2] * b2) / (b0 + b1 + b2);
  }
};

/** One end of the filleted edge. */
struct FilletEnd {
  /** The corner the fillet takes away. */
  int vert = 0;
  /** Coedges of face A and face B at that corner, and the face and loop beyond them. */
  CurveSheetEdge *on_a = nullptr;
  CurveSheetEdge *on_b = nullptr;
  CurveSheetFace *face = nullptr;
  int loop_id = 0;
  /**
   * End section from face A (v = 0) to face B (v = 1): points, place along the edge, and
   * UV on the end face.
   */
  Vector<float3> co;
  Vector<float> lambda;
  Vector<float> v;
  Vector<float2> uv;
};

