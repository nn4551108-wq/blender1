/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 *
 * Reference mesh and SI material for a pattern piece.
 * Placement is a rigid table motion and is not baked into rest lengths.
 */

#include <algorithm>
#include <cmath>

#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"

#include "BKE_garment.hh"
#include "BKE_sketch_geom.hh"

#include "garment_internal.hh"

namespace blender {

geometry::GEO_GarmentMaterial BKE_garment_material_from_profile(const FabricPhysicalProfile &profile)
{
  geometry::GEO_GarmentMaterial material;
  material.density_kg_m2 = profile.areal_density;
  material.thickness_m = profile.thickness_mm * 1.0e-3;
  material.warp_n_per_m = profile.warp;
  material.weft_n_per_m = profile.weft;
  material.shear_n_per_m = profile.shear;
  material.bend_n_m = profile.bend;
  material.friction = profile.friction;
  material.source = profile.source;
  material.calibration_version = profile.calibration_version;
  return material;
}

static const GarmentPiece *garment_sim_piece(const GarmentDocument *document, const int piece_id)
{
  if (document == nullptr) {
    return nullptr;
  }
  for (const GarmentPiece &piece : document->pieces) {
    if (piece.id == piece_id) {
      return &piece;
    }
  }
  return nullptr;
}

struct SimSample {
  double2 p = {0.0, 0.0};
  int entity_uid = 0;
  double directed_frac = 0.0;
  double loop_param = 0.0;
};

static bool sim_curve(const Sketch *sketch, const int entity_uid, SketchCurve &r_curve)
{
  if (sketch == nullptr || sketch->entities == nullptr) {
    return false;
  }
  for (int i = 0; i < sketch->entities_num; i++) {
    if (sketch->entities[i].uid == entity_uid) {
      return BKE_sketch_curve_build(sketch, i, r_curve) && r_curve.valid();
    }
  }
  return false;
}

static double2 sim_at(const SketchCurve &curve, const GarmentGeometryRef &ref, const double directed_frac)
{
  const double span = ref.interval_end - ref.interval_start;
  const double along = (ref.direction == GARMENT_CURVE_DIRECTION_REVERSE) ? (1.0 - directed_frac) :
                                                                            directed_frac;
  return curve.eval(curve.at_frac(ref.interval_start + along * span));
}

static bool sim_collect(const Sketch *sketch,
                        const Span<const GarmentGeometryRef *> refs,
                        const double target_mm,
                        const bool closed,
                        Vector<SimSample> &r_samples)
{
  r_samples.clear();
  if (refs.is_empty()) {
    return false;
  }
  for (const GarmentGeometryRef *ref : refs) {
    if (ref == nullptr || (ref->flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    SketchCurve curve;
    if (!sim_curve(sketch, ref->entity_uid, curve)) {
      return false;
    }
    const double span = std::abs(ref->interval_end - ref->interval_start);
    const double length = std::max(curve.length * span, 0.0);
    const int segments = std::max(1, int(std::ceil(length / std::max(target_mm, 1.0e-3))));
    const int last = closed ? segments : segments;
    for (int i = 0; i < last; i++) {
      if (!closed && ref == refs.last() && i == segments) {
        break;
      }
      const double frac = double(i) / double(segments);
      SimSample sample;
      sample.p = sim_at(curve, *ref, frac);
      sample.entity_uid = ref->entity_uid;
      sample.directed_frac = frac;
      if (!r_samples.is_empty()) {
        const double dx = sample.p.x - r_samples.last().p.x;
        const double dy = sample.p.y - r_samples.last().p.y;
        if (dx * dx + dy * dy < 1.0e-8) {
          continue;
        }
      }
      r_samples.append(sample);
    }
    if (!closed) {
      SimSample end;
      end.p = sim_at(curve, *ref, 1.0);
      end.entity_uid = ref->entity_uid;
      end.directed_frac = 1.0;
      r_samples.append(end);
    }
  }
  if (closed && r_samples.size() >= 2) {
    const double dx = r_samples.last().p.x - r_samples[0].p.x;
    const double dy = r_samples.last().p.y - r_samples[0].p.y;
    if (dx * dx + dy * dy < 1.0e-8 && r_samples.last().entity_uid == r_samples[0].entity_uid) {
      r_samples.remove_last();
    }
  }
  return r_samples.size() >= (closed ? 3 : 2);
}

/** Two outline points this close are one. */
constexpr double SIM_JOIN_MM = 0.05;

/**
 * The outer references chained into one loop, each walked the way the loop goes: from the
 * first reference as stored, each next one the reference that starts or ends where the last
 * one ends. An unfolded piece lists its mirrored edges after the originals and running the
 * other way round, so the stored order is not the loop. When the references do not chain, they
 * stay as stored.
 */
static Vector<GarmentGeometryRef> sim_chain_outer(const Sketch *sketch,
                                                  const Span<const GarmentGeometryRef *> refs)
{
  Vector<GarmentGeometryRef> stored;
  for (const GarmentGeometryRef *ref : refs) {
    stored.append(*ref);
  }
  if (stored.size() < 2) {
    return stored;
  }
  struct End {
    double2 start;
    double2 end;
  };
  Vector<End> ends;
  for (const GarmentGeometryRef &ref : stored) {
    SketchCurve curve;
    if (!sim_curve(sketch, ref.entity_uid, curve)) {
      return stored;
    }
    GarmentGeometryRef forward = ref;
    forward.direction = GARMENT_CURVE_DIRECTION_FORWARD;
    ends.append({sim_at(curve, forward, 0.0), sim_at(curve, forward, 1.0)});
  }
  Vector<GarmentGeometryRef> chain;
  Vector<bool> used(stored.size(), false);
  chain.append(stored[0]);
  used[0] = true;
  auto walk_end = [&](const int i, const int direction) {
    return direction == GARMENT_CURVE_DIRECTION_REVERSE ? ends[i].start : ends[i].end;
  };
  int last = 0;
  for (int step = 1; step < stored.size(); step++) {
    const double2 at = walk_end(last, chain.last().direction);
    int found = -1;
    int direction = GARMENT_CURVE_DIRECTION_FORWARD;
    for (const int i : stored.index_range()) {
      if (used[i]) {
        continue;
      }
      if (math::distance(ends[i].start, at) <= SIM_JOIN_MM) {
        found = i;
        direction = GARMENT_CURVE_DIRECTION_FORWARD;
        break;
      }
      if (math::distance(ends[i].end, at) <= SIM_JOIN_MM) {
        found = i;
        direction = GARMENT_CURVE_DIRECTION_REVERSE;
        break;
      }
    }
    if (found < 0) {
      return stored;
    }
    GarmentGeometryRef next = stored[found];
    next.direction = direction;
    chain.append(next);
    used[found] = true;
    last = found;
  }
  return chain;
}

/** Which way the loop walks entity \a entity_uid. */
static int sim_walk_direction(const Span<GarmentGeometryRef> chain, const int entity_uid)
{
  for (const GarmentGeometryRef &ref : chain) {
    if (ref.entity_uid == entity_uid) {
      return ref.direction;
    }
  }
  return GARMENT_CURVE_DIRECTION_FORWARD;
}

/** A fraction of an entity as a fraction of its walk along the loop. */
static double sim_walked(const int direction, const double fraction)
{
  return direction == GARMENT_CURVE_DIRECTION_REVERSE ? 1.0 - fraction : fraction;
}

static void sim_loop_params(Vector<SimSample> &samples, const bool closed)
{
  const int n = int(samples.size());
  if (n == 0) {
    return;
  }
  Vector<double> cum;
  cum.append(0.0);
  double length = 0.0;
  const int edges = closed ? n : n - 1;
  for (int i = 0; i < edges; i++) {
    const double2 &a = samples[i].p;
    const double2 &b = samples[(i + 1) % n].p;
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    length += std::sqrt(dx * dx + dy * dy);
    cum.append(length);
  }
  if (!(length > 0.0)) {
    return;
  }
  for (int i = 0; i < n; i++) {
    samples[i].loop_param = cum[i] / length;
  }
}

static bool sim_param_on_entity(const Span<SimSample> samples,
                                const int entity_uid,
                                const double directed_frac,
                                const bool closed,
                                double &r_param)
{
  int first = -1;
  int last = -1;
  for (int i = 0; i < samples.size(); i++) {
    if (samples[i].entity_uid != entity_uid) {
      continue;
    }
    if (first < 0) {
      first = i;
    }
    last = i;
  }
  if (first < 0) {
    return false;
  }
  const int end_index = closed ? (last + 1) % int(samples.size()) : std::min(last + 1, int(samples.size()) - 1);
  const double p0 = samples[first].loop_param;
  double p1 = samples[end_index].loop_param;
  if (closed && end_index == 0) {
    p1 = 1.0;
  }
  const double f0 = samples[first].directed_frac;
  const double f1 = (end_index == last) ? samples[last].directed_frac : 1.0;
  const double denom = f1 - f0;
  const double t = (std::abs(denom) > 1.0e-12) ? (directed_frac - f0) / denom : 0.0;
  r_param = p0 + std::clamp(t, 0.0, 1.0) * (p1 - p0);
  return true;
}

bool BKE_garment_piece_reference_mesh(const GarmentDocument *document,
                                      const int piece_id,
                                      const double target_edge_mm,
                                      geometry::GEO_GarmentMesh &r_mesh)
{
  r_mesh = geometry::GEO_GarmentMesh();
  const GarmentPiece *piece = garment_sim_piece(document, piece_id);
  const Sketch *sketch = garment_bound_sketch(document, piece_id);
  if (piece == nullptr || sketch == nullptr) {
    return false;
  }
  Vector<const GarmentGeometryRef *> outer;
  Vector<const GarmentGeometryRef *> holes;
  Vector<const GarmentGeometryRef *> internal;
  for (const GarmentGeometryRef &ref : piece->refs) {
    if ((ref.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    if (ref.role == GARMENT_REF_OUTER) {
      outer.append(&ref);
    }
    else if (ref.role == GARMENT_REF_HOLE) {
      holes.append(&ref);
    }
    else if (ref.role == GARMENT_REF_INTERNAL) {
      internal.append(&ref);
    }
  }
  const Vector<GarmentGeometryRef> outer_chain = sim_chain_outer(sketch, outer);
  Vector<const GarmentGeometryRef *> outer_walk;
  for (const GarmentGeometryRef &ref : outer_chain) {
    outer_walk.append(&ref);
  }
  Vector<SimSample> outer_samples;
  if (!sim_collect(sketch, outer_walk, target_edge_mm, true, outer_samples)) {
    return false;
  }
  sim_loop_params(outer_samples, true);

  Vector<Vector<const GarmentGeometryRef *>> hole_groups;
  for (const GarmentGeometryRef *ref : holes) {
    bool split = hole_groups.is_empty();
    if (!split) {
      SketchCurve previous_curve;
      SketchCurve next_curve;
      const GarmentGeometryRef *previous = hole_groups.last().last();
      split = !sim_curve(sketch, previous->entity_uid, previous_curve) ||
              !sim_curve(sketch, ref->entity_uid, next_curve);
      if (!split) {
        const double2 end = sim_at(previous_curve, *previous, 1.0);
        const double2 begin = sim_at(next_curve, *ref, 0.0);
        const double dx = end.x - begin.x;
        const double dy = end.y - begin.y;
        split = dx * dx + dy * dy > 1.0;
      }
    }
    if (split) {
      hole_groups.append({});
    }
    hole_groups.last().append(ref);
  }
  Vector<Vector<SimSample>> hole_samples;
  for (const Vector<const GarmentGeometryRef *> &group : hole_groups) {
    Vector<SimSample> samples;
    if (!sim_collect(sketch, group, target_edge_mm, true, samples)) {
      return false;
    }
    hole_samples.append(std::move(samples));
  }
  Vector<Vector<SimSample>> internal_samples;
  for (const GarmentGeometryRef *ref : internal) {
    Vector<const GarmentGeometryRef *> one;
    one.append(ref);
    Vector<SimSample> samples;
    if (!sim_collect(sketch, one, target_edge_mm, false, samples)) {
      return false;
    }
    internal_samples.append(std::move(samples));
  }

  Vector<double2> outer_pts;
  for (const SimSample &sample : outer_samples) {
    outer_pts.append(sample.p);
  }
  Vector<int> hole_offsets;
  Vector<double2> hole_pts;
  hole_offsets.append(0);
  for (const Vector<SimSample> &hole : hole_samples) {
    for (const SimSample &sample : hole) {
      hole_pts.append(sample.p);
    }
    hole_offsets.append(int(hole_pts.size()));
  }
  Vector<int> internal_offsets;
  Vector<double2> internal_pts;
  internal_offsets.append(0);
  for (const Vector<SimSample> &line : internal_samples) {
    for (const SimSample &sample : line) {
      internal_pts.append(sample.p);
    }
    internal_offsets.append(int(internal_pts.size()));
  }

  Vector<geometry::GEO_GarmentSeamMark> seams;
  for (const GarmentSeam &seam : document->seams) {
    const GarmentSeamInterval *intervals[] = {nullptr, nullptr};
    (void)intervals;
    auto consider = [&](const ListBaseT<GarmentSeamInterval> &side) {
      for (const GarmentSeamInterval &interval : side) {
        if (interval.piece_id != piece_id || (interval.flags & GARMENT_LINK_INVALID) != 0) {
          continue;
        }
        /* Loop parameters of the interval's ends, a at its start and b at its end. */
        const int walk = sim_walk_direction(outer_chain, interval.entity_uid);
        double a = 0.0;
        double b = 0.0;
        if (!sim_param_on_entity(outer_samples,
                                 interval.entity_uid,
                                 sim_walked(walk, interval.interval_start),
                                 true,
                                 a) ||
            !sim_param_on_entity(outer_samples,
                                 interval.entity_uid,
                                 sim_walked(walk, interval.interval_end),
                                 true,
                                 b))
        {
          continue;
        }
        geometry::GEO_GarmentSeamMark mark;
        mark.loop_index = 0;
        mark.seam_id = seam.id;
        if (interval.direction == GARMENT_CURVE_DIRECTION_REVERSE) {
          mark.param_start = b;
          mark.param_end = a;
        }
        else {
          mark.param_start = a;
          mark.param_end = b;
        }
        seams.append(mark);
      }
    };
    consider(seam.side_a);
    consider(seam.side_b);
  }

  Vector<geometry::GEO_GarmentNotchMark> notches;
  for (const GarmentNotch &notch : document->notches) {
    if (notch.piece_id != piece_id || (notch.flags & GARMENT_LINK_INVALID) != 0) {
      continue;
    }
    GarmentNotchPlace place;
    if (!BKE_garment_notch_locate(document, &notch, place) || !place.ok) {
      continue;
    }
    double param = 0.0;
    const int walk = sim_walk_direction(outer_chain, notch.entity_uid);
    if (!sim_param_on_entity(
            outer_samples, notch.entity_uid, sim_walked(walk, place.arc_ratio), true, param))
    {
      continue;
    }
    geometry::GEO_GarmentNotchMark mark;
    mark.loop_index = 0;
    mark.loop_param = param;
    mark.notch_id = notch.id;
    notches.append(mark);
  }

  geometry::GEO_GarmentMeshBuild build;
  build.outer_mm = outer_pts;
  build.hole_offsets = hole_offsets;
  build.hole_points_mm = hole_pts;
  build.internal_offsets = internal_offsets;
  build.internal_points_mm = internal_pts;
  build.grain_angle_deg = piece->grain_angle_deg;
  build.target_edge_mm = target_edge_mm;
  build.areal_density_kg_m2 = document->fabric.areal_density;
  build.notches = notches;
  build.seams = seams;
  return geometry::GEO_garment_mesh_build(build, r_mesh);
}

}  // namespace blender
