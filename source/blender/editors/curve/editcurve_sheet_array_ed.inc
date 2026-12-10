/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/**
 * Whole-body Sheet arrays. Layout is evaluated in the seed's local coordinates; every output
 * gets private Curve data and a normal Sheet rebuild before the group is committed.
 */

#include "BKE_collection.hh"
#include "BKE_curve.hh"
#include "BKE_layer.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_object.hh"

#include "BLI_math_axis_angle_types.hh"
#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"

static constexpr int sheet_array_max_instances = 512;
static constexpr int sheet_array_rectangular_stride = 512;
static constexpr int sheet_array_instance_was_hidden = 1 << 1;
static constexpr int sheet_array_instance_visibility_managed = 1 << 2;
static constexpr int sheet_array_instance_was_render_hidden = 1 << 3;

struct SheetArrayPlacement {
  int index = 0;
  float4x4 transform = float4x4::identity();
};

struct SheetArrayPathFrame {
  double factor = 0.0;
  double arc = 0.0;
  double3 point = double3(0.0);
  double3 tangent = double3(0.0, 0.0, 1.0);
  double3 x = double3(1.0, 0.0, 0.0);
  double3 y = double3(0.0, 1.0, 0.0);
};

struct SheetArrayPathTable {
  sheet_query::RationalCurve curve;
  Vector<SheetArrayPathFrame> frames;
  double length = 0.0;
  bool cyclic = false;
};

static bool sheet_array_finite(const float value)
{
  return std::isfinite(value);
}

static bool sheet_array_vector_finite(const float3 &vector)
{
  return sheet_array_finite(vector.x) && sheet_array_finite(vector.y) &&
         sheet_array_finite(vector.z);
}

static bool sheet_array_matrix_finite(const float4x4 &matrix)
{
  for (int col = 0; col < 4; col++) {
    for (int row = 0; row < 4; row++) {
      if (!sheet_array_finite(matrix[col][row])) {
        return false;
      }
    }
  }
  return true;
}

static float4x4 sheet_array_translation(const float3 &translation)
{
  return math::from_location<float4x4>(translation);
}

static float3x3 sheet_array_axis_rotation(const float3 &axis, const float angle)
{
  if (math::length_squared(axis) < 1.0e-12f) {
    return float3x3::identity();
  }
  return math::from_rotation<float3x3>(math::AxisAngle(math::normalize(axis), angle));
}

static float4x4 sheet_array_rotation_about(const float3 &point,
                                           const float3 &axis,
                                           const float angle)
{
  float4x4 rotation = float4x4::identity();
  const float3x3 rotation3 = sheet_array_axis_rotation(axis, angle);
  for (int col = 0; col < 3; col++) {
    for (int row = 0; row < 3; row++) {
      rotation[col][row] = rotation3[col][row];
    }
  }
  return sheet_array_translation(point) * rotation * sheet_array_translation(-point);
}

static std::string sheet_array_output_name(const Object &seed, const int index)
{
  return fmt::format("{} Array {}{:03}", seed.id.name + 2, index < 0 ? "-" : "", std::abs(index));
}

static bool sheet_array_index_suppressed(const CurveHistStep &step, const int index)
{
  for (const CurveHistArrayInstance &instance : step.sheet_array_instances) {
    if (instance.index == index) {
      return (instance.flag & CU_SHEET_ARRAY_INSTANCE_SUPPRESSED) != 0;
    }
  }
  return false;
}

static CurveHistArrayInstance *sheet_array_instance_find(CurveHistStep &step, const int index)
{
  for (CurveHistArrayInstance &instance : step.sheet_array_instances) {
    if (instance.index == index) {
      return &instance;
    }
  }
  return nullptr;
}

static Object *sheet_array_instance_object(const CurveHistStep &step, const int index)
{
  for (const CurveHistArrayInstance &instance : step.sheet_array_instances) {
    if (instance.index == index) {
      return instance.object;
    }
  }
  return nullptr;
}

static void sheet_array_object_refresh_visibility(bContext *C, Object *object)
{
  Main *bmain = CTX_data_main(C);
  Scene *scene = CTX_data_scene(C);
  ViewLayer *view_layer = CTX_data_view_layer(C);
  BKE_view_layer_synced_ensure(*bmain, scene, view_layer);
  if (Base *base = BKE_view_layer_base_find(view_layer, object)) {
    BKE_base_eval_flags(base);
  }
  DEG_id_tag_update(&object->id, ID_RECALC_SYNC_TO_EVAL);
}

static void sheet_array_object_visibility(bContext *C,
                                          Object *object,
                                          int &r_flags,
                                          const bool hidden)
{
  if (object == nullptr) {
    return;
  }
  if (hidden) {
    if ((r_flags & sheet_array_instance_visibility_managed) == 0) {
      SET_FLAG_FROM_TEST(r_flags,
                         (object->visibility_flag & OB_HIDE_VIEWPORT) != 0,
                         sheet_array_instance_was_hidden);
      SET_FLAG_FROM_TEST(r_flags,
                         (object->visibility_flag & OB_HIDE_RENDER) != 0,
                         sheet_array_instance_was_render_hidden);
      r_flags |= sheet_array_instance_visibility_managed;
    }
    object->visibility_flag |= OB_HIDE_VIEWPORT | OB_HIDE_RENDER;
  }
  else if (r_flags & sheet_array_instance_visibility_managed) {
    SET_FLAG_FROM_TEST(object->visibility_flag,
                       (r_flags & sheet_array_instance_was_hidden) != 0,
                       OB_HIDE_VIEWPORT);
    SET_FLAG_FROM_TEST(object->visibility_flag,
                       (r_flags & sheet_array_instance_was_render_hidden) != 0,
                       OB_HIDE_RENDER);
    r_flags &= ~(sheet_array_instance_visibility_managed | sheet_array_instance_was_hidden |
                 sheet_array_instance_was_render_hidden);
  }
  sheet_array_object_refresh_visibility(C, object);
}

void ed_sheet_array_set_step_suppressed(bContext *C, CurveHistStep *step, const bool suppressed)
{
  if (step == nullptr || step->type != CU_HIST_SHEET_ARRAY) {
    return;
  }
  for (CurveHistArrayInstance &instance : step->sheet_array_instances) {
    sheet_array_object_visibility(C, instance.object, instance.flag, suppressed);
  }
}

static bool sheet_array_layout_closed(const SheetArrayParams &params,
                                      const CurveHistStep *step,
                                      SheetArrayPathTable *path,
                                      Vector<SheetArrayPlacement> &r_placements,
                                      std::string &r_error);

static bool sheet_array_path_build(const CurveHistStep &step,
                                   Object *seed,
                                   SheetArrayPathTable &r_path,
                                   std::string &r_error)
{
  const CurveHistInput *path_input = nullptr;
  for (const CurveHistInput &input : step.inputs) {
    if (input.role == CU_HIST_INPUT_ROLE_ARRAY_PATH) {
      path_input = &input;
      break;
    }
  }
  if (path_input == nullptr || path_input->ob == nullptr || path_input->ob->data == nullptr) {
    r_error = "The Array path input is missing";
    return false;
  }
  Object *path_object = path_input->ob;
  if (!ELEM(path_object->type, OB_SURF, OB_CURVES_LEGACY)) {
    r_error = "The Array path must be a NURBS curve or CurveSheet edge";
    return false;
  }
  Curve *path_curve = id_cast<Curve *>(path_object->data);
  Nurb *edge_curve = nullptr;
  Nurb *path_nurb = nullptr;
  if (step.sheet_array_path_edge_id != 0) {
    int path_edge_id = step.sheet_array_path_edge_id;
    if (!BLI_listbase_is_empty(&step.refs)) {
      int lost = 0;
      const Vector<int> ids = sheet_query::resolve_refs(
          *path_curve, sheet_op::step_refs(step), lost);
      if (lost != 0 || ids.size() != 1) {
        r_error = "The referenced CurveSheet path edge is gone";
        return false;
      }
      path_edge_id = ids[0];
    }
    bool edge_exists = false;
    for (const CurveSheetEdge &edge : path_curve->sheet_edges) {
      edge_exists |= edge.edge_id == path_edge_id;
    }
    if (!edge_exists) {
      r_error = "The referenced CurveSheet path edge is gone";
      return false;
    }
    int kind = 0;
    bool sampled = false;
    edge_curve = sheet_query::edge_curve(*path_curve, path_edge_id, kind, sampled);
    if (edge_curve == nullptr || edge_curve->pntsv > 1) {
      BKE_nurb_free(edge_curve);
      r_error = "The referenced path edge is not a usable NURBS curve";
      return false;
    }
    path_nurb = edge_curve;
  }
  else {
    int index = 0;
    for (Nurb &nu : path_curve->nurb) {
      if (index == path_input->nu_index) {
        path_nurb = &nu;
        break;
      }
      index++;
    }
    if (path_nurb == nullptr || path_nurb->pntsv > 1) {
      r_error = "The selected NURBS path spline is gone";
      return false;
    }
  }

  r_path.cyclic = (path_nurb->flagu & CU_NURB_CYCLIC) != 0;
  const float4x4 path_to_seed = math::invert(seed->object_to_world()) *
                                path_object->object_to_world();
  r_path.curve = sheet_query::prepare_curve(*path_nurb, path_to_seed);
  if (edge_curve != nullptr) {
    BKE_nurb_free(edge_curve);
  }
  if (!r_path.curve.valid || r_path.curve.spans.is_empty()) {
    r_error = "Could not evaluate the Array path curve";
    return false;
  }
  constexpr int samples = 512;
  r_path.frames.resize(samples + 1);
  for (int i = 0; i <= samples; i++) {
    SheetArrayPathFrame &frame = r_path.frames[i];
    frame.factor = double(i) / samples;
    frame.point = sheet_query::evaluate_curve(r_path.curve, frame.factor);
    if (i > 0) {
      frame.arc = r_path.frames[i - 1].arc +
                  math::distance(frame.point, r_path.frames[i - 1].point);
    }
  }
  r_path.length = r_path.frames.last().arc;
  if (!(r_path.length > 1.0e-9) || !std::isfinite(r_path.length)) {
    r_error = "The Array path has no measurable length";
    return false;
  }

  /* Use the bounded NURBS length for station spacing, then scale the sampled table used for
   * inexpensive frame lookup. This distributes the small approximation error across the path. */
  const double length_tolerance = std::max(double(id_cast<Curve *>(seed->data)->sheet_tol) * 0.001,
                                           1.0e-7);
  const sheet_query::CurveMetric measured_length = sheet_query::curve_length_parameter(
      r_path.curve, 1.0, true, length_tolerance, 8192);
  if (!measured_length.valid || !(measured_length.total_length > 1.0e-9) ||
      !std::isfinite(measured_length.total_length))
  {
    r_error = "Could not measure the Array path length";
    return false;
  }
  const double polyline_length = r_path.length;
  r_path.length = measured_length.total_length;
  const double arc_scale = r_path.length / polyline_length;
  for (SheetArrayPathFrame &frame : r_path.frames) {
    frame.arc *= arc_scale;
  }

  for (int i = 0; i <= samples; i++) {
    SheetArrayPathFrame &frame = r_path.frames[i];
    const int before = std::max(i - 1, 0);
    const int after = std::min(i + 1, samples);
    double3 tangent = r_path.frames[after].point - r_path.frames[before].point;
    if (math::length(tangent) < 1.0e-10) {
      if (i > 0) {
        tangent = r_path.frames[i - 1].tangent;
      }
      else {
        tangent = double3(0.0, 0.0, 1.0);
      }
    }
    frame.tangent = math::normalize(tangent);
    if (i == 0) {
      double3 up(step.sheet_array_up[0], step.sheet_array_up[1], step.sheet_array_up[2]);
      if (math::length(up) < 1.0e-10) {
        up = double3(0.0, 0.0, 1.0);
      }
      up = math::normalize(up);
      double3 x = up - frame.tangent * math::dot(up, frame.tangent);
      if (math::length(x) < 1.0e-8) {
        const double3 fallback = (fabs(frame.tangent.z) < 0.8) ? double3(0.0, 0.0, 1.0) :
                                                                 double3(0.0, 1.0, 0.0);
        x = fallback - frame.tangent * math::dot(fallback, frame.tangent);
      }
      frame.x = math::normalize(x);
    }
    else {
      const SheetArrayPathFrame &previous = r_path.frames[i - 1];
      const double3 rotation_axis = math::cross(previous.tangent, frame.tangent);
      double3 x = previous.x;
      if (math::length(rotation_axis) > 1.0e-9) {
        const double axis_length = math::length(rotation_axis);
        const double3 axis = rotation_axis / axis_length;
        const double angle = atan2(axis_length, math::dot(previous.tangent, frame.tangent));
        x = x * cos(angle) + math::cross(axis, x) * sin(angle) +
            axis * math::dot(axis, x) * (1.0 - cos(angle));
      }
      x -= frame.tangent * math::dot(x, frame.tangent);
      if (math::length(x) < 1.0e-8) {
        r_error = "The Array path frame became singular";
        return false;
      }
      frame.x = math::normalize(x);
    }
    frame.y = math::normalize(math::cross(frame.tangent, frame.x));
  }

  /* Parallel transport around a closed path can accumulate a residual roll. Spread its inverse
   * across the path so the frame at the seam agrees with the initial frame. */
  if (r_path.cyclic) {
    const SheetArrayPathFrame &first = r_path.frames.first();
    SheetArrayPathFrame &last = r_path.frames.last();
    const double seam_angle = atan2(math::dot(last.tangent, math::cross(last.x, first.x)),
                                    math::dot(last.x, first.x));
    for (SheetArrayPathFrame &frame : r_path.frames) {
      const double angle = seam_angle * (frame.arc / r_path.length);
      frame.x = frame.x * cos(angle) + math::cross(frame.tangent, frame.x) * sin(angle) +
                frame.tangent * math::dot(frame.tangent, frame.x) * (1.0 - cos(angle));
      frame.x = math::normalize(frame.x - frame.tangent * math::dot(frame.x, frame.tangent));
      frame.y = math::normalize(math::cross(frame.tangent, frame.x));
    }
  }
  return true;
}

static SheetArrayPathFrame sheet_array_path_frame_at(const SheetArrayPathTable &path,
                                                     const double factor)
{
  const auto interpolate_tangent =
      [](const SheetArrayPathFrame &a, const SheetArrayPathFrame &b, const double fraction) {
        const double cosine = std::clamp(math::dot(a.tangent, b.tangent), -1.0, 1.0);
        double3 axis = math::cross(a.tangent, b.tangent);
        const double sine = math::length(axis);
        double angle = 0.0;
        if (sine > 1.0e-10) {
          axis /= sine;
          angle = atan2(sine, cosine);
        }
        else if (cosine < 0.0) {
          axis = a.x - a.tangent * math::dot(a.x, a.tangent);
          if (math::length(axis) < 1.0e-8) {
            const double3 fallback = (fabs(a.tangent.x) < 0.8) ? double3(1.0, 0.0, 0.0) :
                                                                 double3(0.0, 1.0, 0.0);
            axis = fallback - a.tangent * math::dot(fallback, a.tangent);
          }
          axis = math::normalize(axis);
          angle = 3.14159265358979323846;
        }
        else {
          return a.tangent;
        }
        const double step_angle = angle * fraction;
        return math::normalize(a.tangent * cos(step_angle) +
                               math::cross(axis, a.tangent) * sin(step_angle) +
                               axis * math::dot(axis, a.tangent) * (1.0 - cos(step_angle)));
      };
  const double clamped = std::clamp(factor, 0.0, 1.0);
  const double scaled = clamped * (path.frames.size() - 1);
  const int index = std::min(int(scaled), int(path.frames.size()) - 2);
  const double fraction = scaled - index;
  SheetArrayPathFrame frame;
  frame.factor = clamped;
  frame.point = sheet_query::evaluate_curve(path.curve, clamped);
  frame.arc = math::interpolate(path.frames[index].arc, path.frames[index + 1].arc, fraction);
  frame.tangent = interpolate_tangent(path.frames[index], path.frames[index + 1], fraction);
  frame.x = math::interpolate(path.frames[index].x, path.frames[index + 1].x, fraction);
  frame.x -= frame.tangent * math::dot(frame.x, frame.tangent);
  if (math::length(frame.x) < 1.0e-8) {
    frame.x = path.frames[index].x -
              frame.tangent * math::dot(path.frames[index].x, frame.tangent);
  }
  frame.x = math::normalize(frame.x);
  frame.y = math::normalize(math::cross(frame.tangent, frame.x));
  return frame;
}

static bool sheet_array_path_at_arc(const SheetArrayPathTable &path,
                                    const double arc,
                                    SheetArrayPathFrame &r_frame)
{
  if (path.cyclic) {
    double wrapped = fmod(arc, path.length);
    if (wrapped < 0.0) {
      wrapped += path.length;
    }
    /* Normalized NURBS parameters are not proportional to traveled distance, even on a cyclic
     * curve. Use the same arc table as an open path after wrapping the station. */
    if (wrapped <= 1.0e-12) {
      r_frame = path.frames.first();
      return true;
    }
    const auto it = std::lower_bound(
        path.frames.begin(),
        path.frames.end(),
        wrapped,
        [](const SheetArrayPathFrame &frame, double d) { return frame.arc < d; });
    if (it == path.frames.begin()) {
      r_frame = *it;
      return true;
    }
    if (it == path.frames.end()) {
      r_frame = path.frames.last();
      return true;
    }
    const SheetArrayPathFrame &b = *it;
    const SheetArrayPathFrame &a = *(it - 1);
    const double fraction = (wrapped - a.arc) / std::max(b.arc - a.arc, 1.0e-15);
    r_frame = sheet_array_path_frame_at(path, math::interpolate(a.factor, b.factor, fraction));
    return true;
  }
  if (arc < 0.0 || arc > path.length) {
    return false;
  }
  const auto it = std::lower_bound(
      path.frames.begin(), path.frames.end(), arc, [](const SheetArrayPathFrame &frame, double d) {
        return frame.arc < d;
      });
  if (it == path.frames.begin()) {
    r_frame = *it;
    return true;
  }
  if (it == path.frames.end()) {
    r_frame = path.frames.last();
    return true;
  }
  const SheetArrayPathFrame &b = *it;
  const SheetArrayPathFrame &a = *(it - 1);
  const double fraction = (arc - a.arc) / std::max(b.arc - a.arc, 1.0e-15);
  r_frame = sheet_array_path_frame_at(path, math::interpolate(a.factor, b.factor, fraction));
  return true;
}

static bool sheet_array_curve_placements(const CurveHistStep &step,
                                         Object *seed,
                                         SheetArrayPathTable &path,
                                         Vector<SheetArrayPlacement> &r_placements,
                                         std::string &r_error)
{
  if (step.sheet_array_count < 1 || step.sheet_array_count > sheet_array_max_instances ||
      step.sheet_array_margin[0] < 0.0f || step.sheet_array_margin[1] < 0.0f)
  {
    r_error = "Array path count or end margins are outside their legal range";
    return false;
  }
  if (!sheet_array_path_build(step, seed, path, r_error)) {
    return false;
  }
  const sheet_query::CurveMetric closest = sheet_query::curve_closest_point(
      path.curve,
      double3(0.0),
      std::max(double(id_cast<Curve *>(seed->data)->sheet_tol) * 0.01, 1.0e-6),
      8192);
  if (!closest.valid) {
    r_error = "Could not find the seed origin on the Array path";
    return false;
  }
  const SheetArrayPathFrame seed_frame = sheet_array_path_frame_at(path, closest.factor);
  const double min_arc = step.sheet_array_margin[0];
  const double max_arc = path.length - step.sheet_array_margin[1];
  if (!path.cyclic && (seed_frame.arc < min_arc - 1.0e-6 || seed_frame.arc > max_arc + 1.0e-6)) {
    r_error = "The seed origin is outside the Array path end margins";
    return false;
  }
  /* With automatic spacing, keep the seed at its projected station and distribute the remaining
   * copies over the path that remains after it, respecting the end margin. */
  const double spacing = step.sheet_array_spacing[0] > 0.0f ?
                             double(step.sheet_array_spacing[0]) :
                             (step.sheet_array_count > 1 ?
                                  (max_arc - seed_frame.arc) / (step.sheet_array_count - 1) :
                                  0.0);
  if (step.sheet_array_count > 1 && (!(spacing > 0.0) || !std::isfinite(spacing))) {
    r_error = "Array path spacing must be positive and fit beyond the seed station";
    return false;
  }
  float3x3 seed_basis(float3(seed_frame.x), float3(seed_frame.y), float3(seed_frame.tangent));
  for (int i = 1; i < step.sheet_array_count; i++) {
    const double station = seed_frame.arc + spacing * i;
    if (!path.cyclic && station > max_arc + 1.0e-6) {
      r_error = "Array path spacing places an instance beyond the end margin";
      return false;
    }
    SheetArrayPathFrame frame;
    if (!sheet_array_path_at_arc(path, station, frame)) {
      r_error = "Array path station is outside the curve";
      return false;
    }
    float4x4 transform = float4x4::identity();
    if (step.sheet_array_flag & CU_SHEET_ARRAY_FOLLOW_TANGENT) {
      const float3x3 frame_basis(float3(frame.x), float3(frame.y), float3(frame.tangent));
      const float3x3 rotation = frame_basis * math::transpose(seed_basis);
      for (int col = 0; col < 3; col++) {
        for (int row = 0; row < 3; row++) {
          transform[col][row] = rotation[col][row];
        }
      }
      transform[3].xyz() = float3(frame.point) - rotation * float3(seed_frame.point);
    }
    else {
      transform = sheet_array_translation(float3(frame.point - seed_frame.point));
    }
    r_placements.append({i, transform});
  }
  return true;
}

static bool sheet_array_layout_closed(const SheetArrayParams &params,
                                      const CurveHistStep *step,
                                      SheetArrayPathTable *path,
                                      Vector<SheetArrayPlacement> &r_placements,
                                      std::string &r_error)
{
  SheetArrayParams resolved_params = params;
  const auto source_direction =
      [&](const char role, float3 &r_origin, float3 &r_direction) -> bool {
    if (step == nullptr) {
      return true;
    }
    const CurveHistInput *source = nullptr;
    for (const CurveHistInput &input : step->inputs) {
      if (input.role == role) {
        source = &input;
        break;
      }
    }
    if (source == nullptr) {
      return true;
    }
    if (source->ob == nullptr || source->ob->data == nullptr ||
        !ELEM(source->ob->type, OB_SURF, OB_CURVES_LEGACY))
    {
      r_error = "An Array direction or axis curve reference is missing";
      return false;
    }
    Curve *source_curve = id_cast<Curve *>(source->ob->data);
    Nurb *source_nurb = nullptr;
    int spline_index = 0;
    for (Nurb &nu : source_curve->nurb) {
      if (spline_index++ == source->nu_index) {
        source_nurb = &nu;
        break;
      }
    }
    if (source_nurb == nullptr || source_nurb->pntsv > 1) {
      r_error = "The referenced Array direction or axis spline is gone";
      return false;
    }
    Object *seed = step->out_surf;
    const float4x4 source_to_seed = math::invert(seed->object_to_world()) *
                                    source->ob->object_to_world();
    const sheet_query::RationalCurve curve = sheet_query::prepare_curve(*source_nurb,
                                                                        source_to_seed);
    if (!curve.valid || curve.spans.is_empty()) {
      r_error = "Could not evaluate the referenced Array direction or axis curve";
      return false;
    }
    r_origin = float3(sheet_query::evaluate_curve(curve, 0.0));
    const float3 next = float3(sheet_query::evaluate_curve(curve, 1.0e-3));
    r_direction = next - r_origin;
    if (!sheet_array_vector_finite(r_origin) || !sheet_array_vector_finite(r_direction) ||
        math::length(r_direction) < 1.0e-8f)
    {
      r_error = "The referenced Array direction or axis has zero length";
      return false;
    }
    r_direction = math::normalize(r_direction);
    return true;
  };
  const auto has_source = [&](const char role) {
    if (step == nullptr) {
      return false;
    }
    for (const CurveHistInput &input : step->inputs) {
      if (input.role == role) {
        return true;
      }
    }
    return false;
  };
  float3 source_origin, source_vector;
  if (params.mode == CU_SHEET_ARRAY_LINEAR || params.mode == CU_SHEET_ARRAY_RECTANGULAR) {
    if (!source_direction(CU_HIST_INPUT_ROLE_ARRAY_DIRECTION, source_origin, source_vector)) {
      return false;
    }
    if (has_source(CU_HIST_INPUT_ROLE_ARRAY_DIRECTION)) {
      copy_v3_v3(resolved_params.direction, source_vector);
    }
    if (params.mode == CU_SHEET_ARRAY_RECTANGULAR) {
      if (!source_direction(CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B, source_origin, source_vector)) {
        return false;
      }
      if (has_source(CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B)) {
        copy_v3_v3(resolved_params.direction_b, source_vector);
      }
    }
  }
  else if (params.mode == CU_SHEET_ARRAY_CIRCULAR) {
    if (!source_direction(CU_HIST_INPUT_ROLE_ARRAY_AXIS, source_origin, source_vector)) {
      return false;
    }
    if (has_source(CU_HIST_INPUT_ROLE_ARRAY_AXIS)) {
      copy_v3_v3(resolved_params.axis_point, source_origin);
      copy_v3_v3(resolved_params.axis, source_vector);
    }
  }
  r_placements.clear();
  r_placements.append({0, float4x4::identity()});
  const auto append = [&](const int index, const float4x4 &transform) {
    if (!sheet_array_matrix_finite(transform)) {
      r_error = "Array layout produced a non-finite transform";
      return false;
    }
    r_placements.append({index, transform});
    return true;
  };
  switch (resolved_params.mode) {
    case CU_SHEET_ARRAY_LINEAR: {
      const bool bidirectional = (resolved_params.flag & CU_SHEET_ARRAY_BIDIRECTIONAL) != 0;
      const int copies_each_side = bidirectional ? resolved_params.count :
                                                   resolved_params.count - 1;
      const int copies_total = bidirectional ? copies_each_side * 2 : copies_each_side;
      if (resolved_params.count < 1 || resolved_params.count > 512 ||
          (bidirectional && resolved_params.count > 255) ||
          copies_total > sheet_array_max_instances - 1)
      {
        r_error = "Linear Array count exceeds the 512-instance resource limit";
        return false;
      }
      float3 direction(resolved_params.direction);
      if (math::length(direction) < 1.0e-8f) {
        r_error = "Linear Array direction must be non-zero";
        return false;
      }
      direction = math::normalize(direction);
      float spacing = resolved_params.spacing[0];
      if (resolved_params.flag & CU_SHEET_ARRAY_TOTAL_LENGTH) {
        const int intervals = bidirectional ? 2 * resolved_params.count :
                                              resolved_params.count - 1;
        spacing = intervals > 0 ? spacing / intervals : 0.0f;
      }
      if ((copies_total > 0 && !(spacing > 0.0f)) || !sheet_array_finite(spacing)) {
        r_error = "Linear Array spacing or total length must be positive";
        return false;
      }
      for (int i = 1; i <= copies_each_side; i++) {
        const int positive_index = i;
        if (!append(positive_index, sheet_array_translation(direction * (spacing * i)))) {
          return false;
        }
        if (bidirectional && !append(-i, sheet_array_translation(-direction * (spacing * i)))) {
          return false;
        }
      }
      break;
    }
    case CU_SHEET_ARRAY_RECTANGULAR: {
      if (resolved_params.count < 1 || resolved_params.count_b < 1 ||
          resolved_params.count > 512 || resolved_params.count_b > 512 ||
          resolved_params.count * resolved_params.count_b > sheet_array_max_instances)
      {
        r_error = "Rectangular Array is limited to 512 total instances";
        return false;
      }
      float3 direction_a(resolved_params.direction), direction_b(resolved_params.direction_b);
      if (math::length(direction_a) < 1.0e-8f || math::length(direction_b) < 1.0e-8f) {
        r_error = "Rectangular Array directions must be non-zero";
        return false;
      }
      direction_a = math::normalize(direction_a);
      direction_b = math::normalize(direction_b);
      if ((resolved_params.count > 1 && (!(resolved_params.spacing[0] > 0.0f) ||
                                         !sheet_array_finite(resolved_params.spacing[0]))) ||
          (resolved_params.count_b > 1 && (!(resolved_params.spacing[1] > 0.0f) ||
                                           !sheet_array_finite(resolved_params.spacing[1]))))
      {
        r_error = "Rectangular Array spacing must be positive in every active direction";
        return false;
      }
      for (int row = 0; row < resolved_params.count_b; row++) {
        for (int col = 0; col < resolved_params.count; col++) {
          if (row == 0 && col == 0) {
            continue;
          }
          const int index = row * sheet_array_rectangular_stride + col;
          const float3 offset = direction_a * (resolved_params.spacing[0] * col) +
                                direction_b * (resolved_params.spacing[1] * row);
          if (!append(index, sheet_array_translation(offset))) {
            return false;
          }
        }
      }
      break;
    }
    case CU_SHEET_ARRAY_CIRCULAR: {
      if (resolved_params.count < 1 || resolved_params.count > sheet_array_max_instances ||
          !sheet_array_finite(resolved_params.angle))
      {
        r_error = "Circular Array is limited to 512 total instances";
        return false;
      }
      if (resolved_params.count > 1 && math::length(float3(resolved_params.axis)) < 1.0e-8f) {
        r_error = "Circular Array axis must be non-zero";
        return false;
      }
      if (resolved_params.count > 1 && std::abs(resolved_params.angle) < 1.0e-8f) {
        r_error = "Circular Array total sweep must be non-zero when creating copies";
        return false;
      }
      const float step_angle = resolved_params.count > 1 ?
                                   resolved_params.angle / (resolved_params.count - 1) :
                                   0.0f;
      for (int i = 1; i < resolved_params.count; i++) {
        if (!append(i,
                    sheet_array_rotation_about(float3(resolved_params.axis_point),
                                               float3(resolved_params.axis),
                                               step_angle * i)))
        {
          return false;
        }
      }
      break;
    }
    case CU_SHEET_ARRAY_CURVE: {
      if (step == nullptr || path == nullptr) {
        r_error = "Curve Array needs a stored history step and path";
        return false;
      }
      if (!sheet_array_curve_placements(*step, step->out_surf, *path, r_placements, r_error)) {
        return false;
      }
      break;
    }
    default:
      r_error = "Unknown Sheet Array layout";
      return false;
  }
  if (r_placements.size() > sheet_array_max_instances) {
    r_error = "Array layout exceeds the 512-instance resource limit";
    return false;
  }
  for (const SheetArrayPlacement &placement : r_placements) {
    if (!sheet_array_matrix_finite(placement.transform)) {
      r_error = "Array layout produced a non-finite transform";
      return false;
    }
  }
  return true;
}

static SheetArrayParams sheet_array_params_from_step(const CurveHistStep &step)
{
  SheetArrayParams params;
  params.mode = step.sheet_array_mode;
  params.count = step.sheet_array_count;
  params.count_b = step.sheet_array_count_b;
  params.flag = step.sheet_array_flag;
  copy_v2_v2(params.spacing, step.sheet_array_spacing);
  params.angle = step.sheet_array_angle;
  copy_v3_v3(params.direction, step.sheet_array_direction);
  copy_v3_v3(params.direction_b, step.sheet_array_direction_b);
  copy_v3_v3(params.axis_point, step.sheet_array_axis_point);
  copy_v3_v3(params.axis, step.sheet_array_axis);
  copy_v3_v3(params.up, step.sheet_array_up);
  copy_v2_v2(params.margin, step.sheet_array_margin);
  params.path_edge_id = step.sheet_array_path_edge_id;
  for (const CurveHistInput &input : step.inputs) {
    switch (input.role) {
      case CU_HIST_INPUT_ROLE_ARRAY_PATH:
        params.path = input.ob;
        params.path_nu_index = input.nu_index;
        break;
      case CU_HIST_INPUT_ROLE_ARRAY_DIRECTION:
        params.direction_source = input.ob;
        params.direction_spline_index = input.nu_index;
        break;
      case CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B:
        params.direction_b_source = input.ob;
        params.direction_b_spline_index = input.nu_index;
        break;
      case CU_HIST_INPUT_ROLE_ARRAY_AXIS:
        params.axis_source = input.ob;
        params.axis_spline_index = input.nu_index;
        break;
    }
  }
  return params;
}

static void sheet_array_step_init(CurveHistStep &step,
                                  Object *seed,
                                  const SheetArrayParams &params)
{
  step.type = CU_HIST_SHEET_ARRAY;
  step.out_surf = seed;
  step.sheet_array_mode = params.mode;
  step.sheet_array_count = params.count;
  step.sheet_array_count_b = params.count_b;
  step.sheet_array_flag = params.flag;
  step.sheet_array_path_edge_id = params.path_edge_id;
  copy_v2_v2(step.sheet_array_spacing, params.spacing);
  step.sheet_array_angle = params.angle;
  copy_v3_v3(step.sheet_array_direction, params.direction);
  copy_v3_v3(step.sheet_array_direction_b, params.direction_b);
  copy_v3_v3(step.sheet_array_axis_point, params.axis_point);
  copy_v3_v3(step.sheet_array_axis, params.axis);
  copy_v3_v3(step.sheet_array_up, params.up);
  copy_v2_v2(step.sheet_array_margin, params.margin);
  if (params.path != nullptr) {
    CurveHistInput *input = MEM_callocN<CurveHistInput>("CurveHistInput");
    input->ob = params.path;
    input->nu_index = params.path_nu_index;
    input->role = CU_HIST_INPUT_ROLE_ARRAY_PATH;
    BLI_addtail(&step.inputs, input);
    if (params.path_edge_id != 0 && params.path->type == OB_SURF && params.path->data != nullptr) {
      CurveHistRef *ref = MEM_callocN<CurveHistRef>("CurveHistRef");
      sheet_ref_make(
          id_cast<Curve *>(params.path->data), params.path_edge_id, CU_SHEET_TAG_EDGE, *ref);
      BLI_addtail(&step.refs, ref);
    }
  }
  const auto add_source_input = [&](Object *object, const int spline_index, const char role) {
    if (object == nullptr) {
      return;
    }
    CurveHistInput *input = MEM_callocN<CurveHistInput>("CurveHistInput");
    input->ob = object;
    input->nu_index = std::max(spline_index, 0);
    input->role = role;
    BLI_addtail(&step.inputs, input);
  };
  add_source_input(
      params.direction_source, params.direction_spline_index, CU_HIST_INPUT_ROLE_ARRAY_DIRECTION);
  add_source_input(params.direction_b_source,
                   params.direction_b_spline_index,
                   CU_HIST_INPUT_ROLE_ARRAY_DIRECTION_B);
  add_source_input(params.axis_source, params.axis_spline_index, CU_HIST_INPUT_ROLE_ARRAY_AXIS);
}

struct SheetArrayStagedOutput {
  int index = 0;
  Object *existing = nullptr;
  Object *staged = nullptr;
  Curve *private_curve = nullptr;
  int flags = 0;
  bool suppressed = false;
  std::string error;
};

static void sheet_array_stage_delete(Main *bmain, Object *object)
{
  if (object == nullptr) {
    return;
  }
  ID *data = object->data;
  BKE_id_delete(bmain, object);
  if (data != nullptr && ID_REAL_USERS(data) <= 0) {
    BKE_id_delete(bmain, data);
  }
}

static Object *sheet_array_stage_body(
    bContext *C, Object *seed, const int index, const float4x4 &transform, std::string &r_error)
{
  Main *bmain = CTX_data_main(C);
  Object *stage = BKE_object_add_only_object(bmain, OB_SURF, "SheetArrayStage");
  if (stage == nullptr) {
    r_error = "Could not allocate an Array staging object";
    return nullptr;
  }
  Curve *source_curve = id_cast<Curve *>(seed->data);
  Curve *stage_curve = id_cast<Curve *>(BKE_id_copy(bmain, &source_curve->id));
  if (stage_curve == nullptr) {
    BKE_id_delete(bmain, stage);
    r_error = "Could not copy the seed Curve data";
    return nullptr;
  }
  stage->data = &stage_curve->id;
  BKE_collection_object_add_from(bmain, CTX_data_scene(C), seed, stage);
  BKE_object_apply_mat4(stage, seed->object_to_world().ptr(), false, false);
  BKE_object_where_is_calc(CTX_data_ensure_evaluated_depsgraph(C), CTX_data_scene(C), stage);
  stage->visibility_flag |= OB_HIDE_VIEWPORT;
  sheet_hist_clear(stage_curve);
  k_transform_curve(stage_curve, transform);
  sheet_rebuild(stage);
  sheet_assign_kind(stage_curve);
  ed_sheet_delta_reset(stage_curve);
  if (!ed_sheet_replay_valid(stage)) {
    sheet_array_stage_delete(bmain, stage);
    r_error = fmt::format("Array instance {} did not pass the Sheet audit", index);
    return nullptr;
  }
  return stage;
}

static void sheet_array_instances_clear(CurveHistStep &step)
{
  BLI_freelistN(&step.sheet_array_instances);
}

static wmOperatorStatus sheet_array_commit(bContext *C,
                                           wmOperator *op,
                                           CurveHistStep &step,
                                           Object *seed,
                                           const Span<SheetArrayPlacement> placements,
                                           const bool creating)
{
  Main *bmain = CTX_data_main(C);
  Vector<SheetArrayStagedOutput> staged;
  staged.reserve(placements.size() - 1);
  for (const SheetArrayPlacement &placement : placements) {
    if (placement.index == 0) {
      continue;
    }
    SheetArrayStagedOutput output;
    output.index = placement.index;
    output.existing = creating ? nullptr : sheet_array_instance_object(step, placement.index);
    output.suppressed = !creating && sheet_array_index_suppressed(step, placement.index);
    if (!creating) {
      if (const CurveHistArrayInstance *old = sheet_array_instance_find(step, placement.index)) {
        output.flags = old->flag;
      }
    }
    if (!output.suppressed) {
      output.staged = sheet_array_stage_body(
          C, seed, output.index, placement.transform, output.error);
      if (output.staged == nullptr) {
        for (SheetArrayStagedOutput &made : staged) {
          sheet_array_stage_delete(bmain, made.staged);
        }
        BKE_reportf(op->reports, RPT_ERROR, "%s", output.error.c_str());
        return OPERATOR_CANCELLED;
      }
    }
    staged.append(std::move(output));
  }

  /* If a generated body was linked to another object after creation, keep replay private to the
   * Array output. Allocate every required single-user copy before mutating any output. */
  for (SheetArrayStagedOutput &output : staged) {
    if (output.suppressed || output.existing == nullptr || output.existing->data == nullptr ||
        ID_REAL_USERS(output.existing->data) <= 1)
    {
      continue;
    }
    output.private_curve = id_cast<Curve *>(BKE_id_copy(bmain, output.existing->data));
    if (output.private_curve == nullptr) {
      for (SheetArrayStagedOutput &made : staged) {
        sheet_array_stage_delete(bmain, made.staged);
        if (made.private_curve != nullptr) {
          BKE_id_delete(bmain, made.private_curve);
        }
      }
      BKE_report(op->reports, RPT_ERROR, "Could not make every Array output single-user");
      return OPERATOR_CANCELLED;
    }
  }

  /* Nothing visible changes until every unsuppressed instance has passed the Sheet audit. */
  if (creating) {
    Vector<SheetArrayOutput> outputs;
    for (SheetArrayStagedOutput &output : staged) {
      const std::string name = sheet_array_output_name(*seed, output.index);
      BKE_id_rename(*bmain, output.staged->id, name);
      output.staged->visibility_flag &= ~OB_HIDE_VIEWPORT;
      sheet_array_object_refresh_visibility(C, output.staged);
      outputs.append({output.index, output.staged, false});
    }
    const SheetArrayParams params = sheet_array_params_from_step(step);
    if (!ed_curve_history_append_sheet_array(C, seed, params, outputs)) {
      for (SheetArrayStagedOutput &output : staged) {
        sheet_array_stage_delete(bmain, output.staged);
      }
      BKE_report(op->reports, RPT_ERROR, "Could not record the Array in construction history");
      return OPERATOR_CANCELLED;
    }
    Curve *seed_curve = id_cast<Curve *>(seed->data);
    CurveHistStep *stored_step = seed_curve->hist_steps.last();
    for (CurveHistArrayInstance &instance : stored_step->sheet_array_instances) {
      if (instance.object != nullptr) {
        ed_curve_history_base_capture(C, instance.object);
      }
    }
    return OPERATOR_FINISHED;
  }

  Vector<int> desired_indices;
  for (const SheetArrayPlacement &placement : placements) {
    if (placement.index != 0) {
      desired_indices.append(placement.index);
    }
  }
  for (SheetArrayStagedOutput &output : staged) {
    if (output.suppressed) {
      sheet_array_object_visibility(C, output.existing, output.flags, true);
      continue;
    }
    if (output.existing != nullptr && output.existing->data != nullptr) {
      if (output.private_curve != nullptr) {
        id_us_min(output.existing->data);
        output.existing->data = &output.private_curve->id;
        output.private_curve = nullptr;
      }
      Curve *existing_curve = id_cast<Curve *>(output.existing->data);
      Curve *staged_curve = id_cast<Curve *>(output.staged->data);
      BKE_curve_sheet_swap(existing_curve, staged_curve);
      ed_sheet_delta_reset(existing_curve);
      BKE_object_apply_mat4(output.existing, seed->object_to_world().ptr(), false, false);
      DEG_id_tag_update(&output.existing->id, ID_RECALC_TRANSFORM | ID_RECALC_GEOMETRY);
      sheet_array_stage_delete(bmain, output.staged);
      output.staged = nullptr;
    }
    else {
      if (output.existing != nullptr) {
        ed_curve_history_defer_delete(output.existing);
      }
      const std::string name = sheet_array_output_name(*seed, output.index);
      BKE_id_rename(*bmain, output.staged->id, name);
      output.staged->visibility_flag &= ~OB_HIDE_VIEWPORT;
      sheet_array_object_refresh_visibility(C, output.staged);
      output.existing = output.staged;
      output.staged = nullptr;
      ed_curve_history_base_capture(C, output.existing);
    }
  }

  for (CurveHistArrayInstance &instance : step.sheet_array_instances) {
    if (!desired_indices.contains(instance.index) && instance.object != nullptr) {
      ed_curve_history_defer_delete(instance.object);
      instance.object = nullptr;
    }
  }
  sheet_array_instances_clear(step);
  for (SheetArrayStagedOutput &output : staged) {
    CurveHistArrayInstance *instance = MEM_callocN<CurveHistArrayInstance>(
        "CurveHistArrayInstance");
    instance->index = output.index;
    instance->object = output.existing;
    if (output.suppressed) {
      instance->flag = output.flags | CU_SHEET_ARRAY_INSTANCE_SUPPRESSED;
      sheet_array_object_visibility(C, instance->object, instance->flag, true);
    }
    BLI_addtail(&step.sheet_array_instances, instance);
  }
  DEG_relations_tag_update(bmain);
  return OPERATOR_FINISHED;
}

wmOperatorStatus ed_sheet_array_history_exec(bContext *C, wmOperator *op, CurveHistStep *step)
{
  Object *seed = step != nullptr ? step->out_surf : nullptr;
  if (seed == nullptr || seed->type != OB_SURF || seed->data == nullptr || ID_IS_LINKED(seed) ||
      ID_IS_LINKED(seed->data))
  {
    BKE_report(op->reports, RPT_ERROR, "Array seed body is missing or linked");
    return OPERATOR_CANCELLED;
  }
  SheetArrayParams params = sheet_array_params_from_step(*step);
  Vector<SheetArrayPlacement> placements;
  SheetArrayPathTable path;
  SheetArrayPathTable *path_ptr = params.mode == CU_SHEET_ARRAY_CURVE ? &path : nullptr;
  std::string error;
  if (!sheet_array_layout_closed(params, step, path_ptr, placements, error)) {
    BKE_reportf(op->reports, RPT_ERROR, "Array step %d: %s", step->step_id, error.c_str());
    return OPERATOR_CANCELLED;
  }
  for (CurveHistArrayInstance &instance : step->sheet_array_instances) {
    const bool keep_suppressed = (instance.flag & CU_SHEET_ARRAY_INSTANCE_SUPPRESSED) != 0;
    sheet_array_object_visibility(C, instance.object, instance.flag, keep_suppressed);
  }
  return sheet_array_commit(C, op, *step, seed, placements, false);
}

static CurveHistStep *sheet_array_find_step(Main *bmain, const int step_id)
{
  for (Curve &curve : bmain->curves) {
    for (CurveHistStep &step : curve.hist_steps) {
      if (step.step_id == step_id && step.type == CU_HIST_SHEET_ARRAY) {
        return &step;
      }
    }
  }
  return nullptr;
}

static bool sheet_array_poll(bContext *C)
{
  Object *object = CTX_data_active_object(C);
  return object != nullptr && object->type == OB_SURF && object->data != nullptr &&
         !ID_IS_LINKED(object) && !ID_IS_LINKED(object->data) && ed_sheet_is_body(object);
}

void SURFACE_OT_sheet_array(wmOperatorType *ot)
{
  static const EnumPropertyItem modes[] = {
      {CU_SHEET_ARRAY_LINEAR, "LINEAR", 0, "Linear", "Repeat along one direction"},
      {CU_SHEET_ARRAY_RECTANGULAR, "RECTANGULAR", 0, "Rectangular", "Repeat along two directions"},
      {CU_SHEET_ARRAY_CIRCULAR, "CIRCULAR", 0, "Circular", "Rotate around a local axis"},
      {CU_SHEET_ARRAY_CURVE, "CURVE", 0, "Along Curve", "Place copies by path arc length"},
      {0, nullptr, 0, nullptr, nullptr},
  };
  ot->name = "Sheet Body Array";
  ot->idname = "SURFACE_OT_sheet_array";
  ot->description = "Create independently editable Sheet body copies from a seed";
  ot->exec = [](bContext *C, wmOperator *op) {
    Object *seed = CTX_data_active_object(C);
    if (!sheet_array_poll(C)) {
      BKE_report(op->reports, RPT_ERROR, "Make a Sheet body active");
      return OPERATOR_CANCELLED;
    }
    SheetArrayParams params;
    params.mode = RNA_enum_get(op->ptr, "mode");
    params.count = RNA_int_get(op->ptr, "count");
    params.count_b = RNA_int_get(op->ptr, "count_b");
    params.flag = (RNA_boolean_get(op->ptr, "bidirectional") ? CU_SHEET_ARRAY_BIDIRECTIONAL : 0) |
                  (RNA_boolean_get(op->ptr, "total_length") ? CU_SHEET_ARRAY_TOTAL_LENGTH : 0) |
                  (RNA_boolean_get(op->ptr, "follow_tangent") ? CU_SHEET_ARRAY_FOLLOW_TANGENT : 0);
    RNA_float_get_array(op->ptr, "spacing", params.spacing);
    params.angle = RNA_float_get(op->ptr, "angle");
    RNA_float_get_array(op->ptr, "direction", params.direction);
    RNA_float_get_array(op->ptr, "direction_b", params.direction_b);
    RNA_float_get_array(op->ptr, "axis_point", params.axis_point);
    RNA_float_get_array(op->ptr, "axis", params.axis);
    RNA_float_get_array(op->ptr, "up", params.up);
    RNA_float_get_array(op->ptr, "margin", params.margin);
    char path_name[MAX_ID_NAME - 2] = {};
    RNA_string_get(op->ptr, "path_name", path_name);
    if (path_name[0] != '\0') {
      for (Object &candidate : CTX_data_main(C)->objects) {
        if (STREQ(candidate.id.name + 2, path_name)) {
          params.path = &candidate;
          break;
        }
      }
    }
    params.path_nu_index = RNA_int_get(op->ptr, "path_spline_index");
    params.path_edge_id = RNA_int_get(op->ptr, "path_edge_id");
    CurveHistStep *preview = MEM_callocN<CurveHistStep>("SheetArrayPreviewStep");
    sheet_array_step_init(*preview, seed, params);
    Vector<SheetArrayPlacement> placements;
    SheetArrayPathTable path;
    std::string error;
    if (!sheet_array_layout_closed(params,
                                   preview,
                                   params.mode == CU_SHEET_ARRAY_CURVE ? &path : nullptr,
                                   placements,
                                   error))
    {
      BKE_curve_hist_step_free(preview);
      BKE_reportf(op->reports, RPT_ERROR, "%s", error.c_str());
      return OPERATOR_CANCELLED;
    }
    const wmOperatorStatus result = sheet_array_commit(C, op, *preview, seed, placements, true);
    BKE_curve_hist_step_free(preview);
    if (result == OPERATOR_FINISHED) {
      DEG_relations_tag_update(CTX_data_main(C));
      WM_event_add_notifier(C, NC_GEOM | ND_DATA, seed->data);
    }
    return result;
  };
  ot->poll = sheet_array_poll;
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_enum(ot->srna, "mode", modes, CU_SHEET_ARRAY_LINEAR, "Mode", "Body array layout");
  RNA_def_int(ot->srna,
              "count",
              4,
              1,
              512,
              "Count",
              "Includes the seed except for bidirectional linear arrays, where this is the number "
              "of copies on each side",
              1,
              32);
  RNA_def_int(
      ot->srna, "count_b", 1, 1, 512, "Second Count", "Instances in the second direction", 1, 32);
  static const float default_spacing[2] = {1.0f, 1.0f};
  static const float default_direction[3] = {1.0f, 0.0f, 0.0f};
  static const float default_direction_b[3] = {0.0f, 1.0f, 0.0f};
  static const float default_axis[3] = {0.0f, 0.0f, 1.0f};
  RNA_def_float_vector(ot->srna,
                       "spacing",
                       2,
                       default_spacing,
                       -1.0e6f,
                       1.0e6f,
                       "Spacing",
                       "Instance spacing",
                       0.0f,
                       100.0f);
  RNA_def_float(ot->srna,
                "angle",
                6.2831853f,
                -6.2831853f,
                6.2831853f,
                "Angle",
                "Circular total angle",
                0.0f,
                6.2831853f);
  RNA_def_float_vector(ot->srna,
                       "direction",
                       3,
                       default_direction,
                       -1.0e6f,
                       1.0e6f,
                       "Direction",
                       "First local direction",
                       -1.0f,
                       1.0f);
  RNA_def_float_vector(ot->srna,
                       "direction_b",
                       3,
                       default_direction_b,
                       -1.0e6f,
                       1.0e6f,
                       "Second Direction",
                       "Second local direction",
                       -1.0f,
                       1.0f);
  RNA_def_float_vector(ot->srna,
                       "axis_point",
                       3,
                       nullptr,
                       -1.0e6f,
                       1.0e6f,
                       "Axis Point",
                       "Circular axis point",
                       -1.0f,
                       1.0f);
  RNA_def_float_vector(ot->srna,
                       "axis",
                       3,
                       default_axis,
                       -1.0f,
                       1.0f,
                       "Axis",
                       "Circular axis direction",
                       -1.0f,
                       1.0f);
  RNA_def_float_vector(ot->srna,
                       "up",
                       3,
                       default_axis,
                       -1.0f,
                       1.0f,
                       "Up",
                       "Initial path frame up direction",
                       -1.0f,
                       1.0f);
  RNA_def_float_vector(ot->srna,
                       "margin",
                       2,
                       nullptr,
                       0.0f,
                       1.0e6f,
                       "End Margins",
                       "Path start and end margins",
                       0.0f,
                       100.0f);
  RNA_def_boolean(ot->srna,
                  "bidirectional",
                  false,
                  "Bidirectional",
                  "Create count copies on each side of the seed");
  RNA_def_boolean(ot->srna,
                  "total_length",
                  false,
                  "Total Length",
                  "Interpret first spacing as the total linear span");
  RNA_def_boolean(
      ot->srna, "follow_tangent", true, "Follow Tangent", "Orient copies to the path frame");
  RNA_def_string(ot->srna,
                 "path_name",
                 nullptr,
                 MAX_ID_NAME - 2,
                 "Path Object",
                 "NURBS path or CurveSheet edge owner");
  RNA_def_int(ot->srna,
              "path_spline_index",
              0,
              0,
              100000,
              "Path Spline",
              "NURBS path spline index",
              0,
              1000);
  RNA_def_int(ot->srna,
              "path_edge_id",
              0,
              0,
              1000000,
              "Path Edge",
              "Stable CurveSheet edge id; zero uses the NURBS spline",
              0,
              1000);
}

void SURFACE_OT_sheet_array_instance_suppress(wmOperatorType *ot)
{
  ot->name = "Suppress Array Instance";
  ot->idname = "SURFACE_OT_sheet_array_instance_suppress";
  ot->description = "Suppress or restore one stable Sheet Array instance";
  ot->exec = [](bContext *C, wmOperator *op) {
    CurveHistStep *step = sheet_array_find_step(CTX_data_main(C), RNA_int_get(op->ptr, "step_id"));
    const int index = RNA_int_get(op->ptr, "instance_index");
    CurveHistArrayInstance *instance = step ? sheet_array_instance_find(*step, index) : nullptr;
    if (instance == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Array instance was not found");
      return OPERATOR_CANCELLED;
    }
    const bool suppressed = RNA_boolean_get(op->ptr, "suppressed");
    SET_FLAG_FROM_TEST(instance->flag, suppressed, CU_SHEET_ARRAY_INSTANCE_SUPPRESSED);
    sheet_array_object_visibility(C, instance->object, instance->flag, suppressed);
    step->flag |= CU_HIST_RERUN;
    return ed_curve_history_replay(C, op);
  };
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "step_id", 0, 0, INT_MAX, "Step", "Array history step", 0, 100000);
  RNA_def_int(ot->srna,
              "instance_index",
              1,
              1 - 512 * 512,
              512 * 512 - 1,
              "Instance",
              "Stable instance index; bidirectional linear arrays use negative indices for the "
              "reverse side",
              1,
              1000);
  RNA_def_boolean(ot->srna, "suppressed", true, "Suppressed", "Suppress the selected instance");
}

void SURFACE_OT_sheet_array_dissolve(wmOperatorType *ot)
{
  ot->name = "Dissolve Sheet Array";
  ot->idname = "SURFACE_OT_sheet_array_dissolve";
  ot->description = "Remove the Array relationship and keep its generated body objects";
  ot->exec = [](bContext *C, wmOperator *op) {
    Main *bmain = CTX_data_main(C);
    CurveHistStep *step = sheet_array_find_step(bmain, RNA_int_get(op->ptr, "step_id"));
    if (step == nullptr) {
      BKE_report(op->reports, RPT_ERROR, "Array history step was not found");
      return OPERATOR_CANCELLED;
    }
    Curve *owner = nullptr;
    for (Curve &curve : bmain->curves) {
      if (BLI_findindex(&curve.hist_steps, step) >= 0) {
        owner = &curve;
        break;
      }
    }
    if (owner == nullptr) {
      return OPERATOR_CANCELLED;
    }
    /* Remove visibility overrides owned by the relationship before leaving these as ordinary
     * scene objects. Suppressed instances remain as objects after the Array is dissolved. */
    for (CurveHistArrayInstance &instance : step->sheet_array_instances) {
      sheet_array_object_visibility(C, instance.object, instance.flag, false);
    }
    BLI_remlink(&owner->hist_steps, step);
    BKE_curve_hist_step_free(step);
    DEG_relations_tag_update(bmain);
    return OPERATOR_FINISHED;
  };
  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;
  RNA_def_int(ot->srna, "step_id", 0, 0, INT_MAX, "Step", "Array history step", 0, 100000);
}
