/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup fbx
 */

#include "fbx_export_anim.hh"

#include <algorithm>
#include <cmath>
#include <limits>

#include "ANIM_action.hh"
#include "BKE_anim_data.hh"
#include "BKE_camera.h"
#include "BKE_key.hh"
#include "BKE_lib_id.hh"
#include "BKE_main.hh"
#include "BKE_scene.hh"
#include "BLI_function_ref.hh"
#include "BLI_listbase.hh"
#include "BLI_map.hh"
#include "BLI_math_constants.hh"
#include "BLI_math_vector.hh"
#include "BLI_memory_utils.hh"
#include "BLI_string.hh"
#include "BLI_vector_set.hh"
#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"
#include "DNA_anim_types.h"
#include "DNA_camera_types.h"
#include "DNA_key_types.h"
#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "RNA_access.hh"
#include "RNA_path.hh"

#include "fbx_export.hh"
#include "fbx_export_scene.hh"
#include "fbx_export_transform.hh"

namespace blender::io::fbx {

/* Note: in an Action take, tracks of the IDs the take animates are "bound": they record constant
 * channels too, so that each take is independent of the static pose. Other tracks only record
 * channels that change (e.g. through drivers or constraints). */

struct TransformTrack {
  int64_t object_index;
  ufbxw_node node;
  const Bone *bone;
  /* Static transform, as written to the file. */
  FbxNodeTransform initial;
  Vector<FbxNodeTransform> samples;
  bool bound = false;
};

struct CameraTrack {
  int64_t object_index;
  ufbxw_camera camera;
  Vector<float> focal_lengths;
  Vector<float> focus_distances;
  bool bound = false;
};

struct ShapeTrack {
  const Key *key;
  MutableSpan<FbxExportShape> channels;
  bool bound = false;
};

/* Everything that can be animated. */
struct AnimTracks {
  Vector<TransformTrack> transforms;
  Vector<CameraTrack> cameras;
  Vector<ShapeTrack> shapes;
};

/* Call fn for each sample index that needs a key. Skips samples that are linear between
 * their neighbors. First and last samples are always keyed.
 *
 * `value` returns the value of component `c` at sample `i`.
 * `unit` is the magnitude below which the tolerance stops being relative, e.g. the length scale
 * for translations, so that key reduction does not depend on the exported units. */
static void for_each_key(const Span<ufbxw_ktime> times,
                         const int components,
                         const FunctionRef<double(int64_t i, int c)> value,
                         const FunctionRef<void(int64_t)> fn,
                         const double unit = 1.0)
{
  constexpr int max_components = 3;
  BLI_assert(components <= max_components);
  const int64_t count = times.size();
  if (count == 0) {
    return;
  }
  fn(0);
  if (count == 1) {
    return;
  }

  /* Greedily extend a segment from the last key (anchor), keeping per component the range of
   * slopes for which all samples skipped so far stay within tolerance of the line from the anchor.
   * A sample can end the segment when its own slope is within that range. */
  int64_t anchor = 0;
  double slope_min[max_components];
  double slope_max[max_components];
  const auto reset_slopes = [&]() {
    std::fill_n(slope_min, components, -std::numeric_limits<double>::infinity());
    std::fill_n(slope_max, components, std::numeric_limits<double>::infinity());
  };
  reset_slopes();
  for (int64_t i = 1; i < count; i++) {
    const double dt = double(times[i] - times[anchor]);
    bool fits = true;
    for (int c = 0; c < components && fits; c++) {
      const double slope = (value(i, c) - value(anchor, c)) / dt;
      fits = slope >= slope_min[c] && slope <= slope_max[c];
    }
    if (!fits) {
      /* The previous sample ended the last valid segment: key it and restart from there.
       * Sample `i` is adjacent to the new anchor, so it always fits. */
      anchor = i - 1;
      fn(anchor);
      reset_slopes();
    }
    if (i == count - 1) {
      break;
    }
    /* Sample `i` becomes a skipped sample of the segment: constrain the slopes. */
    const double dt_i = double(times[i] - times[anchor]);
    for (int c = 0; c < components; c++) {
      const double v = value(i, c);
      const double v_anchor = value(anchor, c);
      const double tolerance = 1e-5 * std::max(unit, std::abs(v));
      slope_min[c] = std::max(slope_min[c], (v - tolerance - v_anchor) / dt_i);
      slope_max[c] = std::min(slope_max[c], (v + tolerance - v_anchor) / dt_i);
    }
  }
  fn(count - 1);
}

struct TransformChannel {
  float3 FbxNodeTransform::*member;
  ufbxw_anim_prop (*animate)(ufbxw_scene *, ufbxw_node, ufbxw_anim_layer);
  double value_scale;
  bool is_length;
};

static const TransformChannel transform_channels[] = {
    {&FbxNodeTransform::translation, ufbxw_node_animate_translation, 1.0, true},
    {&FbxNodeTransform::rotation, ufbxw_node_animate_rotation, RAD2DEG(1.0), false},
    {&FbxNodeTransform::scale, ufbxw_node_animate_scaling, 1.0, false},
};

static void write_transform_channel(ufbxw_scene *fbx,
                                    ufbxw_anim_layer layer,
                                    const TransformTrack &track,
                                    Span<ufbxw_ktime> times,
                                    const TransformChannel &channel,
                                    bool force,
                                    const double length_scale)
{
  const float3 &initial = track.initial.*channel.member;
  const double unit = channel.is_length ? length_scale : 1.0;
  if (!force && std::ranges::none_of(track.samples,
                                     [&](const FbxNodeTransform &sample) {
                                       return !math::is_equal(
                                           sample.*channel.member, initial, float(1e-6 * unit));
                                     }))
  {
    return;
  }

  const ufbxw_anim_prop property = channel.animate(fbx, track.node, layer);
  const auto sample_value = [&](const int64_t i, const int c) -> double {
    return (track.samples[i].*channel.member)[c];
  };
  const double scale = channel.value_scale;
  for_each_key(
      times,
      3,
      sample_value,
      [&](const int64_t i) {
        const float3 &value = track.samples[i].*channel.member;
        ufbxw_anim_add_keyframe_vec3(fbx,
                                     property,
                                     times[i],
                                     {value.x * scale, value.y * scale, value.z * scale},
                                     UFBXW_KEYFRAME_LINEAR);
      },
      unit);
  ufbxw_anim_finish_keyframes(fbx, property);
}

/* Whether all samples, multiplied by \a value_scale, stay within \a tolerance of \a initial. */
static bool samples_match(const Span<float> samples,
                          const double initial,
                          const double value_scale,
                          const double tolerance)
{
  return std::ranges::all_of(samples, [&](const float value) {
    return std::abs(value * value_scale - initial) <= tolerance;
  });
}

static void write_real_keys(ufbxw_scene *fbx,
                            ufbxw_anim_prop property,
                            Span<ufbxw_ktime> times,
                            Span<float> samples,
                            const double value_scale,
                            const double unit = 1.0)
{
  const auto sample_value = [&](const int64_t i, int /*c*/) -> double { return samples[i]; };
  for_each_key(
      times,
      1,
      sample_value,
      [&](const int64_t i) {
        ufbxw_anim_add_keyframe_real(
            fbx, property, times[i], samples[i] * value_scale, UFBXW_KEYFRAME_LINEAR);
      },
      unit);
  ufbxw_anim_finish_keyframes(fbx, property);
}

static void write_camera_channel(ufbxw_scene *fbx,
                                 ufbxw_camera camera,
                                 ufbxw_anim_layer layer,
                                 const char *name,
                                 Span<ufbxw_ktime> times,
                                 Span<float> samples,
                                 bool force,
                                 double value_scale = 1.0,
                                 const double unit = 1.0)
{
  const double initial = ufbxw_get_real(fbx, camera.id, name);
  if (!force && samples_match(samples, initial, 1.0, 1e-6 * unit)) {
    return;
  }
  const ufbxw_anim_prop property = ufbxw_animate_prop(fbx, camera.id, name, layer);
  ufbxw_anim_set_default_value(fbx, property, 0, initial * value_scale);
  write_real_keys(fbx, property, times, samples, value_scale, unit);
}

static void sample_shape_channels(const Key &key,
                                  MutableSpan<FbxExportShape> channels,
                                  Vector<float> &weights)
{
  weights.resize(key.block.count());
  if (key.type == KEY_RELATIVE) {
    for (const auto [index, block] : key.block.enumerate()) {
      weights[index] = (block.flag & KEYBLOCK_MUTE) ? 0.0f : block.curval;
    }
  }
  else {
    BKE_key_evaluate_absolute_weights(key, weights);
  }
  for (FbxExportShape &shape : channels) {
    shape.samples.append(weights[shape.key_index]);
  }
}

static void write_shape_channels(ufbxw_scene *fbx,
                                 ufbxw_anim_layer layer,
                                 Span<ufbxw_ktime> times,
                                 Span<FbxExportShape> channels,
                                 bool force)
{
  /* Blender shape weights are factors, FBX are percentages. */
  constexpr double value_scale = 100.0;
  for (const FbxExportShape &shape : channels) {
    const double initial = ufbxw_blend_channel_get_weight(fbx, shape.channel);
    /* Skip shapes that stay at zero. Action takes record all others, even when constant. */
    if (samples_match(shape.samples, initial, value_scale, 1e-4) &&
        (!force || std::abs(initial) <= 1e-4))
    {
      continue;
    }
    write_real_keys(fbx,
                    ufbxw_animate_prop(fbx, shape.channel.id, "DeformPercent", layer),
                    times,
                    shape.samples,
                    value_scale);
    if (shape.mesh_property.id) {
      /* Match the Python exporter by also keying the mesh property named after the shape. */
      const ufbxw_string name = ufbxw_get_name(fbx, shape.channel.id);
      write_real_keys(
          fbx,
          ufbxw_animate_prop_len(fbx, shape.mesh_property.id, name.data, name.length, layer),
          times,
          shape.samples,
          value_scale);
    }
  }
}

using ActionBindings = Map<const ID *, animrig::slot_handle_t>;

struct ActionTake {
  bAction *action;
  ActionBindings bindings;
};

static void add_action_binding(bAction *action,
                               animrig::slot_handle_t slot,
                               const ID &id,
                               Map<bAction *, int64_t> &take_indices,
                               Vector<ActionTake> &takes)
{
  if (!action || !action->wrap().is_slot_animated(slot)) {
    return;
  }
  const int64_t take_index = take_indices.lookup_or_add_cb(action, [&]() {
    takes.append({action, {}});
    return takes.size() - 1;
  });
  /* A take can animate each target once. Keep the active binding, or the first strip binding. */
  takes[take_index].bindings.add(&id, slot);
}

static void collect_strip_bindings(const ListBaseT<NlaStrip> &strips,
                                   const ID &id,
                                   Map<bAction *, int64_t> &take_indices,
                                   Vector<ActionTake> &takes)
{
  for (const NlaStrip &strip : strips) {
    if (strip.type == NLASTRIP_TYPE_CLIP) {
      add_action_binding(strip.act, strip.action_slot_handle, id, take_indices, takes);
    }
    else if (strip.type == NLASTRIP_TYPE_META) {
      collect_strip_bindings(strip.strips, id, take_indices, takes);
    }
  }
}

/* Whether every F-Curve of the slot resolves to a property of the ID. */
static bool slot_paths_resolve(const animrig::Action &action,
                               const animrig::slot_handle_t slot,
                               const ID &id)
{
  const Span<const FCurve *> fcurves = animrig::fcurves_for_action_slot(action, slot);
  if (fcurves.is_empty()) {
    return false;
  }
  PointerRNA id_ptr = RNA_id_pointer_create(const_cast<ID *>(&id));
  for (const FCurve *fcurve : fcurves) {
    PointerRNA ptr;
    PropertyRNA *prop;
    const ParsedRNAPathRef path = fcurve->rna_path_parsed();
    if (path.is_empty() || !RNA_path_resolve_property(&id_ptr, path, &ptr, &prop)) {
      return false;
    }
    const int length = RNA_property_array_check(prop) ? RNA_property_array_length(&ptr, prop) : 1;
    if (fcurve->array_index < 0 || fcurve->array_index >= length) {
      return false;
    }
  }
  return true;
}

/* Unused Actions (typically with a fake user) are bound to every target with animation data
 * that the action fits: a slot of a suitable ID type, with all F-Curve paths resolving on the
 * target. */
static void collect_unassigned_bindings(Main &bmain,
                                        Span<const ID *> targets,
                                        Map<bAction *, int64_t> &take_indices,
                                        Vector<ActionTake> &takes)
{
  for (bAction &dna_action : bmain.actions) {
    if (ID_REFCOUNTING_USERS(&dna_action.id) > 0 || take_indices.contains(&dna_action)) {
      continue;
    }
    const animrig::Action &action = dna_action.wrap();
    for (const ID *id : targets) {
      if (!BKE_animdata_from_id(id)) {
        continue;
      }
      for (const animrig::Slot *slot : action.slots()) {
        if (slot->is_suitable_for(*id) && slot_paths_resolve(action, slot->handle, *id)) {
          add_action_binding(&dna_action, slot->handle, *id, take_indices, takes);
          break;
        }
      }
    }
  }
}

struct ActionBinding {
  const bAction *action;
  animrig::slot_handle_t slot_handle;

  bool operator==(const ActionBinding &other) const = default;
};

struct IsolatedAnimData {
  AnimData *adt;
  /* Original assignment, restored at the end. */
  bAction *action;
  animrig::slot_handle_t slot_handle;
  eAnimData_Flag flag;
  /* Active binding that the depsgraph relations were last built with. */
  ActionBinding graph_binding;
};

/* Temporarily overrides animation assignments of the original IDs in the export depsgraph, so that
 * only the bindings of one take are evaluated. Everything else (including the NLA) is disabled and
 * stays at its static pose, which is also what importers show for nodes that a take does not
 * animate. Slot ownership and user counts are left untouched; everything is restored at the end.
 */
class ActionIsolation : NonCopyable, NonMovable {
  FbxExportContext &ctx_;
  Map<ID *, IsolatedAnimData> states_;

 public:
  explicit ActionIsolation(FbxExportContext &ctx) : ctx_(ctx) {}

  bool isolate(const ActionTake &take)
  {
    bool rebuild = false;
    DEG_foreach_ID(ctx_.depsgraph, [&](ID *id) {
      AnimData *adt = BKE_animdata_from_id(id);
      if (!adt) {
        return;
      }
      const IsolatedAnimData &state = states_.lookup_or_add(id,
                                                            {adt,
                                                             adt->action,
                                                             adt->slot_handle,
                                                             eAnimData_Flag(adt->flag),
                                                             {adt->action, adt->slot_handle}});
      const auto *slot = take.bindings.lookup_ptr(id);
      bAction *action = slot ? take.action : nullptr;
      const animrig::slot_handle_t slot_handle = slot ? *slot : animrig::Slot::unassigned;
      const eAnimData_Flag flag = adt->nla_tracks.is_empty() ?
                                      state.flag :
                                      eAnimData_Flag(state.flag | ADT_NLA_EVAL_OFF);
      /* Actions other than the active one (e.g. stashed ones) may have no animation relations in
       * the export graph. */
      rebuild |= action && state.graph_binding != ActionBinding{action, slot_handle};
      if (flag == adt->flag && action == adt->action && slot_handle == adt->slot_handle) {
        return;
      }
      adt->flag = flag;
      adt->action = action;
      adt->slot_handle = slot_handle;
      tag(id);
    });
    if (!rebuild) {
      return true;
    }
    /* Build relations with the original active bindings of IDs outside of this take, so that later
     * takes using them do not need another rebuild. */
    for (auto item : states_.items()) {
      IsolatedAnimData &state = item.value;
      const bool in_take = take.bindings.contains(item.key);
      if (!in_take) {
        state.adt->action = state.action;
        state.adt->slot_handle = state.slot_handle;
      }
      state.graph_binding = {state.adt->action, state.adt->slot_handle};
    }
    const bool built = build_export_depsgraph(ctx_.bmain, ctx_.depsgraph, ctx_.params);
    for (auto item : states_.items()) {
      IsolatedAnimData &state = item.value;
      if (!take.bindings.contains(item.key)) {
        state.adt->action = nullptr;
        state.adt->slot_handle = animrig::Slot::unassigned;
      }
      tag(item.key);
    }
    return built;
  }

  /* Returns true if anything was changed and the depsgraph needs to be re-evaluated. */
  bool restore()
  {
    bool rebuild = false;
    for (const auto item : states_.items()) {
      const IsolatedAnimData &state = item.value;
      state.adt->flag = state.flag;
      state.adt->action = state.action;
      state.adt->slot_handle = state.slot_handle;
      rebuild |= state.action &&
                 state.graph_binding != ActionBinding{state.action, state.slot_handle};
      tag(item.key);
    }
    if (rebuild) {
      build_export_depsgraph(ctx_.bmain, ctx_.depsgraph, ctx_.params);
    }
    const bool changed = !states_.is_empty();
    states_.clear();
    return changed;
  }

 private:
  void tag(ID *id)
  {
    DEG_graph_id_tag_update(
        ctx_.bmain, ctx_.depsgraph, id, ID_RECALC_SYNC_TO_EVAL | ID_RECALC_ANIMATION);
  }
};

/* Create tracks for everything that can be animated, with the current (static) values. */
static AnimTracks collect_anim_tracks(FbxExportContext &ctx)
{
  AnimTracks tracks;
  for (const int64_t i : ctx.nodes.index_range()) {
    const FbxExportNode &record = ctx.nodes[i];
    /* Skip object transform curves on skinned meshes (matches Python exporter). */
    if (!record.skin_armatures.is_empty()) {
      continue;
    }
    if (const auto *bones = ctx.armature_bones.lookup_ptr(i)) {
      const bPose *pose = ctx.get_evaluated_object(i)->pose;
      for (const FbxExportBone &bone : bones->bones) {
        const float4x4 bone_local = export_bone_local_matrix(ctx, *bone.bone, pose);
        tracks.transforms.append({i, bone.node, bone.bone, decompose_transform(bone_local), {}});
      }
    }
    const float4x4 local = export_local_matrix(ctx, record);
    tracks.transforms.append({i, record.fnode, nullptr, decompose_transform(local), {}});
  }
  for (const auto item : ctx.cameras.items()) {
    tracks.cameras.append({item.key, item.value, {}, {}});
  }
  for (FbxExportShapeKey &shape_key : ctx.shape_keys) {
    if (!shape_key.channels.is_empty()) {
      tracks.shapes.append({shape_key.key, shape_key.channels});
    }
  }
  return tracks;
}

/* Sample all tracks from start to end and write the animated ones into one take. Without a
 * take, the whole evaluated scene goes into the default take. Returns true if the depsgraph was
 * evaluated at other frames and needs to be restored. */
static bool bake_animation(FbxExportContext &ctx,
                           FbxHierarchyIterator &iterator,
                           AnimTracks &tracks,
                           Scene &scene,
                           const double start,
                           const double end,
                           const double time_origin,
                           const double ticks_per_frame,
                           const ActionTake *take,
                           ActionIsolation *isolation)
{
  const bAction *action = take ? take->action : nullptr;
  const auto is_bound = [take](const ID &id) { return take && take->bindings.contains(&id); };
  bool any_bound = false;
  for (TransformTrack &track : tracks.transforms) {
    track.bound = is_bound(ctx.nodes[track.object_index].object->id);
    track.samples.clear();
    any_bound |= track.bound;
  }
  for (CameraTrack &track : tracks.cameras) {
    track.bound = is_bound(*static_cast<const ID *>(ctx.nodes[track.object_index].object->data));
    track.focal_lengths.clear();
    track.focus_distances.clear();
    any_bound |= track.bound;
  }
  for (ShapeTrack &track : tracks.shapes) {
    track.bound = is_bound(track.key->id);
    for (FbxExportShape &shape : track.channels) {
      shape.samples.clear();
    }
    any_bound |= track.bound;
  }
  const bool empty = tracks.transforms.is_empty() && tracks.cameras.is_empty() &&
                     tracks.shapes.is_empty();
  if (empty || (take && !any_bound)) {
    return false;
  }
  if (take && !isolation->isolate(*take)) {
    return true;
  }

  const double frame_step = ctx.params.animation_frame_step;
  /* The step is a float, so e.g. 4 / 0.1f is slightly less than 40. Use a tolerance so that the
   * last frame is not dropped. */
  const int64_t sample_count = int64_t(std::floor((end - start) / frame_step + 1e-4)) + 1;
  Vector<ufbxw_ktime> times;
  times.reserve(sample_count);
  Vector<float> shape_weights;
  for (int64_t sample = 0; sample < sample_count; sample++) {
    const double frame = std::min(start + double(sample) * frame_step, end);
    times.append(std::llround((frame - time_origin) * ticks_per_frame));
    BKE_scene_frame_set(&scene, float(frame));
    DEG_evaluate_on_framechange(ctx.depsgraph, float(frame));
    iterator.update_nodes();
    for (TransformTrack &track : tracks.transforms) {
      const float4x4 local = track.bone ? export_bone_local_matrix(
                                              ctx,
                                              *track.bone,
                                              ctx.get_evaluated_object(track.object_index)->pose) :
                                          export_local_matrix(ctx, ctx.nodes[track.object_index]);
      const float3 &previous_rotation = track.samples.is_empty() ? track.initial.rotation :
                                                                   track.samples.last().rotation;
      track.samples.append(decompose_transform(local, &previous_rotation));
    }
    for (CameraTrack &track : tracks.cameras) {
      const Object &object = *ctx.get_evaluated_object(track.object_index);
      const Camera &camera = *id_cast<const Camera *>(object.data);
      track.focal_lengths.append(camera.lens);
      track.focus_distances.append(BKE_camera_object_dof_distance(&object) * ctx.length_scale);
    }
    for (ShapeTrack &track : tracks.shapes) {
      sample_shape_channels(
          *DEG_get_evaluated(ctx.depsgraph, track.key), track.channels, shape_weights);
    }
  }

  const ufbxw_anim_stack stack = action ? ufbxw_create_anim_stack(ctx.fbx) :
                                          ufbxw_get_default_anim_stack(ctx.fbx);
  ufbxw_set_name(ctx.fbx, stack.id, action ? BKE_id_name(action->id) : BKE_id_name(scene.id));
  ufbxw_anim_stack_set_time_range(ctx.fbx, stack, times.first(), times.last());
  ufbxw_anim_stack_set_reference_time_range(ctx.fbx, stack, times.first(), times.last());
  const ufbxw_anim_layer layer = action ? ufbxw_create_anim_layer(ctx.fbx, stack) :
                                          ufbxw_get_default_anim_layer(ctx.fbx);
  if (action) {
    ufbxw_set_name(ctx.fbx, layer.id, "BaseLayer");
  }
  for (const TransformTrack &track : tracks.transforms) {
    for (const TransformChannel &channel : transform_channels) {
      write_transform_channel(
          ctx.fbx, layer, track, times, channel, track.bound, ctx.length_scale);
    }
  }
  for (const ShapeTrack &track : tracks.shapes) {
    write_shape_channels(ctx.fbx, layer, times, track.channels, track.bound);
  }
  for (const CameraTrack &track : tracks.cameras) {
    write_camera_channel(
        ctx.fbx, track.camera, layer, "FocalLength", times, track.focal_lengths, track.bound);
    /* Match the Python exporter by multiplying animated focus distances by 1000. */
    write_camera_channel(ctx.fbx,
                         track.camera,
                         layer,
                         "FocusDistance",
                         times,
                         track.focus_distances,
                         track.bound,
                         1000.0,
                         ctx.length_scale);
  }
  return true;
}

static ufbxw_time_mode time_mode_from_fps(const double fps)
{
  static const struct {
    double fps;
    ufbxw_time_mode mode;
  } modes[] = {
      {120.0, UFBXW_TIME_MODE_120_FPS},
      {100.0, UFBXW_TIME_MODE_100_FPS},
      {60.0, UFBXW_TIME_MODE_60_FPS},
      {50.0, UFBXW_TIME_MODE_50_FPS},
      {48.0, UFBXW_TIME_MODE_48_FPS},
      {30.0, UFBXW_TIME_MODE_30_FPS},
      {30.0 / 1.001, UFBXW_TIME_MODE_NTSC_FULL_FRAME},
      {25.0, UFBXW_TIME_MODE_PAL},
      {24.0, UFBXW_TIME_MODE_24_FPS},
      {24.0 / 1.001, UFBXW_TIME_MODE_FILM_FULL_FRAME},
      {96.0, UFBXW_TIME_MODE_96_FPS},
      {72.0, UFBXW_TIME_MODE_72_FPS},
      {60.0 / 1.001, UFBXW_TIME_MODE_59_94_FPS},
  };
  for (const auto &mode : modes) {
    if (std::abs(fps - mode.fps) <= 1e-6 * mode.fps) {
      return mode.mode;
    }
  }
  return UFBXW_TIME_MODE_CUSTOM;
}

void export_animation(FbxExportContext &ctx, FbxHierarchyIterator &iterator)
{
  Scene &scene = *DEG_get_input_scene(ctx.depsgraph);
  const double fps = scene.frames_per_second();
  const double frame_step = ctx.params.animation_frame_step;
  if (fps <= 0.0 || frame_step <= 0.0 || !std::isfinite(frame_step)) {
    return;
  }
  ufbxw_scene_set_time_mode(ctx.fbx, time_mode_from_fps(fps));
  ufbxw_scene_set_custom_frame_rate(ctx.fbx, fps);
  const double ticks_per_frame = UFBXW_KTIME_SECOND / fps;

  const int original_frame = scene.r.cfra;
  const float original_subframe = scene.r.subframe;
  const float original_frame_length = scene.r.framelen;
  Vector<float4x4> initial_matrices;
  for (const FbxExportNode &record : ctx.nodes) {
    initial_matrices.append(record.matrix_world);
  }
  const auto reset_matrices = [&]() {
    for (const int64_t i : ctx.nodes.index_range()) {
      ctx.nodes[i].matrix_world = initial_matrices[i];
    }
  };
  ActionIsolation isolation(ctx);
  bool evaluated = false;
  BLI_SCOPED_DEFER([&]() {
    ctx.shape_keys.clear();
    ctx.shape_key_indices.clear();
    scene.r.framelen = original_frame_length;
    if (!isolation.restore() && !evaluated) {
      return;
    }
    /* Object data and bind geometry are written at the original scene frame. */
    scene.r.cfra = original_frame;
    scene.r.subframe = original_subframe;
    DEG_evaluate_on_framechange(ctx.depsgraph, BKE_scene_frame_get(&scene));
    reset_matrices();
  });

  if (ctx.params.animation_mode == eFBXAnimationMode::Scene) {
    if (scene.r.sfra <= scene.r.efra) {
      AnimTracks tracks = collect_anim_tracks(ctx);
      evaluated = bake_animation(ctx,
                                 iterator,
                                 tracks,
                                 scene,
                                 scene.r.sfra,
                                 scene.r.efra,
                                 0.0,
                                 ticks_per_frame,
                                 nullptr,
                                 nullptr);
    }
    return;
  }

  VectorSet<const ID *> targets;
  for (const int64_t i : ctx.nodes.index_range()) {
    const FbxExportNode &record = ctx.nodes[i];
    if (record.skin_armatures.is_empty()) {
      targets.add(&record.object->id);
    }
    if (ctx.cameras.contains(i)) {
      targets.add(record.object->data);
    }
  }
  for (const FbxExportShapeKey &shape_key : ctx.shape_keys) {
    targets.add(&shape_key.key->id);
  }
  Map<bAction *, int64_t> take_indices;
  Vector<ActionTake> takes;
  /* Keep takes from active assignments ahead of takes found only in strips or unassigned Actions,
   * and order each group by name. Importers often use the first take that animates an object. */
  for (const ID *id : targets) {
    if (const AnimData *adt = BKE_animdata_from_id(id)) {
      const bool tweaking = (adt->flag & ADT_NLA_EDIT_ON) != 0;
      add_action_binding(tweaking ? adt->tmpact : adt->action,
                         tweaking ? adt->tmp_slot_handle : adt->slot_handle,
                         *id,
                         take_indices,
                         takes);
    }
  }
  const int64_t active_takes = takes.size();
  /* Muted tracks can contain stashed Actions. Strip timing and blending belong to Scene mode. */
  for (const ID *id : targets) {
    if (const AnimData *adt = BKE_animdata_from_id(id)) {
      for (const NlaTrack &track : adt->nla_tracks) {
        collect_strip_bindings(track.strips, *id, take_indices, takes);
      }
    }
  }
  collect_unassigned_bindings(*ctx.bmain, targets, take_indices, takes);
  const auto by_name = [](const ActionTake &a, const ActionTake &b) {
    return BLI_strcasecmp_natural(BKE_id_name(a.action->id), BKE_id_name(b.action->id)) < 0;
  };
  std::stable_sort(takes.begin(), takes.begin() + active_takes, by_name);
  std::stable_sort(takes.begin() + active_takes, takes.end(), by_name);

  /* Collect the static values before any take is evaluated. */
  AnimTracks tracks = collect_anim_tracks(ctx);
  /* Actions are evaluated in their own time, without scene time remapping. */
  scene.r.framelen = 1.0f;
  for (const ActionTake &take : takes) {
    float2 range = take.action->wrap().get_frame_range();
    if (range.x > range.y) {
      continue;
    }
    /* Ensure single frame actions are two frames long; works around some software (e.g. Unreal)
     * not handling single frame animations properly. */
    if (range.x == range.y) {
      range.y += 1.0f;
    }
    /* Nodes that are not sampled (e.g. hidden ones) keep the static pose, not the last pose of the
     * previous take. */
    reset_matrices();
    const double time_origin = ctx.params.animation_slide_to_zero ? range.x : 0.0;
    evaluated |= bake_animation(ctx,
                                iterator,
                                tracks,
                                scene,
                                range.x,
                                range.y,
                                time_origin,
                                ticks_per_frame,
                                &take,
                                &isolation);
  }
}

}  // namespace blender::io::fbx
