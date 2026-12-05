/* SPDX-FileCopyrightText: 2024 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup bke
 */

#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include "BKE_compositor.hh"
#include "BKE_sound_types.hh"

#include "BLI_bounds_types.hh"
#include "BLI_map.hh"
#include "BLI_set.hh"
#include "BLI_utility_mixins.hh"
#include "BLI_vector.hh"

#include "DNA_listBase.h"

namespace blender {

struct Depsgraph;
struct Image;
struct RenderResult;
struct RenderSlot;

namespace nodes::eval_log {
class NodesEvalLog;
}  // namespace nodes::eval_log

namespace bke {

/* Runtime data specific to the compositing trees. */
class CompositorRuntime {
 public:
  /* A nodes log of the last compositor evaluation. */
  std::unique_ptr<nodes::eval_log::NodesEvalLog> nodes_evaluation_log;
  /* Cached data for the interactive compositor. */
  bke::compositor::Cache cache;
  /* A dependency graph used for interactive compositing. This is initialized the first time it is
   * needed, and then kept persistent for the lifetime of the scene. This is done to allow the
   * compositor to track changes to resources its uses as well as reduce the overhead of creating
   * the dependency graph every time it executes. */
  Depsgraph *preview_depsgraph = nullptr;
  /* Frame of the file that the last interactive evaluation read render passes from, to
   * evaluate again when this changes. */
  std::optional<int> input_file_frame;
  /* The compositor was edited since the last render. The Render Viewer then shows the output of
   * interactive compositing rather than the final composite of the render. */
  bool edited_since_render = false;
  /* The interactive output image was computed since the last render. Until then the Render Viewer
   * shows the render result, rather than an empty or outdated output image. */
  bool output_image_computed = false;

  ~CompositorRuntime();
};

/* Runtime data specific to the sequencer, e.g. when using scene strips. */
class SequencerRuntime {
 public:
  Depsgraph *depsgraph = nullptr;
  /* Images of the output per display channel shown in Render Viewers, not in Main and not saved,
   * see #BKE_image_scene_sequencer_ensure. */
  Map<int, Image *> output_images;

  ~SequencerRuntime();
};

/* Render slots shown in the Render Viewer, see #BKE_render_slots.hh. */
class RenderSlots {
 public:
  /* Last render, previous renders from new to old, snapshots from old to new, then the animation
   * slot. */
  ListBaseT<RenderSlot> list;
  /* Displayed slot. */
  int active = 0;

  ~RenderSlots();
};

/* Audio runtime data. */
struct SoundAnimationUse;
struct SoundRecording;

enum class AudioAnimationWriteState {
  Normal,
  Bake,
};

enum class AudioAnimationCacheType {
  None,
  Automatic,
  Explicit,
};

struct SceneAudioRuntime {
  AUD_Sequence sound_scene;
  AUD_Handle playback_handle;
  AUD_Handle sound_scrub_handle;
  Set<AUD_SequenceEntry> speaker_handles;
  bool volume_update_needed = false;
  /* Set by the depsgraph when an input to this evaluated #Scene's animation cache changes. */
  bool animation_cache_dirty = true;
  /* Controls how evaluated audio updates write to Audaspace. */
  AudioAnimationWriteState animation_write_state = AudioAnimationWriteState::Normal;
  /* Automatic caches only contain directly evaluable animation. Explicit caches can also contain
   * dependency-driven values and can satisfy automatic requests while clean and compatible. */
  AudioAnimationCacheType animation_cache_type = AudioAnimationCacheType::None;
  /* Identity of the frame-change handler lists associated with the current audio cache state.
   * An empty value means that no frame-change handlers were present. */
  std::optional<uint64_t> animation_cache_frame_change_handlers_hash;
  /* Inclusive frame ranges currently stored in the evaluated Scene's audio cache, sorted and
   * separated by frames that are not stored. */
  Vector<Bounds<int>> cached_animation_frames;
  /* Audio state of rendered frames that isn't stored per frame, see
   * #BKE_sound_recording_ensure. Owned by the readers of the render's audio. */
  std::weak_ptr<SoundRecording> recording;
  /* Held by readers of the audio animation that don't lock the audio device, see
   * #BKE_sound_audio_animation_use. */
  std::weak_ptr<SoundAnimationUse> animation_use;
};

/* Output file of an animation render for one frame and view, see #BKE_image_render_source. */
struct RenderOutputFile {
  /* File of the frame, empty if it doesn't exist. */
  std::string filepath;
  /* Movie or image sequence to read the frame from, the same for all frames. */
  std::string image_filepath;
  bool is_movie = false;
  /* Frame number in the movie or image sequence. */
  int image_frame = 0;
};

class SceneRuntime : NonCopyable, NonMovable {
 public:
  CompositorRuntime compositor;
  SequencerRuntime sequencer;
  SceneAudioRuntime audio;

  RenderSlots render_slots;

  /* Images shown in Render Viewer editor, runtime only and not in Main. */
  Image *render_image = nullptr;
  Image *viewer_image = nullptr;
  /* Output of interactive compositing, shown once the compositor is edited after rendering. */
  Image *compositor_output_image = nullptr;

  /* Render result of the EXR cache or multilayer output file that was last read, see
   * #BKE_image_render_file_acquire. */
  RenderResult *render_cache = nullptr;
  std::string render_cache_filepath;
  /* Image sequence or movie of the render output, see #BKE_image_render_output_acquire. */
  Image *render_output_image = nullptr;
  /* Files of animation renders looked up per frame, kept until the scene changes to avoid
   * building paths and accessing the file system on every redraw. EXR cache files are empty if
   * they don't exist. Output files are per frame and view. */
  Map<int, std::string> render_cache_files;
  Map<std::pair<int, int>, RenderOutputFile> render_output_files;

  ~SceneRuntime();
};

}  // namespace bke
}  // namespace blender
