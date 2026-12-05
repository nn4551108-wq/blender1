/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

#pragma once

/** \file
 * \ingroup bke
 *
 * Files written by animation renders, read to display and composite frames in the animation
 * render slot: the EXR cache with render layers and passes, and the render output.
 */

#include <cstdint>
#include <optional>
#include <string>

namespace blender {

struct ImageFormatData;
struct ImBuf;
struct Main;
struct ReportList;
struct RenderResult;
struct Scene;
struct ImageUser;

/** Where the render result of a frame comes from. */
enum class ImageRenderSource : int8_t {
  /** Render result in the active render slot. */
  Slot,
  /** EXR cache file. */
  Cache,
  /** Render output file. */
  Output,
  /** Nothing, as the animation slot has no file for the frame. */
  None,
};

inline bool BKE_image_render_source_is_file(const ImageRenderSource source)
{
  return source == ImageRenderSource::Cache || source == ImageRenderSource::Output;
}

/**
 * Path of the render output image for \a frame, from #RenderData.pic and \a format.
 * Without \a use_frames, there is only a frame number where the path has `#`.
 * \a r_filepath must be #FILE_MAX in size. Returns false and reports errors if the path is
 * invalid.
 */
bool BKE_image_render_output_filepath(const Main *bmain,
                                      const Scene *scene,
                                      int frame,
                                      const ImageFormatData *format,
                                      bool use_frames,
                                      ReportList *reports,
                                      char *r_filepath);
/**
 * Path of the EXR cache file for \a frame, see #RenderData.exr_cache_path. \a r_filepath must be
 * #FILE_MAX in size. Returns false and reports errors if the path is invalid.
 */
bool BKE_image_render_cache_filepath(
    const Main *bmain, const Scene *scene, int frame, ReportList *reports, char *r_filepath);

/**
 * Frame of the files used at \a frame. Outside the scene frame range, files of the first or last
 * frame are used.
 */
int BKE_image_render_file_frame(const Scene *scene, int frame);

/**
 * Source of the render result displayed at \a frame. When the active render slot is the
 * animation slot, this is a file: the EXR cache file, or else a multilayer EXR output file. When
 * \a iuser shows the final output, this may also be an output file without render layers.
 *
 * #ImageRenderSource::Slot for still slots, which show their render result at any frame, and for
 * the frame the animation slot has in memory. #ImageRenderSource::None if there is no file. Only
 * on the main thread, as files are read there.
 *
 * \param iuser: Image user to display the result with, or null for the render layers and passes
 * the compositor uses.
 * \param r_filepath: Optionally returns the path of the file.
 */
ImageRenderSource BKE_image_render_source(Scene *scene,
                                          int frame,
                                          const ImageUser *iuser = nullptr,
                                          std::string *r_filepath = nullptr);

/**
 * Read the render layers file of #BKE_image_render_source, keeping the last one read in memory.
 * The returned render result is user counted, free it with #RE_FreeRenderResult on the main
 * thread.
 */
RenderResult *BKE_image_render_file_acquire(Scene *scene, int frame);
/** Same, with the frame of the active render slot already known. Optionally returns the source. */
RenderResult *BKE_image_render_file_acquire(Scene *scene,
                                            int frame,
                                            std::optional<int> slot_frame,
                                            ImageRenderSource *r_source = nullptr);

/**
 * Image buffer of the output file for \a frame and \a view, when #BKE_image_render_source is
 * #ImageRenderSource::Output and the output has no render layers. Free with #IMB_freeImBuf.
 */
ImBuf *BKE_image_render_output_acquire(Scene *scene, int frame, int view);

/** Output files have the view transform applied, unlike linear formats like EXR. */
bool BKE_image_render_output_is_display_referred(const Scene *scene);

/**
 * Look up files again, as scene settings that determine file paths may have changed. Files are
 * looked up once per frame otherwise, not on every redraw.
 */
void BKE_image_render_files_tag_update(Scene *scene);

/** Look up and read files again, as they may have been written again by a render. */
void BKE_image_render_files_free(Scene *scene);

}  // namespace blender
