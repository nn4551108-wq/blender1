/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edrend
 *
 * Animation player, playing movie and image sequence files in the Render Viewer.
 */

#include <algorithm>
#include <climits>
#include <string>

#include "BLI_fileops.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_memory_utils.hh"
#include "BLI_path_utils.hh"
#include "BLI_rect.hh"
#include "BLI_string.hh"

#include "DNA_scene_types.h"
#include "DNA_space_types.h"
#include "DNA_userdef_types.h"
#include "DNA_windowmanager_types.h"

#include "BKE_context.hh"
#include "BKE_global.hh"
#include "BKE_image.hh"
#include "BKE_image_format.hh"
#include "BKE_main.hh"
#include "BKE_path_templates.hh"
#include "BKE_render_slots.hh"
#include "BKE_report.hh"
#include "BKE_screen.hh"

#include "DEG_depsgraph.hh"

#include "IMB_colormanagement.hh"
#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"

#include "MOV_read.hh"
#include "MOV_util.hh"

#include "RNA_access.hh"
#include "RNA_prototypes.hh"

#include "UI_interface_c.hh"
#include "UI_interface_layout.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_animation_player.hh"
#include "ED_image.hh"
#include "ED_screen.hh"

namespace blender {

struct AnimationFiles {
  std::string output_path;
  int frame_start = 1;
  int frame_end = 1;
  int width = 0;
  int height = 0;
  short fps = 24;
  float fps_base = 1.0f;
  MediaType media_type = MEDIA_TYPE_IMAGE;
  char imtype = R_IMF_IMTYPE_PNG;
  std::string colorspace;
  bool is_still = false;
};

static bool animation_files_from_movie(const char *filepath, AnimationFiles &r_files)
{
  ColorManagedColorspaceSettings colorspace_settings = {};
  MovieReader *anim = MOV_open_valid_file(
      filepath, ImBufFlags::Zero, 0, true, &colorspace_settings);
  if (anim == nullptr) {
    return false;
  }

  r_files.output_path = filepath;
  r_files.frame_end = std::max(MOV_get_duration_frames(anim), 1);
  r_files.width = MOV_get_image_width(anim);
  r_files.height = MOV_get_image_height(anim);
  MOV_get_fps_num_denom(anim, r_files.fps, r_files.fps_base);
  r_files.media_type = MEDIA_TYPE_VIDEO;
  r_files.imtype = R_IMF_IMTYPE_FFMPEG;
  r_files.colorspace = colorspace_settings.name;
  MOV_close(anim);
  return true;
}

static bool animation_files_from_image(StringRefNull filepath,
                                       AnimationFiles &r_files,
                                       ReportList *reports)
{
  ColorManagedColorspaceSettings colorspace_settings = {};
  ImBuf *ibuf = IMB_load_image_from_filepath(
      filepath.c_str(), ImBufFlags::Test | ImBufFlags::MultiLayer, &colorspace_settings);
  if (ibuf == nullptr) {
    BKE_reportf(reports, RPT_ERROR, "Cannot read \"%s\"", filepath.c_str());
    return false;
  }

  const bool is_multilayer = flag_is_set(ibuf->flags, ImBufFlags::MultiLayer);

  r_files.colorspace = colorspace_settings.name;
  r_files.width = ibuf->x;
  r_files.height = ibuf->y;
  r_files.media_type = is_multilayer ? MEDIA_TYPE_MULTI_LAYER_IMAGE : MEDIA_TYPE_IMAGE;
  r_files.imtype = is_multilayer ? char(R_IMF_IMTYPE_MULTILAYER) :
                                   BKE_ftype_to_imtype(ibuf->ftype, &ibuf->foptions);
  IMB_freeImBuf(ibuf);

  /* Decode frame from file path. */
  char dirpath[FILE_MAX], filename[FILE_MAXFILE];
  BLI_path_split_dir_file(filepath.c_str(), dirpath, filename);

  char head[FILE_MAX], tail[FILE_MAX];
  ushort digits_len = 0;
  const int frame = BLI_path_sequence_decode(filename, head, tail, &digits_len);
  if (digits_len == 0) {
    r_files.is_still = true;
    return true;
  }

  /* Setup output path to match files, with appropriate number of # digits. */
  r_files.output_path = std::string(dirpath) + head + std::string(digits_len, '#') + tail;

  /* Detect frame range based on files that exist. */
  r_files.frame_start = frame;
  r_files.frame_end = frame;
  direntry *entries = nullptr;
  const uint entries_num = BLI_filelist_dir_contents(dirpath, &entries);
  for (const direntry &entry : Span(entries, entries_num)) {
    char entry_head[FILE_MAX], entry_tail[FILE_MAX];
    ushort entry_digits_len = 0;
    const int entry_frame = BLI_path_sequence_decode(
        entry.relname, entry_head, entry_tail, &entry_digits_len);
    if (entry_digits_len > 0 && STREQ(entry_head, head) && STREQ(entry_tail, tail)) {
      r_files.frame_start = std::min(r_files.frame_start, entry_frame);
      r_files.frame_end = std::max(r_files.frame_end, entry_frame);
    }
  }
  BLI_filelist_free(entries, entries_num);

  return true;
}

static void animation_files_scene_setup(Scene &scene,
                                        const AnimationFiles &files,
                                        const AnimationPlayerArgs &args)
{
  RenderData &rd = scene.r;

  /* Set render and output settings to match the files. */
  rd.scemode &= ~R_EXTENSION;
  STRNCPY(rd.pic, BKE_path_template_escape(files.output_path).c_str());
  BKE_image_format_media_type_set(&rd.im_format, &scene.id, files.media_type);
  BKE_image_format_set(&rd.im_format, &scene.id, files.imtype);

  rd.xsch = files.width;
  rd.ysch = files.height;
  rd.size = 100;

  rd.sfra = files.frame_start;
  rd.efra = files.frame_end;

  rd.frame_step = std::max(args.frame_step, 1);
  if (files.media_type == MEDIA_TYPE_VIDEO) {
    /* Increase end frame for video to contain frames with stepping. */
    rd.efra = rd.sfra + (files.frame_end - files.frame_start) * rd.frame_step;
  }

  rd.frs_sec = files.fps;
  rd.frs_sec_base = files.fps_base;
  if (args.fps) {
    rd.frs_sec = short(std::clamp(*args.fps, 1, SHRT_MAX));
    rd.frs_sec_base = std::max(args.fps_base, 1e-5f);
  }

  /* Play chosen part of the frames with the preview range. */
  if (args.frame_start || args.frame_end) {
    rd.flag |= SCER_PRV_RANGE;
    rd.psfra = std::clamp(args.frame_start.value_or(rd.sfra), MINAFRAME, MAXFRAME);
    rd.pefra = std::clamp(args.frame_end.value_or(rd.efra), MINAFRAME, MAXFRAME);
  }
  else {
    rd.flag &= ~SCER_PRV_RANGE;
  }
  rd.cfra = scene.playback_start();

  /* Stay in the range of the files when changing frames. */
  rd.flag |= SCER_LOCK_FRAME_SELECTION | SCER_WRAP_TIMELINE_NAVIGATION;

  BKE_render_slots_animation_output_tag_update(&scene);
}

static void animation_files_color_management_set(Scene &scene, const AnimationFiles &files)
{
  /* Scene linear float goes through default view transform. */
  if (BKE_imtype_requires_linear_float(files.imtype)) {
    return;
  }

  /* Set display device to match image color space, so HDR and wide gamut work. */
  ColorManagedDisplaySettings &display = scene.display_settings;
  const char *display_name = IMB_colormanagement_display_find_for_space(files.colorspace.c_str());
  if (display_name) {
    STRNCPY(display.display_device, display_name);
  }

  /* Set untonemapped view transform since this is already display referred. */
  ColorManagedViewSettings &view = scene.view_settings;
  STRNCPY(view.view_transform,
          IMB_colormanagement_view_get_untonemapped_or_default_name(display.display_device));
  STRNCPY(view.look, "None");
}

static int image_editor_info_line_height(const AnimationFiles &files)
{
  return files.is_still ? 0 : UI_UNIT_Y + 1;
}

/* The Render Viewer, or the Image Editor showing \a still_image. */
static bool area_is_player(const ScrArea &area, const Image *still_image)
{
  if (area.spacetype != SPACE_IMAGE) {
    return false;
  }
  const SpaceImage *sima = area.spacedata.first_as<SpaceImage>();
  return still_image ? sima->image == still_image : (sima->flag & SI_RENDER_VIEWER);
}

/* Change the window to only have a Render Viewer editor and nothing else. */
static ScrArea *animation_player_window_setup(bContext *C,
                                              wmWindow *win,
                                              const AnimationFiles &files,
                                              const AnimationPlayerArgs &args,
                                              Image *still_image)
{
  bScreen *screen = WM_window_get_active_screen(win);
  ScrArea *area_viewer = BKE_screen_find_big_area(screen, SPACE_TYPE_ANY, 0);
  CTX_wm_area_set(C, area_viewer);
  if (area_viewer->spacetype != SPACE_IMAGE) {
    ED_area_newspace(C, area_viewer, SPACE_IMAGE, true);
  }
  SpaceImage *sima = area_viewer->spacedata.first_as<SpaceImage>();
  if (still_image) {
    ED_space_image_set(CTX_data_main(C), sima, still_image, false);
  }
  else {
    ED_space_image_render_viewer_set(sima, true);
    /* Normally set on draw. Set it now so the footer with playback controls polls successfully,
     * for the region sizes to include it. */
    sima->iuser_scene = WM_window_get_active_scene(win);
  }

  /* Closing an area can split and free others, so find the area to keep again each time. */
  for (int iteration = 0; iteration < 100; iteration++) {
    ScrArea *area_close = nullptr;
    bool found_viewer = false;
    for (ScrArea &area : screen->areabase) {
      if (!found_viewer && area_is_player(area, still_image)) {
        found_viewer = true;
      }
      else {
        area_close = &area;
        break;
      }
    }
    if (area_close == nullptr) {
      break;
    }

    /* Closing unsets the window in the context. */
    CTX_wm_window_set(C, win);
    CTX_wm_area_set(C, area_close);
    if (WM_operator_name_call(
            C, "SCREEN_OT_area_close", wm::OpCallContext::ExecDefault, nullptr, nullptr) !=
        OPERATOR_FINISHED)
    {
      break;
    }
  }
  CTX_wm_window_set(C, win);

  /* A temporary screen has no top bar and status bar. They are freed on refresh, exit them first
   * to free their handlers. */
  for (ScrArea &area : win->global_areas.areabase) {
    ED_area_exit(C, &area);
  }
  screen->temp = true;
  ED_screen_refresh(C, CTX_wm_manager(C), win);

  /* Fit the frames at their resolution, with the header, and the footer and file info line of the
   * Render Viewer. */
  const int2 min_size = int2(int(args.window_min_size.x * UI_SCALE_FAC),
                             int(args.window_min_size.y * UI_SCALE_FAC));
  const int ui_height = ED_area_headersize() + (files.is_still ? 0 : ED_area_footersize()) +
                        image_editor_info_line_height(files);
  WM_window_size_set(
      win,
      int2(std::max(files.width, min_size.x), std::max(files.height + ui_height, min_size.y)));
  ED_screen_refresh(C, CTX_wm_manager(C), win);

  for (ScrArea &area : screen->areabase) {
    if (area_is_player(area, still_image)) {
      return &area;
    }
  }
  return nullptr;
}

static void animation_player_image_editor_setup(ScrArea &area, const AnimationFiles &files)
{
  SpaceImage *sima = area.spacedata.first_as<SpaceImage>();

  /* Hide overlays and gizmos. */
  sima->overlay.flag &= ~SI_OVERLAY_SHOW_OVERLAYS;
  sima->gizmo_flag |= SI_GIZMO_HIDE;

  ARegion *region = BKE_area_find_region_type(&area, RGN_TYPE_WINDOW);
  if (region == nullptr || files.width <= 0 || files.height <= 0) {
    return;
  }

  /* Compute visible rectangle to fit image into. */
  const rcti &visible = *ED_region_visible_rect(region);
  const float2 rect_min(visible.xmin, visible.ymin);
  const float2 rect_max(visible.xmax + 1, visible.ymax + 1 - image_editor_info_line_height(files));
  const float2 rect_size = rect_max - rect_min;
  const float2 rect_center = (rect_min + rect_max) * 0.5f;

  /* Compute zoom factor to fit in visible rectangle. */
  const float zoom = std::min(
      {1.0f, rect_size.x / float(files.width), rect_size.y / float(files.height)});
  if (zoom <= 0.0f) {
    return;
  }

  /* Compute image editor offset and zoom parameters to fit. */
  const float2 region_size(BLI_rcti_size_x(&region->winrct) + 1,
                           BLI_rcti_size_y(&region->winrct) + 1);
  const float2 region_center = region_size * 0.5f;
  const float2 offset = math::round((region_center - rect_center) / zoom);
  sima->zoom = zoom;
  sima->xof = offset.x;
  sima->yof = offset.y;
}

static void cache_memory_set(bContext *C, const int cache_memory)
{
  /* Set memory cache limit through RNA to trigger required updates. */
  PointerRNA system_ptr = RNA_pointer_create_discrete(nullptr, RNA_PreferencesSystem, &U);
  PropertyRNA *prop = RNA_struct_find_property(&system_ptr, "memory_cache_limit");
  RNA_property_int_set(&system_ptr, prop, cache_memory);
  RNA_property_update(C, &system_ptr, prop);
}

bool ED_animation_player_start(bContext *C, const AnimationPlayerArgs &args, ReportList *reports)
{
  Main *bmain = CTX_data_main(C);

  wmWindow *win_prev = CTX_wm_window(C);
  BLI_SCOPED_DEFER([&]() { CTX_wm_window_set(C, win_prev); });

  wmWindow *win = CTX_wm_manager(C)->windows.first();

  char filepath[FILE_MAX];
  STRNCPY(filepath, args.filepath.c_str());
  BLI_path_abs(filepath, BKE_main_blendfile_path(bmain));
  BLI_path_abs_from_cwd(filepath);
  if (!BLI_is_file(filepath)) {
    BKE_reportf(reports, RPT_ERROR, "File \"%s\" not found", filepath);
    return false;
  }

  /* Don't prompt to save changes on exit. */
  U.uiflag &= ~USER_SAVE_PROMPT;

  if (args.cache_memory > 0) {
    cache_memory_set(C, args.cache_memory);
  }

  AnimationFiles files;
  if (MOV_is_movie_file(filepath)) {
    if (!animation_files_from_movie(filepath, files)) {
      BKE_reportf(reports, RPT_ERROR, "Cannot read \"%s\"", filepath);
      return false;
    }
  }
  else if (!animation_files_from_image(filepath, files, reports)) {
    return false;
  }

  CTX_wm_window_set(C, win);
  Scene &scene = *CTX_data_scene(C);
  Image *still_image = nullptr;
  if (files.is_still) {
    /* Load still image as an image datablock in the image editor. */
    still_image = BKE_image_load_exists(bmain, filepath);
    if (still_image == nullptr) {
      BKE_reportf(reports, RPT_ERROR, "Cannot read \"%s\"", filepath);
      return false;
    }
    still_image->flag |= IMA_VIEW_AS_RENDER;
  }
  else {
    /* Load image sequencer or movie in the render viewer. */
    animation_files_scene_setup(scene, files, args);
    BKE_render_slot_set_active_animation(&scene);
  }
  animation_files_color_management_set(scene, files);
  DEG_id_tag_update(&scene.id, ID_RECALC_SYNC_TO_EVAL);

  ScrArea *area = animation_player_window_setup(C, win, files, args, still_image);
  WM_window_title_set(win, BLI_path_basename(filepath));

  /* Play with the context of the new scene and layout. */
  CTX_wm_window_set(C, win);
  CTX_wm_area_set(C, area);
  if (area) {
    animation_player_image_editor_setup(*area, files);
    ED_area_tag_redraw(area);
    CTX_wm_region_set(C, BKE_area_find_region_type(area, RGN_TYPE_WINDOW));
  }
  if (!files.is_still) {
    ED_screen_animation_play(C, -1, 1);
  }

  return true;
}

}  // namespace blender
