/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edrend
 *
 * Play animations in the Render Viewer: the animation render slot, or movie and image sequence
 * files.
 */

#include <algorithm>
#include <string>

#include "BLI_fileops.hh"
#include "BLI_listbase.hh"
#include "BLI_math_vector.hh"
#include "BLI_path_utils.hh"
#include "BLI_rect.hh"
#include "BLI_string.hh"

#include "DNA_scene_types.h"
#include "DNA_space_types.h"
#include "DNA_userdef_types.h"

#include "BKE_context.hh"
#include "BKE_global.hh"
#include "BKE_image.hh"
#include "BKE_image_format.hh"
#include "BKE_main.hh"
#include "BKE_path_templates.hh"
#include "BKE_render_slots.hh"
#include "BKE_report.hh"
#include "BKE_scene.hh"
#include "BKE_screen.hh"

#include "IMB_colormanagement.hh"
#include "IMB_imbuf.hh"
#include "IMB_imbuf_types.hh"

#include "MOV_read.hh"
#include "MOV_util.hh"

#include "RNA_access.hh"
#include "RNA_builder.hh"
#include "RNA_define.hh"

#include "UI_interface_c.hh"
#include "UI_interface_layout.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "ED_image.hh"
#include "ED_screen.hh"

#include "wm_window.hh"

#include "render_intern.hh"

namespace blender {

/* -------------------------------------------------------------------- */
/** \name Play Render Viewer Operator
 * \{ */

static wmOperatorStatus render_view_play_animation_invoke(bContext *C,
                                                          wmOperator *op,
                                                          const wmEvent *event)
{
  /* Use a Render Viewer that is open already, or open one as for rendering. When rendering keeps
   * the user interface, use a new window. */
  wmWindow *win_show = nullptr;
  ScrArea *area = find_area_showing_render_result(C, CTX_data_scene(C), &win_show);
  if (area) {
    if (win_show && win_show != CTX_wm_window(C)) {
      wm_window_raise(win_show);
    }
  }
  else {
    const int display_type = (U.render_display_type == USER_RENDER_DISPLAY_NONE) ?
                                 USER_RENDER_DISPLAY_WINDOW :
                                 U.render_display_type;
    area = render_view_open_ex(C, event->xy[0], event->xy[1], op->reports, display_type);
    if (area == nullptr) {
      return OPERATOR_CANCELLED;
    }
  }

  /* Show the final output of the animation slot, read from the render output files. */
  SpaceImage *sima = area->spacedata.first_as<SpaceImage>();
  sima->render_stage = SI_RENDER_STAGE_COMPOSITOR;
  sima->render_display_compositor = SI_RENDER_DISPLAY_COMPOSITOR_OUTPUT;
  ED_space_image_render_viewer_update(sima);
  if (sima->iuser_scene) {
    BKE_render_slot_set_active_animation(sima->iuser_scene);
  }
  ED_area_tag_redraw(area);

  if (ED_screen_animation_playing(CTX_wm_manager(C)) == nullptr) {
    ED_screen_animation_play(C, -1, 1);
  }

  return OPERATOR_FINISHED;
}

void RENDER_OT_view_play_animation(wmOperatorType *ot)
{
  /* identifiers */
  ot->name = "Play Render Viewer";
  ot->description = "Play the rendered animation in the Render Viewer";
  ot->idname = "RENDER_OT_view_play_animation";

  /* API callbacks. */
  ot->invoke = render_view_play_animation_invoke;
  ot->poll = ED_operator_screenactive;
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Play Animation Files Operator
 * \{ */

struct AnimationFiles {
  /** Render output path, with `#` for the frame number of image sequences. */
  std::string output_path;
  int frame_start = 1;
  int frame_end = 1;
  int width = 0;
  int height = 0;
  short fps = 24;
  float fps_base = 1.0f;
  MediaType media_type = MEDIA_TYPE_IMAGE;
  char imtype = R_IMF_IMTYPE_PNG;
  /** Color space of the files. */
  std::string colorspace;
  /** A file without frame number is shown as image in an Image Editor instead. */
  bool is_still = false;
};

static bool animation_files_from_movie(const char *filepath, AnimationFiles &r_files)
{
  ColorManagedColorspaceSettings colorspace_settings = {};
  MovieReader *anim = openanim(filepath, ImBufFlags::Zero, 0, true, &colorspace_settings);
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

/**
 * Find the image sequence containing the file, with the frame number replaced by `#` and the
 * frame range of all files in the directory. For example `shot_####.png` for `shot_0003.png`.
 * Without frame number in the file name, it's a still image.
 */
static bool animation_files_from_image(const char *filepath,
                                       AnimationFiles &r_files,
                                       ReportList *reports)
{
  /* Match the file format, to display linear and display referred images correctly. */
  ColorManagedColorspaceSettings colorspace_settings = {};
  ImBuf *ibuf = IMB_load_image_from_filepath(
      filepath, ImBufFlags::Test | ImBufFlags::MultiLayer, &colorspace_settings);
  if (ibuf == nullptr) {
    BKE_reportf(reports, RPT_ERROR, "Cannot read \"%s\"", filepath);
    return false;
  }
  r_files.colorspace = colorspace_settings.name;
  const bool is_multilayer = flag_is_set(ibuf->flags, ImBufFlags::MultiLayer);
  r_files.width = ibuf->x;
  r_files.height = ibuf->y;
  r_files.media_type = is_multilayer ? MEDIA_TYPE_MULTI_LAYER_IMAGE : MEDIA_TYPE_IMAGE;
  r_files.imtype = is_multilayer ? char(R_IMF_IMTYPE_MULTILAYER) :
                                   BKE_ftype_to_imtype(ibuf->ftype, &ibuf->foptions);
  IMB_freeImBuf(ibuf);

  char dirpath[FILE_MAX], filename[FILE_MAXFILE];
  BLI_path_split_dir_file(filepath, dirpath, filename);

  char head[FILE_MAX], tail[FILE_MAX];
  ushort digits_len = 0;
  const int frame = BLI_path_sequence_decode(filename, head, tail, &digits_len);
  if (digits_len == 0) {
    r_files.is_still = true;
    return true;
  }

  /* Frame range of the files with the same name apart from the frame number. */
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

  r_files.output_path = std::string(dirpath) + head + std::string(digits_len, '#') + tail;
  return true;
}

/* Scene with the files as render output, to display them in the Render Viewer. */
static Scene *animation_files_scene_add(Main *bmain,
                                        const char *name,
                                        const AnimationFiles &files,
                                        wmOperator *op)
{
  Scene *scene = BKE_scene_add(bmain, name);
  RenderData &rd = scene->r;

  rd.scemode &= ~R_EXTENSION;
  STRNCPY(rd.pic, BKE_path_template_escape(files.output_path).c_str());
  BKE_image_format_media_type_set(&rd.im_format, &scene->id, files.media_type);
  BKE_image_format_set(&rd.im_format, &scene->id, files.imtype);

  rd.xsch = files.width;
  rd.ysch = files.height;
  rd.size = 100;

  rd.sfra = files.frame_start;
  rd.efra = files.frame_end;
  rd.frs_sec = files.fps;
  rd.frs_sec_base = files.fps_base;
  if (RNA_struct_property_is_set(op->ptr, "fps")) {
    rd.frs_sec = RNA_int_get(op->ptr, "fps");
    rd.frs_sec_base = RNA_float_get(op->ptr, "fps_base");
  }

  /* Play part of the frames with the preview range. */
  const bool has_start = RNA_struct_property_is_set(op->ptr, "frame_start");
  const bool has_end = RNA_struct_property_is_set(op->ptr, "frame_end");
  if (has_start || has_end) {
    rd.flag |= SCER_PRV_RANGE;
    rd.psfra = has_start ? RNA_int_get(op->ptr, "frame_start") : rd.sfra;
    rd.pefra = has_end ? RNA_int_get(op->ptr, "frame_end") : rd.efra;
  }
  rd.cfra = scene->playback_start();

  /* Stay in the range of the files when changing frames. */
  rd.flag |= SCER_LOCK_FRAME_SELECTION | SCER_WRAP_TIMELINE_NAVIGATION;

  return scene;
}

/**
 * Display the files with the scene color management, editable in the sidebar. Linear files like
 * EXR use the default view transform.
 *
 * Display referred files already had a view transform applied. Show them as they are by default,
 * on the display they were encoded for, like sRGB, Display P3 or Rec.2100-PQ for HDR video. The
 * display is emulated on the actual display device.
 */
static void animation_files_color_management_set(Scene &scene, const AnimationFiles &files)
{
  if (BKE_imtype_requires_linear_float(files.imtype)) {
    return;
  }

  ColorManagedDisplaySettings &display = scene.display_settings;
  if (const char *display_name = IMB_colormanagement_display_find_for_space(
          files.colorspace.c_str()))
  {
    STRNCPY(display.display_device, display_name);
  }

  ColorManagedViewSettings &view = scene.view_settings;
  STRNCPY(view.view_transform,
          IMB_colormanagement_view_get_untonemapped_or_default_name(display.display_device));
  STRNCPY(view.look, "None");
}

/**
 * Height of the file info line at the top of the Render Viewer, including its last pixel row.
 * The Image Editor showing a still image has none.
 */
static int info_line_height(const AnimationFiles &files)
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

/**
 * Turn the window into a Render Viewer window: like a render displayed in a new window, it has a
 * single Render Viewer area without top bar and status bar, sized to fit the render. A still image
 * is shown in an Image Editor instead.
 */
static ScrArea *animation_files_window_setup(bContext *C,
                                             wmWindow *win,
                                             const AnimationFiles &files,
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
   * Render Viewer. The minimum size fits the header buttons. */
  const int2 min_size = int2(int(640 * UI_SCALE_FAC), int(480 * UI_SCALE_FAC));
  const int ui_height = ED_area_headersize() + (files.is_still ? 0 : ED_area_footersize()) +
                        info_line_height(files);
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

/**
 * Show only the frames, and fit them between the file info line at the top of the region and an
 * overlapping footer, scaling down if the window is too small.
 */
static void animation_files_view_setup(ScrArea &area, const AnimationFiles &files)
{
  SpaceImage *sima = area.spacedata.first_as<SpaceImage>();
  sima->overlay.flag &= ~SI_OVERLAY_SHOW_OVERLAYS;
  sima->gizmo_flag |= SI_GIZMO_HIDE;

  ARegion *region = BKE_area_find_region_type(&area, RGN_TYPE_WINDOW);
  if (region == nullptr || files.width <= 0 || files.height <= 0) {
    return;
  }

  /* Pixel edges of the region and the space to fit in, in region space. */
  const rcti &visible = *ED_region_visible_rect(region);
  const float2 rect_min(visible.xmin, visible.ymin);
  const float2 rect_max(visible.xmax + 1, visible.ymax + 1 - info_line_height(files));
  const float2 region_size(BLI_rcti_size_x(&region->winrct) + 1,
                           BLI_rcti_size_y(&region->winrct) + 1);

  const float2 rect_size = rect_max - rect_min;
  const float zoom = std::min(
      {1.0f, rect_size.x / float(files.width), rect_size.y / float(files.height)});
  if (zoom <= 0.0f) {
    return;
  }

  /* The image is centered in the region by default, offset it to the center of the rectangle. */
  const float2 region_center = region_size * 0.5f;
  const float2 rect_center = (rect_min + rect_max) * 0.5f;
  const float2 offset = math::round((region_center - rect_center) / zoom);
  sima->zoom = zoom;
  sima->xof = offset.x;
  sima->yof = offset.y;
}

static wmOperatorStatus render_view_play_files_exec(bContext *C, wmOperator *op)
{
  Main *bmain = CTX_data_main(C);

  char filepath[FILE_MAX];
  RNA_string_get(op->ptr, "filepath", filepath);
  BLI_path_abs(filepath, BKE_main_blendfile_path(bmain));
  BLI_path_abs_from_cwd(filepath);
  if (!BLI_is_file(filepath)) {
    BKE_reportf(op->reports, RPT_ERROR, "File \"%s\" not found", filepath);
    return OPERATOR_CANCELLED;
  }

  AnimationFiles files;
  if (MOV_is_movie_file(filepath)) {
    if (!animation_files_from_movie(filepath, files)) {
      BKE_reportf(op->reports, RPT_ERROR, "Cannot read \"%s\"", filepath);
      return OPERATOR_CANCELLED;
    }
  }
  else if (!animation_files_from_image(filepath, files, op->reports)) {
    return OPERATOR_CANCELLED;
  }

  wmWindow *win = CTX_wm_window(C);
  Image *still_image = nullptr;
  if (files.is_still) {
    still_image = BKE_image_load_exists(bmain, filepath);
    if (still_image == nullptr) {
      BKE_reportf(op->reports, RPT_ERROR, "Cannot read \"%s\"", filepath);
      return OPERATOR_CANCELLED;
    }
    still_image->flag |= IMA_VIEW_AS_RENDER;
    animation_files_color_management_set(*CTX_data_scene(C), files);
  }
  else {
    Scene *scene = animation_files_scene_add(bmain, BLI_path_basename(filepath), files, op);
    animation_files_color_management_set(*scene, files);
    BKE_render_slot_set_active_animation(scene);
    WM_window_set_active_scene(bmain, C, win, scene);
  }

  ScrArea *area = animation_files_window_setup(C, win, files, still_image);
  WM_window_title_set(win, BLI_path_basename(filepath));

  /* Play with the context of the new scene and layout. */
  CTX_wm_window_set(C, win);
  CTX_wm_area_set(C, area);
  if (area) {
    animation_files_view_setup(*area, files);
    ED_area_tag_redraw(area);
  }
  if (!files.is_still) {
    ED_screen_animation_play(C, -1, 1);
  }

  return OPERATOR_FINISHED;
}

static bool render_view_play_files_poll(bContext *C)
{
  /* Changes the screen layout, which only works with a user interface. */
  return !G.background && ED_operator_screenactive(C);
}

void RENDER_OT_view_play_files(wmOperatorType *ot)
{
  /* identifiers */
  ot->name = "Play Animation Files";
  ot->description =
      "Play back a movie or image sequence in the Render Viewer, or show an image without frame "
      "number in the Image Editor";
  ot->idname = "RENDER_OT_view_play_files";

  /* API callbacks. */
  ot->exec = render_view_play_files_exec;
  ot->poll = render_view_play_files_poll;

  ot->flag = OPTYPE_INTERNAL;

  rna::StructBuilder srna = ot->srna;
  srna.add_string("filepath", PROP_FILEPATH)
      .label("File Path")
      .description("Movie, image of an image sequence, or still image")
      .maxlength(FILE_MAX)
      .skip_save();
  srna.add_int("fps")
      .label("FPS")
      .description("Frame rate, from the movie by default")
      .default_value(24)
      .range(1, SHRT_MAX)
      .soft_range(1, 120)
      .skip_save();
  srna.add_float("fps_base")
      .label("FPS Base")
      .default_value(1.0f)
      .range(1e-5f, FLT_MAX)
      .soft_range(0.1f, 10.0f)
      .step(1)
      .skip_save();
  srna.add_int("frame_start")
      .label("Start Frame")
      .description("Frame to play from, the first frame by default")
      .default_value(1)
      .range(MINAFRAME, MAXFRAME)
      .skip_save();
  srna.add_int("frame_end")
      .label("End Frame")
      .description("Frame to play until, the last frame by default")
      .default_value(1)
      .range(MINAFRAME, MAXFRAME)
      .skip_save();
}

/** \} */

}  // namespace blender
