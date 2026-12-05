/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edrend
 *
 * Play rendered animations in the Render Viewer, from the animation render slot.
 */

#include "DNA_space_types.h"
#include "DNA_userdef_types.h"

#include "BKE_context.hh"
#include "BKE_render_slots.hh"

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

}  // namespace blender
