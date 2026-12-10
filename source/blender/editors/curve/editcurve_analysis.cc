/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edcurve
 *
 * The analysis light of a 3D view (#View3DOverlay.surface_light_dir): the highlight lines and the
 * reflection's sun take their light from it. Dragging it walks the highlight bands across the
 * seams; a light that follows the view never moves them.
 */

#include <cmath>

#include "DNA_screen_types.h"
#include "DNA_space_types.h"
#include "DNA_view3d_types.h"

#include "BLI_math_matrix.hh"
#include "BLI_math_rotation.hh"
#include "BLI_math_vector.hh"
#include "BLI_math_vector_c.hh"

#include "BKE_context.hh"
#include "BKE_report.hh"

#include "ED_screen.hh"
#include "ED_view3d.hh"

#include "MEM_guardedalloc.h"

#include "UI_interface.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "RNA_access.hh"
#include "RNA_define.hh"

#include "curve_intern.hh"

namespace blender {

struct LightDrag {
  float3 start_dir;
  float2 start_mval;
};

/** The view-relative light the shader uses when the direction is zero, in world space. */
static float3 light_from_view(const RegionView3D *rv3d)
{
  const float3 side(rv3d->viewinv[0]);
  const float3 up(rv3d->viewinv[1]);
  /* The view's forward direction, toward the scene. */
  const float3 forward = -float3(rv3d->viewinv[2]);
  return math::normalize(forward + up * 0.35f + side * 0.15f);
}

static void light_set(bContext *C, View3D *v3d, const float3 &dir)
{
  copy_v3_v3(v3d->overlay.surface_light_dir, dir);
  ED_area_tag_redraw(CTX_wm_area(C));
  WM_event_add_notifier(C, NC_SPACE | ND_SPACE_VIEW3D, v3d);
}

/** \a start turned by the mouse travel: across the screen about the view's up, up and down about its side. */
static float3 light_turned(const RegionView3D *rv3d, const float3 &start, const float2 &delta, const float px)
{
  const float3 side = math::normalize(float3(rv3d->viewinv[0]));
  const float3 up = math::normalize(float3(rv3d->viewinv[1]));
  /* A full turn per 600 pixels. */
  const float k = float(M_PI) * 2.0f / (600.0f * px);
  const math::AxisAngle yaw(up, delta.x * k);
  const math::AxisAngle pitch(side, -delta.y * k);
  const float3x3 rot = math::from_rotation<float3x3>(pitch) * math::from_rotation<float3x3>(yaw);
  return math::normalize(rot * start);
}

static wmOperatorStatus analysis_light_exec(bContext *C, wmOperator *op)
{
  View3D *v3d = CTX_wm_view3d(C);
  if (v3d == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Run in a 3D view");
    return OPERATOR_CANCELLED;
  }
  if (RNA_boolean_get(op->ptr, "reset")) {
    light_set(C, v3d, float3(0.0f));
    return OPERATOR_FINISHED;
  }
  float3 dir;
  RNA_float_get_array(op->ptr, "direction", dir);
  if (!(math::length(dir) > 0.0f)) {
    BKE_report(op->reports, RPT_ERROR, "The direction is zero");
    return OPERATOR_CANCELLED;
  }
  light_set(C, v3d, math::normalize(dir));
  return OPERATOR_FINISHED;
}

static wmOperatorStatus analysis_light_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  View3D *v3d = CTX_wm_view3d(C);
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (v3d == nullptr || rv3d == nullptr) {
    BKE_report(op->reports, RPT_ERROR, "Run in a 3D view");
    return OPERATOR_CANCELLED;
  }
  if (RNA_boolean_get(op->ptr, "reset") || RNA_struct_property_is_set(op->ptr, "direction")) {
    return analysis_light_exec(C, op);
  }
  LightDrag *drag = MEM_new<LightDrag>(__func__);
  const float3 current(v3d->overlay.surface_light_dir);
  /* A light that followed the view starts where it was. */
  drag->start_dir = math::length(current) > 0.0f ? math::normalize(current) : light_from_view(rv3d);
  drag->start_mval = float2(event->mval[0], event->mval[1]);
  op->customdata = drag;
  light_set(C, v3d, drag->start_dir);
  ED_workspace_status_text(C, "拖动分析光源：左键确认，右键或 Esc 取消");
  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static void analysis_light_end(bContext *C, wmOperator *op)
{
  ED_workspace_status_text(C, nullptr);
  MEM_delete(static_cast<LightDrag *>(op->customdata));
  op->customdata = nullptr;
}

static wmOperatorStatus analysis_light_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  LightDrag *drag = static_cast<LightDrag *>(op->customdata);
  View3D *v3d = CTX_wm_view3d(C);
  RegionView3D *rv3d = CTX_wm_region_view3d(C);
  if (drag == nullptr || v3d == nullptr || rv3d == nullptr) {
    return OPERATOR_CANCELLED;
  }
  switch (event->type) {
    case MOUSEMOVE: {
      const float2 delta = float2(event->mval[0], event->mval[1]) - drag->start_mval;
      const float3 dir = light_turned(rv3d, drag->start_dir, delta, UI_SCALE_FAC);
      light_set(C, v3d, dir);
      RNA_float_set_array(op->ptr, "direction", dir);
      return OPERATOR_RUNNING_MODAL;
    }
    case LEFTMOUSE:
    case EVT_RETKEY:
    case EVT_PADENTER:
      if (event->val == KM_PRESS || event->val == KM_RELEASE) {
        RNA_float_set_array(op->ptr, "direction", v3d->overlay.surface_light_dir);
        analysis_light_end(C, op);
        return OPERATOR_FINISHED;
      }
      break;
    case RIGHTMOUSE:
    case EVT_ESCKEY:
      if (event->val == KM_PRESS) {
        light_set(C, v3d, drag->start_dir);
        analysis_light_end(C, op);
        return OPERATOR_CANCELLED;
      }
      break;
    default:
      break;
  }
  return OPERATOR_RUNNING_MODAL;
}

static void analysis_light_cancel(bContext *C, wmOperator *op)
{
  analysis_light_end(C, op);
}

void SURFACE_OT_analysis_light(wmOperatorType *ot)
{
  ot->name = "Analysis Light";
  ot->idname = "SURFACE_OT_analysis_light";
  ot->description =
      "Drag the light of the highlight lines and the reflection's sun, fixed in the world, so the "
      "bands walk across the seams; or let it follow the view again";
  ot->invoke = analysis_light_invoke;
  ot->exec = analysis_light_exec;
  ot->modal = analysis_light_modal;
  ot->cancel = analysis_light_cancel;
  ot->poll = ED_operator_view3d_active;
  ot->flag = OPTYPE_REGISTER | OPTYPE_BLOCKING;
  PropertyRNA *prop = RNA_def_float_vector(
      ot->srna, "direction", 3, nullptr, -1.0f, 1.0f, "Direction", "World direction of the light", -1.0f, 1.0f);
  RNA_def_property_subtype(prop, PROP_DIRECTION);
  prop = RNA_def_boolean(ot->srna, "reset", false, "Follow View", "Let the light follow the view again");
  RNA_def_property_flag(prop, PROP_SKIP_SAVE);
}

}  // namespace blender
