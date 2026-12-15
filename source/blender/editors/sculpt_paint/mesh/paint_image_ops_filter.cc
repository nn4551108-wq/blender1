/* SPDX-FileCopyrightText: 2026 Blender Authors
 *
 * SPDX-License-Identifier: GPL-2.0-or-later */

/** \file
 * \ingroup edsculpt
 *
 * Operators that modify the colors of the entire mesh (experimental).
 */

#include "DNA_object_types.h"
#include "DNA_scene_types.h"
#include "DNA_userdef_types.h"

#include "BLI_math_matrix.hh"
#include "BLI_math_vector.hh"

#include "BLT_translation.hh"

#include "BKE_context.hh"
#include "BKE_layer.hh"
#include "BKE_object_types.hh"
#include "BKE_paint.hh"
#include "BKE_paint_bvh.hh"
#include "BKE_report.hh"
#include "BKE_undo_system.hh"
#include "BKE_view3d_runtime.hh"

#include "DEG_depsgraph.hh"
#include "DEG_depsgraph_query.hh"

#include "ED_paint.hh"
#include "ED_screen.hh"
#include "ED_view3d.hh"

#include "MEM_guardedalloc.h"

#include "RNA_access.hh"
#include "RNA_builder.hh"
#include "RNA_define.hh"

#include "UI_interface_layout.hh"
#include "UI_resources.hh"

#include "WM_api.hh"
#include "WM_types.hh"

#include "image_paint_intern.hh"

#include "../paint_intern.hh"

namespace blender {

namespace ed::sculpt_paint::image::ops::filter {

/* -------------------------------------------------------------------- */
/** \name Shared Helpers
 * \{ */

/** Operator data kept between modal steps. */
struct FilterData {
  std::unique_ptr<ImageData> image_data;
  std::unique_ptr<ImageData> mask_data;

  /** Color filter only. */
  float start_strength = 0.0f;
  bool has_dragged = false;
};

static bool texture_paint_3d_poll(bContext *C)
{
  if (!USER_EXPERIMENTAL_TEST(&U, use_3d_texture_paint)) {
    return false;
  }
  const Object *ob = CTX_data_active_object(C);
  return ob && ob->type == OB_MESH && (ob->mode & OB_MODE_TEXTURE_PAINT) &&
         ob->runtime->sculpt_session;
}

static bool texture_paint_3d_view3d_poll(bContext *C)
{
  return texture_paint_3d_poll(C) && CTX_wm_region_view3d(C);
}

static bool filter_check(bContext *C, wmOperator *op)
{
  Scene &scene = *CTX_data_scene(C);
  Object &ob = *CTX_data_active_object(C);

  const View3D *v3d = CTX_wm_view3d(C);
  const Base *base = CTX_data_active_base(C);
  if (v3d && !BKE_base_is_visible(v3d, base)) {
    return false;
  }

  bool has_uvs, has_mat, has_tex, has_stencil;
  if (!ED_paint_proj_mesh_data_check(scene, ob, &has_uvs, &has_mat, &has_tex, &has_stencil)) {
    ED_paint_data_warning(op->reports, has_uvs, has_mat, has_tex, has_stencil);
    WM_event_add_notifier(C, NC_SCENE | ND_TOOLSETTINGS, nullptr);
    return false;
  }
  return true;
}

static FilterData *filter_data_init(bContext *C, wmOperator *op)
{
  if (!filter_check(C, op)) {
    return nullptr;
  }

  Object &ob = *CTX_data_active_object(C);
  ImagePaintSettings &settings = CTX_data_tool_settings(C)->imapaint;

  std::unique_ptr<ImageData> image_data = ImageData::init_active_image(ob, settings);
  if (!image_data) {
    BKE_report(op->reports, RPT_WARNING, "No active image to paint on");
    return nullptr;
  }

  Depsgraph &depsgraph = *CTX_data_ensure_evaluated_depsgraph(C);
  bke::object::pbvh_ensure(depsgraph, ob);
  BKE_sculptsession_update_for_edit(&depsgraph, &ob, true);

  FilterData *data = MEM_new<FilterData>(__func__);
  data->image_data = std::move(image_data);
  if (settings.flag & IMAGEPAINT_PROJECT_LAYER_STENCIL) {
    data->mask_data = ImageData::init_mask_image(settings);
  }

  ED_image_undo_push_begin(op->type->name, PaintMode::Texture3D);

  return data;
}

static void filter_undo_restore(bContext *C)
{
  UndoStack *ustack = CTX_wm_manager(C)->runtime->undo_stack;
  if (ustack->step_init) {
    ED_image_undo_restore(ustack->step_init);
  }
}

static void filter_update_step(bContext *C, FilterData &data)
{
  if (RegionView3D *rv3d = CTX_wm_region_view3d(C)) {
    /* Mark for faster 3D viewport redraws. */
    rv3d->runtime->tags |= bke::RV3D_TAG_PAINTING;
  }
  ED_region_tag_redraw(CTX_wm_region(C));
  WM_event_add_notifier(C, NC_IMAGE | NA_PAINTING, data.image_data->image);
}

static void filter_update_done(bContext *C, Image *image)
{
  Object &ob = *CTX_data_active_object(C);
  const ImagePaintSettings &settings = CTX_data_tool_settings(C)->imapaint;

  if (RegionView3D *rv3d = CTX_wm_region_view3d(C)) {
    rv3d->runtime->tags &= ~bke::RV3D_TAG_PAINTING;
  }

  WM_event_add_notifier(C, NC_OBJECT | ND_DRAW, &ob);
  WM_event_add_notifier(C, NC_IMAGE | NA_PAINTING, image);

  /* Images don't use copy-on-evaluation, so #ID_RECALC_SYNC_TO_EVAL would be ignored. The
   * depsgraph update is needed for draw engines to reset their sample accumulation. */
  DEG_id_tag_update(&image->id, 0);
  /* In single image mode the image isn't part of the shader nodes, so the draw code is unaware
   * of the image tag. See #150957. */
  if (settings.mode == IMAGEPAINT_MODE_IMAGE) {
    DEG_id_tag_update(&ob.id, ID_RECALC_SHADING);
  }
}

static float3 paint_color_get(const bContext *C, const bool use_secondary_color)
{
  const Paint &paint = CTX_data_tool_settings(C)->imapaint.paint;
  return use_secondary_color ? float3(paint.unified_paint_settings.secondary_color) :
                               float3(paint.unified_paint_settings.color);
}

static void color_init(const bContext *C,
                       wmOperator *op,
                       const char *prop_name,
                       const bool use_secondary_color)
{
  if (!RNA_struct_property_is_set(op->ptr, prop_name)) {
    RNA_float_set_array(op->ptr, prop_name, paint_color_get(C, use_secondary_color));
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Color Filter Operator
 * \{ */

/* TODO: Add more filters here. */
enum class FilterType {
  Fill = 0,
};

static void color_filter_apply(bContext *C, wmOperator *op, FilterData &data)
{
  const Depsgraph &depsgraph = *CTX_data_depsgraph_pointer(C);
  Object &ob = *CTX_data_active_object(C);
  const ImagePaintSettings &settings = CTX_data_tool_settings(C)->imapaint;

  const float strength = RNA_float_get(op->ptr, "strength");

  switch (RNA_enum_get<FilterType>(op->ptr, "type")) {
    case FilterType::Fill: {
      float3 fill_color;
      RNA_float_get_array(op->ptr, "fill_color", fill_color);
      do_3d_image_fill_single_color(depsgraph,
                                    settings,
                                    ob,
                                    *data.image_data,
                                    data.mask_data.get(),
                                    float4(fill_color, 1.0f),
                                    std::clamp(strength, 0.0f, 1.0f));
      break;
    }
  }
}

static void color_filter_end(bContext *C, wmOperator *op, FilterData *data)
{
  filter_update_done(C, data->image_data->image);
  MEM_delete(data);
  op->customdata = nullptr;
}

static wmOperatorStatus color_filter_exec(bContext *C, wmOperator *op)
{
  FilterData *data = filter_data_init(C, op);
  if (!data) {
    return OPERATOR_CANCELLED;
  }
  color_filter_apply(C, op, *data);
  color_filter_end(C, op, data);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus color_filter_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  FilterData &data = *static_cast<FilterData *>(op->customdata);

  if (event->type == LEFTMOUSE && event->val == KM_RELEASE) {
    if (RNA_enum_get<FilterType>(op->ptr, "type") == FilterType::Fill && !data.has_dragged) {
      RNA_float_set(op->ptr, "strength", data.start_strength);
      color_filter_apply(C, op, data);
    }

    color_filter_end(C, op, &data);
    return OPERATOR_FINISHED;
  }

  if (event->type != MOUSEMOVE) {
    return OPERATOR_RUNNING_MODAL;
  }

  /* Use a pixel threshold to distinguish a click from a drag. */
  int2 start_mouse;
  RNA_int_get_array(op->ptr, "start_mouse", &start_mouse[0]);
  const int2 mouse(event->mval[0], event->mval[1]);

  const int drag_threshold = WM_event_drag_threshold(event);
  data.has_dragged |= math::distance_manhattan(start_mouse, mouse) > drag_threshold;

  if (!data.has_dragged) {
    return OPERATOR_RUNNING_MODAL;
  }

  const float len = (start_mouse[0] - mouse[0]) * 0.001f;
  RNA_float_set(op->ptr, "strength", data.start_strength * -len);

  color_filter_apply(C, op, data);
  filter_update_step(C, data);

  return OPERATOR_RUNNING_MODAL;
}

static wmOperatorStatus color_filter_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  RNA_int_set_array(op->ptr, "start_mouse", event->mval);
  color_init(C, op, "fill_color", RNA_boolean_get(op->ptr, "use_secondary_color"));

  FilterData *data = filter_data_init(C, op);
  if (!data) {
    return OPERATOR_CANCELLED;
  }
  data->start_strength = RNA_float_get(op->ptr, "strength");
  op->customdata = data;

  WM_event_add_modal_handler(C, op);
  return OPERATOR_RUNNING_MODAL;
}

static void color_filter_cancel(bContext *C, wmOperator *op)
{
  FilterData *data = static_cast<FilterData *>(op->customdata);
  filter_undo_restore(C);
  filter_update_done(C, data->image_data->image);
  MEM_delete(data);
  op->customdata = nullptr;
}

static std::string color_filter_get_name(wmOperatorType * /*ot*/, PointerRNA *ptr)
{
  PropertyRNA *prop = RNA_struct_find_property(ptr, "type");
  const int value = RNA_property_enum_get(ptr, prop);
  const char *ui_name = nullptr;
  RNA_property_enum_name_gettexted(nullptr, ptr, prop, value, &ui_name);
  return ui_name;
}

static void color_filter_ui(bContext * /*C*/, wmOperator *op)
{
  ui::Layout &layout = *op->layout;

  layout.prop(op->ptr, "strength", UI_ITEM_NONE, std::nullopt, ICON_NONE);

  if (RNA_enum_get<FilterType>(op->ptr, "type") == FilterType::Fill) {
    layout.prop(op->ptr, "fill_color", UI_ITEM_NONE, std::nullopt, ICON_NONE);
  }
}

/** \} */

/* -------------------------------------------------------------------- */
/** \name Color Gradient Operator
 * \{ */

enum class GradientType {
  Linear = 0,
  Radial,
};

static void color_gradient_apply(bContext *C, wmOperator *op, FilterData &data)
{
  const Depsgraph &depsgraph = *CTX_data_depsgraph_pointer(C);
  Object &ob = *CTX_data_active_object(C);
  const ImagePaintSettings &settings = CTX_data_tool_settings(C)->imapaint;
  const ARegion &region = *CTX_wm_region(C);
  const RegionView3D &rv3d = *CTX_wm_region_view3d(C);

  const GradientType type = RNA_enum_get<GradientType>(op->ptr, "type");
  const float strength = std::clamp(RNA_float_get(op->ptr, "strength"), 0.0f, 1.0f);
  float3 start_rgb;
  float3 end_rgb;
  RNA_float_get_array(op->ptr, "start_color", start_rgb);
  RNA_float_get_array(op->ptr, "end_color", end_rgb);
  float4 start_color(start_rgb, 1.0f);
  float4 end_color(end_rgb, 1.0f);
  if (RNA_boolean_get(op->ptr, "flip")) {
    std::swap(start_color, end_color);
  }

  const float2 start(RNA_int_get(op->ptr, "xstart"), RNA_int_get(op->ptr, "ystart"));
  const float2 end(RNA_int_get(op->ptr, "xend"), RNA_int_get(op->ptr, "yend"));
  const float2 line = end - start;
  const float line_length = math::length(line);
  if (line_length == 0.0f) {
    return;
  }
  const float2 line_dir = line / line_length;
  const float4x4 proj_mat = ED_view3d_ob_project_mat_get(&rv3d, &ob);
  do_3d_image_fill_colors(
      depsgraph,
      settings,
      ob,
      *data.image_data,
      data.mask_data.get(),
      [&](const Span<float3> positions, const MutableSpan<float4> r_colors) {
        for (const int i : positions.index_range()) {
          const float2 region_co = ED_view3d_project_float_v2_m4(&region, positions[i], proj_mat);
          const float2 offset = region_co - start;
          const float distance = (type == GradientType::Linear) ? math::dot(offset, line_dir) :
                                                                  math::length(offset);
          const float factor = std::clamp(distance / line_length, 0.0f, 1.0f);
          r_colors[i] = math::interpolate(start_color, end_color, factor);
        }
      },
      strength);
}

static wmOperatorStatus color_gradient_exec(bContext *C, wmOperator *op)
{
  wmGesture *gesture = static_cast<wmGesture *>(op->customdata);
  if (gesture) {
    if (gesture->user_data.data == nullptr) {
      FilterData *data = filter_data_init(C, op);
      if (!data) {
        return OPERATOR_CANCELLED;
      }
      gesture->user_data.data = data;
      gesture->user_data.free_fn = [](void *data) { MEM_delete(static_cast<FilterData *>(data)); };
    }
    FilterData &data = *static_cast<FilterData *>(gesture->user_data.data);
    color_gradient_apply(C, op, data);
    filter_update_step(C, data);
    return OPERATOR_FINISHED;
  }

  FilterData *data = filter_data_init(C, op);
  if (!data) {
    return OPERATOR_CANCELLED;
  }
  color_gradient_apply(C, op, *data);
  filter_update_done(C, data->image_data->image);
  MEM_delete(data);
  return OPERATOR_FINISHED;
}

static wmOperatorStatus color_gradient_modal(bContext *C, wmOperator *op, const wmEvent *event)
{
  wmGesture *gesture = static_cast<wmGesture *>(op->customdata);
  FilterData *data = static_cast<FilterData *>(gesture->user_data.data);

  /* Handle confirming here instead of in #WM_gesture_straightline_modal, the gradient is already
   * applied for the current line and the data is needed to finish. */
  if ((event->type == EVT_MODAL_MAP && event->val == GESTURE_MODAL_SELECT) ||
      (event->type == LEFTMOUSE && event->val == KM_RELEASE))
  {
    if (data == nullptr) {
      WM_gesture_straightline_cancel(C, op);
      return OPERATOR_CANCELLED;
    }
    filter_update_done(C, data->image_data->image);
    WM_gesture_straightline_cancel(C, op);
    return OPERATOR_FINISHED;
  }

  /* The data is freed when the gesture ends. */
  Image *image = data ? data->image_data->image : nullptr;
  const wmOperatorStatus ret = WM_gesture_straightline_modal(C, op, event);
  if ((ret & OPERATOR_CANCELLED) && image) {
    filter_undo_restore(C);
    filter_update_done(C, image);
  }
  return ret;
}

static wmOperatorStatus color_gradient_invoke(bContext *C, wmOperator *op, const wmEvent *event)
{
  if (!filter_check(C, op)) {
    return OPERATOR_CANCELLED;
  }
  color_init(C, op, "start_color", false);
  color_init(C, op, "end_color", true);

  const wmOperatorStatus ret = WM_gesture_straightline_invoke(C, op, event);
  if (ret & OPERATOR_RUNNING_MODAL) {
    /* TODO: hard-coded, extend `WM_gesture_straightline_*`. */
    if (event->type == LEFTMOUSE && event->val == KM_PRESS) {
      wmGesture *gesture = static_cast<wmGesture *>(op->customdata);
      gesture->is_active = true;
    }
  }
  return ret;
}

static void color_gradient_cancel(bContext *C, wmOperator *op)
{
  wmGesture *gesture = static_cast<wmGesture *>(op->customdata);
  if (FilterData *data = static_cast<FilterData *>(gesture->user_data.data)) {
    filter_undo_restore(C);
    filter_update_done(C, data->image_data->image);
  }
  WM_gesture_straightline_cancel(C, op);
}

/** \} */

}  // namespace ed::sculpt_paint::image::ops::filter

void PAINT_OT_color_filter(wmOperatorType *ot)
{
  using namespace ed::sculpt_paint::image::ops::filter;

  static const EnumPropertyItem prop_color_filter_types[] = {
      {int(FilterType::Fill), "FILL", 0, "Fill", "Fill with a specific color"},
  };

  ot->name = "Filter Color";
  ot->idname = "PAINT_OT_color_filter";
  ot->description = "Apply a filter to the colors of the active paint image";

  ot->invoke = color_filter_invoke;
  ot->exec = color_filter_exec;
  ot->modal = color_filter_modal;
  ot->cancel = color_filter_cancel;
  ot->poll = texture_paint_3d_poll;
  ot->ui = color_filter_ui;
  ot->get_name = color_filter_get_name;

  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO;

  rna::StructBuilder srna = ot->srna;
  srna.add_int_array("start_mouse", 2).label("Starting Mouse").range(0, 16384).hidden();
  srna.add_float("strength")
      .label("Strength")
      .description("Filter strength")
      .default_value(1.0f)
      .range(-10.0f, 10.0f)
      .step(1)
      .translation_context(BLT_I18NCONTEXT_AMOUNT);

  srna.add_enum("type")
      .label("Filter Type")
      .items(prop_color_filter_types)
      .default_value(int(FilterType::Fill));

  srna.add_float_array("fill_color", 3, PROP_COLOR)
      .label("Fill Color")
      .default_value({1.0f, 1.0f, 1.0f})
      .range(0.0f, FLT_MAX)
      .soft_range(0.0f, 1.0f)
      .step(1)
      .subtype(PROP_COLOR)
      .skip_save();

  srna.add_bool("use_secondary_color").label("Use Secondary Color").hidden().skip_save();
}

void PAINT_OT_color_gradient(wmOperatorType *ot)
{
  using namespace ed::sculpt_paint::image::ops::filter;

  static const EnumPropertyItem prop_gradient_types[] = {
      {int(GradientType::Linear), "LINEAR", 0, "Linear", ""},
      {int(GradientType::Radial), "RADIAL", 0, "Radial", ""},
  };

  ot->name = "Color Gradient";
  ot->idname = "PAINT_OT_color_gradient";
  ot->description =
      "Draw a line to apply a gradient from the primary to the secondary color to the active "
      "paint image";

  ot->invoke = color_gradient_invoke;
  ot->modal = color_gradient_modal;
  ot->exec = color_gradient_exec;
  ot->cancel = color_gradient_cancel;
  ot->poll = texture_paint_3d_view3d_poll;

  ot->flag = OPTYPE_REGISTER | OPTYPE_UNDO | OPTYPE_DEPENDS_ON_CURSOR;

  rna::StructBuilder srna = ot->srna;
  srna.add_enum("type")
      .label("Type")
      .items(prop_gradient_types)
      .default_value(int(GradientType::Linear));
  srna.add_float("strength")
      .label("Strength")
      .description("Opacity of the gradient")
      .default_value(1.0f)
      .range(0.0f, 1.0f)
      .translation_context(BLT_I18NCONTEXT_AMOUNT);

  static const float start_color_default[3] = {1.0f, 1.0f, 1.0f};
  static const float end_color_default[3] = {0.0f, 0.0f, 0.0f};
  srna.add_float_array("start_color", 3, PROP_COLOR)
      .label("Start Color")
      .default_value(start_color_default)
      .range(0.0f, FLT_MAX)
      .soft_range(0.0f, 1.0f)
      .step(1)
      .subtype(PROP_COLOR)
      .skip_save();
  srna.add_float_array("end_color", 3, PROP_COLOR)
      .label("End Color")
      .default_value(end_color_default)
      .range(0.0f, FLT_MAX)
      .soft_range(0.0f, 1.0f)
      .step(1)
      .subtype(PROP_COLOR)
      .skip_save();

  WM_operator_properties_gesture_straightline(ot, WM_CURSOR_EDIT);
}

}  // namespace blender
